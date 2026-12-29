using System.Numerics;

namespace Ape;

/// <summary>Skin faces of one caller region in one piece. Regions are sorted by ID.</summary>
internal sealed record RegionMesh(int Id, Triangle[] Faces);

/// <summary>
/// All cut loops between two regions, capped once. The cap winds outward from Owner, the lower
/// region index. Invalid when a loop meets a branched cut vertex or cannot be triangulated.
/// </summary>
internal sealed record CutPair(int Owner, int Neighbour, Triangle[] Cap, bool Valid);

internal sealed record PieceSplit(RegionMesh[] Regions, CutPair[] Pairs);

/// <summary>Partition once in the bind pose. Caps reuse the rim vertices and all their skin weights.</summary>
internal static class RegionSplit {
    public static PieceSplit Build(BodyData body, Triangle[] source, PieceMode mode, bool reliable) {
        int first = body.BoneRegions[0];
        if (source.Length == 0 || !body.BoneRegions.ContainsAnyExcept(first))
            return new([new(first, source)], []);

        SortedDictionary<int, PooledList<Triangle>> groups = [];
        foreach (var face in source) {
            int a = Dominant(face.A), b = Dominant(face.B), c = Dominant(face.C);
            int region = body.BoneRegions[b == c ? b : a];
            if (!groups.TryGetValue(region, out var group)) groups.Add(region, group = new());
            group.Add(face);
        }
        var regions = groups.Select(g => new RegionMesh(g.Key, g.Value.ToArray())).ToArray();
        foreach (var group in groups.Values) group.Dispose();
        if (!reliable || regions.Length == 1 || mode == PieceMode.Barrier) return new(regions, []);

        // A cut edge is an edge of exactly two faces in two regions; an edge of one face is a hole in
        // the skin and no cut. An edge of three or more faces across regions spoils every pair of them.
        // Each directed edge of a two-face edge has one owner, since the piece is consistently oriented.
        // A vertex where three regions meet, or where one region touches itself (a bowtie), has a cut
        // degree other than two. Only the pairs whose loops pass through it are spoiled.
        using var edges = BodyData.Edges(source);
        using PooledMap<(int From, int To), int> owner = new(source.Length * 3);
        Dictionary<(int, int), List<int>> shared = [];
        HashSet<(int, int)> spoiled = [];
        for (int r = 0; r < regions.Length; r++)
            foreach (var t in regions[r].Faces) {
                Own(t.A, t.B, r);
                Own(t.B, t.C, r);
                Own(t.C, t.A, r);
            }
        foreach (var list in shared.Values)
            foreach (int a in list)
                foreach (int b in list)
                    if (a < b) spoiled.Add((a, b));
        Dictionary<int, int> degree = [];
        Dictionary<(int, int), Dictionary<int, int>> rims = [];
        foreach (var edge in owner.Entries) {
            var ((from, to), r) = (edge.Key, edge.Value);
            int other = owner.Get((to, from), -1);
            if (other <= r) continue;
            degree[from] = degree.GetValueOrDefault(from) + 1;
            degree[to] = degree.GetValueOrDefault(to) + 1;
            // The owner's rim runs against its exposed edges.
            if (!rims.TryGetValue((r, other), out var rim)) rims.Add((r, other), rim = []);
            rim[to] = from;
        }
        var pairs = new List<CutPair>();
        foreach (var key in rims.Keys.Union(spoiled).Order()) {
            List<Triangle> cap = [];
            bool valid = !spoiled.Contains(key) && rims.TryGetValue(key, out var rim) &&
                rim.Keys.All(v => degree[v] == 2) && Close(body.Positions, rim, cap);
            pairs.Add(new(key.Item1, key.Item2, cap.ToArray(), valid));
        }
        return new(regions, pairs.ToArray());

        void Own(int a, int b, int r) {
            var key = a < b ? (a, b) : (b, a);
            int count = edges.Get(key, default).Count;
            if (count == 2) {
                owner.At((a, b), out _) = r;
                return;
            }
            if (count < 3) return;
            if (!shared.TryGetValue(key, out var list)) shared.Add(key, list = []);
            if (!list.Contains(r)) list.Add(r);
        }

        int Dominant(int vertex) {
            var list = body.Weights(vertex);
            var best = list[0];
            foreach (var w in list)
                if (w.Weight > best.Weight) best = w;
            return best.Bone;
        }
    }

    static bool Close(ReadOnlySpan<Vector3> points, Dictionary<int, int> rim, List<Triangle> caps) {
        rim = new(rim);
        while (rim.Count != 0) {
            List<int> loop = [];
            int first = rim.Keys.First(), current = first;
            do {
                loop.Add(current);
                if (!rim.Remove(current, out current)) return false;
            } while (current != first);
            if (loop.Count < 3 || !Triangulate(points, loop, caps)) return false;
        }
        foreach (var t in caps) {
            var a = points[t.A];
            if (!(Vector3.Cross(points[t.B] - a, points[t.C] - a).LengthSquared() > 0)) return false;
        }
        return true;
    }

    internal readonly record struct Corner(int Index, double U, double V);

    /// <summary>
    /// Twice the signed area of a projected triangle. Evaluated on the corners sorted by index
    /// and negated for an odd permutation, so any order of the same corners gives exactly the
    /// same magnitude and the opposite sign for the opposite orientation, even when rounding.
    /// </summary>
    internal static double Turn(Corner a, Corner b, Corner c) {
        bool odd = false;
        if (a.Index > b.Index) { (a, b) = (b, a); odd = !odd; }
        if (b.Index > c.Index) { (b, c) = (c, b); odd = !odd; }
        if (a.Index > b.Index) { (a, b) = (b, a); odd = !odd; }
        double turn = (b.U - a.U) * (c.V - a.V) - (b.V - a.V) * (c.U - a.U);
        return odd ? -turn : turn;
    }

    static bool Intersect(Corner a, Corner b, Corner c, Corner d) =>
        Math.Max(a.U, b.U) >= Math.Min(c.U, d.U) && Math.Max(c.U, d.U) >= Math.Min(a.U, b.U) &&
        Math.Max(a.V, b.V) >= Math.Min(c.V, d.V) && Math.Max(c.V, d.V) >= Math.Min(a.V, b.V) &&
        Turn(a, b, c) * Turn(a, b, d) <= 0 && Turn(c, d, a) * Turn(c, d, b) <= 0;

    static bool Triangulate(ReadOnlySpan<Vector3> points, List<int> loop, List<Triangle> caps) {
        // Project onto the plane across the area vector, where the loop shows its largest area, and
        // failing that drop the vector's strongest component. A crossing or collapsed projection
        // gives no trustworthy disk, even if the space curve itself might be simple; a simple one,
        // in any plane, triangulates to a disk that cannot cross itself.
        double x = 0, y = 0, z = 0;
        var p = points[loop[^1]];
        foreach (int index in loop) {
            var q = points[index];
            x += (double)p.Y * q.Z - (double)p.Z * q.Y;
            y += (double)p.Z * q.X - (double)p.X * q.Z;
            z += (double)p.X * q.Y - (double)p.Y * q.X;
            p = q;
        }
        double norm = Math.Sqrt(x * x + y * y + z * z);
        if (!(norm > 0 && double.IsFinite(norm))) return false;
        (x, y, z) = (x / norm, y / norm, z / norm);
        // An in-plane basis (e, f) with e x f along the area vector, so the loop winds positively.
        // Helper axis: the area vector's weakest component.
        double hx = 0, hy = 0, hz = 0;
        if (Math.Abs(x) <= Math.Abs(y) && Math.Abs(x) <= Math.Abs(z)) hx = 1;
        else if (Math.Abs(y) <= Math.Abs(z)) hy = 1;
        else hz = 1;
        double ex = hy * z - hz * y, ey = hz * x - hx * z, ez = hx * y - hy * x;
        double length = Math.Sqrt(ex * ex + ey * ey + ez * ez);
        (ex, ey, ez) = (ex / length, ey / length, ez / length);
        double fx = y * ez - z * ey, fy = z * ex - x * ez, fz = x * ey - y * ex;
        List<Corner> ring = new(loop.Count);
        foreach (int index in loop) {
            var v = points[index];
            ring.Add(new(index, v.X * ex + v.Y * ey + (double)v.Z * ez, v.X * fx + v.Y * fy + (double)v.Z * fz));
        }
        List<Triangle> found = [];
        if (Clip(ring, 1, found)) {
            caps.AddRange(found);
            return true;
        }
        int axis = Math.Abs(x) >= Math.Max(Math.Abs(y), Math.Abs(z)) ? 0 : Math.Abs(y) >= Math.Abs(z) ? 1 : 2;
        int sign = Math.Sign(axis == 0 ? x : axis == 1 ? y : z);
        ring.Clear();
        foreach (int index in loop)
            ring.Add(new(index, points[index][(axis + 1) % 3], points[index][(axis + 2) % 3]));
        found.Clear();
        if (!Clip(ring, sign, found)) return false;
        caps.AddRange(found);
        return true;
    }

    // Ear-clip a projected loop of the given winding sign, if it is simple.
    static bool Clip(List<Corner> ring, int sign, List<Triangle> caps) {
        for (int i = 0; i < ring.Count; i++) {
            var a = ring[i];
            var b = ring[(i + 1) % ring.Count];
            if (a.U == b.U && a.V == b.V) return false;
            for (int j = i + 2; j < ring.Count; j++) {
                if (i == 0 && j == ring.Count - 1) continue;
                if (Intersect(a, b, ring[j], ring[(j + 1) % ring.Count])) return false;
            }
        }

        // The result depends only on the cyclic polygon, not on its start or direction.
        while (ring.Count > 3) {
            double shortest = double.PositiveInfinity;
            int best = -1;
            for (int i = 0; i < ring.Count; i++) {
                var a = ring[(i + ring.Count - 1) % ring.Count];
                var b = ring[i];
                var c = ring[(i + 1) % ring.Count];
                if (sign * Turn(a, b, c) <= 0) continue;
                double du = c.U - a.U, dv = c.V - a.V;
                double length = du * du + dv * dv;
                if (length > shortest || (length == shortest && b.Index > ring[best].Index)) continue;
                if (Occupied(ring, a, b, c, sign)) continue;
                shortest = length;
                best = i;
            }
            if (best < 0) return false;
            caps.Add(new(ring[(best + ring.Count - 1) % ring.Count].Index, ring[best].Index,
                ring[(best + 1) % ring.Count].Index));
            ring.RemoveAt(best);
        }
        if (sign * Turn(ring[0], ring[1], ring[2]) <= 0) return false;
        caps.Add(new(ring[0].Index, ring[1].Index, ring[2].Index));
        return true;
    }

    static bool Occupied(List<Corner> ring, Corner a, Corner b, Corner c, int sign) {
        foreach (var p in ring) {
            if (p.Index == a.Index || p.Index == b.Index || p.Index == c.Index) continue;
            if (sign * Turn(a, b, p) >= 0 && sign * Turn(b, c, p) >= 0 && sign * Turn(c, a, p) >= 0)
                return true;
        }
        return false;
    }
}
