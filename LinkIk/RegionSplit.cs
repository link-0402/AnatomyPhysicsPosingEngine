using System.Numerics;

namespace LinkIk;

internal sealed record RegionMesh(int Id, Triangle[] Faces, bool Reliable);

/// <summary>Partition once in the bind pose. Caps reuse the rim vertices and all their skin weights.</summary>
internal static class RegionSplit {
    public static RegionMesh[] Build(BodyData body, Triangle[] source, PieceMode mode, bool reliable) {
        int first = body.BoneRegions[0];
        if (source.Length == 0 || !body.BoneRegions.ContainsAnyExcept(first))
            return [new(first, source, reliable)];

        Dictionary<int, List<Triangle>> groups = [];
        foreach (var face in source) {
            int a = Dominant(face.A), b = Dominant(face.B), c = Dominant(face.C);
            int region = body.BoneRegions[b == c ? b : a];
            if (!groups.TryGetValue(region, out var group)) groups.Add(region, group = []);
            group.Add(face);
        }
        var result = groups.Select(g => new RegionMesh(g.Key, g.Value.ToArray(), reliable)).ToArray();
        if (!reliable || groups.Count == 1 || mode == PieceMode.Barrier) return result;

        // A junction of three regions can look like a simple loop from each region alone.
        // Each cut edge appears twice with opposite directions. Counting its two starts
        // therefore counts one incident edge at each endpoint in the whole piece.
        var edges = result.Select(r => BodyData.Edges(r.Faces)).ToArray();
        Dictionary<int, int> degree = [];
        foreach (var set in edges)
            foreach (var ((a, b), edge) in set) {
                if (edge.Count != 1) continue;
                int start = edge.Balance > 0 ? a : b;
                degree[start] = degree.GetValueOrDefault(start) + 1;
            }
        bool loops = degree.Values.All(n => n == 2);
        for (int i = 0; i < result.Length; i++) {
            var faces = result[i].Faces;
            bool valid = loops && Close(body.Positions, edges[i], ref faces);
            result[i] = new(result[i].Id, faces, valid);
        }
        return result;

        int Dominant(int vertex) {
            var list = body.Weights(vertex);
            var best = list[0];
            foreach (var w in list)
                if (w.Weight > best.Weight) best = w;
            return best.Bone;
        }
    }

    static bool Close(ReadOnlySpan<Vector3> points,
        Dictionary<(int, int), (int Count, int Balance)> edges, ref Triangle[] faces) {
        Dictionary<int, int> rim = [];
        HashSet<int> incoming = [];
        foreach (var ((a, b), edge) in edges) {
            if (edge == (2, 0)) continue;
            // Reverse the exposed edge. A simple rim has one incoming and one outgoing edge at every vertex.
            var (from, to) = edge.Balance > 0 ? (b, a) : (a, b);
            if (edge.Count != 1 || !rim.TryAdd(from, to) || !incoming.Add(to)) return false;
        }
        List<Triangle> caps = [];
        while (rim.Count != 0) {
            List<int> loop = [];
            int first = rim.Keys.First(), current = first;
            do {
                loop.Add(current);
                if (!rim.Remove(current, out current)) return false;
            } while (current != first);
            if (loop.Count < 3 || !Triangulate(points, loop, caps)) return false;
        }
        // A cap diagonal already used by the skin would create a nonmanifold edge.
        foreach (var t in caps)
            if (Used(t.A, t.B) || Used(t.B, t.C) || Used(t.C, t.A)) return false;
        if (caps.Count != 0) faces = [.. faces, .. caps];
        double volume6 = 0;
        var origin = points[faces[0].A];
        foreach (var t in faces) {
            var a = points[t.A];
            volume6 += Vector3.Dot(a - origin, Vector3.Cross(points[t.B] - a, points[t.C] - a));
        }
        return double.IsFinite(volume6) && volume6 != 0;

        bool Used(int a, int b) => edges.GetValueOrDefault(a < b ? (a, b) : (b, a)).Count == 2;
    }

    readonly record struct Corner(int Index, double U, double V);

    static double Turn(Corner a, Corner b, Corner c) =>
        (b.U - a.U) * (c.V - a.V) - (b.V - a.V) * (c.U - a.U);

    static bool Intersect(Corner a, Corner b, Corner c, Corner d) =>
        Math.Max(a.U, b.U) >= Math.Min(c.U, d.U) && Math.Max(c.U, d.U) >= Math.Min(a.U, b.U) &&
        Math.Max(a.V, b.V) >= Math.Min(c.V, d.V) && Math.Max(c.V, d.V) >= Math.Min(a.V, b.V) &&
        Turn(a, b, c) * Turn(a, b, d) <= 0 && Turn(c, d, a) * Turn(c, d, b) <= 0;

    static bool Triangulate(ReadOnlySpan<Vector3> points, List<int> loop, List<Triangle> caps) {
        // Drop the strongest component of the area vector. A crossing or collapsed projection
        // gives no trustworthy disk, even if the space curve itself might be simple.
        double x = 0, y = 0, z = 0;
        var p = points[loop[^1]];
        foreach (int index in loop) {
            var q = points[index];
            x += (double)p.Y * q.Z - (double)p.Z * q.Y;
            y += (double)p.Z * q.X - (double)p.X * q.Z;
            z += (double)p.X * q.Y - (double)p.Y * q.X;
            p = q;
        }
        int axis = Math.Abs(x) >= Math.Max(Math.Abs(y), Math.Abs(z)) ? 0 : Math.Abs(y) >= Math.Abs(z) ? 1 : 2;
        int sign = Math.Sign(axis == 0 ? x : axis == 1 ? y : z);
        if (sign == 0) return false;
        List<Corner> ring = new(loop.Count);
        foreach (int index in loop)
            ring.Add(new(index, points[index][(axis + 1) % 3], points[index][(axis + 2) % 3]));
        for (int i = 0; i < ring.Count; i++) {
            var a = ring[i];
            var b = ring[(i + 1) % ring.Count];
            if (a.U == b.U && a.V == b.V) return false;
            for (int j = i + 2; j < ring.Count; j++) {
                if (i == 0 && j == ring.Count - 1) continue;
                if (Intersect(a, b, ring[j], ring[(j + 1) % ring.Count])) return false;
            }
        }

        // Both sides must select the same diagonals even when the loop is reversed or rotated.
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
