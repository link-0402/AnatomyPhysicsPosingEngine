using System.Numerics;

namespace Ape;

/// <summary>What the models give for a character's surface: each vertex drawn, and the triangles (filled by the reader).
/// Dispose it once the surface is built: a character's is over 10 MB, and nothing keeps it.</summary>
public sealed class SurfaceSource : IDisposable {
    public const int Slots = 8;                                 // (bones a vertex, as the game blends them)
    public readonly PooledList<Vector3> Rest = new();           // rest pose (model space), already reshaped to the race
    public readonly PooledList<ushort> Bones = new();           // Slots a vertex, into the caller's list of bones
    public readonly PooledList<byte> Weights = new();           // Slots a vertex, out of 255 (0: the slot's unused)
    public const byte NoKind = 255;                             // (Kind of skin that hides what's behind it and is never picked)
    public readonly PooledList<byte> Kind = new(), Area = new();    // (the caller's own labels for the skin; Kind can be NoKind)
    public readonly PooledList<byte> ArmSide = new();           // the arm it's on: 0 left, 1 right, 255 neither
    public readonly PooledList<bool> OwnSkin = new();
    public readonly PooledList<int> Model = new(), Point = new();   // Point: the caller's own index for it, -1 none
    public readonly PooledList<int> Tri = new();                // 3 a triangle, into the lists above

    public void Dispose() {
        foreach(var bytes in new[] { Weights, Kind, Area, ArmSide }) bytes.Dispose();
        foreach(var numbers in new[] { Model, Point, Tri }) numbers.Dispose();
        Rest.Dispose(); Bones.Dispose(); OwnSkin.Dispose();
    }

    /// <summary>A vertex; <paramref name="bones"/> / <paramref name="weights"/> up to <see cref="Slots"/> (the rest unused). Its index.</summary>
    public int AddVertex(Vector3 rest, ReadOnlySpan<ushort> bones, ReadOnlySpan<byte> weights, byte kind, byte area, byte armSide, bool ownSkin,
        int model, int point) {
        Rest.Add(rest);
        for(var k = 0; k < Slots; k++) {
            var used = k < bones.Length && k < weights.Length;
            Bones.Add(used ? bones[k] : (ushort)0);
            Weights.Add(used ? weights[k] : (byte)0);
        }
        Kind.Add(kind); Area.Add(area); ArmSide.Add(armSide); OwnSkin.Add(ownSkin); Model.Add(model); Point.Add(point);
        return Rest.Count - 1;
    }

    public void AddTri(int a, int b, int c) { Tri.Add(a); Tri.Add(b); Tri.Add(c); }

    private static T At<T>(PooledList<T> list, int i, T missing) where T : unmanaged => i < list.Count ? list[i] : missing;

    /// <summary>The same surface with fewer vertices (vertex clustering): <see cref="Decimate(float, out int[])"/>.</summary>
    public SurfaceSource Decimate(float cell) => Decimate(cell, out _);

    /// <summary>
    /// The same surface with fewer vertices, for picking and landing (measured 2026-12-20: a character's models have
    /// 190,000 vertices - hair, face and a necklace most of them - against 13,000 kept skin points; all of them would be
    /// about 25 MB a character and a pick ten times slower). Vertices are grouped by mesh (Model), by the cube of side
    /// <paramref name="cell"/> they are in at rest, and by the octant their normal points into (from their triangles as
    /// wound, area-weighted). Two layers nearer than a cell - a cloth and its lining, a hair card's two sides - face
    /// opposite ways, so they stay two; cloth just over the skin is another mesh, so it never merges with the skin. Each
    /// group becomes its member nearest the group's middle, taken whole (its own position, bones and weights: real
    /// weights, not blended ones) - of its members with a kind, if it has any (a group on the rim of skin
    /// with no kind stays pickable, <see cref="NoKind"/>). A vertex at the same spot as another mesh's (the body's top and
    /// legs meeting at the waist) is kept as it is, so the two still weld there; copies at one spot within a mesh (a UV
    /// seam) are one.
    /// Triangles with two corners in one group are left out; each set of three groups is made once, the way most of
    /// its triangles go round (repeats are one, opposite ways cancel out); a vertex no triangle uses is left out.
    /// <paramref name="taken"/>: for each vertex of the result, the vertex of this source it is. <paramref name="cellOf"/>:
    /// each mesh's own cell, by Model (hair coarser than the skin); null: <paramref name="cell"/> for all.
    /// </summary>
    public SurfaceSource Decimate(float cell, out int[] taken, Func<int, float>? cellOf = null) {
        var n = Rest.Count;
        var cells = new Dictionary<int, float>();
        float CellOf(int model) {
            if(cellOf == null) return cell;
            if(!cells.TryGetValue(model, out var its)) cells[model] = its = cellOf(model);
            return its;
        }
        var count = Tri.Count / 3 * 3;
        bool Corner(int i) => (uint)Tri[i] < (uint)n;
        // (copies at one spot - a UV seam's - are one vertex here: grouped apart they'd leave a crack along the seam,
        // measured on a ball's seam)
        ReadOnlySpan<Vector3> rest = Rest.Span;
        using var weld = new Rented<int>(n);
        SurfaceMesh.WeldAll(rest, weld.Span);
        // each vertex's facing from its triangles as they're wound (no turning out yet), and each spot's: its copies'
        // together - unless they face opposite ways (a two-sided card made of two layers at one spot: each copy then by
        // its own, or its two sides would be one vertex and cancel out below)
        using var own = new Rented<Vector3>(n);
        for(var t = 0; t < count; t += 3) {
            if(!Corner(t) || !Corner(t + 1) || !Corner(t + 2)) continue;
            int a = Tri[t], b = Tri[t + 1], c = Tri[t + 2];
            var cross = Vector3.Cross(Rest[b] - Rest[a], Rest[c] - Rest[a]);
            if(!float.IsFinite(cross.X + cross.Y + cross.Z)) continue;
            own[a] += cross; own[b] += cross; own[c] += cross;
        }
        using var together = new Rented<Vector3>(n);
        using var size = new Rented<float>(n);
        for(var v = 0; v < n; v++) { together[weld[v]] += own[v]; size[weld[v]] += own[v].Length(); }
        Vector3 Facing(int v) => together[weld[v]].Length() >= 0.5f * size[weld[v]] ? together[weld[v]] : own[v];
        // (a spot another mesh has a vertex at too: kept whole there, so the meshes still weld)
        using var shared = new Rented<bool>(n);
        for(var v = 0; v < n; v++) if(At(Model, v, -1) != At(Model, weld[v], -1)) shared[weld[v]] = true;
        // the groups
        using var groupOf = new Rented<int>(n);
        using var groups = new PooledMap<(int, int, int, int, int), int>(n / 2);
        using var sums = new PooledList<Vector3>();
        using var members = new PooledList<int>();
        static int Cell(float x, float size) => (int)MathF.Floor(Math.Clamp(x / size, -1e9f, 1e9f));
        for(var v = 0; v < n; v++) {
            var p = rest[v];
            var finite = float.IsFinite(p.X + p.Y + p.Z);
            var model = At(Model, v, -1);
            var side = CellOf(model);
            if(!finite || shared[weld[v]] || !(side > 0)) {
                groupOf[v] = sums.Count;
                sums.Add(finite ? p : Vector3.Zero);
                members.Add(1);
                continue;
            }
            var f = Facing(v);
            var at = rest[weld[v]];
            var octant = (f.X < 0 ? 1 : 0) | (f.Y < 0 ? 2 : 0) | (f.Z < 0 ? 4 : 0);
            var key = (model, Cell(at.X, side), Cell(at.Y, side), Cell(at.Z, side), octant);
            ref var group = ref groups.At(key, out var known);
            if(!known) { group = sums.Count; sums.Add(Vector3.Zero); members.Add(0); }
            groupOf[v] = group;
            sums[group] += p;
            members[group]++;
        }
        // each group's member nearest its middle - of those with a kind, if any
        using var pick = new Rented<int>(sums.Count, -1);
        using var nearest = new Rented<float>(sums.Count);
        using var kinded = new Rented<bool>(sums.Count);
        for(var v = 0; v < n; v++) if(At(Kind, v, (byte)0) != NoKind) kinded[groupOf[v]] = true;
        for(var v = 0; v < n; v++) {
            var g = groupOf[v];
            if(kinded[g] && At(Kind, v, (byte)0) == NoKind) continue;
            var d = Vector3.DistanceSquared(rest[v], sums[g] / members[g]);
            if(pick[g] < 0 || d < nearest[g]) { pick[g] = v; nearest[g] = d; }
        }
        // the triangles between groups, each once
        var result = new SurfaceSource();
        using var index = new Rented<int>(sums.Count, -1);
        using var from = new PooledList<int>();
        using var made = new PooledMap<(int A, int B, int C), int>(count / 6);   // (each triangle left by its corners, and how many more are wound one way than the other)
        int Vertex(int g) {
            if(index[g] >= 0) return index[g];
            var v = pick[g];
            result.Rest.Add(Rest[v]);
            for(var k = 0; k < Slots; k++) {
                result.Bones.Add(At(Bones, v * Slots + k, (ushort)0));
                result.Weights.Add(At(Weights, v * Slots + k, (byte)0));
            }
            result.Kind.Add(At(Kind, v, (byte)0)); result.Area.Add(At(Area, v, (byte)0)); result.ArmSide.Add(At(ArmSide, v, (byte)255));
            result.OwnSkin.Add(At(OwnSkin, v, false)); result.Model.Add(At(Model, v, -1)); result.Point.Add(At(Point, v, -1));
            from.Add(v);
            return index[g] = result.Rest.Count - 1;
        }
        for(var t = 0; t < count; t += 3) {
            if(!Corner(t) || !Corner(t + 1) || !Corner(t + 2)) continue;
            int a = groupOf[Tri[t]], b = groupOf[Tri[t + 1]], c = groupOf[Tri[t + 2]];
            if(a == b || b == c || c == a) continue;
            // (its three groups from the smallest, and which way round: one key for all six orders)
            var (s, x, y) = b < a && b < c ? (b, c, a) : c < a && c < b ? (c, a, b) : (a, b, c);
            var key = (s, Math.Min(x, y), Math.Max(x, y));
            var way = x < y ? 1 : -1;
            made.At(key, out _) += way;
        }
        // each set of three groups once, the way most of its triangles go round: repeats are one, and one way round
        // against the other cancels out - a fold, where groups crowd (as round a pole: many thin triangles in one cube).
        // Kept as a sum, every edge stays as often one way round as the other: still closed (measured: dropping only the
        // repeats, or the triangles turned over, left a pole's fold open)
        foreach(var one in made.Entries) {
            var ((a, lo, hi), net) = (one.Key, one.Value);
            if(net > 0) result.AddTri(Vertex(a), Vertex(lo), Vertex(hi));
            else if(net < 0) result.AddTri(Vertex(a), Vertex(hi), Vertex(lo));
        }
        taken = from.ToArray();
        return result;
    }
}
