using System.Numerics;

namespace Ape;

/// <summary>A character's skin as a surface (<see cref="Build"/> once per skin read, in the background). Every array is
/// read only after the build; <see cref="HitAt"/> and <see cref="Closest"/> keep nothing, <see cref="Flood"/> keeps its
/// own scratch under a lock - any thread may call them.</summary>
public sealed class SurfaceMesh {
    internal object? BodyKey;
    public const int Slots = SurfaceSource.Slots;
    public const float WeldDistance = 0.0001f;   // (m: vertices this near at rest are one)
    public const float SheetVolume = 0.02f;      // (a piece holding less than this times its area^1.5 is flat: its winding's kept)
    public const float PatchSize = 0.09f;        // (m: a patch is the surface following one bone within a cube this big, in that bone's space)

    // per vertex, as many as the source had (triangles never use one of them that had broken data)
    public Vector3[] Rest = Array.Empty<Vector3>();
    public Vector3[] Normal = Array.Empty<Vector3>();     // outward, from the turned triangles round it (area-weighted); zero: in no triangle
    public ushort[] Bones = Array.Empty<ushort>();         // Slots a vertex
    public byte[] Weights = Array.Empty<byte>();           // Slots a vertex (0: unused)
    public byte[] Kind = Array.Empty<byte>(), Area = Array.Empty<byte>(), ArmSide = Array.Empty<byte>();
    public bool[] OwnSkin = Array.Empty<bool>();
    public int[] Model = Array.Empty<int>(), Point = Array.Empty<int>();
    public int[] Weld = Array.Empty<int>();                // the first vertex at its rest position facing its way (itself, if none came before it) - see WeldSides
    public int[] FirstTri = Array.Empty<int>();            // a triangle using it (or another vertex welded to it), -1 none
    public int[] Piece = Array.Empty<int>();               // its connected piece, -1 none
    // per triangle: its corners, wound so their normal (b - a) x (c - a) points out - a piece with Sign -1 had its
    // triangles turned over at the build (nothing walks from triangle to triangle: the triangles over each edge, and
    // each triangle's piece, are only kept while building - PieceOf for the piece)
    public int[] Tri = Array.Empty<int>();                 // 3 a triangle
    internal bool[] TriSheet = Array.Empty<bool>();        // its own piece's Sheet, also where two pieces share a corner (PieceOf goes by the corner)
    // per piece
    public sbyte[] Sign = Array.Empty<sbyte>();            // -1: its winding pointed in (turned over at the build)
    public bool[] Sheet = Array.Empty<bool>();             // too flat to tell: its winding kept as it was
    // patches (for culling): each patch's bone, middle and reach in that
    // bone's rest space, its triangles and their vertices; each bone's patches and a ball round all of them; and what
    // follows no bone that's known
    public (int Bone, Vector3 Local, float Radius)[] Patches = Array.Empty<(int, Vector3, float)>();
    public int[][] PatchTris = Array.Empty<int[]>(), PatchVerts = Array.Empty<int[]>();
    public int[][] BonePatches = Array.Empty<int[]>();
    public (Vector3 Local, float Radius)[] BoneBalls = Array.Empty<(Vector3, float)>();
    public int[] LooseTris = Array.Empty<int>(), LooseVerts = Array.Empty<int>();
    public int Dropped;                                    // the source's triangles left out (corners out of range, at one spot, no area)
    public int Backs;                                      // ...and those of two-sided cloth's backs (FindBacks)

    // each welded vertex's neighbours over the triangles' edges: Links[LinkStart[v] .. LinkStart[v + 1]]
    private int[] linkStart = Array.Empty<int>(), links = Array.Empty<int>();
    private readonly object floodLock = new();
    private readonly PriorityQueue<int, float> floodQueue = new();
    private float[]? floodDistance;
    private int[]? floodSeen;
    private int floodRound;

    internal ReadOnlySpan<int> LinksOf(int v) => links.AsSpan(linkStart[v]..linkStart[v + 1]);
    public int TriCount => Tri.Length / 3;
    public int PieceCount => Sign.Length;

    private static bool Finite(Vector3 v) => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);

    private static T[] Copy<T>(PooledList<T> list, int count, T missing) where T : unmanaged {
        var array = new T[count];
        for(var i = 0; i < count; i++) array[i] = i < list.Count ? list[i] : missing;
        return array;
    }

    /// <summary>The surface of a character's skin. <paramref name="boneRest"/>: a bone's rest position and turn (model
    /// space), null if not known (its triangles then go in no patch). Broken data (indices past the vertices, positions
    /// not finite, lists of different lengths) is left out, never thrown on.</summary>
    public static SurfaceMesh Build(SurfaceSource source, Func<int, (Vector3 At, Quaternion Turn)?> boneRest) {
        var m = new SurfaceMesh();
        var n = source.Rest.Count;
        m.Rest = source.Rest.ToArray();
        m.Bones = new ushort[n * Slots];
        m.Weights = new byte[n * Slots];
        for(var i = 0; i < n * Slots && i < source.Bones.Count && i < source.Weights.Count; i++) { m.Bones[i] = source.Bones[i]; m.Weights[i] = source.Weights[i]; }
        m.Kind = Copy(source.Kind, n, (byte)0);
        m.Area = Copy(source.Area, n, (byte)0);
        m.ArmSide = Copy(source.ArmSide, n, (byte)255);
        m.OwnSkin = Copy(source.OwnSkin, n, false);
        m.Model = Copy(source.Model, n, -1);
        m.Point = Copy(source.Point, n, -1);
        using var spots = new Rented<int>(n);
        WeldAll(m.Rest, spots.Span);
        ReadOnlySpan<int> spot = spots.Span;
        // the triangles: none with a corner out of range or not finite, none with two corners at one spot, none without area
        using var kept = new PooledList<int>(source.Tri.Count);
        for(var t = 0; t + 2 < source.Tri.Count; t += 3) {
            int a = source.Tri[t], b = source.Tri[t + 1], c = source.Tri[t + 2];
            if((uint)a >= (uint)n || (uint)b >= (uint)n || (uint)c >= (uint)n) { m.Dropped++; continue; }
            if(spot[a] == spot[b] || spot[b] == spot[c] || spot[c] == spot[a]) { m.Dropped++; continue; }
            var cross = Vector3.Cross(m.Rest[b] - m.Rest[a], m.Rest[c] - m.Rest[a]);
            if(!(cross.LengthSquared() > 1e-20f)) { m.Dropped++; continue; }   // (also not finite)
            kept.Add(a); kept.Add(b); kept.Add(c);
        }
        m.Tri = kept.ToArray();
        m.Weld = WeldSides(m.Rest, m.Tri, spot);
        var count = m.TriCount;
        // the edges, by the welded vertices at their ends: the ones in a row after sorting are one edge
        using var allKeys = new Rented<long>(count * 3);
        using var allIds = new Rented<int>(count * 3);
        var keys = allKeys.Span;
        var ids = allIds.Span;
        for(var e = 0; e < keys.Length; e++) {
            int wa = m.Weld[m.Tri[e]], wb = m.Weld[m.Tri[e - e % 3 + (e % 3 + 1) % 3]];
            keys[e] = ((long)Math.Min(wa, wb) << 32) | (uint)Math.Max(wa, wb);
            ids[e] = e;
        }
        keys.Sort(ids);
        // the connected pieces: triangles joined over every edge they share
        using var up = new Rented<int>(count);
        for(var t = 0; t < count; t++) up[t] = t;
        int Root(int t) {
            while(up[t] != t) { up[t] = up[up[t]]; t = up[t]; }
            return t;
        }
        for(var s = 0; s < keys.Length;) {
            var e = s + 1;
            while(e < keys.Length && keys[e] == keys[s]) e++;
            for(var i = s + 1; i < e; i++) { int ra = Root(ids[s] / 3), rb = Root(ids[i] / 3); if(ra != rb) up[rb] = ra; }
            s = e;
        }
        using var pieceOfTri = new Rented<int>(count);
        var triPiece = pieceOfTri.Span;
        using var pieceOf = new Rented<int>(count, -1);
        var pieces = 0;
        for(var t = 0; t < count; t++) {
            var root = Root(t);
            if(pieceOf[root] < 0) pieceOf[root] = pieces++;
            triPiece[t] = pieceOf[root];
        }
        // each piece turned out as a whole: its signed volume about its own middle (the sum of area * normal * (the
        // triangle's middle - the piece's) is three times it, positive with the normals pointing out)
        var area = new double[pieces];
        var middle = new Vector3[pieces];
        for(var t = 0; t < count; t++) {
            var (a, b, c) = m.Corners(t);
            var size = Vector3.Cross(b - a, c - a).Length() * 0.5f;
            area[triPiece[t]] += size;
            middle[triPiece[t]] += (a + b + c) / 3 * size;
        }
        for(var p = 0; p < pieces; p++) middle[p] = area[p] > 0 ? middle[p] / (float)area[p] : Vector3.Zero;
        var volume = new double[pieces];
        for(var t = 0; t < count; t++) {
            var (a, b, c) = m.Corners(t);
            var p = triPiece[t];
            volume[p] += Vector3.Dot(Vector3.Cross(b - a, c - a) * 0.5f, (a + b + c) / 3 - middle[p]) / 3.0;
        }
        // two-sided cloth's backs left out, the pieces numbered anew
        if(FindBacks(m.Tri, spot, triPiece, count, volume) is { } back) {
            // Filter the sorted edges while ids still address the original triangles.
            int edges = 0;
            for(var i = 0; i < keys.Length; i++)
                if(!back[triPiece[ids[i] / 3]]) keys[edges++] = keys[i];
            keys = keys[..edges];
            var number = new int[pieces];
            var some = 0;
            for(var p = 0; p < pieces; p++) {
                if(back[p]) continue;
                (area[some], volume[some]) = (area[p], volume[p]);
                number[p] = some++;
            }
            pieces = some;
            some = 0;
            for(var t = 0; t < count; t++) {
                if(back[triPiece[t]]) continue;
                for(var k = 0; k < 3; k++) m.Tri[some * 3 + k] = m.Tri[t * 3 + k];
                triPiece[some++] = number[triPiece[t]];
            }
            m.Backs = count - some;
            count = some;
            Array.Resize(ref m.Tri, count * 3);
        }
        m.Sign = new sbyte[pieces];
        m.Sheet = new bool[pieces];
        for(var p = 0; p < pieces; p++) {
            m.Sheet[p] = Math.Abs(volume[p]) <= SheetVolume * Math.Pow(area[p], 1.5);
            m.Sign[p] = (sbyte)(m.Sheet[p] || volume[p] > 0 ? 1 : -1);
        }
        m.TriSheet = new bool[count];
        for(var t = 0; t < count; t++) {
            m.TriSheet[t] = m.Sheet[triPiece[t]];
            if(m.Sign[triPiece[t]] < 0) (m.Tri[t * 3 + 1], m.Tri[t * 3 + 2]) = (m.Tri[t * 3 + 2], m.Tri[t * 3 + 1]);
        }
        // normals: each welded vertex's from the turned triangles round it, weighted by their area; a triangle at each vertex
        using var sum = new Rented<Vector3>(n);
        m.FirstTri = new int[n];
        Array.Fill(m.FirstTri, -1);
        using var weldTri = new Rented<int>(n, -1);
        for(var t = 0; t < count; t++) {
            var (a, b, c) = m.Corners(t);
            var cross = Vector3.Cross(b - a, c - a);
            for(var k = 0; k < 3; k++) {
                var v = m.Tri[t * 3 + k];
                sum[m.Weld[v]] += cross;
                if(m.FirstTri[v] < 0) m.FirstTri[v] = t;
                if(weldTri[m.Weld[v]] < 0) weldTri[m.Weld[v]] = t;
            }
        }
        m.Normal = new Vector3[n];
        m.Piece = new int[n];
        for(var v = 0; v < n; v++) {
            var s = sum[m.Weld[v]];
            m.Normal[v] = s.LengthSquared() > 1e-30f ? Vector3.Normalize(s) : Vector3.Zero;
            if(m.FirstTri[v] < 0) m.FirstTri[v] = weldTri[m.Weld[v]];
            m.Piece[v] = m.FirstTri[v] >= 0 ? triPiece[m.FirstTri[v]] : -1;
        }
        // the walk's links: each edge once, both ways
        using var linkCount = new Rented<int>(n + 1);
        for(var s = 0; s < keys.Length;) {
            var e = s + 1;
            while(e < keys.Length && keys[e] == keys[s]) e++;
            linkCount[(int)(keys[s] >> 32)]++;
            linkCount[(int)(keys[s] & 0xffffffff)]++;
            s = e;
        }
        m.linkStart = new int[n + 1];
        for(var v = 0; v < n; v++) m.linkStart[v + 1] = m.linkStart[v] + linkCount[v];
        m.links = new int[m.linkStart[n]];
        using var fill = new Rented<int>(n);
        m.linkStart.AsSpan(0, n).CopyTo(fill.Span);
        for(var s = 0; s < keys.Length;) {
            var e = s + 1;
            while(e < keys.Length && keys[e] == keys[s]) e++;
            int a = (int)(keys[s] >> 32), b = (int)(keys[s] & 0xffffffff);
            m.links[fill[a]++] = b;
            m.links[fill[b]++] = a;
            s = e;
        }
        m.MakePatches(boneRest);
        return m;
    }

    /// <summary>The vertices at one spot (<paramref name="spot"/>: WeldAll) welded only as far as they face alike, by the
    /// triangles as wound. Two-sided cloth is two layers at the same spots, one facing out and one in: welded over both, a
    /// vertex's normal was what the two left of each other - any way at all - and a hand sliding along such a sleeve was
    /// turned round from spot to spot (measured on a shirt: 77 degrees each 5 mm).</summary>
    private static int[] WeldSides(Vector3[] rest, int[] tri, ReadOnlySpan<int> spot) {
        const float opposite = -0.5f;   // (past 120 degrees: the other side of the cloth, not a sharp edge's copies)
        var n = rest.Length;
        using var facing = new Rented<Vector3>(n);
        for(var t = 0; t < tri.Length; t += 3) {
            var cross = Vector3.Cross(rest[tri[t + 1]] - rest[tri[t]], rest[tri[t + 2]] - rest[tri[t]]);
            for(var k = 0; k < 3; k++) facing[tri[t + k]] += cross;
        }
        for(var v = 0; v < n; v++) if(facing[v].LengthSquared() > 1e-30f) facing[v] = Vector3.Normalize(facing[v]);
        var weld = new int[n];
        using var next = new Rented<int>(n);   // (the first vertices of the sides at one spot, one after the other)
        for(var v = 0; v < n; v++) {
            weld[v] = v;
            next[v] = -1;
            if(spot[v] == v) continue;
            var best = spot[v];
            for(var w = best; w >= 0; w = next[w]) if(Vector3.Dot(facing[v], facing[w]) > Vector3.Dot(facing[v], facing[best])) best = w;
            if(Vector3.Dot(facing[v], facing[best]) > opposite) weld[v] = best;
            else (next[v], next[spot[v]]) = (next[spot[v]], v);
        }
        return weld;
    }

    /// <summary>Which pieces are only the back of two-sided cloth: nearly all their triangles lie on another piece's, wound
    /// the other way. That other piece alone is the cloth. Of two that are each other's back the one wound in goes (the
    /// smaller <paramref name="volume"/>). Null: none.</summary>
    private static bool[]? FindBacks(int[] tri, ReadOnlySpan<int> spot, ReadOnlySpan<int> triPiece, int count, double[] volume) {
        const float nearly = 0.8f;   // (a layer thinned out by itself doesn't meet the other everywhere: 96% on a sleeve)
        using var ways = new Rented<sbyte>(count);
        // (the triangles at the same three spots, in a ring: each knows the next)
        using var ring = new Rented<int>(count);
        using var keys = new Rented<(int, int, int)>(count);
        using var order3 = new Rented<int>(count);
        var size = new int[volume.Length];
        for(var t = 0; t < count; t++) {
            int a = spot[tri[t * 3]], b = spot[tri[t * 3 + 1]], c = spot[tri[t * 3 + 2]];
            var (s, x, y) = b < a && b < c ? (b, c, a) : c < a && c < b ? (c, a, b) : (a, b, c);
            ways[t] = (sbyte)(x < y ? 1 : -1);
            keys[t] = (s, Math.Min(x, y), Math.Max(x, y));
            order3[t] = t;
            size[triPiece[t]]++;
        }
        keys.Span.Sort(order3.Span);
        for(var s = 0; s < count;) {
            var e = s + 1;
            while(e < count && keys[e] == keys[s]) e++;
            for(var i = s; i < e; i++) ring[order3[i]] = order3[i + 1 < e ? i + 1 : s];
            s = e;
        }
        var order = new int[volume.Length];
        for(var p = 0; p < order.Length; p++) order[p] = p;
        Array.Sort((double[])volume.Clone(), order);
        // (each piece's triangles that aren't alone at their spots, one after the other)
        var firstOf = new int[volume.Length];
        Array.Fill(firstOf, -1);
        using var nextOf = new Rented<int>(count);
        for(var t = 0; t < count; t++) if(ring[t] != t) (nextOf[t], firstOf[triPiece[t]]) = (firstOf[triPiece[t]], t);
        bool[]? back = null;
        foreach(var p in order) {
            var covered = 0;
            for(var t = firstOf[p]; t >= 0; t = nextOf[t])
                for(var other = ring[t]; other != t; other = ring[other])
                    if(ways[other] != ways[t] && triPiece[other] != p && back?[triPiece[other]] != true) { covered++; break; }
            if(covered >= nearly * size[p]) (back ??= new bool[volume.Length])[p] = true;
        }
        return back;
    }

    // (a grid of cells as big as the weld distance: a vertex near one before it is in its cell or one next to it. They're kept
    // by blocks of 16 cells a side, as those 27 cells mostly lie in one block: one look instead of 27, for each of 190,000 vertices)
    internal static void WeldAll(ReadOnlySpan<Vector3> rest, Span<int> weld) {
        var n = rest.Length;
        using var nexts = new Rented<int>(n);
        using var lasts = new Rented<int>((int)BitOperations.RoundUpToPowerOf2((uint)n + 1), -1);   // (each block's last vertex. Blocks may share a place: each vertex's own cell is looked at)
        var places = lasts.Length - 1;
        var next = nexts.Span;
        var last = lasts.Span;
        static int Cell(float x) => (int)MathF.Floor(Math.Clamp(x / WeldDistance, -1e9f, 1e9f));
        int Block(int x, int y, int z) => (int)(((uint)x * 73856093u ^ (uint)y * 19349663u ^ (uint)z * 83492791u) * 2654435769u >> 7) & places;
        for(var v = 0; v < n; v++) {
            weld[v] = v;
            var p = rest[v];
            if(!Finite(p)) continue;
            int cx = Cell(p.X), cy = Cell(p.Y), cz = Cell(p.Z);
            // (of several near it: the one in the first cell, x before y before z, and there the last)
            int found = -1, order = 27;
            for(var x = (cx - 1) >> 4; x <= (cx + 1) >> 4; x++)
                for(var y = (cy - 1) >> 4; y <= (cy + 1) >> 4; y++)
                    for(var z = (cz - 1) >> 4; z <= (cz + 1) >> 4; z++)
                        for(var w = last[Block(x, y, z)]; w >= 0; w = next[w]) {
                            if(Vector3.DistanceSquared(rest[w], p) > WeldDistance * WeldDistance) continue;
                            int dx = Cell(rest[w].X) - cx + 1, dy = Cell(rest[w].Y) - cy + 1, dz = Cell(rest[w].Z) - cz + 1;
                            if(dx is < 0 or > 2 || dy is < 0 or > 2 || dz is < 0 or > 2) continue;
                            var at = dx * 9 + dy * 3 + dz;
                            if(at < order || at == order && w > found) (found, order) = (w, at);
                        }
            if(found >= 0) { weld[v] = found; continue; }
            ref var head = ref last[Block(cx >> 4, cy >> 4, cz >> 4)];
            (next[v], head) = (head, v);
        }
    }

    /// <summary>A triangle's corners at rest.</summary>
    public (Vector3 A, Vector3 B, Vector3 C) Corners(int tri) => (Rest[Tri[tri * 3]], Rest[Tri[tri * 3 + 1]], Rest[Tri[tri * 3 + 2]]);

    /// <summary>The spot at <paramref name="bary"/> (the corners' weights) on a triangle, at rest.</summary>
    public Vector3 RestAt(int tri, Vector3 bary) => Rest[Tri[tri * 3]] * bary.X + Rest[Tri[tri * 3 + 1]] * bary.Y + Rest[Tri[tri * 3 + 2]] * bary.Z;

    /// <summary>The outward facing at <paramref name="bary"/> on a triangle, at rest: its corners' normals blended.</summary>
    public Vector3 NormalAt(int tri, Vector3 bary) {
        var n = Normal[Tri[tri * 3]] * bary.X + Normal[Tri[tri * 3 + 1]] * bary.Y + Normal[Tri[tri * 3 + 2]] * bary.Z;
        return n.LengthSquared() > 1e-12f ? Vector3.Normalize(n) : FaceNormal(tri);
    }

    /// <summary>A triangle's own outward facing, at rest.</summary>
    public Vector3 FaceNormal(int tri) {
        var (a, b, c) = Corners(tri);
        return UnitFace(Vector3.Cross(b - a, c - a), Vector3.UnitY);
    }

    // A cross product scales with the triangle's area. A few square millimetres still give a direction.
    private static Vector3 UnitFace(Vector3 cross, Vector3 fallback) =>
        cross.LengthSquared() > 1e-30f ? Vector3.Normalize(cross) : fallback;

    /// <summary>The facing from the posed corners' blended normals and the triangle's cross product.
    /// Zero if neither gives a direction.</summary>
    public Vector3 PosedNormal(int tri, Vector3 blended, Vector3 cross) {
        // At a welded vertex the first triangle can be a tiny fold facing into the body.
        // On a sheet the side clicked depends on the winding, even at the edge of a strap.
        if(blended.LengthSquared() >= 1e-8f && (!TriSheet[tri] || Vector3.Dot(blended, cross) >= 0))
            return Vector3.Normalize(blended);
        return UnitFace(cross, Vector3.Zero);
    }

    /// <summary>A triangle's piece (its first corner's).</summary>
    public int PieceOf(int tri) => Piece[Tri[tri * 3]];

    /// <summary>The corner of a triangle weighted most at <paramref name="bary"/> (a vertex index).</summary>
    public int NearestCorner(int tri, Vector3 bary) =>
        Tri[tri * 3 + (bary.X >= bary.Y && bary.X >= bary.Z ? 0 : bary.Y >= bary.Z ? 1 : 2)];

    /// <summary>The bone a vertex follows most, -1 none.</summary>
    public int MainBone(int vertex) {
        var best = -1;
        var most = 0;
        for(var k = 0; k < Slots; k++) {
            var w = Weights[vertex * Slots + k];
            if(w > most) { most = w; best = Bones[vertex * Slots + k]; }
        }
        return best;
    }

    // the patches: each triangle goes with the bone its corners follow most, in a cube of that bone's rest space
    private void MakePatches(Func<int, (Vector3 At, Quaternion Turn)?> boneRest) {
        var boneCount = 0;
        for(var i = 0; i < Weights.Length; i++) if(Weights[i] > 0) boneCount = Math.Max(boneCount, Bones[i] + 1);
        var restAt = new Vector3[boneCount];
        var undo = new Quaternion[boneCount];
        var known = new bool[boneCount];
        for(var b = 0; b < boneCount; b++) {
            if(boneRest(b) is not { } rest || !Finite(rest.At)) continue;
            var turn = rest.Turn;
            if(!float.IsFinite(turn.X + turn.Y + turn.Z + turn.W) || turn.LengthSquared() < 1e-12f) continue;
            known[b] = true;
            restAt[b] = rest.At;
            undo[b] = Quaternion.Inverse(Quaternion.Normalize(turn));
        }
        Vector3 Local(int bone, Vector3 p) => Vector3.Transform(p - restAt[bone], undo[bone]);
        var weight = new float[boneCount];
        var index = new Dictionary<(int, int, int, int), int>();
        var bones = new List<int>();
        using var patchOf = new Rented<int>(TriCount, -1);
        var sizes = new List<int>();
        using var loose = new PooledList<int>();
        for(var t = 0; t < TriCount; t++) {
            var main = -1;
            var most = 0f;
            for(var pass = 0; pass < 2; pass++)
                for(var k = 0; k < 3; k++) {
                    var v = Tri[t * 3 + k];
                    for(var s = 0; s < Slots; s++) {
                        var w = Weights[v * Slots + s];
                        if(w == 0) continue;
                        var b = Bones[v * Slots + s];
                        if(pass == 0) weight[b] += w;
                        else {
                            if(weight[b] > most) { most = weight[b]; main = b; }
                            weight[b] = 0;
                        }
                    }
                }
            // (each bone's sum is looked at on its first slot in the second pass, then cleared - the first bone of the
            // most wins)
            if(main < 0 || !known[main]) { loose.Add(t); continue; }
            var (a, bb, c) = Corners(t);
            var local = Local(main, (a + bb + c) / 3);
            if(!Finite(local)) { loose.Add(t); continue; }
            var key = (main, (int)MathF.Floor(local.X / PatchSize), (int)MathF.Floor(local.Y / PatchSize), (int)MathF.Floor(local.Z / PatchSize));
            if(!index.TryGetValue(key, out var patch)) { index[key] = patch = bones.Count; bones.Add(main); sizes.Add(0); }
            patchOf[t] = patch;
            sizes[patch]++;
        }
        // each patch's vertices (each once), middle and reach
        using var seen = new Rented<int>(Rest.Length, -1);
        using var verts = new PooledList<int>();
        Patches = new (int, Vector3, float)[bones.Count];
        PatchTris = new int[bones.Count][];
        for(var p = 0; p < bones.Count; p++) (PatchTris[p], sizes[p]) = (new int[sizes[p]], 0);
        for(var t = 0; t < TriCount; t++) if(patchOf[t] is >= 0 and var p) PatchTris[p][sizes[p]++] = t;
        PatchVerts = new int[bones.Count][];
        var members = new int[bones.Count];
        for(var p = 0; p < bones.Count; p++) {
            verts.Clear();
            foreach(var t in PatchTris[p])
                for(var k = 0; k < 3; k++) { var v = Tri[t * 3 + k]; if(seen[v] != p) { seen[v] = p; verts.Add(v); } }
            var bone = bones[p];
            var middle = Vector3.Zero;
            foreach(var v in verts.Span) middle += Local(bone, Rest[v]);
            middle /= Math.Max(verts.Count, 1);
            var reach = 0f;
            foreach(var v in verts.Span) reach = MathF.Max(reach, Vector3.Distance(Local(bone, Rest[v]), middle));
            Patches[p] = (bone, middle, reach);
            PatchVerts[p] = verts.ToArray();
            members[p] = verts.Count;
        }
        LooseTris = loose.ToArray();
        verts.Clear();
        foreach(var t in LooseTris)
            for(var k = 0; k < 3; k++) { var v = Tri[t * 3 + k]; if(seen[v] != -2) { seen[v] = -2; verts.Add(v); } }
        LooseVerts = verts.ToArray();
        // each bone's patches, and a ball round all of them
        var ofBone = new List<int>?[boneCount];
        var middles = new Vector3[boneCount];
        var counts = new int[boneCount];
        for(var p = 0; p < Patches.Length; p++) {
            var b = Patches[p].Bone;
            (ofBone[b] ??= new List<int>()).Add(p);
            middles[b] += Patches[p].Local * members[p];
            counts[b] += members[p];
        }
        BonePatches = new int[boneCount][];
        BoneBalls = new (Vector3, float)[boneCount];
        for(var b = 0; b < boneCount; b++) {
            BonePatches[b] = ofBone[b]?.ToArray() ?? Array.Empty<int>();
            if(counts[b] == 0) continue;
            var middle = middles[b] / counts[b];
            var reach = 0f;
            foreach(var p in BonePatches[b]) reach = MathF.Max(reach, Vector3.Distance(Patches[p].Local, middle) + Patches[p].Radius);
            BoneBalls[b] = (middle, reach);
        }
    }

    private static float Cross2(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;

    /// <summary>
    /// The triangle under <paramref name="at"/> on the screen nearest the camera, of <paramref name="tris"/>. Each vertex's
    /// spot on the screen, its distance from the camera and whether it's on the screen at all are in
    /// <paramref name="screen"/>, <paramref name="depth"/> and <paramref name="ok"/> (by vertex; only the corners of
    /// <paramref name="tris"/> are read). A triangle with a corner not on the screen is passed over, and so is one
    /// <paramref name="opaque"/> says no to (asked only of a triangle that would be the nearest yet). The hit's weights
    /// are the corners' on the screen, its depth blended by them. Allocates nothing.
    /// </summary>
    public bool HitAt(Vector2 at, ReadOnlySpan<int> tris, Vector2[] screen, float[] depth, bool[] ok, Func<int, bool>? opaque,
        out int tri, out Vector3 bary, out float hitDepth) {
        const float edge = 1e-5f;   // (a spot right on an edge between two triangles is in both - never in neither)
        tri = -1;
        bary = default;
        hitDepth = float.MaxValue;
        var count = (uint)TriCount;
        var corners = Tri;
        foreach(var t in tris) {
            if((uint)t >= count) continue;
            int a = corners[t * 3], b = corners[t * 3 + 1], c = corners[t * 3 + 2];
            if(!ok[a] || !ok[b] || !ok[c]) continue;
            Vector2 pa = screen[a], pb = screen[b], pc = screen[c];
            if(at.X < MathF.Min(pa.X, MathF.Min(pb.X, pc.X)) || at.X > MathF.Max(pa.X, MathF.Max(pb.X, pc.X)) ||
               at.Y < MathF.Min(pa.Y, MathF.Min(pb.Y, pc.Y)) || at.Y > MathF.Max(pa.Y, MathF.Max(pb.Y, pc.Y))) continue;
            var size = Cross2(pb - pa, pc - pa);
            if(MathF.Abs(size) < 1e-6f) continue;   // (edge on: nothing to hit)
            var wa = Cross2(pb - at, pc - at) / size;
            var wb = Cross2(pc - at, pa - at) / size;
            var wc = 1 - wa - wb;
            if(wa < -edge || wb < -edge || wc < -edge) continue;
            var d = wa * depth[a] + wb * depth[b] + wc * depth[c];
            if(!(d < hitDepth)) continue;
            if(opaque != null && !opaque(t)) continue;
            tri = t;
            hitDepth = d;
            wa = MathF.Max(wa, 0); wb = MathF.Max(wb, 0); wc = MathF.Max(wc, 0);
            var all = wa + wb + wc;
            bary = new Vector3(wa, wb, wc) / all;
        }
        return tri >= 0;
    }

    /// <summary>The point of <paramref name="tris"/> nearest <paramref name="p"/>, with the corners where they are now
    /// (<paramref name="now"/>, by vertex): the triangle, its corners' weights there and how far it is. Only triangles
    /// <paramref name="take"/> says yes to (all: null). Allocates nothing.</summary>
    public bool Closest(Vector3 p, ReadOnlySpan<int> tris, Vector3[] now, Func<int, bool>? take, out int tri, out Vector3 bary, out float distance) {
        tri = -1;
        bary = default;
        var best = float.MaxValue;
        var reach = float.MaxValue;   // (the nearest yet: a triangle whose box is further off than that is passed over)
        var count = (uint)TriCount;
        var corners = Tri;
        foreach(var t in tris) {
            if((uint)t >= count) continue;
            Vector3 a = now[corners[t * 3]], b = now[corners[t * 3 + 1]], c = now[corners[t * 3 + 2]];
            if(p.X + reach < MathF.Min(a.X, MathF.Min(b.X, c.X)) || p.X - reach > MathF.Max(a.X, MathF.Max(b.X, c.X)) ||
               p.Y + reach < MathF.Min(a.Y, MathF.Min(b.Y, c.Y)) || p.Y - reach > MathF.Max(a.Y, MathF.Max(b.Y, c.Y)) ||
               p.Z + reach < MathF.Min(a.Z, MathF.Min(b.Z, c.Z)) || p.Z - reach > MathF.Max(a.Z, MathF.Max(b.Z, c.Z))) continue;
            var w = ClosestOn(p, a, b, c);
            var d = Vector3.DistanceSquared(p, a * w.X + b * w.Y + c * w.Z);
            if(!(d < best)) continue;
            if(take != null && !take(t)) continue;
            best = d;
            reach = MathF.Sqrt(d);
            tri = t;
            bary = w;
        }
        distance = tri >= 0 ? MathF.Sqrt(best) : float.MaxValue;
        return tri >= 0;
    }

    // (the weights of the point of a triangle nearest p: Ericson, Real-Time Collision Detection 5.1.5)
    internal static Vector3 ClosestOn(Vector3 p, Vector3 a, Vector3 b, Vector3 c) {
        Vector3 ab = b - a, ac = c - a, ap = p - a;
        float d1 = Vector3.Dot(ab, ap), d2 = Vector3.Dot(ac, ap);
        if(d1 <= 0 && d2 <= 0) return new Vector3(1, 0, 0);
        var bp = p - b;
        float d3 = Vector3.Dot(ab, bp), d4 = Vector3.Dot(ac, bp);
        if(d3 >= 0 && d4 <= d3) return new Vector3(0, 1, 0);
        var vc = d1 * d4 - d3 * d2;
        if(vc <= 0 && d1 >= 0 && d3 <= 0) { var v = d1 / (d1 - d3); return new Vector3(1 - v, v, 0); }
        var cp = p - c;
        float d5 = Vector3.Dot(ab, cp), d6 = Vector3.Dot(ac, cp);
        if(d6 >= 0 && d5 <= d6) return new Vector3(0, 0, 1);
        var vb = d5 * d2 - d1 * d6;
        if(vb <= 0 && d2 >= 0 && d6 <= 0) { var w = d2 / (d2 - d6); return new Vector3(1 - w, 0, w); }
        var va = d3 * d6 - d5 * d4;
        if(va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { var w = (d4 - d3) / (d4 - d3 + (d5 - d6)); return new Vector3(0, 1 - w, w); }
        var all = va + vb + vc;
        if(!(MathF.Abs(all) > 1e-30f)) return new Vector3(1, 0, 0);
        float vv = vb / all, ww = vc / all;
        return new Vector3(1 - vv - ww, vv, ww);
    }

    /// <summary>
    /// The vertices reached from the spot at <paramref name="bary"/> on <paramref name="tri"/> by walking along the
    /// triangles' edges (at rest, over welded vertices) no further than <paramref name="reach"/>, nearest first - one
    /// vertex for each spot (the first at it, <see cref="Weld"/>). A vertex <paramref name="takeVertex"/> says no to is
    /// not walked onto, nor past. The far side of a thin part, or a lining, is only reached round its edge.
    /// <paramref name="vertices"/> is cleared first.
    /// </summary>
    public void Flood(int tri, Vector3 bary, float reach, Func<int, bool>? takeVertex, List<int> vertices) {
        vertices.Clear();
        if(tri < 0 || tri >= TriCount || !(reach >= 0)) return;
        lock(floodLock) {
            var distance = floodDistance ??= new float[Rest.Length];
            var seen = floodSeen ??= new int[Rest.Length];
            if(++floodRound == int.MaxValue) { Array.Clear(seen); floodRound = 1; }
            var round = floodRound;
            var queue = floodQueue;
            queue.Clear();
            void Step(int v, float d) {
                if(d > reach || seen[v] == round && distance[v] <= d) return;
                if(takeVertex != null && !takeVertex(v)) return;
                seen[v] = round;
                distance[v] = d;
                queue.Enqueue(v, d);
            }
            var start = RestAt(tri, bary);
            for(var k = 0; k < 3; k++) { var v = Weld[Tri[tri * 3 + k]]; Step(v, Vector3.Distance(start, Rest[v])); }
            while(queue.TryDequeue(out var v, out var d)) {
                if(d > distance[v]) continue;   // (reached again by a shorter way after this was queued - or already taken)
                distance[v] = -1;
                vertices.Add(v);
                for(var l = linkStart[v]; l < linkStart[v + 1]; l++) {
                    var w = links[l];
                    if(seen[w] == round && distance[w] < 0) continue;
                    Step(w, d + Vector3.Distance(Rest[v], Rest[w]));
                }
            }
        }
    }

    /// <summary>
    /// A flood (<see cref="Flood"/>: nearest first) thinned to at most <paramref name="most"/> vertices, evenly over its
    /// whole reach: every so many taken, from the nearest on - so as much of its far edge is left as of its middle (the
    /// nearest <paramref name="most"/> alone would leave the hand's far side with no skin under it). In place; allocates nothing.
    /// </summary>
    public static void Thin(List<int> vertices, int most) {
        if(most <= 0) { vertices.Clear(); return; }
        if(vertices.Count <= most) return;
        var step = (double)vertices.Count / most;
        var kept = 0;
        for(var k = 0; k < most; k++) vertices[kept++] = vertices[(int)(k * step)];
        vertices.RemoveRange(kept, vertices.Count - kept);
    }

    /// <summary>
    /// Which way a hand landing on a triangle faces, against the surface's outward there: +1 along it, -1 against. A closed
    /// piece's outward is its outside, whatever side of it was clicked (the body: one closed piece, measured). A sheet's
    /// winding says nothing (hair cards, overlays, a lined garment's thin shell: their files' normals agree 70 to 90%), so
    /// it's the side away from the body (<see cref="OpenSide"/>), whatever side was clicked: a hand never lies on it from inside.
    /// Where that can't be told, the side clicked (<paramref name="side"/>, as <c>SurfaceHit.Side</c>: +1 its outside, -1 its
    /// inside) - or, with none (0), the side <paramref name="toward"/> points to from the spot (the way to the shoulder the arm
    /// comes from) against <paramref name="facing"/>, the surface's outward there (as posed, both in one space).
    /// </summary>
    public int LandingSign(int tri, int side, Vector3 facing, Vector3 toward) {
        var piece = (uint)tri < (uint)TriCount ? PieceOf(tri) : -1;
        if(piece < 0 || piece >= Sheet.Length || !Sheet[piece]) return 1;
        var open = OpenSide(tri);
        if(Math.Abs(open) >= 3) return Math.Sign(open);
        if(side != 0) return side > 0 ? 1 : -1;
        if(open != 0) return Math.Sign(open);
        return Vector3.Dot(facing, toward) < 0 ? -1 : 1;
    }

    /// <summary>
    /// Which side of a triangle is outside the body, by everything round it at rest: above 0 the side it's wound to, below
    /// the other, up to 9 the surer (under 3: not clear). Shorts with an outer layer and a lining joined at the hems, and no skin under them, have no
    /// inside by their winding: the two cancel. But from the inside a line crosses an odd number of walls on its way out,
    /// from the outside none or an even number - layers close together being one wall. Nine lines, each way, are asked, as
    /// some leave through a leg's or the waist's opening. The first call on a surface makes the balls it looks through.
    /// </summary>
    public int OpenSide(int tri) {
        const float wall = 0.015f;   // (m: cloth, its lining and the skin under it are one wall)
        if((uint)tri >= (uint)TriCount) return 0;
        var (order, balls) = lineBalls ??= MakeLineBalls();
        var (a, b, c) = Corners(tri);
        var at = (a + b + c) / 3;
        var normal = FaceNormal(tri);
        var u = Vector3.Normalize(Vector3.Cross(normal, MathF.Abs(normal.Y) < 0.9f ? Vector3.UnitY : Vector3.UnitX));
        var v = Vector3.Cross(normal, u);
        var hits = new List<float>();
        var score = 0;
        for(var k = 0; k < 9; k++) {
            // (the normal, then a ring 35 degrees off it, turned off the straight so no line runs along a mesh's rows)
            var (sin, cos) = MathF.SinCos(0.3f + k * MathF.PI / 4);
            var way = k == 8 ? normal : Vector3.Normalize(normal + 0.7f * (u * cos + v * sin));
            hits.Clear();
            for(var p = 0; p < balls.Length; p++) {
                var (middle, radius) = balls[p];
                if(Vector3.Cross(middle - at, way).LengthSquared() > radius) continue;
                var end = Math.Min((p + 1) * BallTris, order.Length);
                for(var i = p * BallTris; i < end; i++) if(order[i] != tri && Crosses(at, way, order[i], out var along)) hits.Add(along);
            }
            hits.Sort();
            int ahead = 0, behind = 0;
            var last = 0f;
            foreach(var d in hits) if(d > 0) { if(d - last > wall) ahead++; last = d; }
            last = 0;
            for(var i = hits.Count - 1; i >= 0; i--) if(hits[i] < 0) { if(last - hits[i] > wall) behind++; last = hits[i]; }
            score += (behind & 1) - (ahead & 1);
        }
        return score;
    }

    private const int BallTris = 16;
    private sealed record LineBalls(int[] Order, (Vector3 Middle, float RadiusSquared)[] Balls);
    private LineBalls? lineBalls;   // (the triangles patch by patch, and a ball round every 16 of them at rest)

    private LineBalls MakeLineBalls() {
        var order = PatchTris.SelectMany(t => t).Concat(LooseTris).ToArray();
        var balls = new (Vector3, float)[(order.Length + BallTris - 1) / BallTris];
        for(var p = 0; p < balls.Length; p++) {
            Vector3 low = new(float.MaxValue), high = new(float.MinValue);
            foreach(var t in order.AsSpan(p * BallTris, Math.Min(BallTris, order.Length - p * BallTris)))
                for(var k = 0; k < 3; k++) (low, high) = (Vector3.Min(low, Rest[Tri[t * 3 + k]]), Vector3.Max(high, Rest[Tri[t * 3 + k]]));
            balls[p] = ((low + high) / 2, Vector3.DistanceSquared(low, high) / 4 + 1e-8f);
        }
        return new(order, balls);
    }

    // (where the whole line through a spot, both ways, crosses a triangle at rest: Moller and Trumbore)
    internal bool Crosses(Vector3 at, Vector3 way, int tri, out float along) {
        along = 0;
        var (a, b, c) = Corners(tri);
        Vector3 ab = b - a, ac = c - a, h = Vector3.Cross(way, ac);
        var det = Vector3.Dot(ab, h);
        if(MathF.Abs(det) < 1e-12f) return false;
        var s = at - a;
        var u = Vector3.Dot(s, h) / det;
        if(!(u >= 0 && u <= 1)) return false;
        var q = Vector3.Cross(s, ab);
        var v = Vector3.Dot(way, q) / det;
        if(!(v >= 0 && u + v <= 1)) return false;
        along = Vector3.Dot(ac, q) / det;
        return true;
    }

    /// <summary>
    /// A landing the arm can't reach (too near its shoulder): of the spots round it - <paramref name="along"/> how far each
    /// is from it along the surface (the landing itself first, at 0), <paramref name="fromShoulder"/> how far from the
    /// shoulder - the nearest one <paramref name="reaches"/> says yes to. The landing's own first; then ring by ring,
    /// <paramref name="ring"/> wide, out to <paramref name="most"/>, in each the spot furthest from the shoulder (the one
    /// likeliest to reach, a tie the first) - one test a ring, so at most 1 + most / ring (<paramref name="tests"/>: how many
    /// were). -1: none does. The same spots give the same answer.
    /// </summary>
    public static int NearestReached(ReadOnlySpan<float> along, ReadOnlySpan<float> fromShoulder, float ring, float most, Func<int, bool> reaches, out int tests) {
        tests = 0;
        if(along.Length == 0 || along.Length != fromShoulder.Length || !(ring > 0)) return -1;
        tests++;
        if(reaches(0)) return 0;
        var rings = (int)MathF.Ceiling(most / ring);
        for(var k = 1; k <= rings; k++) {
            float low = (k - 1) * ring, high = MathF.Min(k * ring, most);
            var best = -1;
            for(var i = 1; i < along.Length; i++) {
                if(!(along[i] > low && along[i] <= high)) continue;
                if(best < 0 || fromShoulder[i] > fromShoulder[best]) best = i;
            }
            if(best < 0) continue;
            tests++;
            if(reaches(best)) return best;
        }
        return -1;
    }

    /// <summary>About how much memory the surface holds (bytes).</summary>
    public long Bytes {
        get {
            long bytes = Rest.Length * 24L + Bones.Length * 2L + Weights.Length + Kind.Length * 3L + OwnSkin.Length +
                         (Model.Length + Point.Length + Weld.Length + FirstTri.Length + Piece.Length) * 4L +
                         Tri.Length * 4L + Sign.Length + Sheet.Length +
                         Patches.Length * 24L + BoneBalls.Length * 16L + (LooseTris.Length + LooseVerts.Length) * 4L +
                         (linkStart.Length + links.Length) * 4L;
            foreach(var list in PatchTris) bytes += 24 + list.Length * 4L;
            foreach(var list in PatchVerts) bytes += 24 + list.Length * 4L;
            foreach(var list in BonePatches) bytes += 24 + list.Length * 4L;
            if(floodDistance != null) bytes += floodDistance.Length * 8L;
            return bytes;
        }
    }
}
