using System.Numerics;

namespace Ape;

/// <summary>Parent is a bone index, or -1. Reference maps bone space to rest model space.</summary>
public readonly record struct Bone(string Name, int Parent, Matrix4x4 Reference);
public readonly record struct Influence(int Bone, float Weight);
public readonly record struct Triangle(int A, int B, int C);
public enum Layer { Skin, Clothing }
public enum Region { Body, Arm, Hand }

/// <summary>Closed solid, ignored sheet, two-sided thin sheet, or sheet backed by a fan to BackVertex.</summary>
public enum PieceMode { Closed, Ignore, Barrier, BodySurface }

/// <summary>One labelled mesh piece. BackVertex is a skinned model vertex behind a BodySurface sheet.</summary>
public readonly record struct Piece(string Label, PieceMode Mode = PieceMode.Closed,
    Layer Layer = Layer.Skin, Region Region = Region.Body, int BackVertex = -1);

/// <summary>One immutable rig and mesh generation. Reuse across poses. Indices are zero based.</summary>
public sealed partial class BodyData {
    readonly Bone[] bones;
    readonly Matrix4x4[] inverseBind;
    readonly int[] boneRegions;
    readonly PieceSplit?[] splits;
    readonly Vector3[] positions;
    // Vertex v has influences first[v] to first[v + 1].
    readonly Influence[] influences;
    readonly int[] first;
    readonly Piece[] pieces;
    readonly Triangle[][] faces;
    readonly bool[] reliable;

    public ReadOnlySpan<Bone> Bones => bones;
    /// <summary>Caller-defined mask region of each bone. The default assigns every bone to zero.</summary>
    public ReadOnlySpan<int> BoneRegions => boneRegions;
    internal ReadOnlySpan<Matrix4x4> InverseBind => inverseBind;
    internal ReadOnlySpan<RegionMesh> Regions(int piece) => Split(piece).Regions;
    // Made when first asked for: a body that is only joined to another never is. Two threads at once make the same.
    internal PieceSplit Split(int piece) => splits[piece] ??= pieces[piece].Mode == PieceMode.Ignore ? new([], []) :
        RegionSplit.Build(this, faces[piece], pieces[piece].Mode, reliable[piece]);
    public ReadOnlySpan<Vector3> Positions => positions;
    public ReadOnlySpan<Piece> Pieces => pieces;
    public ReadOnlySpan<Influence> Weights(int vertex) => influences.AsSpan(first[vertex]..first[vertex + 1]);
    /// <summary>Includes a backed sheet's fan. Region caps are stored separately from this source mesh.</summary>
    public ReadOnlySpan<Triangle> Faces(int piece) => faces[piece];
    /// <summary>Static validation only. The caller must supply simple solids without self-intersections.</summary>
    public bool Reliable(int piece) => reliable[piece];

    public BodyData(Bone[] bones, Vector3[] positions, Influence[][] weights, Piece[] pieces, Triangle[][] faces,
        int[]? boneRegions = null) : this(bones, positions, [.. weights.SelectMany(w => w)], Starts(weights), pieces, faces, boneRegions, false) { }

    /// <summary>The same with all weights in one list: vertex v has influences first[v] to first[v + 1]. The two arrays are the body's from now on.</summary>
    public BodyData(Bone[] bones, Vector3[] positions, Influence[] influences, int[] first, Piece[] pieces, Triangle[][] faces,
        int[]? boneRegions = null) : this(bones, positions, influences, first, pieces, faces, boneRegions, false) { }

    static int[] Starts(Influence[][] weights) {
        var first = new int[weights.Length + 1];
        for (int v = 0; v < weights.Length; v++) first[v + 1] = first[v] + weights[v].Length;
        return first;
    }

    // Another's rig, vertices and weights with faces of its own, as one piece.
    BodyData(BodyData from, Triangle[] all) {
        (bones, inverseBind, boneRegions, positions, first) = (from.bones, from.inverseBind, from.boneRegions, from.positions, from.first);
        (hands, apart) = (from.hands, from.apart ?? from);
        influences = from.influences;
        for (int v = 0; v < positions.Length; v++) Balance(ref influences, first[v], first[v + 1], influences == from.influences);
        (pieces, faces, reliable, splits) = ([new("body")], [all], [all.Length > 0], new PieceSplit[1]);
        _ = Split(0);
    }

    // The weights of a vertex made to add up to one. Shared ones are copied before the first that changes.
    static void Balance(ref Influence[] all, int from, int to, bool shared) {
        double sum = 0;
        for (int k = from; k < to; k++) sum += all[k].Weight;
        for (int k = from; k < to; k++) {
            float weight = (float)(all[k].Weight / sum);
            if (weight == all[k].Weight) continue;
            if (shared) all = (Influence[])all.Clone();
            shared = false;
            all[k] = all[k] with { Weight = weight };
        }
    }

    BodyData(Bone[] bones, Vector3[] positions, Influence[] influences, int[] first, Piece[] pieces, Triangle[][] faces,
        int[]? boneRegions, bool joined) {
        if (bones.Length == 0 || first.Length != positions.Length + 1 || first[0] != 0 || first[^1] != influences.Length || pieces.Length != faces.Length)
            throw new ArgumentException("Expected a rig, weights per vertex and triangles per piece.");

        this.bones = (Bone[])bones.Clone();
        if (boneRegions != null && boneRegions.Length != bones.Length)
            throw new ArgumentException("Expected one region ID per bone.", nameof(boneRegions));
        this.boneRegions = boneRegions == null ? new int[bones.Length] : (int[])boneRegions.Clone();
        inverseBind = new Matrix4x4[bones.Length];
        splits = new PieceSplit[pieces.Length];
        this.positions = (Vector3[])positions.Clone();
        this.pieces = (Piece[])pieces.Clone();
        (this.influences, this.first) = (influences, first);
        this.faces = new Triangle[faces.Length][];
        reliable = new bool[pieces.Length];
        for (int i = 0; i < bones.Length; i++) {
            if (!ValidTransform(bones[i].Reference))
                throw new ArgumentException("Invalid reference transform.");
            Matrix4x4.Invert(bones[i].Reference, out inverseBind[i]);
            inverseBind[i].M44 = 1;
            int parent = bones[i].Parent;
            for (int depth = 1; parent != -1; depth++) {
                if ((uint)parent >= bones.Length || depth >= bones.Length)
                    throw new ArgumentException("Invalid bone hierarchy.");
                parent = bones[parent].Parent;
            }
        }
        for (int i = 0; i < positions.Length; i++) {
            if (!float.IsFinite(positions[i].LengthSquared()))
                throw new ArgumentException("Invalid rest position.");
            double sum = 0;
            foreach (var w in Weights(i)) {
                if ((uint)w.Bone >= bones.Length || !(w.Weight >= 0))
                    throw new ArgumentException("Invalid bone weight.");
                sum += w.Weight;
            }
            if (!(sum > 0 && double.IsFinite(sum)))
                throw new ArgumentException("Missing bone weights.");
            Balance(ref influences, first[i], first[i + 1], false);
        }
        for (int i = 0; i < pieces.Length; i++) {
            var triangles = this.faces[i] = (Triangle[])faces[i].Clone();
            foreach (var t in triangles)
                if ((uint)t.A >= positions.Length || (uint)t.B >= positions.Length || (uint)t.C >= positions.Length)
                    throw new ArgumentException("Invalid triangle index.");
            reliable[i] = joined ? triangles.Length > 0 : Validate(pieces[i], ref this.faces[i]);
            if (joined) _ = Split(i);
        }
    }

    bool Validate(Piece piece, ref Triangle[] triangles) {
        if (triangles.Length == 0 || !Enum.IsDefined(piece.Mode)) return false;
        if (piece.Mode == PieceMode.BodySurface) {
            if ((uint)piece.BackVertex >= positions.Length) return false;
            // Only cap a single boundary loop. Joining unrelated rims to one point
            // would invent an interior between layers of clothing.
            Dictionary<int, int> rim = [];
            using var edges = Edges(triangles);
            foreach (var edge in edges.Entries) {
                var ((a, b), count) = (edge.Key, edge.Value);
                if (count == (2, 0)) continue;
                if (count.Count != 1 || !rim.TryAdd(count.Balance > 0 ? a : b, count.Balance > 0 ? b : a))
                    return false;
            }
            if (rim.Count < 3) return false;
            var fan = new List<Triangle>();
            int first = rim.Keys.First(), current = first;
            while (rim.Remove(current, out int next)) {
                fan.Add(new(next, current, piece.BackVertex));
                current = next;
            }
            if (current != first || rim.Count != 0) return false;
            triangles = [.. triangles, .. fan];
        }
        foreach (var t in triangles) {
            var a = positions[t.A];
            if (!(Vector3.Cross(positions[t.B] - a, positions[t.C] - a).LengthSquared() > 0)) return false;
        }
        return piece.Mode == PieceMode.Barrier || Oriented(triangles, positions);
    }

    /// <summary>
    /// The sign of a solid comes from its generalized winding number, so holes and edges of more than
    /// two faces are allowed. Two faces on one edge must run it in opposite directions: a flipped patch
    /// would pull the winding number across the inside or outside band. Vertices at one rest position
    /// count as one, so a rendering seam cannot hide such a patch.
    /// </summary>
    internal static bool Oriented(Triangle[] triangles, Vector3[] positions) {
        using PooledMap<Vector3, int> first = new(triangles.Length);
        using PooledList<Triangle> welded = new(triangles.Length);
        foreach (var t in triangles) welded.Add(new(One(t.A), One(t.B), One(t.C)));
        using var edges = Edges(welded.Span);
        foreach (ref readonly var edge in edges.Entries) if (edge.Value is { Count: 2, Balance: not 0 }) return false;
        return true;

        int One(int vertex) {
            ref int one = ref first.At(positions[vertex], out bool known);
            return known ? one : one = vertex;
        }
    }

    internal static PooledMap<(int, int), (int Count, int Balance)> Edges(ReadOnlySpan<Triangle> triangles) {
        PooledMap<(int, int), (int Count, int Balance)> edges = new(triangles.Length * 3 / 2);
        foreach (var t in triangles) {
            Add(t.A, t.B);
            Add(t.B, t.C);
            Add(t.C, t.A);
        }
        return edges;

        void Add(int a, int b) {
            ref var edge = ref edges.At(a < b ? (a, b) : (b, a), out _);
            edge = (edge.Count + 1, edge.Balance + (a < b ? 1 : -1));
        }
    }

    internal static bool ValidTransform(Matrix4x4 m) {
        float determinant = m.GetDeterminant();
        return m.M14 == 0 && m.M24 == 0 && m.M34 == 0 && m.M44 == 1 &&
            determinant != 0 && float.IsFinite(determinant) &&
            float.IsFinite(m.M41) && float.IsFinite(m.M42) && float.IsFinite(m.M43);
    }
}
