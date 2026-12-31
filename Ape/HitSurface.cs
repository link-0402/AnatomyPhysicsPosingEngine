using System.Numerics;

namespace Ape;

/// <summary>
/// What a triangle of a HitSurface is. Bone: the one it follows most, an index into the body's bones, which tells a shaft from the
/// labia, both Groin. Sheet: too flat to have an inside, so it is met from both sides, as clothes always are.
/// </summary>
public readonly record struct HitPart(Cover Cover, BodyArea Area, BodySide Side, int Bone, bool Sheet) {
    // The inner side of a skirt is out in the open too, though it goes all the way round.
    internal bool TwoSided => Sheet || Cover == Cover.Cloth;
}

/// <summary>
/// Where a moving ball first touches the skin. Along: 0 to 1, how far on its path. At and Facing are model space. Facing is smooth and
/// points out of the body, on clothes and on a Sheet to the side the ball is on. Part is an index into HitSurface.Parts, Bary the
/// weights of the triangle's corners.
/// </summary>
public readonly record struct SkinHit(float Along, Vector3 At, Vector3 Facing, int Part, int Triangle, Vector3 Bary);

/// <summary>
/// A body's surface as something can fly against it: skin and everything worn, thinned, in patches that are posed only when something
/// comes near. Of one outfit, for everybody who wears it; PosedHits poses it. It holds nothing of the body. Never changed once made,
/// so any thread may read it, the arrays included: read them, don't write them.
/// </summary>
public sealed class HitSurface {
    const int Slots = CharacterBody.Slots;

    /// <summary>A few centimetres of surface: a ball round its vertices at rest, its bones, the one that carries most of it first, its vertices and its triangles.</summary>
    internal readonly record struct Patch(Vector3 Middle, float Radius, int FirstBone, int BoneCount, int FirstVertex, int VertexCount, int FirstTriangle, int TriangleCount);

    internal Patch[] Patches { get; }
    /// <summary>Per patch its bones, indices into Bones, and the most of any one vertex that each carries.</summary>
    internal ushort[] PatchBones { get; }
    internal float[] PatchMost { get; }

    // Per vertex. One that several patches use is there once for each.
    internal Vector3[] Rest { get; }
    internal Vector3[] Normals { get; }
    /// <summary>Where the vertex's holds begin, and one more at the end.</summary>
    internal int[] FirstHold { get; }
    /// <summary>A hold's bone, an index into Bones, and its weight. A vertex's weights are 255 together.</summary>
    internal ushort[] HoldBones { get; }
    internal byte[] HoldWeights { get; }

    /// <summary>Three a triangle, counted from its patch's first vertex. Wound so that they face out.</summary>
    internal ushort[] Corners { get; }
    /// <summary>Per triangle, an index into Parts.</summary>
    internal ushort[] PartOf { get; }

    /// <summary>From model space at rest into the bone's own, for each of Bones.</summary>
    internal Matrix4x4[] Undo { get; }

    /// <summary>The bones to pose for it, indices into the body's bones in rising order.</summary>
    public int[] Bones { get; }
    /// <summary>Everything its triangles are, each once.</summary>
    public HitPart[] Parts { get; }

    /// <summary>About how much memory it takes.</summary>
    internal long Bytes => Patches.Length * 40L + PatchBones.Length * 6L + Rest.Length * 28L + HoldBones.Length * 3L + PartOf.Length * 8L + Parts.Length * 12L + Bones.Length * 68L;

    /// <summary>Whom this is never made of: Lalafell and children.</summary>
    internal static bool Never(ushort race) => race / 100 is 11 or 12 || race % 100 == 4;

    /// <summary>
    /// The body without hair, body hair, lashes and eyes, with its vertices thinned to cells of this many metres, 0 for all of them.
    /// 10 to 170 ms, so on a background thread. Null: a Lalafell, a child, or nothing solid.
    /// </summary>
    public static HitSurface? From(CharacterBody body, float cell = .010f) {
        if (Never(body.Race)) return null;
        // As BodyShape has it: what follows a bone that isn't a place is nowhere.
        var sound = Array.ConvertAll(body.Bones, b => MathF.Abs(b.Reference.GetDeterminant()) is > 1e-9f and < 1e9f && b.Reference.Translation.Length() < 100);
        using var source = new SurfaceSource();
        // By each mesh's own run: in a body made of scratch the arrays go on with somebody else's.
        var at = new int[body.Vertices];
        Span<ushort> bones = stackalloc ushort[Slots];
        Span<byte> weights = stackalloc byte[Slots];
        for (int m = 0; m < body.Meshes.Length; m++) {
            var mesh = body.Meshes[m];
            if (mesh.Cover is Cover.Hair or Cover.Lashes or Cover.Eyes || BodyShape.Shell(mesh)) continue;
            for (int v = mesh.FirstVertex; v < mesh.FirstVertex + mesh.VertexCount; v++) {
                body.SkinBones.AsSpan(v * Slots, Slots).CopyTo(bones);
                body.SkinWeights.AsSpan(v * Slots, Slots).CopyTo(weights);
                // A model can name a bone in several slots of a vertex. From here on each is there once, with all it carries.
                for (int k = 1; k < Slots; k++) {
                    int same = bones[..k].IndexOf(bones[k]);
                    if (same >= 0) (weights[same], weights[k]) = ((byte)(weights[same] + weights[k]), 0);
                }
                at[v] = Follows(v) ? source.AddVertex(body.Rest[v], bones, weights, (byte)mesh.Cover, (byte)body.Areas[v], (byte)body.Sides[v], mesh.Cover == Cover.Skin, m, -1) : -1;
            }
            for (int c = mesh.FirstCorner; c < mesh.FirstCorner + mesh.CornerCount; c += 3) {
                var (i, j, k) = (at[body.Corners[c]], at[body.Corners[c + 1]], at[body.Corners[c + 2]]);
                if (i >= 0 && j >= 0 && k >= 0) source.AddTri(i, j, k);
            }
        }
        using var small = cell > 0 ? source.Decimate(cell) : null;
        var surface = SurfaceMesh.Build(small ?? source, b => {
            var rest = body.Bones[b].Reference;
            return (rest.Translation, Matrix4x4.Decompose(rest, out _, out var turn, out _) ? turn : Quaternion.Identity);
        });
        return surface.TriCount > 0 ? new(body, surface) : null;

        bool Follows(int v) {
            for (int k = v * Slots; k < (v + 1) * Slots; k++)
                if (body.SkinWeights[k] > 0 && !sound[body.SkinBones[k]]) return false;
            return true;
        }
    }

    HitSurface(CharacterBody body, SurfaceMesh mesh) {
        var used = new SortedSet<int>();
        foreach (int v in mesh.Tri)
            for (int k = v * Slots; k < (v + 1) * Slots; k++)
                if (mesh.Weights[k] > 0) used.Add(mesh.Bones[k]);
        Bones = [.. used];
        Undo = Array.ConvertAll(Bones, b => Matrix4x4.Invert(body.Bones[b].Reference, out var undo) ? undo : default);
        var place = new Dictionary<int, ushort>();
        foreach (int b in Bones) place[b] = (ushort)place.Count;

        List<Vector3> rest = [], normals = [];
        List<int> first = [];
        List<ushort> holdBones = [], corners = [], partOf = [], patchBones = [];
        List<byte> holdWeights = [];
        List<float> patchMost = [];
        var parts = new Dictionary<HitPart, ushort>();
        var patches = new List<Patch>();
        // The patch's own vertices, and per bone the most it carries of one and what it carries of all.
        var own = new Dictionary<int, ushort>();
        var share = new SortedDictionary<ushort, (float Most, float All)>();
        foreach (var triangles in mesh.PatchTris) {
            own.Clear();
            share.Clear();
            var (firstVertex, firstTriangle) = (rest.Count, partOf.Count);
            var (low, high) = (new Vector3(float.PositiveInfinity), new Vector3(float.NegativeInfinity));
            foreach (int t in triangles) {
                for (int c = t * 3; c < t * 3 + 3; c++) {
                    int v = mesh.Tri[c];
                    if (!own.TryGetValue(v, out ushort index)) {
                        own[v] = index = checked((ushort)own.Count);
                        rest.Add(mesh.Rest[v]);
                        normals.Add(mesh.Normal[v]);
                        first.Add(holdBones.Count);
                        (low, high) = (Vector3.Min(low, mesh.Rest[v]), Vector3.Max(high, mesh.Rest[v]));
                        for (int k = v * Slots; k < (v + 1) * Slots; k++) {
                            byte weight = mesh.Weights[k];
                            if (weight == 0) continue;
                            ushort bone = place[mesh.Bones[k]];
                            holdBones.Add(bone);
                            holdWeights.Add(weight);
                            var (most, all) = share.GetValueOrDefault(bone);
                            share[bone] = (MathF.Max(most, weight / 255f), all + weight);
                        }
                    }
                    corners.Add(index);
                }
                int a = mesh.Tri[t * 3];
                var part = new HitPart(body.Meshes[mesh.Model[a]].Cover, (BodyArea)mesh.Area[a], (BodySide)mesh.ArmSide[a], mesh.MainBone(a), mesh.TriSheet[t]);
                if (!parts.TryGetValue(part, out ushort number)) parts[part] = number = checked((ushort)parts.Count);
                partOf.Add(number);
            }
            var middle = (low + high) / 2;
            float radius = 0;
            for (int v = firstVertex; v < rest.Count; v++) radius = MathF.Max(radius, Vector3.Distance(middle, rest[v]));
            patches.Add(new(middle, radius, patchBones.Count, share.Count, firstVertex, own.Count, firstTriangle, triangles.Length));
            foreach (var (bone, (most, _)) in share.OrderByDescending(s => s.Value.All)) {
                patchBones.Add(bone);
                patchMost.Add(most);
            }
        }
        first.Add(holdBones.Count);
        (Rest, Normals, FirstHold, HoldBones, HoldWeights) = ([.. rest], [.. normals], [.. first], [.. holdBones], [.. holdWeights]);
        (Corners, PartOf, Patches, PatchBones, PatchMost) = ([.. corners], [.. partOf], [.. patches], [.. patchBones], [.. patchMost]);
        Parts = new HitPart[parts.Count];
        foreach (var (part, number) in parts) Parts[number] = part;
    }

    /// <summary>Which of Parts can be hit, for PosedHits.Hit. Made once for a surface and kept by the caller.</summary>
    public bool[] Where(Func<HitPart, bool> take) => Array.ConvertAll(Parts, part => take(part));

    /// <summary>
    /// The bones that carry the place hit, indices into the body's bones, by their share, the largest first. All shares together are 1.
    /// How many went into the span: 24 always fit, and of a shorter one the smallest are left out. None for a hit this surface can't
    /// have had, as one kept from the surface before it.
    /// </summary>
    public int Holding(in SkinHit hit, Span<(int Bone, float Weight)> into) {
        if ((uint)hit.Triangle >= PartOf.Length || PartOf[hit.Triangle] != hit.Part) return 0;
        Span<(int Bone, float Weight)> all = stackalloc (int, float)[3 * Slots];
        int count = 0, patch = PatchOf(hit.Triangle);
        for (int c = 0; c < 3; c++) {
            if (!(hit.Bary[c] > 0)) continue;
            int v = Patches[patch].FirstVertex + Corners[hit.Triangle * 3 + c];
            for (int k = FirstHold[v]; k < FirstHold[v + 1]; k++) {
                int bone = Bones[HoldBones[k]], i = 0;
                while (i < count && all[i].Bone != bone) i++;
                if (i == count) all[count++] = (bone, 0);
                all[i].Weight += HoldWeights[k] / 255f * hit.Bary[c];
            }
        }
        all = all[..count];
        all.Sort(static (a, b) => a.Weight != b.Weight ? b.Weight.CompareTo(a.Weight) : a.Bone.CompareTo(b.Bone));
        count = Math.Min(count, into.Length);
        all[..count].CopyTo(into);
        return count;
    }

    /// <summary>The patch a triangle is in.</summary>
    internal int PatchOf(int triangle) {
        int low = 0, high = Patches.Length - 1;
        while (low < high) {
            int middle = (low + high + 1) / 2;
            if (Patches[middle].FirstTriangle <= triangle) low = middle;
            else high = middle - 1;
        }
        return low;
    }
}
