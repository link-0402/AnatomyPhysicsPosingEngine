using System.Numerics;

namespace Ape;

/// <summary>
/// A spot on a body's surface that lasts: it follows the pose exactly as the skin there does, and can be found
/// again on the body read after a change of clothes or race.
/// </summary>
public sealed class BodySpot {
    /// <summary>
    /// One bone's hold on the spot, in the bone's own frame. At is the middle of what it holds of the triangle's corners, so
    /// the spot goes where the skin there does even if the corners go with different bones. Place is the spot itself. Along
    /// and Across span the skin, Out leaves it.
    /// </summary>
    readonly record struct Hold(string Bone, int Index, float Weight, Vector3 At, Vector3 Place, Vector3 Along, Vector3 Across, Vector3 Out);

    readonly Hold[] holds;

    public BodyArea Area { get; }
    public BodySide Side { get; }
    public Cover Cover { get; }
    /// <summary>In the body's rest pose, model space.</summary>
    public Vector3 Rest { get; }
    public Vector3 RestFacing { get; }

    /// <summary>How many bones it goes with.</summary>
    public int BoneCount => holds.Length;
    /// <summary>One of them, an index into the body's bones. -1: that body lacks it.</summary>
    public int BoneAt(int i) => holds[i].Index;

    // The same weights on a pose with the bones in a different order.
    internal BodySpot? OnBones(IReadOnlyDictionary<string, int> bones) {
        var moved = Array.ConvertAll(holds, h => h with { Index = bones.GetValueOrDefault(h.Bone, -1) });
        return moved.Any(h => h.Index < 0) ? null : new(Area, Side, Cover, Rest, RestFacing, moved) { Inside = Inside };
    }

    BodySpot(BodyArea area, BodySide side, Cover cover, Vector3 rest, Vector3 facing, Hold[] holds) =>
        (Area, Side, Cover, Rest, RestFacing, this.holds) = (area, side, cover, rest, facing, holds);

    /// <summary>
    /// The spot at the given weights of a triangle's corners. The triangle is one of the body's own Corners, not one
    /// of its thinned surface.
    /// </summary>
    public static BodySpot On(CharacterBody body, int triangle, Vector3 bary) {
        int a = body.Corners[triangle * 3], b = body.Corners[triangle * 3 + 1], c = body.Corners[triangle * 3 + 2];
        var rest = body.Rest[a] * bary.X + body.Rest[b] * bary.Y + body.Rest[c] * bary.Z;
        var facing = Facing(body, a, b, c, bary);
        int near = bary.X >= bary.Y && bary.X >= bary.Z ? a : bary.Y >= bary.Z ? b : c;
        return new(body.Areas[near], body.Sides[near], body.Meshes[body.MeshOf(near)].Cover, rest, facing, Holds(body, rest, facing, Held(body, (a, bary.X), (b, bary.Y), (c, bary.Z))));
    }

    /// <summary>Halfway between two places on the skin, whatever they do, and so off it itself.</summary>
    internal static BodySpot Between(CharacterBody body, (int Triangle, Vector3 Bary) one, (int Triangle, Vector3 Bary) other, Vector3 facing) {
        var (a, b) = (On(body, one.Triangle, one.Bary), On(body, other.Triangle, other.Bary));
        var rest = (a.Rest + b.Rest) / 2;
        return new(a.Area, BodySide.Middle, a.Cover, rest, facing, Holds(body, rest, facing, Held(body, [.. Corners(one), .. Corners(other)]))) { Inside = true };

        (int, float)[] Corners((int Triangle, Vector3 Bary) p) =>
            [(body.Corners[p.Triangle * 3], p.Bary.X / 2), (body.Corners[p.Triangle * 3 + 1], p.Bary.Y / 2), (body.Corners[p.Triangle * 3 + 2], p.Bary.Z / 2)];
    }

    /// <summary>What each bone holds of these vertices, each counting by its share, and the middle of that.</summary>
    static IEnumerable<(int Bone, float Weight, Vector3 At)> Held(CharacterBody body, params ReadOnlySpan<(int Vertex, float Share)> vertices) {
        var held = new SortedDictionary<int, (float Weight, Vector3 Sum)>();
        foreach (var (vertex, share) in vertices)
            for (int k = vertex * CharacterBody.Slots; k < (vertex + 1) * CharacterBody.Slots; k++)
                if (body.SkinWeights[k] > 0 && share > 0) {
                    float weight = body.SkinWeights[k] * share / 255;
                    var (before, sum) = held.GetValueOrDefault(body.SkinBones[k]);
                    held[body.SkinBones[k]] = (before + weight, sum + body.Rest[vertex] * weight);
                }
        return held.Select(h => (h.Key, h.Value.Weight, h.Value.Sum / h.Value.Weight));
    }

    /// <summary>Not on the surface, so there is nothing to find again.</summary>
    internal bool Inside { get; init; }

    /// <summary>A place inside the body that goes with these bones by these weights.</summary>
    internal static BodySpot In(CharacterBody body, BodyArea area, BodySide side, Cover cover, Vector3 rest, Vector3 facing, SortedDictionary<int, float> weights) =>
        new(area, side, cover, rest, facing, Holds(body, rest, facing, weights.Select(w => (w.Key, w.Value, rest)))) { Inside = true };

    static Hold[] Holds(CharacterBody body, Vector3 rest, Vector3 facing, IEnumerable<(int Bone, float Weight, Vector3 At)> held) {
        var along = Vector3.Normalize(Vector3.Cross(facing, MathF.Abs(facing.X) < .6f ? Vector3.UnitX : Vector3.UnitY));
        var across = Vector3.Cross(facing, along);
        var holds = new List<Hold>();
        foreach (var (bone, weight, at) in held) {
            Matrix4x4.Invert(body.Bones[bone].Reference, out var local);
            holds.Add(new(body.Bones[bone].Name, bone, weight, Vector3.Transform(at, local), Vector3.Transform(rest, local),
                Vector3.TransformNormal(along, local), Vector3.TransformNormal(across, local), Vector3.TransformNormal(facing, local)));
        }
        return [.. holds];
    }

    /// <summary>
    /// The spot at a place picked on the body's thinned surface. Null for another body's surface or an invalid pick.
    /// </summary>
    public static BodySpot? On(CharacterBody body, SurfaceMesh surface, int triangle, Vector3 bary) {
        if (surface.BodyKey != body.SurfaceKey || (uint)triangle >= (uint)surface.TriCount) return null;
        int mesh = surface.Model[surface.Tri[triangle * 3]];
        if ((uint)mesh >= (uint)body.Meshes.Length) return null;
        return Near(body, surface.RestAt(triangle, bary), surface.NormalAt(triangle, bary), body.Meshes[mesh].Cover, .03f);
    }

    /// <summary>
    /// Where the spot is and faces with the body's bones at these places, model space, in the order of the body's
    /// bones.
    /// </summary>
    public (Vector3 At, Vector3 Facing) At(ReadOnlySpan<Matrix4x4> model) {
        Vector3 at = default, along = default, across = default, outward = default;
        float total = 0;
        foreach (var hold in holds) {
            if (hold.Index < 0) continue;
            ref readonly var bone = ref model[hold.Index];
            at += Vector3.Transform(hold.At, bone) * hold.Weight;
            along += Vector3.TransformNormal(hold.Along, bone) * hold.Weight;
            across += Vector3.TransformNormal(hold.Across, bone) * hold.Weight;
            outward += Vector3.TransformNormal(hold.Out, bone) * hold.Weight;
            total += hold.Weight;
        }
        // From two lines in the skin rather than from its normal, which a stretched bone would tilt. The normal
        // still tells the sides apart when a bone is mirrored.
        var facing = Vector3.Cross(along, across);
        if (Vector3.Dot(facing, outward) < 0) facing = -facing;
        return (at / total, facing.LengthSquared() > 0 ? Vector3.Normalize(facing) : RestFacing);
    }

    /// <summary>How much bigger than at rest what is there has become: the cube root of its bones' growth in volume.</summary>
    internal float Growth(ReadOnlySpan<Matrix4x4> model) {
        float sum = 0, total = 0;
        foreach (var hold in holds) {
            if (hold.Index < 0) continue;
            ref readonly var bone = ref model[hold.Index];
            float volume = Vector3.Dot(Vector3.TransformNormal(hold.Out, bone),
                Vector3.Cross(Vector3.TransformNormal(hold.Along, bone), Vector3.TransformNormal(hold.Across, bone)));
            sum += MathF.Cbrt(MathF.Abs(volume)) * hold.Weight;
            total += hold.Weight;
        }
        return sum / total;
    }

    /// <summary>
    /// The same spot on another body: the bones carry it over, then it goes to the nearest place there facing the
    /// same way, on the same cover if that is within reach (metres), else on any. Null if nothing is, and for the middle of a
    /// ball or a shaft's tip, which are measured anew.
    /// </summary>
    public BodySpot? Rebind(CharacterBody body, float reach = .03f) {
        var moved = Array.ConvertAll(holds, h => h with { Index = body.BoneNamed(h.Bone), At = h.Place });
        if (Inside || !moved.Any(h => h.Index >= 0)) return null;
        var (at, facing) = new BodySpot(Area, Side, Cover, Rest, RestFacing, moved)
            .At(Array.ConvertAll(body.Bones, b => b.Reference));
        return Near(body, at, facing, Cover, reach);
    }

    static BodySpot? Near(CharacterBody body, Vector3 at, Vector3 facing, Cover cover, float reach) {
        (int Triangle, Vector3 Bary, float Distance) same = (-1, default, reach), any = same;
        foreach (var mesh in body.Meshes) {
            bool own = mesh.Cover == cover;
            if (!own && mesh.Cover is Cover.Hair or Cover.Lashes or Cover.Eyes or Cover.Mouth) continue;
            ref var best = ref own ? ref same : ref any;
            for (int c = mesh.FirstCorner; c < mesh.FirstCorner + mesh.CornerCount; c += 3) {
                var (i, j, k) = (body.Corners[c], body.Corners[c + 1], body.Corners[c + 2]);
                var (p, q, r) = (body.Rest[i], body.Rest[j], body.Rest[k]);
                var low = Vector3.Min(p, Vector3.Min(q, r)) - new Vector3(best.Distance);
                var high = Vector3.Max(p, Vector3.Max(q, r)) + new Vector3(best.Distance);
                if (Vector3.Clamp(at, low, high) != at) continue;
                var bary = SurfaceMesh.ClosestOn(at, p, q, r);
                float distance = Vector3.Distance(at, p * bary.X + q * bary.Y + r * bary.Z);
                if (distance < best.Distance && Vector3.Dot(Facing(body, i, j, k, bary), facing) > 0) best = (c / 3, bary, distance);
            }
        }
        var found = same.Triangle >= 0 ? same : any;
        return found.Triangle >= 0 ? On(body, found.Triangle, found.Bary) : null;
    }

    // The skin's outward normal, from the triangle itself where the model has none.
    internal static Vector3 Facing(CharacterBody body, int a, int b, int c, Vector3 bary) {
        var facing = body.Normals[a] * bary.X + body.Normals[b] * bary.Y + body.Normals[c] * bary.Z;
        if (facing.LengthSquared() < 1e-8f) facing = Vector3.Cross(body.Rest[b] - body.Rest[a], body.Rest[c] - body.Rest[a]);
        return facing.LengthSquared() > 0 ? Vector3.Normalize(facing) : Vector3.UnitY;
    }
}
