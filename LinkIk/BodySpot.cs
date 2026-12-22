using System.Numerics;

namespace LinkIk;

/// <summary>
/// A spot on a body's surface that lasts: it follows the pose exactly as the skin there does, and can be found
/// again on the body read after a change of clothes or race.
/// </summary>
public sealed class BodySpot {
    /// <summary>
    /// One bone's hold on the spot, in the bone's own frame. Along and Across span the skin, Out leaves it.
    /// </summary>
    readonly record struct Hold(string Bone, int Index, float Weight, Vector3 At, Vector3 Along, Vector3 Across, Vector3 Out);

    readonly Hold[] holds;

    public BodyArea Area { get; }
    public BodySide Side { get; }
    public Cover Cover { get; }
    /// <summary>In the body's rest pose, model space.</summary>
    public Vector3 Rest { get; }
    public Vector3 RestFacing { get; }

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
        var along = Vector3.Normalize(Vector3.Cross(facing, MathF.Abs(facing.X) < .6f ? Vector3.UnitX : Vector3.UnitY));
        var across = Vector3.Cross(facing, along);

        var weights = new SortedDictionary<int, float>();
        foreach (var (vertex, share) in new[] { (a, bary.X), (b, bary.Y), (c, bary.Z) })
            for (int k = vertex * CharacterBody.Slots; k < (vertex + 1) * CharacterBody.Slots; k++)
                if (body.SkinWeights[k] > 0 && share > 0)
                    weights[body.SkinBones[k]] = weights.GetValueOrDefault(body.SkinBones[k]) + body.SkinWeights[k] * share / 255;
        var holds = new List<Hold>();
        foreach (var (bone, weight) in weights) {
            Matrix4x4.Invert(body.Bones[bone].Reference, out var local);
            holds.Add(new(body.Bones[bone].Name, bone, weight, Vector3.Transform(rest, local),
                Vector3.TransformNormal(along, local), Vector3.TransformNormal(across, local), Vector3.TransformNormal(facing, local)));
        }
        int near = bary.X >= bary.Y && bary.X >= bary.Z ? a : bary.Y >= bary.Z ? b : c;
        return new(body.Areas[near], body.Sides[near], body.Meshes[body.MeshOf(near)].Cover, rest, facing, [.. holds]);
    }

    /// <summary>
    /// The spot at a place picked on the body's surface, whose triangles are not the body's own. Null only for a
    /// surface of another body.
    /// </summary>
    public static BodySpot? On(CharacterBody body, SurfaceMesh surface, int triangle, Vector3 bary) =>
        Near(body, surface.RestAt(triangle, bary), surface.NormalAt(triangle, bary), body.Meshes[surface.Model[surface.Tri[triangle * 3]]].Cover, .03f);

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

    /// <summary>
    /// The same spot on another body: the bones carry it over, then it goes to the nearest place there facing the
    /// same way, on the same cover if that is within reach (metres), else on any. Null if nothing is.
    /// </summary>
    public BodySpot? Rebind(CharacterBody body, float reach = .03f) {
        var moved = Array.ConvertAll(holds, h => h with { Index = body.BoneNamed(h.Bone) });
        if (!moved.Any(h => h.Index >= 0)) return null;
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
    static Vector3 Facing(CharacterBody body, int a, int b, int c, Vector3 bary) {
        var facing = body.Normals[a] * bary.X + body.Normals[b] * bary.Y + body.Normals[c] * bary.Z;
        if (facing.LengthSquared() < 1e-8f) facing = Vector3.Cross(body.Rest[b] - body.Rest[a], body.Rest[c] - body.Rest[a]);
        return facing.LengthSquared() > 0 ? Vector3.Normalize(facing) : Vector3.UnitY;
    }
}
