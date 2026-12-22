using System.Diagnostics;
using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// One body for a surface: whose it is (any number the caller tells bodies apart by, an object index say), its skin, each of the skin's bones as
/// posed (model space, row vectors, in the skin's order; all zero for a bone the pose lacks, see <see cref="ContactSkin.Pose(PoseRig, MotionTransform[])"/>),
/// its model space to the world with its scale, and the bones whose triangles stay out (a dragged limb's, <see cref="LimbBones.Names"/>).
/// </summary>
public sealed record ContactBody(int Actor, ContactSkin Skin, Matrix4x4[] Pose, Matrix4x4 World, IReadOnlySet<string>? Exclude = null);

/// <summary>
/// One body's part of a build: the vertices skinned, the triangles kept, and the triangles dropped because a corner's main bone isn't in the
/// pose or an edge is longer than <see cref="SurfaceBuilder.MaxEdge"/>.
/// </summary>
public readonly record struct SurfaceBodyStats(int Skinned, int Kept, int MissingBone, int LongEdge);

/// <summary>What a build did with each body (in their order), and its stages' times in milliseconds.</summary>
public sealed record SurfaceBuildStats(IReadOnlyList<SurfaceBodyStats> Bodies, double SkinMs, double GridMs, double OuterMs);

/// <summary>
/// Builds a <see cref="BodySurface"/> from any number of bodies, each with its own pose and place in the world, the posed one and its partners
/// alike: a vertex is the weighted blend of its bones' joints (linear blend skinning), back from the bone's place at rest, then its pose, then
/// the body's world. A build can be trimmed to a sphere: only vertices whose bone with the most weight lies within the radius (plus
/// <see cref="BoneMargin"/>, judged by the bones' posed places before any skinning) are skinned, a triangle with a corner on an excluded bone
/// stays out, and so does a triangle whose skinned corners all lie outside the radius. So does one with a corner whose main bone the pose lacks
/// (nothing says where it is) or an edge over <see cref="MaxEdge"/> (a stretched or broken mesh). The skinning runs on several threads. Pure.
/// </summary>
public static class SurfaceBuilder
{
    /// <summary>How far past the radius a bone may lie and still have its vertices skinned: a vertex can sit this far from its bone.</summary>
    public const float BoneMargin = 0.15f;

    /// <summary>The longest edge a posed triangle may have, metres; a body's are millimetres to a few centimetres.</summary>
    public const float MaxEdge = 0.5f;

    private const int Chunk = 4096;

    /// <summary>The bodies whole, their outer layer worked out as queries need it.</summary>
    public static BodySurface Build(params IReadOnlyList<ContactBody> bodies) => Build(bodies, Vector3.Zero, float.PositiveInfinity, false, out _);

    /// <param name="radius">The sphere around <paramref name="centre"/> (world space) to keep, metres; infinity keeps everything.</param>
    /// <param name="outerLayer">Also work out now every triangle's outer-layer flag and the bodies' winding numbers (otherwise queries work them out as they need them).</param>
    public static BodySurface Build(IReadOnlyList<ContactBody> bodies, Vector3 centre, float radius, bool outerLayer, out SurfaceBuildStats stats)
    {
        var watch = Stopwatch.StartNew();
        var trimmed = float.IsFinite(radius);
        var boneReach = (radius + BoneMargin) * (radius + BoneMargin);
        var boneTable = new Dictionary<string, int>(StringComparer.Ordinal);
        var boneNames = new List<string>();
        var plans = new List<Plan>();
        var total = 0;
        foreach (var body in bodies)
        {
            var skin = body.Skin;
            var count = skin.Bones.Length;
            if (body.Pose.Length != count)
                throw new ArgumentException("A body's pose needs one matrix per bone of its skin.", nameof(bodies));
            var joints = new Matrix4x4[count];
            var inside = new bool[count];
            var excluded = new bool[count];
            var missing = new bool[count];
            var names = new int[count];
            for (var b = 0; b < count; b++)
            {
                var (name, pose) = (skin.Bones[b], body.Pose[b]);
                // A bone the pose lacks: a vertex mostly on it is dropped; a smaller share of a vertex stays at rest.
                missing[b] = pose.M44 == 0;
                joints[b] = missing[b] ? body.World : skin.Back[b] * pose * body.World;
                inside[b] = !missing[b] && (!trimmed || Vector3.DistanceSquared(Vector3.Transform(pose.Translation, body.World), centre) <= boneReach);
                excluded[b] = body.Exclude?.Contains(name) == true;
                if (!boneTable.TryGetValue(name, out names[b]))
                {
                    names[b] = boneTable[name] = boneNames.Count;
                    boneNames.Add(name);
                }
            }
            var keep = new bool[skin.Hair.Length];
            var map = new int[skin.Positions.Length];
            Array.Fill(map, -1);
            var before = total;
            var lacking = 0;
            for (var t = 0; t < keep.Length; t++)
            {
                var (a, b, c) = (skin.Main[skin.Triangles[t * 3]], skin.Main[skin.Triangles[t * 3 + 1]], skin.Main[skin.Triangles[t * 3 + 2]]);
                if (a >= 0 && missing[a] || b >= 0 && missing[b] || c >= 0 && missing[c])
                {
                    lacking++;
                    continue;
                }
                // A vertex keeps its triangle when its bone isn't excluded and lies within reach.
                bool Passes(int bone) => bone < 0 || inside[bone] && !excluded[bone];
                if (!Passes(a) || !Passes(b) || !Passes(c))
                    continue;
                keep[t] = true;
                for (var k = 0; k < 3; k++)
                {
                    var v = skin.Triangles[t * 3 + k];
                    if (map[v] < 0)
                        map[v] = total++;
                }
            }
            plans.Add(new Plan(skin, joints, names, keep, map, total - before, lacking, body.World));
        }

        // Every vertex a kept triangle uses, skinned into one array.
        var positions = new Vector3[total];
        var normals = new Vector3[total];
        var vertexBone = new int[total];
        Parallel.ForEach(Chunks(plans), work =>
        {
            var (plan, from, to) = work;
            for (var v = from; v < to; v++)
                if (plan.Map[v] is var at and >= 0)
                {
                    (positions[at], normals[at]) = Skin(plan.Skin, v, plan.Joints, plan.World);
                    vertexBone[at] = plan.Skin.Main[v] is var bone and >= 0 ? plan.Names[bone] : -1;
                }
        });

        var triangles = new List<int>();
        var triangleActor = new List<int>();
        var triangleHair = new List<bool>();
        var counts = new List<SurfaceBodyStats>();
        const float longest = MaxEdge * MaxEdge;
        var reach = radius * radius;
        for (var p = 0; p < plans.Count; p++)
        {
            var plan = plans[p];
            var skin = plan.Skin;
            var kept = 0;
            var stretched = 0;
            for (var t = 0; t < plan.Keep.Length; t++)
            {
                if (!plan.Keep[t])
                    continue;
                var (a, b, c) = (plan.Map[skin.Triangles[t * 3]], plan.Map[skin.Triangles[t * 3 + 1]], plan.Map[skin.Triangles[t * 3 + 2]]);
                // A corner a broken pose puts nowhere; a triangle wholly outside the sphere goes.
                if (!Finite(positions[a]) || !Finite(positions[b]) || !Finite(positions[c]))
                    continue;
                if (trimmed && Vector3.DistanceSquared(positions[a], centre) > reach && Vector3.DistanceSquared(positions[b], centre) > reach &&
                    Vector3.DistanceSquared(positions[c], centre) > reach)
                    continue;
                if (Vector3.DistanceSquared(positions[a], positions[b]) > longest || Vector3.DistanceSquared(positions[b], positions[c]) > longest ||
                    Vector3.DistanceSquared(positions[c], positions[a]) > longest)
                {
                    stretched++;
                    continue;
                }
                triangles.Add(a);
                triangles.Add(b);
                triangles.Add(c);
                triangleActor.Add(p);
                triangleHair.Add(skin.Hair[t]);
                kept++;
            }
            counts.Add(new SurfaceBodyStats(plan.Count, kept, plan.Lacking, stretched));
        }
        var skinMs = watch.Elapsed.TotalMilliseconds;
        watch.Restart();
        var surface = new BodySurface(positions, normals, [.. triangles], [.. triangleActor], [.. triangleHair], vertexBone, [.. boneNames],
            [.. bodies.Select(body => body.Actor)]);
        var gridMs = watch.Elapsed.TotalMilliseconds;
        watch.Restart();
        if (outerLayer)
            Parallel.Invoke(surface.ComputeOuterLayer, () => surface.ComputeSolids());
        stats = new SurfaceBuildStats(counts, skinMs, gridMs, outerLayer ? watch.Elapsed.TotalMilliseconds : 0);
        return surface;
    }

    // A vertex where the pose puts it, with its normal: the blend of its bones' joints by weight.
    private static (Vector3 Position, Vector3 Normal) Skin(ContactSkin skin, int v, Matrix4x4[] joints, Matrix4x4 world)
    {
        var joint = default(Matrix4x4);
        if (skin.Main[v] < 0)
            joint = world;
        else
            for (var k = v * skin.Slots; k < (v + 1) * skin.Slots; k++)
                if (skin.SkinWeights[k] > 0)
                    joint += joints[skin.SkinBones[k]] * (skin.SkinWeights[k] / 255f);
        var normal = Vector3.TransformNormal(skin.Normals[v], joint);
        var length = normal.Length();
        return (Vector3.Transform(skin.Positions[v], joint), length > 1e-6f ? normal / length : Vector3.Zero);
    }

    private static bool Finite(Vector3 value) => float.IsFinite(value.X) && float.IsFinite(value.Y) && float.IsFinite(value.Z);

    private static IEnumerable<(Plan Plan, int From, int To)> Chunks(List<Plan> plans)
    {
        foreach (var plan in plans)
            if (plan.Count > 0)
                for (var from = 0; from < plan.Map.Length; from += Chunk)
                    yield return (plan, from, Math.Min(plan.Map.Length, from + Chunk));
    }

    /// <summary>
    /// One body's part of a build: its joints, bones' names in the surface's table, kept triangles, where its vertices go, how many it skins
    /// and how many triangles a missing bone dropped.
    /// </summary>
    private sealed record Plan(ContactSkin Skin, Matrix4x4[] Joints, int[] Names, bool[] Keep, int[] Map, int Count, int Lacking, Matrix4x4 World);
}
