using System.Numerics;

namespace Ape.Posing;

/// <summary>One capsule in a posed body. Its part identifies the actor, body area (piece) and side (region).</summary>
public readonly record struct BodyLink(Part Part, Sweep Shape)
{
    public BodyLink(int actor, BodyArea area, BodySide side, Sweep shape) : this(new(actor, (int)area, (int)side), shape) { }

    public BodyArea Area => (BodyArea)Part.Piece;
    public BodySide Side => (BodySide)Part.Region;
}

/// <summary>
/// A body's capsules for placing arms. Prepare once for the skeleton and the shape the reach began with.
/// Missing bones leave out just the links that need them. These are estimates, even with a measured shape.
/// </summary>
public sealed class ObstacleBody
{
    private readonly record struct Link(BodyArea Area, BodySide Side, int From, int To, float A, float B);
    private readonly Link[] links;
    private readonly BodyBall[] balls;
    private readonly int bones;

    private ObstacleBody(int bones, Link[] links, BodyBall[] balls) => (this.bones, this.links, this.balls) = (bones, links, balls);

    /// <summary>The most links <see cref="Pose"/> writes.</summary>
    public int Capacity => links.Length + balls.Length;

    /// <summary>Measure thickness from the nearest cuts where available, otherwise from the skeleton at rest.</summary>
    public static ObstacleBody Prepare(PoseRig rig, BodyShape? shape = null)
    {
        var index = MotionMath.Index(rig);
        var rest = rig.RestModel();
        int Bone(string name) => index.GetValueOrDefault(name, -1);
        List<Link> links = [];
        List<BodyBall> balls = [];

        static float Radius(BodyCut? cut, float fallback) => cut == null ? fallback : (cut.Width + cut.Depth) / 4;
        void Add(BodyArea area, BodySide side, int from, int to, float a, float b)
        {
            if (from >= 0 && to >= 0 && a > 0 && b > 0)
                links.Add(new(area, side, from, to, a, b));
        }

        var (hips, waist, chest) = (Bone(PinChains.Hips), Bone("j_sebo_b"), Bone("j_sebo_c"));
        var (neck, head) = (Bone("j_kubi"), Bone(PinChains.Head));
        var torso = chest >= 0 ? ReachCapsules.For(rig, hips, chest, neck, head)?.Torso ?? 0 : 0;
        var middle = BodySide.Middle;
        var hipSize = Radius(shape?.Hips, torso);
        var waistSize = Radius(shape?.Waist, torso);
        var chestSize = Radius(shape?.Torso.LastOrDefault(), torso);
        if (waist >= 0)
        {
            Add(BodyArea.Belly, middle, hips, waist, hipSize, waistSize);
            Add(BodyArea.Chest, middle, waist, chest, waistSize, chestSize);
        }
        else
            Add(BodyArea.Chest, middle, hips, chest, hipSize, chestSize);
        var neckSize = Radius(shape?.Neck, ReachCapsules.NeckShare * torso);
        Add(BodyArea.Neck, middle, neck, head, neckSize, neckSize);
        Add(BodyArea.Head, middle, neck, head, ReachCapsules.HeadShare * torso, ReachCapsules.HeadShare * torso);

        var (leftHip, rightHip) = (Bone("j_asi_a_l"), Bone("j_asi_a_r"));
        if (leftHip >= 0 && rightHip >= 0)
        {
            var radius = shape?.Hips is { } cut ? cut.Depth / 2 : hipSize * .65f;
            Add(BodyArea.Hips, middle, leftHip, rightHip, radius, radius);
        }

        foreach (var side in new[] { BodySide.Left, BodySide.Right })
        {
            bool left = side == BodySide.Left;
            var end = left ? "_l" : "_r";
            int Joint(string name) => Bone(name + end);
            // Same proportions as LimbClear. Keep the two knee joints separate on a folded leg.
            void Limb(BodyArea area, int from, int to, float a, float b)
            {
                if (from < 0 || to < 0)
                    return;
                var length = Vector3.Distance(rest[from].Position, rest[to].Position);
                var cuts = shape?.Limbs.FirstOrDefault(l => l.Side == side && l.Area == area)?.Cuts;
                Add(area, side, from, to, Radius(cuts?.FirstOrDefault(), a * length), Radius(cuts?.LastOrDefault(), b * length));
            }

            var (upper, elbow, wrist) = (Joint("j_ude_a"), Joint("j_ude_b"), Joint("j_te"));
            Limb(BodyArea.UpperArm, upper, elbow, .2f, .14f);
            Limb(BodyArea.Forearm, elbow, wrist, .14f, .1f);
            Limb(BodyArea.Hand, wrist, Joint("j_naka_a"), .28f, .22f);
            var (thigh, knee, shin, ankle) = (Joint("j_asi_a"), Joint("j_asi_b"), Joint("j_asi_c"), Joint("j_asi_d"));
            Limb(BodyArea.Thigh, thigh, knee, .2f, .14f);
            Limb(BodyArea.Shin, shin, ankle, .14f, .1f);
            if (knee >= 0 && shin >= 0 && thigh >= 0)
            {
                var size = .14f * Vector3.Distance(rest[thigh].Position, rest[knee].Position);
                Add(BodyArea.Knee, side, knee, shin, size, size);
            }
            Limb(BodyArea.Foot, ankle, Joint("j_asi_e"), .3f, .25f);
            Ball(shape?.Breast(left));
            Ball(shape?.Butt(left));
        }
        return new(rest.Length, [.. links], [.. balls]);

        void Ball(BodyBall? ball)
        {
            if (ball?.Middle.OnBones(index) is { } at)
                balls.Add(ball with { Middle = at });
        }
    }

    /// <summary>
    /// Write the links in common space and return their count. Supply the drawn model matrices in rig order,
    /// with the actor's root transform in <paramref name="toCommon"/> alone.
    /// </summary>
    public int Pose(int actor, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 toCommon, Span<BodyLink> destination)
    {
        if (model.Length != bones || destination.Length < Capacity)
            throw new ArgumentException("The pose must match the rig and the buffer must hold all its links.");
        int count = 0;
        foreach (ref readonly var link in links.AsSpan())
        {
            ref readonly var from = ref model[link.From];
            ref readonly var to = ref model[link.To];
            var a = from.Translation;
            var b = to.Translation;
            var ra = link.A * CapsuleBody.Stretch(from * toCommon).High;
            var rb = link.B * CapsuleBody.Stretch(to * toCommon).High;
            if (!(ra > 0 && rb > 0))
                continue;
            if (link.Area == BodyArea.Head)
            {
                // Continue the neck's line by one head radius before applying the actor's scale.
                var up = b - a;
                a = b;
                ra = rb;
                if (up.LengthSquared() > 1e-12f)
                    b += Vector3.Normalize(up) * (link.B * CapsuleBody.Stretch(to).High);
            }
            Sweep sweep = new(Vector3.Transform(a, toCommon), Vector3.Transform(b, toCommon), ra, rb);
            if (sweep.IsValid)
                destination[count++] = new(actor, link.Area, link.Side, sweep);
        }
        foreach (var ball in balls)
        {
            var spot = ball.Middle;
            float scale = 0;
            for (int i = 0; i < spot.BoneCount; i++)
            {
                var stretch = CapsuleBody.Stretch(model[spot.BoneAt(i)] * toCommon).High;
                if (!(stretch > 0))
                {
                    scale = 0;
                    break;
                }
                scale = MathF.Max(scale, stretch);
            }
            var sweep = Sweep.Ball(Vector3.Transform(spot.At(model).At, toCommon), scale * ball.Radius);
            if (scale > 0 && sweep.IsValid)
                destination[count++] = new(actor, spot.Area, spot.Side, sweep);
        }
        return count;
    }
}
