using System.Numerics;

namespace LinkIk.Posing;

/// <summary>What <see cref="LimbClear.Apply"/> did: the swing in degrees (0 for none), and how much deeper than at the drag's start the limb sank before and after it, in metres.</summary>
public readonly record struct LimbClearing(float Angle, float Before, float After);

/// <summary>
/// Keeps a dragged arm or leg out of a body, its own without that limb or another's: a limb the drag's solve sinks deeper than it was where the
/// drag began is swung whole about the line from its root to its end (<see cref="SwingOut"/>), by the smallest angle that brings it out. The end
/// keeps its place and its turn, the middle joint its bend, and the root and the end stay inside their ranges, taking in where the drag began and
/// where the solve has them. When no swing brings it out, the one it sinks least with is taken. The skin the limb grows out of (a leg's own
/// hips, buttocks and belly) doesn't count at the middle of its upper bone, and wholly from the middle joint on: every raised leg folds against it.
/// Where the limb and the bodies are is asked as they are drawn (<see cref="IArmObstacle.Drawn"/>); the swing is made on the bones as built, about the line
/// that keeps the end where and as it is drawn (<see cref="DrawnPose.Line"/>).
/// <para>
/// One object per drag: it remembers the last swing (<see cref="Kept"/>), so a limb pushed on into a body never flips to the other side, nor to
/// another swing on its own side until that is clearly better; a pose that is clear again without a swing forgets it. A swing has to be worth how far
/// it takes the elbow or knee (<see cref="Price"/>), but for the pose the drag leaves behind, which comes out when any swing brings it out. Every pose
/// given is a solve from the drag's start, never one of this class's own answers. For a pose solved past what it touches the answer returns to no swing
/// at once, as that pose needs none: whoever shows the poses takes the joint there. One thread at a time.
/// </para>
/// </summary>
public sealed class LimbClear
{
    /// <summary>How much deeper than at the drag's start the limb may sink before it is swung, in metres.</summary>
    public const float Sinks = .001f;

    // What a swing has to win in depth for each metre it takes the middle joint aside: 4 mm for 10 cm. Without it a limb that slides along a body goes far
    // round for its last millimetre, and back.
    private const float Price = .04f;
    // Up to here a limb counts as brought out: what a swing that costs a little stops short of.
    private const float Clear = Sinks + .0003f;
    // From this many degrees on a swing's side is kept.
    private const float SideFrom = 1;
    // The widest swing in degrees, and how far off the line from root to end, as a share of the limb's length, the middle joint has to lie for
    // it: the straighter the limb, the less a swing moves it, until it only twists it.
    private const float Most = 90, Bent = .1f;
    // Float noise in degrees.
    private const float Inside = 1e-3f;
    private const float Rad = MathF.PI / 180;

    // Where the balls along the limb sit: the share along the upper bone, then along the lower. None near the root, which lies in the body it
    // hangs from; against that body's skin next to the limb a ball grows from nothing at RootTo of the upper bone to its thickness at its end.
    private static readonly float[] Upper = [.5f, .75f, 1], Lower = [.2f, .4f, .6f, .8f];
    private const float RootTo = .5f;
    // How thick a limb is without a body's shape to say so, as shares of its bone's length: at the root's end, the middle joint and the end.
    private const float ThickRoot = .2f, ThickMiddle = .14f, ThickEnd = .1f;
    // Over how much of the lower bone the body starts to count next to the end, which may well rest on it.
    private const float Near = .35f;

    private readonly PoseRig skeleton;
    private readonly PinChain limb;
    private readonly int helper;
    private readonly IArmObstacle body;
    private readonly DrawnPose? drawn;
    private readonly MotionTransform[] start;
    private readonly (int From, int To, float T, float Radius, float Root)[] samples;
    private readonly float[] allowed;
    // The bones from the root to the end: all of the limb that is looked at.
    private readonly int[] path;

    private LimbClear(PoseRig skeleton, PinChain limb, MotionTransform[] start, IArmObstacle body, BodyShape? shape)
    {
        (this.skeleton, this.limb, this.body, drawn, this.start) = (skeleton, limb, body, body.Drawn, MotionMath.LocalSpace(skeleton, start));
        var up = new List<int>();
        for (var b = limb.End; b != limb.Root; b = skeleton.Bones[b].Parent)
            up.Add(b);
        path = [limb.Root, .. up.AsEnumerable().Reverse()];
        var name = skeleton.Bones[limb.End].Name;
        helper = limb.End is var hand && name.StartsWith("j_te_", StringComparison.Ordinal) && MotionMath.Index(skeleton).TryGetValue("n_hte" + name[^2..], out var found) &&
                 skeleton.Bones[found].Parent == skeleton.Bones[hand].Parent ? found : -1;
        var rest = skeleton.RestModel();
        var arm = name.StartsWith("j_te_", StringComparison.Ordinal);
        var left = name.EndsWith("_l", StringComparison.Ordinal);
        var drawnRest = drawn?.Of(rest);
        var upper = arm ? BodyArea.UpperArm : BodyArea.Thigh;
        float? Cut(BodyArea area, Vector3 at) =>
            shape?.Limbs.FirstOrDefault(part => part.Area == area && part.Side == (left ? BodySide.Left : BodySide.Right))?.Cuts.MinBy(cut => Vector3.DistanceSquared(cut.Middle, at)) is { } cut
                ? (cut.Width + cut.Depth) / 4 : null;
        (int, int, float, float, float) Sample(int from, int to, float t, float thickFrom, float thickTo, BodyArea area)
        {
            var radius = Cut(area, Vector3.Lerp(rest[from].Position, rest[to].Position, t)) ?? float.Lerp(thickFrom, thickTo, t) * Vector3.Distance(rest[from].Position, rest[to].Position);
            if (drawnRest != null)
            {
                // A bone's skin is drawn longer as well as thicker, so what is seen here may be from higher up on it, or from the bone above when that
                // one's reaches past the joint: the thickest counts.
                var (at, thickest) = (Vector3.Lerp(drawnRest[from].Position, drawnRest[to].Position, t), 0f);
                for (var (next, bone) = (to, skeleton.Bones[to].Parent); next != limb.Root; (next, bone) = (bone, skeleton.Bones[bone].Parent))
                {
                    var (spot, way) = (drawn!.AtRest(bone, at, drawnRest), rest[next].Position - rest[bone].Position);
                    var along = Vector3.Dot(spot - rest[bone].Position, way);
                    if (along > 0 && along < way.LengthSquared())
                        thickest = MathF.Max(thickest, (Cut(bone == limb.Root ? upper : area, spot) ?? radius) * drawn.Thickness(bone, next));
                }
                radius = thickest > 0 ? thickest : radius * drawn!.Thickness(from, to);
            }
            return (from, to, t, radius, radius * (from == limb.Root ? MotionMath.SmoothStep((t - RootTo) / (1 - RootTo)) : 1));
        }
        samples =
        [
            .. Upper.Select(t => Sample(limb.Root, limb.Mid, t, ThickRoot, ThickMiddle, upper)),
            .. Lower.Select(t => Sample(limb.Mid, limb.End, t, ThickMiddle, ThickEnd, arm ? BodyArea.Forearm : BodyArea.Shin)),
        ];
        allowed = new float[samples.Length * body.Parts];
        var seen = Seen(start);
        for (var s = 0; s < samples.Length; s++)
            for (var p = 0; p < body.Parts; p++)
                allowed[s * body.Parts + p] = MathF.Max(0, body.Depth(p, Point(samples[s], seen), samples[s].Radius, samples[s].Root, seen));
    }

    /// <summary>
    /// For a drag of the limb that <paramref name="end"/> (a hand or a foot) ends, begun from <paramref name="start"/> (model space); null for any
    /// other bone. <paramref name="body"/> is what the limb keeps out of, that limb not in it (<see cref="PosedSurface"/> with
    /// <see cref="LimbBones.Of(PoseRig, string)"/>), and on its own triangles: a stand-in's depth goes in steps, which the limb would jump by.
    /// <paramref name="shape"/>, of the same character, says how thick the limb is; without it a share of its length does.
    /// </summary>
    public static LimbClear? For(PoseRig skeleton, string end, MotionTransform[] start, IArmObstacle body, BodyShape? shape = null) =>
        PinSolver.Limb(skeleton, end).Chain is { Shape: PinChainShape.Limb } limb ? new LimbClear(skeleton, limb, start, body, shape) : null;

    /// <summary>
    /// The swing the next <see cref="Apply"/> starts from, in degrees, 0 for none: all that is kept from one to the next. Whoever tries poses that
    /// aren't shown puts it back after them.
    /// </summary>
    public float Kept { get; set; }

    /// <summary>What the last <see cref="Apply"/> did.</summary>
    public LimbClearing Last { get; private set; }

    /// <summary>
    /// <paramref name="solved"/>, the drag's solve from its start (model space, never written to), with the limb brought out of the body: itself when
    /// the limb sinks no deeper than at the start or no swing is better than none. <paramref name="left"/>: the pose is one that is left behind (a
    /// drag's release, a move made in one step), so a limb the drag's own answer leaves in the body is brought out whatever way that takes, if one does.
    /// </summary>
    public MotionTransform[] Apply(MotionTransform[] solved, bool left = false)
    {
        var pose = Swung(solved, Price);
        if (!left || Last.After <= Clear)
            return pose;
        var (kept, last) = (Kept, Last);
        Kept = 0;
        var other = Swung(solved, 0);
        if (Last.After <= Clear)
            return other;
        (Kept, Last) = (kept, last);
        return pose;
    }

    // The limb swung where a swing has to win the price for each metre it takes the middle joint aside.
    private MotionTransform[] Swung(MotionTransform[] solved, float price)
    {
        var seen = Seen(solved);
        var before = Sunk(seen);
        Last = new LimbClearing(0, before, before);
        var line = drawn?.Line(solved, limb.Root, limb.End) ?? solved[limb.End].Position - solved[limb.Root].Position;
        if (!(before > Sinks) || line.Length() < 1e-6f)
        {
            Kept = 0;
            return solved;
        }
        var (upper, lower) = (solved[limb.Mid].Position - solved[limb.Root].Position, solved[limb.End].Position - solved[limb.Mid].Position);
        var off = Vector3.Cross(upper, line).Length() / line.Length();
        var most = Most * Rad * MotionMath.SmoothStep(MathF.Min(1, off / (Bent * (upper.Length() + lower.Length()))));
        var local = MotionMath.LocalSpace(skeleton, solved);
        var model = (MotionTransform[])solved.Clone();
        var (holds, above) = (Quaternion.Normalize(solved[limb.End].Rotation), skeleton.Bones[limb.End].Parent);
        var rest = skeleton.Bones[limb.End].Reference.Rotation;
        var range = JointLimits.For(skeleton, limb.End);
        var (from, now) = (JointLimits.Angles(rest, start[limb.End].Rotation), JointLimits.Angles(rest, local[limb.End].Rotation));
        var side = MathF.Abs(Kept) >= SideFrom ? MathF.Sign(Kept) : 0;
        // The end keeps its turn as drawn, so what the swing turns above it its own joint takes up, with what the limb's bones hand on.
        var turned = drawn?.Given(solved, limb.End);
        Quaternion Held() => turned is { } was ? Quaternion.Normalize(Quaternion.Inverse(drawn!.Given(model, limb.End)) * was * holds) : holds;
        bool May() => range is not { } limit || JointLimits.Angles(rest, Quaternion.Inverse(Quaternion.Normalize(model[above].Rotation)) * Held()) is var angles &&
            (JointLimits.Excess(limit, angles, from) <= Inside || JointLimits.Excess(limit, angles, now) <= Inside);
        // Without a drawn pose the one swung is the one seen.
        seen = drawn == null ? model : seen;
        var angle = new SwingOut(skeleton, local, model, limb.Root, line, start[limb.Root].Rotation).Least(May, cost =>
        {
            drawn?.Refresh(model, seen, path);
            for (var s = 0; s < samples.Length; s++)
                for (var p = 0; p < body.Parts; p++)
                    cost += MathF.Max(0, Deeper(s, p, seen) - Sinks) is var sunk ? sunk * sunk : 0;
            return cost;
        }, side, Kept * Rad, most, MathF.Max(price * off, SwingOut.Turning));
        // Under a degree the side stays the one it was.
        Kept = side != 0 && MathF.Abs(angle) < SideFrom * Rad ? side * SideFrom : angle / Rad;
        if (angle == 0)
            return solved;
        PinSolver.HoldTurn(skeleton, local, model, limb.End, Held());
        if (helper >= 0)
        {
            local[helper] = local[helper] with
            {
                Rotation = MotionMath.HelperTurn(skeleton, limb.End, start[limb.End].Rotation, local[limb.End].Rotation, start[helper].Rotation),
            };
            PinSolver.Refresh(skeleton, local, model, helper);
        }
        // The turning worked without the bones' scales.
        for (var b = 0; b < model.Length; b++)
            model[b] = model[b] with { Scale = solved[b].Scale };
        Last = new LimbClearing(angle / Rad, before, Sinking(model));
        return model;
    }

    /// <summary>How much deeper than at the drag's start the limb sinks into the body in <paramref name="model"/>, at worst, in metres.</summary>
    public float Sinking(MotionTransform[] model) => Sunk(Seen(model));

    private MotionTransform[] Seen(MotionTransform[] model) => drawn?.Of(model) ?? model;

    private float Sunk(MotionTransform[] seen)
    {
        var worst = 0f;
        for (var s = 0; s < samples.Length; s++)
            for (var p = 0; p < body.Parts; p++)
                worst = MathF.Max(worst, Deeper(s, p, seen));
        return worst;
    }

    // How much deeper than at the start a ball sinks into a part, counted less the nearer it is to the limb's end, in the pose as seen.
    private float Deeper(int sample, int part, MotionTransform[] seen)
    {
        var point = Point(samples[sample], seen);
        var clear = Near * Vector3.Distance(seen[limb.Mid].Position, seen[limb.End].Position);
        var counts = MotionMath.SmoothStep(Math.Clamp(Vector3.Distance(point, seen[limb.End].Position) / clear, 0, 1));
        return counts > 0 ? counts * (body.Depth(part, point, samples[sample].Radius, samples[sample].Root, seen) - allowed[sample * body.Parts + part]) : 0;
    }

    private static Vector3 Point((int From, int To, float T, float Radius, float Root) sample, MotionTransform[] model) =>
        Vector3.Lerp(model[sample.From].Position, model[sample.To].Position, sample.T);
}
