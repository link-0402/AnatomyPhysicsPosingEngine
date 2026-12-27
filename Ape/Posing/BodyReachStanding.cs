using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Where a body or one of its feet stands, off where the pose has it. Step is along the model's x and z at size one, Yaw in radians
/// about the vertical through the body's pivot, to its left above zero.
/// </summary>
public readonly record struct StandPlace(Vector2 Step, float Yaw)
{
    // A radian of turn counts as this much way.
    private const float TurnWay = 180 / (200 * MathF.PI);

    /// <summary>How far it is to another place at size one. A half turn counts as .9 metres.</summary>
    public float To(in StandPlace other) =>
        Vector2.Distance(Step, other.Step) + MathF.Abs(MathF.IEEERemainder(Yaw - other.Yaw, MathF.Tau)) * TurnWay;

    /// <summary>A share of the way from one place to another, turning the short way round.</summary>
    public static StandPlace Between(in StandPlace from, in StandPlace to, float share) => new(Vector2.Lerp(from.Step, to.Step, share),
        MathF.IEEERemainder(from.Yaw + MathF.IEEERemainder(to.Yaw - from.Yaw, MathF.Tau) * share, MathF.Tau));
}

/// <summary>
/// What a place to stand goes by, all in model metres: the point the body turns about, both shoulders and how long each arm is.
/// Unit sizes the prescribed distances.
/// </summary>
public readonly record struct StandBody(Vector3 Pivot, Vector3 Left, Vector3 Right, float LeftArm, float RightArm, float Unit = 1);

public static partial class BodyReach
{
    /// <summary>The least way at size one that is worth another step (<see cref="StandPlace.To"/>).</summary>
    public const float LastStep = .02f;

    /// <summary>
    /// Where to stand so the shoulder of each hand with a wrist target is an easy reach off it, on the side the body comes from. Ease is
    /// the straightness of that arm from 0 to 1, drop how much lower the shoulders will be at size one. What is far up or down is reached
    /// from closer. The body turns to a target well to a side of it, sooner when it has to walk there. Give yaw in radians to keep it
    /// facing that way. No further than 1.05 metres at size one, and no step below .05. Without a target it is the pose's own place.
    /// </summary>
    public static StandPlace StandFor(in StandBody body, Vector3? left, Vector3? right, float ease = .86f, float drop = 0, float? yaw = null)
    {
        if (left == null && right == null || !(body.Unit > 0) || !float.IsFinite(ease + drop + (yaw ?? 0) + (left ?? default).LengthSquared() + (right ?? default).LengthSquared()))
            return default;
        float round = yaw ?? 0;
        var step = Vector2.Zero;
        // Once turned the shoulder is elsewhere.
        for (int pass = 0; pass < 3; pass++)
        {
            var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, round);
            var sum = Vector2.Zero;
            int count = 0;
            if (left is { } l) From(body.Left, body.LeftArm, l, turn, body, ease, drop, ref sum, ref count);
            if (right is { } r) From(body.Right, body.RightArm, r, turn, body, ease, drop, ref sum, ref count);
            if (count == 0)
                return new(default, round);
            step = sum / (count * body.Unit);
            if (yaw != null)
                break;
            var ways = Vector2.Zero;
            if (left is { } toLeft) ways += Flat(toLeft) - Flat(Turned(body.Left, turn, body)) - step * body.Unit;
            if (right is { } toRight) ways += Flat(toRight) - Flat(Turned(body.Right, turn, body)) - step * body.Unit;
            float toward = ways.Length() < .02f ? 0 : MathF.Atan2(ways.X, ways.Y);
            bool walks = step.Length() > .15f;
            round = MathF.Abs(toward) <= (walks ? 12 : 38) * Degree ? 0 : toward - MathF.Sign(toward) * (walks ? 8 : 24) * Degree;
        }
        const float most = 1.05f;
        if (step.Length() > most)
            step *= most / step.Length();
        return new(step.Length() < .05f ? default : step, round);

        static void From(Vector3 shoulder, float arm, Vector3 wrist, Quaternion turn, in StandBody body, float ease, float drop, ref Vector2 sum, ref int count)
        {
            Vector2 from = Flat(Turned(shoulder, turn, body)), at = Flat(wrist);
            float reach = arm * ease, up = shoulder.Y - drop * body.Unit - wrist.Y;
            float easy = MathF.Max(MathF.Sqrt(MathF.Max(0, reach * reach - up * up)), .24f * body.Unit);
            var line = from - at;
            float far = line.Length();
            if (far < .02f)
                return;
            sum += at + line * (easy / far) - from;
            count++;
        }

        static Vector3 Turned(Vector3 at, Quaternion turn, in StandBody body) => body.Pivot + Vector3.Transform(at - body.Pivot, turn);
        static Vector2 Flat(Vector3 at) => new(at.X, at.Z);
    }

    /// <summary>
    /// How much further round a shoulder a target lies than a hand resting there goes along, in radians about the vertical, to the left
    /// above zero. Zero from 55 degrees across the body to 105 outward, and right under or above the shoulder. Both points in the axes of
    /// the body as it faces, unit its size.
    /// </summary>
    public static float RoundPastArm(Vector3 shoulder, Vector3 target, MotionSide side, float unit = 1)
    {
        const float across = 55 * Degree, away = 105 * Degree;
        var off = target - shoulder;
        float much = MotionMath.SmoothStep(Math.Clamp((new Vector2(off.X, off.Z).Length() / unit - .07f) / .12f, 0, 1));
        float outward = side == MotionSide.Left ? 1 : -1;
        float round = MathF.Atan2(off.X * outward, off.Z);
        // Behind the back is still the outward way.
        if (round < -120 * Degree)
            round += MathF.Tau;
        return round > away ? (round - away) * outward * much : round < -across ? (round + across) * outward * much : 0;
    }

    /// <summary>
    /// The next foot to go and where it lands on the way to a goal, with both feet down. Stride is how far one goes past the other at size
    /// one. Last is the foot that went before, or null for a first step. The foot further behind goes, and with both alike the one on the
    /// side of the way. Well round, the feet turn about on the spot first, at most 55 degrees a step. The caller decides whether to go:
    /// a rest shorter than <see cref="LastStep"/> isn't worth it.
    /// </summary>
    public static (MotionSide Foot, StandPlace To) NextStep(in StandPlace left, in StandPlace right, in StandPlace goal, float stride, MotionSide? last)
    {
        float l = left.To(goal), r = right.To(goal);
        bool goesLeft = MathF.Abs(l - r) > .02f ? l > r
            : last is { } went && MathF.Max(l, r) > .1f ? went != MotionSide.Left
            : MathF.IEEERemainder(goal.Yaw - left.Yaw, MathF.Tau) / Degree + (goal.Step.X - left.Step.X) * 60 >= 0;
        var stays = goesLeft ? right : left;
        var way = goal.Step - stays.Step;
        float length = way.Length(), rest = MathF.IEEERemainder(goal.Yaw - stays.Yaw, MathF.Tau);
        // Going off sideways or backwards while turning would take the legs through each other.
        float most = stride * Math.Clamp(1.5f - MathF.Abs(rest) / (90 * Degree), .12f, 1);
        // A full stride could leave the other foot too little to follow. Halve the way for the hips to arrive.
        if (length > most && length - most <= LastStep)
            most = length * .5f;
        return (goesLeft ? MotionSide.Left : MotionSide.Right, new(length > most ? stays.Step + way * (most / length) : goal.Step,
            MathF.IEEERemainder(stays.Yaw + Math.Clamp(rest, -55 * Degree, 55 * Degree), MathF.Tau)));
    }

    /// <summary>
    /// A foot on its step from one place to another, and its lift off the floor at size one: higher for a longer step, up to 7 cm. The
    /// lift sets out and lands with a third power, so a nearly straight knee starts and stops at rest. The caller keeps the clock.
    /// </summary>
    public static StandPlace Step(in StandPlace start, in StandPlace goal, float progress, out float lift)
    {
        lift = 0;
        if (!(progress > 0))
            return start;
        if (progress >= 1)
            return goal;
        float arc = 4 * progress * (1 - progress);
        lift = arc * arc * arc * Math.Clamp(.025f + .10f * start.To(goal), 0, .07f);
        return StandPlace.Between(start, goal, MotionMath.SmoothStep(progress));
    }

    /// <summary>The hips' place over two feet: midway between them, turned from there toward yaw by at most a limit, in radians.</summary>
    public static StandPlace HipsBetween(in StandPlace left, in StandPlace right, float yaw, float most = 45 * Degree)
    {
        var between = StandPlace.Between(left, right, .5f);
        return between with { Yaw = between.Yaw + Math.Clamp(MathF.IEEERemainder(yaw - between.Yaw, MathF.Tau), -most, most) };
    }

    /// <summary>
    /// The whole body as it leans toward a point from feet set back. Shift is the feet's way along the model's x and z at size one.
    /// The body goes along with it and tips about its ankles until the hips are back where they were, up to most radians. Toward and the
    /// pivot its direction counts from are in model metres. Returns the root for a frame in model axes, with both feet to be pinned.
    /// </summary>
    public static MotionTransform TipFromAnkles(in ReachFrame frame, Vector2 shift, Vector3 toward, Vector3 pivot, float most = 38 * Degree)
    {
        var root = MotionTransform.Identity with { Position = new Vector3(shift.X, 0, shift.Y) * frame.Unit };
        if (shift == default || !frame.Valid || !float.IsFinite(shift.LengthSquared() + toward.LengthSquared() + pivot.LengthSquared()))
            return root;
        var way = new Vector2(toward.X - pivot.X, toward.Z - pivot.Z);
        way = way.LengthSquared() < 1e-6f ? Vector2.UnitY : Vector2.Normalize(way);
        float back = MathF.Max(0, -Vector2.Dot(shift, way));
        var hips = frame.Model[frame.Rig.Body].Position;
        float ankles = (frame.Model[frame.Rig.Left.Ankle].Position.Y + frame.Model[frame.Rig.Right.Ankle].Position.Y) / 2;
        var tilt = Quaternion.CreateFromAxisAngle(new(way.Y, 0, -way.X), MathF.Min(most, MathF.Atan2(back * frame.Unit, MathF.Max(.1f, hips.Y - ankles))));
        var about = hips with { Y = ankles };
        return root with { Position = root.Position + about - Vector3.Transform(about, tilt), Rotation = tilt };
    }

    /// <summary>
    /// Finish a hand reach from legs already placed by <c>Solve</c>, <c>Squat</c> or <c>Kneel</c>, in the same frame and buffers. Feet set
    /// wide or far pull the hips lower than asked. Only give of that is kept, at size one, and the back bends for the rest. Drop is what
    /// was asked of a squat, null for a kneel, which keeps its height. After <c>Solve</c> its own choice counts. Hips are the final ones and
    /// sunk what was kept. The leg moves are left alone, so place the feet once more from there. A reach that can't be finished isn't found.
    /// </summary>
    public static ReachResult FinishReach(in ReachFrame frame, in ReachResult legs, float? drop, float give, ReadOnlySpan<ReachGoal> goals,
        Span<ReachMove> moves, Span<ReachMiss> misses, out float sunk, ReadOnlySpan<BackJoint> joints = default)
    {
        sunk = 0;
        if (!legs.Found || !frame.Valid)
            return default;
        float extra = 0, unit = frame.Unit * frame.Root.Scale.Y;
        var body = frame.Model[frame.Rig.Body].Position;
        if ((legs.Next.Posture?.Drop ?? drop) is { } down)
            extra = MathF.Max(0, (frame.ToWorld(body - Vector3.UnitY * (down * frame.Unit)).Y - legs.Hips.Y) / unit);
        sunk = MathF.Min(extra, give);
        var hips = legs.Hips + Vector3.UnitY * ((extra - sunk) * unit);
        int count = legs.MoveCount;
        if (goals.Length > 0 && (legs.Next.Posture == null || extra > sunk))
        {
            var moved = frame.Root with { Position = hips - Vector3.Transform(frame.Root.Scale * body, Quaternion.Normalize(frame.Root.Rotation)) };
            int turns = moves.Length < LegMoves ? 0 : BendBack(new ReachFrame(frame.Rig, frame.Model, moved, frame.Unit), goals, moves[LegMoves..], misses, joints);
            if (turns == 0)
                return default;
            count = LegMoves + turns;
        }
        return legs with { MoveCount = count, Hips = hips };
    }
}
