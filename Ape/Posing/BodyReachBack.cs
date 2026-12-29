using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// A world target. For a point on the head give its already sized offset in head axes, optionally a world direction
/// to look in and an extra world turn. For a hand give its reach from that shoulder in model metres.
/// </summary>
public readonly record struct ReachGoal(ReachPoint Point, Vector3 Target, Vector3 Offset = default,
    Vector3 Facing = default, Quaternion Turn = default, float Radius = 0)
{
    /// <summary>For a point on the head, how much of the reach to show from 0 to 1. The target starts where the joints' Bias has put the point
    /// and the head takes this share of its turn to Facing. Null for all of it. Scale the joints' limits with it yourself.</summary>
    public float? Weight { get; init; }

    /// <summary>Yaw, pitch and roll of the head in radians on top of its look, about up, its own left and the way it looks. The point stays on its target.</summary>
    public Vector3 Tilt { get; init; }

    /// <summary>After the head's turn, how much of what's still missing to make up in one step from 0 to 1. The neck sets the distance
    /// from the waist and the waist swings the point there, both within the room they have left.</summary>
    public float Meet { get; init; }

    /// <summary>A moving contact on the head. Reach Target minus Travel, then follow this world displacement
    /// without nodding. Zero fits a stationary contact. Null keeps the ordinary reach.</summary>
    public Vector3? Travel { get; init; }

    /// <summary>How much of the forward bow to take as the target comes close to the waist, and of the chin's lift out of a deep one,
    /// from 0 to 1. Null for all of it. At zero the joints only ever turn straight at the target and the face straight to its look.
    /// For one hand by itself, how much of the forward arc its shoulder takes. Less than one turns the back straight at the target for
    /// what's left, twisting it to a target at the side. It says nothing for two hands or a hand beside the head.</summary>
    public float? Bow { get; init; }
}

/// <summary>The point reached and the way left in world metres, and the final angle off the requested facing in radians.</summary>
public readonly record struct ReachMiss(Vector3 At, Vector3 Remaining, float FacingError = 0)
{
    internal bool Valid => float.IsFinite(At.LengthSquared()) && float.IsFinite(Remaining.LengthSquared()) &&
        float.IsFinite(FacingError);
}

/// <summary>
/// Start with Bias in model axes. Allow Limit radians of bend from there, plus Extra for facing and reaching again.
/// A zero quaternion leaves the animated turn alone.
/// </summary>
public readonly record struct BackJoint(float Limit, Quaternion Bias = default, float Extra = 0);

public static partial class BodyReach
{
    /// <summary>Three back joints, neck and head.</summary>
    public const int BackMoves = 5;
    private const float Degree = MathF.PI / 180;

    // Take out three quarters of the roll at the waist, then three quarters of what remains.
    // Leaving much of it for the chest would carry the head too far sideways.
    private static Quaternion CounterRoll(Quaternion roll, int i) =>
        Quaternion.Slerp(Quaternion.Identity, Quaternion.Conjugate(roll), i == 0 ? .75f : i == 1 ? .1875f : .0625f);

    // The reach turns the lower joints after levelling, carrying the counter-turn's axis with them.
    private static Quaternion CounterRoll(Quaternion roll, int i, Quaternion below) =>
        below * CounterRoll(roll, i) * Quaternion.Conjugate(below);

    private static ReachResult Balance(in ReachFrame frame, ReachResult legs, Span<ReachMove> moves, Quaternion roll)
    {
        if (!legs.Found || roll == Quaternion.Identity)
            return legs;
        for (int i = 0; i < 3; i++)
            moves[LegMoves + i] = new(frame.Rig.Back[i], default, CounterRoll(roll, i));
        return legs with { MoveCount = LegMoves + 3 };
    }

    /// <summary>
    /// Bend above the hips. A head goal reserves the back. Otherwise bring each shoulder within its own reach.
    /// Give joints from the bottom up, three for shoulders alone, five including the neck and head, or none for
    /// the usual limits. Returns the move count, or zero without writing either buffer on failure.
    /// </summary>
    public static int BendBack(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, Span<ReachMove> moves,
        Span<ReachMiss> misses, scoped ReadOnlySpan<BackJoint> joints = default) =>
        BendBack(frame, goals, moves, misses, joints, 0, Quaternion.Identity, Quaternion.Identity);

    internal static int BendBack(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, Span<ReachMove> moves,
        Span<ReachMiss> misses, scoped ReadOnlySpan<BackJoint> joints, float kneeling, Quaternion hinge, Quaternion roll,
        scoped ReadOnlySpan<Quaternion> shown = default, float maxTurn = 0)
    {
        if (goals.Length is < 1 or > 3 || misses.Length < goals.Length)
            return 0;
        int head = -1, left = -1, right = -1;
        for (int i = 0; i < goals.Length; i++)
        {
            ref readonly var goal = ref goals[i];
            if (!frame.ValidFor(goal.Point) || !float.IsFinite(frame.ToModel(goal.Target).LengthSquared()) ||
                !float.IsFinite(goal.Offset.LengthSquared()) || !float.IsFinite(goal.Facing.LengthSquared()) ||
                goal.Travel is { } by && (goal.Point != ReachPoint.HeadPoint || !float.IsFinite(frame.ToModel(goal.Target - by).LengthSquared())) ||
                !ValidTurn(goal.Turn) || !(goal.Radius is >= 0 and < float.PositiveInfinity) ||
                !((goal.Weight ?? 0) is >= 0 and <= 1 && goal.Meet is >= 0 and <= 1 && (goal.Bow ?? 0) is >= 0 and <= 1) || !float.IsFinite(goal.Tilt.LengthSquared()))
                return 0;
            switch (goal.Point)
            {
                case ReachPoint.HeadPoint when head < 0: head = i; break;
                case ReachPoint.LeftHand when left < 0: left = i; break;
                case ReachPoint.RightHand when right < 0: right = i; break;
                default: return 0;
            }
        }

        Span<BackJoint> usual = stackalloc BackJoint[BackMoves];
        if (joints.IsEmpty)
        {
            if (head >= 0)
            {
                usual[..3].Fill(new(32 * Degree, Extra: 10 * Degree));
                usual[0] = new((32 + 13 * kneeling) * Degree, Extra: 10 * Degree);
                usual[3] = new(40 * Degree, Extra: 10 * Degree);
                usual[4] = new(36 * Degree, Extra: 35 * Degree);
            }
            else
            {
                usual[..3].Fill(new(30 * Degree));
                usual[3] = default;
                usual[4] = new(55 * Degree);
            }
            joints = frame.ValidFor(ReachPoint.HeadPoint) ? usual : usual[..3];
        }
        if (joints.Length is not (3 or BackMoves) || moves.Length < joints.Length ||
            head >= 0 && joints.Length != BackMoves || joints.Length == BackMoves && !frame.ValidFor(ReachPoint.HeadPoint))
            return 0;

        Span<Pivot> storage = stackalloc Pivot[BackMoves];
        var chain = storage[..joints.Length];
        var bones = frame.Rig.Back;
        var body = frame.Model[frame.Rig.Body].Position;
        for (int i = 0; i < chain.Length; i++)
        {
            var joint = joints[i];
            if (!(joint.Limit >= 0 && joint.Extra >= 0 && float.IsFinite(joint.Limit + joint.Extra)) || !ValidTurn(joint.Bias))
                return 0;
            var at = frame.Model[bones[i]].Position;
            if (hinge != Quaternion.Identity)
                at = body + Vector3.Transform(at - body, hinge);
            chain[i] = new(at, joint.Limit) { Turn = hinge };
        }
        if (roll != Quaternion.Identity)
            for (int i = 0; i < 3; i++)
                Rotate(chain, i, CounterRoll(roll, i));
        for (int i = 0; i < chain.Length; i++)
            if (joints[i].Bias != default)
                Rotate(chain, i, Quaternion.Normalize(joints[i].Bias));

        Span<ReachMiss> results = stackalloc ReachMiss[3];
        if (head >= 0)
            results[head] = HeadPoint(frame, goals[head], chain, joints, shown, maxTurn);

        if (left >= 0 || right >= 0)
        {
            var chest = frame.Model[bones[2]].Position;
            var l = left < 0 ? default : new BackTarget(frame, goals[left], chest, frame.Rig.LeftShoulder);
            var r = right < 0 ? default : new BackTarget(frame, goals[right], chest, frame.Rig.RightShoulder);
            if (head < 0)
            {
                if (left >= 0 && right >= 0)
                    BothShoulders(chain, l, r);
                else
                    OneShoulder(chain, left >= 0 ? l : r, goals[left >= 0 ? left : right].Bow ?? 1);

                // Keep the head most of the way up as the shoulders go forward.
                if (chain.Length == BackMoves)
                {
                    var back = Quaternion.Conjugate(chain[2].Turn);
                    float angle = 2 * MathF.Acos(MathF.Min(1, MathF.Abs(back.W)));
                    if (angle > .02f)
                        Rotate(chain, 4, Quaternion.Slerp(Quaternion.Identity, back, MathF.Min(.75f, chain[4].Room / angle)));
                }
            }
            if (left >= 0)
                results[left] = l.Miss(frame, chain[2], goals[left].Target);
            if (right >= 0)
                results[right] = r.Miss(frame, chain[2], goals[right].Target);
        }

        foreach (var miss in results[..goals.Length])
            if (!miss.Valid)
                return 0;
        // A later pass may have turned a parent after its child. Take out the parent's final turn for replay.
        for (int i = chain.Length - 1; i >= 0; i--)
        {
            var parent = i == 0 ? hinge : chain[i - 1].Turn;
            chain[i].Turn = Quaternion.Normalize(chain[i].Turn * Quaternion.Conjugate(parent));
            if (!ReachMath.Valid(chain[i].Turn))
                return 0;
        }
        for (int i = 0; i < chain.Length; i++)
            moves[i] = new(bones[i], default, chain[i].Turn);
        results[..goals.Length].CopyTo(misses);
        return chain.Length;
    }

    private static bool ValidTurn(Quaternion q) => q == default || ReachMath.Valid(q);

    private struct Pivot(Vector3 at, float room)
    {
        public Vector3 At = at;
        public Quaternion Turn = Quaternion.Identity;
        public float Room = room;

        public readonly Vector3 Point(Vector3 offset) => At + Vector3.Transform(offset, Turn);
    }

    private static void Rotate(Span<Pivot> chain, int joint, Quaternion turn)
    {
        var centre = chain[joint].At;
        for (int i = joint; i < chain.Length; i++)
        {
            ref var pivot = ref chain[i];
            pivot.At = centre + Vector3.Transform(pivot.At - centre, turn);
            pivot.Turn = Quaternion.Normalize(turn * pivot.Turn);
        }
    }

    // Follow the destination's turns from the animation. Aiming again from the moving hips can take
    // the back the other way mid-glide. Replay each turn about its moved joint to measure the actual miss.
    private static void GlideBack(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, in ReachMove body,
        Span<ReachMove> turns, Span<ReachMiss> misses, float progress, Quaternion fullRoll, Quaternion roll)
    {
        var parent = frame.Model[body.Bone].Position;
        var pivot = new Pivot(parent + body.Translation, 0) { Turn = body.Rotation };
        var fullBelow = Quaternion.Identity;
        var below = Quaternion.Identity;
        Pivot chest = default;
        for (int i = 0; i < turns.Length; i++)
        {
            ref var move = ref turns[i];
            var at = frame.Model[move.Bone].Position;
            pivot.At = pivot.Point(at - parent);
            parent = at;
            // The hips finish levelling at touchdown. Only the reach lasts the whole glide.
            var reach = move.Rotation;
            if (i < 3 && fullRoll != Quaternion.Identity)
            {
                reach *= Quaternion.Conjugate(CounterRoll(fullRoll, i, fullBelow));
                fullBelow = move.Rotation * fullBelow;
            }
            var turn = Quaternion.Normalize(Quaternion.Slerp(Quaternion.Identity, reach, progress));
            if (i < 3 && roll != Quaternion.Identity)
            {
                turn = Quaternion.Normalize(turn * CounterRoll(roll, i, below));
                below = turn * below;
            }
            move = move with { Rotation = turn };
            pivot.Turn = Quaternion.Normalize(turn * pivot.Turn);
            if (i == 2)
                chest = pivot;
        }
        for (int i = 0; i < goals.Length; i++)
        {
            ref readonly var goal = ref goals[i];
            if (goal.Point == ReachPoint.HeadPoint)
            {
                var (offset, forward) = HeadAxes(frame, goal);
                misses[i] = HeadMiss(frame, goal, pivot, offset, forward);
            }
            else
            {
                int shoulder = goal.Point == ReachPoint.LeftHand ? frame.Rig.LeftShoulder : frame.Rig.RightShoulder;
                var target = new BackTarget(frame, goal, frame.Model[frame.Rig.Back[2]].Position, shoulder);
                misses[i] = target.Miss(frame, chest, goal.Target);
            }
        }
    }

    private static (Vector3 Offset, Vector3 Forward) HeadAxes(in ReachFrame frame, in ReachGoal goal)
    {
        int bone = frame.Rig.Back[4];
        var rotation = Quaternion.Normalize(frame.Model[bone].Rotation);
        // Rotating zero can leave a rounding error that makes the joint look like an offset point.
        var offset = goal.Offset == default ? default : Vector3.Transform(goal.Offset, rotation);
        var forward = Vector3.Transform(Vector3.UnitZ, Quaternion.Normalize(rotation * Quaternion.Conjugate(frame.Rig.Rest[bone].Rotation)));
        return (offset, forward);
    }

    private static ReachMiss HeadPoint(in ReachFrame frame, in ReachGoal goal, Span<Pivot> chain, ReadOnlySpan<BackJoint> joints,
        ReadOnlySpan<Quaternion> shown, float maxTurn)
    {
        var (offset, forward) = HeadAxes(frame, goal);
        float weight = goal.Weight ?? 1;
        var aim = frame.ToModel(goal.Target - goal.Travel.GetValueOrDefault());
        var point = new BackTarget(offset, weight < 1 ? Vector3.Lerp(chain[4].Point(offset), aim, weight) : aim, 0);
        Span<Quaternion> rest = stackalloc Quaternion[BackMoves];
        if (goal.Travel.HasValue)
            for (int i = 0; i < chain.Length; i++)
                rest[i] = i == 0 ? chain[i].Turn : Quaternion.Conjugate(chain[i - 1].Turn) * chain[i].Turn;
        var waist = frame.Model[frame.Rig.Body].Position;
        float length = Vector3.Distance(frame.Model[frame.Rig.Back[4]].Position, waist);
        float fold = ForwardFold(point.Target - waist, length, .9f) * (goal.Bow ?? 1);
        Bow(chain, offset == default ? 4 : 5, fold);
        const int first = 4, extra = 3;
        bool held = joints[3].Limit == 0 && joints[4].Limit == 0;
        bool look = goal.Facing != default && joints[4].Extra > 0;
        bool turn = goal.Turn is not { X: 0, Y: 0, Z: 0 } || goal.Tilt != default;
        // Only an offset point can move when the head turns.
        bool reachAgain = offset != default && (look || turn);
        int total = first + (held ? extra : 0) + (reachAgain ? extra : 0);
        if (held)
        {
            // With the neck and head held in shape, reach from the base before spending the upper back's slack.
            Passes(chain, point, fold, total, count: 1, passes: first, share: .5f);
            Passes(chain, point, fold, total, count: 3, passes: extra, share: .5f);
        }
        else
            Passes(chain, point, fold, total, count: 5, passes: first, share: .4f);

        var root = Quaternion.Normalize(frame.Root.Rotation);
        var inverse = Quaternion.Conjugate(root);
        var adjustment = Quaternion.Identity;
        if (look)
        {
            var looks = Vector3.Transform(forward, chain[4].Turn);
            var onto = Vector3.Normalize(Vector3.Transform(goal.Facing, inverse) / frame.Root.Scale);
            float angle = Angle(looks, onto);
            if (angle > .02f)
            {
                adjustment = Quaternion.Slerp(Quaternion.Identity, Aim(looks, onto, Vector3.UnitY),
                    MathF.Min(1, joints[4].Extra / angle));
                // Looking forward after a deep bow, lift the chin even as the face passes through 180°.
                if (angle > MathF.PI / 2 && onto.Z > 0)
                {
                    var up = Quaternion.CreateFromAxisAngle(-Vector3.UnitX, MathF.Min(angle, joints[4].Extra));
                    float lift = MathF.Min(1, (angle - MathF.PI / 2) / (MathF.PI / 4));
                    adjustment = Quaternion.Slerp(adjustment, up, lift * onto.Z * (goal.Bow ?? 1));
                }
                if (weight < 1)
                    adjustment = Quaternion.Slerp(Quaternion.Identity, adjustment, weight);
            }
        }
        if (goal.Tilt != default)
        {
            var ahead = Unit(Vector3.Transform(Vector3.Transform(forward, chain[4].Turn), adjustment), Vector3.UnitZ);
            var left = Unit(Vector3.Cross(Vector3.UnitY, ahead), Vector3.UnitX);
            adjustment = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(ahead, goal.Tilt.Z) *
                Quaternion.CreateFromAxisAngle(Vector3.UnitY, goal.Tilt.X) * Quaternion.CreateFromAxisAngle(left, goal.Tilt.Y) * adjustment);
        }
        // Either sign of the identity must leave a free head alone, including the number of reach passes.
        if (goal.Turn is not { X: 0, Y: 0, Z: 0 })
            adjustment = Quaternion.Normalize(inverse * goal.Turn * root * adjustment);
        if (goal.Travel is { } travel)
        {
            var by = Vector3.Transform(travel, inverse) / frame.Root.Scale * weight;
            FitContact(chain, joints, rest, point, adjustment, by, frame.Unit, shown, maxTurn);
        }
        else if (adjustment is not { X: 0, Y: 0, Z: 0 })
        {
            Rotate(chain, 4, adjustment);
            if (reachAgain)
            {
                for (int i = 0; i < 4; i++)
                    chain[i].Room += joints[i].Extra * (1 - fold);
                Passes(chain, point, fold, total, count: 4, passes: extra, share: .5f);
                if (goal.Meet > 0)
                    MeetPoint(chain, point, goal.Meet, weight);
            }
        }
        return HeadMiss(frame, goal, chain[4], offset, forward);
    }

    // Turning the head can leave the point short along the neck, where the passes crawl. Open or close the neck
    // to the target's distance from the waist, then swing the whole back.
    private static void MeetPoint(Span<Pivot> chain, in BackTarget point, float share, float weight)
    {
        var low = chain[0].At;
        var at = chain[4].Point(point.Offset);
        if (!TwoBone.InPlane(low, chain[3].At, at, point.Target, out var bend, out _))
            return;
        bend = Within(bend, chain[3].Room);
        at = chain[3].At + Vector3.Transform(at - chain[3].At, bend);
        Rotate(chain, 3, bend);
        Rotate(chain, 0, Within(TwoBone.Between(at - low, point.Target - low), chain[0].Room));

        Quaternion Within(Quaternion turn, float room)
        {
            float angle = 2 * MathF.Acos(MathF.Min(MathF.Abs(turn.W), 1));
            return room > 0 && angle > .0005f ? Quaternion.Slerp(Quaternion.Identity, turn, MathF.Min(weight, room / angle) * share) : Quaternion.Identity;
        }
    }

    private static ReachMiss HeadMiss(in ReachFrame frame, in ReachGoal goal, in Pivot head, Vector3 offset, Vector3 forward)
    {
        var at = frame.ToWorld(head.Point(offset));
        float error = 0;
        if (goal.Facing != default)
        {
            var final = Vector3.Transform(Vector3.Transform(forward, head.Turn) * frame.Root.Scale, Quaternion.Normalize(frame.Root.Rotation));
            var wanted = goal.Turn == default ? goal.Facing : Vector3.Transform(goal.Facing, Quaternion.Normalize(goal.Turn));
            error = Angle(final, wanted);
        }
        return new(at, goal.Target - at, error);
    }

    private static float Angle(Vector3 a, Vector3 b) =>
        MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)), -1, 1));

    // Inside the reach of a straight back, aiming at the target can fold the body either way.
    // As it comes in towards the waist, spend more of the bend on a single forward arc.
    private static float ForwardFold(Vector3 to, float length, float start)
    {
        to.Z = MathF.Max(0, to.Z);
        return Math.Clamp((start - to.Length() / MathF.Max(length, 1e-6f)) * 1.5f, 0, 1);
    }

    private static void Bow(Span<Pivot> chain, int count, float fraction)
    {
        if (fraction <= 0)
            return;
        for (int i = 0; i < count; i++)
        {
            float pitch = fraction * chain[i].Room;
            chain[i].Room -= pitch;
            Rotate(chain, i, Quaternion.CreateFromAxisAngle(Vector3.UnitX, pitch));
        }
    }

    // Turn each joint a share of the way that would put the point on its target, or just within its radius. The last pass goes all the way.
    private static void Passes(Span<Pivot> chain, in BackTarget point, float fold, int total, int count, int passes, float share, int tip = 4)
    {
        for (int pass = 0; pass < passes; pass++)
            for (int i = 0; i < count; i++)
            {
                ref var joint = ref chain[i];
                if (joint.Room <= .0005f)
                    continue;
                var from = chain[tip].Point(point.Offset);
                var to = point.Target;
                if (point.Radius > 0)
                {
                    float far = Vector3.Distance(from, to);
                    if (far <= point.Radius)
                        return;
                    to += (from - to) * (point.Radius / far);
                }
                from -= joint.At;
                to -= joint.At;
                if (from.LengthSquared() < 1e-8f || to.LengthSquared() < 1e-8f)
                    continue;
                float dot = Vector3.Dot(Vector3.Normalize(from), Vector3.Normalize(to));
                float angle = MathF.Acos(Math.Clamp(dot, -1, 1));
                float step = angle * (pass == passes - 1 ? 1 : share);
                if (fold > 0)
                {
                    // A point close to a pivot can change direction suddenly, with little to gain by turning.
                    float pull = Vector3.Cross(from, to).Length() /
                        MathF.Max(from.LengthSquared(), from.Length() * to.Length());
                    // Nearly opposite directions amplify a small turn on every pass. Share the correction
                    // across the whole reach, including the passes after turning the head.
                    float divisor = float.Lerp(1, total, (1 - dot) * .5f);
                    step = MathF.Min(step, pull * (1 - fold) / (fold * divisor));
                }
                step = MathF.Min(step, joint.Room);
                if (!(step > .0005f))
                    continue;
                joint.Room -= step;
                if (dot <= .99999f)
                    Rotate(chain, i, Quaternion.Slerp(Quaternion.Identity, Aim(from, to, Vector3.UnitZ), step / angle));
            }
    }

    private readonly record struct BackTarget(Vector3 Offset, Vector3 Target, float Radius)
    {
        public BackTarget(in ReachFrame frame, in ReachGoal goal, Vector3 chest, int bone)
            : this(frame.Model[bone].Position - chest, frame.ToModel(goal.Target), goal.Radius) { }

        public ReachMiss Miss(in ReachFrame frame, in Pivot chest, Vector3 target)
        {
            var at = chest.Point(Offset);
            float far = Vector3.Distance(at, Target);
            if (far <= Radius)
                return new(target, default);
            var end = frame.ToWorld(at + (Target - at) * (Radius / far));
            return new(end, target - end);
        }
    }

    // Below a pivot either a forward or a backward bend can lower the shoulder. Follow just the forward arc.
    private static void OneShoulder(Span<Pivot> chain, in BackTarget hand, float forward)
    {
        var shoulder = chain[2].Point(hand.Offset);
        if (Vector3.Distance(shoulder, hand.Target) <= hand.Radius)
            return;
        Vector3 shares = new(.4f, .35f, .25f);
        var room = new Vector3(chain[0].Room, chain[1].Room, chain[2].Room);
        var bow = Vector3.Min(room, shares * (45 * Degree));
        bow *= forward * BendFraction(chain, shoulder, hand.Target, hand.Radius, Vector3.UnitX, bow);
        for (int i = 0; i < 3; i++)
            Rotate(chain, i, Quaternion.CreateFromAxisAngle(Vector3.UnitX, bow[i]));
        if (forward < 1)
        {
            for (int i = 0; i < 3; i++)
                chain[i].Room -= bow[i];
            Passes(chain, hand, 0, 0, count: 3, passes: 4, share: .4f, tip: 2);
            return;
        }

        shoulder = chain[2].Point(hand.Offset);
        var to = hand.Target - shoulder;
        if (to.Length() <= hand.Radius)
            return;
        // Dip or twist with the room left. A vanishing sideways pull must give a vanishing turn.
        var lever = shoulder - (chain[0].At * shares.X + chain[1].At * shares.Y + chain[2].At * shares.Z);
        var axis = Vector3.Cross(lever, to) with { X = 0 };
        float pull = axis.Length();
        if (!(pull > 1e-8f))
            return;
        axis /= pull;
        float strength = MathF.Min(1, 2 * pull / (lever.Length() * to.Length()));
        var dip = Vector3.Min(room - bow, shares * (35 * Degree));
        dip *= BendFraction(chain, shoulder, hand.Target, hand.Radius, axis, dip, strength);
        for (int i = 0; i < 3; i++)
            Rotate(chain, i, Quaternion.CreateFromAxisAngle(axis, dip[i]));
    }

    // Trace the shoulder from the top joint down so each pivot is still in its starting place.
    private static Vector3 OnArc(ReadOnlySpan<Pivot> chain, Vector3 at, Vector3 axis, Vector3 angles)
    {
        for (int i = 2; i >= 0; i--)
            if (angles[i] != 0)
                at = chain[i].At + Vector3.Transform(at - chain[i].At, Quaternion.CreateFromAxisAngle(axis, angles[i]));
        return at;
    }

    // A reach across the arc should take little of it, however far away the goal is.
    private static float Along(Vector3 to, Vector3 travel) =>
        Math.Clamp(2 * Vector3.Dot(to, travel) / MathF.Max(1e-8f, to.Length() * travel.Length()), 0, 1);

    private static float BendFraction(ReadOnlySpan<Pivot> chain, Vector3 shoulder, Vector3 target, float radius,
        Vector3 axis, Vector3 angles, float? strength = null)
    {
        float far = Vector3.Distance(shoulder, target);
        if (far <= radius)
            return 0;
        var travel = OnArc(chain, shoulder, axis, angles) - shoulder;
        float length = travel.Length();
        if (!(length > 1e-6f))
            return 0;
        float limit = strength ?? Along(target - shoulder, travel);
        if (!(limit > 0))
            return 0;
        // Where the arm just grazes its reach sphere, inverting distance alone has unbounded slope.
        // Require half a metre of gain per metre of travel, more when the pull is across the arc.
        const int steps = 8;
        float minimum = .5f * length / (steps * limit);
        float gain = 0;
        for (int i = 1; i <= steps; i++)
        {
            var at = i == steps ? shoulder + travel : OnArc(chain, shoulder, axis, angles * (i / (float)steps));
            float next = MathF.Max(gain + minimum, far - Vector3.Distance(at, target));
            if (next >= far - radius)
                return MathF.Min(limit, (i - 1 + (far - radius - gain) / (next - gain)) / steps);
            gain = next;
        }
        return limit;
    }

    // Each row gives the gain in that arm's reach per radian about each pivot. Solve the two rows
    // together, dropping a constraint when helping the other hand already satisfies it.
    private static void BothShoulders(Span<Pivot> chain, in BackTarget left, in BackTarget right)
    {
        var a0 = chain[2].Point(left.Offset);
        var b0 = chain[2].Point(right.Offset);
        var angles = new Vector3(chain[0].Room, chain[1].Room, chain[2].Room);
        float bow = .5f * (BendFraction(chain, a0, left.Target, left.Radius, Vector3.UnitX, angles) +
            BendFraction(chain, b0, right.Target, right.Radius, Vector3.UnitX, angles));
        Bow(chain, 3, bow);
        Span<Vector3> l = stackalloc Vector3[3], r = stackalloc Vector3[3];
        const float most = .25f;
        // Scale the damping with the body. Nearly opposing rows can otherwise ask for a large
        // turn either way on a change of a fraction of a millimetre.
        float damping = .12f * (Vector3.DistanceSquared(chain[2].Point(left.Offset), chain[0].At) +
            Vector3.DistanceSquared(chain[2].Point(right.Offset), chain[0].At)) + 1e-6f;
        float below = MathF.Max(0, chain[1].At.Y - left.Target.Y) + MathF.Max(0, chain[1].At.Y - right.Target.Y);
        below = MathF.Min(below, Vector3.Distance(a0, chain[0].At) + Vector3.Distance(b0, chain[0].At));
        // Near a vertical reach even a small change in height can cost a large turn.
        // The bow already takes up that slack as the back approaches its limit.
        damping += below * below * (1 - bow);
        const int passes = 14;
        for (int pass = 0; pass < passes; pass++)
        {
            var a = chain[2].Point(left.Offset);
            var b = chain[2].Point(right.Offset);
            var toLeft = left.Target - a;
            var toRight = right.Target - b;
            float x = toLeft.Length() - left.Radius, y = toRight.Length() - right.Radius;
            if (x < .00005f && y < .00005f)
                break;

            var dl = Unit(toLeft, default);
            var dr = Unit(toRight, default);
            // Below the pivots repeated corrections can amplify a tiny pull to either side of the bow.
            float damped = damping + passes * below * MathF.Max(x, y);
            float ll = damped, lr = 0, rr = damped;
            for (int i = 0; i < 3; i++)
            {
                // Take a joint out gradually as it runs out of room.
                float weight = MathF.Min(1, chain[i].Room / most);
                l[i] = Vector3.Cross(a - chain[i].At, dl);
                r[i] = Vector3.Cross(b - chain[i].At, dr);
                ll += weight * l[i].LengthSquared();
                lr += weight * Vector3.Dot(l[i], r[i]);
                rr += weight * r[i].LengthSquared();
                l[i] *= weight;
                r[i] *= weight;
            }
            float u, v;
            if (x > 0 && lr * x >= y * ll)
                (u, v) = (x / ll, 0);
            else if (y > 0 && lr * y >= x * rr)
                (u, v) = (0, y / rr);
            else
            {
                float determinant = ll * rr - lr * lr + 1e-9f;
                (u, v) = ((x * rr - y * lr) / determinant, (y * ll - x * lr) / determinant);
            }

            bool moved = false;
            for (int i = 0; i < 3; i++)
            {
                var axis = l[i] * u + r[i] * v;
                float step = MathF.Min(chain[i].Room, MathF.Min(axis.Length(), most));
                if (!(step > 1e-5f))
                    continue;
                Rotate(chain, i, Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), step));
                chain[i].Room -= step;
                moved = true;
            }
            if (!moved)
                break;
        }
    }

    /// <summary>
    /// Forward pitch in radians to bring the shoulder within radius, up to maximum. Pivots run from the bottom
    /// up, each turning by its share of the pitch. All positions, the axis and radius are in the same space.
    /// </summary>
    public static float PitchForReach(ReadOnlySpan<Vector3> pivots, ReadOnlySpan<float> shares, Vector3 axis,
        Vector3 shoulder, Vector3 target, float radius, float maximum)
    {
        if (pivots.IsEmpty || pivots.Length != shares.Length || !(axis.LengthSquared() is > 0 and < float.PositiveInfinity) ||
            !(radius is >= 0 and < float.PositiveInfinity && maximum is > 0 and <= MathF.PI) ||
            !float.IsFinite(Vector3.DistanceSquared(shoulder, target)) || Vector3.Distance(shoulder, target) <= radius)
            return 0;
        for (int i = 0; i < shares.Length; i++)
            if (!(shares[i] is >= 0 and <= 1) || !float.IsFinite(pivots[i].LengthSquared()))
                return 0;
        axis = Vector3.Normalize(axis);
        float low = 0, high = maximum;
        for (int pass = 0; pass <= 10; pass++)
        {
            float angle = pass == 0 ? maximum : (low + high) * .5f;
            var at = shoulder;
            // Going up the parents in reverse keeps every pivot in its starting place.
            for (int i = pivots.Length - 1; i >= 0; i--)
                at = pivots[i] + Vector3.Transform(at - pivots[i], Quaternion.CreateFromAxisAngle(axis, angle * shares[i]));
            if (Vector3.Distance(at, target) > radius)
            {
                if (pass == 0)
                    return maximum;
                low = angle;
            }
            else
                high = angle;
        }
        return high;
    }
}
