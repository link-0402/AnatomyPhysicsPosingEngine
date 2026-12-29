using System.Numerics;
using System.Runtime.CompilerServices;

namespace Ape.Posing;

/// <summary>
/// Limits at size one, except GroundY and Surface in world space and Sit and PreferredSit in radians.
/// Zero Drop or Rise forbids that movement. Null Sit forbids kneeling. The positive side of Surface is clear.
/// KneeWidth gives the full distance across both knees. LevelHips removes up to all the sideways tilt.
/// </summary>
public readonly record struct ReachBounds(float GroundY, float Drop = .28f, float Rise = 0, float? Sit = 68 * MathF.PI / 180,
    float? KneeStop = null, float KneeAhead = .12f, float Spread = 0, float KneeHeight = .055f, float AnkleHeight = .045f,
    float? PreferredSit = null, bool FromBelow = false, Plane? Surface = null, float Margin = .05f, float? KneeWidth = null,
    float? LevelHips = null);

/// <summary>One of standing, dropping, rising or sitting back on both knees. A zero sit is an upright kneel.</summary>
public readonly record struct ReachPosture(float Drop = 0, float Rise = 0, float? Sit = null, float KneeAhead = 0,
    float Spread = 0, float? KneeWidth = null, float? LevelHips = null)
{
    internal ReachPosture WithSupports(in ReachBounds bounds) => Sit == null ? this :
        this with { KneeWidth = KneeWidth ?? bounds.KneeWidth, LevelHips = LevelHips ?? bounds.LevelHips };
}

/// <summary>One body's glide. Start at default. Copy before a trial and keep only the copy shown.</summary>
public struct ReachGlide
{
    // The caller can reuse its buffers even while we are still coming back from the last reach.
    [InlineArray(3)]
    internal struct GoalBuffer { private ReachGoal first; }
    [InlineArray(BodyReach.BackMoves)]
    internal struct JointBuffer { private BackJoint first; }

    internal GoalBuffer Goals;
    internal JointBuffer Joints;
    internal int JointCount;
    internal ReachState Previous;
    internal double Amount;
    internal float FromDrop;

    /// <summary>Zero at the animation and one at full reach.</summary>
    public readonly float Progress => (float)Amount;
    /// <summary>True when this frame is returning from the previous request, including its last frame at zero.</summary>
    public bool Releasing { get; internal set; }
    /// <summary>The destination used for this frame, including on the way back.</summary>
    public ReachPosture Posture { get; internal set; }
    /// <summary>Number of misses written, in the order of the goals being shown.</summary>
    public int GoalCount { get; internal set; }

    /// <summary>A hips-only glide is going to kneel. Continue from the squat already shown, or
    /// change the final sit before touchdown when both knees are on the same path. Use on a
    /// copy of the glide before the next step, keeping only a successful step.</summary>
    public void LowerTo(in ReachPosture kneel)
    {
        if (Progress <= 0 || Releasing || kneel.Sit == null || kneel.Drop != 0 || kneel == Posture ||
            GoalCount != 1 || Goals[0].Point != ReachPoint.Hips || Posture.Rise > 0) return;
        if (Posture.Sit != null)
        {
            // Width and final sit take effect as the feet come free, after touchdown.
            if (Progress > .5f || Posture.LevelHips != kneel.LevelHips) return;
        }
        else
        {
            FromDrop = Posture.Drop * MotionMath.SmoothStep(Progress);
            Amount = Start;
        }
        Posture = kneel;
    }

    // Reserve up to half of the descent for getting back out of the squat on an early release.
    internal readonly float Start => .25f * MathF.Min(1, FromDrop / .28f);

    internal readonly bool Matches(ReadOnlySpan<ReachGoal> goals, in ReachPosture posture, int jointCount)
    {
        if (Posture != posture || goals.Length != GoalCount || jointCount != JointCount)
            return false;
        for (int i = 0; i < goals.Length; i++)
            if (Goals[i].Point != goals[i].Point)
                return false;
        return true;
    }
}

// Keep the points that prompted the choice. Updating them on each frame would hide slow travel.
internal readonly record struct ReachSpots(Vector3? Head, Vector3? Left, Vector3? Right, Vector3? Hips)
{
    public bool Near(in ReachSpots other) => Same(Head, other.Head) && Same(Left, other.Left) &&
        Same(Right, other.Right) && Same(Hips, other.Hips);

    private static bool Same(Vector3? a, Vector3? b) =>
        a == null || b == null ? a == b : Vector3.DistanceSquared(a.Value, b.Value) <= .06f * .06f;
}

public static partial class BodyReach
{
    /// <summary>Room for the legs, toe turns and the whole back.</summary>
    public const int MaxMoves = TiptoeMoves + BackMoves;

    /// <summary>
    /// Choose a stance for a hip goal alone or for the goals of BendBack. Return parent-first moves and one
    /// world miss per goal. Keep Next only for an accepted pose. Failure leaves both output buffers untouched.
    /// </summary>
    public static ReachResult Solve(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, in ReachBounds bounds,
        Span<ReachMove> moves, Span<ReachMiss> misses, in ReachState previous = default, ReadOnlySpan<BackJoint> joints = default) =>
        SolveCore(frame, goals, bounds, moves, misses, previous, joints, null, 1, null);

    /// <summary>
    /// Solve just this posture, including the back. For a kneel, transfer goes from the squat at Drop to the
    /// full sit. Give the pelvis turn to show in radians, or let it follow the transfer. Next keeps the poles only.
    /// </summary>
    public static ReachResult SolvePosture(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, in ReachBounds bounds,
        in ReachPosture posture, Span<ReachMove> moves, Span<ReachMiss> misses, in ReachState previous = default,
        ReadOnlySpan<BackJoint> joints = default, float transfer = 1, float? hinge = null) =>
        SolveCore(frame, goals, bounds, moves, misses, previous, joints, posture.WithSupports(bounds), transfer, hinge);

    /// <summary>
    /// Advance by step (zero to one) from the current animation. Empty goals release the reach. On a change
    /// of posture or reaching points, keep asking for the new reach while the last one returns to zero.
    /// Give room for three misses. Only a successful step updates the glide and writes the buffers.
    /// </summary>
    public static ReachResult Glide(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, in ReachBounds bounds,
        in ReachPosture destination, float step, Span<ReachMove> moves, Span<ReachMiss> misses,
        ref ReachGlide shown, ReadOnlySpan<BackJoint> joints = default)
    {
        if (!(step is >= 0 and <= 1))
            return default;

        // The two paths meet in the animation. Even at full reach, switching the bend or the supports
        // under a moving body can take the head across the target in one frame.
        var pose = destination.WithSupports(bounds);
        bool release = shown.Progress > 0 && (shown.Releasing || !shown.Matches(goals, pose, joints.Length));
        // Accumulate in double so even many equal steps arrive within one float rounding error.
        double amount = shown.Amount + (release ? -step : step);
        if (release ? amount < 1e-7 : amount > 1 - 1e-7)
            amount = release ? 0 : 1;
        float progress = (float)amount, drop = 0;
        if (shown.FromDrop > 0 && progress < .5f)
        {
            float start = shown.Start;
            drop = shown.FromDrop * MotionMath.SmoothStep(MathF.Min(1, progress / start));
            progress = .5f * MathF.Max(0, progress - start) / (.5f - start);
        }
        var result = SolveCore(drop > 0 ? KneesAhead(frame, drop) : frame, release ? shown.Goals[..shown.GoalCount] : goals, bounds, moves, misses,
            shown.Previous, release ? shown.Joints[..shown.JointCount] : joints,
            release ? shown.Posture : pose, 1, null, progress, drop);
        if (!result.Found)
            return default;
        if (!release)
        {
            goals.CopyTo(shown.Goals);
            joints.CopyTo(shown.Joints);
            shown.GoalCount = goals.Length;
            shown.JointCount = joints.Length;
            shown.Posture = pose;
        }
        shown.Previous = result.Next;
        shown.Amount = amount;
        if (amount == 0 || amount >= .5) shown.FromDrop = 0;
        shown.Releasing = release;
        return result;
    }

    private static ReachResult SolveCore(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, in ReachBounds bounds,
        Span<ReachMove> moves, Span<ReachMiss> misses, in ReachState previous, ReadOnlySpan<BackJoint> joints,
        ReachPosture? posture, float transfer, float? hinge, float progress = 1, float fromDrop = 0)
    {
        if (!frame.Valid || goals.Length is < 1 or > 3 || misses.Length < goals.Length || moves.Length < LegMoves ||
            !(bounds.Drop >= 0 && bounds.Rise >= 0 && bounds.KneeAhead >= 0 && bounds.Spread >= 0 &&
            bounds.KneeHeight >= 0 && bounds.AnkleHeight >= 0 && bounds.Margin >= 0) ||
            !float.IsFinite(bounds.Drop + bounds.Rise + bounds.KneeAhead + bounds.Spread + bounds.KneeHeight +
                bounds.AnkleHeight + bounds.Margin) || !float.IsFinite(bounds.GroundY) ||
            !ValidWidth(bounds.KneeWidth, frame.Unit) || !float.IsFinite(bounds.KneeStop ?? 0) ||
            !((bounds.LevelHips ?? 0) is >= 0 and <= 1) ||
            !((bounds.Sit ?? 0) is >= 0 and <= MathF.PI / 2) ||
            !float.IsFinite(bounds.PreferredSit ?? 0) || bounds.Surface is { } plane &&
                (!(plane.Normal.LengthSquared() is > 0 and < float.PositiveInfinity) || !float.IsFinite(plane.D)))
            return default;

        ReachSpots spots = default;
        int head = -1;
        for (int i = 0; i < goals.Length; i++)
        {
            var goal = goals[i];
            if (!frame.ValidFor(goal.Point))
                return default;
            var at = frame.ToModel(goal.Target) / frame.Unit;
            if (!float.IsFinite(at.LengthSquared()))
                return default;
            switch (goal.Point)
            {
                case ReachPoint.HeadPoint: spots = spots with { Head = at }; head = i; break;
                case ReachPoint.LeftHand: spots = spots with { Left = at }; break;
                case ReachPoint.RightHand: spots = spots with { Right = at }; break;
                case ReachPoint.Hips when goals.Length == 1: spots = spots with { Hips = at }; break;
                default: return default;
            }
        }

        if (!joints.IsEmpty && (joints.Length != BackMoves && (head >= 0 || joints.Length != 3)))
            return default;
        foreach (var joint in joints)
            if (!(joint.Limit >= 0 && joint.Extra >= 0 && float.IsFinite(joint.Limit + joint.Extra)) || !ValidTurn(joint.Bias))
                return default;

        Span<ReachMove> best = stackalloc ReachMove[MaxMoves];
        Span<ReachMiss> ends = stackalloc ReachMiss[3];
        var search = new Search(frame, goals, bounds, previous, joints, spots, head, best, ends);
        var result = posture is { } one ? search.Prescribe(one, transfer, hinge, progress, fromDrop) : search.Choose();
        if (!result.Found || result.MoveCount > moves.Length)
            return default;
        best[..result.MoveCount].CopyTo(moves);
        ends[..goals.Length].CopyTo(misses);
        return result;
    }

    /// <summary>Sit back to a hip joint height with the knee out to one side. All lengths use the same units.</summary>
    public static float SitForHeight(float height, float kneeHeight, float thigh, float lateral, float maximum)
    {
        float projected = Flat(thigh, lateral);
        if (!(thigh > 0 && projected > 0 && maximum > 0) || !float.IsFinite(height - kneeHeight + projected + maximum))
            return 0;
        return MathF.Min(maximum, MathF.Acos(Math.Clamp((height - kneeHeight) / projected, -1, 1)));
    }

    /// <summary>
    /// How far a kneel at a hip joint height has sat down, for a control whose deepest squat is lower than an upright kneel: zero with
    /// the joints as high as in that squat, one at the maximum sit in radians. All lengths use the same units.
    /// </summary>
    public static float SeatForHeight(float height, float squat, float kneeHeight, float thigh, float maximum)
    {
        float from = SitForHeight(squat, kneeHeight, thigh, 0, maximum);
        return Math.Clamp((SitForHeight(height, kneeHeight, thigh, 0, maximum) - from) / MathF.Max(maximum - from, .01f), 0, 1);
    }

    private ref struct Search
    {
        private readonly ReachFrame frame;
        private readonly ReadOnlySpan<ReachGoal> goals;
        private readonly ReachBounds bounds;
        private readonly ReachState previous;
        private readonly ReadOnlySpan<BackJoint> joints;
        private readonly ReachSpots spots;
        private readonly int head;
        private readonly Floor floor;
        private readonly float stop, ahead;
        private Vector3 toShape;
        private readonly Span<ReachMove> best;
        private readonly Span<ReachMiss> ends;
        private ReachResult winner;
        private Quaternion winnerRoll;
        private ReachPosture? contact;
        private float contactCost;
        private bool Hands => head < 0 && spots.Hips == null;
        private bool SideView => goals.Length == 1 && spots.Hips == null && joints.IsEmpty && bounds.Spread == 0;

        public Search(ReachFrame frame, ReadOnlySpan<ReachGoal> goals, ReachBounds bounds, ReachState previous,
            ReadOnlySpan<BackJoint> joints, ReachSpots spots, int head, Span<ReachMove> best, Span<ReachMiss> ends)
        {
            this.frame = frame;
            this.goals = goals;
            this.bounds = bounds;
            this.previous = previous;
            this.joints = joints;
            this.spots = spots;
            this.head = head;
            this.best = best;
            this.ends = ends;
            floor = new(frame, new(bounds.GroundY, 0, KneeHeight: bounds.KneeHeight, AnkleHeight: bounds.AnkleHeight));
            float near = spots.Head?.Z ?? MathF.Min(spots.Left?.Z ?? float.PositiveInfinity, spots.Right?.Z ?? float.PositiveInfinity);
            stop = bounds.KneeStop ?? MathF.Min(near - .02f, .6f);
            ahead = MathF.Min(bounds.KneeAhead, MathF.Max(0, bounds.KneeStop ?? bounds.KneeAhead));
        }

        public ReachResult Prescribe(ReachPosture pose, float transfer, float? hinge, float progress, float fromDrop)
        {
            if (!(pose.Drop >= 0 && pose.Drop <= bounds.Drop && pose.Rise >= 0 && pose.Rise <= bounds.Rise &&
                pose.Spread >= 0 && pose.Spread <= bounds.Spread && pose.KneeAhead >= 0 && pose.KneeAhead <= ahead &&
                transfer is >= 0 and <= 1 && progress is >= 0 and <= 1 && (hinge ?? 0) is >= 0 and <= MathF.PI / 2) ||
                pose.Rise > 0 && (pose.Drop > 0 || pose.Sit != null) ||
                pose.Sit is { } angle && !(angle >= -12 * Degree && angle <= bounds.Sit) ||
                pose.Sit == null && (pose.KneeAhead != 0 || pose.Spread != 0 || pose.KneeWidth != null ||
                    pose.LevelHips != null || transfer != 1) ||
                (hinge ?? 0) != 0 && (pose.Sit == null || transfer == 0))
                return default;

            Try(pose, transfer: transfer, shownHinge: hinge);
            if (winner.Found && progress < 1)
                return GlideTo(pose, progress, fromDrop);
            return winner with { Cost = 0, Next = new(winner.Next.LeftPole, winner.Next.RightPole) };
        }

        private ReachResult GlideTo(ReachPosture pose, float progress, float fromDrop)
        {
            // A straight knee starts bending with the square root of the drop. Ease into it.
            float amount = MotionMath.SmoothStep(progress);
            float hinge = winner.Hinge * progress;
            var roll = Quaternion.Identity;
            var legs = pose.Sit is { } sit
                ? Kneel(frame, new(bounds.GroundY, sit, pose.KneeAhead, pose.Spread, bounds.KneeHeight,
                    bounds.AnkleHeight, Drop: fromDrop, Transfer: progress, KneeWidth: pose.KneeWidth, LevelHips: pose.LevelHips ?? 0),
                    best, previous, false, Quaternion.CreateFromAxisAngle(floor.Left, hinge), bounds.KneeStop, out roll)
                : pose.Rise > 0 ? Tiptoe(frame, pose.Rise * amount, best, previous)
                : Squat(frame, pose.Drop * amount, false, best, previous);
            if (!legs.Found || !Clear(best, out _, out _))
                return default;

            if (spots.Hips != null)
            {
                legs = Balance(frame, legs, best, roll);
                ends[0] = new(legs.Hips, goals[0].Target - legs.Hips);
            }
            else
                GlideBack(frame, goals, best[0], best[legs.MoveCount..winner.MoveCount], ends, progress, winnerRoll, roll);
            foreach (var miss in ends[..goals.Length])
                if (!miss.Valid)
                    return default;
            return legs with { MoveCount = spots.Hips != null ? legs.MoveCount : winner.MoveCount, Hinge = hinge,
                Remaining = ends[head < 0 ? 0 : head].Remaining };
        }

        public ReachResult Choose()
        {
            if (previous.Posture is { } kept && Allowed(kept))
            {
                Try(kept);
                if (winner.Found && previous.Spots.Near(spots))
                    return winner with { Next = winner.Next with { Spots = previous.Spots } };
            }
            float margin = winner.Found ? bounds.Margin : 0;
            if (bounds.Rise > 0 && !Hands && frame.Rig.CanTiptoe)
            {
                Try(new(Rise: bounds.Rise), margin);
                Try(new(Rise: .5f * bounds.Rise), margin);
            }
            Try(default, margin);
            if (bounds.Drop > 0)
            {
                ReadOnlySpan<float> drops = [.06f, .12f, .2f, .28f];
                foreach (float d in drops)
                    if (d < bounds.Drop)
                        Try(new(Drop: d), margin);
                Try(new(Drop: bounds.Drop), margin);
            }
            if (bounds.Sit is not { } maximum)
                return Finish();

            if (head >= 0 && (bounds.Spread > 0 || ahead > .12f))
            {
                Span<Pivot> shape = stackalloc Pivot[BackMoves];
                var point = Shape(shape, goals[head], out _);
                toShape = frame.ToModel(goals[head].Target) - shape[4].Point(point);
                // Try the height of the authored shape itself, including the loss of height to spread.
                var left = new Leg(frame, frame.Rig.Left, frame.Left);
                var right = new Leg(frame, frame.Rig.Right, frame.Right);
                float spread = bounds.Spread * frame.Unit;
                float a = left.Projected(floor, spread), b = right.Projected(floor, spread);
                bool useLeft = a - floor.Height(left.Hip) <= b - floor.Height(right.Hip);
                float height = floor.Height((useLeft ? left.Hip : right.Hip) + toShape);
                Sitting(SitForHeight(height, floor.Knee, useLeft ? a : b, 0, maximum), margin);
                // A wide kneel loses height to the spread. For a high contact, also
                // offer an upright kneel with the knees directly under the hips.
                if (goals[head].Travel.HasValue && height > floor.Knee + (useLeft ? a : b) && bounds.KneeWidth == null)
                {
                    float half = .5f * MathF.Abs(floor.Side(left.Hip - right.Hip)) / frame.Unit;
                    if (half > 0 && half < bounds.Spread)
                        Sitting(0, margin, half);
                }
            }
            ReadOnlySpan<float> sits = [-12, 0, 12, 24, 36, 48, 58, 68];
            foreach (float degrees in sits)
                if (degrees * Degree < maximum)
                    Sitting(degrees * Degree, margin);
            Sitting(maximum, margin);
            if (bounds.PreferredSit is { } preferred)
            {
                for (int i = 4; i >= 0; i--)
                {
                    float sit = preferred - i * 2 * Degree;
                    if (sit >= -12 * Degree && sit <= maximum)
                        Sitting(sit, margin);
                }
            }
            if (winner.Next.Posture is { Sit: { } angle } kneel && !Hands && bounds.PreferredSit == null)
                Refine(kneel, MathF.Max(-12 * Degree, angle - 12 * Degree), MathF.Min(maximum, angle + 12 * Degree), margin);
            return Finish();
        }

        // Keep the side view's choice wherever it reaches. Only the live pose can tell us that.
        private ReachResult Finish()
        {
            if (contact is { } pose && !Reached(ends[0]))
            {
                winner = default;
                Try(pose);
            }
            return winner;
        }

        private bool Reached(ReachMiss miss)
        {
            float room = (Hands ? .002f : .03f) * frame.Unit;
            return Vector3.DistanceSquared(frame.ToModel(miss.At), frame.ToModel(goals[0].Target)) <= room * room;
        }

        // A stop inferred from a moving goal may sway a little. The caller's limits still hold through ahead.
        private bool Allowed(ReachPosture pose) =>
            pose.Drop <= bounds.Drop && pose.Rise <= bounds.Rise && (pose.Rise == 0 || !Hands && frame.Rig.CanTiptoe) &&
            (pose.Sit == null || pose.Sit <= bounds.Sit && FitsSpread(pose.Spread, bounds.Spread, goals) && pose.KneeWidth == bounds.KneeWidth &&
                pose.LevelHips == bounds.LevelHips && pose.KneeAhead <= ahead &&
                (pose.Spread > 0 || pose.KneeAhead <= MathF.Max(0, stop) + .03f));

        private void Sitting(float sit, float margin, float? spread = null)
        {
            float z = MathF.Min(.12f, MathF.Min(ahead, MathF.Max(0, stop)));
            var pose = new ReachPosture(Sit: sit, KneeAhead: z, Spread: spread ?? bounds.Spread, KneeWidth: bounds.KneeWidth,
                LevelHips: bounds.LevelHips);
            Try(pose, margin);
            // A longer reach may also bring both knees straight ahead. Without the
            // clearance of a wide stance they must still stop short of the target.
            float room = bounds.Spread > 0 ? ahead : MathF.Min(ahead, MathF.Max(0, stop));
            if (room > z && head >= 0)
            {
                Span<ReachMove> legs = stackalloc ReachMove[LegMoves];
                if (!Kneel(frame, new(bounds.GroundY, sit, z, pose.Spread, bounds.KneeHeight, bounds.AnkleHeight,
                    KneeWidth: pose.KneeWidth, LevelHips: pose.LevelHips ?? 0), legs, default, true,
                    Quaternion.Identity, bounds.KneeStop, out _).Found)
                    return;
                float fit = Math.Clamp(z + floor.Depth(toShape - legs[0].Translation) / frame.Unit, 0, room);
                if (MathF.Abs(fit - z) >= .01f)
                    Try(pose with { KneeAhead = fit }, margin);
            }
        }

        // A small change in the target can otherwise jump from one twelve-degree sample to the next.
        private void Refine(ReachPosture pose, float low, float high, float margin)
        {
            const float golden = .618034f;
            float a = high - golden * (high - low), b = low + golden * (high - low);
            float x = Try(pose with { Sit = a }, margin), y = Try(pose with { Sit = b }, margin);
            for (int i = 0; i < 10; i++)
            {
                if (x <= y)
                {
                    high = b; b = a; y = x;
                    a = high - golden * (high - low);
                    x = Try(pose with { Sit = a }, margin);
                }
                else
                {
                    low = a; a = b; x = y;
                    b = low + golden * (high - low);
                    y = Try(pose with { Sit = b }, margin);
                }
            }
        }

        private float Try(ReachPosture pose, float margin = 0, float transfer = 1, float? shownHinge = null)
        {
            Span<ReachMove> trial = stackalloc ReachMove[MaxMoves];
            Span<ReachMiss> misses = stackalloc ReachMiss[3];
            bool pair = Hands && goals.Length == 2;
            float cost = 0, hinge = shownHinge ?? 0;
            float depth = 0;
            if (SideView && shownHinge == null)
            {
                var forecast = SideShift(pose, out depth);
                cost = Effort(pose, forecast, out hinge);
                hinge *= transfer;
            }
            ReachResult legs = default;
            var roll = Quaternion.Identity;
            if (pose.Sit is { } angle)
            {
                var target = new KneelTarget(bounds.GroundY, angle, pose.KneeAhead, pose.Spread, bounds.KneeHeight,
                    bounds.AnkleHeight, pose.Drop, KneeWidth: pose.KneeWidth, LevelHips: pose.LevelHips ?? 0);
                if (!SideView && shownHinge == null && spots.Hips == null && !pair)
                {
                    // Price the full sit before tipping the pelvis, then place the supports under the tipped hips.
                    legs = Kneel(frame, target, trial, previous, true, Quaternion.Identity, bounds.KneeStop, out roll);
                    if (!legs.Found)
                        return float.PositiveInfinity;
                    cost = Effort(pose, trial[0].Translation, out hinge);
                    hinge *= transfer;
                }
                if (!legs.Found || hinge != 0 || transfer != 1)
                    legs = Kneel(frame, target with { Transfer = transfer }, trial, previous, false,
                        Quaternion.CreateFromAxisAngle(floor.Left, hinge), bounds.KneeStop, out roll);
            }
            else
                legs = pose.Rise > 0 ? Tiptoe(frame, pose.Rise, trial, previous) : Squat(frame, pose.Drop, false, trial, previous);
            if (!legs.Found || !Clear(trial, out var leftKnee, out var rightKnee))
                return float.PositiveInfinity;
            var shift = trial[0].Translation;
            if (!SideView)
                depth = MathF.Max(floor.Depth(leftKnee), floor.Depth(rightKnee)) / frame.Unit;
            cost += pose.Sit is { } sit ? KneelCost(sit, pose.KneeAhead) :
                3.5f * pose.Drop + 6 * pose.Rise + 30 * MathF.Max(0, depth - (stop - .10f));
            int count = legs.MoveCount;
            if (spots.Hips is { } hips)
            {
                count = Balance(frame, legs, trial, roll).MoveCount;
                misses[0] = new(legs.Hips, goals[0].Target - legs.Hips);
                if (!misses[0].Valid)
                    return float.PositiveInfinity;
                cost += 40 * Vector3.Distance(hips, (frame.Model[frame.Rig.Body].Position + shift) / frame.Unit);
            }
            else
            {
                if (!SideView && !pair && pose.Sit == null)
                    cost += Effort(pose, shift, out hinge);

                var root = frame.Root with { Position = frame.ToWorld(shift) };
                var upper = new ReachFrame(frame.Rig, frame.Model, root, frame.Unit);
                int turns = BendBack(upper, goals, trial[count..], misses, joints, pose.Sit == null ? 0 : transfer,
                    trial[0].Rotation, roll);
                if (turns == 0)
                    return float.PositiveInfinity;
                if (head >= 0 && goals[head].Travel.HasValue)
                    cost += 40 * Vector3.Distance(frame.ToModel(misses[head].At), frame.ToModel(goals[head].Target)) / frame.Unit;
                if (pair)
                    cost += ShoulderCost(pose, trial[count..], roll);
                if (goals.Length > 1)
                    for (int i = 0; i < goals.Length; i++)
                        if (i != head)
                            cost += 40 * Vector3.Distance(frame.ToModel(misses[i].At), frame.ToModel(goals[i].Target)) / frame.Unit;
                count += turns;
            }
            if (!float.IsFinite(cost))
                return float.PositiveInfinity;
            if (SideView && Reached(misses[0]) &&
                (contact == null || cost + (contact == previous.Posture ? margin : 0) < contactCost))
            {
                contact = pose;
                contactCost = cost;
            }
            if (!winner.Found || cost + (winner.Next.Posture == previous.Posture ? margin : 0) < winner.Cost)
            {
                trial[..count].CopyTo(best);
                misses[..goals.Length].CopyTo(ends);
                var next = legs.Next with { Posture = pose, Spots = spots };
                winnerRoll = roll;
                winner = legs with { MoveCount = count, Cost = cost, Hinge = hinge, Next = next,
                    Remaining = misses[head < 0 ? 0 : head].Remaining };
            }
            return cost;
        }

        private bool Clear(scoped ReadOnlySpan<ReachMove> moves, out Vector3 left, out Vector3 right)
        {
            left = Knee(frame.Rig.Left, moves[1].Rotation, moves[0]);
            right = Knee(frame.Rig.Right, moves[4].Rotation, moves[0]);
            return MathF.Min(floor.Height(left), floor.Height(right)) >= floor.Ground - Roundoff &&
                (bounds.Surface is not { } plane || Plane.DotCoordinate(plane, frame.ToWorld(left)) >= 0 &&
                Plane.DotCoordinate(plane, frame.ToWorld(right)) >= 0);
        }

        private Vector3 Knee(ReachRig.Leg leg, Quaternion turn, in ReachMove body)
        {
            var at = frame.Model[leg.Thigh].Position;
            var pivot = frame.Model[frame.Rig.Body].Position;
            var hip = pivot + Vector3.Transform(at - pivot, body.Rotation);
            return body.Translation + hip + Vector3.Transform(frame.Model[leg.Knee].Position - at, turn * body.Rotation);
        }

        private float KneelCost(float sit, float z)
        {
            float part = bounds.PreferredSit is { } preferred ? (sit - preferred) / (30 * Degree) : sit / (68 * Degree);
            return (Hands ? 1.6f : .8f) + .5f * part * part + (bounds.PreferredSit == null ? .6f : .1f) * MathF.Max(0, z - .15f);
        }

        // Compare stances in the forward plane of the resting body. A heel rise counts as a negative
        // drop here, including its forward travel. The actual feet still roll about their toes.
        private Vector3 SideShift(ReachPosture pose, out float depth)
        {
            var leg = frame.Rig.Left;
            var rest = frame.Rig.Rest;
            var hip = rest[leg.Thigh].Position with { X = 0 };
            var knee = rest[leg.Knee].Position with { X = 0 };
            float thigh = Vector3.Distance(hip, knee);
            if (pose.Sit is { } sit)
            {
                depth = pose.KneeAhead;
                float low = floor.Knee - hip.Y;
                float height = low + thigh * MathF.Cos(sit);
                float back = MathF.CopySign(Flat(thigh, height - low), sit);
                return new(0, height, depth * frame.Unit - back - hip.Z);
            }

            var ankle = rest[leg.Ankle].Position with { X = 0 };
            float shin = Vector3.Distance(knee, ankle);
            float down = (pose.Drop - pose.Rise) * frame.Unit;
            var shift = new Vector3(0, -down, -.3f * down);
            var line = ankle - (hip + shift);
            float far = MathF.Max(.0001f * frame.Unit, MathF.Min(line.Length(), thigh + shin - .0001f * frame.Unit));
            float along = Math.Clamp((thigh * thigh + far * far - shin * shin) / (2 * far), -thigh, thigh);
            depth = (hip.Z + shift.Z + (line.Z * along - line.Y * Flat(thigh, along)) / far) / frame.Unit;
            return shift;
        }

        // Price the bend from the hips, where a kneeling body can hinge. The live reach starts higher up
        // at the first back joint. Its misses, including those of any other goals, go back to the caller.
        private float Effort(ReachPosture pose, Vector3 shift, out float hinge)
        {
            bool down = pose.Sit != null;
            ReadOnlySpan<float> forward = down ? [95, 30, 30, 38, 34] : [38, 26, 26, 34, 30];
            ReadOnlySpan<float> backward = [12, 6, 6, 20, 25];
            Span<float> positive = stackalloc float[5], negative = stackalloc float[5];
            int count = Hands ? 3 : 5;
            for (int i = 0; i < count; i++)
            {
                positive[i] = joints.IsEmpty ? forward[i] * Degree : joints[i].Limit;
                negative[i] = joints.IsEmpty ? backward[i] * Degree : joints[i].Limit;
            }

            float cost = 0;
            Span<float> angles = stackalloc float[5];
            angles.Clear();
            var goal = goals[Hands ? 0 : head];
            Span<Pivot> chain = stackalloc Pivot[5];
            chain = chain[..count];
            var point = Shape(chain, goal, out var bias);
            for (int i = 0; i < count; i++)
                chain[i].At += shift;
            var target = frame.ToModel(goal.Target);
            if (SideView)
                target.X = 0;
            // Below the waist keep the pelvis tipped forward even when the price favours bending back.
            float fold = 0;
            if (down && !Hands && joints.IsEmpty)
            {
                var to = target - chain[0].At;
                to.Y = MathF.Max(0, to.Y);
                fold = ForwardFold(to, Vector3.Distance(chain[4].At, chain[0].At), 1);
            }
            // A low hand can price about the same bent either way. Let the pelvis cover part of the gap
            // on a forward arc and leave the exact reach to the shoulder.
            hinge = 0;
            if (down && Hands && joints.IsEmpty)
            {
                var shoulder = chain[2].Point(point);
                var lever = shoulder - chain[0].At;
                var travel = Vector3.Transform(lever, Quaternion.CreateFromAxisAngle(floor.Left, positive[0])) - lever;
                var to = target - shoulder;
                float fraction = (to.Length() - goal.Radius) / MathF.Max(travel.Length(), 1e-6f);
                hinge = .6f * positive[0] * Math.Clamp(fraction, 0, Along(to, travel));
            }
            bool held = !Hands && positive[3] == 0 && positive[4] == 0;
            if (held)
            {
                PricePasses(chain, point, target, 0, positive, negative, angles, 1, 4, .5f);
                PricePasses(chain, point, target, 0, positive, negative, angles, 3, 4, .5f);
            }
            else
                PricePasses(chain, point, target, Hands ? goal.Radius : 0, positive, negative, angles,
                    count, Hands ? 10 : 8, .4f);

            var onto = goal.Facing;
            if (!Hands && onto != default)
            {
                onto = Vector3.Transform(onto, Quaternion.Conjugate(Quaternion.Normalize(frame.Root.Rotation))) / frame.Root.Scale;
                if (SideView)
                {
                    // A nearly sideways look has no reliable pitch.
                    var flat = onto with { X = 0 };
                    onto = flat.LengthSquared() > .04f * onto.LengthSquared() ? flat : default;
                }
            }
            if (!Hands && onto != default && (joints.IsEmpty || joints[4].Extra > 0))
            {
                var bone = frame.Rig.Back[4];
                var face = SideView ? Quaternion.Identity :
                    Quaternion.Normalize(frame.Model[bone].Rotation * Quaternion.Conjugate(frame.Rig.Rest[bone].Rotation));
                var looks = Vector3.Transform(Vector3.UnitZ, chain[4].Turn * bias * face);
                var turn = Aim(looks, onto, Vector3.UnitY);
                float limit = joints.IsEmpty ? 40 * Degree : joints[4].Extra;
                float by = MathF.Abs(TurnAngle(turn));
                if (by > limit)
                    turn = Quaternion.Slerp(Quaternion.Identity, turn, limit / by);
                angles[4] = PriceTurn(chain, 4, turn, positive[4] + (joints.IsEmpty ? 25 * Degree : limit), negative[4]);
                Span<float> extra = stackalloc float[4];
                for (int i = 0; i < 4; i++)
                    extra[i] = positive[i] + (joints.IsEmpty ? 8 * Degree : joints[i].Extra);
                PricePasses(chain, point, target, 0, extra, negative, angles, 4, 6, .5f);
            }
            var end = chain[^1].Point(point);
            // A contact is charged for its measured miss in Try, after the face turns.
            if (!goal.Travel.HasValue)
                cost += 40 * MathF.Max(0, Vector3.Distance(end, target) - (Hands ? goal.Radius : 0)) / frame.Unit;
            if (!Hands)
            {
                float high = floor.Height(chain[^1].At);
                if (down && (high < floor.Ground + .07f * frame.Unit || floor.Height(end) < floor.Ground + .015f * frame.Unit))
                    cost += 5;
                if (bounds.FromBelow && high > floor.Height(target))
                    cost += goal.Travel.HasValue ? 40 * (high - floor.Height(target)) / frame.Unit : 5;
            }
            for (int i = 0; i < count; i++)
            {
                float limit = angles[i] >= 0 ? positive[i] : negative[i];
                if (limit > 0 && (!Hands || angles[i] > 0))
                {
                    float part = angles[i] / limit;
                    cost += part * part;
                }
            }
            if (Hands && down)
                cost += 1.5f * MathF.Max(0, angles[0] + angles[1] + angles[2] - 55 * Degree) / (30 * Degree);
            if (down && !Hands && joints.IsEmpty)
            {
                var turnAtBase = chain[0].Turn;
                var axis = new Vector3(turnAtBase.X, turnAtBase.Y, turnAtBase.Z);
                float pitch = 2 * MathF.Atan2(Vector3.Dot(axis, floor.Left), turnAtBase.W);
                if (pitch > .02f)
                    hinge = .6f * pitch;
                hinge = float.Lerp(hinge, .6f * positive[0], fold);
            }
            return cost;
        }

        // Both distances depend on the same bend. Charge it once, excluding the authored shape.
        private float ShoulderCost(ReachPosture pose, scoped ReadOnlySpan<ReachMove> turns, Quaternion roll)
        {
            bool down = pose.Sit != null;
            ReadOnlySpan<float> forward = down ? [95, 30, 30] : [38, 26, 26];
            float cost = 0, sum = 0;
            var below = Quaternion.Identity;
            for (int i = 0; i < 3; i++)
            {
                var joint = joints.IsEmpty ? new BackJoint(forward[i] * Degree) : joints[i];
                var bias = joint.Bias == default ? Quaternion.Identity : Quaternion.Normalize(joint.Bias);
                if (roll != Quaternion.Identity)
                {
                    bias *= CounterRoll(roll, i, below);
                    below = turns[i].Rotation * below;
                }
                float bend = TurnAngle(turns[i].Rotation * Quaternion.Conjugate(bias));
                sum += bend;
                if (joint.Limit > 0)
                {
                    float part = bend / joint.Limit;
                    cost += part * part;
                }
            }
            return down ? cost + 1.5f * MathF.Max(0, sum - 55 * Degree) / (30 * Degree) : cost;
        }

        private Vector3 Shape(scoped Span<Pivot> chain, in ReachGoal goal, out Quaternion bias)
        {
            bias = Quaternion.Identity;
            var bones = frame.Rig.Back;
            var model = SideView ? frame.Rig.Rest : frame.Model;
            chain[0] = new(model[frame.Rig.Body].Position, 0);
            for (int i = 1; i < chain.Length; i++)
                chain[i] = new(model[bones[i]].Position, 0);
            var point = Hands ? model[goal.Point == ReachPoint.LeftHand ? frame.Rig.LeftShoulder : frame.Rig.RightShoulder].Position -
                chain[2].At : Vector3.Transform(goal.Offset, Quaternion.Normalize(model[bones[4]].Rotation));
            if (SideView)
            {
                for (int i = 0; i < chain.Length; i++)
                    chain[i].At.X = 0;
                point.X = 0;
            }
            if (!joints.IsEmpty)
            {
                for (int i = 0; i < chain.Length; i++)
                    if (joints[i].Bias != default)
                        Rotate(chain, i, Quaternion.Normalize(joints[i].Bias));
                bias = chain[^1].Turn;
                point = Vector3.Transform(point, bias);
                // The authored shape costs nothing. Only charge deviations from it.
                for (int i = 0; i < chain.Length; i++)
                    chain[i].Turn = Quaternion.Identity;
            }
            return point;
        }

        private static void PricePasses(Span<Pivot> chain, Vector3 point, Vector3 target, float radius,
            ReadOnlySpan<float> positive, ReadOnlySpan<float> negative, Span<float> angles, int count, int passes, float share)
        {
            for (int pass = 0; pass < passes; pass++)
                for (int i = 0; i < count; i++)
                {
                    var end = chain[^1].Point(point);
                    var want = target;
                    if (radius > 0)
                    {
                        float far = Vector3.Distance(end, target);
                        if (far <= radius)
                            return;
                        want += (end - target) * (radius / far);
                    }
                    var from = end - chain[i].At;
                    var to = want - chain[i].At;
                    if (from.LengthSquared() < 1e-10f || to.LengthSquared() < 1e-10f)
                        continue;
                    var turn = Aim(from, to, Vector3.UnitZ);
                    if (pass < passes - 1)
                        turn = Quaternion.Slerp(Quaternion.Identity, turn, share);
                    angles[i] = PriceTurn(chain, i, turn, positive[i], negative[i]);
                }
        }

        // A later pass may undo a bend. Limit the turn relative to its moved parent, not the distance travelled.
        private static float PriceTurn(Span<Pivot> chain, int i, Quaternion by, float positive, float negative)
        {
            var parent = i == 0 ? Quaternion.Identity : chain[i - 1].Turn;
            var was = chain[i].Turn * Quaternion.Conjugate(parent);
            var want = Quaternion.Normalize(by * was);
            float angle = TurnAngle(want);
            float limited = Math.Clamp(angle, -negative, positive);
            if (limited != angle)
                want = Quaternion.Slerp(Quaternion.Identity, want, limited / angle);
            Rotate(chain, i, want * Quaternion.Conjugate(was));
            return limited;
        }

        private static float TurnAngle(Quaternion turn) =>
            MathF.CopySign(2 * MathF.Atan2(new Vector3(turn.X, turn.Y, turn.Z).Length(), MathF.Abs(turn.W)), turn.X * turn.W);
    }
}
