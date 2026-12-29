using System.Numerics;

namespace Ape.Posing;

public static partial class ArmPlacer
{
    // Differences worth changing the way round for, in metres, degrees and shares of a joint's range.
    private const float MissMargin = .001f, TurnMargin = 5, StrainMargin = .05f;
    // How many degrees nearer the turn asked for the harder end of the roll must be to win. Half the stretch neither end reaches.
    private const float EaseMargin = 180 - HandRoll - ForeRoll;
    // Extra depth beyond the drawn pose and the allowed press, in metres.
    private const float Touch = .01f;

    /// <summary>Whether a stroke without measured geometry reaches the requested point after wrist and collar correction.</summary>
    public static bool HoldsStroke(in PalmPlacement made, bool returning)
    {
        // A limited roll can put the wrist elsewhere and still land the hand. Allow a held grip
        // one extra contact width through a sway. Shortfall counts here, even at full extension.
        return made.Pose.Found && made.Miss <= (returning ? 2 : 3) * Touch &&
            made.Depth <= Touch + (returning ? 0 : LimbClear.Sinks) && made.Pose.Strain.Most <= 1;
    }

    /// <summary>
    /// Whether to leave the current way round for another. Start with the caller's usual pick and keep its identity
    /// across frames. Compare both from default history, then place the winner with the last arm's history.
    /// A clear hold within Keep stays put even if another would be easier. A miss due to arm length alone doesn't count.
    /// </summary>
    public static bool Prefer(in PalmPlacement current, in PalmPlacement other)
    {
        if (!other.Pose.Found || !(other.Depth <= Touch))
            return false;
        if (!current.Pose.Found)
            return true;
        var a = current.Settled;
        bool blocked = current.Depth > Touch + LimbClear.Sinks;
        if (!blocked && a.Miss <= MissMargin && a.Turn <= TurnMargin && a.Keep <= 1)
            return false;
        var b = other.Settled;
        // A smaller gain needs help from the next measure. Don't trade a worse turn for less strain.
        if (a.Miss - b.Miss > MissMargin + current.RollGap + other.RollGap)
            return true;
        if (b.Miss > a.Miss + 1e-5f)
            return false;
        if (a.Turn - b.Turn > TurnMargin)
            return true;
        if (b.Turn > a.Turn + .001f)
            return false;
        if (blocked)
            return true;
        return MathF.Abs(a.Take - b.Take) > StrainMargin && b.Take < a.Take;
    }

    /// <summary>
    /// Place the hand as in Trial, trying to clear a crossing arm by swinging the elbow, then by fitting the collar.
    /// Supply the links and drawn hand turn as for <see cref="Penetration"/>. Up to 10 mm of extra depth counts as
    /// contact. An earlier repair can stay through a sway. A nonzero requested swing is left alone.
    /// The optional collar pivot and maximum extra turn (degrees) refer to the arm as it hangs after any follow.
    /// </summary>
    public static PalmPlacement Place(ArmBones arm, in ArmHang hang, in PalmGoal goal, in ArmPlaceHistory previous, float seconds,
        out ArmPlaceHistory next, ReadOnlySpan<BodyLink> links, int actor, Quaternion drawnHand, bool otherPending = false,
        (Part Part, Vector3 Point, float Radius)? held = null, float? allowance = null, (Vector3 Pivot, float Most)? collar = null)
    {
        var search = new PlacementSearch(arm, hang, goal, previous, seconds, links, actor, drawnHand, otherPending, held, allowance);
        return search.Place(collar, out next);
    }

    private readonly ref struct PlacementSearch(ArmBones arm, ArmHang hang, PalmGoal goal, ArmPlaceHistory previous, float seconds,
        ReadOnlySpan<BodyLink> links, int actor, Quaternion drawnHand, bool otherPending, (Part Part, Vector3 Point, float Radius)? held, float? allowance)
    {
        private readonly ReadOnlySpan<BodyLink> obstacles = links;
        private const float Step = 5, CollarPace = 30;
        private const float FullDepth = .013f, ReleaseDepth = .005f;
        // A blocked arm looks for a way out this often, seconds, while it is about as deep, metres.
        private const float SearchAgain = .1f, SameDepth = .002f;
        // Metres and degrees a second for an automatic repair.
        private const float WristSpeed = .18f, ElbowSpeed = .6f, HandSpeed = 180, SwingSpeed = 120;
        private readonly float elapsed = seconds > 0 ? MathF.Min(seconds, .1f) : 0;
        // As for a dragged limb, ten centimetres of elbow travel must buy four millimetres of depth.
        private const float Price = .04f;

        private float Sunk(in ArmTurns pose) => Penetration(obstacles, actor, arm.Left ? BodySide.Left : BodySide.Right,
            drawnHand, pose, otherPending, held, allowance);

        public PalmPlacement Place((Vector3 Pivot, float Most)? collar, out ArmPlaceHistory next)
        {
            var plain = Trial(arm, hang, goal, previous, seconds, out next);
            if (!plain.Pose.Found)
                return plain;
            plain = plain with { Depth = Sunk(plain.Pose.Arm) };
            var (pivot, most) = collar ?? (previous.FitPivot, 0f);
            if (!float.IsFinite(pivot.LengthSquared()))
                (pivot, most) = (previous.FitPivot, 0);

            var repair = default(PalmPlacement);
            (int, float, float, float)? blocked = null;
            if (goal.Swing == 0 && !obstacles.IsEmpty && (plain.Depth > Touch || previous.Clearing || plain.Unpaced.HasValue))
            {
                repair = Repair(plain, pivot, most, out var tried, out blocked);
                if (repair.Pose.Found)
                    next = tried;
            }

            // Even a refused step, an empty scene or a hand taken over by the user must let the collar go at its pace.
            var shown = repair.Pose.Found ? repair : plain;
            if (previous.Fit != default && !repair.Pose.Found)
                shown = StepTo(plain, pivot, Quaternion.Identity, goal.Swing, out next);

            if (goal.Swing == 0 && previous.Elbow.HasValue)
                shown = Pace(shown, pivot, ref next);
            next.Clearing = repair.Pose.Found && (next.Fit != default || next.Swing != 0);
            next.Blocked = blocked;
            next.Aim = (Wrist(goal), goal.Hand);
            return shown;
        }

        private PalmPlacement Repair(in PalmPlacement plain, Vector3 pivot, float most, out ArmPlaceHistory next, out (int, float, float, float)? blocked)
        {
            next = default;
            blocked = null;
            // Compare against the unswung arm, before the step back from the last repair.
            var start = plain;
            if (plain.Unpaced.HasValue)
            {
                start = Trial(arm, hang, goal, default, 0, out _);
                start = start with { Depth = Sunk(start.Pose.Arm) };
            }

            // A breathing body can cross the edge each way. Keep a working repair until it has room to unwind.
            var kept = default(PalmPlacement);
            if (previous.Clearing && start.Depth > ReleaseDepth && (previous.Fit == default || CanKeepFit(most)))
            {
                var last = previous.Fit == default ? Quaternion.Identity : previous.Fit;
                var held = StepTo(plain, pivot, last, previous.Swing ?? 0, out next);
                if (held.Depth < start.Depth && held.Depth <= Touch && KeepsHand(start, held))
                {
                    if (held.Depth <= LimbClear.Sinks)
                        return held;
                    kept = held;
                }
            }
            if (start.Depth <= Touch)
                return kept;
            var target = Find(start, pivot, most, out blocked);
            if (!target.Pose.Found)
                return kept;

            // A fresh arm goes straight to the result, so frame pacing alone can't soften first contact.
            float share = MotionMath.SmoothStep(MathF.Min(1, (start.Depth - Touch) / (FullDepth - Touch)));
            var delta = share == 1 ? target.CollarDelta : Quaternion.Slerp(Quaternion.Identity, target.CollarDelta, share);
            var step = StepTo(plain, pivot, delta, target.Pose.Swing * share, out var tried);
            // A paced step needs the same room as the route that got through the scan.
            if (!KeepsHand(start, step) || step.Depth > start.Depth + LimbClear.Sinks || kept.Pose.Found && kept.Depth <= step.Depth)
                return kept;
            next = tried;
            return step;
        }

        private bool CanKeepFit(float most) => most > 0 && TurnMiss(Quaternion.Identity, previous.Fit) <= most + .001f;

        private PalmPlacement Find(in PalmPlacement start, Vector3 pivot, float most, out (int, float, float, float)? blocked)
        {
            blocked = null;
            if (previous.Fit != default && CanKeepFit(most))
            {
                var moved = Turn(hang, pivot, previous.Fit);
                var kept = Trial(arm, moved, goal with { Swing = previous.Swing ?? 0 }, default, 0, out _);
                if (KeepsHand(start, kept) && Sunk(kept.Pose.Arm) <= LimbClear.Sinks)
                    return kept with { CollarDelta = previous.Fit };
            }
            // Breathing moves every capsule a little every frame, and the whole search again finds nothing again.
            if (previous.Blocked is { } had && had.Most == most && had.Since + elapsed < SearchAgain && MathF.Abs(start.Depth - had.Depth) < SameDepth)
            {
                blocked = had with { Since = had.Since + elapsed };
                return default;
            }
            // The caller can refill the same span in place. A change to any capsule can open a way out.
            var scene = new HashCode();
            scene.Add(HashCode.Combine(arm, hang, goal, actor, drawnHand, otherPending, held, allowance));
            scene.Add((pivot, most));
            foreach (ref readonly var link in obstacles)
                scene.Add(link);
            int key = scene.ToHashCode();
            if (previous.Blocked?.Key == key)
            {
                blocked = (key, most, start.Depth, 0);
                return default;
            }
            var target = Around(hang, start, start);
            if (!target.Pose.Found && most > 0)
                target = Fit(start, pivot, most);
            // While unwinding, the price of reaching either side is still changing.
            if (!target.Pose.Found && previous.Swing is null or 0)
                blocked = (key, most, start.Depth, 0);
            return target;
        }

        private PalmPlacement StepTo(in PalmPlacement plain, Vector3 pivot, Quaternion delta, float swing, out ArmPlaceHistory next)
        {
            var from = previous.Fit == default ? Quaternion.Identity : previous.Fit;
            float angle = TurnMiss(from, delta);
            if (previous.Elbow.HasValue && angle > CollarPace * elapsed)
                delta = Quaternion.Slerp(from, delta, CollarPace * elapsed / angle);
            var moved = Turn(hang, pivot, delta);
            var shown = Trial(arm, moved, goal with { Swing = swing }, previous, seconds, out next);
            if (delta != Quaternion.Identity)
                (next.Fit, next.FitPivot) = (delta, pivot);
            return shown with { CollarDelta = delta, Depth = Sunk(shown.Pose.Arm), AskedDistance = plain.AskedDistance };
        }

        // A small motion can change which wrist correction wins, or leave very little elbow room.
        // Limit the step the joints actually take. A larger movement of the goal gets proportionally more room.
        private PalmPlacement Pace(in PalmPlacement shown, Vector3 pivot, ref ArmPlaceHistory next)
        {
            var last = previous.Shown;
            var wanted = shown.Pose.Arm;
            // So does a body on its way down or over to it: the shoulder's own travel is no motion of the arm's.
            float carried = MathF.Max(Vector3.Distance(previous.Aim.Wrist, Wrist(goal)), Vector3.Distance(last.Shoulder, wanted.Shoulder));
            float time = MathF.Max(elapsed, carried / WristSpeed);
            float turn = MathF.Min(time * HandSpeed, elapsed * TurnPace);
            // A hand can turn quickly on the spot. Beyond both rates together, treat it as a change of grip.
            float asked = TurnMiss(previous.Aim.Hand, goal.Hand);
            if (asked <= elapsed * (TurnPace + HandSpeed))
                turn = MathF.Max(turn, asked);
            float share = 1;
            var pose = shown.Pose;
            var state = next;
            var lastSwing = previous.Swing.GetValueOrDefault();
            bool keep = true;
            for (int i = 0; i < 6; i++)
            {
                var at = pose.Arm;
                float handTime = Vector3.Distance(last.Wrist, at.Wrist) / WristSpeed;
                float angle = TurnMiss(last.Hand, at.Hand);
                float elbowTime = MathF.Max(Vector3.Distance(last.Elbow, at.Elbow) / ElbowSpeed, MathF.Abs(pose.Swing - lastSwing) / SwingSpeed);
                float need = MathF.Max(handTime, elbowTime);
                if (need <= time + 1e-5f && angle <= turn + .001f)
                    break;
                // Give the hand priority. If its travel plus the swing is too much, halve just the swing first.
                keep &= handTime <= time + 1e-5f && angle <= turn + .001f && i < 2;
                float travel = need > time ? time / need : 1;
                float rotation = angle > turn ? turn / angle : 1;
                share *= keep && i > 0 ? .5f : MathF.Min(travel, rotation);
                var wrist = keep ? wanted.Wrist : Vector3.Lerp(last.Wrist, wanted.Wrist, share);
                // The short arc between hands can go through the roll stop. Pace the wrist in its own axes.
                ArmAsked step = new(wrist, goal.Hand, goal.Elbow, float.Lerp(lastSwing, shown.Pose.Swing, share));
                pose = Trial(arm, Turn(hang, pivot, shown.CollarDelta), step, previous, elapsed * share, out state, followTurn: false, side: next.Side);
            }
            if (share == 1)
                return shown;
            state.Fit = next.Fit;
            state.FitPivot = next.FitPivot;
            next = state;
            var point = pose.Arm.Wrist + Vector3.Transform(goal.InHand, pose.Arm.Hand);
            return shown with
            {
                Pose = pose, Take = ArmLimits.Take(arm.Angles(pose.Arm) with { Aside = 0 }),
                Actual = point, Miss = Vector3.Distance(goal.Point, point), TurnMiss = TurnMiss(goal.Hand, pose.Arm.Hand),
                Depth = Sunk(pose.Arm), Unpaced = shown.Settled
            };
        }

        private static bool KeepsHand(in PalmPlacement plain, in PalmPlacement trial) =>
            trial.Pose.Found && trial.Miss <= plain.Miss + 1e-5f && trial.TurnMiss <= plain.TurnMiss &&
            trial.Pose.Strain.Most <= MathF.Max(1, plain.Pose.Strain.Most) + .001f;

        private PalmPlacement Fit(in PalmPlacement plain, Vector3 pivot, float most)
        {
            var fit = arm.FittedCollar(hang, pivot, plain.Pose.Arm.Wrist);
            var angle = TurnMiss(Quaternion.Identity, fit);
            if (!(angle > .001f))
                return default;
            float share = MathF.Min(1, most / angle);
            for (int i = 1; i <= 3; i++)
            {
                var delta = Quaternion.Slerp(Quaternion.Identity, fit, share * i / 3);
                var moved = Turn(hang, pivot, delta);
                var start = Trial(arm, moved, goal, default, 0, out _);
                if (!start.Pose.Found)
                    continue;
                start = start with { Depth = Sunk(start.Pose.Arm) };
                if (start.Depth > plain.Depth + LimbClear.Sinks)
                    break;
                if (start.Depth <= LimbClear.Sinks)
                {
                    if (!KeepsHand(plain, start))
                        continue;
                    // Narrow the first clear stretch as for the elbow. A third of the fit can be several millimetres.
                    float near = share * (i - 1) / 3, far = share * i / 3;
                    for (int j = 0; j < 6; j++)
                    {
                        float mid = (near + far) / 2;
                        var turn = Quaternion.Slerp(Quaternion.Identity, fit, mid);
                        var trial = Trial(arm, Turn(hang, pivot, turn), goal, default, 0, out _);
                        float depth = KeepsHand(plain, trial) ? Sunk(trial.Pose.Arm) : float.PositiveInfinity;
                        if (depth <= LimbClear.Sinks)
                            (far, start, delta) = (mid, trial with { Depth = depth }, turn);
                        else
                            near = mid;
                    }
                    return start with { CollarDelta = delta };
                }
                var found = Around(moved, start, plain);
                if (KeepsHand(plain, found))
                    return found with { CollarDelta = delta };
            }
            return default;
        }

        private PalmPlacement Around(in ArmHang moved, in PalmPlacement start, in PalmPlacement plain)
        {
            var pose = start.Pose;
            var radius = pose.Arm.Off.Length();
            if (radius < ElbowSolver.LeastRadius)
                return default;
            float price = MathF.Max(SwingOut.Turning, Price * radius) * ArmRig.Degree;
            var last = previous.Swing ?? 0;
            // A breathing body needn't make the elbow chase the boundary of the clear stretch.
            if (last != 0 && last >= pose.Room.In && last <= pose.Room.Out)
            {
                var kept = Trial(arm, moved, goal with { Swing = last }, default, 0, out _);
                if (KeepsHand(plain, kept))
                {
                    var depth = Sunk(kept.Pose.Arm);
                    if (depth <= LimbClear.Sinks && depth + price * MathF.Abs(last - pose.Swing) < plain.Depth)
                        return kept with { Depth = depth };
                }
            }
            var best = default(PalmPlacement);
            float cost = plain.Depth;
            for (int sign = 1; sign >= -1; sign -= 2)
            {
                float limit = sign > 0 ? pose.Room.Out - pose.Swing : pose.Swing - pose.Room.In;
                var turn = FirstClear(pose, sign, MathF.Min(90, limit), plain.Depth);
                if (turn == 0)
                    continue;
                float swing = pose.Swing + turn;
                float travel = price * (MathF.Abs(turn) + MathF.Abs(swing - last));
                if (travel >= plain.Depth)
                    continue;

                var found = Trial(arm, moved, goal with { Swing = swing }, default, 0, out _);
                if (!KeepsHand(plain, found))
                    continue;
                found = found with { Depth = Sunk(found.Pose.Arm) };
                float total = found.Depth + travel;
                if (found.Depth > LimbClear.Sinks || total >= cost)
                    continue;
                (best, cost) = (found, total);
            }
            return best;
        }

        // The wrist and hand stay put throughout the scan. Stop at a deeper obstruction rather than crossing it.
        private float FirstClear(in PlacedArm pose, int sign, float limit, float depth)
        {
            for (float near = 0; near < limit; near += Step)
            {
                float far = MathF.Min(near + Step, limit);
                float sunk = Sunk(pose.Arm.Swung(arm, sign * far));
                if (sunk > depth + LimbClear.Sinks)
                    break;
                if (sunk > LimbClear.Sinks)
                    continue;
                for (int i = 0; i < 6; i++)
                {
                    var mid = (near + far) / 2;
                    if (Sunk(pose.Arm.Swung(arm, sign * mid)) <= LimbClear.Sinks)
                        far = mid;
                    else
                        near = mid;
                }
                return sign * far;
            }
            return 0;
        }
    }
}
