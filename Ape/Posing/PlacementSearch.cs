using System.Numerics;

namespace Ape.Posing;

public static partial class ArmPlacer
{
    // Differences worth changing the way round for, in metres, degrees and shares of a joint's range.
    private const float MissMargin = .001f, TurnMargin = 1, StrainMargin = .05f;

    /// <summary>
    /// Whether to leave the current way round for another. Start with the caller's usual pick and keep its identity
    /// across frames. Compare both from default history, then place the winner with the last arm's history.
    /// A reachable, clear hold within Keep stays put even if another would be easier.
    /// </summary>
    public static bool Prefer(in PalmPlacement current, in PalmPlacement other)
    {
        if (!other.Pose.Found || !(other.Depth <= LimbClear.Sinks))
            return false;
        if (!current.Pose.Found)
            return true;
        var kept = current.Settled;
        if (current.Depth <= LimbClear.Sinks && kept.Miss <= MissMargin && kept.Turn <= TurnMargin && kept.Keep <= 1)
            return false;
        return Better(current, other, false);
    }

    private static bool Better(in PalmPlacement current, in PalmPlacement other, bool cheaper)
    {
        var a = current.Settled;
        var b = other.Settled;
        if (MathF.Abs(a.Miss - b.Miss) > MissMargin)
            return b.Miss < a.Miss;
        if (MathF.Abs(a.Turn - b.Turn) > TurnMargin)
            return b.Turn < a.Turn;
        if (other.Depth + LimbClear.Sinks < current.Depth)
            return true;
        return MathF.Abs(a.Take - b.Take) > StrainMargin ? b.Take < a.Take : cheaper;
    }

    /// <summary>
    /// Place the hand as in Trial, trying to clear a crossing arm by swinging the elbow, then by fitting the collar.
    /// Supply the links and drawn hand turn as for <see cref="Penetration"/>. A nonzero requested swing is left alone.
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
        // As for a dragged limb, ten centimetres of elbow travel must buy four millimetres of depth.
        private const float Price = .04f;

        private float Sunk(in ArmTurns pose) => Penetration(obstacles, actor, arm.Left ? BodySide.Left : BodySide.Right,
            drawnHand, pose, otherPending, held, allowance);

        public PalmPlacement Place((Vector3 Pivot, float Most)? collar, out ArmPlaceHistory next)
        {
            var plain = Trial(arm, hang, goal, previous, seconds, out next);
            if (!plain.Pose.Found || obstacles.IsEmpty)
                return plain;
            plain = plain with { Depth = Sunk(plain.Pose.Arm) };
            if (goal.Swing != 0)
                return plain;

            var target = plain;
            var (pivot, most) = collar.GetValueOrDefault();
            if (plain.Depth > LimbClear.Sinks)
            {
                target = Around(hang, plain, plain);
                if (!target.Pose.Found && most > 0 && float.IsFinite(pivot.LengthSquared()))
                    target = Fit(plain, pivot, most);
                if (!target.Pose.Found)
                    return plain;
            }

            // Look as far as a clear arm, but test the actual step this frame takes toward it too.
            var delta = target.CollarDelta;
            if (most > 0 && previous.Elbow.HasValue && float.IsFinite(pivot.LengthSquared()))
            {
                var from = previous.Fit == default ? Quaternion.Identity : previous.Fit;
                var angle = TurnMiss(from, delta);
                var step = CollarPace * (seconds > 0 ? MathF.Min(seconds, .1f) : 0);
                if (angle > step)
                    delta = Quaternion.Slerp(from, delta, step / angle);
                var extra = TurnMiss(Quaternion.Identity, delta);
                if (extra > most)
                    delta = Quaternion.Slerp(Quaternion.Identity, delta, most / extra);
            }
            if (delta == Quaternion.Identity && target.Pose.Swing == plain.Pose.Swing)
                return plain;
            var moved = Turn(hang, pivot, delta);
            var shown = Trial(arm, moved, goal with { Swing = target.Pose.Swing }, previous, seconds, out var tried);
            if (!KeepsHand(plain, shown))
                return plain;
            var depth = Sunk(shown.Pose.Arm);
            if (depth > MathF.Max(plain.Depth, LimbClear.Sinks))
                return plain;
            next = tried;
            next.Fit = delta == Quaternion.Identity ? default : delta;
            return shown with { CollarDelta = delta, Depth = depth, AskedDistance = plain.AskedDistance };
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
                var start = Trial(arm, moved, goal, previous, seconds, out _);
                if (!start.Pose.Found)
                    continue;
                start = start with { Depth = Sunk(start.Pose.Arm) };
                if (start.Depth > plain.Depth + LimbClear.Sinks)
                    break;
                var found = start.Depth <= LimbClear.Sinks ? start : Around(moved, start, plain);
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
                var kept = Trial(arm, moved, goal with { Swing = last }, previous, seconds, out _);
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

                // Rebuild the hinge and helpers with the original wrist history. Pace the swing only on the way there.
                var found = Trial(arm, moved, goal with { Swing = swing }, previous with { Swing = null }, seconds, out _);
                if (!KeepsHand(plain, found))
                    continue;
                found = found with { Depth = Sunk(found.Pose.Arm) };
                float total = found.Depth + travel;
                if (found.Depth > LimbClear.Sinks || total >= plain.Depth)
                    continue;
                if (!best.Pose.Found || Better(best, found, total < cost))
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
