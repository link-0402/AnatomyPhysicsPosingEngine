using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// A stance to stay in while it still does. Posture is the one shown, its KneeWidth included. Room is how far off the goals may be
/// left in it, and Better what another stance of the same kind has to gain, both at size one. Lost says it had contact until now and
/// only sways: once outside Room it may go straight to another.
/// </summary>
public readonly record struct ReachStay(ReachPosture Posture, float Room, float Better = .02f, bool Lost = false);

/// <summary>A foot a body settles over: its ankle in model metres and how far that is off the floor. Gives says that the foot stays behind where
/// the leg can't follow. Otherwise the hips do.</summary>
public record struct SettleFoot(Vector3 At, float Lift = 0, bool Gives = false);

public static partial class BodyReach
{
    private static bool FitsSpread(float spread, float allowed, ReadOnlySpan<ReachGoal> goals) =>
        spread == allowed || spread > 0 && spread < allowed && goals.Length == 1 && goals[0].Travel.HasValue;

    /// <summary>
    /// As <c>Solve</c>, but stay in the posture kept in previous unless another is clearly better: while it leaves no goal further than
    /// Room, or while the new one is the same kind of stance at nearly the same height and gains less than Better. The way from one
    /// posture to another leads back through standing, so a few millimetres aren't worth it. When it stays, Next is previous itself.
    /// Without a posture in previous this is <c>Solve</c>. Remaining is of the goal left the furthest off.
    /// </summary>
    public static ReachResult Solve(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals, in ReachBounds bounds, in ReachStay stay,
        Span<ReachMove> moves, Span<ReachMiss> misses, in ReachState previous, ReadOnlySpan<BackJoint> joints = default)
    {
        var search = previous;
        ReachResult stays = default;
        Span<ReachMove> stayMoves = stackalloc ReachMove[MaxMoves];
        Span<ReachMiss> stayMisses = stackalloc ReachMiss[3];
        // The knees must still have room. Pointing straight ahead they may be three centimetres too far.
        if (previous.Posture is { } was && goals.Length <= 3 && misses.Length >= goals.Length && (was.Sit == null || FitsSpread(was.Spread, bounds.Spread, goals) &&
            (was.Spread > 0 || was.KneeAhead <= MathF.Max(0, Ahead(frame, goals) - .02f) + .03f)))
        {
            // With the knees apart that limit follows the goal. Six centimetres of sway move none that are down already.
            var room = was.Spread > 0 && was.KneeAhead <= bounds.KneeAhead + .06f ? bounds with { KneeAhead = was.KneeAhead } : bounds;
            stays = Furthest(SolvePosture(frame, goals, room, stay.Posture, stayMoves, stayMisses, previous, joints), stayMisses[..goals.Length]);
            if (stays.Found && stays.MoveCount > moves.Length)
                return default;
            if (stays.Found && stays.Remaining.Length() <= stay.Room * frame.Unit)
                return Stay(stays, stayMoves, stayMisses[..goals.Length], moves, misses, previous);
            if (stay.Lost)
                search = new(previous.LeftPole, previous.RightPole);
        }
        var result = Solve(frame, goals, bounds, moves, misses, search, joints);
        if (result.Found)
            result = Furthest(result, misses[..goals.Length]);
        return stays.Found && previous.Posture is { } now && result.Next.Posture is { } next && next != now &&
            now.Sit.HasValue == next.Sit.HasValue && now.Rise > 0 == next.Rise > 0 && MathF.Abs(now.KneeAhead - next.KneeAhead) <= .03f &&
            Vector3.Distance(stays.Hips, result.Hips) <= .03f * frame.Unit && stays.Remaining.Length() <= result.Remaining.Length() + stay.Better * frame.Unit
            ? Stay(stays, stayMoves, stayMisses[..goals.Length], moves, misses, previous) : result;

        static ReachResult Stay(in ReachResult stays, ReadOnlySpan<ReachMove> from, ReadOnlySpan<ReachMiss> left, Span<ReachMove> moves, Span<ReachMiss> misses, in ReachState previous)
        {
            from[..stays.MoveCount].CopyTo(moves);
            left.CopyTo(misses);
            return stays with { Next = previous };
        }
        static float Ahead(in ReachFrame frame, ReadOnlySpan<ReachGoal> goals)
        {
            float ahead = float.PositiveInfinity;
            foreach (ref readonly var goal in goals)
                ahead = MathF.Min(ahead, frame.ToModel(goal.Target).Z / frame.Unit);
            return ahead;
        }
        static ReachResult Furthest(in ReachResult result, ReadOnlySpan<ReachMiss> misses)
        {
            var most = result;
            if (result.Found && misses.Length > 1)
            {
                most = result with { Remaining = misses[0].Remaining };
                foreach (ref readonly var miss in misses)
                    if (miss.Remaining.Length() > most.Remaining.Length())
                        most = most with { Remaining = miss.Remaining };
            }
            return most;
        }
    }

    /// <summary>
    /// How far down the hips have to come for both legs to reach their feet, in model metres. Give the hips and the body's turn as they
    /// are wanted, most as the furthest down they may go, was as the last answer and the seconds since. Beyond that the hips, or a foot that
    /// Gives, are brought back over the floor. Full lets the legs go straight, else a little bend is left in them, or what the pose has.
    /// While stepping give the stride's length and the feet's lifts: half of it stays in reserve, so both knees are still soft as the
    /// weight changes feet, and the answer doesn't lag. Null without a step.
    /// </summary>
    public static float Settle(in ReachFrame frame, Quaternion turn, float most, bool full, float? stride, ref Vector3 hips, ref SettleFoot left, ref SettleFoot right,
        float was, float seconds)
    {
        if (!frame.Valid || !float.IsFinite(hips.LengthSquared() + most + was + seconds))
            return 0;
        float half = stride is { } length ? .25f * length * length : 0;
        float down = MathF.Max(MathF.Max(0, Down(frame, frame.Rig.Left, turn, most, full, half, ref hips, ref left)),
            Down(frame, frame.Rig.Right, turn, most, full, half, ref hips, ref right));
        down = MathF.Min(down, most);
        // Lagging behind a step would lock the knee just before the foot lands.
        if (stride != null && down > was)
            return down;
        float low = float.Lerp(was, down, 1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * (down > was ? 20 : 10)));
        if (!full && low <= down + .002f * frame.Unit || MathF.Abs(low - down) < 1e-4f * frame.Unit)
            return down;
        return MathF.Min(low, most);
    }

    private static float Down(in ReachFrame frame, ReachRig.Leg leg, Quaternion turn, float most, bool full, float half, ref Vector3 hips, ref SettleFoot foot)
    {
        Vector3 thigh = frame.Model[leg.Thigh].Position, knee = frame.Model[leg.Knee].Position, ankle = frame.Model[leg.Ankle].Position;
        float length = Vector3.Distance(thigh, knee) + Vector3.Distance(knee, ankle);
        var line = foot.At - (hips + Vector3.Transform(thigh - frame.Model[frame.Rig.Body].Position, turn));
        float reach = full ? length : MathF.Max(length * .995f, Vector3.Distance(thigh, ankle));
        float flat = line.X * line.X + line.Z * line.Z, high = MathF.Max(0, -line.Y - most);
        if (full && flat > 0 && flat + high * high > length * length)
        {
            var past = new Vector3(line.X, 0, line.Z) * (1 - MathF.Sqrt(MathF.Max(0, length * length - high * high) / flat));
            if (foot.Gives)
                foot.At -= past;
            else
                hips += past;
        }
        return -line.Y + foot.Lift - MathF.Sqrt(MathF.Max(0, reach * reach - flat - half));
    }
}
