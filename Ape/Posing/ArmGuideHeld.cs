using System.Numerics;

namespace Ape.Posing;

/// <summary>How far a point of something in the hand is from where it should be, for an arm in reference metres. The vector goes from the
/// point to its place.</summary>
public interface IArmMiss
{
    Vector3 Miss(in ArmGuidePose pose);
}

/// <summary>
/// How a hand is turned round what it holds. Step is in radians, Before and After how many of them are tried on each side. Better is
/// how much less a way has to cost to be taken over the best before it, or a hold would go to and fro between two alike. Away is what a degree
/// off zero costs.
/// </summary>
public readonly record struct TurnRule(float Step, int Before, int After, float Better, float Away = 0);

public sealed partial class ArmGuide
{
    /// <summary>The goal of a hand whose wrist is there, in reference metres. Fingers and palm are unit directions.</summary>
    public ArmGuideGoal GoalOf(Vector3 wrist, Vector3 fingers, Vector3 palm) =>
        new(wrist + fingers * rig.GripOffset.X + palm * rig.GripOffset.Y, fingers, palm);

    /// <summary>A goal turned about a unit axis through a point of what's held, in radians.</summary>
    public static ArmGuideGoal Turned(in ArmGuideGoal goal, Vector3 point, Vector3 axis, float radians)
    {
        if (radians == 0) return goal;
        var by = Quaternion.CreateFromAxisAngle(axis, radians);
        return new(point + Vector3.Transform(goal.Grip - point, by), Vector3.Transform(goal.Fingers, by), Vector3.Transform(goal.Palm, by));
    }

    /// <summary>
    /// One step of a hand's turn round what it holds, for every frame: the angle in radians to use from now on, by <see cref="Estimate"/>.
    /// It goes a step either way when that's easier by the rule's Better. With <paramref name="round"/> it first looks at that many
    /// ways all round, and leaves for one only if it costs less than three quarters.
    /// </summary>
    public float EaseTurn(in ArmGuideGoal goal, Vector3 point, Vector3 axis, float now, int sheet, in TurnRule rule, int round = 0)
    {
        float best = now, least = Estimate(Turned(goal, point, axis, now), sheet) + rule.Away * MathF.Abs(now) / D;
        for (int k = 1 - round / 2; k <= round / 2; k++)
        {
            float by = k * MathF.Tau / round, away = rule.Away * MathF.Abs(by) / D, most = least * .75f - 1 - away;
            var cost = most > 0 ? Estimate(Turned(goal, point, axis, by), sheet, most) : most;
            if (cost < most) (least, best) = (cost + away, by);
        }
        for (int k = 1; k <= Math.Max(rule.Before, rule.After); k++)
            for (int way = -1; way <= 1; way += 2)
            {
                if (k > (way < 0 ? rule.Before : rule.After)) continue;
                float by = best + way * k * rule.Step, most = least - rule.Better - rule.Away * MathF.Abs(by) / D;
                if (most > 0 && Estimate(Turned(goal, point, axis, by), sheet, most) < most) return by;
            }
        return best;
    }

    /// <summary>
    /// The same choice from the arm the hand is on: every turn from Before to After is tried with a
    /// <see cref="Refit(in ArmGuideGoal, ReadOnlySpan{float}, float, Span{float})"/> of that arm, and the easiest is returned in radians.
    /// </summary>
    public float RefitTurn(in ArmGuideGoal goal, Vector3 point, Vector3 axis, float now, ReadOnlySpan<float> seed, float swingRadians, in TurnRule rule)
    {
        Span<float> trial = stackalloc float[Joints];
        float best = now, least = float.PositiveInfinity;
        for (int k = -rule.Before - 1; k <= rule.After; k++)
        {
            // The one it has goes first and needn't be better than anything.
            var by = k < -rule.Before ? now : now + k * rule.Step;
            var fit = Refit(Turned(goal, point, axis, by), seed, swingRadians, trial);
            var cost = fit.Found ? fit.Cost + rule.Away * MathF.Abs(by) / D : float.PositiveInfinity;
            if (cost < least - rule.Better) (least, best) = (cost, by);
        }
        return best;
    }

    /// <summary>
    /// Brings a point of something held onto its place although the wrist gives less than the goal asks. The goal is moved by what is
    /// still missed until that's under <paramref name="near"/>, at most <paramref name="rounds"/> times. It ends early when a round gains less than three
    /// hundredths, and past <paramref name="far"/>, where going on only leads away. Joints gets the best round and off its miss in metres.
    /// The swing is for the first round, later ones keep the seed's elbow.
    /// </summary>
    public ArmGuideFit Land<T>(in T held, ArmGuideGoal goal, ReadOnlySpan<float> seed, float swingRadians, Span<float> joints, out float off,
        int rounds = 5, float near = .0004f, float far = .12f) where T : struct, IArmMiss
    {
        Span<float> trial = stackalloc float[Joints];
        ArmGuideFit best = default;
        off = float.PositiveInfinity;
        for (int round = 0; round < rounds; round++)
        {
            var fit = Refit(goal, seed, round == 0 ? swingRadians : 0, trial);
            if (!fit.Found) break;
            var miss = held.Miss(Pose(trial));
            var least = miss.Length();
            if (!(least < off * .97f)) break;
            (off, best) = (least, fit);
            trial.CopyTo(joints);
            if (least < near || least > far) break;
            goal = goal with { Grip = goal.Grip + miss };
        }
        return best;
    }

    /// <summary>
    /// The hand turned about a point and then moved, both in reference metres, with elbow and collar as they are. Also gives the goal
    /// that made, for scoring another arm against it.
    /// </summary>
    public ArmGuideFit TurnHand(ReadOnlySpan<float> joints, Vector3 about, Quaternion by, Vector3 move, Span<float> result, out ArmGuideGoal goal)
    {
        goal = default;
        if (!Valid(joints)) return default;
        var p = Pose(joints);
        goal = new(about + Vector3.Transform(p.Grip - about, by) + move, Vector3.Transform(p.Fingers, by), Vector3.Transform(p.Palm, by));
        return Refit(goal, joints, 0, result);
    }

    /// <summary>The whole arm turned about its shoulder. Trunk and collar stay.</summary>
    public ArmGuideFit AboutShoulder(ReadOnlySpan<float> joints, Quaternion by, Span<float> result)
    {
        if (!Valid(joints)) return default;
        var p = Pose(joints);
        Vector3 Out(Vector3 v) => Vector3.Transform(v, by);
        return Refit(new(p.Shoulder + Out(p.Grip - p.Shoulder), Out(p.Fingers), Out(p.Palm)), joints[..5], Out(p.Elbow - p.Shoulder), 0, result);
    }

    /// <summary>
    /// One hand with its elbow between two arms': part of the way round from the first one's to the second one's, the collar as far
    /// between and the trunk straight. The first arm is brought to the goal before its elbow counts.
    /// </summary>
    public ArmGuideFit ElbowBetween(in ArmGuideGoal goal, ReadOnlySpan<float> a, ReadOnlySpan<float> b, float share, Span<float> joints)
    {
        if (!Valid(a) || !Valid(b)) return default;
        Span<float> own = stackalloc float[Joints];
        if (!Refit(goal, a, 0, own).Found) return default;
        ArmGuidePose p = Pose(own), q = Pose(b);
        var way = ArmPlacer.BetweenPoles(Unit(p.Elbow - p.Shoulder), Unit(q.Elbow - q.Shoulder), WristOf(goal) - rig.Shoulder, share);
        return Refit(goal, [0, 0, 0, a[Lift] + (b[Lift] - a[Lift]) * share, a[Forward] + (b[Forward] - a[Forward]) * share], way, 0, joints);
    }

    /// <summary>
    /// Joints after a goal that moves. Each makes up <paramref name="share"/> of what's left, at most <paramref name="fastest"/> radians per
    /// second. With a <paramref name="pickUp"/> above zero, in radians per second squared, it's no quicker off than that. Stopping isn't
    /// slowed. Keep the speeds with the joints.
    /// </summary>
    public static void Follow(ReadOnlySpan<float> goal, float share, float fastest, float pickUp, float seconds, Span<float> joints, Span<float> speeds)
    {
        if (!(seconds > 0) || !Valid(goal) || joints.Length < Joints || speeds.Length < Joints) return;
        for (int i = 0; i < Joints; i++)
        {
            var by = (goal[i] - joints[i]) * share;
            var most = fastest * seconds;
            if (pickUp > 0) most = MathF.Min(most, (MathF.Max(0, speeds[i] * MathF.Sign(by)) + pickUp * seconds) * seconds);
            by = Math.Clamp(by, -most, most);
            speeds[i] = by / seconds;
            joints[i] += by;
        }
    }
}
