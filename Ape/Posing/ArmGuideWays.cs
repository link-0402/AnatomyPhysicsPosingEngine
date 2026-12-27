using System.Numerics;

namespace Ape.Posing;

/// <summary>One way to have a grip, such as one turn of the hand round a bar, and what the caller has against it, in the units of
/// <see cref="ArmGuideFit.Cost"/>. An infinite price leaves the way out.</summary>
public readonly record struct ArmGuideWay(ArmGuideGoal Goal, float Extra = 0);

public sealed partial class ArmGuide
{
    /// <summary>The easiest arm for a goal with the trunk still and the elbow anywhere, the bend from <see cref="FoldCost"/> in its cost.</summary>
    public ArmGuideFit Hold(in ArmGuideGoal goal, ReadOnlySpan<float> near, float keep, Span<float> joints, bool rough = false)
    {
        var fit = Fit(goal, near, keep, false, MathF.PI, joints, rough: rough);
        return fit.Found ? fit with { Cost = fit.Cost + FoldCost(joints, WristOf(goal), goal.Fingers) } : fit;
    }

    /// <summary>
    /// Which of several goals has the easiest arm, as <see cref="Hold"/> rates them, or -1. All are tried roughly and the best
    /// <paramref name="refine"/> of them properly, which takes about nine times as long each. None is enough to choose by.
    /// Joints are the arm for the goal returned.
    /// </summary>
    public int Easiest(ReadOnlySpan<ArmGuideGoal> goals, ReadOnlySpan<float> near, float keep, int refine, Span<float> joints, out ArmGuideFit fit)
    {
        fit = default;
        if (joints.Length < Joints) return -1;
        Span<float> costs = goals.Length <= 256 ? stackalloc float[goals.Length] : new float[goals.Length], trial = stackalloc float[Joints];
        int best = -1;
        for (int i = 0; i < goals.Length; i++)
        {
            var next = Hold(goals[i], near, keep, trial, true);
            costs[i] = next.Found ? next.Cost : float.PositiveInfinity;
            if (!next.Found || fit.Found && next.Cost >= fit.Cost) continue;
            (best, fit) = (i, next);
            trial.CopyTo(joints);
        }
        if (refine <= 0 || best < 0) return best;
        fit = default;
        for (; refine > 0; refine--)
        {
            int i = 0;
            for (int k = 1; k < costs.Length; k++) if (costs[k] < costs[i]) i = k;
            if (!float.IsFinite(costs[i])) break;
            costs[i] = float.PositiveInfinity;
            var next = Hold(goals[i], near, keep, trial);
            if (!next.Found || fit.Found && next.Cost >= fit.Cost) continue;
            (best, fit) = (i, next);
            trial.CopyTo(joints);
        }
        return best;
    }

    /// <summary>The easiest of some ways to have a grip by <see cref="Estimate"/> and the caller's price together, for a choice made while drawing. The
    /// ones with the lowest price are tried first, and once a price alone is above the best total no more arms are. Returns its index, the first
    /// of equals, or -1.</summary>
    public int Easiest(ReadOnlySpan<ArmGuideWay> ways, int sheet, out float cost)
    {
        cost = float.PositiveInfinity;
        int best = -1, last = -1;
        for (int tried = 0; tried < ways.Length; tried++)
        {
            // The next in order of price, then of place.
            var next = -1;
            for (int i = 0; i < ways.Length; i++)
                if ((last < 0 || ways[i].Extra > ways[last].Extra || ways[i].Extra == ways[last].Extra && i > last) &&
                    (next < 0 || ways[i].Extra < ways[next].Extra)) next = i;
            if (next < 0 || !(ways[next].Extra <= cost) || !float.IsFinite(ways[next].Extra)) break;
            last = next;
            var total = Estimate(ways[next].Goal, sheet, cost - ways[next].Extra + .01f) + ways[next].Extra;
            if (total < cost || total == cost && next < best) (cost, best) = (total, next);
        }
        return best;
    }
}
