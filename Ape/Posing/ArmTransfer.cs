using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

/// <summary>Something held, as it is in the hand's frame with the fingers on Z and the palm on Y. The offset is in whatever unit the caller uses.</summary>
public readonly record struct InHand(Vector3 At, Quaternion Turn)
{
    /// <summary>The frame for a pair of hand axes.</summary>
    public static Quaternion Frame(Vector3 fingers, Vector3 palm) => ArmSample.Frame(fingers, palm);
}

/// <summary>Wrist in reference metres, unit hand axes and what's held.</summary>
public readonly record struct ArmTransferPose(Vector3 Wrist, Vector3 Fingers, Vector3 Palm, InHand Held);

/// <summary>
/// An arm taking something from how it has it to a goal where it's held differently, and back on the same path. The joints
/// are interpolated, so the wrist only goes where a wrist goes. The hand and what's in it arrive exactly, and where the joints
/// would take them a long way round they turn the short way instead.
/// Everything is the reference arm's, a left one. For a right arm pass mirrored inputs and say so: what's held isn't mirrored.
/// One per arm.
/// </summary>
public sealed class ArmTransfer(ArmGuide guide)
{
    private const int N = ArmGuide.Joints;
    // What a degree away from the arm it sets out with costs.
    private const float Keep = .12f;

    private readonly float[] from = new float[N], there = new float[N], first = new float[N], now = new float[N];
    private ArmGuideGoal start = new(default, Vector3.UnitZ, -Vector3.UnitX);
    private Vector3 heldTurn, handTurn, thingTurn;
    private bool? straight;

    /// <summary>What it held as it set out.</summary>
    public InHand StartHeld { get; private set; }
    /// <summary>It sets out from nowhere, so it's at the goal from the first step.</summary>
    public bool Nowhere { get; private set; }
    /// <summary>The joints of the last step.</summary>
    public ReadOnlySpan<float> Now => now;

    /// <summary>The arm it set out with, for a movement that begins there.</summary>
    public ArmSample Start
    {
        get
        {
            var p = guide.Pose(from);
            return ArmSample.Of(p.Elbow - p.Shoulder, guide.WristOf(start) - p.Elbow, start.Fingers, start.Palm);
        }
    }

    /// <summary>Set out from this arm, with the hand exactly at the goal. Refit when the joints are another hand's, to keep just their elbow.</summary>
    public void From(ReadOnlySpan<float> joints, in ArmGuideGoal hand, in InHand held, bool refit = false)
    {
        (start, StartHeld, Nowhere) = (hand, held, false);
        if (!refit || !guide.Refit(hand, joints, 0, from).Found) joints[..N].CopyTo(from);
    }

    /// <summary>Nobody knows where it comes from.</summary>
    public void FromNowhere()
    {
        Nowhere = true;
        Array.Clear(from);
    }

    /// <summary>How far what's held is turned in the hand on the way there, in radians.</summary>
    public float HeldTurn(in InHand held) => Nowhere ? 0 : 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(StartHeld.Turn, held.Turn)), 0, 1));

    /// <summary>The goal of several that's easiest and near the arm it sets out with. See <see cref="ArmGuide.Easiest"/>.</summary>
    public int Easiest(ReadOnlySpan<ArmGuideGoal> goals, int refine, out float cost)
    {
        Span<float> joints = stackalloc float[N];
        int best = guide.Easiest(goals, from, Nowhere ? 0 : Keep, refine, joints, out var fit);
        cost = best < 0 ? float.PositiveInfinity : fit.Cost;
        return best;
    }

    /// <summary>Choose the arm at the goal. Once, as it sets out: it's a full search. The steps only follow the goal from there.</summary>
    public void Toward(in ArmGuideGoal goal)
    {
        if (!guide.Fit(goal, from, Nowhere ? 0 : Keep, false, MathF.PI, there).Found) Array.Clear(there);
        there.CopyTo(first, 0);
        heldTurn = handTurn = thingTurn = default;
        straight = null;
    }

    /// <summary>
    /// One step. Progress runs from zero to one and the caller has the clock. Held is what's in the hand at the goal, in the drawn
    /// hand's frame and so not mirrored. A goal that only shifts a little keeps the arm chosen for it. With
    /// <paramref name="follow"/> the arm there goes along with one that keeps being moved, which takes a rough search per step.
    /// </summary>
    public ArmTransferPose Step(in ArmGuideGoal goal, in InHand held, float progress, float seconds, bool mirrored, bool follow = false)
    {
        Span<float> next = stackalloc float[N];
        if (follow) { if (!guide.Fit(goal, there, Keep, false, MathF.PI, next, rough: true).Found) next.Clear(); }
        else if (!guide.Refit(goal, there, 0, next).Found) there.CopyTo(next);
        // Never over to another arm on the way. What that leaves out is put on the hand below.
        var (room, rate) = follow ? (9f, 3.5f) : (.45f, 9f);
        for (int i = 0; i < N; i++)
            there[i] += Math.Clamp(Math.Clamp(next[i], first[i] - room, first[i] + room) - there[i], -rate * seconds, rate * seconds);
        if (Nowhere) progress = 1;
        for (int i = 0; i < N; i++) now[i] = from[i] + (there[i] - from[i]) * progress;
        ArmGuidePose at = guide.Pose(now), a = guide.Pose(from), b = guide.Pose(there);
        // What the joints leave out at either end, put back as much as it's that end.
        var offA = Quaternion.Normalize(Quaternion.Inverse(InHand.Frame(a.Fingers, a.Palm)) * InHand.Frame(start.Fingers, start.Palm));
        var offB = Quaternion.Normalize(Quaternion.Inverse(InHand.Frame(b.Fingers, b.Palm)) * InHand.Frame(goal.Fingers, goal.Palm));
        var wrist = at.Wrist + Vector3.Lerp(guide.WristOf(start) - a.Wrist, guide.WristOf(goal) - b.Wrist, progress);
        if (Nowhere) return Pose(wrist, InHand.Frame(at.Fingers, at.Palm) * offB, held, false);

        var (one, two) = (Drawn(start, mirrored), Drawn(goal, mirrored));
        if (straight ??= guide.Straight(from, there, offA, offB, StartHeld.Turn, held.Turn, mirrored, heldTurn))
        {
            var hand = MotionMath.ContinuousTurn(one, two, progress, ref handTurn);
            var thing = MotionMath.ContinuousTurn(Quaternion.Normalize(one * StartHeld.Turn), Quaternion.Normalize(two * held.Turn), progress, ref thingTurn);
            // The offset in the hand still goes along with the turn in it, so its side is kept as well.
            MotionMath.ContinuousTurn(StartHeld.Turn, held.Turn, progress, ref heldTurn);
            return Pose(wrist, hand, new(Vector3.Lerp(StartHeld.At, held.At, progress), Quaternion.Normalize(Quaternion.Inverse(hand) * thing)), mirrored);
        }
        return Pose(wrist, InHand.Frame(at.Fingers, at.Palm) * Quaternion.Slerp(offA, offB, progress),
            new(Vector3.Lerp(StartHeld.At, held.At, progress), MotionMath.ContinuousTurn(StartHeld.Turn, held.Turn, progress, ref heldTurn)), false);
    }

    /// <summary>The elbow's direction from the shoulder at the last step.</summary>
    public Vector3 Elbow
    {
        get
        {
            var p = guide.Pose(now);
            return Unit(p.Elbow - p.Shoulder, -Vector3.UnitY);
        }
    }

    private static Quaternion Drawn(in ArmGuideGoal goal, bool mirrored) => mirrored
        ? InHand.Frame(MotionMirror.Position(goal.Fingers), MotionMirror.Position(goal.Palm)) : InHand.Frame(goal.Fingers, goal.Palm);

    private static ArmTransferPose Pose(Vector3 wrist, Quaternion hand, in InHand held, bool mirrored)
    {
        hand = Quaternion.Normalize(hand);
        Vector3 fingers = Vector3.Transform(Vector3.UnitZ, hand), palm = Vector3.Transform(Vector3.UnitY, hand);
        return mirrored ? new(wrist, MotionMirror.Position(fingers), MotionMirror.Position(palm), held) : new(wrist, fingers, palm, held);
    }
}
