using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Where a point on the hand should go and the hand's unit turn, in model space. InHand goes from the wrist to that point
/// in the hand's own axes, already scaled as drawn. Elbow and Swing are as for <see cref="ArmAsked"/>.
/// </summary>
public readonly record struct PalmGoal(Vector3 Point, Quaternion Hand, Vector3 InHand, Vector3 Elbow, float Swing);

/// <summary>
/// Where the point came to, how far it missed (metres) and how much of the hand turn was left (degrees).
/// AskedDistance is from the shoulder to the wrist first asked for, before any correction. Check Pose.Found before
/// using the arm or its strain, Take for a new reach and Pose.Strain for keeping one.
/// </summary>
public readonly record struct PalmPlacement(PlacedArm Pose, ArmStrain Take, Vector3 Actual, float Miss, float TurnMiss, float AskedDistance)
{
    /// <summary>Extra depth in metres against the links supplied to <see cref="ArmPlacer.Place"/>. Zero without a check.</summary>
    public float Depth { get; init; }
    /// <summary>Extra turn to apply to the collar before writing the arm, in model space.</summary>
    public Quaternion CollarDelta { get; init; } = Quaternion.Identity;

    // Prefer compares where each way will end up. The public measures belong to the arm shown this frame.
    internal float RollGap { get; init; }
    internal float Shortfall { get; init; }
    internal (float Miss, float Turn, float Keep, float Take)? Unpaced { get; init; }
    internal (float Miss, float Turn, float Keep, float Take) Settled => Unpaced ?? (MathF.Max(0, Miss - Shortfall), TurnMiss, Pose.Strain.Most, Take.Most);
}

public static partial class ArmPlacer
{
    /// <summary>The wrist to aim for when choosing the elbow's way.</summary>
    public static Vector3 Wrist(in PalmGoal goal) => goal.Point - Vector3.Transform(goal.InHand, goal.Hand);

    /// <summary>
    /// Place a palm or knuckle. Where the wrist can't turn far enough, try moving it to make up the miss.
    /// Keep <paramref name="next"/> only for the arm shown.
    /// </summary>
    public static PalmPlacement Trial(ArmBones arm, in ArmHang hang, in PalmGoal goal, in ArmPlaceHistory previous, float seconds, out ArmPlaceHistory next)
    {
        var wrist = Wrist(goal);
        var distance = Vector3.Distance(hang.Shoulder, wrist);
        var start = previous;
        next = start;
        if (!float.IsFinite(distance) || !ValidTurn(goal.Hand))
            return default;

        var wanted = Quaternion.Normalize(goal.Hand);
        var best = new PalmPlacement { AskedDistance = distance };
        var bestWrist = wrist;
        float rollGap = 0;
        // Pacing each guess from the last corrected wrist can make two corrections trade places every frame.
        for (int pass = 0; pass < 4; pass++)
        {
            ArmAsked ask = new(wrist, goal.Hand, goal.Elbow, goal.Swing);
            var pose = Trial(arm, hang, ask, default, 0, out var tried);
            if (!pose.Found)
                break;
            var offset = Vector3.Transform(goal.InHand, pose.Arm.Hand);
            // Near a half turn the correction can land on either roll stop. Allow the distance between the two spots.
            if (tried.Wrist is { } joint && MathF.Abs(joint.Shown.X) == MostRoll)
            {
                var radius = Vector3.Cross(offset, Vector3.Transform(Vector3.UnitX, pose.Arm.Fore)).Length();
                rollGap = MathF.Max(rollGap, 2 * radius * MathF.Sin(MostRoll));
            }
            var actual = pose.Arm.Wrist + offset;
            var miss = Vector3.Distance(goal.Point, actual);
            if (!float.IsFinite(miss))
                break;
            if (best.Pose.Found && miss >= best.Miss)
            {
                if (miss == best.Miss)
                    break;
                wrist = Vector3.Lerp(bestWrist, wrist, .5f);
                continue;
            }

            var turn = TurnMiss(wanted, pose.Arm.Hand);
            best = new(pose, default, actual, miss, turn, distance);
            next = tried;
            bestWrist = wrist;
            // With the turn reached, any miss is down to reach alone. Otherwise try the whole correction first.
            if (turn == 0 || miss == 0 || goal.InHand == default)
                break;
            wrist = goal.Point - offset;
            if (wrist == bestWrist)
                break;
        }
        if (!best.Pose.Found)
            return best;
        // A slightly different collar can put the same wrist a few millimetres nearer on a stretched arm.
        best = best with
        {
            Take = ArmLimits.Take(arm.Angles(best.Pose.Arm) with { Aside = 0 }), RollGap = rollGap,
            Shortfall = MathF.Max(0, distance - Reach(hang))
        };
        if (start == default)
            return best;

        // Pace only the chosen wrist, from the last arm shown.
        ArmAsked chosen = new(bestWrist, goal.Hand, goal.Elbow, goal.Swing);
        var shown = Trial(arm, hang, chosen, start, seconds, out next, palm: goal);
        if (shown.Arm == best.Pose.Arm)
            return best with { Pose = shown };
        var point = shown.Arm.Wrist + Vector3.Transform(goal.InHand, shown.Arm.Hand);
        return new(shown, ArmLimits.Take(arm.Angles(shown.Arm) with { Aside = 0 }), point, Vector3.Distance(goal.Point, point),
            TurnMiss(wanted, shown.Arm.Hand), distance) { Unpaced = best.Settled, RollGap = rollGap };
    }

    // Both stops can be near the turn asked for, but only one may put the palm on the spot.
    private static bool BetterRoll(ArmBones arm, in ArmTurns bent, Vector3 wrist, in PalmGoal goal)
    {
        var wanted = ArmPose.Jointed(arm.Zero.HandRest, bent.Fore, wrist);
        var kept = ArmPose.Jointed(arm.Zero.HandRest, bent.Fore, wrist with { X = -wrist.X });
        var miss = Vector3.Distance(goal.Point, bent.Wrist + Vector3.Transform(goal.InHand, wanted));
        var before = Vector3.Distance(goal.Point, bent.Wrist + Vector3.Transform(goal.InHand, kept));
        return before - miss > MissMargin || miss <= before + 1e-5f && TurnMiss(goal.Hand, kept) - TurnMiss(goal.Hand, wanted) > TurnMargin;
    }

    private static float TurnMiss(Quaternion wanted, Quaternion got)
    {
        if (wanted == got || wanted == -got)
            return 0;
        var left = Quaternion.Conjugate(wanted) * got;
        return 2 * MathF.Atan2(new Vector3(left.X, left.Y, left.Z).Length(), MathF.Abs(left.W)) / ArmRig.Degree;
    }

    /// <summary>Degrees the shoulder's local turn lies past its range and the extra room, taking the worst of the three axes.</summary>
    public static float ShoulderOver(Quaternion rest, Quaternion local, JointLimit limit, float room)
    {
        if (!ValidTurn(rest) || !ValidTurn(local))
            return 0;
        var at = JointLimits.Angles(rest, local);
        float Over(JointRange range, float angle) => new JointRange(range.Lo - room, range.Hi + room).Outside(angle);
        var over = MathF.Max(Over(limit.Twist, at.X), MathF.Max(Over(limit.SwingY, at.Y), Over(limit.SwingZ, at.Z)));
        return float.IsFinite(over) ? over : 0;
    }
}
