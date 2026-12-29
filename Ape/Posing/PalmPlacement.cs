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
    // Turn left only because the easier end of the roll isn't the nearest one. Either way round could have it.
    internal float TurnGap { get; init; }
    internal float Shortfall { get; init; }
    internal (float Miss, float Turn, float Keep, float Take)? Unpaced { get; init; }
    internal (float Miss, float Turn, float Keep, float Take) Settled => Unpaced ?? (MathF.Max(0, Miss - Shortfall), MathF.Max(0, TurnMiss - TurnGap), Pose.Strain.Most, Take.Most);
}

public static partial class ArmPlacer
{
    /// <summary>A palm resting down a leg in front. Let the elbow bend out so the wrist can keep its roll as the shoulders come down.</summary>
    public static PalmGoal Brace(ArmBones arm, in ArmHang hang, in PalmGoal goal, Vector3 facing)
    {
        var wrist = Wrist(goal);
        if (goal.Swing != 0 || !Usable(hang, wrist, goal.Elbow, goal.Hand) ||
            !(facing.Z > 0) || !float.IsFinite(facing.LengthSquared()))
            return goal;
        var normal = Vector3.Normalize(facing);
        var along = Vector3.Transform(goal.InHand, goal.Hand);
        if (along.Y >= 0 || Across(along, normal) is not { } fingers)
            return goal;

        // A straight arm with fingers down can need a half turn. Start on the side of
        // the roll stop that will still reach when the arm folds, with room for sway.
        var (way, far) = Line(hang, wrist);
        var across = Toward(arm, hang, way, far, Vector3.UnitX * arm.Out);
        var pole = Vector3.Transform(across, Quaternion.CreateFromAxisAngle(way, arm.Out * (EaseMargin + TurnMargin) * ArmRig.Degree));
        var bent = Bent(hang, way, far, pole, goal.Hand);
        // Share the turn across the leg with the wrist. The palm still faces the skin.
        var fore = bent.Wrist - bent.Elbow;
        var turn = Quaternion.CreateFromAxisAngle(normal, .5f * Round(fingers, fore, normal));
        return goal with { Elbow = pole, Hand = Quaternion.Normalize(turn * goal.Hand) };
    }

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
        float rollGap = 0, turnGap = 0;
        // Every correction and the arm shown keep the end picked here, or the hand could go over between them.
        int side = 0;
        if (Usable(hang, wrist, goal.Elbow, goal.Hand))
        {
            var (way, far) = Line(hang, wrist);
            side = RollSide(arm, Bent(hang, way, far, Toward(arm, hang, way, far, goal.Elbow), goal.Hand), previous.Side, out turnGap);
        }
        // Pacing each guess from the last corrected wrist can make two corrections trade places every frame.
        for (int pass = 0; pass < 4; pass++)
        {
            ArmAsked ask = new(wrist, goal.Hand, goal.Elbow, goal.Swing);
            var pose = Trial(arm, hang, ask, default, 0, out var tried, side: side);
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
            Take = ArmLimits.Take(arm.Angles(best.Pose.Arm) with { Aside = 0 }), RollGap = rollGap, TurnGap = turnGap,
            Shortfall = MathF.Max(0, distance - Reach(hang))
        };
        if (start == default)
            return best;

        // Pace only the chosen wrist, from the last arm shown.
        ArmAsked chosen = new(bestWrist, goal.Hand, goal.Elbow, goal.Swing);
        var shown = Trial(arm, hang, chosen, start, seconds, out next, side: side);
        if (shown.Arm == best.Pose.Arm)
            return best with { Pose = shown };
        var point = shown.Arm.Wrist + Vector3.Transform(goal.InHand, shown.Arm.Hand);
        return new(shown, ArmLimits.Take(arm.Angles(shown.Arm) with { Aside = 0 }), point, Vector3.Distance(goal.Point, point),
            TurnMiss(wanted, shown.Arm.Hand), distance) { Unpaced = best.Settled, RollGap = rollGap };
    }

    /// <summary>
    /// The end of its roll the hand goes to near a half turn, which neither end reaches: the one whose roll the shoulder can take over when the elbow
    /// swings, unless the other is nearer by more than <see cref="EaseMargin"/>. One already held for (<paramref name="kept"/>) has another
    /// <see cref="TurnMargin"/>, so a sway never takes the hand over. <paramref name="gap"/> is how much nearer the other end is, degrees.
    /// </summary>
    private static int RollSide(ArmBones arm, in ArmTurns pose, int kept, out float gap)
    {
        gap = 0;
        float roll = ArmPose.Wrist(arm.Zero.HandRest, pose.Fore, pose.Hand).X / ArmRig.Degree;
        if (!(MathF.Abs(roll) > RoundBack))
            return 0;
        int near = roll < 0 ? -1 : 1;
        if (MathF.Abs(roll) <= HandRoll + ForeRoll)
            return near;
        float nearer = 2 * (180 - MathF.Abs(roll));
        int easy = Shoulder(pose, 1) < Shoulder(pose, -1) ? 1 : -1;
        int side = kept != 0 ? kept : easy;
        if (side == near || nearer > (side == easy ? EaseMargin : 0) + (kept != 0 ? TurnMargin : 0))
            return near;
        gap = nearer;
        return side;

        // The forearm goes round with the elbow, so this swing takes its whole share of that roll off it.
        float Shoulder(in ArmTurns from, int end) =>
            ArmLimits.Keep(arm.Angles(from.Swung(arm, end * ForeRoll * arm.Out)) with { Aside = 0 }).Shoulder;
    }

    // A hand that gives its wrist has no palm to weigh: it stays at the end it was at until the other side can have the roll itself.
    private static int KeptSide(ArmBones arm, in ArmTurns pose, int kept)
    {
        float roll = ArmPose.Wrist(arm.Zero.HandRest, pose.Fore, pose.Hand).X;
        if (!(MathF.Abs(roll) > RoundBack * ArmRig.Degree))
            return 0;
        return kept != 0 && MathF.Abs(roll) > MostRoll ? kept : roll < 0 ? -1 : 1;
    }

    // Swinging the elbow or correcting the palm turns the forearm a little, which must not take the hand over to the other end.
    private static float HeldRoll(float roll, int end) => MathF.Abs(roll) > RoundBack * ArmRig.Degree && roll * end < 0
        ? end * MostRoll : Math.Clamp(roll, -MostRoll, MostRoll);

    /// <summary>The arm with its hand rolled only as far as it goes on that side. Its bend stays as asked.</summary>
    private static ArmTurns Held(ArmBones arm, in ArmTurns bent, int end)
    {
        var wrist = ArmPose.Wrist(arm.Zero.HandRest, bent.Fore, bent.Hand);
        float roll = HeldRoll(wrist.X, end);
        return roll == wrist.X ? bent : bent with { Hand = ArmPose.Jointed(arm.Zero.HandRest, bent.Fore, wrist with { X = roll }) };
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
