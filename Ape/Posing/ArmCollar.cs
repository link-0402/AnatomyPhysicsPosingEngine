using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// How the collar follows a reach. Share of the turn toward the hand, up to TurnMost, and how much of a drop to follow.
/// Above RiseFrom degrees from hanging down, the collar rises one degree per RiseRatio degrees of the arm, up to RiseMost.
/// Up is the body's unit up direction in model space. All angles in degrees. Zero Share disables both movements.
/// </summary>
public readonly record struct CollarRule(Vector3 Up, float Share, float DropShare, float TurnMost,
    float RiseFrom = 180, float RiseMost = 0, float RiseRatio = 3);

public static partial class ArmPlacer
{
    /// <summary>Let the shoulder retract a little further for a strike behind the body. A disabled collar stays disabled.</summary>
    public static CollarRule ForStrike(ArmBones arm, in ArmHang hang, Vector3 goal, in CollarRule rule)
    {
        float back = arm.Behind(hang, goal);
        return rule with { Share = MathF.Min(1, rule.Share * (1 + back)), TurnMost = rule.TurnMost * (1 + back) };
    }

    /// <summary>The arm after a given turn of the collar about its pivot. The turn is a unit quaternion in model space.</summary>
    public static ArmHang Turn(in ArmHang hang, Vector3 pivot, Quaternion delta)
    {
        if (delta == Quaternion.Identity || !ValidTurn(delta) || !float.IsFinite(pivot.LengthSquared()))
            return hang;
        return hang with
        {
            Shoulder = pivot + Vector3.Transform(hang.Shoulder - pivot, delta),
            Collar = Quaternion.Normalize(delta * hang.Collar)
        };
    }

    /// <summary>
    /// The collar's turn toward the hand, in model space. Blend is the share of the way from the last turn to this one.
    /// Apply it with <see cref="Turn"/> before choosing the elbow's direction.
    /// </summary>
    public static Quaternion Follow(in ArmHang hang, Vector3 pivot, Vector3 goal, in CollarRule rule, Quaternion previous, float blend)
    {
        var line = hang.Shoulder - pivot;
        if (!(rule.Share > 0) || !(line.LengthSquared() > 1e-10f) || !float.IsFinite(line.LengthSquared() + goal.LengthSquared()))
            return Quaternion.Identity;

        // A low reach mostly belongs to the arm. Limit the drop in model Y before finding the turn.
        var now = Vector3.Normalize(line);
        var toward = Unit(goal - pivot, now);
        if (toward.Y < now.Y)
            toward = Unit(toward with { Y = now.Y + (toward.Y - now.Y) * rule.DropShare }, toward);
        var wanted = Quaternion.Slerp(Quaternion.Identity, TowardHand(now, toward), rule.Share);
        var angle = 2 * MathF.Acos(Math.Clamp(MathF.Abs(wanted.W), 0, 1));
        var most = rule.TurnMost * MathF.PI / 180;
        if (angle > most)
            wanted = Quaternion.Slerp(Quaternion.Identity, wanted, most / angle);

        // The extra rise follows the body's up even when it leans.
        if (rule.RiseMost > 0 && rule.RiseRatio > 0)
        {
            var arm = Unit(goal - hang.Shoulder, -rule.Up);
            var raised = MathF.Acos(Math.Clamp(Vector3.Dot(arm, -rule.Up), -1, 1));
            var rise = Math.Clamp((raised - rule.RiseFrom * MathF.PI / 180) / rule.RiseRatio, 0, rule.RiseMost * MathF.PI / 180);
            var axis = Vector3.Cross(now, rule.Up);
            if (rise > .001f && axis.LengthSquared() > 1e-6f)
                wanted = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), rise) * wanted);
        }
        return Quaternion.Normalize(Quaternion.Slerp(ValidTurn(previous) ? previous : Quaternion.Identity, wanted, Math.Clamp(blend, 0, 1)));

        static Vector3 Unit(Vector3 v, Vector3 fallback) => v.LengthSquared() > 1e-10f ? Vector3.Normalize(v) : fallback;
    }

    private static Quaternion TowardHand(Vector3 from, Vector3 to)
    {
        var (a, b) = (Vector3.Normalize(from), Vector3.Normalize(to));
        var dot = Vector3.Dot(a, b);
        if (dot > .99999f) return Quaternion.Identity;
        return dot < -.99999f ? TwoBone.Between(from, to) : ArmPose.Shortest(a, b);
    }
}
