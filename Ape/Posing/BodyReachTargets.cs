using System.Numerics;

namespace Ape.Posing;

/// <summary>Last drawn support measurements and the correction already shown, in metres. Reset with the stance.</summary>
public record struct SupportHistory
{
    private float squat, knee, shown;

    /// <summary>How much lower the knees of a kneel are drawn than the feet of a squat, as last measured. Add it to a height taken over from one to the other.</summary>
    public readonly float KneesBelow => knee - squat;

    internal float Update(float ankles, float knees, float standing, float kneeling, float weight, float seconds, bool kneelTarget)
    {
        float feet = squat;
        if (float.IsFinite(ankles) && float.IsFinite(knees))
        {
            knee = Math.Clamp(knees, -.12f, .12f);
            if (!kneelTarget)
            {
                if (float.IsFinite(standing)) feet = Math.Clamp(ankles - standing, -.12f, .12f);
                else if (kneeling < .05f) feet = 0;
                // During the return use today's feet, but keep the standing sample until nearly upright.
                if (kneeling < .05f) squat = feet;
            }
        }
        float want = feet + (knee * weight - feet) * kneeling;
        shown += (want - shown) * Math.Clamp(seconds / .08f, 0, 1);
        return MathF.Abs(shown) > .0002f ? shown : 0;
    }
}

/// <summary>One arm of somebody holding hands: its shoulder, the middle of the body and the arm's length, in the world's metres.</summary>
public readonly record struct HoldingArm(Vector3 Shoulder, Vector3 Middle, float Length)
{
    internal float Width => new Vector2(Shoulder.X - Middle.X, Shoulder.Z - Middle.Z).Length();
}

public static partial class BodyReach
{
    /// <summary>
    /// Downward correction in model metres from left and right drawn drops. Pass NaN for missing measurements
    /// or an unknown standing ankle baseline. Kneeling is the shown fraction, weight the whole pose's strength.
    /// Set kneelTarget while going to or holding a kneel to retain the last standing support.
    /// </summary>
    public static float SupportHeight(Vector2 ankleDrops, Vector2 kneeDrops, float standing, float kneeling,
        float weight, float seconds, ref SupportHistory history, bool kneelTarget = false)
    {
        if (!float.IsFinite(kneeling + weight + seconds)) return 0;
        return history.Update(.5f * (ankleDrops.X + ankleDrops.Y), .5f * (kneeDrops.X + kneeDrops.Y), standing,
            Math.Clamp(kneeling, 0, 1), Math.Clamp(weight, 0, 1), seconds, kneelTarget);
    }

    /// <summary>
    /// Level from zero to one for a requested drop. Give hip and kneeling knee heights from the same floor
    /// and the thigh length in metres, size as a multiplier, the sit limit in radians and squat drop at size one.
    /// </summary>
    public static float LevelForDrop(float drop, float size, float hipHeight, float thigh, float kneeHeight, float sitMost,
        float squatDrop = .28f, float squatEnd = .4f, float kneelStart = .41f)
    {
        float bent = size * squatDrop;
        if (!(drop > 0 && bent > 0) || !float.IsFinite(drop + bent)) return 0;
        if (drop <= bent) return squatEnd * drop / bent;
        float upright = hipHeight - kneeHeight - thigh;
        if (!(thigh > .05f && upright > bent)) return squatEnd;
        if (drop < upright) return drop - bent < upright - drop ? squatEnd : kneelStart;
        if (!(sitMost > 0)) return kneelStart;
        float angle = SitForHeight(1 - (drop - upright) / thigh, 0, 1, 0, sitMost);
        return kneelStart + (1 - kneelStart) * angle / sitMost;
    }

    /// <summary>
    /// Bring a preferred point into two reaches in a shared space. Ordered always ends with the second projection.
    /// Otherwise divide a gap by the radii and stop early when both reaches are within one part in a thousand.
    /// </summary>
    public static Vector3 SharedPoint(Vector3 preferred, Vector3 a, float radiusA, Vector3 b, float radiusB, bool ordered)
    {
        if (!(radiusA >= 0 && radiusB >= 0) || !float.IsFinite(radiusA + radiusB + preferred.LengthSquared() +
            a.LengthSquared() + b.LengthSquared())) return default;
        var between = b - a;
        if (!ordered && between.Length() >= radiusA + radiusB)
            return radiusA + radiusB > 0 ? a + between * (radiusA / (radiusA + radiusB)) : (a + b) * .5f;
        var point = preferred;
        for (int i = 0; i < 12; i++)
        {
            point = Within(point, a, radiusA);
            point = Within(point, b, radiusB);
            if (!ordered && Vector3.Distance(point, a) <= radiusA * 1.001f && Vector3.Distance(point, b) <= radiusB * 1.001f)
                break;
        }
        return point;
    }

    internal static Vector3 Within(Vector3 point, Vector3 centre, float radius)
    {
        var off = point - centre;
        float length = off.Length();
        return length > radius ? centre + off * (radius / length) : point;
    }

    /// <summary>
    /// How far apart, middle to middle, two people stand at ease with a hand in each other's: each arm hanging about 25 degrees out.
    /// </summary>
    public static float ApartFor(in HoldingArm one, in HoldingArm other) => one.Width + other.Width + .42f * (one.Length + other.Length);

    /// <summary>
    /// How far apart at most a tall and a small one stand with a hand in each other's, so the small one's arm goes up at an angle to a hand
    /// that hangs low. Null when that hand comes down to where the small one's is at ease anyway: there is no limit. Points in world space.
    /// </summary>
    public static float? ApartAtMost(in HoldingArm one, in HoldingArm other)
    {
        var (small, tall) = one.Length <= other.Length ? (one, other) : (other, one);
        float lowest = tall.Shoulder.Y - .96f * tall.Length;
        if (lowest <= small.Shoulder.Y - .55f * small.Length)
            return null;
        // The small arm goes out by part of what is left of its reach at that height.
        float reach = .92f * small.Length, rise = Math.Clamp(lowest - small.Shoulder.Y, -reach, reach);
        return small.Width + .6f * MathF.Sqrt(MathF.Max(reach * reach - rise * rise, 0)) + .12f * tall.Length + tall.Width;
    }

    /// <summary>
    /// Whether a hand gets to a point, both in model metres with the floor at zero. The arm may be stretched by a factor and a few metres of
    /// slack. With legs the body may step in, crouch and bow for it: the point then lies between the floor and an arm's length above the
    /// shoulder, no further off than nine tenths of the arm and about a third of a metre at size one.
    /// </summary>
    public static bool InReach(Vector3 shoulder, float arm, Vector3 point, float stretch = 1, float slack = 0, bool legs = false)
    {
        if (Vector3.Distance(shoulder, point) <= arm * stretch + slack)
            return true;
        if (!legs)
            return false;
        // The shoulder of a body at size one is this high.
        float size = shoulder.Y / 1.29f;
        return size > .1f && point.Y > -.15f * size && point.Y < shoulder.Y + arm && MathF.Sqrt(point.X * point.X + point.Z * point.Z) <= arm * .9f + .35f * size;
    }

    /// <summary>Least-squares translation from points to goals in one space, capped in metres. Empty weights give equal votes.</summary>
    public static Vector3 Align(ReadOnlySpan<Vector3> points, ReadOnlySpan<Vector3> goals, ReadOnlySpan<float> weights, float most)
    {
        if (points.Length != goals.Length || !weights.IsEmpty && weights.Length != points.Length || !(most > 0)) return default;
        Vector3 sum = default;
        float total = 0;
        for (int i = 0; i < points.Length; i++)
        {
            float w = weights.IsEmpty ? 1 : weights[i];
            if (!(w >= 0)) return default;
            sum += (goals[i] - points[i]) * w;
            total += w;
        }
        if (!(total > 0) || !float.IsFinite(sum.LengthSquared())) return default;
        return Within(sum / total, default, most);
    }

    /// <summary>
    /// Interpolate world foot targets, with a squared sine lift along the world support normal.
    /// Clearance in metres, progress from zero to one. The caller keeps the step clock.
    /// </summary>
    public static FootTarget Step(in FootTarget start, in FootTarget goal, Vector3 supportNormal, float clearance, float progress)
    {
        if (!ValidFoot(start) || !ValidFoot(goal) ||
            !float.IsFinite(progress + clearance + supportNormal.LengthSquared())) return default;
        if (progress <= 0) return start;
        if (progress >= 1) return goal;
        float t = MotionMath.SmoothStep(progress), lift = MathF.Sin(MathF.PI * progress);
        var at = Vector3.Lerp(start.At, goal.At, t) + Unit(supportNormal, Vector3.UnitY) * (lift * lift * clearance);
        float swing = start.Swing + MathF.IEEERemainder(goal.Swing - start.Swing, MathF.Tau) * t;
        return new(at, MotionMath.Slerp(start.Turn, goal.Turn, t), Vector3.Lerp(start.Pole, goal.Pole, t),
            MathF.IEEERemainder(swing, MathF.Tau));

        static bool ValidFoot(in FootTarget foot) => ReachMath.Valid(foot.Turn) &&
            float.IsFinite(foot.At.LengthSquared() + foot.Pole.LengthSquared() + foot.Swing);
    }
}
