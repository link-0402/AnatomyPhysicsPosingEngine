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
