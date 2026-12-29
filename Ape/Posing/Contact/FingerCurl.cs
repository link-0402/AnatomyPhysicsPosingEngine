using System.Numerics;

namespace Ape.Posing;

/// <summary>Signed distance in drawn metres. Negative inside, positive outside.</summary>
public interface IPointGap
{
    /// <summary>Distance from a drawn point to the surface, in metres.</summary>
    float Gap(Vector3 point);
}

/// <summary>
/// A straight surface about a unit axis in drawn space. Radius changes by Slope metres per metre from At,
/// at most Below thinner or Above thicker. From and To cut off the measurement along the axis, without end caps.
/// </summary>
public readonly record struct AxialSurface(Vector3 At, Vector3 Axis, float Radius, float Slope,
    float Below, float Above, float From, float To) : IPointGap
{
    /// <summary>Lower bound in metres on the tapered radius.</summary>
    public float MinimumRadius { get; init; }

    /// <summary>The radial gap in metres, including the taper at the point's height.</summary>
    public float Gap(Vector3 point)
    {
        if (!(Axis.LengthSquared() is > 1e-10f and < float.PositiveInfinity) || Below < 0 || Above < 0) return float.NaN;
        var off = point - At;
        float along = Vector3.Dot(off, Axis);
        if (along < From || along > To) return float.PositiveInfinity;
        float radius = Slope == 0 ? Radius : MathF.Max(MinimumRadius, Math.Clamp(Radius + Slope * along, Radius - Below, Radius + Above));
        return (off - Axis * along).Length() - radius;
    }
}

/// <summary>A point in Joint's local frame, with its pad radius in drawn metres.</summary>
public readonly record struct FingerSample(int Joint, Vector3 Local, float Radius)
{
    /// <summary>Attach a measured model point to the hinge carrying it, before the drawn transform.</summary>
    public static FingerSample FromModel(int joint, in MotionTransform bone, Vector3 point, float radius) =>
        new(joint, ReachMath.Untransform(bone, point), radius);
}

/// <summary>A hinge in the starting model pose. Low and High limit its turn in radians, Share is radians per unit of curl.</summary>
public readonly record struct FingerConstraint(int Joint, Vector3 Axis, float Low, float High, float Share);

public static partial class HandShapes
{
    /// <summary>Sign a model-space hinge so a positive turn brings the first link toward the palm.</summary>
    public static Vector3 CurlAxis(Vector3 hinge, Vector3 link, Vector3 palm)
    {
        var bent = Vector3.Transform(link, Quaternion.CreateFromAxisAngle(hinge, .3f));
        return Vector3.Dot(bent - link, palm) < 0 ? -hinge : hinge;
    }

    /// <summary>
    /// Samples a finger from model joints in metres. The middle joint, last joint and tip, optionally with
    /// each link's midpoint first. A missing last joint (-1) extends the first link by <paramref name="missing"/>
    /// of its length. The tip extends the next by <paramref name="extension"/>. Set <paramref name="straightMissing"/>
    /// to keep a missing link in line with the first as it turns. Otherwise it bends at the middle joint.
    /// Returns the number written or zero if the pose or buffer can't supply them.
    /// </summary>
    public static int Samples(ReadOnlySpan<MotionTransform> joints, int first, int second, int tip, float radius,
        float missing, float extension, bool midpoints, Span<FingerSample> samples, bool straightMissing = false)
    {
        if ((uint)first >= joints.Length || (uint)second >= joints.Length || tip >= joints.Length ||
            !ReachMath.Valid(joints[first]) || !ReachMath.Valid(joints[second]) || tip >= 0 && !ReachMath.Valid(joints[tip]) ||
            samples.Length < (midpoints ? 6 : 3) || radius < 0 || !float.IsFinite(radius + missing + extension)) return 0;
        var a = joints[first].Position;
        var b = joints[second].Position;
        var c = tip < 0 ? b + (b - a) * missing : joints[tip].Position;
        if (Vector3.DistanceSquared(a, b) < 1e-12f || Vector3.DistanceSquared(b, c) < 1e-12f) return 0;
        var end = c + (c - b) * extension;
        int last = straightMissing && tip < 0 ? first : second;
        int n = 0;
        if (midpoints) samples[n++] = FingerSample.FromModel(first, joints[first], Vector3.Lerp(a, b, .5f), radius);
        samples[n++] = new(second, Vector3.Zero, radius);
        if (midpoints) samples[n++] = FingerSample.FromModel(last, joints[last], Vector3.Lerp(b, c, .5f), radius);
        samples[n++] = FingerSample.FromModel(last, joints[last], c, radius);
        if (midpoints) samples[n++] = FingerSample.FromModel(last, joints[last], Vector3.Lerp(c, end, .5f), radius);
        samples[n++] = FingerSample.FromModel(last, joints[last], end, radius);
        return n;
    }

    /// <summary>
    /// Find and ease one finger's curl against a drawn surface. See <see cref="CurlTarget{T}"/> for the
    /// search. Pass the last shown curl and elapsed seconds. A positive linear rate blends that fraction
    /// per second instead of easing exponentially. NaN for invalid input.
    /// </summary>
    public static float Curl<T>(ReadOnlySpan<FingerSample> samples, ReadOnlySpan<MotionTransform> joints,
        ReadOnlySpan<FingerConstraint> constraints, in Matrix4x4 drawn, in T contact, float low, float high,
        int samplesAcross, int refinements, float previous, float seconds, float linearRate = 0)
        where T : struct, IPointGap, allows ref struct
    {
        float target = CurlTarget(samples, joints, constraints, drawn, contact, low, high, samplesAcross, refinements);
        return EaseCurl(previous, target, seconds, linearRate);
    }

    /// <summary>Ease toward a retained target between searches. Opening is faster than closing.</summary>
    public static float EaseCurl(float previous, float target, float seconds, float linearRate = 0)
    {
        if (!float.IsFinite(previous) || linearRate > 0 && seconds <= 0) return target;
        float blend = linearRate > 0 ? Math.Clamp(seconds * linearRate, 0, 1)
            : 1 - MathF.Exp(-MathF.Max(0, seconds) * (target < previous ? 22 : 10));
        return previous + (target - previous) * blend;
    }

    /// <summary>
    /// Replay the eased curl as two model-space branch turns. The second axis follows the first turn.
    /// Set <paramref name="openingShare"/> to 1 for the endpoint search. Returns two moves or zero on failure.
    /// </summary>
    public static int CurlMoves(ReadOnlySpan<FingerConstraint> constraints, float curl, Span<ReachMove> moves, float openingShare = .25f)
    {
        if (moves.Length < 2 || !ValidHinges(constraints) || !float.IsFinite(curl + openingShare)) return 0;
        var (a, b) = CurlTurns(constraints[0], constraints[1], curl, openingShare);
        if (!ReachMath.Valid(a) || !ReachMath.Valid(b)) return 0;
        moves[0] = new(constraints[0].Joint, default, a);
        moves[1] = new(constraints[1].Joint, default, b);
        return 2;
    }

    private static bool ValidHinges(ReadOnlySpan<FingerConstraint> hinges)
    {
        static bool Valid(FingerConstraint hinge) => hinge.Joint >= 0 && hinge.Axis.LengthSquared() is > 1e-10f and < float.PositiveInfinity &&
            hinge.Low <= hinge.High && float.IsFinite(hinge.Share);
        return hinges.Length == 2 && hinges[0].Joint != hinges[1].Joint && Valid(hinges[0]) && Valid(hinges[1]);
    }

    private static (Quaternion Base, Quaternion Tip) CurlTurns(FingerConstraint first, FingerConstraint second, float curl, float openingShare)
    {
        var a = Quaternion.CreateFromAxisAngle(Vector3.Normalize(first.Axis), Math.Clamp(curl * first.Share, first.Low, first.High));
        var axis = Vector3.Normalize(Vector3.Transform(second.Axis, a));
        float tip = curl < 0 ? curl * openingShare : curl;
        return (a, Quaternion.CreateFromAxisAngle(axis, Math.Clamp(tip * second.Share, second.Low, second.High)));
    }

    /// <summary>
    /// The clear curl nearest contact, before easing. Two hinges, base first, in model space. Each sample
    /// rides one hinge. Apply <paramref name="drawn"/> once after both turns. Search the given intervals from
    /// the one nearest zero, opening when already inside with a quarter turn at the second hinge. Zero intervals
    /// tests the ends directly with both hinges at full share. Each refinement halves the interval.
    /// For an unchanged grip on skin, pass the previous target as resting. Keep it while it still
    /// touches, or changing the curl brings no measurable gain. Leave it unset when changing grips.
    /// Returns NaN for invalid input. No pose is written.
    /// </summary>
    public static float CurlTarget<T>(ReadOnlySpan<FingerSample> samples, ReadOnlySpan<MotionTransform> joints,
        ReadOnlySpan<FingerConstraint> constraints, in Matrix4x4 drawn, in T contact, float low, float high,
        int samplesAcross, int refinements, float resting = float.NaN) where T : struct, IPointGap, allows ref struct
    {
        if (samples.IsEmpty || !ValidHinges(constraints) ||
            constraints[0].Joint >= joints.Length || constraints[1].Joint >= joints.Length || !float.IsFinite(high - low) ||
            low >= high || samplesAcross < 0 || refinements < 0 || !(MathF.Abs(drawn.GetDeterminant()) is > 0 and < float.PositiveInfinity))
            return float.NaN;
        var a = joints[constraints[0].Joint];
        var b = joints[constraints[1].Joint];
        if (!ReachMath.Valid(a) || !ReachMath.Valid(b) || Vector3.DistanceSquared(a.Position, b.Position) < 1e-12f) return float.NaN;
        float length = 0;
        foreach (var sample in samples)
        {
            if (sample.Joint != constraints[0].Joint && sample.Joint != constraints[1].Joint ||
                !(sample.Radius >= 0) || !float.IsFinite(sample.Radius + sample.Local.LengthSquared())) return float.NaN;
            length = MathF.Max(length, Vector3.Distance(ReachMath.Transform(joints[sample.Joint], sample.Local), a.Position));
        }
        // Skin right at the knuckle stays put. Keep at least two samples, in their original order.
        float near = samplesAcross == 0 ? 0 : length * .35f;
        int keepNear = 2;
        foreach (var sample in samples)
            if (Vector3.Distance(ReachMath.Transform(joints[sample.Joint], sample.Local), a.Position) >= near) keepNear--;
        var search = new CurlSearch<T>(samples, a, b, constraints[0], constraints[1], drawn, contact, near, keepNear, samplesAcross == 0);
        return search.Find(low, high, samplesAcross, refinements, resting);
    }

    private readonly ref struct CurlSearch<T>(ReadOnlySpan<FingerSample> samples, MotionTransform a, MotionTransform b,
        FingerConstraint first, FingerConstraint second, Matrix4x4 drawn, T contact, float near, int keepNear, bool endpoints)
        where T : struct, IPointGap, allows ref struct
    {
        private readonly ReadOnlySpan<FingerSample> points = samples;
        private readonly T surface = contact;

        public float Find(float low, float high, int intervals, int refinements, float resting)
        {
            // The nearest samples can change between readings even on a rigidly moving patch.
            // Test the old goal in the new pose, in metres. A flat spot can have many valid curls.
            const float touch = .002f;
            float was = resting >= low && resting <= high ? Gap(resting) : float.NaN;
            if (was >= -touch && was <= touch) return resting;
            float found = Search(low, high, intervals, refinements);
            if (found == resting || !float.IsFinite(found)) return found;
            // If no curl clears the skin, the search can fall back to its starting angle.
            // Require the same gain as on the clear side before moving a settled finger.
            if (was < -touch && Gap(found) <= was + touch) return resting;
            return was > touch && Gap(found) >= was - touch ? resting : found;
        }

        float Search(float low, float high, int intervals, int refinements)
        {
            if (endpoints)
            {
                var open = Gap(low, true);
                if (float.IsNaN(open)) return float.NaN;
                if (open < 0) return low;
                var shut = Gap(high, true);
                if (float.IsNaN(shut)) return float.NaN;
                if (shut >= 0) return high;
                return Refine(low, high, refinements);
            }
            int start = Math.Clamp((int)MathF.Round(intervals * -low / (high - low)), 0, intervals);
            float previous = low + (high - low) * start / intervals;
            float target = previous, best = Gap(previous);
            if (float.IsNaN(best)) return float.NaN;
            int step = best < 0 ? -1 : 1;
            for (int k = start + step; k >= 0 && k <= intervals; k += step)
            {
                float next = low + (high - low) * k / intervals;
                float gap = Gap(next, step > 0);
                if (float.IsNaN(gap)) return float.NaN;
                if (step > 0 && gap < 0) return Refine(previous, next, refinements);
                if (step < 0 && gap >= 0) return Refine(next, previous, refinements);
                if (step > 0 ? gap < best : gap > best + .001f) (target, best) = (next, gap);
                previous = next;
            }
            return target;
        }

        private float Refine(float clear, float blocked, int refinements)
        {
            for (int i = 0; i < refinements; i++)
            {
                float mid = (clear + blocked) / 2;
                float gap = Gap(mid, true);
                if (float.IsNaN(gap)) return float.NaN;
                if (gap >= 0) clear = mid;
                else blocked = mid;
            }
            return clear;
        }

        private float Gap(float curl, bool stopOnContact = false)
        {
            var (ra, rb) = CurlTurns(first, second, curl, endpoints ? 1 : .25f);
            var pivot = a.Position + Vector3.Transform(b.Position - a.Position, ra);
            float least = float.PositiveInfinity;
            int remaining = keepNear;
            foreach (var sample in points)
            {
                bool distal = sample.Joint == second.Joint;
                var p = ReachMath.Transform(distal ? b : a, sample.Local);
                if (Vector3.Distance(p, a.Position) < near && remaining-- <= 0) continue;
                p = a.Position + Vector3.Transform(p - a.Position, ra);
                if (distal) p = pivot + Vector3.Transform(p - pivot, rb);
                least = MathF.Min(least, surface.Gap(Vector3.Transform(p, drawn)) - sample.Radius);
                if (stopOnContact && least < 0) break;
            }
            return least;
        }
    }
}
