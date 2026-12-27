using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Directions of the three links, each measured from straight in degrees. Positive bends go into
/// the palm, positive spread toward the index side. X points along the palm, Y out of it, Z across.
/// </summary>
public readonly record struct FingerBend(Vector3 Degrees, float SpreadDegrees)
{
    /// <summary>Unit direction of one link in palm axes.</summary>
    public static Vector3 Way(float degrees, float spreadDegrees)
    {
        var (s, c) = MathF.SinCos(degrees * MathF.PI / 180);
        var (ss, cs) = MathF.SinCos(spreadDegrees * MathF.PI / 180);
        return new(c * cs, s, c * ss);
    }

    /// <summary>Roll axis across the bent finger, toward the index side.</summary>
    public Vector3 Across
    {
        get
        {
            var (s, c) = MathF.SinCos(SpreadDegrees * MathF.PI / 180);
            return new(-s, 0, c);
        }
    }
}

/// <summary>
/// A knuckle and three link lengths in palm lengths, measured from the wrist in palm axes.
/// A thumb uses the first two lengths and its unit direction at rest.
/// </summary>
public readonly record struct FingerMeasure(Vector3 Root, Vector3 Lengths, Vector3 Rest, bool HasTip)
{
    /// <summary>Measure from joint centres. Extrapolate missing lengths. Returns default without a first link.</summary>
    public static FingerMeasure From(HandFinger finger, Vector3 root, Vector3 middle, Vector3? last)
    {
        float first = Vector3.Distance(root, middle);
        if (!(first is > 0 and < float.PositiveInfinity)) return default;
        var rest = Vector3.Normalize(middle - root);
        if (finger == HandFinger.Thumb) return new(root, new(first, first * .30f, 0), rest, false);
        float mid = last.HasValue ? Vector3.Distance(middle, last.Value) : first * .50f;
        return new(root, new(first, mid, first * .30f), rest, last.HasValue);
    }

    /// <summary>On a finger without a tip bone the middle joint carries part of the tip bend.</summary>
    public FingerBend Fold(FingerBend bend)
    {
        if (HasTip) return bend;
        var d = bend.Degrees;
        float middle = d.Y + (d.Z - d.Y) * .42f;
        return new(new(d.X, middle, middle), bend.SpreadDegrees);
    }

    /// <summary>Joint centre in palm lengths, from 0 at the knuckle to 3 at the fingertip. Pass the unfolded bend.</summary>
    public Vector3 At(FingerBend bend, int joint)
    {
        var d = Fold(bend).Degrees;
        var at = Root;
        for (int i = 0; i < joint; i++) at += FingerBend.Way(d[i], bend.SpreadDegrees) * Lengths[i];
        return at;
    }

    /// <summary>The fingertip in palm lengths for unit link directions in palm axes, such as those of an authored shape.</summary>
    public Vector3 Tip(Vector3 first, Vector3 second, Vector3 last) => Root + first * Lengths.X + second * Lengths.Y + last * Lengths.Z;

    /// <summary>Least centre-line distance in palm lengths to a segment, sampled at quarters of each link.</summary>
    public float Clearance(FingerBend bend, Vector3 from, Vector3 to)
    {
        float least = float.MaxValue;
        for (int i = 0; i < 3; i++)
            least = MathF.Min(least, HandShapes.Apart(At(bend, i), At(bend, i + 1), from, to, 4));
        return least;
    }
}

/// <summary>Unit thumb directions and roll axes in palm space. Facing is the first pad's normal. Miss is in palm lengths.</summary>
public readonly record struct ThumbReach(Vector3 First, Vector3 Second, Vector3 Across, Vector3 Facing, float Miss)
{
    /// <summary>Carry the first joint's roll to the second without adding twist.</summary>
    public Vector3 SecondAcross => Vector3.Transform(Across, Carry(First, Second));

    internal static Quaternion Carry(Vector3 from, Vector3 to) =>
        Vector3.Dot(Vector3.Normalize(from), Vector3.Normalize(to)) > .99999f ? Quaternion.Identity : TwoBone.Between(from, to);
}

public static partial class HandShapes
{
    /// <summary>A resting thumb's pad in palm axes, before it is squared to the thumb.</summary>
    internal static readonly Vector3 ThumbPad = new(0, .25f, -1);

    /// <summary>
    /// Reach a pad centre in palm lengths. Pad is a fraction of the last link, 1 for the tip.
    /// Cost includes the small preference for bending both joints together.
    /// </summary>
    public static (FingerBend Bend, float Cost) Reach(FingerMeasure finger, Vector3 point, float pad = .72f) =>
        Search(finger, point, pad, default);

    private static (FingerBend Bend, float Cost) Search(FingerMeasure finger, Vector3 point, float pad, in FitSpace space)
    {
        var root = finger.Root;
        float spread = Math.Clamp(MathF.Atan2(point.Z - root.Z, MathF.Max(.05f, point.X - root.X)) * 180 / MathF.PI, -16, 16);
        float best = float.MaxValue, depth = float.MaxValue;
        FingerBend bend = default;
        for (int pass = 0; pass < 3; pass++)
        {
            float a0 = bend.Degrees.X, m0 = bend.Degrees.Y - a0;
            float step = pass == 0 ? 9 : pass == 1 ? 2.5f : .6f, span = step * 4;
            for (float a = pass == 0 ? -12 : a0 - span; a <= (pass == 0 ? 92 : a0 + span); a += step)
            for (float m = pass == 0 ? 4 : m0 - span; m <= (pass == 0 ? 105 : m0 + span); m += step)
            {
                if (a < -15 || a > 95 || m < 2 || m > 108) continue;
                float b = a + m;
                var trial = new FingerBend(new(a, b, b + m * .55f), spread);
                float through = 0, miss;
                if (space.Constrained)
                {
                    // Score the whole reach. The caller blends the winner, once.
                    var fit = space.Place(finger, space.Aim(finger, trial, 1), pad, default);
                    through = fit.Depth;
                    miss = fit.Miss / space.Palm.Length;
                }
                else
                {
                    var at = Vector3.Lerp(finger.At(trial, 2), finger.At(trial, 3), pad);
                    miss = Vector3.Distance(at, point);
                }
                float cost = miss + .0004f * MathF.Abs(m - a * .9f);
                if (through < depth || through == depth && cost < best)
                    (bend, best, depth) = (trial, cost, through);
            }
        }
        return (bend, best);
    }

    /// <summary>
    /// Reach a thumb pad in palm lengths, bending away from the direction of pressure. Pad is a
    /// fraction of the second link. Miss is the distance lost to the bend and extension limits.
    /// </summary>
    public static ThumbReach ThumbTo(FingerMeasure thumb, Vector3 point, Vector3 press, float pad = .62f)
    {
        float l1 = thumb.Lengths.X, l2 = thumb.Lengths.Y * pad;
        var line = point - thumb.Root;
        float near = MathF.Sqrt(l1 * l1 + l2 * l2 + 2 * l1 * l2 * .21f);
        float d = Math.Clamp(line.Length(), near, MathF.Max(near, l1 + l2 - .004f));
        var way = Unit(line, thumb.Rest);
        var back = Unit(-press - way * Vector3.Dot(-press, way), Vector3.UnitZ);
        float cos = ThumbCos(l1, l2, d);
        var knee = thumb.Root + way * (l1 * cos) + back * (l1 * MathF.Sqrt(MathF.Max(0, 1 - cos * cos)));
        var first = Vector3.Normalize(knee - thumb.Root);
        var end = thumb.Root + way * d;
        return Roll(thumb.Rest, first, Unit(end - knee, first), press) with { Miss = Vector3.Distance(end, point) };
    }

    private static float ThumbCos(float first, float second, float distance) =>
        Math.Clamp((first * first + distance * distance - second * second) / (2 * first * distance), -1, 1);

    /// <summary>Bring the thumb over from rest and roll its pad toward pressure, all directions in palm axes.</summary>
    public static ThumbReach Roll(Vector3 rest, Vector3 first, Vector3 second, Vector3 press)
    {
        const float most = 38 * MathF.PI / 180;
        first = Unit(first, rest);
        second = Unit(second, first);
        var side = Unit(Vector3.UnitZ - rest * rest.Z, Vector3.UnitX);
        var faces = ThumbPad;
        faces = Unit(faces - rest * Vector3.Dot(faces, rest), Vector3.UnitY);
        var over = ThumbReach.Carry(rest, first);
        (side, faces) = (Vector3.Transform(side, over), Vector3.Transform(faces, over));
        var want = press - first * Vector3.Dot(press, first);
        // The pad has no preferred roll when pressed end on.
        float roll = MathF.Atan2(Vector3.Dot(first, Vector3.Cross(faces, want)), Vector3.Dot(faces, want))
            * Math.Clamp((want.Length() - .15f) / .35f, 0, 1);
        var rolled = Quaternion.CreateFromAxisAngle(first, most * MathF.Tanh(roll / most));
        return new(first, second, Vector3.Transform(side, rolled), Vector3.Transform(faces, rolled), 0);
    }

    private static Vector3 Unit(Vector3 direction, Vector3 fallback) =>
        direction.LengthSquared() > 1e-10f ? Vector3.Normalize(direction) : fallback;

    /// <summary>Distance to a segment in palm lengths, sampling the first segment including both ends. Use at least one interval.</summary>
    public static float Apart(Vector3 a, Vector3 b, Vector3 from, Vector3 to, int intervals = 5)
    {
        if (intervals < 1) return float.NaN;
        var line = to - from;
        float least = float.MaxValue;
        for (int k = 0; k <= intervals; k++)
        {
            var at = Vector3.Lerp(a, b, (float)k / intervals);
            float t = Math.Clamp(Vector3.Dot(at - from, line) / MathF.Max(line.LengthSquared(), 1e-6f), 0, 1);
            least = MathF.Min(least, Vector3.Distance(at, from + line * t));
        }
        return least;
    }
}
