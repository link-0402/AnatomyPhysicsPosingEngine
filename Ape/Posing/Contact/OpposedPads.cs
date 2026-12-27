using System.Numerics;

namespace Ape.Posing;

/// <summary>Centre between the pads in palm lengths, direction of thumb pressure and the two poses.</summary>
public readonly record struct OpposedPads(Vector3 Point, Vector3 Press, FingerBend Finger, ThumbReach Thumb);

public static partial class HandShapes
{
    /// <summary>
    /// Find a common centre for two pads a diameter apart. Each rigid pad lies a fraction of its
    /// first link beyond its middle joint. Depths and radius are in palm lengths. Preferred angles
    /// in degrees are the first bend, further bend at the middle joint and spread.
    /// </summary>
    public static OpposedPads Oppose(FingerMeasure finger, FingerMeasure thumb, float radius,
        float fingerFraction, float fingerDepth, float thumbFraction, float thumbDepth,
        float baseDegrees, float middleDegrees, float spreadDegrees)
    {
        float first = finger.Lengths.X, l1 = thumb.Lengths.X, l2 = l1 * thumbFraction;
        float least = float.MaxValue;
        OpposedPads best = default;
        void Try(float a, float b, float spread)
        {
            var way = FingerBend.Way(b, spread);
            var pad = FingerBend.Way(b + 90, 0);
            pad = Unit(pad - way * Vector3.Dot(pad, way), Vector3.UnitY);
            var at = finger.Root + FingerBend.Way(a, spread) * first + way * (first * fingerFraction) + pad * (fingerDepth + radius);
            float cost = .0016f * MathF.Abs(a - baseDegrees) + .0016f * MathF.Abs(b - a - middleDegrees) + .003f * MathF.Abs(spread - spreadDegrees);
            if (cost >= least) return;

            var line = at + pad * (radius + thumbDepth) - thumb.Root;
            float far = line.Length(), near = l1 - l2 * .3f;
            float d = Math.Clamp(far, near, MathF.Max(near, l1 + l2 - .002f));
            var along = Unit(line, thumb.Rest);
            float cos = ThumbCos(l1, l2, d);
            var one = Unit(Vector3.UnitZ - along * along.Z, Vector3.UnitX);
            var two = Vector3.Cross(along, one);
            // The same endpoint allows many knuckle positions. Prefer a bend toward the pad with little sideways twist.
            for (int round = 0; round < 16; round++)
            {
                var (sin, cosine) = MathF.SinCos(round * MathF.Tau / 16);
                var start = Vector3.Normalize(along * (l1 * cos) + (one * cosine + two * sin) * (l1 * MathF.Sqrt(1 - cos * cos)));
                var turn = Roll(thumb.Rest, start, Unit(along * d - start * l1, start), -pad);
                float ahead = Vector3.Dot(turn.Second, turn.First), toPad = Vector3.Dot(turn.Second, turn.Facing);
                float side = Vector3.Dot(turn.Second, Vector3.Cross(turn.First, turn.Facing));
                float swung = MathF.Acos(Math.Clamp(Vector3.Dot(turn.First, thumb.Rest), -1, 1)) / (MathF.PI / 180);
                float faces = Vector3.Dot(Vector3.Transform(turn.Facing, ThumbReach.Carry(turn.First, turn.Second)), -pad);
                float score = cost + MathF.Abs(far - d) * 9 + .55f * (1 - faces) + .9f * MathF.Abs(side)
                    + 1.2f * MathF.Max(0, -toPad - .12f) + .8f * MathF.Max(0, .70f - ahead) + .004f * MathF.Max(0, swung - 36);
                if (!(score < least)) continue;
                least = score;
                best = new(at, -pad, new(new(a, b, b), spread), turn with { Miss = MathF.Abs(far - d) });
            }
        }

        for (float spread = -4; spread <= 12; spread += 4)
        for (float a = 0; a <= 80; a += 5)
        for (float m = 8; m <= 100; m += 6)
            Try(a, a + m, spread);
        for (float step = 2; step > .4f; step *= .6f)
        {
            var (d, spread) = best.Finger;
            for (int i = -2; i <= 2; i++)
            for (int k = -2; k <= 2; k++)
            for (int s = -1; s <= 1; s++)
                Try(d.X + i * step, MathF.Max(d.Y + k * step, d.X + i * step + 4), spread + s * step);
        }
        return best;
    }

    /// <summary>
    /// Spread two neighbouring fingers to the requested centre spacing in palm lengths.
    /// Along runs from -1 at the root through 0 at the middle joint to 1 at the next joint.
    /// The second finger swings half as far the other way. Returns the spread in degrees and both points.
    /// </summary>
    public static (float SpreadDegrees, Vector3 First, Vector3 Second) Separate(FingerMeasure first,
        FingerMeasure second, Vector3 firstDegrees, Vector3 secondDegrees, float along, float spacing)
    {
        Vector3 On(FingerMeasure finger, Vector3 degrees, float spread)
        {
            var bend = new FingerBend(degrees, spread);
            var middle = finger.At(bend, 1);
            if (along < 0) return Vector3.Lerp(middle, finger.Root, -along);
            return Vector3.Lerp(middle, finger.At(bend, finger.HasTip ? 2 : 3), finger.HasTip ? along : along * .55f);
        }
        float lo = -10, hi = 16;
        for (int i = 0; i < 18; i++)
        {
            float mid = (lo + hi) / 2;
            if ((On(first, firstDegrees, mid) - On(second, secondDegrees, -mid * .5f)).Length() < spacing) lo = mid;
            else hi = mid;
        }
        float spread = (lo + hi) / 2;
        return (spread, On(first, firstDegrees, spread), On(second, secondDegrees, -spread * .5f));
    }

    /// <summary>
    /// Close a finger one link at a time until its skin reaches a surface. The matrix takes palm
    /// lengths to drawn metres. Radii are in metres, limits in degrees within one turn of the preceding link.
    /// </summary>
    public static FingerBend Wrap<T>(FingerMeasure finger, float spreadDegrees, Vector3 lowDegrees,
        Vector3 highDegrees, Vector3 radii, in Matrix4x4 drawn, in T surface)
        where T : struct, IPointGap, allows ref struct
    {
        var bend = Vector3.Zero;
        for (int i = 0; i < 3; i++)
        {
            if (!(lowDegrees[i] >= -360 && highDegrees[i] <= 360 && lowDegrees[i] <= highDegrees[i])) return default;
            float previous = i == 0 ? 0 : bend[i - 1];
            float angle = previous + lowDegrees[i], end = previous + highDegrees[i];
            for (; angle < end; angle += 1.5f)
            {
                float a = i == 0 ? angle : bend.X, b = i == 0 ? angle + 6 : i == 1 ? angle : bend.Y;
                var trial = new FingerBend(new(a, b, i == 2 ? angle : b + 4), spreadDegrees);
                var near = finger.At(trial, i);
                var far = finger.At(trial, i + 1);
                float least = float.MaxValue;
                for (int k = i == 2 ? 2 : 3; k <= 5; k++)
                    least = MathF.Min(least, surface.Gap(Vector3.Transform(Vector3.Lerp(near, far, k / 5f), drawn)));
                if (least <= radii[i]) break;
            }
            bend[i] = MathF.Min(angle, end);
        }
        return new(bend, spreadDegrees);
    }
}
