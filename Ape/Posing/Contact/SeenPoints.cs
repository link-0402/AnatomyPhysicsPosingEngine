using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Points of a surface with the unit way each faces, as one look at it has them: what lies behind something is missing.
/// Reach is how far off a place the nearest point may be to say anything of it. Beside is how far to the side of
/// that point the place still counts as seen. All lengths in the points' own unit, palm lengths for a hand.
/// </summary>
public readonly ref struct SeenPoints(ReadOnlySpan<Vector3> points, ReadOnlySpan<Vector3> facing, float reach, float beside)
{
    internal readonly ReadOnlySpan<Vector3> Points = points;
    internal readonly ReadOnlySpan<Vector3> Facing = facing;
    internal readonly float Reach = reach;
    internal readonly float Beside = beside;

    internal bool Valid => Points.Length > 0 && Points.Length == Facing.Length && Reach > 0 && Beside >= 0;

    // Over a place that's seen go by the way it faces. Past the last of them only a point itself can be touched.
    internal bool Touches(ReadOnlySpan<int> near, Vector3 at, float skin, out bool seen)
    {
        seen = false;
        int best = -1;
        float least = Reach * Reach;
        foreach (int i in near)
        {
            float d = Vector3.DistanceSquared(Points[i], at);
            if (d < least)
                (least, best) = (d, i);
        }
        if (best < 0)
            return false;
        float up = Vector3.Dot(at - Points[best], Facing[best]);
        seen = least - up * up < Beside * Beside;
        return seen ? up < skin : least < skin * skin;
    }
}

/// <summary>
/// How a finger closes, in degrees: X for the first link from straight along the palm, Y and Z for the next two, each from
/// the link before. It goes from Low to High by Step. Where nothing is met the outer two stay Free past the link before, or
/// Unseen where the finger went out past what's known. It feels its way on past that only for the first Feel degrees.
/// </summary>
public readonly record struct FingerClosing(Vector3 Low, Vector3 High, Vector3 Step, Vector3 Feel, Vector2 Free, Vector2 Unseen);

public static partial class HandShapes
{
    /// <summary>
    /// Close a finger one link at a time from Low until its skin is on a surface known only in parts. Skin is the finger's own
    /// depth in palm lengths. False with the default when nothing's met and nothing's hidden, for the caller's own loose finger.
    /// </summary>
    public static bool Close(FingerMeasure finger, float spreadDegrees, in FingerClosing closing, float skin, in SeenPoints surface, out FingerBend bend)
    {
        bend = default;
        if (!surface.Valid || !CanStep(closing.Low.X, closing.High.X, closing.Step.X) || !float.IsFinite(skin + spreadDegrees + finger.Root.LengthSquared()))
            return false;
        // The part of the surface in its own lane.
        const float lane = .42f, past = .25f;
        float reach = finger.Lengths.X + finger.Lengths.Y + finger.Lengths.Z + past, lean = MathF.Tan(spreadDegrees * MathF.PI / 180);
        using var buffer = Rented<int>.Unset(surface.Points.Length);
        int count = 0;
        for (int i = 0; i < surface.Points.Length; i++)
        {
            var off = surface.Points[i] - finger.Root;
            if (MathF.Abs(off.Z - MathF.Max(0, off.X) * lean) < lane && off.LengthSquared() < reach * reach)
                buffer[count++] = i;
        }
        var near = buffer.Span[..count];

        bool blind = false;
        float first = closing.Low.X;
        bool on = false, there = false, lost = false, tip = false;
        for (; first < closing.High.X; first += closing.Step.X)
        {
            if (Touches(surface, near, new(first, first + 5, first + 8), 0)) { on = true; break; }
            if (blind && first > closing.Feel.X) break;
        }
        first = MathF.Max(first - closing.Step.X, closing.Low.X);
        float middle = first + closing.Low.Y;
        if (!CanStep(middle, first + closing.High.Y, closing.Step.Y)) return false;
        for (; middle < first + closing.High.Y; middle += closing.Step.Y)
        {
            if (Touches(surface, near, new(first, middle, middle + (middle - first) * .4f), 1)) { there = true; break; }
            if (blind && middle > first + closing.Feel.Y) { lost = true; break; }
        }
        middle = there ? MathF.Max(middle - closing.Step.Y, first + 2) : first + (lost ? closing.Unseen.X : closing.Free.X);
        float last = middle + closing.Low.Z;
        if (!CanStep(last, middle + closing.High.Z, closing.Step.Z)) return false;
        for (; last < middle + closing.High.Z; last += closing.Step.Z)
        {
            if (Touches(surface, near, new(first, middle, last), 2)) { tip = true; break; }
            if (blind && last > middle + closing.Feel.Z) { lost = true; break; }
        }
        last = tip ? MathF.Max(last - closing.Step.Z, middle) : middle + (lost ? closing.Unseen.Y : closing.Free.Y);
        if (!on && !there && !tip && !lost)
            return false;
        bend = new(new(first, middle, last), spreadDegrees);
        return true;

        bool Touches(in SeenPoints surface, ReadOnlySpan<int> near, Vector3 degrees, int from)
        {
            var trial = new FingerBend(degrees, spreadDegrees);
            for (int link = from; link < 3; link++)
            {
                Vector3 one = finger.At(trial, link), two = finger.At(trial, link + 1);
                for (int k = 1; k <= 3; k++)
                {
                    if (surface.Touches(near, Vector3.Lerp(one, two, k / 3f), skin, out bool seen))
                        return true;
                    blind = !seen;
                }
            }
            return false;
        }
    }

    /// <summary>
    /// Lower a thumb held out along a surface until the end of its second link, or a point short of it, is on it. The unit
    /// ways of both links lie in the palm's plane. Low, high and step of the rise into the palm in degrees. Null if it
    /// never gets there.
    /// </summary>
    public static float? LayThumb(FingerMeasure thumb, Vector3 first, Vector3 second, Vector3 riseDegrees, float skin, in SeenPoints surface)
    {
        if (!surface.Valid || !CanStep(riseDegrees.X, riseDegrees.Y, riseDegrees.Z) || !float.IsFinite(skin + thumb.Root.LengthSquared() + first.LengthSquared() + second.LengthSquared()))
            return null;
        const float within = 1.265f;
        using var buffer = Rented<int>.Unset(surface.Points.Length);
        int count = 0;
        for (int i = 0; i < surface.Points.Length; i++)
            if (Vector3.DistanceSquared(surface.Points[i], thumb.Root) < within * within)
                buffer[count++] = i;
        var near = buffer.Span[..count];
        for (float rise = riseDegrees.X; rise <= riseDegrees.Y; rise += riseDegrees.Z)
        {
            var (s, c) = MathF.SinCos(rise * MathF.PI / 180);
            var knee = thumb.Root + (first * c + Vector3.UnitY * s) * thumb.Lengths.X;
            var end = (second * c + Vector3.UnitY * s) * thumb.Lengths.Y;
            // Its ball lies on the surface in any case, so go by the second link.
            if (!surface.Touches(near, knee + end * .4f, skin, out _) && !surface.Touches(near, knee + end, skin, out _))
                continue;
            return MathF.Max(rise - riseDegrees.Z, riseDegrees.X);
        }
        return null;
    }
}

/// <summary>
/// An open hand lying on something flat: the ball of the thumb, the knuckles and the little finger's side on it, the hollow
/// of the palm off it. Height is the wrist's middle above the surface in palm lengths. Dip lowers the fingers' end and
/// Roll raises the thumb's side, both in radians.
/// </summary>
public readonly record struct FlatHand(float Height, float Dip, float Roll)
{
    /// <summary>
    /// Lay a hand on the lowest places of its underside, in palm lengths from the wrist: X along the fingers, Y out of the
    /// palm, Z to the thumb. Tilt it by no more than it takes, up to 9 degrees down and 11 over. Give is how far the skin yields.
    /// </summary>
    public static FlatHand On(ReadOnlySpan<Vector3> under, float give)
    {
        FlatHand best = default;
        float least = float.MaxValue;
        for (int dip = 0; dip <= 9; dip++)
            for (int roll = 0; roll <= 11; roll++)
            {
                float a = dip * MathF.PI / 180, b = roll * MathF.PI / 180;
                var down = Vector3.Normalize(new Vector3(MathF.Sin(a), MathF.Cos(a) * MathF.Cos(b), -MathF.Sin(b)));
                float height = 0, knuckles = 0, edge = 0;
                foreach (var p in under)
                {
                    float deep = Vector3.Dot(p, down);
                    height = MathF.Max(height, deep);
                    if (p.X > .75f)
                        knuckles = MathF.Max(knuckles, deep);
                    if (p.Z < -.12f)
                        edge = MathF.Max(edge, deep);
                }
                float cost = height + .8f * (height - knuckles) + .5f * (height - edge) + .35f * (a + b);
                if (cost < least)
                    (least, best) = (cost, new(height - give, a, b));
            }
        return best with { Height = Math.Clamp(best.Height, .10f, .50f) };
    }

    /// <summary>
    /// The wrist and the ways of its fingers and palm for the middle of the palm at a point on the surface. All in one space,
    /// where the hand is a left one. Along is where on the hand that middle is, in palm lengths from the wrist.
    /// </summary>
    public (Vector3 Wrist, Vector3 Fingers, Vector3 Palm) At(Vector3 point, Vector3 outward, Vector3 fingers, float palmLength, float along)
    {
        var n = TwoBone.Unit(-outward, Vector3.UnitZ);
        var f = TwoBone.Unit(fingers - n * Vector3.Dot(fingers, n), TwoBone.Unit(Vector3.Cross(n, Vector3.UnitX), Vector3.UnitY));
        var thumb = Vector3.Cross(n, f);
        var way = f * MathF.Cos(Dip) + n * MathF.Sin(Dip);
        var side = thumb * MathF.Cos(Roll) - n * MathF.Sin(Roll);
        return (point - (f * along + n * Height) * palmLength, way, TwoBone.Unit(Vector3.Cross(way, side), n));
    }
}
