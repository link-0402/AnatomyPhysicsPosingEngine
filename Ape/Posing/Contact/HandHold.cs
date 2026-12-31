using System.Numerics;

namespace Ape.Posing;

/// <summary>A pad to put near a common centre. Offset is in palm lengths in the held thing's axes. Weight is the cost per palm length it is off.</summary>
public readonly record struct PadGoal(HandFinger Finger, Vector3 Offset, float Weight);

/// <summary>What decides between centres the pads reach equally well. Everything left at zero has no say.</summary>
public readonly record struct HoldTaste
{
    /// <summary>The share of the thumb's length from its root to StretchAt, and the cost per unit off it.</summary>
    public Vector2 Stretch { get; init; }
    /// <summary>The point measured for Stretch, off the centre like a goal's offset.</summary>
    public Vector3 StretchAt { get; init; }
    /// <summary>The first goal's bend at the knuckle and at the middle joint, in degrees from straight, each with the cost per degree off it.</summary>
    public Vector2 Base { get; init; }
    public Vector2 Middle { get; init; }
    /// <summary>The cost of the first goal's last link and the thumb's not pointing one way, square to the thumb's pressure.</summary>
    public float Parallel { get; init; }
    /// <summary>The least cosine between the thumb's first link and its way at rest, and the cost per unit below it.</summary>
    public Vector2 ThumbSwing { get; init; }
}

/// <summary>The best centre and turn by index, the thumb there and what it cost. The fingers' bends are in the span given.</summary>
public readonly record struct PadHold(bool Found, int Centre, int Turn, ThumbReach Thumb, float Cost);

/// <summary>
/// Where a thumb may come round a bar and which of those ways is easy. At is a point on the unit axis. Zero and Quarter are unit
/// directions square to it. Lengths are palm lengths, angles degrees, and every weight is cost per unit.
/// </summary>
public readonly record struct ThumbRound(Vector3 At, Vector3 Axis, Vector3 Zero, Vector3 Quarter)
{
    /// <summary>First and last angle from Zero toward Quarter, and the step.</summary>
    public Vector3 Degrees { get; init; } = new(-20, 200, 6);
    /// <summary>Lowest height along the axis from At, and the step. Count is how many.</summary>
    public Vector2 Heights { get; init; }
    public int Count { get; init; } = 1;
    /// <summary>Clearance from the first and second link's centre line to the surface, and from the pad's centre.</summary>
    public Vector3 Skins { get; init; }
    /// <summary>The pad's distance from the axis. Zero follows the surface with Skins.Z.</summary>
    public float Distance { get; init; }
    /// <summary>The preferred angle and height, each with its weight.</summary>
    public Vector2 EasyAngle { get; init; }
    public Vector2 EasyHeight { get; init; }
    /// <summary>An easy bend between the links, how far either way is still easy, and the weight past that.</summary>
    public Vector3 EasyBend { get; init; }
    /// <summary>The most a bend, and a swing of the first link from rest, goes without cost, each with its weight.</summary>
    public Vector2 MostBend { get; init; }
    public Vector2 MostSwing { get; init; }
    /// <summary>The weight of the second link lying along the axis.</summary>
    public float Along { get; init; }
    /// <summary>A neighbour's centre line, how far the second link's stays from it, and the weight.</summary>
    public (Vector3 From, Vector3 To, float Apart, float Weight) Beside { get; init; }
    /// <summary>How far off the surface the tip may be, with its weight.</summary>
    public Vector2 TipOff { get; init; }
}

/// <summary>How a finger lies on a surface. Skins are clearances in palm lengths for the three links' centre lines.</summary>
public readonly record struct FingerLay(Vector3 Skins)
{
    /// <summary>Contact of the last link: where along it, its distance from the surface and the weight.</summary>
    public Vector3 Pad { get; init; }
    /// <summary>Contact of the middle link in the same form.</summary>
    public Vector3 Link { get; init; }
    /// <summary>Preferred further bend at the middle joint in degrees and the weight.</summary>
    public Vector2 Easy { get; init; }
    /// <summary>The tip stays on the positive side of this unit plane, such as an end of the thing. EndWeight is the cost per palm length behind it.</summary>
    public Plane End { get; init; }
    public float EndWeight { get; init; }
}

public static partial class HandShapes
{
    /// <summary>
    /// Find where to hold a thing by its pads. Every centre is tried with every turn of the goals. The thumb presses along
    /// <paramref name="press"/>, turned as well. Hand runs from thumb to little finger. Writes a bend per goal. No turns means
    /// the goals as given. A worker's job: a trial costs a full <see cref="Reach"/> per goal.
    /// </summary>
    public static PadHold Meet(ReadOnlySpan<FingerMeasure> hand, ReadOnlySpan<PadGoal> goals, PadGoal thumb, Vector3 press,
        ReadOnlySpan<Vector3> centres, ReadOnlySpan<Quaternion> turns, in HoldTaste taste, Span<FingerBend> bends)
    {
        if (hand.Length < 5 || goals.Length is 0 or > 5 || bends.Length < goals.Length) return default;
        PadHold best = default;
        float least = float.MaxValue;
        Span<FingerBend> trial = stackalloc FingerBend[goals.Length];
        for (int c = 0; c < centres.Length; c++)
        for (int t = 0; t < Math.Max(1, turns.Length); t++)
        {
            var centre = centres[c];
            var turn = turns.IsEmpty ? Quaternion.Identity : turns[t];
            float cost = 0;
            for (int i = 0; i < goals.Length && cost < least; i++)
            {
                (trial[i], float off) = Reach(hand[(int)goals[i].Finger], centre + Vector3.Transform(goals[i].Offset, turn));
                cost += off * goals[i].Weight;
            }
            if (!(cost < least)) continue;
            var into = Vector3.Transform(press, turn);
            var reach = ThumbTo(hand[0], centre + Vector3.Transform(thumb.Offset, turn), into);
            cost += reach.Miss * thumb.Weight + Cost(taste, hand[0], trial[0], reach, centre + Vector3.Transform(taste.StretchAt, turn), into);
            if (!(cost < least)) continue;
            least = cost;
            best = new(true, c, t, reach, cost);
            trial.CopyTo(bends);
        }
        return best;
    }

    private static float Cost(in HoldTaste taste, FingerMeasure thumb, FingerBend first, in ThumbReach reach, Vector3 held, Vector3 press)
    {
        var d = first.Degrees;
        float stretch = Vector3.Distance(held, thumb.Root) / (thumb.Lengths.X + thumb.Lengths.Y);
        float cost = taste.Stretch.Y * MathF.Abs(stretch - taste.Stretch.X) + taste.Middle.Y * MathF.Abs(d.Y - taste.Middle.X);
        if (taste.Parallel > 0)
        {
            var last = FingerBend.Way(d.Z, first.SpreadDegrees);
            var way = Unit(last + reach.Second, Vector3.UnitY);
            way = Unit(way - press * Vector3.Dot(way, press), Vector3.UnitY);
            cost += taste.Parallel * (1 - Vector3.Dot(last, way)) + taste.Parallel * (1 - Vector3.Dot(reach.Second, way));
        }
        return cost + taste.Base.Y * MathF.Abs(d.X - taste.Base.X) +
            taste.ThumbSwing.Y * MathF.Max(0, taste.ThumbSwing.X - Vector3.Dot(reach.First, thumb.Rest));
    }

    /// <summary>
    /// Lay a finger on a sphere link by link, each link's end as near the given distance from the centre as it bends.
    /// The distance is the radius with the finger's skin, in palm lengths. Ask for just the fingers that hold it.
    /// </summary>
    public static FingerBend OnSphere(FingerMeasure finger, Vector3 centre, float distance, float spreadDegrees)
    {
        var bend = Vector3.Zero;
        var from = finger.Root;
        float before = -6;
        for (int i = 0; i < 3; i++)
        {
            float best = before, least = float.MaxValue;
            for (float a = before - (i == 0 ? 8 : 2); a < before + 62; a += 1.5f)
            {
                var end = from + FingerBend.Way(a, spreadDegrees) * finger.Lengths[i];
                float off = MathF.Abs(Vector3.Distance(end, centre) - distance) + .0006f * MathF.Abs(a - before);
                if (off < least) (least, best) = (off, a);
            }
            bend[i] = before = best;
            from += FingerBend.Way(best, spreadDegrees) * finger.Lengths[i];
        }
        return new(bend, spreadDegrees);
    }

    /// <summary>
    /// The thumb's pad on the index side of a sphere, that distance from its centre in palm lengths. Ahead is how far toward
    /// the fingertips it would rather be for each unit out to the side.
    /// </summary>
    public static ThumbReach ThumbOnSphere(FingerMeasure thumb, Vector3 centre, float distance, float ahead = .45f)
    {
        ThumbReach best = default;
        float least = float.MaxValue;
        for (float lift = -.75f; lift < .3f; lift += .05f)
        for (float on = .1f; on < 1.1f; on += .1f)
        {
            var way = Vector3.Normalize(new Vector3(on, 0, 1) * MathF.Cos(lift) + Vector3.UnitY * MathF.Sin(lift));
            var reach = ThumbTo(thumb, centre + way * distance, -way);
            float cost = reach.Miss * 4 + MathF.Abs(on - ahead) * .1f;
            if (cost < least) (least, best) = (cost, reach);
        }
        return best;
    }

    // Keep repeated addition for the same samples. Even at the largest angle the step must move
    // more than half the gap to the next float. Limit the requested work even when it advances.
    private static bool CanStep(float low, float high, float step, int rows = 1)
    {
        const int trials = 1 << 16;
        if (!float.IsFinite(low) || !float.IsFinite(high) || !float.IsFinite(step) || rows is < 1 or > trials)
            return false;
        float far = MathF.Max(MathF.Abs(low), MathF.Abs(high));
        return step > (MathF.BitIncrement(far) - far) * .5f && (double)high - low < (trials / rows) * (double)step;
    }

    /// <summary>
    /// The easiest way for a thumb round a bar with neither link through its surface. Everything is in palm axes and
    /// palm lengths. The surface gives the clearance, the ranges and preferences are the caller's.
    /// </summary>
    public static ThumbReach ThumbAround<T>(FingerMeasure thumb, in ThumbRound by, in T surface) where T : struct, IPointGap, allows ref struct
    {
        ThumbReach best = default;
        float least = float.MaxValue;
        if (!CanStep(by.Degrees.X, by.Degrees.Y, by.Degrees.Z, by.Count)) return best;
        static float Between(Vector3 a, Vector3 b) => MathF.Acos(Math.Clamp(Vector3.Dot(a, b), -1, 1)) * 180 / MathF.PI;
        for (float turn = by.Degrees.X; turn <= by.Degrees.Y; turn += by.Degrees.Z)
        for (int i = 0; i < by.Count; i++)
        {
            var (sin, cos) = MathF.SinCos(turn * MathF.PI / 180);
            var way = by.Zero * cos + by.Quarter * sin;
            float height = by.Heights.X + i * by.Heights.Y;
            var centre = by.At + by.Axis * height;
            var reach = ThumbTo(thumb, centre + way * (by.Distance > 0 ? by.Distance : by.Skins.Z - surface.Gap(centre)), -way);
            var knee = thumb.Root + reach.First * thumb.Lengths.X;
            var tip = knee + reach.Second * thumb.Lengths.Y;
            float through = 0;
            for (int k = 2; k <= 6; k++)
                through += MathF.Max(0, by.Skins.X - surface.Gap(Vector3.Lerp(thumb.Root, knee, k / 6f))) +
                    MathF.Max(0, by.Skins.Y - surface.Gap(Vector3.Lerp(knee, tip, k / 6f)));
            float bent = Between(reach.First, reach.Second), swung = Between(reach.First, thumb.Rest);
            float cost = reach.Miss * 6 + through * 13 + MathF.Max(0, MathF.Abs(bent - by.EasyBend.X) - by.EasyBend.Y) * by.EasyBend.Z +
                MathF.Max(0, bent - by.MostBend.X) * by.MostBend.Y + MathF.Max(0, swung - by.MostSwing.X) * by.MostSwing.Y +
                by.Along * (1 - Vector3.Dot(reach.Second, by.Axis)) + by.EasyAngle.Y * MathF.Abs(turn - by.EasyAngle.X) +
                by.EasyHeight.Y * MathF.Abs(height - by.EasyHeight.X);
            if (by.Beside is { Weight: > 0 } near) cost += MathF.Max(0, near.Apart - Apart(knee, tip, near.From, near.To)) * near.Weight;
            if (by.TipOff.Y > 0) cost += MathF.Max(0, surface.Gap(tip) - by.TipOff.X) * by.TipOff.Y;
            if (cost < least) (least, best) = (cost, reach);
        }
        return best;
    }

    /// <summary>Lay a finger easily on a surface in palm axes, its middle and pad touching. Unlike <c>Wrap</c> it doesn't close as far as it goes.</summary>
    public static FingerBend Lay<T>(FingerMeasure finger, float spreadDegrees, in FingerLay by, in T surface) where T : struct, IPointGap, allows ref struct
    {
        float knuckle = 0, more = 30, least = float.MaxValue;
        for (int pass = 0; pass < 2; pass++)
        {
            var (a0, m0) = (knuckle, more);
            float step = pass == 0 ? 4 : 1;
            for (float a = pass == 0 ? -12 : a0 - 3; a <= (pass == 0 ? 72 : a0 + 3); a += step)
            for (float m = pass == 0 ? 12 : m0 - 3; m <= (pass == 0 ? 80 : m0 + 3); m += step)
            {
                var bend = Bend(a, m);
                Vector3 one = finger.Root, two = finger.At(bend, 1), three = finger.At(bend, 2), end = finger.At(bend, 3);
                float through = 0;
                for (int k = 1; k <= 4; k++)
                    through += MathF.Max(0, by.Skins.X - surface.Gap(Vector3.Lerp(one, two, k / 4f))) +
                        MathF.Max(0, by.Skins.Y - surface.Gap(Vector3.Lerp(two, three, k / 4f))) +
                        MathF.Max(0, by.Skins.Z - surface.Gap(Vector3.Lerp(three, end, k / 4f)));
                float cost = through * 9 + by.Pad.Z * MathF.Abs(surface.Gap(Vector3.Lerp(three, end, by.Pad.X)) - by.Pad.Y) +
                    by.Link.Z * MathF.Abs(surface.Gap(Vector3.Lerp(two, three, by.Link.X)) - by.Link.Y) + by.Easy.Y * MathF.Abs(m - by.Easy.X) +
                    MathF.Max(0, -Plane.DotCoordinate(by.End, end)) * by.EndWeight;
                if (cost < least) (least, knuckle, more) = (cost, a, m);
            }
        }
        return Bend(knuckle, more);

        FingerBend Bend(float a, float m) => new(new(a, a + m, a + m * 1.5f), spreadDegrees);
    }

    /// <summary>
    /// Open a finger step by step until its end is clear of every solid, in palm axes and palm lengths. The end is one
    /// straight part from the middle joint, <paramref name="beyond"/> first links long. Where none is clear the last step is given.
    /// </summary>
    public static FingerBend Lift(FingerMeasure finger, FingerBend bend, Vector3 stepDegrees, int steps, float beyond, ReadOnlySpan<Sweep> solids, float clearance)
    {
        var trial = bend;
        for (int i = 0; i < steps; i++)
        {
            trial = bend with { Degrees = bend.Degrees + stepDegrees * i };
            var from = finger.At(trial, 1);
            var way = FingerBend.Way(trial.Degrees.Y, bend.SpreadDegrees) * (finger.Lengths.X * beyond);
            float least = float.MaxValue;
            for (int k = 0; k <= 8; k++)
                foreach (ref readonly var solid in solids)
                    least = MathF.Min(least, GraspTube.Gap(Sweep.Ball(from + way * (k / 8f)), solid));
            if (least > clearance) break;
        }
        return trial;
    }

    /// <summary>
    /// Lay a nearly straight finger beside a flat side. It is spread until its tip is over <paramref name="level"/>, then bent
    /// at the knuckle until its last link meets <paramref name="side"/>. Both are unit planes in palm lengths, positive where the finger is to be.
    /// Shape is added to the knuckle's bend at each joint, all in degrees.
    /// </summary>
    public static FingerBend Beside(FingerMeasure finger, Vector3 shape, Plane level, float mostSpread, Plane side, float lowDegrees, float highDegrees)
    {
        if (!CanStep(0, mostSpread, .5f) || !CanStep(lowDegrees, highDegrees, .5f)) return default;
        FingerBend Bent(float a, float spread) => new(new Vector3(a) + shape, spread);
        float swung = 0, knuckle = lowDegrees;
        for (; swung < mostSpread && Plane.DotCoordinate(level, finger.At(Bent(1, swung), 3)) < 0; swung += .5f) { }
        for (; knuckle < highDegrees; knuckle += .5f)
        {
            var next = Bent(knuckle + .5f, swung);
            if (MathF.Min(Plane.DotCoordinate(side, finger.At(next, 2)), Plane.DotCoordinate(side, finger.At(next, 3))) < 0) break;
        }
        return Bent(knuckle, swung);
    }

    /// <summary>
    /// Hook a flat finger under an edge square to it. The middle link crosses <paramref name="thick"/> and the last goes up
    /// the far side where the finger is long enough for that. Edge is how far along the palm and out of it, skin the finger's own radius.
    /// </summary>
    public static FingerBend Hook(FingerMeasure finger, Vector2 edge, float thick, float skin, float baseDegrees, float spreadDegrees)
    {
        float past = finger.Root.X + finger.Lengths.X - edge.X;
        float over = finger.Lengths.Y - thick - (edge.Y - finger.Root.Y);
        return new(new(baseDegrees, MathF.Min(94, 80 + 20 * past), over > skin * .6f ? 168 : 98 + 40 * Math.Clamp(1 + over / .35f, 0, 1)), spreadDegrees);
    }

    /// <summary>Point the first link at one point and the second from there at another, in palm lengths. Miss isn't measured.</summary>
    public static ThumbReach ThumbThrough(FingerMeasure thumb, Vector3 first, Vector3 second, Vector3 press)
    {
        var way = Unit(first - thumb.Root, thumb.Rest);
        return Roll(thumb.Rest, way, Unit(second - thumb.Root - way * thumb.Lengths.X, way), press);
    }

    /// <summary>
    /// Reach the easiest of several points along a line, up to <paramref name="count"/> steps either way. Another than the
    /// point itself has to be nearer by two thousandths of a palm length.
    /// </summary>
    public static ThumbReach ThumbAlong(FingerMeasure thumb, Vector3 point, Vector3 step, int count, Vector3 press)
    {
        var best = ThumbTo(thumb, point, press);
        for (int k = -count; k <= count; k++)
            if (ThumbTo(thumb, point + step * k, press) is var next && next.Miss < best.Miss - .002f) best = next;
        return best;
    }
}
