using System.Numerics;
using Ape;
using Ape.Posing;

// Holds searched for with measured fingers. Hands of three sizes, two with last joints and one without.
static class HandHoldTests
{
    private const float Skin = .085f;

    public static void Run(Action<string, bool, string> check)
    {
        for (int i = 0; i < 3; i++)
        {
            var hand = Hand(i);
            void Check(string name, bool ok, string detail = "") => check($"hold on hand {i}: {name}", ok, detail);
            Sphere(hand, Check);
            Meets(hand, Check);
            Rim(hand, Check);
            Around(hand, Check);
            Lays(hand, Check);
            Opens(hand, Check);
        }
        AngleSteps(check);
        Surfaces(check);
    }

    private readonly struct CountGap(int[] calls) : IPointGap
    {
        public float Gap(Vector3 at)
        {
            if (++calls[0] > 100) throw new InvalidOperationException("Thumb search did not finish");
            return 0;
        }
    }

    private static void AngleSteps(Action<string, bool, string> check)
    {
        var thumb = Hand(0)[0];
        var by = new ThumbRound(default, Vector3.UnitY, Vector3.UnitX, Vector3.UnitZ) { Distance = .53f };
        int[] calls = [0];
        var surface = new CountGap(calls);
        foreach (var range in new Vector3[] { new(30, 31, 1e-7f), new(0, 1, 1e-7f), new(0, float.PositiveInfinity, 1) })
            check($"thumb: refuse an unbounded search {range}", HandShapes.ThumbAround(thumb, by with { Degrees = range }, surface) == default &&
                calls[0] == 0, "");
        check("thumb: a single angle is still tried", HandShapes.ThumbAround(thumb, by with { Degrees = new(30, 30, 1) }, surface) != default &&
            calls[0] > 0, "");
        check("finger: refuse a bend where half a degree cannot advance",
            HandShapes.Beside(Hand(0)[1], Vector3.One, default, 0, default, 1e8f, 2e8f) == default, "");
    }

    private static FingerMeasure[] Hand(int which)
    {
        bool tips = which < 2;
        float size = which switch { 0 => 1, 1 => 1.08f, _ => .88f };
        var straight = Vector3.Normalize(new Vector3(.99f, .10f, 0));
        Vector3[] roots = [new(.29f, .11f, .27f), new(.985f, -.012f, .236f), new(1, 0, 0), new(.985f, -.006f, -.232f), new(.945f, .008f, -.478f)];
        float[] first = [.76f, .52f, .57f, .53f, .42f];
        var hand = new FingerMeasure[5];
        for (int f = 0; f < 5; f++)
        {
            var way = f == 0 ? Vector3.Normalize(new Vector3(.62f, .20f, .74f)) : straight;
            float link = first[f] * size;
            hand[f] = FingerMeasure.From((HandFinger)f, roots[f], roots[f] + way * link, tips && f > 0 ? roots[f] + way * (link * 1.56f) : null);
        }
        return hand;
    }

    private static Vector3 Pad(FingerMeasure finger, FingerBend bend, float at = .72f) => Vector3.Lerp(finger.At(bend, 2), finger.At(bend, 3), at);

    // A palm on a big ball with every finger, and a small one in three fingertips and the thumb.
    private static void Sphere(FingerMeasure[] hand, Action<string, bool, string> check)
    {
        var knuckles = (hand[1].Root + hand[2].Root + hand[3].Root + hand[4].Root) / 4;
        foreach (float radius in new[] { .9f, 1.25f, 2.6f })
        {
            var centre = new Vector3(knuckles.X * .72f, knuckles.Y + .13f + radius, .02f);
            float distance = radius + Skin * .92f, off = 0, through = 0;
            for (int f = 1; f < 5; f++)
            {
                var bend = HandShapes.OnSphere(hand[f], centre, distance, 8 - 6 * f);
                var at = hand[f].Root;
                float before = -30;
                for (int link = 0; link < 3; link++)
                {
                    at += FingerBend.Way(bend.Degrees[link], bend.SpreadDegrees) * hand[f].Lengths[link];
                    through = MathF.Max(through, distance - Vector3.Distance(at, centre));
                    if (link > 0) off = MathF.Max(off, MathF.Abs(Vector3.Distance(at, centre) - distance));
                    if (bend.Degrees[link] < before - 2.1f) off = float.PositiveInfinity;
                    before = bend.Degrees[link];
                }
            }
            var thumb = HandShapes.ThumbOnSphere(hand[0], centre, radius + Skin);
            check($"every finger on a ball of {radius}", off < .05f && through < .05f, $"off {off}, through {through}");
            // (no thumb gets round the side of the biggest one. It says so)
            check("the thumb on it", (radius > 2 ? thumb.Miss > .5f : thumb.Miss < .25f) && thumb.First.Z > 0, $"{thumb.Miss}");
        }
        // Three fingertips over it and the thumb across from them. The search finds where the ball lies.
        const float small = .30f;
        float reach = small + Skin * .84f;
        Vector3 up = Vector3.Normalize(new(.75f, .55f, 0)), aside = Vector3.UnitZ;
        Vector3 Round(float degrees) { var (s, c) = MathF.SinCos(degrees * MathF.PI / 180); return (up * c + aside * s) * reach; }
        var from = -Vector3.Normalize(up * .9f - aside * .25f);
        Span<Vector3> centres = stackalloc Vector3[100];
        for (int i = 0; i < 100; i++) centres[i] = new(hand[1].Root.X - .1f + .08f * (i / 10), .30f + .08f * (i % 10), .05f);
        Span<FingerBend> bends = stackalloc FingerBend[3];
        var held = HandShapes.Meet(hand, [new(HandFinger.Index, Round(48), 3), new(HandFinger.Middle, Round(0), 3), new(HandFinger.Ring, Round(-48), 3)],
            new(HandFinger.Thumb, from * reach, 4), -from, centres, [], new() { Stretch = new(.84f, .12f) }, bends);
        float worst = held.Thumb.Miss;
        for (int f = 0; f < 3; f++) worst = MathF.Max(worst, MathF.Abs(Vector3.Distance(Pad(hand[f + 1], bends[f]), centres[held.Centre]) - reach));
        check("three fingers and the thumb on a small ball", held.Found && worst < .05f, $"{worst}");
    }

    // The search is every centre and turn tried in order, so the least cost can be found again by hand.
    private static void Meets(FingerMeasure[] hand, Action<string, bool, string> check)
    {
        Vector3[] centres = new Vector3[12];
        for (int i = 0; i < 12; i++) centres[i] = new(1.05f + .09f * (i / 4), .4f + .1f * (i % 4), .13f);
        Quaternion[] turns = [Quaternion.Identity, Quaternion.CreateFromAxisAngle(Vector3.UnitY, .3f), Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -.4f)];
        var press = Vector3.Normalize(new Vector3(.86f, -.38f, 0));
        PadGoal index = new(HandFinger.Index, press * .1f + Vector3.UnitZ * .1f, 3), middle = new(HandFinger.Middle, press * .1f - Vector3.UnitZ * .12f, 2), thumb = new(HandFinger.Thumb, press * -.1f, 4);
        var bends = new FingerBend[2];
        var found = HandShapes.Meet(hand, [index, middle], thumb, press, centres, turns, new() { Stretch = new(.84f, .12f), Middle = new(72, .0009f) }, bends);
        (float Cost, int Centre, int Turn) least = (float.MaxValue, 0, 0);
        for (int c = 0; c < centres.Length; c++)
        for (int t = 0; t < turns.Length; t++)
        {
            Vector3 On(Vector3 offset) => centres[c] + Vector3.Transform(offset, turns[t]);
            var (a, offA) = HandShapes.Reach(hand[1], On(index.Offset));
            var (_, offB) = HandShapes.Reach(hand[2], On(middle.Offset));
            var pad = HandShapes.ThumbTo(hand[0], On(thumb.Offset), Vector3.Transform(press, turns[t]));
            float cost = offA * 3 + offB * 2 + pad.Miss * 4 + .12f * MathF.Abs(Vector3.Distance(centres[c], hand[0].Root) / (hand[0].Lengths.X + hand[0].Lengths.Y) - .84f) +
                .0009f * MathF.Abs(a.Degrees.Y - 72);
            if (cost < least.Cost) least = (cost, c, t);
        }
        check("the best of all centres and turns", found.Found && (found.Centre, found.Turn) == (least.Centre, least.Turn) && MathF.Abs(found.Cost - least.Cost) < 1e-5f, $"{found.Cost} for {least.Cost}");
        check("no centres, no hold", !HandShapes.Meet(hand, [index], thumb, press, [], [], default, bends).Found && !HandShapes.Meet(hand.AsSpan(0, 3), [index], thumb, press, centres, [], default, bends).Found, "");
    }

    private static void Rim(FingerMeasure[] hand, Action<string, bool, string> check)
    {
        // (nearly straight down a thumb hangs beside a wide rim, a little off it)
        foreach (float radius in new[] { .28f, .42f })
        foreach (float tilt in new[] { 24f, 52f })
        {
            var bends = new FingerBend[4];
            var hold = HandShapes.Rim(hand, radius, .2f, tilt, Skin * .8f, .096f, bends);
            float worst = 0, inside = 0;
            for (int f = 1; f < 5; f++)
            {
                var off = Pad(hand[f], bends[f - 1]) - hold.Centre;
                float high = Vector3.Dot(off, hold.Up);
                worst = MathF.Max(worst, MathF.Abs((off - hold.Up * high).Length() - radius - Skin * .8f));
                inside = MathF.Max(inside, MathF.Abs(high));
            }
            check($"fingertips round a rim of {radius} at {tilt} degrees", hold.Found && worst < .12f && inside < .15f && hold.Thumb.Miss < (tilt > 40 ? .01f : .25f), $"off {worst}, high {inside}, thumb {hold.Thumb.Miss}");
        }
    }

    private static void Around(FingerMeasure[] hand, Action<string, bool, string> check)
    {
        foreach (float radius in new[] { .12f, .30f, .48f })
        {
            var (at, axis) = (new Vector3(.78f, .16f + radius, 0), Vector3.Normalize(new Vector3(.12f, .04f, .99f)));
            var bar = new AxialSurface(at, axis, radius, 0, 0, 0, float.NegativeInfinity, float.PositiveInfinity);
            var back = Vector3.Normalize(-Vector3.UnitX + axis * axis.X);
            float height = Vector3.Dot(hand[0].Root - at, axis);
            var by = new ThumbRound(at, axis, back, Vector3.Cross(back, axis))
            {
                Heights = new(height - .11f, .11f), Count = 6, Skins = Skin * new Vector3(.80f, .74f, .96f),
                EasyAngle = new(128, .0026f), MostBend = new(55, .02f), MostSwing = new(48, .012f)
            };
            var free = HandShapes.ThumbAround(hand[0], by, bar);
            var told = HandShapes.ThumbAround(hand[0], by with { Distance = radius + Skin * .96f }, bar);
            var knee = hand[0].Root + free.First * hand[0].Lengths.X;
            float deep = 0;
            for (int k = 2; k <= 6; k++) deep = MathF.Max(deep, Skin * .74f - bar.Gap(Vector3.Lerp(knee, knee + free.Second * hand[0].Lengths.Y, k / 6f)));
            check($"a thumb round a bar of {radius}", deep < .03f && free.Miss < .2f, $"through {deep}, miss {free.Miss}");
            check("the pad follows the surface or a given distance", Vector3.Distance(free.First, told.First) < 1e-4f && Vector3.Distance(free.Second, told.Second) < 1e-4f, "");
        }
    }

    private static void Lays(FingerMeasure[] hand, Action<string, bool, string> check)
    {
        // Wider toward one end, as a shaker is.
        Vector2[] rows = [new(-1, .33f), new(.4f, .42f), new(.7f, .36f), new(1.2f, .2f)];
        var (at, axis) = (new Vector3(.8f, .55f, 0), Vector3.Normalize(new Vector3(-.4f, .06f, .9f)));
        var shape = new ProfileSurface(at, axis, rows);
        var by = new FingerLay(new Vector3(Skin)) { Pad = new(.65f, Skin, 2.2f), Link = new(.5f, Skin * 1.05f, 1), Easy = new(38, .0045f), End = new(axis, 5), EndWeight = 200 };
        float off = 0, deep = 0;
        for (int f = 1; f < 5; f++)
        {
            var bend = HandShapes.Lay(hand[f], 7 - 4 * f, by, shape);
            off = MathF.Max(off, MathF.Abs(shape.Gap(Pad(hand[f], bend, .65f)) - Skin));
            for (int link = 0; link < 3; link++)
            for (int k = 1; k <= 4; k++)
                deep = MathF.Max(deep, Skin - shape.Gap(Vector3.Lerp(hand[f].At(bend, link), hand[f].At(bend, link + 1), k / 4f)));
        }
        check("fingers laid on a tapering bar", off < .12f && deep < .06f, $"off {off}, through {deep}");
        var free = HandShapes.Lay(hand[2], 0, by, shape);
        float edge = Vector3.Dot(hand[2].At(free, 3), axis) + .05f;
        var kept = HandShapes.Lay(hand[2], 0, by with { End = new(axis, -edge) }, shape);
        check("a tip kept from the end of a surface", Vector3.Dot(hand[2].At(kept, 3), axis) > Vector3.Dot(hand[2].At(free, 3), axis) + .03f, "");
    }

    private static void Opens(FingerMeasure[] hand, Action<string, bool, string> check)
    {
        var bend = new FingerBend(new(40, 80, 80), 0);
        var on = hand[2].At(bend, 2);
        Sweep[] rod = [new(on - Vector3.UnitZ, on + Vector3.UnitZ, .03f, .03f)];
        var open = HandShapes.Lift(hand[2], bend, new(-2.5f, -5, -5), 12, 1.22f, rod, .15f);
        var knuckle = hand[2].At(open, 1);
        var end = knuckle + FingerBend.Way(open.Degrees.Y, 0) * (hand[2].Lengths.X * 1.22f);
        float gap = float.MaxValue;
        for (int k = 0; k <= 8; k++) gap = MathF.Min(gap, GraspGap(Vector3.Lerp(knuckle, end, k / 8f), rod[0]));
        check("a finger opened clear of a rod", gap > .15f && open.Degrees.X < 40 && HandShapes.Lift(hand[2], bend, new(-2.5f, -5, -5), 12, 1.22f, [], .15f) == bend, $"{gap}");

        var level = new Plane(Vector3.UnitZ, -.35f);
        var side = new Plane(-Vector3.UnitY, .06f);
        var beside = HandShapes.Beside(hand[1], new(0, 4, 7), level, 19, side, -12, 14);
        check("a straight finger beside a flat side", Plane.DotCoordinate(level, hand[1].At(beside, 3)) > -.02f &&
            Plane.DotCoordinate(side, hand[1].At(beside, 3)) is >= -1e-4f and < .02f && beside.Degrees.Z - beside.Degrees.X == 7, $"{beside}");

        float edge = hand[4].Root.X + hand[4].Lengths.X - Skin;
        var thin = HandShapes.Hook(hand[1], new(edge, .1f), .05f, Skin, 2, 0);
        var thick = HandShapes.Hook(hand[1], new(edge, .1f), .4f, Skin, 2, 0);
        check("a hook closes round a thin edge only", thin.Degrees.Z == 168 && thick.Degrees.Z is >= 98 and < 138 && thin.Degrees.Y is > 80 and <= 94, $"{thin.Degrees} {thick.Degrees}");

        var press = Vector3.UnitX;
        var far = hand[0].Root + Vector3.Normalize(new Vector3(.6f, .5f, .2f)) * 1.3f;
        var best = HandShapes.ThumbAlong(hand[0], far, new(0, 0, .06f), 5, press);
        bool least = true;
        for (int k = -5; k <= 5; k++) least &= best.Miss <= HandShapes.ThumbTo(hand[0], far + new Vector3(0, 0, .06f * k), press).Miss + .002f;
        var through = HandShapes.ThumbThrough(hand[0], hand[0].Root + new Vector3(1, 1, 0), hand[0].Root + new Vector3(2, 1, 0), press);
        check("a thumb along a line and through two points", least && Vector3.Distance(through.First, Vector3.Normalize(new Vector3(1, 1, 0))) < 1e-5f &&
            Vector3.Distance(through.Second, Vector3.Normalize(new Vector3(2, 1, 0) - through.First * hand[0].Lengths.X)) < 1e-5f, "");
    }

    private static float GraspGap(Vector3 point, in Sweep rod)
    {
        var line = rod.B - rod.A;
        float t = Math.Clamp(Vector3.Dot(point - rod.A, line) / line.LengthSquared(), 0, 1);
        return Vector3.Distance(point, rod.A + line * t) - rod.RadiusA;
    }

    private static void Surfaces(Action<string, bool, string> check)
    {
        static bool Near(float a, float b) => MathF.Abs(a - b) < 1e-6f;
        var box = new RoundedBar(Vector3.Zero, Vector3.UnitX, Vector3.UnitY, new(.4f, .2f), .1f);
        check("rounded bar: flat side, corner, inside", Near(box.Gap(new(0, .5f, 3)), .3f) && Near(box.Gap(new(.6f, .4f, 0)), new Vector2(.3f, .3f).Length() - .1f) && Near(box.Gap(new(.1f, 0, 0)), -.2f), "");
        Vector2[] rows = [new(0, .2f), new(1, .4f)];
        var bar = new ProfileSurface(Vector3.Zero, Vector3.UnitZ, rows);
        check("profile: between rows and past either end", Near(bar.Gap(new(1, 0, .5f)), .7f) && Near(bar.Gap(new(1, 0, -4)), .8f) && Near(bar.Gap(new(1, 0, 4)), .6f) && float.IsNaN(new ProfileSurface(default, Vector3.UnitZ, []).Gap(Vector3.UnitX)), "");
    }
}
