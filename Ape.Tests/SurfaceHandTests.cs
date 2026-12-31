using Ape.Posing;
using System.Numerics;

// A hand on a table, a slope, a wall or a rail. The old sums are copies of what the solvers replaced and stay here to hold the look.
static class SurfaceHandTests
{
    const float Degree = MathF.PI / 180;

    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail) => check("surface hand: " + name, ok, detail);
        Edge(Check);
        Fingers(Check);
        Flat(Check);
        Slides(Check);
        Shoulder(Check);
    }

    // ---- the elbow off a support

    static float Reach(in ArmHang hang) => (hang.Upper + hang.Fore) * .9995f;

    static Vector3 OldClearEdge(in ArmHang hang, Vector3 wrist, Vector3 pole, Vector3 point, Vector3 normal, Vector3 edge,
        float extent, float previous, float seconds, bool left, bool alone, out float swing, out float want)
    {
        Vector3 shoulder = hang.Shoulder, line = wrist - hang.Shoulder;
        float upper = hang.Upper, length = upper + hang.Fore, extents = extent;
        var along = Vector3.Normalize(line);
        // The one from the pose alone was measured on the arm as it's placed, folded 156 degrees at most.
        var folded = MathF.Sqrt(upper * upper + hang.Fore * hang.Fore + 2 * upper * hang.Fore * MathF.Cos(156 * Degree));
        var reach = Math.Clamp(line.Length(), alone ? folded : MathF.Min(MathF.Abs(upper - hang.Fore) + .001f, Reach(hang)), Reach(hang));
        var angle = MathF.Acos(Math.Clamp((upper * upper + reach * reach - hang.Fore * hang.Fore) / (2 * upper * reach), -1, 1));
        Vector3 Swung(float by) => Vector3.Transform(pole, Quaternion.CreateFromAxisAngle(along, left ? by : -by));
        float Into(float by)
        {
            var bends = Swung(by);
            bends = Vector3.Normalize(bends - along * Vector3.Dot(bends, along));
            var elbow = shoulder + (along * MathF.Cos(angle) + bends * MathF.Sin(angle)) * upper;
            var depth = 0f;
            for (int i = 0; i <= 8; i++)
            {
                var p = Vector3.Lerp(elbow, shoulder + along * reach, i / 9f);
                if (Vector3.Dot(point - p, edge) > extents + .02f) continue;
                depth = MathF.Max(depth, (.038f - .012f * i / 9) * length / .4604f - Vector3.Dot(p - point, normal));
            }
            return depth;
        }
        want = 0;
        if (Into(0) is var least && least > .002f)
        {
            if (!alone && previous > 0 && Into(previous) < .002f) want = previous;
            else for (int i = 1; i <= 9; i++)
            {
                var by = i * 9 * Degree;
                var depth = Into(by);
                if (depth < least - .001f) (least, want) = (depth, by);
                if (depth < .002f) break;
            }
        }
        swing = previous + (want - previous) * (1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * 9));
        return MathF.Abs(swing) < .003f ? pole : Swung(swing);
    }

    static void Edge(Action<string, bool, string> check)
    {
        float kept = 0, fresh = 0, most = 0;
        int swung = 0, clear = 0;
        foreach (float size in new[] { .62f, 1, 1.16f })
            foreach (bool left in new[] { true, false })
                foreach (var (normal, thin) in new[] { (Vector3.UnitY, true), (Vector3.UnitY, false), (-Vector3.UnitZ, false), (Vector3.Normalize(new(0, 1, -.4f)), true) })
                {
                    float previous = 0;
                    var hang = new ArmHang(Quaternion.Identity, Quaternion.Identity, new Vector3(left ? .14f : -.14f, 1.34f, 0) * size, .2492f * size, .2112f * size);
                    for (int step = 0; step <= 240; step++)
                    {
                        // Out over it, back in and up off it, with a jump on the way.
                        float t = step / 240f, side = left ? 1 : -1;
                        var wrist = hang.Shoulder + new Vector3(side * .1f * MathF.Sin(7 * t), -.12f * MathF.Min(1, 6 * MathF.Abs(MathF.Sin(4 * t))) + .15f * MathF.Max(0, t - .7f), .02f + .41f * MathF.Abs(MathF.Sin(4 * t)) + (step is > 90 and < 120 ? .04f : 0)) * size;
                        var point = wrist - normal * (.10f * size);
                        var edge = normal.Y > .5f ? Vector3.UnitZ : default;
                        float extent = (thin ? .06f : .35f) * size;
                        var pole = Vector3.Normalize(new Vector3(side * .1f, -1, -.2f));
                        var was = OldClearEdge(hang, wrist, pole, point, normal, edge, extent, previous, 1 / 60f, left, false, out float then, out _);
                        var now = ArmPlacer.ClearEdge(hang, wrist, pole, point, normal, edge, extent, previous, 1 / 60f, out float swing, left ? MotionSide.Left : MotionSide.Right);
                        kept = MathF.Max(kept, MathF.Max(Vector3.Distance(was, now), MathF.Abs(then - swing)));
                        previous = swing;
                        OldClearEdge(hang, wrist, pole, point, normal, edge, extent, previous, 1 / 60f, left, true, out _, out float want);
                        float got = ArmPlacer.EdgeSwing(hang, wrist, pole, point, normal, edge, extent, left ? MotionSide.Left : MotionSide.Right);
                        fresh = MathF.Max(fresh, MathF.Abs(want - got));
                        most = MathF.Max(most, got);
                        if (got > 0) swung++; else clear++;
                    }
                }
        check("an elbow eased off a support is what it was", kept < 1e-5f, $"{kept:F6}");
        check("the swing from the pose alone", fresh < 1e-5f && swung > 200 && clear > 200, $"{fresh / Degree:F4} degrees apart, {swung} swung to {most / Degree:F0} degrees at most, {clear} clear");
        var bad = new ArmHang(Quaternion.Identity, Quaternion.Identity, default, 0, .2f);
        check("no swing for an arm it can't use", ArmPlacer.EdgeSwing(bad, Vector3.UnitZ, -Vector3.UnitY, default, Vector3.UnitY, default, 0) == 0 &&
            ArmPlacer.EdgeSwing(bad with { Upper = .2f }, default, -Vector3.UnitY, default, Vector3.UnitY, default, 0) == 0, "");
    }

    // ---- fingers on what's seen of a surface

    static readonly float[] Fan = [0, 6, 1.5f, -3, -8];
    static readonly FingerClosing Closing = new(new(-14, 5, 2), new(56, 82, 46), new(2.5f, 3, 4), new(16, 14, 6), new(34, 16), new(14, 7));
    const float Skin = .085f;

    static Vector3 Way(float bend, float swing)
    {
        var (s, c) = MathF.SinCos(bend * Degree);
        var (ss, cs) = MathF.SinCos(swing * Degree);
        return new(c * cs, s, c * ss);
    }

    static (Vector3 First, Vector3 Second) Thumb(float rise)
    {
        var (s, c) = MathF.SinCos(rise * Degree);
        return (new(.70f * c, s, .714f * c), new(.86f * c, s, .51f * c));
    }

    static float[] OldFingers(FingerMeasure[] hand, Vector3[] points, Vector3[] facing)
    {
        float[] bends = [10, 14, 36, 50, 15, 38, 52, 17, 42, 57, 20, 47, 64];
        var near = new List<int>();
        bool On(Vector3 at, out bool seen, float skin = Skin)
        {
            seen = false;
            var best = -1;
            var least = .20f;
            foreach (var i in near) { var d = Vector3.DistanceSquared(points[i], at); if (d < least) (least, best) = (d, i); }
            if (best < 0) return false;
            var up = Vector3.Dot(at - points[best], facing[best]);
            seen = least - up * up < .026f;
            return seen ? up < skin : least < skin * skin;
        }
        Vector3 At(int f, float a, float b, float c, int joint)
        {
            if (!hand[f].HasTip) { b += (c - b) * .42f; c = b; }
            var at = hand[f].Root;
            if (joint > 0) at += Way(a, Fan[f]) * hand[f].Lengths.X;
            if (joint > 1) at += Way(b, Fan[f]) * hand[f].Lengths.Y;
            if (joint > 2) at += Way(c, Fan[f]) * hand[f].Lengths.Z;
            return at;
        }
        for (var f = 1; f < 5; f++)
        {
            var root = hand[f].Root;
            float reach = hand[f].Lengths.X + hand[f].Lengths.Y + hand[f].Lengths.Z + .25f, swing = Fan[f];
            near.Clear();
            for (var i = 0; i < points.Length; i++)
                if (MathF.Abs(points[i].Z - root.Z - MathF.Max(0, points[i].X - root.X) * MathF.Tan(swing * Degree)) < .42f && Vector3.DistanceSquared(points[i], root) < reach * reach) near.Add(i);
            var blind = false;
            bool Touches(float a, float b, float c, int from)
            {
                for (var part = from; part < 3; part++)
                {
                    Vector3 one = At(f, a, b, c, part), two = At(f, a, b, c, part + 1);
                    for (var k = 1; k <= 3; k++) { if (On(Vector3.Lerp(one, two, k / 3f), out var seen)) return true; blind = !seen; }
                }
                return false;
            }
            float first = -14, middle, last;
            var on = false;
            for (; first < 56; first += 2.5f) { if (Touches(first, first + 5, first + 8, 0)) { on = true; break; } if (blind && first > 16) break; }
            first = MathF.Max(first - 2.5f, -14);
            bool there = false, lost = false;
            for (middle = first + 5; middle < first + 82; middle += 3) { if (Touches(first, middle, middle + (middle - first) * .4f, 1)) { there = true; break; } if (blind && middle > first + 14) { lost = true; break; } }
            middle = there ? MathF.Max(middle - 3, first + 2) : first + (lost ? 14 : 34);
            var tip = false;
            for (last = middle + 2; last < middle + 46; last += 4) { if (Touches(first, middle, last, 2)) { tip = true; break; } if (blind && last > middle + 6) { lost = true; break; } }
            last = tip ? MathF.Max(last - 4, middle) : middle + (lost ? 7 : 16);
            if (!on && !there && !tip && !lost) continue;
            (bends[f * 3 - 2], bends[f * 3 - 1], bends[f * 3]) = (first, middle, last);
        }
        near.Clear();
        for (var i = 0; i < points.Length; i++) if (Vector3.DistanceSquared(points[i], hand[0].Root) < 1.6f) near.Add(i);
        for (var rise = -24f; rise <= 34; rise += 3)
        {
            var (one, two) = Thumb(rise);
            var knee = hand[0].Root + one * hand[0].Lengths.X;
            if (!On(knee + two * hand[0].Lengths.Y * .4f, out _, .07f) && !On(knee + two * hand[0].Lengths.Y, out _, .07f)) continue;
            bends[0] = MathF.Max(rise - 3, -24);
            break;
        }
        return bends;
    }

    static float[] NewFingers(FingerMeasure[] hand, Vector3[] points, Vector3[] facing)
    {
        float[] bends = [10, 14, 36, 50, 15, 38, 52, 17, 42, 57, 20, 47, 64];
        var seen = new SeenPoints(points, facing, MathF.Sqrt(.20f), MathF.Sqrt(.026f));
        for (int f = 1; f < 5; f++)
            if (HandShapes.Close(hand[f], Fan[f], Closing, Skin, seen, out var bend))
                (bends[f * 3 - 2], bends[f * 3 - 1], bends[f * 3]) = (bend.Degrees.X, bend.Degrees.Y, bend.Degrees.Z);
        var (one, two) = Thumb(0);
        if (HandShapes.LayThumb(hand[0], one, two, new(-24, 34, 3), .07f, seen) is { } rise)
            bends[0] = rise;
        return bends;
    }

    static FingerMeasure[] Hand(float longer, bool tips) =>
    [
        new(new(.25f, .08f, .22f), new Vector3(.45f, .32f, 0) * longer, default, false),
        new(new(.98f, 0, .22f), new Vector3(.46f, .27f, .22f) * longer, default, tips),
        new(new(1, 0, .02f), new Vector3(.52f, .31f, .24f) * longer, default, tips),
        new(new(.96f, 0, -.17f), new Vector3(.48f, .28f, .23f) * longer, default, tips),
        new(new(.88f, 0, -.35f), new Vector3(.37f, .21f, .20f) * longer, default, tips),
    ];

    static void Fingers(Action<string, bool, string> check)
    {
        float far = 0;
        int alike = 0, closed = 0, all = 0;
        var kinds = new HashSet<string>();
        foreach (float longer in new[] { .85f, 1, 1.2f })
            foreach (bool tips in new[] { true, false })
                for (int shape = 0; shape < 6; shape++)
                    for (int step = 0; step < 24; step++)
                    {
                        // Flat, over an edge, up a slope, a step up, a round thing, nothing there. Each slides under the hand.
                        float move = step * .06f, high = .12f + .02f * (step % 5);
                        var random = new Random(shape * 100 + step);
                        List<Vector3> points = [], facing = [];
                        for (float x = -.4f; x < 2.4f; x += .09f)
                            for (float z = -.9f; z < .9f; z += .09f)
                            {
                                if (random.NextSingle() < .12f) continue;
                                float at = x + .02f * random.NextSingle(), edge = 1.05f + move * .6f;
                                Vector3 p = new(at, high, z), n = -Vector3.UnitY;
                                if (shape == 1 && at > edge) continue;
                                if (shape == 2) (p.Y, n) = (high + .3f * (at - .7f) * (step % 2 == 0 ? 1 : -1), Vector3.Normalize(new Vector3(.3f * (step % 2 == 0 ? 1 : -1), -1, 0)));
                                if (shape == 3 && at > edge) p.Y -= .15f;
                                if (shape == 4)
                                {
                                    float a = (at - .7f) / .9f;
                                    if (MathF.Abs(a) > 1.4f) continue;
                                    (p, n) = (new(.7f + .8f * MathF.Sin(a), high + .8f * (1 - MathF.Cos(a)), z), new(MathF.Sin(a), -MathF.Cos(a), 0));
                                }
                                if (shape == 5) p.Y = 3;
                                points.Add(p);
                                facing.Add(n);
                            }
                        var hand = Hand(longer, tips);
                        float[] was = OldFingers(hand, [.. points], [.. facing]), now = NewFingers(hand, [.. points], [.. facing]);
                        float d = Enumerable.Range(0, 13).Max(i => MathF.Abs(was[i] - now[i]));
                        far = MathF.Max(far, d);
                        all++;
                        if (d < .001f) alike++;
                        if (now[1] != 14) closed++;
                        kinds.Add(string.Join(",", now));
                    }
        check("fingers close on what's seen as they did", far < .001f && closed > all / 2 && kinds.Count > 40, $"{alike} of {all} alike, {far:F4} degrees at most, {closed} closed, {kinds.Count} shapes");
        var few = new SeenPoints([], [], .4f, .1f);
        check("nothing seen leaves the caller's own finger", !HandShapes.Close(Hand(1, true)[1], 6, Closing, Skin, few, out _) && HandShapes.LayThumb(Hand(1, true)[0], Vector3.UnitX, Vector3.UnitX, new(-24, 34, 3), .07f, few) == null, "");
        var farAway = new SeenPoints([new Vector3(3)], [Vector3.UnitY], .4f, .1f);
        check("a thumb rise must advance without contact",
            HandShapes.LayThumb(Hand(1, true)[0], Vector3.UnitX, Vector3.UnitX, new(30, 31, 1e-7f), .07f, farAway) == null, "");
        for (int link = 0; link < 3; link++)
        {
            var step = Vector3.One;
            step[link] = 1e-7f;
            var closing = Closing with { Low = new(30, 0, 0), High = new(31, 1, 1), Step = step, Feel = new(90) };
            check($"a closing step must advance at link {link}",
                !HandShapes.Close(Hand(1, true)[1], 6, closing, Skin, farAway, out var bend) && bend == default, "");
        }
    }

    // ---- an open hand laid flat

    static (float High, float Dips, float Rolls) OldFlat(List<Vector3> under)
    {
        var best = (High: .26f, Dips: .1f, Rolls: .1f);
        var least = float.MaxValue;
        for (var dips = 0; dips <= 9; dips++)
            for (var rolls = 0; rolls <= 11; rolls++)
            {
                float a = dips * Degree, b = rolls * Degree;
                var way = Vector3.Normalize(new Vector3(MathF.Sin(a), MathF.Cos(a) * MathF.Cos(b), -MathF.Sin(b)));
                float high = 0, knuckles = 0, edge = 0;
                foreach (var p in under)
                {
                    var deep = Vector3.Dot(p, way);
                    high = MathF.Max(high, deep);
                    if (p.X > .75f) knuckles = MathF.Max(knuckles, deep);
                    if (p.Z < -.12f) edge = MathF.Max(edge, deep);
                }
                var cost = high + .8f * (high - knuckles) + .5f * (high - edge) + .35f * (a + b);
                if (cost < least) (least, best) = (cost, (high - .03f, a, b));
            }
        return best with { High = Math.Clamp(best.High, .10f, .50f) };
    }

    static void Flat(Action<string, bool, string> check)
    {
        float far = 0, way = 0;
        for (int seed = 0; seed < 60; seed++)
        {
            var random = new Random(seed);
            float Some(float low, float high) => low + (high - low) * random.NextSingle();
            List<Vector3> under = [];
            for (int i = 0; i < 40; i++)
                under.Add(new(Some(-.05f, 1.05f), Some(.02f, .30f), Some(-.4f, .35f)));
            var was = OldFlat(under);
            var now = FlatHand.On(under.ToArray(), .03f);
            far = MathF.Max(far, MathF.Max(MathF.Abs(was.High - now.Height), MathF.Max(MathF.Abs(was.Dips - now.Dip), MathF.Abs(was.Rolls - now.Roll))));

            var spot = new Vector3(Some(-.5f, .5f), Some(.6f, 1.4f), Some(.2f, .7f));
            var outward = Vector3.Normalize(new Vector3(Some(-1, 1), Some(-1, 1), Some(-1, 1)));
            var fingers = seed % 9 == 0 ? outward : Vector3.Normalize(new Vector3(Some(-1, 1), Some(-1, 1), Some(-1, 1)));
            float knuckles = Some(.06f, .11f);
            var n = -outward;
            var f = fingers - n * Vector3.Dot(fingers, n);
            f = f.LengthSquared() > 1e-10f ? Vector3.Normalize(f) : Vector3.Normalize(Vector3.Cross(n, Vector3.UnitX));
            var thumb = Vector3.Cross(n, f);
            var (oldWay, side) = (f * MathF.Cos(was.Dips) + n * MathF.Sin(was.Dips), thumb * MathF.Cos(was.Rolls) - n * MathF.Sin(was.Rolls));
            var (wrist, along, palm) = now.At(spot, outward, fingers, knuckles, .72f);
            way = MathF.Max(way, MathF.Max(Vector3.Distance(wrist, spot - (f * .72f + n * was.High) * knuckles),
                MathF.Max(Vector3.Distance(along, oldWay), Vector3.Distance(palm, Vector3.Normalize(Vector3.Cross(oldWay, side))))));
        }
        check("an open hand lies as it did", far < 1e-6f && way < 1e-5f, $"{far:F7}, {way:F7}");
    }

    // ---- a hand slid into reach

    static void Slides(Action<string, bool, string> check)
    {
        float straight = 0, there = 0, share = 0, kept = 0;
        bool nearer = true;
        var random = new Random(4);
        float Some(float most) => most * (2 * random.NextSingle() - 1);
        for (int i = 0; i < 4000; i++)
        {
            float arm = .28f + .2f * random.NextSingle(), reach = .92f * arm;
            Vector3 from = new(Some(.8f), Some(.4f), Some(.8f)), way = Vector3.Normalize(new Vector3(Some(1), 0, Some(1)));
            // Along the way to its nearest point, and back off it by what the arm has left.
            float back = -Vector3.Dot(from, way);
            float was = from.Length() <= reach ? 0 : MathF.Max(0, back - MathF.Sqrt(MathF.Max(0, reach * reach - from.LengthSquared() + back * back)));
            float now = ArmPlacer.SlideIntoReach(from, way, reach);
            straight = MathF.Max(straight, MathF.Abs(was - now));
            nearer &= (from + way * now).Length() <= from.Length() + 1e-5f;
            if (now > 0 && from.LengthSquared() - back * back < reach * reach)
                there = MathF.Max(there, MathF.Abs((from + way * now).Length() - reach));

            // On the way home from a place in reach, once in tenths of the way.
            var to = from + way * .3f;
            if (from.Length() < .9f * reach && to.Length() > reach)
            {
                float tenths = 1;
                while (tenths > .05f && (from + way * .3f * tenths).Length() > reach) tenths -= .1f;
                float got = 1 - ArmPlacer.SlideIntoReach(to, -way, reach) / .3f;
                nearer &= got >= tenths - 1e-4f && (from + way * .3f * got).Length() < reach + 1e-4f;
                share = MathF.Max(share, got - tenths);
            }

            // Kept on a plane or a bar.
            bool bar = i % 2 == 0;
            var axis = Vector3.Normalize(new Vector3(Some(1), Some(1), Some(1)));
            float most = .97f * arm;
            var old = from;
            if (old.Length() > most)
            {
                var off = Vector3.Dot(old, axis);
                var across = old - axis * off;
                var short_ = old * (most / old.Length());
                var stays = bar ? across.Length() : MathF.Abs(off);
                if (stays < most)
                {
                    var rest = MathF.Sqrt(most * most - stays * stays);
                    var along = bar ? across + axis * (MathF.Sign(off) * rest) : axis * off + across * (rest / MathF.Max(across.Length(), 1e-4f));
                    float t = Math.Clamp((most - stays) / (.22f * most), 0, 1);
                    short_ = Vector3.Lerp(short_, along, t * t * (3 - 2 * t));
                }
                old = short_;
            }
            kept = MathF.Max(kept, Vector3.Distance(old, ArmPlacer.KeepInReach(from, axis, bar, most, .22f)));
        }
        check("a hand slides as far as it did", straight < 1e-4f && there < 1e-3f && nearer, $"{straight * 1000:F4} mm, {there * 1000:F4} mm off the reach");
        check("back to where the arm still gets, no longer by tenths of the way", share is > .05f and < .1001f, $"up to {share:F3} of the way further");
        check("a wrist kept on its plane or bar", kept < 1e-5f, $"{kept * 1000:F4} mm");
    }

    // ---- a shoulder after its body's bent

    static void Shoulder(Action<string, bool, string> check)
    {
        var rig = ReachRig.Prepare(PosingTests.Read.Value.Idle.Rig);
        var random = new Random(2);
        float Some(float most) => most * (2 * random.NextSingle() - 1);
        float far = 0, turned = 0;
        bool found = true;
        Span<Quaternion> back = stackalloc Quaternion[3];
        foreach (float size in new[] { .62f, 1, 1.16f })
        {
            var model = rig.Rest.ToArray();
            for (int i = 0; i < model.Length; i++)
                model[i] = model[i] with { Position = (model[i].Position + new Vector3(Some(.01f), Some(.01f), Some(.01f))) * size };
            var frame = new ReachFrame(rig, model, MotionTransform.Identity, size);
            for (int step = 0; step < 60; step++)
                foreach (bool left in new[] { true, false })
                {
                    Quaternion Turn() => Quaternion.CreateFromYawPitchRoll(Some(.4f), Some(.6f), Some(.3f));
                    Quaternion body = Turn();
                    for (int i = 0; i < 3; i++) back[i] = Turn();
                    var by = new Vector3(Some(.2f), Some(.3f), Some(.2f)) * size;
                    Vector3 hips = model[rig.Body].Position, waist = model[rig.Back[0]].Position, chest = model[rig.Back[1]].Position, top = model[rig.Back[2]].Position,
                        shoulder = model[left ? rig.LeftShoulder : rig.RightShoulder].Position;
                    var turn = body;
                    var at = hips + by + Vector3.Transform(waist - hips, turn);
                    turn = back[0] * turn;
                    at += Vector3.Transform(chest - waist, turn);
                    turn = back[1] * turn;
                    at += Vector3.Transform(top - chest, turn);
                    turn = Quaternion.Normalize(back[2] * turn);
                    at += Vector3.Transform(shoulder - top, turn);
                    found &= BodyReach.ShoulderAfter(frame, by, body, back, left ? MotionSide.Left : MotionSide.Right, out var got, out var now);
                    far = MathF.Max(far, Vector3.Distance(at, got));
                    turned = MathF.Max(turned, MathF.Min((now - turn).Length(), (now + turn).Length()));
                }
        }
        check("a shoulder goes with its body as it did", found && far < 1e-5f && turned < 1e-5f, $"{far * 1000:F4} mm, {turned:F6}");
        check("no shoulder for a frame without a body", !BodyReach.ShoulderAfter(default, default, Quaternion.Identity, [], MotionSide.Left, out _, out _), "");
    }
}
