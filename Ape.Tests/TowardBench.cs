using Ape;
using Ape.Fixtures;
using System.Numerics;

// `-- toward <recording> [cm]`: the skin of somebody who stands before the one whose hand it is, as far off as a click may be. How many
// spots the fingertips of an arm that reaches out get to, upright and with the trunk leaned, and where neither body is in its way.
static class TowardBench
{
    const float ClickMost = 1.45f, ClickMore = .06f; // of the arm's length, and metres: what Slappy lets a click go to

    public static void Table(string folder, string only)
    {
        using var f = Fixture.Load(folder);
        var (holder, data) = ArmBench.Holder(f);
        foreach (int cm in only.Length > 0 ? [int.Parse(only)] : new[] { 45, 65, 80, 95 })
            foreach (bool left in new[] { false, true }) One(f, holder, data, cm, left);
    }

    /// <summary>The same on one's own skin: what the palm doesn't get to, and the fingertips do.</summary>
    public static void Own(string folder)
    {
        using var f = Fixture.Load(folder);
        foreach (int at in new[] { 1, f.Frames.Count / 2 })
            foreach (bool left in new[] { false, true })
            {
                var s = ArmBench.Recorded(f, at, left);
                var asks = ArmBench.Spots(s, .05f).Where(a => ArmBench.Place(s, a) != "lower leg").ToArray();
                var got = new (float Palm, float Tips, string Place)[asks.Length];
                Parallel.For(0, asks.Length, i =>
                {
                    var slide = new ArmSlide(s.Rig) { Reach = .6f };
                    ArmState state;
                    do state = slide.Update(s.Frame, asks[i], s.Points, s.Own, 1 / 60f); while (state == ArmState.Searching);
                    slide.Settle(s.Frame, asks[i], s.Points, s.Own, 1, 3000);
                    float palm = state == ArmState.Held ? Vector3.Distance(slide.Spot, asks[i].Spot) : float.PositiveInfinity;
                    float tips = s.Rig.Toward(s.Frame, asks[i], s.Points, s.Own, .05f, out float off) != null ? off : float.PositiveInfinity;
                    got[i] = (palm, tips, ArmBench.Place(s, asks[i]));
                });
                var far = got.Where(g => g.Palm > .05f).ToArray();
                Console.WriteLine($"own skin, frame {at}, {(left ? "left" : "right")} arm: {asks.Length} spots, the palm within 1 cm {got.Count(g => g.Palm < .01f)}, within 5 cm {got.Count(g => g.Palm <= .05f)}; of the other {far.Length} the fingertips within 5 cm {far.Count(g => g.Tips <= .05f)}, within 2.5 {far.Count(g => g.Tips <= .025f)}");
                // The legs stay where they are when the trunk goes: what a lean gains there.
                var (holder, data) = ArmBench.Holder(f);
                var origin = f.Record(at, holder.Gen)!.Root("in").T;
                var me = PairBench.Input(f, holder, data, 0, at, origin);
                var lean = new ArmLean(new BodySnapshot(PairBench.Posed(data, me)), s.Rig);
                var legs = Enumerable.Range(0, asks.Length).Where(i => got[i].Palm > .05f && (got[i].Place.StartsWith("thigh") || got[i].Place.StartsWith("hip"))).ToArray();
                int palms = 0, tipped = 0;
                var ms = new List<float>();
                var sizes = new List<float>();
                var left_ = new List<string>();
                foreach (int i in legs)
                {
                    var clock = System.Diagnostics.Stopwatch.StartNew();
                    var by = lean.Find([me], [new(0, asks[i])]);
                    if (by is { } to) { palms++; sizes.Add(to.Size); }
                    else if (lean.Toward([me], new(0, asks[i])) is { Short: <= .05f }) tipped++;
                    else left_.Add($"{got[i].Place} {got[i].Palm * 100:F0}");
                    ms.Add((float)clock.Elapsed.TotalMilliseconds);
                }
                Console.WriteLine($"       with a lean, of {legs.Length} on the hips and thighs: the palm {palms} (degrees p50 {ArmBench.Pick(sizes, .5f):F0} p90 {ArmBench.Pick(sizes, .9f):F0}), the fingertips {tipped} more; ms p50 {ArmBench.Pick(ms, .5f):F0} p90 {ArmBench.Pick(ms, .9f):F0} max {ArmBench.Pick(ms, 1):F0}; left: {string.Join(", ", left_)}");
                if (Environment.GetEnvironmentVariable("PLACES") != null) foreach (var g in far.GroupBy(g => g.Place).OrderByDescending(g => g.Count())) Console.WriteLine($"       {g.Key}: {string.Join("  ", g.OrderBy(b => b.Tips).Select(b => $"{(float.IsFinite(b.Tips) ? $"{b.Tips * 100:F0}" : "-")}/{b.Palm * 100:F0}"))}");
            }
    }

    /// <summary>The spots so far apart on the front of the other's body that a click takes.</summary>
    internal static ArmAsk[] Clicks(ArmBench.Scene s, float apart)
    {
        float length = s.Frame.Upper + s.Frame.Fore;
        var shoulder = s.Frame.ToWorld(ArmPose.Shoulder(s.Rig, s.Frame, new(s.Rig.Out * .2f, -length, .1f)));
        return [.. ArmBench.Spots(s, apart).Where(a => Vector3.Distance(a.Spot + a.Outward * .03f, shoulder) <= length * ClickMost + ClickMore && !ArmBench.Place(s, a).Contains("back"))];
    }

    static void One(Fixture f, FixtureBody holder, BodyData data, int cm, bool left)
    {
        float round = float.Parse(Environment.GetEnvironmentVariable("ROUND") ?? "0"); // degrees they stand round to the left
        var stand = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, cm / 100f) * Matrix4x4.CreateRotationY(round * ArmRig.Degree);
        var first = PairBench.At(f, holder, data, stand, 0);
        BodySnapshot Snap() => new(PairBench.Posed(data, first[0]), PairBench.Posed(data, first[1]));
        var s = ArmBench.Make($"toward {cm} cm", Snap(), data, left, touched: 1, reach: 1);
        var upright = s.Frame;
        var asks = Clicks(s, .05f);
        var lean = new ArmLean(Snap(), s.Rig);
        int none = 0, there = 0, near = 0, free = 0, leant = 0, held = 0;
        float worst = 0;
        var shorts = new List<float>();
        var after = new List<float>();
        var both = new List<(float Tips, float Palm, string Place)>();
        var ms = new List<float>();
        List<float> found = [], missed = [];
        foreach (var ask in asks)
        {
            var arm = s.Rig.Toward(upright, ask, default, out float by);
            if (!arm.Reaches) none++;
            else
            {
                shorts.Add(by * 1000);
                worst = MathF.Max(worst, ArmLimits.Take(arm.Angles).Most);
                if (by < .01f) there++;
                else if (by < .05f) near++;
                if (s.Rig.Free(upright, arm, s.Points, s.Own)) free++;
            }
            var clock = System.Diagnostics.Stopwatch.StartNew();
            bool palms = lean.Find(first, [new(0, ask)]) != null;
            (palms ? found : missed).Add((float)clock.Elapsed.TotalMilliseconds);
            if (palms)
            {
                held++;
                continue;
            }
            // What there was before: the nearest skin a palm gets to, upright.
            var slide = new ArmSlide(s.Rig) { Reach = .6f };
            ArmState state;
            do state = slide.Update(upright, ask, s.Points, s.Own, 1 / 60f); while (state == ArmState.Searching);
            float palm = state == ArmState.Held ? Vector3.Distance(slide.Spot, ask.Spot) : float.PositiveInfinity;
            clock.Restart();
            int leantBefore = after.Count;
            if (lean.Toward(first, new(0, ask)) is { } to)
            {
                leant++;
                after.Add(to.Short * 1000);
            }
            ms.Add((float)clock.Elapsed.TotalMilliseconds);
            both.Add((after.Count > leantBefore ? after[^1] / 1000 : float.PositiveInfinity, palm, ArmBench.Place(s, ask)));
        }
        Console.WriteLine($"{cm} cm, {(left ? "left" : "right")} arm: {asks.Length} spots a click takes. Upright: no arm {none}, fingertips there {there}, within 5 cm {near}, off mm p50 {ArmBench.Pick(shorts, .5f):F0} p90 {ArmBench.Pick(shorts, .9f):F0} "
            + $"max {ArmBench.Pick(shorts, 1):F0}, out of both bodies {free}, joints {worst:F2}. With a lean: palm held {held}; of the other {asks.Length - held} reached out for {leant}, off mm p50 {ArmBench.Pick(after, .5f):F0} p90 {ArmBench.Pick(after, .9f):F0} max {ArmBench.Pick(after, 1):F0}"
            + $". Looked for in ms, p50/p90/max: a lean {Of(found)}, none {Of(missed)}, and reaching out {Of(ms)}");
        static string Of(List<float> v) => $"{ArmBench.Pick(v, .5f):F0}/{ArmBench.Pick(v, .9f):F0}/{ArmBench.Pick(v, 1):F0}";
        // How much further than the spot the arm goes when that is taken on by a millimetre, or the skin there turned by a degree.
        var moved = new List<(float By, string What)>();
        foreach (var ask in asks)
            foreach (var how in new ArmReach[] { default, new(40, .02f), new(-40, 0) })
            {
                var arm = s.Rig.Toward(upright, ask, how, out _);
                if (!arm.Reaches) continue;
                for (int k = 0; k < 6; k++)
                {
                    var axis = (k % 3) switch { 0 => Vector3.UnitX, 1 => Vector3.UnitY, _ => Vector3.UnitZ };
                    var other = k < 3 ? ask with { Spot = ask.Spot + axis * .001f } : ask with { Outward = Vector3.Transform(ask.Outward, Quaternion.CreateFromAxisAngle(axis, ArmRig.Degree)) };
                    var then = s.Rig.Toward(upright, other, how, out _);
                    if (!then.Reaches) moved.Add((1, "lost"));
                    else moved.Add((MathF.Max(Vector3.Distance(arm.ElbowAt, then.ElbowAt), Vector3.Distance(arm.WristAt, then.WristAt)) * 1000,
                        $"{(k < 3 ? "spot" : "skin")} {ArmBench.Place(s, ask)} roll {how.Roll} hand {2 * MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(arm.Hand, then.Hand)))) / ArmRig.Degree:F1} deg, swing {arm.Setting.Swing:F0} -> {then.Setting.Swing:F0}, height {arm.Angles.Height:F0} bend {arm.Angles.Bend:F0}"));
                }
            }
        int swung = 0, tried = 0;
        var swings = new List<float>();
        foreach (var ask in asks)
            if (s.Rig.Toward(upright, ask, default, out _) is { Reaches: true } arm && ++tried > 0 && arm.Setting.Swing != 0) { swung++; swings.Add(MathF.Abs(arm.Setting.Swing)); }
        Console.WriteLine($"       elbow swung for {swung} of {tried}: {string.Join(' ', swings.Order().Select(w => $"{w:F0}"))}");
        Console.WriteLine($"       a millimetre or a degree on: elbow or wrist mm p50 {ArmBench.Pick([.. moved.Select(m => m.By)], .5f):F1} p90 {ArmBench.Pick([.. moved.Select(m => m.By)], .9f):F1} p99 {ArmBench.Pick([.. moved.Select(m => m.By)], .99f):F1}, lost {moved.Count(m => m.What == "lost")} of {moved.Count}; the most: {string.Join("; ", moved.OrderByDescending(m => m.By).Take(6).Select(m => $"{m.By:F1} {m.What}"))}");
        Console.WriteLine($"       cm off with the fingertips / the palm elsewhere: {string.Join("  ", both.OrderBy(b => b.Tips).Select(b => $"{b.Tips * 100:F0}/{b.Palm * 100:F0} {b.Place}"))}");
        if (Environment.GetEnvironmentVariable("PLACES") != null) foreach (var g in asks.GroupBy(a => ArmBench.Place(s, a)).OrderBy(g => g.Key))
            Console.WriteLine($"       {g.Key}: {g.Count()}, upright no arm {g.Count(a => !s.Rig.Toward(upright, a, default, out _).Reaches)}, off mm {string.Join(' ', g.Select(a => s.Rig.Toward(upright, a, default, out float by).Reaches ? $"{by * 1000:F0}" : "-"))}");
    }
}
