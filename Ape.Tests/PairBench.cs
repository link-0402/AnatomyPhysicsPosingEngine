using Ape;
using Ape.Fixtures;
using System.Numerics;

// `-- pair <recording> [frame] [right|left] [front|back|beside]` and `-- pairoutfits <recording> <folder> [names]`: a hand on somebody
// else. The recorded body is both, or it stands before a body in its rest pose.
static class PairBench
{
    const float Tick = 1 / 60f;
    const float Give = .0045f; // metres an arm on its way may be deeper than a held one (ArmEase)

    /// <summary>Where the other stands, seen from the one whose hand it is: how far and which way turned.</summary>
    internal static Matrix4x4 Stand(string where, bool left) => where switch
    {
        "front" => Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .45f),
        "back" => Matrix4x4.CreateTranslation(0, 0, .45f),
        "beside" => Matrix4x4.CreateRotationY(left ? -.4f : .4f) * Matrix4x4.CreateTranslation(left ? .5f : -.5f, 0, .1f),
        _ => throw new ArgumentException("front, back or beside, not " + where)
    };

    static Matrix4x4 Root(FixtureRecord record, Vector3 origin)
    {
        var root = record.Root("in");
        return Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(root.R)) * Matrix4x4.CreateTranslation(root.T - origin);
    }

    internal static PoseInput Input(Fixture f, FixtureBody holder, BodyData data, int actor, int frame, Vector3 origin, Matrix4x4? root = null)
    {
        var record = f.Record(frame, holder.Gen)!;
        var pose = holder.Pose(record, "in", data, origin);
        return new(actor, pose.Model.ToArray(), pose.RootScale, root ?? Root(record, origin));
    }

    internal static BodyPose Posed(BodyData data, PoseInput i) => new(i.Actor, data, i.Model, i.RootScale, i.Root);

    /// <summary>Both sway and breathe, for as long as is asked: the recording there and back again.</summary>
    static PoseInput[] At(Fixture f, FixtureBody holder, BodyData data, string where, bool left, int t) => At(f, holder, data, Stand(where, left), t);

    /// <param name="sway">How much they shift about, of what is said below. 0: they only breathe.</param>
    internal static PoseInput[] At(Fixture f, FixtureBody holder, BodyData data, Matrix4x4 stand, int t, float sway = 1)
    {
        const int begin = 1;
        var origin = f.Record(begin, holder.Gen)!.Root("in").T;
        int last = f.Frames.Count - begin - 1;
        int Fold(int n) => (n %= 2 * last) <= last ? n : 2 * last - n;
        // Their own breath, not mine, and they shift about: 3 cm to and fro, 1 cm aside, 5 degrees.
        float a = t * Tick * MathF.Tau * .3f;
        var shift = Matrix4x4.CreateRotationY(sway * .09f * MathF.Sin(a * .7f)) * stand * Matrix4x4.CreateTranslation(sway * .01f * MathF.Sin(a * 1.3f), 0, sway * .03f * MathF.Sin(a));
        return [Input(f, holder, data, 0, begin + Fold(t), origin), Input(f, holder, data, 1, begin + Fold(t + last / 2), origin, shift * Root(f.Record(begin, holder.Gen)!, origin))];
    }

    /// <summary>Clicks while both move: an arm or a refusal in the end, as for bodies that stand still, and never a search without end.</summary>
    static bool Taking(Fixture f, FixtureBody holder, BodyData data, string where, bool left, int stride)
    {
        PoseInput[] Now(int t) => At(f, holder, data, where, left, t * stride);
        var first = Now(0);
        var live = new ClearanceFrame(new BodySnapshot(Posed(data, first[0]), Posed(data, first[1])));
        var s = ArmBench.Make("taking", live.Snapshot, data, left, touched: 1);
        var asks = ArmBench.Spots(s, .08f).Where(a => ArmBench.Place(s, a) != "lower leg").ToArray();
        var still = new ArmState[asks.Length];
        Parallel.For(0, asks.Length, i =>
        {
            var slide = new ArmSlide(s.Rig);
            for (int k = 0; k < 2000 && (still[i] = slide.Update(s.Frame, asks[i], s.Points, s.Own, Tick)) == ArmState.Searching; k++) { }
        });
        var anchors = asks.Select(a => s.Points.Anchor(a.Spot, a.Outward)).ToArray();
        var slides = asks.Select(_ => new ArmSlide(s.Rig)).ToArray();
        var state = new ArmState[asks.Length];
        var answered = new int[asks.Length]; // calls to its first answer
        var ever = new bool[asks.Length];
        int bad = 0, frames = 0, near = 0;
        var lost = new int[asks.Length];
        for (int t = 1; t <= 500; t++)
        {
            live.Bind(Now(t));
            s.Points.Rebind(s.Own);
            var frame = s.Frame = s.Rig.Read(s.Pose.Model, s.Pose.ModelToWorld);
            Parallel.For(0, asks.Length, i =>
            {
                if (s.Points.Where(anchors[i]) is not { } now) return;
                state[i] = slides[i].Update(frame, new(now.At, now.Facing), s.Points, s.Own, Tick * stride);
                if (answered[i] == 0 && state[i] is ArmState.Held or ArmState.Refused) answered[i] = t;
                ever[i] |= state[i] == ArmState.Held;
                if (state[i] == ArmState.Held) Interlocked.Increment(ref frames);
                if (state[i] == ArmState.Held && Vector3.Distance(slides[i].Spot, now.At) < .05f) Interlocked.Increment(ref near);
                if (state[i] == ArmState.Lost)
                {
                    lost[i]++;
                    slides[i].Release();
                }
                if (state[i] != ArmState.Held) return;
                foreach (var (sweep, press, _) in ArmBench.Limbs(s, slides[i].Solver.Pose, frame, slides[i].Solver.Soft))
                    if (ArmBench.Room(s, sweep, press) < -Give) { Interlocked.Increment(ref bad); break; }
            });
        }
        int calm = still.Count(x => x == ArmState.Held), endless = answered.Count(x => x == 0), missed = Enumerable.Range(0, asks.Length).Count(i => still[i] == ArmState.Held && !ever[i]);
        // Where an arm just reaches, they come and go with the bodies: at most once in 30 seconds that a hand is held.
        bool ok = endless == 0 && missed <= calm * .1f && bad == 0 && lost.Sum() <= frames * stride * Tick / 30;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {asks.Length} clicks while both move, {60f / stride:F0} frames a second: never answered {endless}, answered after p50 {ArmBench.Pick(answered.Where(x => x > 0).Select(x => (float)x), .5f):F0} max {answered.Max()} calls; held {ever.Count(x => x)}, standing still {calm}, of those not held {missed}; let go {lost.Count(x => x > 0)} of them, at most {lost.Max()} times, {lost.Sum()} in all; held {100f * frames / asks.Length / 500:F0} % of the time, within 5 cm {100f * near / asks.Length / 500:F0} %; frames with a limb in a body {bad}");
        return ok;
    }

    /// <summary>Held hands while both move, half of them asked to go where no arm can follow.</summary>
    static bool Moving(Fixture f, FixtureBody holder, BodyData data, string where, bool left)
    {
        int count = f.Frames.Count - 1;
        var first = At(f, holder, data, where, left, 0);
        var live = new ClearanceFrame(new BodySnapshot(Posed(data, first[0]), Posed(data, first[1])));
        var s = ArmBench.Make("moving", live.Snapshot, data, left, touched: 1);
        var spots = ArmBench.Spots(s, .06f).Where(a => ArmBench.Find(s, a).State == ArmState.Held).ToArray();
        var asks = spots.SelectMany((a, i) => new[] { a, ArmBench.Along(s, a, i, 40) is { Length: > 0 } p ? p[^1] : a }).ToArray();
        var slides = asks.Select(_ => new ArmSlide(s.Rig)).ToArray();
        Parallel.For(0, asks.Length, i =>
        {
            for (int k = 0; k < 4000 && slides[i].Solver.State != ArmState.Held; k++) slides[i].Update(s.Frame, spots[i / 2], s.Points, s.Own, Tick);
            for (int k = 0; k < 240; k++) slides[i].Update(s.Frame, asks[i], s.Points, s.Own, Tick);
        });
        var anchors = asks.Select(a => s.Points.Anchor(a.Spot, a.Outward)).ToArray();
        int edge = slides.Count(x => x.AtEdge), lost = 0, bad = 0, limbs = 0, meshed = 0, avoidable = 0, none = 0;
        float worst = 0;
        List<float> queries = [], wrists = [];
        var was = slides.Select(x => x.Solver.Pose.WristAt).ToArray();
        for (int t = 1; t < count; t++)
        {
            live.Bind(At(f, holder, data, where, left, t));
            s.Points.Rebind(s.Own);
            var frame = s.Frame = s.Rig.Read(s.Pose.Model, s.Pose.ModelToWorld);
            var truth = t % 40 == 0 ? new ArmBench.Bare(s.Pose, left ? ArmBench.LeftArm : ArmBench.RightArm, s.Touched) : null;
            Parallel.For(0, asks.Length, i =>
            {
                if (slides[i].Solver.State != ArmState.Held || s.Points.Where(anchors[i]) is not { } now) return;
                var (held, fingers) = (slides[i].Solver.Pose, slides[i].Solver.Fingers);
                var state = slides[i].Update(frame, new(now.At, now.Facing), s.Points, s.Own, Tick);
                bool deep = false;
                float past = 0;
                // Where it stood: was there an arm close by after all, or any at all?
                var stood = new ArmAsk(slides[i].Spot, slides[i].Outward);
                bool near = state != ArmState.Held && ArmBench.Beside(s, stood, held, fingers), gone = state != ArmState.Held && ArmBench.Find(s, stood).State != ArmState.Held;
                if (state == ArmState.Held)
                    foreach (var (sweep, press, _) in ArmBench.Limbs(s, slides[i].Solver.Pose, frame, slides[i].Solver.Soft))
                    {
                        deep |= ArmBench.Room(s, sweep, press) < -Give;
                        if (truth != null && i % 4 == 0) past = MathF.Min(past, truth.Gap(sweep, press, true) + press);
                    }
                lock (queries)
                {
                    queries.Add(slides[i].Queries);
                    if (state != ArmState.Held) lost++;
                    if (near) avoidable++;
                    if (gone) none++;
                    else if (!slides[i].Switched) wrists.Add(Vector3.Distance(was[i], slides[i].Solver.Pose.WristAt) * 1000);
                    was[i] = slides[i].Solver.Pose.WristAt;
                    if (deep) bad++;
                    if (truth != null && i % 4 == 0) limbs++;
                    if (past < -.002f) meshed++;
                    worst = MathF.Min(worst, past);
                }
            });
        }
        // They can step out of reach, or into the arm. Letting go is wrong with an arm close by.
        bool ok = lost <= asks.Length * .05f && avoidable <= asks.Length * .02f && bad == 0 && meshed <= limbs * .005f;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {asks.Length} hands while both move, {edge} of them at an edge: let go {lost} (an arm within a step {avoidable}, none at all there {none}), frames with a limb in a body {bad}, against the mesh {meshed} of {limbs} arms, by at most {-worst * 1000:F1} mm; " +
            $"wrist p50 {ArmBench.Pick(wrists, .5f):F1} p99 {ArmBench.Pick(wrists, .99f):F1} max {ArmBench.Pick(wrists, 1):F1} mm a frame; queries p50 {ArmBench.Pick(queries, .5f):F0} p99 {ArmBench.Pick(queries, .99f):F0} max {ArmBench.Pick(queries, 1):F0}");
        return ok;
    }

    static bool Still(ArmBench.Scene s)
    {
        Console.WriteLine($"{s.Name}, {(s.Rig.Left ? "left" : "right")} arm");
        bool ok = ArmBench.Coverage(s, .06f, true);
        ok &= SlideBench.Drags(s, 40, 40);
        ok &= SlideBench.Clicks(s, .08f);
        return ok;
    }

    public static bool Table(string folder, int frame, string side, string where)
    {
        using var f = Fixture.Load(folder);
        var (holder, data) = ArmBench.Holder(f);
        bool ok = true;
        foreach (string place in new[] { "front", "back", "beside" })
            foreach (bool left in new[] { false, true })
            {
                if (side == (left ? "right" : "left") || where.Length > 0 && where != place) continue;
                var origin = f.Record(frame, holder.Gen)!.Root("in").T;
                var me = Input(f, holder, data, 0, frame, origin);
                var them = Input(f, holder, data, 1, (frame + 100) % f.Frames.Count, origin, Stand(place, left) * me.Root);
                ok &= Still(ArmBench.Make("other " + place, new BodySnapshot(Posed(data, me), Posed(data, them)), data, left, touched: 1));
                ok &= Moving(f, holder, data, place, left);
                ok &= Taking(f, holder, data, place, left, 1);
                ok &= Taking(f, holder, data, place, left, 8);
            }
        ok &= ArmBench.Missed(side.Length + where.Length == 0);
        Console.WriteLine(ok ? "pair: all checks passed" : "pair: FAILED");
        return ok;
    }

    public static bool OutfitTable(string folder, string outfits, string only)
    {
        using var f = Fixture.Load(folder);
        var (holder, data) = ArmBench.Holder(f);
        bool ok = true, left = false;
        int nth = 0;
        var origin = f.Record(199, holder.Gen)!.Root("in").T;
        var me = Input(f, holder, data, 0, 199, origin);
        foreach (var other in ArmBench.Outfitted(outfits, only, () => left = !left))
        {
            string place = new[] { "front", "back", "beside" }[nth++ % 3];
            var body = other.Pose.Body;
            var them = new BodyPose(1, body, other.Pose.Model.ToArray(), Vector3.One, Stand(place, left) * me.Root);
            ok &= Still(ArmBench.Make($"{other.Name} {place}", new BodySnapshot(Posed(data, me), them), data, left, touched: 1));
        }
        ok &= ArmBench.Missed(only.Length == 0);
        Console.WriteLine(ok ? "pair on outfits: all checks passed" : "pair on outfits: FAILED");
        return ok;
    }
}
