using Ape;
using Ape.Fixtures;
using System.Diagnostics;
using System.Numerics;

// `-- armcost <recording>`: what the arm keeps per body and per pair, how long that takes to make, and what a frame costs with a
// hand on somebody else: both bodies posed, then the hand held, and with none on them.
static class ArmCostBench
{
    static object? made;

    static (float Megabytes, float Ms) Making(Func<object> make)
    {
        // The first round fills what is shared and compiles; the second is measured.
        made = make();
        made = null;
        KeptLayouts.Clear();
        long before = GC.GetTotalMemory(true);
        var clock = Stopwatch.StartNew();
        made = make();
        float ms = (float)clock.Elapsed.TotalMilliseconds;
        long after = GC.GetTotalMemory(true);
        GC.KeepAlive(made);
        return ((after - before) / 1048576f, ms);
    }

    public static bool Table(string folder)
    {
        using var f = Fixture.Load(folder);
        var (holder, data) = ArmBench.Holder(f);
        BodyData Copy() => new(data.Bones.ToArray(), data.Positions.ToArray(), [.. Enumerable.Range(0, data.Positions.Length).Select(v => data.Weights(v).ToArray())], data.Pieces.ToArray(),
            [.. Enumerable.Range(0, data.Pieces.Length).Select(p => data.Faces(p).ToArray())], data.BoneRegions.ToArray());
        var stand = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .55f);
        PoseInput[] At(int t) => PairBench.At(f, holder, data, stand, t);
        var first = At(0);
        BodySnapshot Pair(BodyData mine, BodyData theirs) => new(PairBench.Posed(mine, first[0]), PairBench.Posed(theirs, first[1]));
        Console.WriteLine($"{data.Positions.Length} corners, {Enumerable.Range(0, data.Pieces.Length).Sum(p => data.Faces(p).Length)} triangles, {data.Bones.Length} bones");
        void Say(string what, (float Megabytes, float Ms) cost) => Console.WriteLine($"  {what}: {cost.Megabytes:F2} MB, made in {cost.Ms:F0} ms");
        Say("a body, joined, with both arms' measures", Making(() =>
        {
            var body = Copy().Joined();
            return (body, new ArmRig(body, true), new ArmRig(body, false));
        }));
        // What a body gets on its first use in a surface, kept with it.
        Say("the same and its points", Making(() =>
        {
            var body = Copy().Joined();
            _ = new PointSurface(new BodySnapshot(PairBench.Posed(body, first[0])));
            return (body, new ArmRig(body, true), new ArmRig(body, false));
        }));
        ArmRig[] rigs = [new(data, true), new(data, false)];
        Say("a pair: poses and surface", Making(() =>
        {
            var frame = new ClearanceFrame(Pair(data, data));
            return (frame, new PointSurface(frame.Snapshot));
        }));
        Say("a pair's lean", Making(() => new ArmLean(Pair(data, data), rigs)));
        Say("a hand: solver, slide, way there and over", Making(() => (new ArmSlide(rigs[0]), new ArmWay(rigs[0]), new ArmWay(rigs[0]))));

        // Alone, and the two of them.
        Part[] own = [new(0, 0, BodyData.RightArm), new(0, 0, BodyData.LeftArm)];
        foreach (bool two in new[] { false, true })
        {
            var frame = new ClearanceFrame(two ? Pair(data, data) : new BodySnapshot(PairBench.Posed(data, first[0])));
            var points = new PointSurface(frame.Snapshot);
            List<float> pose = [], hold = [], drag = [], asked = [];
            var poses = Enumerable.Range(0, 60).Select(t => two ? At(t) : [At(t)[0]]).ToArray();
            for (int round = 0; round < 5; round++)
                foreach (var now in poses)
                {
                    var clock = Stopwatch.StartNew();
                    frame.Bind(now);
                    points.Rebind(own);
                    if (round > 0) pose.Add((float)clock.Elapsed.TotalMilliseconds);
                }
            frame.Bind(poses[0]);
            points.Rebind(own);
            var s = ArmBench.Make("cost", two ? Pair(data, data) : new BodySnapshot(PairBench.Posed(data, first[0])), data, false, two ? 1 : 0);
            foreach (var ask in ArmBench.Spots(s, .12f))
            {
                var slide = new ArmSlide(s.Rig);
                ArmState state;
                do state = slide.Update(s.Frame, ask, points, own, 1 / 60f);
                while (state == ArmState.Searching);
                if (state != ArmState.Held) continue;
                // Held while both breathe, the spot carried along; then dragged 5 mm a frame.
                var anchor = points.Anchor(ask.Spot, ask.Outward);
                for (int t = 0; t < 120; t++)
                {
                    var now = poses[t % 120 < 60 ? t % 60 : 59 - t % 60];
                    frame.Bind(now);
                    points.Rebind(own);
                    if (points.Where(anchor) is not { } spot) break;
                    var arm = s.Rig.Read(now[0].Model, frame.Snapshot.Bodies[0].ModelToWorld);
                    bool dragged = t >= 60;
                    if (dragged)
                    {
                        // Along the skin, as the mouse goes.
                        var way = Vector3.Normalize(Vector3.Cross(spot.Facing, Vector3.UnitY + spot.Facing * .01f));
                        anchor = points.Anchor(spot.At + way * .005f, spot.Facing);
                        if (points.Where(anchor) is not { } next) break;
                        spot = next;
                    }
                    var clock = Stopwatch.StartNew();
                    state = slide.Update(arm, new(spot.At, spot.Facing), points, own, 1 / 60f);
                    if (state != ArmState.Held) break;
                    if (t <= 20) continue;
                    (dragged ? drag : hold).Add((float)clock.Elapsed.TotalMilliseconds);
                    if (dragged) asked.Add(slide.Queries);
                }
                frame.Bind(poses[0]);
                points.Rebind(own);
            }
            string Times(List<float> of) => $"p50 {ArmBench.Pick(of, .5f):F2} p99 {ArmBench.Pick(of, .99f):F2} max {ArmBench.Pick(of, 1):F2} ms ({of.Count})";
            Console.WriteLine($"  {(two ? "both bodies" : "one body")}: posed {Times(pose)}; a hand held {Times(hold)}; dragged {Times(drag)}, {ArmBench.Pick(asked, .5f):F0} queries, p99 {ArmBench.Pick(asked, .99f):F0}");
        }
        Told(f, holder, data, stand, Say);
        return true;
    }

    // An arm that was told, on the real body: what its rig without a mesh takes, a frame of it, and how far its bones are off.
    static void Told(Fixture f, FixtureBody holder, BodyData data, Matrix4x4 stand, Action<string, (float, float)> say)
    {
        say("somebody whose arms are told: bones, both arms and their ways", Making(() =>
        {
            var body = new BodyData(data.Bones.ToArray(), [], [], [], []);
            ArmRig[] arms = [new(body, true), new(body, false)];
            return (arms, new ArmWay(arms[0]), new ArmWay(arms[1]));
        }));
        foreach (bool left in new[] { true, false })
        {
            var now = PairBench.At(f, holder, data, stand, 0);
            var s = ArmBench.Make("told", new(PairBench.Posed(data, now[0]), PairBench.Posed(data, now[1])), data, left, 1);
            var bare = new ArmRig(new BodyData(data.Bones.ToArray(), [], [], [], []), left);
            List<float> arm = [], fingers = [], time = [], ways = [];
            var (meant, made, way) = (new Matrix4x4[data.Bones.Length], new Matrix4x4[data.Bones.Length], new ArmWay(bare));
            var place = PairBench.Posed(data, now[0]).ModelToWorld;
            foreach (var ask in ArmBench.Spots(s, .08f))
            {
                var solver = new ArmSolver(s.Rig);
                ArmState state;
                do state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
                while (state == ArmState.Searching);
                if (state != ArmState.Held) continue;
                var told = solver.Pose.Tell(s.Frame);
                now[0].Model.CopyTo(meant, 0);
                solver.Pose.Write(s.Rig, s.Frame, meant, place);
                for (int round = 0; round < 3; round++)
                {
                    now[0].Model.CopyTo(made, 0);
                    var clock = Stopwatch.StartNew();
                    var frame = bare.Read(made, place);
                    var pose = bare.Build(frame, told, out _);
                    pose.Write(bare, frame, made, place);
                    if (round > 0) time.Add((float)clock.Elapsed.TotalMilliseconds);
                    way.Release();
                    clock.Restart();
                    while (!way.Find(frame, now[0].Model, place, pose)) { }
                    if (round > 0) ways.Add((float)clock.Elapsed.TotalMilliseconds);
                }
                for (int b = 0; b < made.Length; b++)
                {
                    float off = Vector3.Distance(made[b].Translation, meant[b].Translation) * 1000;
                    (Array.IndexOf(s.Rig.FingerBones, s.Rig.Carrier[b]) >= 0 ? fingers : arm).Add(off);
                }
            }
            Console.WriteLine($"  told, {(left ? "left" : "right")}: arm bones off by {ArmBench.Pick(arm, 1):F3} mm at most, fingers p99 {ArmBench.Pick(fingers, .99f):F1} max {ArmBench.Pick(fingers, 1):F1} mm; " +
                $"a frame p50 {ArmBench.Pick(time, .5f):F3} p99 {ArmBench.Pick(time, .99f):F3} ms, finding a way p50 {ArmBench.Pick(ways, .5f):F2} max {ArmBench.Pick(ways, 1):F2} ms ({time.Count / 2} arms)");
        }
    }
}
