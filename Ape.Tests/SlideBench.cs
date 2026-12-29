using Ape;
using Ape.Fixtures;
using System.Numerics;

// `-- slide <recording> [frame] [right|left]` and `-- slideoutfits <folder> [names]`: a hand dragged over the body, past where arms
// can follow and back, and a held one on a body that moves.
static class SlideBench
{
    const float Tick = 1 / 60f;

    /// <summary>The skin of the points against the mesh's own, smoothed alike.</summary>
    static bool Skin(ArmBench.Scene s)
    {
        List<float> off = [], turned = [], over = [];
        int none = 0;
        foreach (var spot in ArmBench.Spots(s, .03f))
        {
            if (s.Points.Skin(spot.Spot, spot.Outward, .008f) is not { } near || s.Points.Skin(spot.Spot, spot.Outward, .02f) is not { } wide)
            {
                none++;
                continue;
            }
            off.Add(MathF.Abs(Vector3.Dot(near.At - spot.Spot, near.Facing)) * 1000);
            over.Add(Vector3.Dot(near.At - spot.Spot, near.Facing) * 1000);
            turned.Add(MathF.Acos(Math.Clamp(Vector3.Dot(wide.Facing, spot.Outward), -1, 1)) / ArmRig.Degree);
        }
        // The mesh's average counts every vertex alike, however close they lie, the points' every bit of skin: they need not agree to a hair.
        bool ok = ArmBench.Pick(off, .95f) < 5 && ArmBench.Pick(turned, .5f) < 10 && none <= off.Count * .02f;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} skin of the points at {off.Count} spots: off the mesh's by p50 {ArmBench.Pick(off, .5f):F1} p95 {ArmBench.Pick(off, .95f):F1} max {ArmBench.Pick(off, 1):F1} mm (over it p10 {ArmBench.Pick(over, .1f):F1} p50 {ArmBench.Pick(over, .5f):F1} p90 {ArmBench.Pick(over, .9f):F1}), " +
            $"facing by p50 {ArmBench.Pick(turned, .5f):F0} p95 {ArmBench.Pick(turned, .95f):F0} max {ArmBench.Pick(turned, 1):F0} degrees; none at {none}");
        return ok;
    }

    struct Line
    {
        public int Frames, Lost, Bad, Zigzag, Restless, Over;
        public float Elbow, Wrist, End, EndBefore, Back, Rest, LiftBefore, LiftEnd, LiftFresh, LiftBack;
        public string Worst;
    }

    /// <summary>Turns: moves of 2 mm or more that are taken back within a quarter of a second, all the steps before one as one. Round a limb the way turns too, but not right back.</summary>
    internal static int Reversals(List<Vector3> at)
    {
        int count = 0;
        for (int i = 1; i < at.Count; i++)
        {
            var move = at[i] - at[i - 1];
            if (!(move.Length() >= .002f)) continue;
            for (int j = i + 1; j < Math.Min(at.Count, i + 16); j++)
            {
                var other = at[j] - at[j - 1];
                if (!(other.Length() >= .002f) || Vector3.Dot(move, other) > -.8f * move.Length() * other.Length()) continue;
                count++;
                i = j;
                break;
            }
        }
        return count;
    }

    // How far the hand is from the asked spot along the skin. The two smoothed skins need not lie on each other.
    static float Beside(ArmSlide slide, in ArmAsk ask)
    {
        var off = ask.Spot - slide.Spot;
        float up = Vector3.Dot(off, slide.Outward);
        return MathF.Abs(up) < .015f ? (off - slide.Outward * up).Length() : off.Length();
    }

    /// <summary>Drags along the skin and back, at 30 cm a second. The mouse does not care what an arm can do.</summary>
    internal static bool Drags(ArmBench.Scene s, int count, int steps)
    {
        var spots = ArmBench.Spots(s, .06f).Where(a => ArmBench.Find(s, a).State == ArmState.Held).ToArray();
        if (spots.Length == 0) return true;
        var lines = new Line[count];
        var queries = new List<float>();
        var elbows = new List<float>();
        Parallel.For(0, count, k =>
        {
            ref var line = ref lines[k];
            line.Worst = "";
            var start = spots[k * 7 % spots.Length];
            var path = ArmBench.Along(s, start, k, steps);
            if (path.Length == 0) return;
            // What the solver alone does: it follows until it lets go.
            var (alone, _, _) = ArmBench.Find(s, start);
            var reached = start.Spot;
            foreach (var ask in path)
            {
                if (alone.Update(s.Frame, ask, s.Points, s.Own, Tick) != ArmState.Held) break;
                reached = ask.Spot;
            }
            line.EndBefore = Vector3.Distance(reached, path[^1].Spot);

            var slide = new ArmSlide(s.Rig);
            ArmState state;
            do state = slide.Update(s.Frame, start, s.Points, s.Own, Tick);
            while (state == ArmState.Searching);
            for (int i = 0; i < 60; i++) slide.Update(s.Frame, start, s.Points, s.Own, Tick);
            var last = slide.Solver.Pose;
            line.LiftBefore = last.Setting.Lift;
            List<Vector3> held = [];
            List<float> asks = [], moves = [];
            int n = path.Length, rest = 180; // long enough to get there from where the mouse left it: up to 2 s round an edge
            for (int i = 0; i < 2 * (n + rest); i++)
            {
                var ask = i < n ? path[i] : i < n + rest ? path[^1] : i < 2 * n + rest ? path[2 * n + rest - 1 - i] : start;
                state = slide.Update(s.Frame, ask, s.Points, s.Own, Tick);
                line.Frames++;
                asks.Add(slide.Queries);
                if (state != ArmState.Held)
                {
                    line.Lost++;
                    slide.Release();
                    do state = slide.Update(s.Frame, ask, s.Points, s.Own, Tick);
                    while (state == ArmState.Searching);
                    line.Worst = $"drag {k} lets go in frame {i}: {last.Setting}, {ArmBench.Place(s, ask)}";
                    line.Elbow = 1;
                    if (state != ArmState.Held) break;
                    last = slide.Solver.Pose;
                    continue;
                }
                var pose = slide.Solver.Pose;
                if (slide.Switched)
                {
                    // The caller takes the arm over on a way of its own: no step of the hold.
                    line.Over++;
                    last = pose;
                    held.Add(new(float.NaN));
                }
                float elbow = Vector3.Distance(pose.ElbowAt, last.ElbowAt);
                if (elbow > line.Elbow) (line.Elbow, line.Worst) = (elbow, $"drag {k} frame {i}: {last.Setting} -> {pose.Setting}, {ArmBench.Place(s, ask)}");
                line.Wrist = MathF.Max(line.Wrist, Vector3.Distance(pose.WristAt, last.WristAt));
                moves.Add(elbow * 1000);
                last = pose;
                foreach (var (sweep, press, _) in ArmBench.Limbs(s, pose, s.Frame, slide.Solver.Soft))
                    if (ArmBench.Room(s, sweep, press) < 0 && s.Truth.Gap(sweep, press) + press < 0) line.Bad++;
                if (held.Count > 0)
                {
                    float moved = Vector3.Distance(slide.Spot, held[^1]);
                    if (float.IsNaN(moved)) moved = 0;
                    // Long at rest, it still goes here and there.
                    if (i >= n + rest / 2 && i < n + rest || i >= 2 * n + rest * 3 / 2) line.Rest += moved;
                    if (i == n + rest - 1 || i == 2 * (n + rest) - 1)
                    {
                        if (line.Rest > .003f + Vector3.Distance(slide.Spot, held[^Math.Min(held.Count, rest / 2)])) line.Restless++;
                        line.Rest = 0;
                    }
                }
                held.Add(slide.Spot);
                if (i == n + rest - 1)
                {
                    line.End = Beside(slide, ask);
                    line.LiftEnd = pose.Setting.Lift;
                    // What a new arm at this very spot would do.
                    var (fresh, there) = ArmBench.Find(s, ask with { Spot = slide.Spot, Outward = slide.Outward }) is var f && f.State == ArmState.Held ? (f.Solver, true) : (null!, false);
                    if (there)
                    {
                        for (int j = 0; j < 60; j++) fresh.Update(s.Frame, ask with { Spot = slide.Spot, Outward = slide.Outward }, s.Points, s.Own, Tick);
                        line.LiftFresh = fresh.Pose.Setting.Lift;
                    }
                    else line.LiftFresh = float.NaN;
                }
                line.LiftBack = pose.Setting.Lift;
                line.Back = Beside(slide, ask);
            }
            line.Zigzag = Reversals(held);
            lock (queries)
            {
                queries.AddRange(asks);
                elbows.AddRange(moves);
            }
        });
        lines = [.. lines.Where(l => l.Frames > 0)];
        int frames = lines.Sum(l => l.Frames), lost = lines.Sum(l => l.Lost), bad = lines.Sum(l => l.Bad);
        int back = lines.Count(l => l.Back < .02f), restless = lines.Count(l => l.Restless > 0), zigzag = lines.Count(l => l.Zigzag > 1);
        int whole = lines.Count(l => l.End < .002f), before = lines.Count(l => l.EndBefore < .002f);
        int nearer = lines.Count(l => l.End < l.EndBefore - .005f), further = lines.Count(l => l.End > l.EndBefore + .005f);
        bool ok = lost == 0 && bad == 0 && back >= lines.Length * .9f && restless <= lines.Length * .05f && zigzag <= lines.Length * .05f && further <= nearer
            && ArmBench.Pick(lines.Select(l => l.LiftBack), .75f) < ArmBench.Pick(lines.Select(l => l.LiftBefore), .75f) + .005f;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {lines.Length} drags of up to {steps * .5f:F0} cm and back, {frames} frames: let go {lost}, limbs in the body {bad}; at the far end {whole} there (solver alone {before}), " +
            $"nearer than it alone {nearer}, further off {further}, off by p50 {ArmBench.Pick(lines.Select(l => l.End * 100), .5f):F1} p90 {ArmBench.Pick(lines.Select(l => l.End * 100), .9f):F1} cm (alone {ArmBench.Pick(lines.Select(l => l.EndBefore * 100), .5f):F1}, {ArmBench.Pick(lines.Select(l => l.EndBefore * 100), .9f):F1}); " +
            $"back at the start {back}; to and fro {zigzag}, restless {restless}; over to another arm {lines.Sum(l => l.Over)} times in {lines.Count(l => l.Over > 0)}");
        Console.WriteLine($"       elbow p50 {ArmBench.Pick(elbows, .5f):F1} p99 {ArmBench.Pick(elbows, .99f):F1} max {ArmBench.Pick(elbows, 1):F1} mm a frame, wrist at most {lines.Max(l => l.Wrist) * 1000:F1}; " +
            $"queries p50 {ArmBench.Pick(queries, .5f):F0} p90 {ArmBench.Pick(queries, .9f):F0} p99 {ArmBench.Pick(queries, .99f):F0} max {ArmBench.Pick(queries, 1):F0}; {lines.MaxBy(l => l.Elbow).Worst}");
        string Lifts(Func<Line, float> of) => string.Join(" ", new[] { .5f, .75f, .9f, 1 }.Select(p => (ArmBench.Pick(lines.Select(of).Where(float.IsFinite), p) * 1000).ToString("F0")));
        Console.WriteLine($"       palm above the skin, p50 p75 p90 max mm: before {Lifts(l => l.LiftBefore)}, far end {Lifts(l => l.LiftEnd)} (a new arm there {Lifts(l => l.LiftFresh)}), back {Lifts(l => l.LiftBack)}");
        foreach (var l in lines.Where(l => l.Restless > 0 || l.Zigzag > 3).Take(8)) Console.WriteLine($"       to and fro {l.Zigzag}, restless {l.Restless}, far end off by {l.End * 100:F1}, back off by {l.Back * 100:F1} cm");
        foreach (var l in lines.Where(l => l.Back >= .02f).Take(6)) Console.WriteLine($"       not back by {l.Back * 100:F1} cm, far end off by {l.End * 100:F1}");
        return ok;
    }

    /// <summary>Clicks all over the body: the spot itself, or the nearest one round it that an arm can hold. Then ten seconds more: the hand comes to rest, clear of the mesh.</summary>
    internal static bool Clicks(ArmBench.Scene s, float apart, float reach = .05f)
    {
        var spots = ArmBench.Spots(s, apart).Where(a => ArmBench.Place(s, a) != "lower leg").ToArray();
        var rows = new (bool Itself, ArmState State, float Off, int Calls, int Most, float End, float Moved, float Deep, int Over, int Late, int Lost, int Turns)[spots.Length];
        Parallel.For(0, spots.Length, i =>
        {
            rows[i].Itself = ArmBench.Find(s, spots[i]).State == ArmState.Held;
            var slide = new ArmSlide(s.Rig) { Reach = reach };
            do
            {
                rows[i].State = slide.Update(s.Frame, spots[i], s.Points, s.Own, Tick);
                rows[i].Calls++;
                rows[i].Most = Math.Max(rows[i].Most, slide.Queries);
            } while (rows[i].State == ArmState.Searching && rows[i].Calls < 2000);
            rows[i].Off = Vector3.Distance(slide.Spot, spots[i].Spot);
            if (rows[i].State != ArmState.Held) return;
            Deep();
            List<Vector3> at = [];
            for (int k = 0; k < 600; k++)
            {
                var was = slide.Spot;
                if (slide.Update(s.Frame, spots[i], s.Points, s.Own, Tick) != ArmState.Held) rows[i].Lost++;
                if (slide.Switched) rows[i].Over++;
                if (slide.Switched && k >= 480) rows[i].Late++;
                if (k >= 480) rows[i].Moved += Vector3.Distance(was, slide.Spot);
                at.Add(slide.Spot);
            }
            rows[i].Turns = Reversals(at);
            rows[i].End = Beside(slide, spots[i]);
            Deep();

            void Deep()
            {
                // (at an open edge the mesh tells no side)
                foreach (var (sweep, press, _) in ArmBench.Limbs(s, slide.Solver.Pose, s.Frame, slide.Solver.Soft))
                    if (s.Truth.Gap(sweep, press) + press is < 0 and var past && s.Truth.Gap(sweep, press, true) + press < 0) rows[i].Deep = MathF.Max(rows[i].Deep, -past);
            }
        });
        var beside = rows.Where(r => r.State == ArmState.Held && r.Off > .008f).ToArray();
        var refused = rows.Where(r => r.State == ArmState.Refused).ToArray();
        int itself = rows.Count(r => r.Itself), held = rows.Count(r => r.State == ArmState.Held), endless = rows.Length - held - refused.Length;
        // In the last two seconds it still goes somewhere or to another arm, or it went to and fro before.
        int restless = rows.Count(r => r.Moved > .002f || r.Late > 0 || r.Turns > 1);
        bool ok = held >= itself && endless == 0 && rows.All(r => r.State != ArmState.Held || r.Off < reach * 1.2f) && rows.Sum(r => r.Lost) == 0 && restless <= rows.Length * .01f && rows.Count(r => r.Deep > .002f) <= rows.Length * .01f;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {rows.Length} clicks, within {reach * 100:F0} cm: held {held} (the spot itself alone {itself}), {beside.Length} of them beside it, off by p50 {ArmBench.Pick(beside.Select(r => r.Off * 100), .5f):F1} p95 {ArmBench.Pick(beside.Select(r => r.Off * 100), .95f):F1} max {ArmBench.Pick(beside.Select(r => r.Off * 100), 1):F1} cm, found after p50 {ArmBench.Pick(beside.Select(r => (float)r.Calls), .5f):F0} p90 {ArmBench.Pick(beside.Select(r => (float)r.Calls), .9f):F0} max {ArmBench.Pick(beside.Select(r => (float)r.Calls), 1):F0} frames; " +
            $"declined {refused.Length} after p50 {ArmBench.Pick(refused.Select(r => (float)r.Calls), .5f):F0} p90 {ArmBench.Pick(refused.Select(r => (float)r.Calls), .9f):F0} max {ArmBench.Pick(refused.Select(r => (float)r.Calls), 1):F0} frames, never done {endless}; queries at most {rows.Max(r => r.Most)} a frame");
        Console.WriteLine($"       any answer after p50 {ArmBench.Pick(rows.Select(r => (float)r.Calls), .5f):F0} p95 {ArmBench.Pick(rows.Select(r => (float)r.Calls), .95f):F0} max {rows.Max(r => r.Calls)} frames; ten seconds on those beside it are off by p50 {ArmBench.Pick(beside.Select(r => r.End * 100), .5f):F1} p95 {ArmBench.Pick(beside.Select(r => r.End * 100), .95f):F1} max {ArmBench.Pick(beside.Select(r => r.End * 100), 1):F1} cm, " +
            $"over to another arm {rows.Sum(r => r.Over)} times in {rows.Count(r => r.Over > 0)}, let go {rows.Sum(r => r.Lost)}, restless {restless}; arms in the mesh further than allowed {rows.Count(r => r.Deep > 0)}, over 2 mm {rows.Count(r => r.Deep > .002f)}, by at most {rows.Max(r => r.Deep) * 1000:F1} mm");
        foreach (int i in Enumerable.Range(0, rows.Length).Where(i => rows[i].Moved > .002f || rows[i].Late > 0 || rows[i].Turns > 1 || rows[i].Deep > .001f).Take(8))
            Console.WriteLine($"       {ArmBench.Place(s, spots[i])}: held {rows[i].Off * 100:F1} cm off, then {rows[i].End * 100:F1}, moved {rows[i].Moved * 1000:F1} mm at rest, over {rows[i].Over} times, to and fro {rows[i].Turns}, {rows[i].Deep * 1000:F1} mm too deep");
        return ok;
    }

    /// <summary>Hands left at the edge, and in the middle, while the recorded body moves on.</summary>
    /// <param name="beside">Those on spots no arm holds instead, held beside them, up to 15 cm away.</param>
    static bool Moving(Fixture f, bool left, bool beside = false)
    {
        var holder = f.Bodies.First(b => b.Skin != null);
        var regions = RealBody.Regions(holder.Bones);
        var byName = new Dictionary<string, int>();
        for (int b = 0; b < holder.Bones.Count; b++) byName.TryAdd(holder.Bones[b].Name, regions[b]);
        var data = holder.ToBodyData(n => byName.GetValueOrDefault(n)).Joined();
        // The recording's first frame is not of a piece with the rest: the skin jumps by 9 mm after it.
        const int begin = 1;
        var origin = f.Record(begin, holder.Gen)!.Root("in").T;
        var live = new ClearanceFrame(new BodySnapshot(holder.Pose(f.Record(begin, holder.Gen)!, "in", data, origin)));
        var s = ArmBench.Make("moving", live.Snapshot, data, left);
        int region = left ? ArmBench.LeftArm : ArmBench.RightArm;
        var spots = ArmBench.Spots(s, .06f).Where(a => ArmBench.Find(s, a).State == ArmState.Held != beside).ToArray();
        // Each asked to go off somewhere, so that most of them stand at an edge.
        var asks = beside ? spots : spots.SelectMany((a, i) => new[] { a, ArmBench.Along(s, a, i, 40) is { Length: > 0 } p ? p[^1] : a }).ToArray();
        var slides = asks.Select(_ => new ArmSlide(s.Rig) { Reach = beside ? .15f : .05f }).ToArray();
        Parallel.For(0, asks.Length, i =>
        {
            for (int k = 0; k < 4000 && slides[i].Solver.State != ArmState.Held; k++) slides[i].Update(s.Frame, spots[beside ? i : i / 2], s.Points, s.Own, Tick);
            for (int k = 0; k < 240; k++) slides[i].Update(s.Frame, asks[i], s.Points, s.Own, Tick);
        });
        if (beside)
        {
            asks = [.. asks.Where((_, i) => slides[i].Solver.State == ArmState.Held)];
            slides = [.. slides.Where(x => x.Solver.State == ArmState.Held)];
        }
        var over = new int[asks.Length];
        var anchors = asks.Select(a => s.Points.Anchor(a.Spot, a.Outward)).ToArray();
        var (first, faces) = RealPoints.Skin(s.Pose, data, region);
        var nearest = asks.Select(a => Enumerable.Range(0, first.Length).Where(v => Vector3.Dot(faces[v], a.Outward) > .7f).MinBy(v => Vector3.DistanceSquared(first[v], a.Spot))).ToArray();
        int edge = slides.Count(x => x.AtEdge), lost = 0, bad = 0;
        List<float> drift = [], moved = [], queries = [];
        // Its own steps over the skin, one after the other: what the body carries it is none.
        var spotAt = slides.Select(x => new List<Vector3> { default }).ToArray();
        var stood = slides.Select(x => s.Points.Anchor(x.Spot, x.Outward)).ToArray();
        for (int t = begin + 1; t < f.Frames.Count; t++)
        {
            var pose = holder.Pose(f.Record(t, holder.Gen)!, "in", data, origin);
            var root = f.Record(t, holder.Gen)!.Root("in");
            live.Bind([new(pose.Actor, pose.Model.ToArray(), pose.RootScale, Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(root.R)) * Matrix4x4.CreateTranslation(root.T - origin))]);
            s.Points.Rebind(s.Own);
            var frame = s.Rig.Read(s.Pose.Model, s.Pose.ModelToWorld);
            if (t % 25 == 0)
            {
                var (at, _) = RealPoints.Skin(s.Pose, data, region);
                for (int i = 0; i < asks.Length; i++)
                {
                    var skin = at[nearest[i]];
                    if (s.Points.Where(anchors[i]) is not { } now) continue;
                    drift.Add(Vector3.Distance(now.At, skin + asks[i].Spot - first[nearest[i]]) * 1000);
                    moved.Add(Vector3.Distance(skin, first[nearest[i]]) * 1000);
                }
            }
            Parallel.For(0, asks.Length, i =>
            {
                if (slides[i].Solver.State != ArmState.Held || s.Points.Where(anchors[i]) is not { } now) return;
                var state = slides[i].Update(frame, new(now.At, now.Facing), s.Points, s.Own, Tick);
                if (s.Points.Where(stood[i]) is { } carried) spotAt[i].Add(spotAt[i][^1] + slides[i].Spot - carried.At);
                stood[i] = s.Points.Anchor(slides[i].Spot, slides[i].Outward);
                if (slides[i].Switched) over[i]++;
                bool deep = false;
                if (state == ArmState.Held)
                    foreach (var (sweep, press, _) in ArmBench.Limbs(s, slides[i].Solver.Pose, frame, slides[i].Solver.Soft)) deep |= ArmBench.Room(s, sweep, press) < -.0005f;
                lock (queries)
                {
                    queries.Add(slides[i].Queries);
                    if (state != ArmState.Held) lost++;
                    if (deep) bad++;
                }
            });
        }
        int restless = spotAt.Count(l => Reversals(l) > 1);
        bool ok = lost == 0 && bad == 0 && ArmBench.Pick(drift, .95f) < 1.5f && restless <= asks.Length * (beside ? .25f : .05f); // nearly all of those stand at an edge, and it is there that the body pushes
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {asks.Length} hands {(beside ? "beside spots no arm holds " : "")}over {f.Frames.Count} frames of the recorded body, {edge} of them at an edge: let go {lost}, frames with a limb in the body {bad}, to and fro on the skin {restless} (at most {spotAt.Max(Reversals)} times), over to another arm {over.Sum()} times in {over.Count(o => o > 0)}, at most {over.Max()}; " +
            $"spots go with the skin to p50 {ArmBench.Pick(drift, .5f):F2} p95 {ArmBench.Pick(drift, .95f):F2} max {ArmBench.Pick(drift, 1):F2} mm while it moves by up to {ArmBench.Pick(moved, 1):F0} mm; queries p50 {ArmBench.Pick(queries, .5f):F0} p99 {ArmBench.Pick(queries, .99f):F0} max {ArmBench.Pick(queries, 1):F0}");
        return ok;
    }

    /// <summary>
    /// Arms found by one slide and handed to another on a surface of its own. On a still body it goes on without a search. Those at an edge
    /// are handed over one and three frames later: the hand gives way where the body has come into it, as with the slide that found it.
    /// </summary>
    static bool Handed(Fixture f, bool left, bool pair)
    {
        var (holder, data) = ArmBench.Holder(f);
        PoseInput[] Now(int t) => PairBench.At(f, holder, data, PairBench.Stand("front", left), t)[..(pair ? 2 : 1)];
        (ClearanceFrame Live, ArmBench.Scene Scene) Make()
        {
            var live = new ClearanceFrame(new BodySnapshot([.. Now(0).Select(i => PairBench.Posed(data, i))]));
            return (live, ArmBench.Make("handed", live.Snapshot, data, left, touched: pair ? 1 : null));
        }
        var (there, w) = Make();
        var (here, s) = Make();
        var asks = ArmBench.Spots(w, .08f).Where(a => ArmBench.Place(w, a) != "lower leg").ToArray();
        var finders = asks.Select(_ => new ArmSlide(w.Rig) { Reach = .15f }).ToArray();
        Parallel.For(0, asks.Length, i =>
        {
            for (int k = 0; k < 2000 && finders[i].Update(w.Frame, asks[i], w.Points, w.Own, Tick) == ArmState.Searching; k++) { }
            for (int k = 0; k < 600 && finders[i].Solver.State == ArmState.Held; k++) finders[i].Update(w.Frame, asks[i], w.Points, w.Own, Tick);
        });
        asks = [.. asks.Where((_, i) => finders[i].Start != null)];
        finders = [.. finders.Where(x => x.Start != null)];
        var starts = finders.Select(x => x.Start!.Value).ToArray();
        var shown = finders.Select(x => x.Solver.Pose).ToArray();
        var edge = finders.Select(x => x.AtEdge).ToArray();

        // Nothing has moved: the queries it makes in the two seconds after, and those of the slide that found it.
        var more = new float[asks.Length];
        int missed = 0, over = 0;
        Parallel.For(0, asks.Length, i =>
        {
            var hand = new ArmSlide(s.Rig) { Reach = .15f };
            if (!hand.Begin(starts[i], s.Frame, asks[i], s.Points, s.Own, Tick)) Interlocked.Increment(ref missed);
            for (int k = 0; k < 120; k++)
            {
                finders[i].Update(w.Frame, asks[i], w.Points, w.Own, Tick);
                hand.Update(s.Frame, asks[i], s.Points, s.Own, Tick);
                more[i] += hand.Queries - finders[i].Queries;
                if (hand.Switched) Interlocked.Increment(ref over);
            }
        });
        // A search is 1,000 queries and more. The rounds of small steps at an edge fall into other frames, which makes some difference too.
        int again = more.Count(q => q > 1000);
        bool ok = missed == 0 && over == 0 && again <= asks.Length * .05f;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {asks.Length} arms {(pair ? "on a second body " : "")}handed over on a still body: not taken {missed}, over to another arm {over}, queries in two seconds more than the slide that found it p50 {ArmBench.Pick(more, .5f):F0} p95 {ArmBench.Pick(more, .95f):F0} max {more.Max():F0}, over 1000 in {again}");

        var anchors = asks.Select(a => w.Points.Anchor(a.Spot, a.Outward)).ToArray();
        int count = edge.Count(e => e);
        for (int t = 1; t <= 3; t++)
        {
            there.Bind(Now(t));
            w.Points.Rebind(w.Own);
            here.Bind(Now(t));
            s.Points.Rebind(s.Own);
            var frame = s.Rig.Read(s.Pose.Model, s.Pose.ModelToWorld);
            int taken = 0, gone = 0, bad = 0;
            List<float> moved = [], queries = [], elbows = [], wrists = [], gaveElbows = [], gaveWrists = [];
            Parallel.For(0, asks.Length, i =>
            {
                if (!edge[i] || s.Points.Where(anchors[i]) is not { } now || s.Points.Where(starts[i].At) is not { } stood) return;
                var ask = new ArmAsk(now.At, now.Facing);
                bool on = finders[i].Update(frame, ask, w.Points, w.Own, Tick) == ArmState.Held;
                if (t == 2) return;
                var hand = new ArmSlide(s.Rig) { Reach = .15f };
                bool began = hand.Begin(starts[i], frame, ask, s.Points, s.Own, Tick);
                var pose = hand.Solver.Pose;
                bool deep = began && ArmBench.Limbs(s, pose, frame, hand.Solver.Soft).Any(l => ArmBench.Room(s, l.Sweep, l.Press) < -.0005f);
                bool gave = Vector3.Distance(hand.Spot, stood.At) > 1e-4f;
                lock (moved)
                {
                    moved.Add(Vector3.Distance(now.At, asks[i].Spot) * 1000);
                    queries.Add(hand.Queries);
                    if (on) gone++;
                    if (!began) return;
                    taken++;
                    if (deep) bad++;
                    (gave ? gaveElbows : elbows).Add(Vector3.Distance(pose.ElbowAt, shown[i].ElbowAt) * 1000);
                    (gave ? gaveWrists : wrists).Add(Vector3.Distance(pose.WristAt, shown[i].WristAt) * 1000);
                }
            });
            if (t == 2) continue;
            string Far(List<float> of) => of.Count == 0 ? "none" : $"{ArmBench.Pick(of, .5f):F1} {ArmBench.Pick(of, .95f):F1} {ArmBench.Pick(of, 1):F1}";
            // With the bare test alone 80 to 89 % were taken on the own body and 36 to 61 % on a second.
            bool fine = bad == 0 && taken >= gone * .95f && elbows.Concat(gaveElbows).Max() < 30 && wrists.Concat(gaveWrists).Max() < 30;
            Console.WriteLine($"  {(fine ? "ok  " : "FAIL")} {count} of them at an edge, handed over after {t} frames, the skin moved by up to {ArmBench.Pick(moved, 1):F1} mm: taken {taken}, {gaveElbows.Count} of those by giving way; the slide itself goes on {gone}; limbs in a body {bad}; " +
                $"off what was shown p50 p95 max mm: elbow {Far(elbows)}, wrist {Far(wrists)}, by giving way {Far(gaveElbows)}, {Far(gaveWrists)}; queries p50 {ArmBench.Pick(queries, .5f):F0} p95 {ArmBench.Pick(queries, .95f):F0} max {ArmBench.Pick(queries, 1):F0}");
            ok &= fine;
        }
        return ok;
    }

    public static bool Table(string folder, int frame, string only)
    {
        using var f = Fixture.Load(folder);
        bool ok = true;
        foreach (bool left in new[] { false, true })
        {
            if (only == (left ? "right" : "left")) continue;
            var s = ArmBench.Recorded(f, frame, left);
            Console.WriteLine($"{s.Name}, {(left ? "left" : "right")} arm");
            ok &= Skin(s);
            ok &= Drags(s, 80, 60);
            foreach (float reach in new[] { .05f, .1f, .15f }) ok &= Clicks(s, .05f, reach);
            ok &= Moving(f, left);
            ok &= Moving(f, left, true);
            ok &= Handed(f, left, false);
            ok &= Handed(f, left, true);
        }
        Console.WriteLine(ok ? "slide: all checks passed" : "slide: FAILED");
        return ok;
    }

    public static bool OutfitTable(string folder, string only)
    {
        bool ok = true, left = false;
        foreach (var s in ArmBench.Outfitted(folder, only, () => left = !left))
        {
            Console.WriteLine($"{s.Name}, {(s.Rig.Left ? "left" : "right")} arm");
            ok &= Skin(s);
            ok &= Drags(s, 40, 40);
            foreach (float reach in new[] { .05f, .1f, .15f }) ok &= Clicks(s, .08f, reach);
        }
        Console.WriteLine(ok ? "slide on outfits: all checks passed" : "slide on outfits: FAILED");
        return ok;
    }
}
