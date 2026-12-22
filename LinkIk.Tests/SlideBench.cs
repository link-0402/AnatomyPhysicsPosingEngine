using LinkIk;
using LinkIk.Fixtures;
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
    static int Reversals(List<Vector3> at)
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
                foreach (var (sweep, press, _) in ArmBench.Limbs(s, pose))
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

    /// <summary>Clicks all over the body: the spot itself, or the nearest one round it that an arm can hold.</summary>
    internal static bool Clicks(ArmBench.Scene s, float apart)
    {
        var spots = ArmBench.Spots(s, apart).Where(a => ArmBench.Place(s, a) != "lower leg").ToArray();
        var rows = new (bool Itself, ArmState State, float Off, int Calls, int Most)[spots.Length];
        Parallel.For(0, spots.Length, i =>
        {
            rows[i].Itself = ArmBench.Find(s, spots[i]).State == ArmState.Held;
            var slide = new ArmSlide(s.Rig);
            do
            {
                rows[i].State = slide.Update(s.Frame, spots[i], s.Points, s.Own, Tick);
                rows[i].Calls++;
                rows[i].Most = Math.Max(rows[i].Most, slide.Queries);
            } while (rows[i].State == ArmState.Searching && rows[i].Calls < 2000);
            rows[i].Off = Vector3.Distance(slide.Spot, spots[i].Spot);
        });
        var beside = rows.Where(r => r.State == ArmState.Held && r.Off > .008f).ToArray();
        var refused = rows.Where(r => r.State == ArmState.Refused).ToArray();
        int itself = rows.Count(r => r.Itself), held = rows.Count(r => r.State == ArmState.Held), endless = rows.Length - held - refused.Length;
        bool ok = held >= itself && endless == 0 && rows.All(r => r.State != ArmState.Held || r.Off < .06f);
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {rows.Length} clicks: held {held} (the spot itself alone {itself}), {beside.Length} of them beside it, off by p50 {ArmBench.Pick(beside.Select(r => r.Off * 100), .5f):F1} max {ArmBench.Pick(beside.Select(r => r.Off * 100), 1):F1} cm, found after p50 {ArmBench.Pick(beside.Select(r => (float)r.Calls), .5f):F0} p90 {ArmBench.Pick(beside.Select(r => (float)r.Calls), .9f):F0} max {ArmBench.Pick(beside.Select(r => (float)r.Calls), 1):F0} frames; " +
            $"declined {refused.Length} after p50 {ArmBench.Pick(refused.Select(r => (float)r.Calls), .5f):F0} p90 {ArmBench.Pick(refused.Select(r => (float)r.Calls), .9f):F0} max {ArmBench.Pick(refused.Select(r => (float)r.Calls), 1):F0} frames, never done {endless}; queries at most {rows.Max(r => r.Most)} a frame");
        return ok;
    }

    /// <summary>Hands left at the edge, and in the middle, while the recorded body moves on.</summary>
    static bool Moving(Fixture f, bool left)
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
        var spots = ArmBench.Spots(s, .06f).Where(a => ArmBench.Find(s, a).State == ArmState.Held).ToArray();
        // Each asked to go off somewhere, so that most of them stand at an edge.
        var asks = spots.SelectMany((a, i) => new[] { a, ArmBench.Along(s, a, i, 40) is { Length: > 0 } p ? p[^1] : a }).ToArray();
        var slides = asks.Select(_ => new ArmSlide(s.Rig)).ToArray();
        Parallel.For(0, asks.Length, i =>
        {
            for (int k = 0; k < 4000 && slides[i].Solver.State != ArmState.Held; k++) slides[i].Update(s.Frame, spots[i / 2], s.Points, s.Own, Tick);
            for (int k = 0; k < 240; k++) slides[i].Update(s.Frame, asks[i], s.Points, s.Own, Tick);
        });
        var anchors = asks.Select(a => s.Points.Anchor(a.Spot, a.Outward)).ToArray();
        var (first, faces) = RealPoints.Skin(s.Pose, data, region);
        var nearest = asks.Select(a => Enumerable.Range(0, first.Length).Where(v => Vector3.Dot(faces[v], a.Outward) > .7f).MinBy(v => Vector3.DistanceSquared(first[v], a.Spot))).ToArray();
        int edge = slides.Count(x => x.AtEdge), lost = 0, bad = 0;
        List<float> drift = [], moved = [], queries = [];
        var spotAt = slides.Select(x => new List<Vector3>()).ToArray();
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
                spotAt[i].Add(slides[i].Spot - now.At);
                bool deep = false;
                if (state == ArmState.Held)
                    foreach (var (sweep, press, _) in ArmBench.Limbs(s, slides[i].Solver.Pose, frame)) deep |= ArmBench.Room(s, sweep, press) < -.0005f;
                lock (queries)
                {
                    queries.Add(slides[i].Queries);
                    if (state != ArmState.Held) lost++;
                    if (deep) bad++;
                }
            });
        }
        int restless = spotAt.Count(l => Reversals(l) > 1);
        bool ok = lost == 0 && bad == 0 && ArmBench.Pick(drift, .95f) < 1.5f && restless <= asks.Length * .05f;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {asks.Length} hands over {f.Frames.Count} frames of the recorded body, {edge} of them at an edge: let go {lost}, frames with a limb in the body {bad}, to and fro on the skin {restless}; " +
            $"spots go with the skin to p50 {ArmBench.Pick(drift, .5f):F2} p95 {ArmBench.Pick(drift, .95f):F2} max {ArmBench.Pick(drift, 1):F2} mm while it moves by up to {ArmBench.Pick(moved, 1):F0} mm; queries p50 {ArmBench.Pick(queries, .5f):F0} p99 {ArmBench.Pick(queries, .99f):F0} max {ArmBench.Pick(queries, 1):F0}");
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
            ok &= Clicks(s, .05f);
            ok &= Moving(f, left);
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
            ok &= Clicks(s, .08f);
        }
        Console.WriteLine(ok ? "slide on outfits: all checks passed" : "slide on outfits: FAILED");
        return ok;
    }
}
