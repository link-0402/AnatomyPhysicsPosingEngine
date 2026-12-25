using Ape;
using Ape.Fixtures;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;

// `-- motion <recording> [frame] [right|left]`: what a hand reaches all over the body, how evenly the shown arm moves while it is dragged and
// while the body moves under it, how deep it goes and what a frame costs. MOTION_FPS and MOTION_SPEED (metres a second): other frames, other drags.
static class MotionBench
{
    static float Set(string name, float usual) => Environment.GetEnvironmentVariable("MOTION_" + name) is { } v ? float.Parse(v, CultureInfo.InvariantCulture) : usual;

    static readonly float Fps = Set("FPS", 60), Speed = Set("SPEED", .3f), Tick = 1 / Fps;
    static readonly float Same = 3600 / (Fps * Fps); // of a change of motion at 60 frames a second: as much a second
    static readonly float Reach = Set("REACH", .6f); // how far round a spot without an arm is looked: as the plugin does
    static readonly float TurnMost = Set("TURN", 0); // of "again": degrees the hand may turn off a given way for the fingers, 0: none is given
    static readonly bool Best = Set("BEST", 0) > 0;
    const int DragCount = 80;
    static readonly int Rest = (int)(3 * Fps);
    const int DeepEvery = 10; // dragged frames between two that are measured against the mesh
    const int BodyEvery = 49, BodyHands = 4; // on the moving body: frames, and every so many hands of one
    const int TimedEvery = 8; // drags between two that are timed, one at a time

    /// <summary>The arm as the library shows it, in body space, and the spot its palm is meant to lie on, in the common one.</summary>
    readonly record struct Shown(ArmPose Pose, Vector3 Spot, Vector3 Outward);

    // The only place that says what is shown.
    static Shown Show(ArmSlide slide) => new(slide.Solver.Pose, slide.Spot, slide.Outward);

    /// <summary>One frame of an arm. A break: let go, or over to another arm on a way of the caller's.</summary>
    struct Step
    {
        public bool Break, Switched, Moving, Reaches;
        public Vector3 Elbow, Wrist, Palm; // body space
        public Tips Tips;
        public float Jump;                 // of a break: how far elbow or wrist are from where they were
        public Quaternion Hand;
        public float Off, SpotOff;         // palm and held spot to the asked spot
        public float Keep, Bones;          // share of the wider joint limits, and metres a bone is off its length
        public int Queries;
        public float Ms;
    }

    [System.Runtime.CompilerServices.InlineArray(ArmRig.Fingers)]
    struct Tips { Vector3 first; }

    /// <summary>Arms against the mesh, mm.</summary>
    sealed class Deep
    {
        public static readonly string[] Names = ["upper arm", "forearm", "wrist", "palm", "deepest fingertip"];
        public readonly List<float>[] Limbs = [.. Names.Select(_ => new List<float>())];
        public readonly List<float> Mesh = [], Over = [], Beside = []; // the palm's point off the mesh, and over and beside the spot it is held on

        public void Add(ArmBench.Scene s, ArmBench.Bare truth, in ArmFrame frame, in Shown shown)
        {
            var p = shown.Pose;
            var f = frame;
            float In(Sweep l) => MathF.Max(0, -truth.Gap(l, 0)) * 1000;
            float palm = 0, tip = 0;
            for (int i = 0; i < ArmRig.PalmLimbs; i++) palm = MathF.Max(palm, In(ArmPose.PalmSweep(s.Rig, f, i, p.WristAt, p.Hand)));
            for (int i = 0; i < ArmRig.Fingers; i++) tip = MathF.Max(tip, In(ArmPose.FingerSweep(s.Rig, f, i, 1, p.Grip[i], p.WristAt, p.Hand, p.Opposed)));
            float[] deep = [In(p.UpperSweep(s.Rig, f)), In(p.ForeSweep(s.Rig, f)), In(p.WristSweep(s.Rig, f)), palm, tip];
            var at = f.ToWorld(PalmOf(s.Rig, f, p));
            var off = at - shown.Spot;
            float mesh = MathF.Abs(truth.Signed(at)) * 1000, over = Vector3.Dot(off, shown.Outward), beside = (off - shown.Outward * over).Length() * 1000;
            lock (Mesh)
            {
                for (int i = 0; i < deep.Length; i++) Limbs[i].Add(deep[i]);
                Mesh.Add(mesh);
                Over.Add(MathF.Abs(over) * 1000);
                Beside.Add(beside);
            }
        }

        public void Add(Deep other)
        {
            for (int i = 0; i < Limbs.Length; i++) Limbs[i].AddRange(other.Limbs[i]);
            Mesh.AddRange(other.Mesh);
            Over.AddRange(other.Over);
            Beside.AddRange(other.Beside);
        }
    }

    record struct Click(string Place, bool Held, float End, int Frames, float Ms);

    sealed class Result
    {
        public required string Name;
        public List<Click> Clicks = [];
        public List<List<Step>> Clicked = [], Drags = [], Holds = [], Timed = [];
        public int Unheld;
        public Deep Dragged = new(), Rested = new(), Moved = new();

        public void Add(Result r)
        {
            Clicks.AddRange(r.Clicks);
            Clicked.AddRange(r.Clicked);
            Drags.AddRange(r.Drags);
            Holds.AddRange(r.Holds);
            Timed.AddRange(r.Timed);
            Unheld += r.Unheld;
            Dragged.Add(r.Dragged);
            Rested.Add(r.Rested);
            Moved.Add(r.Moved);
        }
    }

    // The palm's point, body space: where ArmPose.WristOf puts it on the spot.
    static Vector3 PalmOf(ArmRig rig, in ArmFrame frame, in ArmPose p)
    {
        float thick = Vector3.Dot(rig.PalmPoint, rig.PalmSide);
        return p.WristAt + Vector3.Transform((rig.PalmPoint - rig.PalmSide * thick) * frame.AlongHand + rig.PalmSide * thick * frame.ThickHand, p.Hand);
    }

    static ArmState Update(ArmBench.Scene s, ArmSlide slide, in ArmFrame frame, in ArmAsk ask, out float ms)
    {
        long from = Stopwatch.GetTimestamp();
        var state = slide.Update(frame, ask, s.Points, s.Own, Tick);
        ms = (float)Stopwatch.GetElapsedTime(from).TotalMilliseconds;
        return state;
    }

    static bool Take(ArmBench.Scene s, ArmSlide slide, in ArmFrame frame, in ArmAsk ask) => Take(s, slide, frame, ask, out _, out _);

    static bool Take(ArmBench.Scene s, ArmSlide slide, in ArmFrame frame, in ArmAsk ask, out int frames, out float most)
    {
        (frames, most) = (0, 0);
        for (int i = 0; i < 2000; i++)
        {
            var state = Update(s, slide, frame, ask, out float ms);
            frames++;
            most = MathF.Max(most, ms);
            if (state is ArmState.Held or ArmState.Refused) return state == ArmState.Held;
        }
        return false;
    }

    static void Note(List<Step> run, ArmBench.Scene s, ArmSlide slide, in ArmFrame frame, in ArmAsk ask, bool moving, float ms)
    {
        var shown = Show(slide);
        var p = shown.Pose;
        if (slide.Switched) run.Add(new() { Break = true, Switched = true, Jump = run.Count == 0 ? 0 : MathF.Max(Vector3.Distance(run[^1].Elbow, p.ElbowAt), Vector3.Distance(run[^1].Wrist, p.WristAt)) });
        var tips = new Tips();
        for (int i = 0; i < ArmRig.Fingers; i++) tips[i] = frame.ToBody(ArmPose.FingerSweep(s.Rig, frame, i, 1, p.Grip[i], p.WristAt, p.Hand, p.Opposed).B);
        var palm = PalmOf(s.Rig, frame, p);
        run.Add(new()
        {
            Moving = moving, Reaches = p.Reaches, Elbow = p.ElbowAt, Wrist = p.WristAt, Palm = palm, Hand = p.Hand,
            Off = Vector3.Distance(frame.ToWorld(palm), ask.Spot), SpotOff = Vector3.Distance(shown.Spot, ask.Spot), Keep = ArmLimits.Keep(p.Angles).Most,
            Bones = MathF.Max(MathF.Abs(Vector3.Distance(p.ShoulderAt, p.ElbowAt) - frame.Upper), MathF.Abs(Vector3.Distance(p.ElbowAt, p.WristAt) - frame.Fore)),
            Queries = slide.Queries, Ms = ms, Tips = tips
        });
    }

    // ---- what is measured

    /// <summary>Clicks all over the body, and where the hand is five seconds later.</summary>
    static void Cover(ArmBench.Scene s, Result r)
    {
        var spots = ArmBench.Spots(s, .05f).Where(a => ArmBench.Place(s, a) != "lower leg").ToArray();
        var clicks = new Click[spots.Length];
        var runs = new List<Step>[spots.Length];
        Parallel.For(0, spots.Length, i =>
        {
            clicks[i].Place = ArmBench.Place(s, spots[i]);
            var run = runs[i] = [];
            var slide = new ArmSlide(s.Rig) { Reach = Reach };
            bool held = Take(s, slide, s.Frame, spots[i], out int frames, out float slowest);
            (clicks[i].Frames, clicks[i].Ms) = (frames, slowest);
            if (!held) return;
            for (int k = 0; k < 5 * Fps; k++)
            {
                if (Update(s, slide, s.Frame, spots[i], out float ms) != ArmState.Held) return;
                Note(run, s, slide, s.Frame, spots[i], false, ms);
            }
            (clicks[i].Held, clicks[i].End) = (true, Vector3.Distance(Show(slide).Spot, spots[i].Spot));
        });
        r.Clicks.AddRange(clicks);
        r.Clicked.AddRange(runs);
    }

    /// <summary>Along the skin at 30 cm a second unless told, a rest of three seconds, back and another. Null when there is no arm to begin with.</summary>
    static List<Step>? Drag(ArmBench.Scene s, in ArmAsk start, ArmAsk[] path, Result? r)
    {
        var slide = new ArmSlide(s.Rig) { Reach = Reach };
        if (!Take(s, slide, s.Frame, start)) return null;
        for (int i = 0; i < 60; i++) slide.Update(s.Frame, start, s.Points, s.Own, Tick);
        List<Step> run = [];
        Note(run, s, slide, s.Frame, start, false, 0);
        ArmAsk[] back = AtSpeed([.. path.Reverse().Skip(1), start], path[^1]);
        path = AtSpeed(path, start);
        int n = path.Length;
        for (int i = 0; i < 2 * (n + Rest); i++)
        {
            int on = i % (n + Rest);
            bool moving = on < n;
            var ask = (i < n + Rest ? path : back)[Math.Min(on, n - 1)];
            if (Update(s, slide, s.Frame, ask, out float ms) != ArmState.Held)
            {
                run.Add(new() { Break = true });
                slide.Release();
                if (!Take(s, slide, s.Frame, ask)) break;
                continue;
            }
            Note(run, s, slide, s.Frame, ask, moving, ms);
            if (r == null) continue;
            if (on == n + Rest - 1) r.Rested.Add(s, s.Truth, s.Frame, Show(slide));
            else if (moving && i % DeepEvery == 0) r.Dragged.Add(s, s.Truth, s.Frame, Show(slide));
        }
        return run;
    }

    // A path has a place every 5 mm: 30 cm a second at 60 frames.
    static ArmAsk[] AtSpeed(ArmAsk[] path, ArmAsk from)
    {
        float by = Speed * Tick / .005f;
        if (MathF.Abs(by - 1) < 1e-4f) return path;
        return [.. Enumerable.Range(1, Math.Max(1, (int)MathF.Ceiling(path.Length / by - 1e-3f))).Select(i =>
        {
            float at = MathF.Min(i * by, path.Length);
            int k = Math.Clamp((int)MathF.Ceiling(at - 1e-3f), 1, path.Length) - 1;
            var a = k == 0 ? from : path[k - 1];
            return path[k] with { Spot = Vector3.Lerp(a.Spot, path[k].Spot, at - k), Outward = Vector3.Normalize(Vector3.Lerp(a.Outward, path[k].Outward, at - k)) };
        })];
    }

    static void Drags(ArmBench.Scene s, ArmAsk[] held, Result r)
    {
        var drags = Enumerable.Range(0, DragCount).Select(k => (Start: held[k * 7 % held.Length], Path: ArmBench.Along(s, held[k * 7 % held.Length], k, 60))).Where(d => d.Path.Length > 0).ToArray();
        var runs = new List<Step>?[drags.Length];
        Parallel.For(0, drags.Length, k => runs[k] = Drag(s, drags[k].Start, drags[k].Path, r));
        r.Unheld = runs.Count(x => x == null);
        r.Drags.AddRange(runs.OfType<List<Step>>());
        // Milliseconds count only without fifteen others on the same memory.
        for (int k = 0; k < drags.Length; k += TimedEvery)
            if (Drag(s, drags[k].Start, drags[k].Path, null) is { } run) r.Timed.Add(run);
    }

    /// <summary>Hands left where they are, on their spot or 20 cm beside it, while the recorded body goes on.</summary>
    static void Moving(Fixture f, int begin, bool left, ArmBench.Scene still, ArmAsk[] held, Result r)
    {
        var (holder, data) = ArmBench.Holder(f);
        var origin = f.Record(begin, holder.Gen)!.Root("in").T;
        var live = new ClearanceFrame(new BodySnapshot(holder.Pose(f.Record(begin, holder.Gen)!, "in", data, origin)));
        var s = ArmBench.Make("moving", live.Snapshot, data, left);
        var asks = held.SelectMany((a, i) => new[] { a, ArmBench.Along(still, a, i, 40) is { Length: > 0 } p ? p[^1] : a }).ToArray();
        var slides = asks.Select(_ => new ArmSlide(s.Rig) { Reach = Reach }).ToArray();
        var runs = asks.Select(_ => new List<Step>()).ToArray();
        Parallel.For(0, asks.Length, i =>
        {
            if (!Take(s, slides[i], s.Frame, held[i / 2])) return;
            for (int k = 0; k < 240; k++) slides[i].Update(s.Frame, asks[i], s.Points, s.Own, Tick);
        });
        var anchors = asks.Select(a => s.Points.Anchor(a.Spot, a.Outward)).ToArray();
        for (int t = begin + 1; t < f.Frames.Count; t++)
        {
            var record = f.Record(t, holder.Gen)!;
            var pose = holder.Pose(record, "in", data, origin);
            var root = record.Root("in");
            live.Bind([new(pose.Actor, pose.Model.ToArray(), pose.RootScale, Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(root.R)) * Matrix4x4.CreateTranslation(root.T - origin))]);
            s.Points.Rebind(s.Own);
            var frame = s.Rig.Read(s.Pose.Model, s.Pose.ModelToWorld);
            bool deep = (t - begin) % BodyEvery == 0;
            var truth = deep ? new ArmBench.Bare(s.Pose, left ? ArmBench.LeftArm : ArmBench.RightArm) : null;
            Parallel.For(0, asks.Length, i =>
            {
                if (slides[i].Solver.State != ArmState.Held || s.Points.Where(anchors[i]) is not { } now) return;
                var ask = new ArmAsk(now.At, now.Facing);
                if (Update(s, slides[i], frame, ask, out float ms) != ArmState.Held)
                {
                    runs[i].Add(new() { Break = true });
                    slides[i].Release();
                    Take(s, slides[i], frame, ask);
                    return;
                }
                Note(runs[i], s, slides[i], frame, ask, false, ms);
                if (truth != null && i % BodyHands == t / BodyEvery % BodyHands) r.Moved.Add(s, truth, frame, Show(slides[i]));
            });
        }
        r.Holds.AddRange(runs);
    }

    // ---- the numbers

    static string N(double v, int digits = 1) => double.IsFinite(v) ? v.ToString("F" + digits, CultureInfo.InvariantCulture) : "-";

    static string Ps(IEnumerable<float> values, int digits, params float[] at)
    {
        var v = values.Order().ToArray();
        return string.Join(" / ", at.Select(p => N(v.Length == 0 ? double.NaN : v[(int)((v.Length - 1) * p)], digits)));
    }

    static string Share(int count, int of) => $"{count} ({N(100.0 * count / Math.Max(1, of))} %)";

    const string MotionHead = "| arm | when | frames | elbow change >5 mm/f2 | >10 | wrist change >5 | >10 | elbow mm/f p50/p99/max | leaps over 40 mm | hand turn deg/f p50/p99/max | fingertip change >5 | wrist from rest over 10 mm |\n|---|---|---|---|---|---|---|---|---|---|---|---|";

    static string Motion(string name, string when, List<List<Step>> runs, Func<Step, bool> which)
    {
        List<float> elbow = [], elbow2 = [], wrist2 = [], turn = [], tip2 = [];
        int started = 0;
        foreach (var run in runs)
            for (int i = 1; i < run.Count; i++)
            {
                var (a, b) = (run[i - 1], run[i]);
                if (a.Break || b.Break || !which(b)) continue;
                elbow.Add(Vector3.Distance(a.Elbow, b.Elbow) * 1000);
                turn.Add(2 * MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(a.Hand, b.Hand)))) / ArmRig.Degree);
                if (i < 2 || run[i - 2].Break) continue;
                var z = run[i - 2];
                elbow2.Add((b.Elbow - 2 * a.Elbow + z.Elbow).Length() * 1000);
                wrist2.Add((b.Wrist - 2 * a.Wrist + z.Wrist).Length() * 1000);
                float tip = 0;
                for (int k = 0; k < ArmRig.Fingers; k++) tip = MathF.Max(tip, (b.Tips[k] - 2 * a.Tips[k] + z.Tips[k]).Length() * 1000);
                tip2.Add(tip);
                if (Vector3.Distance(z.Wrist, a.Wrist) < .001f && Vector3.Distance(a.Wrist, b.Wrist) > .01f) started++;
            }
        string Over(List<float> v, float mm) => Share(v.Count(x => x > mm * Same), elbow.Count);
        return $"| {name} | {when} | {elbow.Count} | {Over(elbow2, 5)} | {Over(elbow2, 10)} | {Over(wrist2, 5)} | {Over(wrist2, 10)} | {Ps(elbow, 1, .5f, .99f, 1)} | {elbow.Count(x => x > 40)} | {Ps(turn, 2, .5f, .99f, 1)} | {Over(tip2, 5)} | {started} |";
    }

    static int Reversals(List<List<Step>> runs) => runs.Sum(r => SlideBench.Reversals([.. r.Select(x => x.Break ? new Vector3(float.NaN) : x.Elbow)]));

    static int Count(List<List<Step>> runs, Func<Step, bool> which) => runs.Sum(r => r.Count(which));

    static bool Say(Result[] all)
    {
        Console.WriteLine($"\n## 1 coverage: clicks 5 cm apart, looked round for up to {Reach * 100:F0} cm, 5 s later\n| arm or part | spots | on the spot (0.8 cm) | to 5 cm | to 15 cm | further | refused | within 5 cm |\n|---|---|---|---|---|---|---|---|");
        foreach (var r in all) Bins(r.Name, r.Clicks);
        foreach (var g in all[^1].Clicks.GroupBy(c => c.Place).OrderBy(g => g.Key)) Bins(g.Key, [.. g]);

        foreach (var r in all) Console.WriteLine($"{r.Name}: frames until held p50/p90/max {Ps(r.Clicks.Where(c => c.Held).Select(c => (float)c.Frames), 0, .5f, .9f, 1)}, until refused {Ps(r.Clicks.Where(c => !c.Held).Select(c => (float)c.Frames), 0, .5f, .9f, 1)}, slowest frame of each ms {Ps(r.Clicks.Select(c => c.Ms), 1, .5f, .9f, 1)} (sixteen at a time)");

        Console.WriteLine($"\n## 2 drags: up to 30 cm and back, {N(Speed * 100, 0)} cm a second at {N(Fps, 0)} frames, {Rest} frames of rest after each way\n{MotionHead}");
        foreach (var r in all)
        {
            Console.WriteLine(Motion(r.Name, "dragged", r.Drags, x => x.Moving));
            Console.WriteLine(Motion(r.Name, "resting", r.Drags, x => !x.Moving));
        }
        Console.WriteLine("\n| arm | drags | no arm to begin with | elbow reversals | palm to asked spot cm p50/p90/max | held spot to asked spot | palm off where it ends p50/p90/max | let go | over to another arm | by how much mm p50/p90/max |\n|---|---|---|---|---|---|---|---|---|---|");
        foreach (var r in all)
        {
            var moving = r.Drags.SelectMany(d => d).Where(x => !x.Break && x.Moving).ToArray();
            var ends = r.Drags.SelectMany(d => d.Where((x, i) => !x.Break && !x.Moving && i > 0 && (i == d.Count - 1 || d[i + 1].Moving)));
            Console.WriteLine($"| {r.Name} | {r.Drags.Count} | {r.Unheld} | {Reversals(r.Drags)} | {Ps(moving.Select(x => x.Off * 100), 1, .5f, .9f, 1)} | {Ps(moving.Select(x => x.SpotOff * 100), 1, .5f, .9f, 1)} | " +
                $"{Ps(ends.Select(x => x.Off * 100), 1, .5f, .9f, 1)} | {Count(r.Drags, x => x.Break && !x.Switched)} | {Count(r.Drags, x => x.Switched)} | {Ps(r.Drags.SelectMany(d => d).Where(x => x.Switched).Select(x => x.Jump * 1000), 0, .5f, .9f, 1)} |");
        }

        foreach (var r in all)
        {
            float asked = Count(r.Drags, x => !x.Break && x.Moving) * Speed * Tick;
            float Way(Func<Step, Vector3> of, bool moving) => r.Drags.Sum(d => d.Skip(1).Zip(d, (b, a) => a.Break || b.Break || b.Moving != moving ? 0 : Vector3.Distance(of(a), of(b))).Sum()) / asked;
            Console.WriteLine($"{r.Name}: for each metre of the asked spot's the elbow goes {N(Way(x => x.Elbow, true), 2)} m and the wrist {N(Way(x => x.Wrist, true), 2)}, once that rests {N(Way(x => x.Elbow, false), 2)} and " +
                $"{N(Way(x => x.Wrist, false), 2)}, and from arm to arm {N(r.Drags.Sum(d => d.Sum(x => x.Switched ? x.Jump : 0)) / asked, 2)}");
        }

        Console.WriteLine($"\n## 3 held on the moving body\n{MotionHead}");
        foreach (var r in all) Console.WriteLine(Motion(r.Name, "moving body", r.Holds, _ => true));
        foreach (var r in all) Console.WriteLine($"{r.Name}: {r.Holds.Count(h => h.Count > 0)} hands of {r.Holds.Count}, elbow reversals {Reversals(r.Holds)}, let go {Count(r.Holds, x => x.Break && !x.Switched)}, over to another arm {Count(r.Holds, x => x.Switched)}");

        Console.WriteLine("\n## 4 the shown poses\n| arm | poses | past Keep | furthest share of Keep | out of reach | bones off their length by mm, max |\n|---|---|---|---|---|---|");
        bool ok = true;
        foreach (var r in all)
        {
            var poses = r.Clicked.Concat(r.Drags).Concat(r.Holds).SelectMany(d => d).Where(x => !x.Break).ToArray();
            var there = poses.Where(x => x.Reaches).ToArray();
            int past = there.Count(x => x.Keep > 1.0001f), none = poses.Length - there.Length;
            float bones = there.Max(x => x.Bones) * 1000;
            ok &= past == 0 && none == 0 && bones < .1f;
            Console.WriteLine($"| {r.Name} | {poses.Length} | {past} | {N(there.Max(x => x.Keep), 4)} | {none} | {N(bones, 4)} |");
        }
        Console.WriteLine($"{(ok ? "ok  " : "FAIL")} every shown pose inside its joints' limits, in reach, bones as long as they are");
        Console.WriteLine($"\nagainst the mesh: every {DeepEvery}th dragged frame, the end of each rest, and on the moving body one hand in {BodyHands} every {BodyEvery} frames; mm\n| arm | when | what | poses | in the mesh p50/p95/max | over 30 |\n|---|---|---|---|---|---|");
        foreach (var r in all)
            foreach (var (when, d) in new[] { ("dragged", r.Dragged), ("resting", r.Rested), ("moving body", r.Moved) })
                for (int i = 0; i < Deep.Names.Length; i++)
                    Console.WriteLine($"| {r.Name} | {when} | {Deep.Names[i]} | {d.Limbs[i].Count} | {Ps(d.Limbs[i], 1, .5f, .95f, 1)} | {d.Limbs[i].Count(x => x > 30)} |");
        Console.WriteLine("\n| arm | when | palm's point off the mesh mm p50/p95/max | over or under the spot it is held on | beside it |\n|---|---|---|---|---|");
        foreach (var r in all)
            foreach (var (when, d) in new[] { ("dragged", r.Dragged), ("resting", r.Rested), ("moving body", r.Moved) })
                Console.WriteLine($"| {r.Name} | {when} | {Ps(d.Mesh, 1, .5f, .95f, 1)} | {Ps(d.Over, 1, .5f, .95f, 1)} | {Ps(d.Beside, 1, .5f, .95f, 1)} |");

        Console.WriteLine($"\n## 5 cost: queries of every frame, milliseconds of every {TimedEvery}th drag run alone\n| arm | when | queries p50/p99/max | ms p50/p99 | frames timed |\n|---|---|---|---|---|");
        foreach (var r in all)
        {
            foreach (bool moving in new[] { true, false })
            {
                // (the first frame of a drag was not timed)
                var ms = r.Timed.SelectMany(d => d.Skip(1)).Where(x => !x.Break && x.Moving == moving).Select(x => x.Ms).ToArray();
                Console.WriteLine($"| {r.Name} | {(moving ? "dragged" : "resting")} | {Ps(r.Drags.SelectMany(d => d).Where(x => !x.Break && x.Moving == moving).Select(x => (float)x.Queries), 0, .5f, .99f, 1)} | {Ps(ms, 2, .5f, .99f)} | {ms.Length} |");
            }
            Console.WriteLine($"| {r.Name} | moving body | {Ps(r.Holds.SelectMany(d => d).Where(x => !x.Break).Select(x => (float)x.Queries), 0, .5f, .99f, 1)} | - | 0 |");
        }
        return ok;

        static void Bins(string name, List<Click> c)
        {
            int In(float low, float high) => c.Count(x => x.Held && x.End > low && x.End <= high);
            Console.WriteLine($"| {name} | {c.Count} | {In(-1, .008f)} | {In(.008f, .05f)} | {In(.05f, .15f)} | {In(.15f, 99)} | {c.Count(x => !x.Held)} | {In(-1, .05f)} |");
        }
    }

    /// <summary>What the plugin does with a slide: over to another arm on a way round the body, and what is shown of it.</summary>
    sealed class Stage(ArmBench.Scene s)
    {
        static readonly bool Flows = Set("FLOW", 1) > 0;
        readonly ArmFlow flow = new(s.Rig);
        readonly ArmWay way = new(s.Rig);
        readonly Matrix4x4[] model = new Matrix4x4[s.Pose.Model.Length];
        ArmPose? from;
        ArmPose shown;
        int looked;
        float share;
        public ArmPose Came;
        public string Note = "";
        public ArmPose Show(ArmSlide slide)
        {
            var arm = slide.Solver.Pose;
            if (slide.Switched && shown.Reaches)
            {
                way.Release();
                (from, share, looked) = (Flows && ArmFlow.Straight(s.Rig, s.Frame, shown, arm, s.Points, s.Own) ? null : shown, 0, 0);
            }
            var next = arm;
            if (from is { } left)
            {
                s.Pose.Model.CopyTo(model);
                left.Write(s.Rig, s.Frame, model, s.Pose.ModelToWorld);
                var start = s.Rig.Read(model, s.Pose.ModelToWorld);
                if (way.Found || looked >= 10) share += Tick / (way.Found ? Math.Clamp(way.Seconds, .15f, .8f) : .4f);
                else
                {
                    looked++;
                    way.Find(start, model, s.Pose.ModelToWorld, arm, s.Points, s.Own, Math.Max(250 - slide.Queries, 100));
                    if (looked >= 10) way.Take(start, model, s.Pose.ModelToWorld, arm);
                }
                next = share > 0 ? way.Write(MathF.Min(share, 1), start, arm, model, s.Pose.ModelToWorld, Flows ? flow : null, Tick) : Flows ? flow.Next(start, left, Tick) : left;
                if (share >= 1) (from, looked) = (null, 0);
                (Came, Note) = (next, $"{(slide.Switched ? "switched " : "")}way {share:0.00} ");
                return shown = next;
            }
            Came = next;
            Note = slide.Switched ? "switched " : "";
            return shown = Flows ? flow.Next(s.Frame, next, Tick) : next;
        }
    }

    /// <summary>The clicks and drags of a run in the game over again, from the file its script wrote: what was asked for, in model space, every
    /// frame. For each the palm's way to the asked spot, cm, five times a second; ! where no arm holds it, * where it went over to another.</summary>
    public static bool Again(string folder, int frame, string file)
    {
        using var f = Fixture.Load(folder);
        var runs = File.ReadLines(file).Where(l => !l.StartsWith('#')).Select(l => l.Split(',')).GroupBy(l => (Name: l[1], Left: l[2] == "0"))
            .Select(g => (g.Key.Name, g.Key.Left, Rows: g.Select(l => (T: float.Parse(l[0], CultureInfo.InvariantCulture),
                At: new Vector3(float.Parse(l[5], CultureInfo.InvariantCulture), float.Parse(l[6], CultureInfo.InvariantCulture), float.Parse(l[7], CultureInfo.InvariantCulture)))).ToArray())).ToArray();
        ArmBench.Scene[] scenes = [ArmBench.Recorded(f, frame, false), ArmBench.Recorded(f, frame, true)];
        var said = new string[runs.Length];
        var clicks = new (float End, float Held)[runs.Length];
        var lags = new List<float>[runs.Length];
        int over = 0;
        var deep = new List<float>[runs.Length];
        var fingers = new float[runs.Length];
        var joints = new float[runs.Length];
        var late = new List<(float Off, float Least)>();
        var moves = new List<(float Elbow, float Wrist, float Tip)>[runs.Length];
        // A drag and its way back are one, from the hand that the drag before it left.
        Parallel.ForEach(runs.Select((r, i) => (r, i)).Where(x => !x.r.Name.EndsWith("-back") && !x.r.Name.StartsWith("rest")), x =>
        {
            var s = scenes[x.r.Left ? 1 : 0];
            var slide = new ArmSlide(s.Rig) { Reach = Reach };
            ArmAsk Ask(Vector3 at)
            {
                var spot = Vector3.Transform(at, s.Pose.ModelToWorld);
                var facing = Vector3.Normalize(Vector3.TransformNormal(new(at.X, 0, at.Z + .03f), s.Pose.ModelToWorld));
                var near = s.Points.Closest(spot, facing)!.Value;
                var fingers = TurnMost > 0 ? near.At - s.Frame.ToWorld(new(s.Rig.Out * .5f, -.3f, -.1f)) : default; // as the plugin: a way that suits an arm, and how far off it
                return ArmSlide.Laid(s.Points, near.At, near.Way) is { } l ? new(l.At, l.Outward, fingers, TurnMost) : new(near.At, near.Way, fingers, TurnMost);
            }
            bool drag = x.r.Name.StartsWith("drag");
            var stage = new Stage(s);
            ArmPose was = default, before = default;
            var first = Ask(x.r.Rows[0].At);
            float took = 0;
            for (; took < 1.4f && Update(s, slide, s.Frame, first, out _) != ArmState.Held; took += Tick) { }
            if (drag) for (int k = 0; k < Fps; k++) slide.Update(s.Frame, first, s.Points, s.Own, Tick);
            for (int i = x.i; i < runs.Length && (i == x.i || drag && (runs[i].Name.EndsWith("-back") || runs[i].Name.StartsWith("rest"))); i++)
            {
                var rows = runs[i].Rows;
                lags[i] = [];
                moves[i] = [];
                deep[i] = [];
                var line = new System.Text.StringBuilder();
                int k = 0, n = 0;
                bool went = false;
                for (float t = 0; t <= rows[^1].T - rows[0].T; t += Tick, n++)
                {
                    while (k + 1 < rows.Length && rows[k + 1].T - rows[0].T <= t) k++;
                    var ask = Ask(rows[k].At);
                    bool held = Update(s, slide, s.Frame, ask, out _) == ArmState.Held;
                    if (slide.Switched) { went = true; Interlocked.Increment(ref over); }
                    if (slide.Switched && Set("JUMPS", 0) > 0) Console.WriteLine($"  {runs[i].Name} {(runs[i].Left ? "left" : "right")} {t:0.00} s: over, elbow {Vector3.Distance(slide.Left.ElbowAt, slide.Solver.Pose.ElbowAt) * 1000:0} wrist {Vector3.Distance(slide.Left.WristAt, slide.Solver.Pose.WristAt) * 1000:0} mm, off {Vector3.Distance(slide.Spot, ask.Spot) * 1000:0}, lift {slide.Left.Setting.Lift * 1000:0} to {slide.Solver.Pose.Setting.Lift * 1000:0}, room to {slide.Solver.Room * 1000:0.0}");
                    var shown = held ? stage.Show(slide) : default;
                    if (shown.Reaches && was.Reaches && before.Reaches)
                        moves[i].Add(((shown.ElbowAt - 2 * was.ElbowAt + before.ElbowAt).Length() * 1000 / Same, (shown.WristAt - 2 * was.WristAt + before.WristAt).Length() * 1000 / Same,
                            2 * MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(was.Hand, shown.Hand)))) / ArmRig.Degree * 60 / Fps));
                    if (Set("JUMPS", 0) > 0 && moves[i].Count > 0 && MathF.Max(moves[i][^1].Elbow, moves[i][^1].Wrist) > Set("JUMPS", 0))
                        Console.WriteLine($"  {runs[i].Name} {(runs[i].Left ? "left" : "right")} {t:0.00} s: change elbow {moves[i][^1].Elbow:0} wrist {moves[i][^1].Wrist:0}, step elbow {Vector3.Distance(was.ElbowAt, shown.ElbowAt) * 1000:0} wrist {Vector3.Distance(was.WristAt, shown.WristAt) * 1000:0}, off what came elbow {Vector3.Distance(stage.Came.ElbowAt, shown.ElbowAt) * 1000:0} wrist {Vector3.Distance(stage.Came.WristAt, shown.WristAt) * 1000:0}, limits came {ArmLimits.Keep(stage.Came.Angles).Most:0.00} shown {ArmLimits.Keep(shown.Angles).Most:0.00} {stage.Note}");
                    if (shown.Reaches) joints[i] = MathF.Max(joints[i], ArmLimits.Keep(shown.Angles).Most);
                    if (shown.Reaches && was.Reaches) for (int q = 0; q < ArmRig.Fingers; q++) fingers[i] = MathF.Max(fingers[i], Vector2.Distance(shown.Grip[q], was.Grip[q]) * Fps / 60);
                    if (shown.Reaches && n % 3 == 0)
                    {
                        Vector3 e = s.Frame.ToWorld(shown.ElbowAt), h = s.Frame.ToWorld(shown.WristAt), u = s.Frame.ToWorld(shown.ShoulderAt);
                        deep[i].Add(1000 * MathF.Max(0, -MathF.Min(s.Truth.Gap(new(Vector3.Lerp(u, e, .35f), e, .03f, .03f), 0), s.Truth.Gap(new(e, Vector3.Lerp(e, h, .8f), .025f, .025f), 0))));
                    }
                    (before, was) = (was, shown);
                    float off = held ? Vector3.Distance(s.Frame.ToWorld(PalmOf(s.Rig, s.Frame, shown)), ask.Spot) * 100 : float.NaN;
                    lags[i].Add(off);
                    if (n % (int)(Fps / 5) != 0) continue;
                    line.Append(held ? N(off, 0) : "!");
                    if (Best && drag && float.IsFinite(off))
                    {
                        // A hand that clicks there and stays: what is out of an arm's reach, and what is only late.
                        var other = new ArmSlide(s.Rig) { Reach = Reach };
                        for (int c = 0; c < 4 * Fps; c++) other.Update(s.Frame, ask, s.Points, s.Own, Tick);
                        float least = other.Solver.State == ArmState.Held ? Vector3.Distance(s.Frame.ToWorld(PalmOf(s.Rig, s.Frame, other.Solver.Pose)), ask.Spot) * 100 : float.NaN;
                        line.Append('/').Append(N(least, 0));
                        lock (late) late.Add((off, least));
                    }
                    line.Append(went ? "* " : " ");
                    went = false;
                }
                said[i] = line.ToString();
                clicks[i] = (lags[i][^(1 + (int)(.1f * Fps))], took); // (the last row of a click has the next one's spot)
            }
        });
        for (int i = 0; i < runs.Length; i++)
            if (!runs[i].Name.StartsWith("click")) Console.WriteLine($"{runs[i].Name,-18} {(runs[i].Left ? "left " : "right")} {said[i]}");
        Console.WriteLine(string.Join(" | ", runs.Select((r, i) => (r, i)).Where(x => x.r.Name.StartsWith("click")).Select(x => $"{x.r.Name[5..]} {N(clicks[x.i].End)} in {N(clicks[x.i].Held, 2)} s")));
        var ends = runs.Select((r, i) => (r, i)).Where(x => x.r.Name.StartsWith("click")).Select(x => clicks[x.i].End).ToArray();
        var moving = runs.Select((r, i) => (r, i)).Where(x => x.r.Name.StartsWith("drag")).SelectMany(x => lags[x.i]).ToArray();
        Console.WriteLine($"clicks: {ends.Count(float.IsFinite)} of {ends.Length} held, cm to the spot p50/p90/max {Ps(ends.Where(float.IsFinite), 1, .5f, .9f, 1)}, within 5: {ends.Count(e => e <= 5)}");
        Console.WriteLine($"drags: not held {Share(moving.Count(float.IsNaN), moving.Length)}, cm to the spot p50/p75/p90 {Ps(moving.Where(float.IsFinite), 1, .5f, .75f, .9f)}, over to another arm {over}");
        if (Best) Console.WriteLine($"  a hand that stays there p50/p75/p90 {Ps(late.Select(l => l.Least), 1, .5f, .75f, .9f)}, further off than that {Ps(late.Select(l => l.Off - l.Least), 1, .1f, .5f, .75f, .9f)}");
        var depths = runs.Select((r, i) => (r, i)).Where(x => !x.r.Name.StartsWith("click")).SelectMany(x => deep[x.i]).ToArray();
        Console.WriteLine($"as shown, arm in the body mm p50/p75/p90/p95/max {Ps(depths, 0, .5f, .75f, .9f, .95f, 1)}, over 30 {Share(depths.Count(d => d > 30), depths.Length)}, over 60 {Share(depths.Count(d => d > 60), depths.Length)}");
        var all = runs.Select((r, i) => (r, i)).Where(x => !x.r.Name.StartsWith("click")).SelectMany(x => moves[x.i]).ToArray();
        Console.WriteLine($"as shown, change of motion mm a frame over 5: elbow {Share(all.Count(m => m.Elbow > 5), all.Length)}, wrist {Share(all.Count(m => m.Wrist > 5), all.Length)}; elbow p99/max {Ps(all.Select(m => m.Elbow), 1, .99f, 1)}, wrist {Ps(all.Select(m => m.Wrist), 1, .99f, 1)}, hand deg a frame {Ps(all.Select(m => m.Tip), 1, .99f, 1)}, a finger at most {N(fingers.Max())}, joints at most {N(joints.Max(), 2)}");
        return true;
    }

    /// <summary>How deep the arms of a run in the game were in the body, from the joints its script wrote: limbs of the same thickness for
    /// every arm there is to compare.</summary>
    public static bool Deeps(string folder, int frame, string file)
    {
        using var f = Fixture.Load(folder);
        ArmBench.Scene[] scenes = [ArmBench.Recorded(f, frame, false), ArmBench.Recorded(f, frame, true)];
        List<float> upper = [], fore = [], arm = [];
        int n = 0;
        foreach (var l in File.ReadLines(file).Where(l => !l.StartsWith('#')).Select(l => l.Split(',')).Where(l => l[3] == "held" && l[4] == "1.000"))
        {
            if (n++ % 6 != 0) continue;
            var s = scenes[l[2] == "0" ? 1 : 0];
            Vector3 At(int k) => Vector3.Transform(new Vector3(float.Parse(l[k], CultureInfo.InvariantCulture), float.Parse(l[k + 1], CultureInfo.InvariantCulture), float.Parse(l[k + 2], CultureInfo.InvariantCulture)), s.Pose.ModelToWorld);
            var (shoulder, elbow, wrist) = (At(11), At(14), At(17));
            // (not the first third of the upper arm: that is the shoulder)
            float u = MathF.Max(0, -s.Truth.Gap(new(Vector3.Lerp(shoulder, elbow, .35f), elbow, .03f, .03f), 0)) * 1000, w = MathF.Max(0, -s.Truth.Gap(new(elbow, Vector3.Lerp(elbow, wrist, .8f), .025f, .025f), 0)) * 1000;
            upper.Add(u);
            fore.Add(w);
            arm.Add(MathF.Max(u, w));
        }
        foreach (var (name, v) in new[] { ("upper arm", upper), ("forearm", fore), ("deeper of them", arm) })
            Console.WriteLine($"{name}: in the body mm p50/p75/p90/p95/max {Ps(v, 0, .5f, .75f, .9f, .95f, 1)}, over 30 {Share(v.Count(x => x > 30), v.Count)}, over 60 {Share(v.Count(x => x > 60), v.Count)}");
        return true;
    }

    /// <summary>What one search of the solver costs for spots all over the body, and how deep the arms are that it finds.</summary>
    public static bool Searches(string folder, int frame)
    {
        using var f = Fixture.Load(folder);
        foreach (bool left in new[] { false, true })
        {
            var s = ArmBench.Recorded(f, frame, left);
            var all = ArmBench.Spots(s, .05f).AsParallel().AsOrdered().Select(spot =>
            {
                var ask = TurnMost > 0 ? spot with { Fingers = spot.Spot - s.Frame.ToWorld(new(s.Rig.Out * .5f, -.3f, -.1f)), TurnMost = TurnMost } : spot;
                var solver = new ArmSolver(s.Rig);
                int turns = solver.Reachable(s.Frame, ask, true), spent = 0;
                if (turns == 0) return (State: ArmState.None, All: 0, Room: 0f);
                solver.Turned = turns;
                ArmState state;
                do
                {
                    state = solver.Update(s.Frame, ask, s.Points, s.Own, Tick);
                    spent += solver.Queries;
                } while (state == ArmState.Searching);
                return (State: state, All: spent, solver.Room);
            }).ToArray();
            Console.WriteLine($"{(left ? "left" : "right")}: {all.Length} spots, no arm by the joints {all.Count(a => a.State == ArmState.None)}");
            foreach (var state in new[] { ArmState.Held, ArmState.Refused })
            {
                var of = all.Where(a => a.State == state).ToArray();
                Console.WriteLine($"  {state} {of.Length}: queries p50/p75/p90/max {Ps(of.Select(a => (float)a.All), 0, .5f, .75f, .9f, 1)}"
                    + (state == ArmState.Held ? $", depth mm p50/p90/max {Ps(of.Select(a => MathF.Max(-a.Room, 0) * 1000), 0, .5f, .9f, 1)}" : ""));
            }
        }
        return true;
    }

    public static bool Table(string folder, int frame, string side)
    {
        using var f = Fixture.Load(folder);
        List<Result> all = [];
        foreach (bool left in new[] { false, true })
        {
            if (side == (left ? "right" : "left")) continue;
            var clock = Stopwatch.StartNew();
            string times = "";
            void Lap(string what)
            {
                times += $", {what} {clock.Elapsed.TotalSeconds:F0} s";
                clock.Restart();
            }
            var r = new Result { Name = left ? "left" : "right" };
            var s = ArmBench.Recorded(f, frame, left);
            // By the search under test: once it holds other spots, the drags and the hands on the moving body are others too.
            var held = ArmBench.Spots(s, .06f).AsParallel().AsOrdered().Where(a => ArmBench.Find(s, a).State == ArmState.Held).ToArray();
            Lap("made");
            Cover(s, r);
            Lap("coverage");
            Drags(s, held, r);
            Lap("drags");
            Moving(f, frame, left, s, held, r);
            Lap("moving body");
            Console.WriteLine($"{r.Name} arm, frame {frame} of {f.Frames.Count}: {held.Length} spots 6 cm apart to begin at{times}");
            all.Add(r);
        }
        if (all.Count > 1)
        {
            var both = new Result { Name = "both" };
            foreach (var r in all) both.Add(r);
            all.Add(both);
        }
        return Say([.. all]);
    }
}
