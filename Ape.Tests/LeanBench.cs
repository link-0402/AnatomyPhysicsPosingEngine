using Ape;
using Ape.Fixtures;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Numerics;

// `-- lean <recording> [cm] [right|left]`: the front of somebody who stands before the one whose hand it is. Which spots an arm
// holds upright, which with the trunk leaned as ArmLean says, and whether that arm is there once it has leaned, both moving. One held more than
// Beside from its spot upright is leaned for too, as the plugin does.
static class LeanBench
{
    const float Tick = 1 / 60f, Speed = 45, Beside = .025f; // degrees a second, metres
    static int uprightAll, leanedAll, cameAll, lostAll, badAll, truths;

    /// <summary>The bones of the face, hair and ears have no parent in a recording: they go with the head.</summary>
    static int[] Hung(BodyData data, Matrix4x4[] model)
    {
        int Find(string name) => Enumerable.Range(0, data.Bones.Length).First(b => data.Bones[b].Name == name);
        int head = Find("j_kao"), hips = Find("j_kosi");
        return [.. Enumerable.Range(0, model.Length).Select(b => data.Bones[b].Parent < 0 && b > 0
            && Vector3.Distance(model[b].Translation, model[head].Translation) < Vector3.Distance(model[b].Translation, model[hips].Translation) ? head : -1)];
    }

    sealed class Kit(BodySnapshot snap, ArmRig rig)
    {
        public readonly ArmLean Lean = new(snap, rig);
        public readonly ClearanceFrame Live = new(snap);
        PointSurface? points;
        public PointSurface Points => points ??= new(Live.Snapshot);
    }

    public static bool Table(string folder, string only, string arm)
    {
        using var f = Fixture.Load(folder);
        var (holder, data) = ArmBench.Holder(f);
        foreach (int cm in only.Length > 0 ? [int.Parse(only)] : new[] { 35, 45, 55, 65 })
            foreach (bool left in new[] { false, true })
                if (arm != (left ? "right" : "left")) One(f, holder, data, cm, left);
        // They can step out of reach, or into the arm. A few spots of one distance are too few to judge by.
        bool ok = leanedAll > 0 && cameAll >= leanedAll * .8f && lostAll <= Math.Max(1, leanedAll * .1f) && badAll <= Math.Max(1, truths * .01f);
        Console.WriteLine($"over all of them: {uprightAll} held upright, {leanedAll} more by a lean, {cameAll} of those once leaned, let go {lostAll}, in a body {badAll} of {truths} arms");
        Console.WriteLine(ok ? "lean: all checks passed" : "lean: FAILED");
        return ok;
    }

    static void One(Fixture f, FixtureBody holder, BodyData data, int cm, bool left)
    {
        var stand = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, cm / 100f);
        PoseInput[] At(int t) => PairBench.At(f, holder, data, stand, t);
        var first = At(0);
        BodySnapshot Snap() => new(PairBench.Posed(data, first[0]), PairBench.Posed(data, first[1]));
        var s = ArmBench.Make($"lean {cm} cm", Snap(), data, left, touched: 1);
        var hung = Hung(data, first[0].Model);
        var asks = ArmBench.Spots(s, .05f).Where(a => ArmBench.Place(s, a) is var p && p.Contains(" front ") && !p.StartsWith("thigh")).ToArray();
        var places = asks.Select(a => ArmBench.Place(s, a)).ToArray();
        var anchors = asks.Select(a => s.Points.Anchor(a.Spot, a.Outward)).ToArray();
        var upright = new bool[asks.Length];
        var beside = new float[asks.Length]; // metres the palm is off its spot, upright and then leaned
        Parallel.For(0, asks.Length, i =>
        {
            // As a click does it: the spot, or the nearest one within 5 cm.
            var slide = new ArmSlide(s.Rig);
            ArmState state;
            do state = slide.Update(s.Frame, asks[i], s.Points, s.Own, Tick);
            while (state == ArmState.Searching);
            if (state == ArmState.Held) slide.Settle(s.Frame, asks[i], s.Points, s.Own, 1, 3000);
            upright[i] = state == ArmState.Held && (beside[i] = Vector3.Distance(slide.Spot, asks[i].Spot)) <= Beside;
        });
        int off = beside.Count(b => b > Beside);
        var todo = Enumerable.Range(0, asks.Length).Where(i => !upright[i]).ToArray();
        var found = new TrunkLean?[asks.Length];
        var took = new float[asks.Length];
        var straight = new float[asks.Length];
        int came = 0, lost = 0, bad = 0;
        var calls = new ConcurrentBag<float>();
        var kits = new ConcurrentBag<Kit>();
        // Not on every core: the times are to be those of a thread that isn't crowded.
        Parallel.For(0, todo.Length, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount / 3) }, () => new Kit(Snap(), s.Rig), (n, _, kit) =>
        {
            int i = todo[n];
            var clock = Stopwatch.StartNew();
            found[i] = kit.Lean.Find(first, [new(0, asks[i])], default, hung);
            took[i] = (float)clock.Elapsed.TotalMilliseconds;
            if (found[i] is not { } goal) return kit;

            // Both move, the trunk goes there, then the hand is looked for as after a click.
            var slide = new ArmSlide(s.Rig);
            float share = 0;
            int searched = 0, held = 0;
            float away = float.NaN, stretch = 0;
            for (int t = 0; t < 420; t++)
            {
                var now = At(t);
                share = MathF.Min(1, share + Speed * Tick / MathF.Max(goal.Size, 1));
                kit.Lean.Apply(goal * share, now[0].Model, hung);
                if (share < 1) continue;
                kit.Live.Bind(now);
                kit.Points.Rebind(s.Own);
                if (kit.Points.Where(anchors[i]) is not { } spot) continue;
                var frame = s.Rig.Read(now[0].Model, kit.Live.Snapshot.Bodies[0].ModelToWorld);
                var state = slide.Update(frame, new(spot.At, spot.Facing), kit.Points, s.Own, Tick);
                if (state == ArmState.Refused) break;
                if (state == ArmState.Lost)
                {
                    Interlocked.Increment(ref lost);
                    break;
                }
                if (state == ArmState.Searching)
                {
                    searched++;
                    continue;
                }
                if (held++ == 0) calls.Add(searched);
                away = Vector3.Distance(slide.Spot, spot.At);
                var (shoulder, elbow, wrist) = slide.Solver.Pose.Joints(frame);
                stretch = Vector3.Distance(shoulder, wrist) / (Vector3.Distance(shoulder, elbow) + Vector3.Distance(elbow, wrist));
                if (held % 90 != 1) continue;
                var truth = new ArmBench.Bare(kit.Live.Snapshot.Bodies[0], left ? ArmBench.LeftArm : ArmBench.RightArm, kit.Live.Snapshot.Bodies[1]);
                if (ArmBench.Limbs(s, slide.Solver.Pose, frame).Min(l => truth.Gap(l.Sweep, l.Press, true) + l.Press) < -.002f) Interlocked.Increment(ref bad);
                Interlocked.Increment(ref truths);
            }
            if (held > 0) Interlocked.Increment(ref came);
            (beside[i], straight[i]) = (away, stretch);
            return kit;
        }, kits.Add);
        int leaned = found.Count(x => x != null);
        (uprightAll, leanedAll, cameAll, lostAll, badAll) = (uprightAll + upright.Count(x => x), leanedAll + leaned, cameAll + came, lostAll + lost, badAll + bad);
        var times = todo.Where(i => found[i] != null).Select(i => took[i]).ToList();
        var never = todo.Where(i => found[i] == null).Select(i => took[i]).ToList();
        Console.WriteLine($"{cm} cm, {(left ? "left" : "right")} arm: {asks.Length} spots on their front, upright {upright.Count(x => x)} held, {leaned} more by a lean; " +
            $"of those {came} held once leaned with both moving, after {ArmBench.Pick(calls, .5f):F0} calls, let go {lost}, arms in a body {bad}; ms to find p50 {ArmBench.Pick(times, .5f):F0} p90 {ArmBench.Pick(times, .9f):F0} max {ArmBench.Pick(times, 1):F0}, to know there is none p50 {ArmBench.Pick(never, .5f):F0} max {ArmBench.Pick(never, 1):F0}");
        var ends = todo.Where(i => found[i] != null && float.IsFinite(beside[i])).ToArray();
        Console.WriteLine($"       {off} of those held upright were beside their spot. Once leaned the palm is off it by mm p50 {ArmBench.Pick([.. ends.Select(i => beside[i] * 1000)], .5f):F0} p90 {ArmBench.Pick([.. ends.Select(i => beside[i] * 1000)], .9f):F0} " +
            $"max {ArmBench.Pick([.. ends.Select(i => beside[i] * 1000)], 1):F0}, over {Beside * 1000:F0}: {ends.Count(i => beside[i] > Beside)} (mm/stretch: {string.Join(' ', ends.Where(i => beside[i] > Beside).Select(i => $"{beside[i] * 1000:F0}/{straight[i]:F3}"))}); lean p50 {ArmBench.Pick([.. ends.Select(i => found[i]!.Value.Size)], .5f):F0} deg");
        // Forward / turned to the arm's own side / over to it.
        foreach (var g in Enumerable.Range(0, asks.Length).GroupBy(i => places[i]).OrderBy(g => g.Key))
            Console.WriteLine($"       {g.Key}: {g.Count()}, upright {g.Count(i => upright[i])}, leaned {g.Count(i => found[i] != null)}: " +
                string.Join(" ", g.Where(i => found[i] != null).Select(i => $"{found[i]!.Value.Pitch}/{found[i]!.Value.Yaw * s.Rig.Out}/{found[i]!.Value.Roll * s.Rig.Out}")));
    }
}
