using Ape;
using Ape.Fixtures;
using System.Numerics;

// `-- way <recording> [frame]`: a hand on its way from the animated arm to a held one, and from hands anywhere else on the body,
// measured on the mesh itself, next to bones blended straight over.
static class WayBench
{
    static bool Measure(ArmBench.Scene s, float apart)
    {
        var rig = s.Rig;
        var held = ArmBench.Spots(s, apart).AsParallel().AsOrdered().Select(ask =>
        {
            var solver = new ArmSolver(rig);
            ArmState state;
            do state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
            while (state == ArmState.Searching);
            for (int k = 0; k < 60 && state == ArmState.Held; k++) state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
            return (ask, state, solver.Pose);
        }).Where(h => h.state == ArmState.Held).ToArray();
        // From the animation's own arm (-1), from one free at the side as the skeleton rests (-2), and from three held ones: a hand in
        // front, beside or behind.
        var starts = new List<(int To, int From)>();
        for (int i = 0; i < held.Length; i++)
        {
            starts.Add((i, -1));
            starts.Add((i, -2));
            for (int k = 1; k < 4; k++) starts.Add((i, (i + k * held.Length / 4) % held.Length));
        }
        var rows = new (float New, float Old, float Excess, float Step, float Ends, int Queries, float Seconds, float Travel, float Change, string Place)[starts.Count];
        Parallel.For(0, starts.Count, i =>
        {
            var (to, from) = starts[i];
            var model = s.Pose.Model.ToArray();
            if (from >= 0) held[from].Pose.Write(rig, s.Frame, model, s.Pose.ModelToWorld);
            else if (from == -2) Rest(rig, model);
            var frame = rig.Read(model, s.Pose.ModelToWorld);
            if (!frame.IsValid) throw new InvalidOperationException("the start is no pose");
            var way = new ArmWay(rig);
            int queries = 0;
            while (!way.Find(frame, model, s.Pose.ModelToWorld, held[to].Pose, s.Points, s.Own)) queries += way.Queries;
            queries += way.Queries;
            var start = ArmPose.Of(rig, frame, model, s.Pose.ModelToWorld);
            // As deep as either end has it, it may be.
            var least = Gaps(start).Zip(Gaps(held[to].Pose), MathF.Min).ToArray();
            float past = 0, old = 0, step = 0;
            var last = start;
            var end = model.ToArray();
            held[to].Pose.Write(rig, frame, end, s.Pose.ModelToWorld);
            for (int k = 1; k <= 20; k++)
            {
                float t = k / 20f;
                var now = model.ToArray();
                way.Write(t, frame, held[to].Pose, now, s.Pose.ModelToWorld);
                var pose = ArmPose.Of(rig, frame, now, s.Pose.ModelToWorld);
                past = MathF.Max(past, Deeper(pose, least));
                step = MathF.Max(step, Vector3.Distance(pose.ElbowAt, last.ElbowAt));
                last = pose;
                old = MathF.Max(old, Deeper(ArmPose.Of(rig, frame, Blended(rig, model, end, t), s.Pose.ModelToWorld), least));
            }
            // As it is shown, 60 frames a second in the time it asks for, but no more than a second.
            var flow = new ArmFlow(rig);
            float takes = Math.Clamp(way.Seconds, .15f, 1), travel = 0, change = 0;
            for (int k = 0; k < 5; k++) flow.Next(frame, start, 1 / 60f);
            var (was, before) = (start, start);
            for (int k = 1; k <= 60 * takes + 10; k++)
            {
                var now = model.ToArray();
                var pose = way.Write(MathF.Min(1, k / (60 * takes)), frame, held[to].Pose, now, s.Pose.ModelToWorld, flow, 1 / 60f);
                travel += Vector3.Distance(pose.ElbowAt, was.ElbowAt);
                change = MathF.Max(change, MathF.Max((pose.ElbowAt - 2 * was.ElbowAt + before.ElbowAt).Length(), (pose.WristAt - 2 * was.WristAt + before.WristAt).Length()));
                (before, was) = (was, pose);
            }
            var tiny = model.ToArray();
            way.Write(1e-4f, frame, held[to].Pose, tiny, s.Pose.ModelToWorld);
            float ends = 0;
            for (int b = 0; b < tiny.Length; b++)
                ends = MathF.Max(ends, MathF.Max(Vector3.Distance(tiny[b].Translation, model[b].Translation),
                    .1f * 2 * MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(ArmRig.Turn(tiny[b]), ArmRig.Turn(model[b])))))));
            rows[i] = (past * 1000, old * 1000, way.Excess * 1000, step * 1000, ends * 1000, queries, way.Seconds, travel, change * 1000, $"{(from == -1 ? "animation" : from == -2 ? "side" : ArmBench.Place(s, held[from].ask))} to {ArmBench.Place(s, held[to].ask)}");
        });
        bool ok = true;
        foreach (int kind in new[] { -1, -2, 0 })
        {
            var r = rows.Where((_, i) => Math.Min(starts[i].From, 0) == kind).ToArray();
            int clean = r.Count(x => x.New <= 3), before = r.Count(x => x.Old <= 3);
            bool good = clean >= r.Length * (kind < 0 ? .9f : .8f) && r.Max(x => x.Ends) < 2 && r.Count(x => x.Step > 200) <= r.Length * .05f;
            ok &= good;
            Console.WriteLine($"  {(good ? "ok  " : "FAIL")} {s.Name}, {(rig.Left ? "left" : "right")}, {(kind == -1 ? "from the animated arm" : kind == -2 ? "from an arm at the side" : "from a hand elsewhere")}: {clean} of {r.Length} ways stay within 3 mm of what is allowed (blended straight over: {before})");
            Console.WriteLine($"  way   deeper than allowed p50 {ArmBench.Pick(r.Select(x => x.New), .5f):F0} p90 {ArmBench.Pick(r.Select(x => x.New), .9f):F0} max {r.Max(x => x.New):F0} mm; blended p50 {ArmBench.Pick(r.Select(x => x.Old), .5f):F0} p90 {ArmBench.Pick(r.Select(x => x.Old), .9f):F0} max {r.Max(x => x.Old):F0} mm; " +
                $"no way found {r.Count(x => x.Excess > 0)}; queries p50 {ArmBench.Pick(r.Select(x => (float)x.Queries), .5f):F0} max {r.Max(x => x.Queries)}; elbow p50 {ArmBench.Pick(r.Select(x => x.Step), .5f):F0} p90 {ArmBench.Pick(r.Select(x => x.Step), .9f):F0} max {r.Max(x => x.Step):F0} mm in a 20th of the way, over 200 in {r.Count(x => x.Step > 200)}; at its start off by {r.Max(x => x.Ends):F2} mm");
            Console.WriteLine($"  way   takes p50 {ArmBench.Pick(r.Select(x => x.Seconds), .5f):F2} p90 {ArmBench.Pick(r.Select(x => x.Seconds), .9f):F2} max {r.Max(x => x.Seconds):F2} s, longer than 1 s {r.Count(x => x.Seconds > 1)}; " +
                $"elbow goes p50 {ArmBench.Pick(r.Select(x => x.Travel), .5f):F2} p90 {ArmBench.Pick(r.Select(x => x.Travel), .9f):F2} max {r.Max(x => x.Travel):F2} m; " +
                $"steps change by p50 {ArmBench.Pick(r.Select(x => x.Change), .5f):F1} p90 {ArmBench.Pick(r.Select(x => x.Change), .9f):F1} max {r.Max(x => x.Change):F1} mm a frame, more than 6 mm {r.Count(x => x.Change > 6)}");
            foreach (var x in r.OrderByDescending(x => x.Change).Take(5)) Console.WriteLine($"  way     steps change by {x.Change:F1} mm, {x.Seconds:F2} s, elbow {x.Travel:F2} m: {x.Place}");
            foreach (var x in r.Where(x => x.New > 3).OrderByDescending(x => x.New).Take(8)) Console.WriteLine($"  way     {x.New:F0} mm (told {x.Excess:F0}): {x.Place}");
        }
        return ok;

        float[] Gaps(ArmPose p) => [.. Limbs(p).Select(l => s.Truth.Gap(l.Sweep, .1f) + l.Press)];

        // The arm may press in less on its way than a held one.
        IEnumerable<(Sweep Sweep, float Press)> Limbs(ArmPose p) => ArmBench.Limbs(s, p).Select((l, i) =>
            (l.Sweep, i switch { 0 => ArmSolver.UpperPress + ArmWay.Soft, 1 => ArmSolver.ForePress + ArmWay.Soft, 2 => ArmSolver.WristPress + ArmWay.Soft, _ => l.Press }));

        // Past the press-in allowed, and past how deep that limb is at either end.
        float Deeper(ArmPose p, float[] least)
        {
            float past = 0;
            int limb = 0;
            // The fingers are left out: an ArmPose read from bones counts them as flat.
            foreach (var (sweep, press) in Limbs(p).Take(3 + ArmRig.PalmLimbs))
                past = MathF.Max(past, MathF.Min(0, least[limb++]) - s.Truth.Gap(sweep, press) - press);
            return past;
        }
    }

    // The arm as the skeleton rests, on the shoulder as it is.
    static void Rest(ArmRig rig, Matrix4x4[] model)
    {
        var bones = rig.Body.Bones;
        foreach (int b in Enumerable.Range(0, model.Length).Where(b => rig.Carrier[b] >= 0).OrderBy(Depth))
        {
            Matrix4x4.Invert(bones[bones[b].Parent].Reference, out var parent);
            model[b] = bones[b].Reference * parent * model[bones[b].Parent];
            (model[b].M14, model[b].M24, model[b].M34, model[b].M44) = (0, 0, 0, 1);
        }

        int Depth(int bone) => rig.Body.Bones[bone].Parent is var parent && parent < 0 ? 0 : 1 + Depth(parent);
    }

    // As the caller did it: every bone's turn and place against its parent, blended.
    static Matrix4x4[] Blended(ArmRig rig, Matrix4x4[] from, Matrix4x4[] to, float t)
    {
        var now = from.ToArray();
        foreach (int b in new[] { rig.Collar, rig.Upper, rig.Fore, rig.Hand })
        {
            int parent = rig.Body.Bones[b].Parent;
            var (a, turnA) = Against(from, b, parent);
            var (z, turnZ) = Against(to, b, parent);
            var up = ArmRig.Turn(now[parent]);
            now[b] = Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(up * Quaternion.Slerp(turnA, turnZ, t))) *
                Matrix4x4.CreateTranslation(now[parent].Translation + Vector3.Transform(Vector3.Lerp(a, z, t), up));
        }
        return now;

        static (Vector3, Quaternion) Against(Matrix4x4[] m, int b, int parent)
        {
            var back = Quaternion.Conjugate(ArmRig.Turn(m[parent]));
            return (Vector3.Transform(m[b].Translation - m[parent].Translation, back), back * ArmRig.Turn(m[b]));
        }
    }

    public static bool Table(string folder, int frame)
    {
        using var f = Fixture.Load(folder);
        return Measure(ArmBench.Recorded(f, frame, false), .08f) & Measure(ArmBench.Recorded(f, frame, true), .08f);
    }
}
