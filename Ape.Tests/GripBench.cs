using Ape;
using Ape.Fixtures;
using System.Numerics;

// `-- grip <recording> [frame] [cm]` and `-- gripoutfits <folder> [names]`: how a held hand lies on the skin, measured on the mesh itself: on one's
// own, or on somebody who stands so far before one.
static class GripBench
{
    static bool Measure(ArmBench.Scene s, float apart, bool detail, ArmAsk[]? asked = null)
    {
        var spots = asked ?? ArmBench.Spots(s, apart);
        var rig = s.Rig;
        var rows = new (string Place, ArmSetting Set, Grip Grip, float Palm, float[] Fingers, bool[] Reach, float Deepest)?[spots.Length];
        Parallel.For(0, spots.Length, i =>
        {
            var solver = new ArmSolver(rig);
            ArmState state;
            do state = solver.Update(s.Frame, spots[i], s.Points, s.Own, 1 / 60f);
            while (state == ArmState.Searching);
            // While the fingers close nothing may go in either.
            float deepest = 0;
            for (int k = 0; k < 180 && state == ArmState.Held; k++)
            {
                if (k % 10 == 0) deepest = MathF.Min(deepest, ArmBench.HandSweeps(s, solver.Pose.WristAt, solver.Pose.Hand, solver.Pose.Grip).Min(l => s.Truth.Gap(l, .003f)));
                state = solver.Update(s.Frame, spots[i], s.Points, s.Own, 1 / 60f);
            }
            if (state != ArmState.Held) return;
            var p = solver.Pose;
            var limbs = ArmBench.HandSweeps(s, p.WristAt, p.Hand, p.Grip).Select(l => s.Truth.Gap(l, 0) * 1000).ToArray();
            rows[i] = (ArmBench.Place(s, spots[i]), p.Setting, p.Grip, limbs.Take(ArmRig.PalmLimbs).Min(),
                [.. Enumerable.Range(0, ArmRig.Fingers).Select(f => MathF.Min(limbs[ArmRig.PalmLimbs + f * 2], limbs[ArmRig.PalmLimbs + f * 2 + 1]))],
                [.. Enumerable.Range(0, ArmRig.Fingers).Select(solver.Reaches)], MathF.Min(deepest * 1000, limbs.Min()));
        });
        var held = rows.Where(r => r != null).Select(r => r!.Value).ToArray();
        Console.WriteLine($"{s.Name}, {(rig.Left ? "left" : "right")}: {held.Length} of {spots.Length} held; finger radii " +
            string.Join(" ", Enumerable.Range(0, ArmRig.Fingers).Select(f => $"{rig.FingerLimbs[f * 2].RadiusA * 1000:F1}/{rig.FingerLimbs[f * 2 + 1].RadiusB * 1000:F1}")) + " mm");
        Line("lift", held.Select(h => h.Set.Lift * 1000));
        Line("tipped", held.Select(h => new Vector2(h.Set.Pitch, h.Set.Rock).Length()));
        Line("palm to mesh", held.Select(h => h.Palm));
        // Nothing hangs and nothing is sunk in: the palm touches, and so do four of the fingers.
        int hangs = held.Count(h => h.Palm > 3), sunk = held.Count(h => h.Palm < -5 || h.Fingers.Min() < -3), loose = held.Count(h => h.Fingers.Count(g => g <= 3) < 4);
        Console.WriteLine($"  lies cleanly {held.Count(h => h.Palm is <= 3 and >= -5 && h.Fingers.Min() >= -3 && h.Fingers.Count(g => g <= 3) >= 4)} of {held.Length}; the palm hangs {hangs}, sunk in {sunk}, two fingers off {loose}");
        var four = held.SelectMany(h => Enumerable.Range(0, 4).Select(f => (Bend: h.Grip[f], Gap: h.Fingers[f], Reach: h.Reach[f]))).ToArray();
        var touching = four.Where(f => f.Reach).Select(f => f.Gap).ToArray();
        Line("fingers to mesh", touching);
        Line("  first joint", four.Select(f => f.Bend.X));
        Line("  second joint", four.Select(f => f.Bend.Y));
        Line("thumb to mesh", held.Select(h => h.Fingers[4]));
        float past = -held.Min(h => h.Deepest);
        bool ok = ArmBench.Pick(touching, .5f) <= 2 && ArmBench.Pick(touching, .9f) <= 4 && past <= 5;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {touching.Length} of {four.Length} fingers have skin in reach; the hand's deepest place in the mesh, closing included: {past:F1} mm, over 3 mm at {held.Count(h => h.Deepest < -3)} spots");
        if (detail)
            foreach (var g in held.GroupBy(h => h.Place).OrderBy(g => g.Key))
                Console.WriteLine($"    {g.Key,-18}{g.Count(),3}  lift {ArmBench.Pick(g.Select(h => h.Set.Lift * 1000), .5f),5:F1}  palm {ArmBench.Pick(g.Select(h => h.Palm), .5f),5:F1}  fingers {string.Join(" ", Enumerable.Range(0, 5).Select(f => $"{ArmBench.Pick(g.Select(h => h.Fingers[f]), .5f),5:F1}"))}  bends {string.Join(" ", Enumerable.Range(0, 5).Select(f => $"{ArmBench.Pick(g.Select(h => h.Grip[f].X), .5f):F0}/{ArmBench.Pick(g.Select(h => h.Grip[f].Y), .5f):F0}"))}");
        return ok;

        static void Line(string name, IEnumerable<float> v) => Console.WriteLine($"  {name,-16} least {ArmBench.Pick(v, 0),6:F1}  p10 {ArmBench.Pick(v, .1f),6:F1}  p50 {ArmBench.Pick(v, .5f),6:F1}  p90 {ArmBench.Pick(v, .9f),6:F1}  most {ArmBench.Pick(v, 1),6:F1}");
    }

    public static bool Table(string folder, int frame, int cm = 0)
    {
        using var f = Fixture.Load(folder);
        if (cm > 0)
        {
            var (holder, data) = ArmBench.Holder(f);
            var at = PairBench.At(f, holder, data, Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, cm / 100f), frame);
            bool ok = true;
            foreach (bool left in new[] { false, true })
            {
                var s = ArmBench.Make($"at {cm} cm", new(PairBench.Posed(data, at[0]), PairBench.Posed(data, at[1])), data, left, touched: 1, reach: 1);
                ok &= Measure(s, 0, true, TowardBench.Clicks(s, .05f));
            }
            return ok;
        }
        return Measure(ArmBench.Recorded(f, frame, false), .05f, true) & Measure(ArmBench.Recorded(f, frame, true), .05f, true);
    }

    public static bool OutfitTable(string folder, string only)
    {
        bool ok = true, left = false;
        foreach (var s in ArmBench.Outfitted(folder, only, () => left = !left)) ok &= Measure(s, .07f, only.Length > 0);
        return ok;
    }
}
