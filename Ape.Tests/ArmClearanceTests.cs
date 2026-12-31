using Ape;
using System.Numerics;

static partial class ArmTests
{
    static void ArmClearance(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f;
        var tube = TubeOf(s, new(.12163f, 1.16946f, .27929f), new(.13891f, 1.22148f, .41019f), 0);
        foreach (var when in new[] { "before", "during", "after" })
        {
            var hand = new ArmGrasp(s.Rig);
            float gap = when == "before" ? -.1f : -.01f;
            var body = new Says(Nobody.There, (_, _) => Clearance.From(gap, 0, default, 1));
            ArmState Take(int budget) => hand.Tube(s.Frame, tube, .45f, false, body, s.Own, default, dt, budget);
            bool searching = Take(1) == ArmState.Searching && Take(1) == ArmState.Searching;
            if (when == "during") gap = -.1f;
            for (int i = 0; i < 20 && hand.State == ArmState.Searching; i++) Take(100000);
            bool expected = hand.State == ArmState.Refused && !hand.Pose.Reaches;
            if (when == "after")
            {
                gap = -.1f;
                expected = hand.State == ArmState.Held && Take(100000) == ArmState.Held && hand.Room < -.03f;
            }
            check($"an obstruction arriving {when} pickup", searching && expected, $"{hand.State}, room {hand.Room}");
        }

        // With both bends blocked, the free index finger is shown straight. A better estimate at
        // the curled position during ranking must not admit that straight finger through the skin.
        var spot = s.On(Hips, new(0, -.3f, 1));
        var opening = new GraspOpening(spot.Spot, -spot.Outward, .006f);
        foreach (bool planned in new[] { false, true })
        {
            var finger = new ArmGrasp(s.Rig) { StrokeRange = planned ? (.005f, .027f) : null };
            Sweep? blocked = null;
            bool touched = false;
            var body = new Says(Nobody.There, (limb, _) =>
            {
                bool hit = limb == blocked;
                touched |= hit;
                return Clearance.From(hit ? -.055f : -.006f, 0, default, 1);
            });
            ArmState Take()
            {
                for (int i = 0; i < 40; i++)
                    if (finger.Finger(s.Frame, opening, .016f, .027f, 0b10, body, s.Own, dt, 100000) != ArmState.Searching) break;
                return finger.State;
            }
            bool held = Take() == ArmState.Held && finger.Pose.Grip[0] == default;
            blocked = ArmPose.FingerSweep(s.Rig, s.Frame, 0, 0, default, finger.Pose.WristAt, finger.Pose.Hand);
            finger.Release();
            var state = Take();
            check($"a free finger at pickup is checked as placed, planned {planned}", held && touched && state == ArmState.Refused,
                $"control held {held}, touched {touched}, {state}");
        }

        // At this end the fourth bisection fails. The last good share is 7/8.
        var stroke = new ArmGrasp(s.Rig) { StrokeRange = (0, 1) };
        for (int i = 0; i < 2; i++) stroke.Tube(s.Frame, tube, .5f, false, s.Points, s.Own, default, dt);
        var choice = new GraspSetting(-30, 75, 20, -10, 10);
        float full = stroke.StrokeCost(s.Frame, choice, 1, .5f);
        float shortOfEnd = stroke.StrokeCost(s.Frame, choice, .875f, .5f) + .125f * tube.Length / .015f;
        check("a partial stroke scores the last reachable arm and its shortfall",
            shortOfEnd < 10 && MathF.Abs(full - shortOfEnd) < 1e-4f, $"{full} against {shortOfEnd}");

        var ask = new ArmAsk(new(0, 1.35f, .7f), -Vector3.UnitZ);
        var arm = s.Rig.Toward(s.Frame, ask, default, out _);
        foreach (var answer in new[] { default(Clearance), new(1, 0, default, Quality.Unknown), new(1, 0, default, Quality.ProvenClear) })
        {
            var body = new Says(Nobody.There, (_, _) => answer);
            bool clear = answer.Quality == Quality.ProvenClear;
            check($"reaches and transfers require proven clearance, {answer.Quality}", arm.Reaches &&
                s.Rig.Free(s.Frame, arm, body, s.Own) == clear &&
                s.Rig.Toward(s.Frame, ask, body, s.Own, 2, out _).HasValue == clear &&
                ArmFlow.Straight(s.Rig, s.Frame, arm, arm, body, s.Own) == clear &&
                ArmFlow.Slides(s.Rig, s.Frame, arm, arm, body, s.Own, out _) == clear &&
                ArmWay.ClearGrasp(s.Rig, s.Frame, arm, body, s.Own) == clear, "");
            if (!clear)
            {
                var way = new ArmWay(s.Rig);
                bool found = way.Find(s.Frame, s.Model, s.World, arm, body, s.Own, 100000);
                check($"unmeasured path samples count against the route, {answer.Quality}", found && way.Excess >= .099f,
                    $"found {found}, excess {way.Excess}");
            }
        }

        var start = s.Find(s.On(Torso, new(s.Rig.Out * .1f, .1f, 1))).Solver.Pose;
        var chord = ArmPose.Beside(s.Rig, s.Frame, start, Vector3.Transform(s.Rig.PalmSide, start.Hand) * .028f, default, default, 0, 0);
        foreach (string reset in new[] { "first frame", "hitch", "invalid pose", "release" })
        {
            var flow = new ArmFlow(s.Rig);
            if (reset != "first frame") flow.Next(s.Frame, start, dt);
            flow.Stroke = s.Points;
            if (reset == "invalid pose") flow.Next(s.Frame, default, dt);
            if (reset == "release") flow.Release();
            flow.Next(s.Frame, start, reset == "hitch" ? .2f : dt);
            float least = 1;
            for (int i = 0; i < 30; i++)
            {
                var shown = flow.Next(s.Frame, chord, dt);
                for (int p = 0; p < ArmRig.PalmLimbs; p++)
                {
                    var sweep = ArmPose.PalmSweep(s.Rig, s.Frame, p, shown.WristAt, shown.Hand);
                    least = MathF.Min(least, s.Points.Query(sweep, s.Own, .1f).Gap);
                }
            }
            check($"stroke clearance after {reset}", start.Reaches && (reset == "release" ? least < -.015f :
                least >= -ArmSolver.PalmPress - ArmEase.Give), $"{1000 * least:F1} mm");
        }
    }

    static void TaperedGaps(Action<string, bool, string> check)
    {
        var tube = new GraspTube();
        tube.Add(default, .01f);
        tube.Add(new(.1f, 0, 0), .02f);
        // Crossing at right angles, slopes .1 and .2. Both centres move off the perpendicular.
        Test("oblique", new(new(.05f, -.05f, .04f), new(.05f, .05f, .04f), .005f, .025f), .04f * MathF.Sqrt(.95f) - .03f);
        Test("parallel", new(new(0, .02f, 0), new(.1f, .02f, 0), .005f, .005f), -.005f);
        Test("nearly parallel", new(new(0, .02f, 0), new(.1f, .01999f, 0), .005f, .006f), -.00601f);
        Test("contained end", new(new(.05f, .04f, 0), new(.05f, .041f, 0), .001f, .01f), .041f * MathF.Sqrt(.99f) - .025f);
        var point = new Vector3(.05f, .04f, 0);
        Test("point", Sweep.Ball(point), .04f * MathF.Sqrt(.99f) - .015f);
        check("a point and a stationary ball meet the same taper", tube.Gap(point) == tube.Gap(Sweep.Ball(point)), "");

        void Test(string name, Sweep sweep, float expected)
        {
            float forward = tube.Gap(sweep), reverse = tube.Gap(new Sweep(sweep.B, sweep.A, sweep.RadiusB, sweep.RadiusA));
            check($"tapered gap in both directions, {name}", MathF.Abs(forward - expected) < 1e-6f && MathF.Abs(reverse - expected) < 1e-6f,
                $"{forward} and {reverse}, expected {expected}");
        }
    }
}
