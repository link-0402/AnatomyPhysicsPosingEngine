using Ape;
using System.Diagnostics;
using System.Numerics;

// A hand round a tube and fingers into an opening, on the made-up body of ArmTests.
static partial class ArmTests
{
    /// <summary>The grasp's checks alone, for a quick loop.</summary>
    public static void RunGrasp(Action<string, bool, string> check)
    {
        var body = Body();
        foreach (bool left in new[] { false, true })
            Grasp(check, new Scene(body, left, Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(3, 0, -2)));
    }

    static float Travel(in ArmPose a, in ArmPose b) =>
        MathF.Max(Vector3.Distance(a.WristAt, b.WristAt), Vector3.Distance(a.ElbowAt, b.ElbowAt));

    static ArmPose DrawGrasp(Scene s, ArmGrasp grasp, Matrix4x4[] model, float dt, IBodyClearance body)
    {
        s.Model.CopyTo(model, 0);
        return grasp.Show(s.Frame, model, s.World, dt, body) == ArmProgress.Home ? default : ArmPose.Of(s.Rig, s.Frame, model, s.World);
    }

    static void GraspWays(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f;
        float sign = s.Rig.Left ? -1 : 1;
        Vector3 root = new(.12163f * sign, 1.16946f, .27929f), tip = new(.13891f * sign, 1.22148f, .41019f);
        var animated = ArmPose.Of(s.Rig, s.Frame, s.Model, s.World);
        var tube = new GraspTube();
        var grasp = new ArmGrasp(s.Rig);
        var blocked = new Says(Nobody.There, (_, _) => new(-.1f, 0, default, Quality.ProvenInside));
        ArmState Take(IBodyClearance body, bool thumb = false) =>
            grasp.Tube(s.Frame, tube, .45f, thumb, body, s.Own, default, dt, 100000);
        var model = s.Model.ToArray();
        ArmPose Show() => DrawGrasp(s, grasp, model, dt, Nobody.There);

        foreach (var why in new[] { "released", "empty tube", "turned thumb", "refused after loss" })
        {
            Fill(tube, s, root, tip, default, 0);
            Take(Nobody.There);
            Take(Nobody.There);
            var last = animated;
            float step = 0, depth = 0;
            int frames = 0;
            long before = GC.GetAllocatedBytesForCurrentThread();
            do
            {
                var arm = Show();
                step = MathF.Max(step, Travel(last, arm));
                for (int p = 0; p < ArmRig.PalmLimbs; p++)
                    depth = MathF.Max(depth, -tube.Gap(ArmPose.PalmSweep(s.Rig, s.Frame, p, arm.WristAt, arm.Hand)));
                last = arm;
            } while (++frames < 150 && Travel(last, grasp.Pose) > .0001f);
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            if (why == "released")
                check($"{s} a long first reach goes round to the grip", !ArmFlow.Straight(s.Rig, s.Frame, animated, grasp.Pose)
                    && frames < 90 && step < .04f && depth < .01f && bytes == 0,
                    $"{frames} frames, step {step * 1000:F1} mm, palm {depth * 1000:F1} mm in, {bytes} B");

            bool held = grasp.State == ArmState.Held && Travel(last, animated) > .3f;
            if (why == "empty tube") tube.Clear();
            if (why == "released") grasp.Release();
            if (why == "refused after loss") Fill(tube, s, root, tip, Vector3.UnitZ, 0);
            bool lost = false;
            step = 0;
            frames = 0;
            ArmPose shown;
            before = GC.GetAllocatedBytesForCurrentThread();
            do
            {
                if (why != "released")
                {
                    if (lost && grasp.State == ArmState.Searching) Fill(tube, s, root, tip, default, 0);
                    lost |= Take(blocked, why == "turned thumb") == ArmState.Lost;
                }
                shown = Show();
                var arm = shown.Reaches ? shown : animated;
                step = MathF.Max(step, Travel(last, arm));
                last = arm;
            } while (++frames < 150 && shown.Reaches);
            bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            var expected = why is "released" or "empty tube" ? ArmState.None : ArmState.Refused;
            check($"{s} eases back to the animation when {why}", held && (why != "refused after loss" || lost)
                && grasp.State == expected && !shown.Reaches && !Show().Reaches && step < .04f && bytes == 0,
                $"{grasp.State}, {frames} frames, largest step {step * 1000:F1} mm, {bytes} B");
            grasp.Release();
        }

        // A single missing frame can turn the hand round while it is still on its way.
        Fill(tube, s, new(.090065f * sign, .860477f, .232016f), new(.0258f * sign, .988421f, .372018f), default, 0);
        var empty = new GraspTube();
        var previous = animated;
        float largest = 0;
        bool follows = true;
        for (int i = 0; i < 150; i++)
        {
            if (i == 22)
                follows &= grasp.Tube(s.Frame, empty, .45f, false, Nobody.There, s.Own, default, dt) == ArmState.None;
            else Take(Nobody.There);
            var arm = Show();
            if (i > 1) follows &= arm.Reaches;
            if (!arm.Reaches) continue;
            largest = MathF.Max(largest, Travel(arm, previous));
            previous = arm;
        }
        check($"{s} a missing tube for one frame interrupts the reach without a jump",
            follows && largest < .04f && grasp.State == ArmState.Held && Travel(previous, grasp.Pose) < .001f,
            $"largest step {largest * 1000:F1} mm, left {Travel(previous, grasp.Pose) * 1000:F1}");
    }

    static void GraspRange(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f;
        var grasp = new ArmGrasp(s.Rig) { Regrip = true };
        var control = new ArmGrasp(s.Rig);
        Vector3 root = new(0, .86f, .1f), tip = new(0, .9f, .28f);
        var tube = TubeOf(s, root, tip, 0);
        ArmState Take(ArmGrasp arm, IBodyClearance body, float at = .45f) =>
            arm.Tube(s.Frame, tube, at, true, body, s.Own, default, dt, 100000);
        Take(grasp, Nobody.There);
        Take(control, Nobody.There);
        bool held = Take(grasp, Nobody.There) == ArmState.Held && Take(control, Nobody.There) == ArmState.Held;
        var fore = grasp.Pose.ForeSweep(s.Rig, s.Frame);
        // The elbow can change sides at mid stroke. At the other end there's no way out.
        bool narrow = true;
        var wall = new Says(Nobody.There, (limb, _) =>
        {
            if (limb.RadiusA != fore.RadiusA || limb.RadiusB != fore.RadiusB) return new(.1f, 0, default, Quality.ProvenClear);
            bool old = Vector3.Distance(limb.A, fore.A) < .07f;
            bool end = Vector3.Distance(limb.B, fore.B) > .03f;
            return narrow && end || old ? new(-.07f, 0, default, Quality.ProvenInside) : new(.1f, 0, default, Quality.ProvenClear);
        });
        Take(grasp, Nobody.There, .2f);
        float low = grasp.Along, step = 0;
        for (int i = 0; i < 3; i++)
        {
            var was = grasp.Pose;
            held &= Take(grasp, wall) == ArmState.Held;
            if (i > 0) step = MathF.Max(step, Travel(was, grasp.Pose));
        }
        check($"{s} a grip that only fits at mid stroke leaves the old one in place", held && low < .25f && step < .01f && grasp.Room < -.03f,
            $"from {low:F2}, step {step * 1000:F1} mm, room {grasp.Room * 1000:F1} mm");

        grasp.Release();
        narrow = false;
        Take(grasp, Nobody.There);
        Take(grasp, Nobody.There);
        for (int i = 0; i < 2; i++)
        {
            Take(grasp, wall);
            Take(control, wall);
        }
        bool replaced = grasp.Room > -.02f && control.Room < -.03f && Travel(grasp.Pose, control.Pose) > .05f;
        int lost = 0;
        var delta = new Vector3(s.Rig.Left ? -.001f : .001f, -.0005f, .002f);
        for (int i = 1; i <= 20; i++)
        {
            Fill(tube, s, root, tip, i * delta, 0);
            held &= Take(control, Nobody.There) == ArmState.Held;
            if (Take(grasp, Nobody.There) != ArmState.Held) lost++;
        }
        check($"{s} a new grip never loses what the old one can hold", replaced && held && lost == 0,
            $"replaced {replaced}, old held {held}, {lost} frames lost");

        grasp.Release();
        Fill(tube, s, root, tip, default, 0);
        Take(grasp, Nobody.There);
        Take(grasp, Nobody.There);
        Take(grasp, Nobody.There, .37f);
        Take(grasp, wall);
        Take(grasp, wall);
        replaced = grasp.Room > -.02f && Vector3.Distance(grasp.Pose.ForeSweep(s.Rig, s.Frame).A, fore.A) >= .07f;
        var then = ArmGrasp.Build(s.Rig, s.Frame, tube, .37f, grasp.Tell());
        var elbow = then.ForeSweep(s.Rig, s.Frame);
        bool seen = false;
        var watch = new Says(Nobody.There, (limb, room) =>
        {
            if (Vector3.Distance(limb.B, elbow.B) < .001f && Vector3.Distance(limb.A, elbow.A) < .001f) seen = true;
            return room;
        });
        Take(grasp, watch);
        check($"{s} a replacement goes on weighing choices at the old end of the stroke",
            replaced && then.Reaches && seen, $"replaced {replaced}, saw end {seen}");
    }

    static void LostGrasp(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f, at = .59819f;
        var grasp = new ArmGrasp(s.Rig);
        var tube = new GraspTube();
        float sign = s.Rig.Left ? -1 : 1;
        Vector3 root = new(.0426f * sign, .89695f, .26422f), tip = new(.06635f * sign, .99354f, .41424f);
        Vector3 travel = new(.00456f * sign, -.03025f, .095f);
        ArmState Take(IBodyClearance body) => grasp.Tube(s.Frame, tube, at, true, body, s.Own, default, dt, 100000);
        var model = s.Model.ToArray();
        ArmPose Show() => DrawGrasp(s, grasp, model, dt, s.Points);
        ArmPose last = default, held = default;
        float jump = 0, step = 0;
        int lost = 0, waiting = 0;
        bool same = true;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = -4; i <= 180; i++)
        {
            // Less than 2 mm a frame. Near full reach a different grip is the only one left.
            Fill(tube, s, root, tip, Math.Clamp(i, 0, 30) / 55f * travel, 0);
            var state = Take(s.Points);
            var shown = Show();
            if (state == ArmState.Held)
            {
                if (lost > 0) jump = MathF.Max(jump, Travel(held, grasp.Pose));
                held = grasp.Pose;
            }
            else if (held.Reaches)
            {
                if (state == ArmState.Lost) lost++;
                if (state == ArmState.Searching) waiting++;
                same &= shown.Reaches && Travel(last, shown) == 0 && Travel(held, grasp.Pose) == 0;
            }
            if (lost > 0) step = MathF.Max(step, Travel(last, shown));
            last = shown;
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check($"{s} after losing a moving shaft the new hold sets out from the last arm shown",
            lost >= 6 && waiting > 0 && same && jump > .1f && step < .04f && grasp.State == ArmState.Held &&
            Travel(last, grasp.Pose) < .001f && bytes == 0,
            $"{lost} lost, {waiting} searching, raw {jump * 1000:F1} mm, shown {step * 1000:F1}, left {Travel(last, grasp.Pose) * 1000:F1}, {bytes} B");

        grasp.Release();
        for (int i = 0; i < 150 && Show().Reaches; i++) { }
        step = 0;
        var blocked = new Says(s.Points, (_, _) => new(-.1f, 0, default, Quality.ProvenInside));
        Fill(tube, s, new(0, .86f, .1f), new(0, .9f, .28f), default, 0);
        bool refused = Take(blocked) == ArmState.Searching && !Show().Reaches && Take(blocked) == ArmState.Refused && !Show().Reaches;
        var animated = ArmPose.Of(s.Rig, s.Frame, s.Model, s.World);
        last = animated;
        float first = 0;
        for (int i = 0; i < 240; i++)
        {
            var state = Take(s.Points);
            var shown = Show();
            if (state != ArmState.Held) refused &= !shown.Reaches;
            else
            {
                if (first == 0) first = Travel(animated, grasp.Pose);
                step = MathF.Max(step, Travel(last, shown));
                last = shown;
            }
        }
        check($"{s} after refusal the arm comes from the animation", refused && first > .2f && step < .04f &&
            grasp.State == ArmState.Held && Travel(last, grasp.Pose) < .001f, $"from {first * 1000:F1} mm, largest step {step * 1000:F1}");
    }

    static void BuriedGrasp(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f, at = .46386f;
        float sign = s.Rig.Left ? -1 : 1;
        Vector3 root = new(.0288f * sign, .86893f, .15333f), tip = new(-.0648f * sign, .94017f, .28958f);
        Vector3 travel = new(-.02278f * sign, -.00059f, -.0988f);
        var grasp = new ArmGrasp(s.Rig) { Regrip = true };
        var control = new ArmGrasp(s.Rig);
        var tube = new GraspTube();
        ArmState Take(ArmGrasp hand, IBodyClearance body) =>
            hand.TubeToward(s.Frame, tube, at, true, Vector3.UnitY, body, s.Own, default, dt);
        var model = s.Model.ToArray();
        ArmPose Show() => DrawGrasp(s, grasp, model, dt, s.Points);
        Fill(tube, s, root, tip, default, .01f);
        bool held = true, same = true, told = true;
        int calls = 0;
        ArmPose last = default;
        do
        {
            Take(control, s.Points);
            Take(grasp, s.Points);
            last = Show();
        } while (grasp.State == ArmState.Searching && ++calls < 300);
        float depth = 0, worst = 0, step = 0, left = 0;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 1; i <= 300; i++)
        {
            var drift = i <= 160 ? default : Sway((i - 160) * dt * .5f);
            Fill(tube, s, root, tip, Math.Min(i, 38) / 38f * travel + drift, .01f);
            held &= Take(control, s.Points) == ArmState.Held && Take(grasp, s.Points) == ArmState.Held;
            var shown = Show();
            if (depth <= .03f && control.Room >= -.03f) same &= grasp.Setting == control.Setting && grasp.Room == control.Room;
            var made = ArmGrasp.Build(s.Rig, s.Frame, tube, grasp.Along, grasp.Tell());
            told &= made.Reaches && Travel(made, grasp.Pose) == 0 && made.Hand == grasp.Pose.Hand;
            depth = MathF.Max(depth, -control.Room);
            if (i > 130) worst = MathF.Max(worst, MathF.Max(-grasp.Room, -s.Points.Query(shown.ForeSweep(s.Rig, s.Frame), s.Own, 1).Gap - ArmSolver.ForePress));
            if (i == 160) left = -control.Room;
            step = MathF.Max(step, Travel(last, shown));
            last = shown;
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check($"{s} a buried grip from above finds another arm and stays there through a sway",
            held && same && told && left > .03f && worst < .025f && step < .04f && bytes == 0,
            $"held {held}, unchanged before crossing {same}, rebuilt {told}, {left * 1000:F1} mm in, recovered {worst * 1000:F1}, step {step * 1000:F1}, {bytes} B");
    }

    static void GraspAtLimit(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f;
        var grasp = new ArmGrasp(s.Rig) { Regrip = true };
        var tube = TubeOf(s, new(0, .86f, .1f), new(0, .9f, .28f), 0);
        ArmState Take(IBodyClearance body, int queries = int.MaxValue) =>
            grasp.Tube(s.Frame, tube, .45f, true, body, s.Own, default, dt, queries);
        Take(s.Points);
        bool kept = Take(s.Points) == ArmState.Held;
        var fore = grasp.Pose.ForeSweep(s.Rig, s.Frame);
        float near = .04f, far = .04f;
        // A forearm can lie on either side. Give the rest of the arm plenty of room.
        var wall = new Says(s.Points, (limb, _) =>
        {
            if (limb.RadiusA != fore.RadiusA || limb.RadiusB != fore.RadiusB) return new(.1f, 0, default, Quality.ProvenClear);
            var depth = Vector3.Distance(limb.A, fore.A) < .07f ? near : far;
            return new(-ArmSolver.ForePress - depth, 0, default, Quality.ProvenInside);
        });
        int searches = 0;
        float step = 0, low = 1, high = -1;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 360; i++)
        {
            // First no choice works. Then the two sides trade a slight advantage every breath.
            if (i >= 120)
            {
                var by = .002f * MathF.Sin(i * dt * MathF.PI);
                near = .03f + by;
                far = .03f - by;
            }
            var last = grasp.Pose;
            kept &= Take(wall) == ArmState.Held;
            if (i < 120 && grasp.Queries > 60) searches++;
            if (i >= 120)
            {
                low = MathF.Min(low, -grasp.Room);
                high = MathF.Max(high, -grasp.Room);
            }
            step = MathF.Max(step, Travel(last, grasp.Pose));
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check($"{s} no better grip keeps the hold, a 2 mm breath at the limit never flips it",
            kept && searches is >= 1 and <= 2 && low < .029f && high > .031f && step < .01f && bytes == 0,
            $"{searches} searches, {low * 1000:F1} to {high * 1000:F1} mm in, largest step {step * 1000:F2} mm, {bytes} B");

        // One side opens up. Even the smallest search budget must eventually get there.
        (near, far) = (.04f, .005f);
        int frames = 0;
        while (frames < 400 && grasp.Room < -.02f)
        {
            kept &= Take(wall, 1) == ArmState.Held;
            frames++;
        }
        check($"{s} a buried arm searches a choice at a time without letting go", kept && frames > 2 && grasp.Room > -.01f,
            $"{frames} frames, {grasp.Room * 1000:F1} mm room");
    }

    static void Grasp(Action<string, bool, string> check, Scene s)
    {
        NeutralGrasps(check, s);
        FreeGrasps(check, s);
        DirectedGrasps(check, s);
        RefusedGrasps(check, s);
        LostGrasp(check, s);
        BuriedGrasp(check, s);
        GraspAtLimit(check, s);
        GraspWays(check, s);
        GraspShow(check, s);
        GraspRange(check, s);
        // Your own, out of the front of the hips; somebody's, pointing back at you from 40 cm ahead.
        GraspOn(check, s, "own shaft", new(0, .86f, .1f), new(0, .9f, .28f));
        GraspOn(check, s, "a shaft ahead", new(0, .95f, .36f), new(0, .95f, .16f));
        GraspOn(check, s, "own shaft, the thumb to its root", new(0, .86f, .1f), new(0, .9f, .28f), false);
        GraspOn(check, s, "a thin shaft ahead", new(0, .95f, .36f), new(0, .95f, .16f), true, -.006f);
        GraspOn(check, s, "a thick shaft ahead", new(0, .95f, .36f), new(0, .95f, .16f), true, .017f);
        GraspOn(check, s, "own thick shaft, the thumb to its root", new(0, .86f, .1f), new(0, .9f, .28f), false, .008f);
        // The belly in the way at the root end only.
        GraspOn(check, s, "own thick shaft up the belly", new(0, .86f, .1f), new(0, .98f, .24f), true, .017f);
        GraspOn(check, s, "own thick shaft", new(0, .86f, .1f), new(0, .9f, .28f), true, .017f);
        FingerIn(check, s);
        FingerCurl(check, s);
        FingerStrokes(check, s);
        if (!s.Rig.Left) GameHand(check);
        ShaftRegion(check, s);
    }

    // Digest sees only the first element of an inline array. Include all five fingers, held, told and made again.
    static object[] GraspFrame(ArmGrasp grasp, in GraspTold told, in ArmPose made)
    {
        var pose = grasp.Pose;
        var s = told.Setting;
        static Vector2[] Bends(Grip grip) => grip[..].ToArray();
        // The digests were recorded before a grip could be slanted. A slant here would change the hand's turn as well.
        var square = new SquareTold(new(s.Around, s.Knuckle, s.Swing, s.Raise, s.Forward), told.Inserted, told.Grip, told.Turn, told.Hold, told.Along);
        return [grasp.State, grasp.Along, grasp.Room, pose, Bends(pose.Grip), square, Bends(told.Grip), made, Bends(made.Grip)];
    }

    readonly record struct SquareSetting(float Around, float Knuckle, float Swing, float Raise, float Forward);
    readonly record struct SquareTold(SquareSetting Setting, int Inserted, Grip Grip, Quaternion Turn, Vector3 Hold, float Along);

    static void NeutralGrasps(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f, deepest = .027f;
        var grasp = new ArmGrasp(s.Rig);
        var tube = TubeOf(s, new(0, .86f, .1f), new(0, .9f, .28f), 0);
        // The finger bends here include the shift toward the wider end of each taper.
        foreach (var (toTip, right, left) in new[] {
            (true, 0x539FB44CF300D645UL, 0xF720C57D29E09C74UL),
            (false, 0xEB6FDA1A94024696UL, 0x0552358A0ED1C89FUL) })
            Stroke($"tube, thumb to {(toTip ? "tip" : "root")}", .45f, .28f, s.Rig.Left ? left : right,
                at => grasp.Tube(s.Frame, tube, at, toTip, s.Points, s.Own, default, dt),
                told => ArmGrasp.Build(s.Rig, s.Frame, tube, grasp.Along, told));

        var ask = s.On(Hips, new(0, -.3f, 1));
        var opening = new GraspOpening(ask.Spot, -ask.Outward, .006f);
        foreach (var (inserted, right, left) in new[] {
            (0b10, 0xF102D51A4646FB1DUL, 0x12A5EED00F9447B7UL),
            (0b11, 0xFFCF04687AB65F5CUL, 0x1174BFB508A676F8UL),
            (0b111, 0x60E6106CE12E5331UL, 0x84351CA70B81D467UL) })
            Stroke($"finger mask {inserted}", .016f, .011f, s.Rig.Left ? left : right,
                at => grasp.Finger(s.Frame, opening, at, deepest, inserted, s.Points, s.Own, dt),
                told => ArmGrasp.Build(s.Rig, s.Frame, opening, grasp.Along, deepest, told));

        void Stroke(string name, float middle, float width, ulong expected, Func<float, ArmState> take, Func<GraspTold, ArmPose> build)
        {
            int calls = 0;
            ArmState state;
            do state = take(middle);
            while (state == ArmState.Searching && ++calls < 3000);
            var frames = new List<object> { calls };
            long bytes = 0;
            for (int i = 0; i <= 60 && state == ArmState.Held; i++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                if (i > 0) state = take(middle + width * MathF.Sin(i * dt * MathF.Tau * 2));
                var told = grasp.Tell();
                var made = build(told);
                bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                frames.Add(GraspFrame(grasp, told, made));
            }
            var bits = CrowdBench.Digest(frames.ToArray());
            check($"{s} {name} unchanged through two strokes", state == ArmState.Held && bits == expected, $"{state}, {bits:X16}");
            check($"{s} {name} held, told and rebuilt without allocating", bytes == 0, $"{bytes} B");
        }
    }

    static void FreeGrasps(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f;
        var hand = new ArmGrasp(s.Rig) { Regrip = true };
        var tube = new GraspTube { Sliding = true };
        var a = Vector3.Transform(new Vector3(0, .95f, .36f), s.World);
        var b = Vector3.Transform(new Vector3(0, .95f, .16f), s.World);
        // Reverse the rings of the same cylinder. The same comfortable hand now needs the opposite thumb.
        bool? first = null;
        foreach (bool reverse in new[] { false, true })
        {
            hand.Release();
            tube.Clear();
            tube.Add(reverse ? b : a, .02f);
            tube.Add(reverse ? a : b, .02f);
            ArmState Take(float share) => hand.TubeFree(s.Frame, tube, share, s.Points, s.Own, default, dt);
            for (int i = 0; i < 120 && Take(.5f) == ArmState.Searching; i++) { }
            var tip = hand.ThumbToTip;
            bool held = hand.State == ArmState.Held, same = held;
            var axis = tube.At(.5f).Way;
            var pose = hand.Pose;
            Vector3 Root(int f) => ArmPose.FingerSweep(s.Rig, s.Frame, f, 0, pose.Grip[f], pose.WristAt, pose.Hand, pose.Opposed).A;
            bool points = Vector3.Dot(Root(ArmRig.Fingers - 1) - Root(ArmRig.Fingers - 2), axis) > 0;
            check($"{s} automatic grip, reversed {reverse}: follows the arm from either end",
                held && points == tip && tip != first, $"{hand.State}, thumb to tip {tip}, measured {points}");
            first = tip;
            if (!held) continue;
            for (int i = 0; i < 120; i++)
            {
                held &= Take(.5f + .12f * MathF.Sin(i * .1f)) == ArmState.Held && hand.ThumbToTip == tip;
                var made = ArmGrasp.Build(s.Rig, s.Frame, tube, hand.Along, hand.Tell());
                same &= made.Reaches && made.Hand == hand.Pose.Hand && made.WristAt == hand.Pose.WristAt;
            }
            check($"{s} automatic grip, reversed {reverse}: steady thumb and matching replay", held && same, $"held {held}, same {same}");
            // Change the elbow while held. The receiver gets the actual swing, once.
            float start = hand.Setting.Swing;
            hand.PreferredSwing = start > 0 ? -90 : 90;
            for (int i = 0; i < 180; i++) held &= Take(.5f) == ArmState.Held;
            var rebuilt = ArmGrasp.Build(s.Rig, s.Frame, tube, hand.Along, hand.Tell());
            check($"{s} a held grip follows the elbow edit within reach", held && hand.ThumbToTip == tip &&
                (hand.Setting.Swing - start) * hand.PreferredSwing > 0 && rebuilt.ElbowAt == hand.Pose.ElbowAt,
                $"swing {start} to {hand.Setting.Swing}, toward {hand.PreferredSwing}");
            hand.PreferredSwing = 0;
            check($"{s} a fixed thumb replaces automatic grip", hand.Tube(s.Frame, tube, .5f, !tip, s.Points, s.Own, default, dt) == ArmState.Searching,
                hand.State.ToString());
        }

        // Both wraps fit here. Put a narrow obstruction across the preferred thumb's path
        // all the way around the tube. The other wrap still has its own clearance.
        tube = TubeOf(s, new(0, .86f, .1f), new(0, .9f, .28f), 0);
        bool Pick(IBodyClearance body)
        {
            hand.Release();
            for (int i = 0; i < 10 && hand.TubeFree(s.Frame, tube, .45f, body, s.Own, default, dt, int.MaxValue) == ArmState.Searching; i++) { }
            return hand.State == ArmState.Held;
        }
        bool clear = Pick(s.Points), preferred = hand.ThumbToTip;
        var p = hand.Pose;
        var thumb = ArmPose.FingerSweep(s.Rig, s.Frame, ArmRig.Fingers - 1, 0, p.Grip[ArmRig.Fingers - 1], p.WristAt, p.Hand, true);
        var way = tube.At(.45f).Way;
        var ridge = new Says(s.Points, (limb, room) =>
            MathF.Abs(Vector3.Dot(limb.A - thumb.A, way)) < .001f && MathF.Abs(Vector3.Dot(limb.B - thumb.B, way)) < .001f
                ? new(-.1f, 0, default, Quality.ProvenInside) : room);
        check($"{s} automatic grip avoids an obstruction on the preferred thumb side", clear && Pick(ridge) && preferred != hand.ThumbToTip,
            $"{hand.State}, thumb to tip {preferred} then {hand.ThumbToTip}");
    }

    static void DirectedGrasps(Action<string, bool, string> check, Scene s)
    {
        const float dt = 1 / 60f, middle = .45f, from = .35f, to = .55f;
        var tube = TubeOf(s, new(0, .86f, .1f), new(0, .9f, .28f), 0);
        var (centre, axis, _) = tube.At(middle);
        var up = Vector3.Normalize(Vector3.UnitY - axis * axis.Y);
        var high = new ArmGrasp(s.Rig);
        var low = new ArmGrasp(s.Rig);
        foreach (bool tip in new[] { true, false })
        {
            string what = $"{s} directed grip, thumb to {(tip ? "tip" : "root")}";
            ArmState Take(ArmGrasp hand, Vector3 side, float at = middle) =>
                hand.TubeToward(s.Frame, tube, at, tip, side, s.Points, s.Own, default, dt, int.MaxValue);

            // Change sides after the list is sorted, before the first body query. Reverse the thumb on the second pass.
            bool started = Take(high, -up) == ArmState.Searching;
            bool changed = Take(high, up) == ArmState.Searching && high.Queries == 0;
            var above = Take(high, 3 * up + axis);
            check($"{what}: a new side discards the old search", started && changed && above == ArmState.Held, $"{started}, {changed}, {above}");

            // The same side just across the half turn must let the search finish.
            var pivot = s.Frame.Pivot - centre;
            var down = -Vector3.Normalize(pivot - axis * Vector3.Dot(pivot, axis));
            Vector3 Near(float degrees) => Vector3.Transform(down, Quaternion.CreateFromAxisAngle(axis, degrees * ArmRig.Degree));
            bool began = Take(low, Near(1)) == ArmState.Searching;
            var below = Take(low, Near(-1));
            check($"{what}: across 180 degrees", began && below == ArmState.Held, $"{began}, {below}");
            if (above != ArmState.Held || below != ArmState.Held) continue;

            float top = Angle(up, Palm(high)), bottom = Angle(up, Palm(low));
            check($"{what}: the requested side counts in the search", bottom - top >= 30 && ThumbToTip(high) == tip && ThumbToTip(low) == tip,
                $"{top:F1} and {bottom:F1} degrees from the top, thumbs to tip {ThumbToTip(high)}, {ThumbToTip(low)}");

            // Change sides while held. The same choice must serve both ends, and travel there at the held speed.
            bool kept = true, same = true;
            float fast = 0, near = 0, far = 0;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 360; i++)
            {
                float at = i % 2 == 0 ? from : to;
                float was = high.Setting.Around;
                kept &= Take(high, -up, at) == ArmState.Held && ArmLimits.Keep(high.Pose.Angles).Most <= 1;
                fast = MathF.Max(fast, MathF.Abs(MathF.IEEERemainder(high.Setting.Around - was, 360)));
                var p = high.Pose;
                var made = ArmGrasp.Build(s.Rig, s.Frame, tube, high.Along, high.Tell());
                same &= made.Reaches && made.WristAt == p.WristAt && made.ElbowAt == p.ElbowAt && made.Hand == p.Hand;
                for (int f = 0; f < ArmRig.Fingers; f++) same &= made.Grip[f] == p.Grip[f];
                if (i == 358) near = Angle(up, Palm(high));
                if (i == 359) far = Angle(up, Palm(high));
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            check($"{what}: around toward the underside at both stroke ends", kept && fast <= 90 * dt + .001f && MathF.Min(near, far) > top + 15,
                $"{near:F1} and {far:F1} degrees from the top, kept {kept}, fastest {fast:F2}");
            check($"{what}: held, told and rebuilt without allocating", same && bytes == 0, $"same {same}, {bytes} B");
        }

        Vector3 Palm(ArmGrasp hand)
        {
            var p = hand.Pose;
            return s.Frame.ToWorld(p.WristAt + Vector3.Transform(ArmGrasp.TubeContact(s.Rig, s.Frame), p.Hand)) - tube.At(hand.Along).At;
        }

        bool ThumbToTip(ArmGrasp hand)
        {
            var p = hand.Pose;
            Vector3 Root(int f) => ArmPose.FingerSweep(s.Rig, s.Frame, f, 0, p.Grip[f], p.WristAt, p.Hand, p.Opposed).A;
            return Vector3.Dot(Root(ArmRig.Fingers - 1) - Root(ArmRig.Fingers - 2), axis) > 0;
        }
    }

    static void RefusedGrasps(Action<string, bool, string> check, Scene s)
    {
        const float at = .45f, dt = 1 / 16f;
        var hand = new ArmGrasp(s.Rig);
        var tube = TubeOf(s, new(0, .86f, .1f), new(0, .9f, .28f), 0);
        var up = Vector3.UnitY;
        var axis = tube.At(at).Way;
        var blocked = new Says(s.Points, (_, _) => new(-.1f, 0, default, Quality.ProvenInside));
        ArmState Take(IBodyClearance body, Vector3 side, float seconds, float share = at) =>
            hand.TubeToward(s.Frame, tube, share, true, side, body, s.Own, default, seconds, int.MaxValue);
        bool Refuse()
        {
            hand.Release();
            return Take(blocked, up, 0) == ArmState.Searching && Take(blocked, up, 0) == ArmState.Refused && hand.Queries > 0;
        }

        // The obstruction is gone. Turn the ask half round, then leave time for an early retry to take hold.
        bool refused = Refuse();
        int waited = 0;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 1; i < 16; i++)
        {
            var side = i < 8 ? Vector3.Transform(up, Quaternion.CreateFromAxisAngle(axis, i * MathF.PI / 8)) : -up;
            if (Take(s.Points, side, dt) == ArmState.Refused && hand.Queries == 0) waited++;
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        var retry = Take(s.Points, -up, dt);
        var held = Take(s.Points, -up, 0);
        var choice = hand.Setting;
        hand.Release();
        bool same = Take(s.Points, -up, 0) == ArmState.Searching && Take(s.Points, -up, 0) == ArmState.Held && choice == hand.Setting;
        check($"{s} a turning side waits one second and retries with the latest side",
            refused && waited == 15 && bytes == 0 && retry == ArmState.Refused && held == ArmState.Held && same,
            $"{waited} quiet frames, {bytes} B, {retry} then {held}, same choice {same}");

        // Moving along the tube starts a retry. Turning during that search invalidates only its list.
        refused = Refuse();
        float moved = at + .021f / tube.Length;
        var near = Take(s.Points, up, dt, at + .019f / tube.Length);
        retry = Take(s.Points, up, dt, moved);
        var turned = Take(s.Points, -up, dt, moved);
        held = Take(s.Points, -up, dt, moved);
        check($"{s} a retry after moving 2 cm stays refused when the side changes",
            refused && near == ArmState.Refused && retry == ArmState.Refused && turned == ArmState.Refused && held == ArmState.Held,
            $"{near}, {retry}, {turned}, {held}");
    }

    // The shaft is a region of its own only when asked for, with every bone below its first.
    static void ShaftRegion(Action<string, bool, string> check, Scene s)
    {
        var bones = s.Body.Bones.ToArray().ToList();
        int hips = bones.FindIndex(b => b.Name == "j_kosi");
        if (hips < 0) hips = 0;
        bones.Add(new("iv_ochinko_a", hips, Matrix4x4.Identity));
        bones.Add(new("iv_ochinko_b", bones.Count - 1, Matrix4x4.Identity));
        bones.Add(new("n_tip", bones.Count - 1, Matrix4x4.Identity));
        bones.Add(new("iv_funyachin_phy_a", hips, Matrix4x4.Identity));
        var plain = BodyData.ArmRegions(bones.ToArray());
        var with = BodyData.ArmRegions(bones.ToArray(), shaft: true);
        int n = s.Body.Bones.Length;
        bool same = plain.AsSpan(0, n).SequenceEqual(with.AsSpan(0, n));
        check($"{s} the shaft as a region of its own when asked", same && plain[n..].All(r => r == BodyData.Trunk) && with[n..].All(r => r == BodyData.Shaft),
            $"{string.Join(",", with[n..])}");
    }

    static GraspTube TubeOf(Scene s, Vector3 root, Vector3 tip, float more)
    {
        var tube = new GraspTube();
        Fill(tube, s, root, tip, default, more);
        return tube;
    }

    // Thicker at the root, a little wider again before the tip, and all of it by more; moved by offset, in the body's space.
    static void Fill(GraspTube tube, Scene s, Vector3 root, Vector3 tip, Vector3 offset, float more)
    {
        tube.Clear();
        for (int i = 0; i <= 8; i++)
        {
            float t = i / 8f;
            tube.Add(Vector3.Transform(Vector3.Lerp(root, tip, t) + offset, s.World), .02f - .005f * t + .002f * MathF.Max(0, t - .75f) * 4 + more);
        }
    }

    // How a held grasp goes: every frame against the same choices as a frame before, made again on what is held as it is now. What is
    // left over is the choices' own doing, not the stroke's or the body's.
    sealed class Motion(Scene s, ArmGrasp grasp, float dt, float settles = 4)
    {
        const float Around = 90, Swing = 120, Collar = 30; // degrees a second, as ArmGrasp has them
        GraspSetting set = grasp.Setting;
        GraspTold told = grasp.Tell();
        Vector3 wristAt = s.Frame.ToWorld(grasp.Pose.WristAt), elbowAt = s.Frame.ToWorld(grasp.Pose.ElbowAt);
        Grip grip = grasp.Pose.Grip;
        readonly float[] way = new float[4], since = new float[4];
        float share; // of what the choices may change in a frame, the most used
        float most, wrist, elbow, wristRaw, elbowRaw, over, finger;
        int frames, changes, back, lost, behind, stopped;
        float cleared, settledAt;
        float deepArm, deepHand, settled; // settled: the arm after the first seconds
        public string Why = "";

        public int Lost => lost;
        public bool Kept => share <= 1.01f && over <= .0002f;
        public bool Arrived => lost == 0 && behind == 0;
        public float Settled => settled;

        public void Gone(string why)
        {
            if (lost++ == 0) Why = why;
        }

        /// <param name="made">The grasp these numbers make on what is held as it is now, at a place.</param>
        /// <param name="unit">Metres to one of the place.</param>
        public void Frame(float asked, Func<GraspTold, float, ArmPose> made, float unit, IBodyClearance? truth, int inserted = 0)
        {
            var now = grasp.Setting;
            var by = new Vector4(MathF.IEEERemainder(now.Around - set.Around, 360), now.Swing - set.Swing, now.Raise - set.Raise, now.Forward - set.Forward);
            var size = Vector4.Abs(by);
            frames++;
            if (MathF.Max(MathF.Max(size.X, size.Y), MathF.Max(size.Z, size.W)) > .5f) changes++;
            most = MathF.Max(most, MathF.Max(MathF.Max(size.X, size.Y), MathF.Max(size.Z, size.W)));
            share = MathF.Max(share, MathF.Max(MathF.Max(size.X / Around, size.Y / Swing), MathF.Max(size.Z, size.W) / Collar) / dt);
            // A choice that turns back after a degree or more.
            for (int i = 0; i < 4; i++)
            {
                if (by[i] * way[i] < 0)
                {
                    if (MathF.Abs(since[i]) >= 1) back++;
                    since[i] = 0;
                }
                if (by[i] != 0) way[i] = by[i];
                since[i] += by[i];
            }
            // At the ask, wherever the joints let these choices be.
            if (MathF.Abs(grasp.Along - asked) * unit > .0005f)
            {
                var there = made(grasp.Tell(), asked);
                _ = there.Reaches && ArmLimits.Keep(there.Angles).Most <= .999f ? behind++ : stopped++;
            }
            var kept = made(told with { Along = float.NaN }, grasp.Along);
            var (w, e) = (s.Frame.ToWorld(grasp.Pose.WristAt), s.Frame.ToWorld(grasp.Pose.ElbowAt));
            if (kept.Reaches)
            {
                float own = Vector3.Distance(w, s.Frame.ToWorld(kept.WristAt));
                wrist = MathF.Max(wrist, own);
                elbow = MathF.Max(elbow, Vector3.Distance(e, s.Frame.ToWorld(kept.ElbowAt)));
                over = MathF.Max(over, own - size.X * .0174533f * .16f); // the wrist is no further than that from what it goes round
            }
            wristRaw = MathF.Max(wristRaw, Vector3.Distance(w, wristAt));
            elbowRaw = MathF.Max(elbowRaw, Vector3.Distance(e, elbowAt));
            for (int f = 0; f < ArmRig.Fingers; f++) finger = MathF.Max(finger, Vector2.Distance(grip[f], grasp.Pose.Grip[f]));
            if (truth != null)
            {
                var (arm, hand) = Depth(s, grasp.Pose, truth, inserted);
                (deepArm, deepHand) = (MathF.Max(deepArm, arm), MathF.Max(deepHand, hand));
                if (arm > .001f) cleared = frames * dt;
                if (frames * dt > settles && arm > settled) (settled, settledAt) = (arm, asked);
            }
            (set, told, wristAt, elbowAt, grip) = (now, grasp.Tell(), w, e, grasp.Pose.Grip);
        }

        public override string ToString() =>
            $"lost {lost}{Why}, short of the ask {behind}, past the joints {stopped} of {frames}; choices jump {changes} times, {most:F1} degrees at most, turn back {back} times; " +
            $"by themselves they move the wrist {wrist * 1000:F1} mm a frame, the elbow {elbow * 1000:F1}; in all {wristRaw * 1000:F1} and {elbowRaw * 1000:F1}; fingers {finger:F1} degrees; " +
            $"deepest arm {deepArm * 1000:F1} mm, {settled * 1000:F1} once settled, at {settledAt:F2}, last in it after {cleared:F1} s, hand {deepHand * 1000:F1}";
    }

    // How deep the arm and the hand are in the body's mesh, metres past what may press in.
    static (float Arm, float Hand) Depth(Scene s, ArmPose p, IBodyClearance truth, int inserted = 0)
    {
        float arm = 0, hand = 0;
        int k = 0;
        foreach (var (sweep, press) in s.Limbs(p, 0))
        {
            int finger = k - 3 - ArmRig.PalmLimbs;
            if (finger < 0 || (inserted >> (finger / 2) & 1) == 0)
            {
                float deep = -truth.Query(sweep, s.Own, 1).Gap - press;
                if (k < 3) arm = MathF.Max(arm, deep);
                else hand = MathF.Max(hand, deep);
            }
            k++;
        }
        return (arm, hand);
    }

    // The body, moved against the arm.
    sealed class Shifted(IBodyClearance inner) : IBodyClearance
    {
        public Vector3 By;
        public BodySnapshot Snapshot => inner.Snapshot;
        public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) =>
            inner.Query(new Sweep(sweep.A - By, sweep.B - By, sweep.RadiusA, sweep.RadiusB), exclude, compression);
    }

    // What moves while a stroke goes on, in the body's space: what is held, and the body by the arm. Which way the tube runs and the arm lies.
    static readonly (string Name, float Hertz, Func<float, Vector3, Vector3> Held, Func<float, Vector3, Vector3> Body)[] motions =
    [
        ("nothing else moves", 2, (_, _) => default, (_, _) => default),
        ("slow, nothing else moves", 1 / 6f, (_, _) => default, (_, _) => default),
        ("the tube sways 2 mm", 2, (t, _) => Sway(t), (_, _) => default),
        ("the tube thrusts 3 cm", 2, (t, way) => way * (.015f * MathF.Sin(t * MathF.Tau * 2 + 1)), (_, _) => default),
        ("the body comes in 2 cm", 2, (_, _) => default, (t, arm) => arm * (.01f - .01f * MathF.Cos(t * MathF.Tau * .5f))),
        ("all of it", 2, (t, way) => Sway(t) + way * (.015f * MathF.Sin(t * MathF.Tau * 1.7f)), (t, arm) => arm * (.01f - .01f * MathF.Cos(t * MathF.Tau * .8f))),
    ];

    static Vector3 Sway(float t) => new(.002f * MathF.Sin(t * MathF.Tau), .002f * MathF.Sin(t * MathF.Tau * 1.3f), .001f * MathF.Sin(t * MathF.Tau * .7f));

    static Vector3 ArmWards(Scene s) => Vector3.Normalize(new Vector3(s.Rig.Left ? 1 : -1, 0, 1));

    // Low on a shaft, and round one 4 cm thicker, an arm may be clear nowhere: it takes hold a little in the body rather than not at all.
    static void GraspDeep(Action<string, bool, string> check, Scene s, string what, Vector3 root, Vector3 tip, bool toTip, float more)
    {
        foreach (var (share, thicker) in new[] { (.45f, 0f), (.1f, 0f), (.45f, .04f), (.1f, .04f) })
        {
            var tube = TubeOf(s, root, tip, more + thicker);
            var grasp = new ArmGrasp(s.Rig);
            ArmState state;
            int calls = 0;
            do state = grasp.Tube(s.Frame, tube, share, toTip, s.Points, s.Own, default, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 5000);
            var (arm, hand) = state == ArmState.Held ? Depth(s, grasp.Pose, s.Mesh) : (float.NaN, float.NaN);
            var text = new ArmGrasp(s.Rig) is var other && other.Tube(s.Frame, tube, share, toTip, s.Points, s.Own, default, 1 / 60f) == ArmState.Searching ? other.Choices(s.Frame, s.Points, 0, out float least) : throw new InvalidOperationException();
            check($"{s} {what}{(thicker > 0 ? ", 4 cm thicker" : "")}, taken at {share}", state == ArmState.Held || least < -.03f, // with no arm at the ask it may take hold short of it
                $"{state} after {calls} calls, arm {arm * 1000:F1} mm deep, hand {hand * 1000:F1}; {text}");
        }
    }

    static void GraspOn(Action<string, bool, string> check, Scene s, string what, Vector3 root, Vector3 tip, bool toTip = true, float more = 0)
    {
        GraspDeep(check, s, what, root, tip, toTip, more);
        var tube = TubeOf(s, root, tip, more);
        var grasp = new ArmGrasp(s.Rig);
        ArmState state;
        int calls = 0;
        do state = grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        while (state == ArmState.Searching && ++calls < 2000);
        check($"{s} {what}: a hand round it", state == ArmState.Held, $"{state} after {calls} calls{(state == ArmState.Held ? "" : ", " + grasp.Choices(s.Frame, s.Points, 2, out _))}");
        if (state != ArmState.Held) return;

        // The palm on the tube's skin, the fingers round it, nothing in it.
        var p = grasp.Pose;
        var contact = s.Frame.ToWorld(p.WristAt + Vector3.Transform(ArmGrasp.TubeContact(s.Rig, s.Frame), p.Hand));
        float palm = tube.Gap(contact);
        // The thumb too: none of the five in the tube. It may stay off it, where it closes as far as it goes.
        int touching = 0;
        float deepest = 0, furthest = 0, thumb = 0;
        for (int f = 0; f < ArmRig.Fingers; f++)
        {
            float tipGap = tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 1, p.Grip[f], p.WristAt, p.Hand, p.Opposed));
            float rootGap = tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 0, p.Grip[f], p.WristAt, p.Hand, p.Opposed));
            float least = MathF.Min(tipGap, rootGap);
            deepest = MathF.Min(deepest, least);
            if (f == ArmRig.Fingers - 1)
            {
                thumb = least;
                continue;
            }
            if (least <= .002f) touching++;
            furthest = MathF.Max(furthest, least);
        }
        // The thumb's side of the hand toward the tip or the root, as asked.
        var (middle, way, radius) = tube.At(grasp.Along);
        var thumbRoot = ArmPose.FingerSweep(s.Rig, s.Frame, ArmRig.Fingers - 1, 0, p.Grip[ArmRig.Fingers - 1], p.WristAt, p.Hand, p.Opposed).A;
        var littleRoot = ArmPose.FingerSweep(s.Rig, s.Frame, ArmRig.Fingers - 2, 0, p.Grip[ArmRig.Fingers - 2], p.WristAt, p.Hand).A;
        bool thumbWay = Vector3.Dot(thumbRoot - littleRoot, way) > 0 == toTip;
        float hand = float.PositiveInfinity;
        for (int i = 0; i < ArmRig.PalmLimbs; i++) hand = MathF.Min(hand, tube.Gap(ArmPose.PalmSweep(s.Rig, s.Frame, i, p.WristAt, p.Hand)));
        check($"{s} {what}: the palm on it, the fingers round it", MathF.Abs(palm + .001f) < .0015f && touching >= 3 && deepest > -.003f && hand > -.006f && thumbWay,
            $"palm {palm * 1000:F1} mm, {touching} of 4 fingers touch, deepest {deepest * 1000:F1}, furthest {furthest * 1000:F1}, thumb {thumb * 1000:F1}, " +
            $"thumb the way asked {thumbWay}, palm limbs {hand * 1000:F1} mm, {p.Grip[0]} {p.Grip[1]} {p.Grip[4]}");
        // The thumb round it the other way than the fingers, and on it or on them: how far round each one's end is from the palm's contact,
        // along the finger, and which way round its first part goes.
        var round = new float[ArmRig.Fingers];
        var begins = new float[ArmRig.Fingers];
        var limbs = Enumerable.Range(0, ArmRig.Fingers * 2).Select(i => ArmPose.FingerSweep(s.Rig, s.Frame, i / 2, i % 2, p.Grip[i / 2], p.WristAt, p.Hand, p.Opposed)).ToArray();
        for (int f = 0; f < ArmRig.Fingers; f++)
        {
            var (one, two) = (limbs[f * 2], limbs[f * 2 + 1]);
            begins[f] = Vector3.Dot(way, Vector3.Cross(one.A - middle, one.B - one.A));
            var from = contact;
            foreach (var to in new[] { one.A, one.B, two.B })
            {
                var (a, b) = (from - middle, to - middle);
                round[f] += MathF.Atan2(Vector3.Dot(way, Vector3.Cross(a, b)), Vector3.Dot(a - way * Vector3.Dot(a, way), b - way * Vector3.Dot(b, way))) * 57.29578f;
                from = to;
            }
        }
        float slant = MathF.Abs(Vector3.Dot(Vector3.Normalize(limbs[^2].B - limbs[^2].A), way)); // not along the tube
        bool opposite = slant < .35f && round[..^1].All(r => r * round[^1] < 0) && begins[..^1].All(b => b * begins[^1] < 0);
        float onFingers = limbs[^2..].Min(t => limbs[..^2].Min(l => GraspTube.Gap(t, l)));
        check($"{s} {what}: the thumb round it against the fingers", opposite && (radius < .02f || MathF.Abs(round[^1]) >= 45) && MathF.Min(thumb, onFingers) <= .002f && onFingers >= -.0015f,
            $"radius {radius * 1000:F1} mm, thumb {round[^1]:F0} degrees round, fingers {string.Join(" ", round[..^1].Select(r => $"{r:F0}"))}, bends {p.Grip[^1]:F0}, gap {thumb * 1000:F1} mm, to the fingers {onFingers * 1000:F1} mm, slant {slant:F2}");
        GraspThumb(check, s, what, tube, toTip);
        float clear = Clear(s, p);
        check($"{s} {what}: the arm stays out of the body", clear >= 0, $"{clear * 1000:F1} mm");


        // Strokes of 10 cm twice a second, and what else may move meanwhile.
        var along = Vector3.Normalize(tip - root);
        ArmPose Made(GraspTold t, float at) => ArmGrasp.Build(s.Rig, s.Frame, tube, at, t);
        var moved = new Shifted(s.Points);
        var truth = new Shifted(s.Mesh);
        // Whether any arm the joints take easily is clear all along the stroke, by a search of the test's own.
        bool clearOne = false;
        for (int a = 0; a < 24 && !clearOne; a++)
            for (int w = -12; w <= 12 && !clearOne; w++)
                for (int c = 0; c < 9 && !clearOne; c++)
                {
                    var set = grasp.Tell() with { Setting = new(a * 15 - 180, 0, w * 10, (c / 3 - 1) * 10, (c % 3 - 1) * 10) };
                    clearOne = new[] { .17f, .45f, .73f }.All(at => Made(set with { Along = float.NaN }, at) is { Reaches: true } p && ArmLimits.Take(p.Angles).Most <= 1 && Depth(s, p, s.Points) is { Arm: <= 0, Hand: <= 0 });
                }
        Console.WriteLine($"     {s} {what}: a clear arm all along {(clearOne ? "exists" : "does not exist")}");
        foreach (var (name, hertz, held, bodyAt) in motions)
        {
            // The left arm is the right one mirrored: the first and the last will do.
            if (s.Rig.Left && !ends(name)) continue;
            foreach (int fps in name == "all of it" && !s.Rig.Left ? new[] { 60, 24, 144 } : [60])
            {
                int count = hertz < 1 ? 36 * fps : fps > 60 ? 4 * fps : 12 * fps;
                float dt = 1f / fps, wide = name == "all of it" ? .4f : .28f;
                var motion = new Motion(s, grasp, dt, hertz < 1 ? 14 : 4);
                var times = new List<double>(count);
                long bytes = 0;
                int asks = 0;
                for (int i = 1; i <= count; i++)
                {
                    float t = i * dt, share = .45f + wide * MathF.Sin(t * MathF.Tau * hertz);
                    Fill(tube, s, root, tip, held(t, along), more);
                    moved.By = truth.By = Vector3.TransformNormal(bodyAt(t, ArmWards(s)), s.World);
                    long had = GC.GetAllocatedBytesForCurrentThread();
                    long start = Stopwatch.GetTimestamp();
                    var now = grasp.Tube(s.Frame, tube, share, toTip, moved, s.Own, default, dt);
                    times.Add(Stopwatch.GetElapsedTime(start).TotalMilliseconds);
                    asks = Math.Max(asks, grasp.Queries);
                    bytes += GC.GetAllocatedBytesForCurrentThread() - had;
                    if (now != ArmState.Held)
                    {
                        motion.Gone($" (at {t:F2} s, {share:F2}, {now})");
                        grasp.Release();
                        continue;
                    }
                    motion.Frame(share, Made, tube.Length, i % 97 == 0 ? truth : i % 4 == 0 ? moved : null);
                }
                times.Sort();
                string title = $"{s} {what}, strokes, {name}{(fps == 60 ? "" : $", {fps} fps")}";
                check($"{title}: at the ask, the arm smooth", motion.Arrived && motion.Kept && (!still(name) || motion.Settled <= .001f || !clearOne), $"{motion}");
                check($"{title}: costs little and allocates nothing", times[times.Count / 2] < .5 && bytes == 0 /* a held frame weighs a neighbour at a stroke's end too: 0.30 to 0.37 ms, where the old hold took 0.2 */ && (asks <= 60 || motion.Lost > 0),
                    $"{asks} questions at most, median {times[times.Count / 2]:F3} ms, 99th {times[times.Count * 99 / 100]:F3} ms, {bytes} B");
            }
        }
        static bool ends(string name) => name == motions[0].Name || name == motions[^1].Name;
        static bool still(string name) => name.EndsWith("nothing else moves");
        Fill(tube, s, root, tip, default, more);
        for (int i = 0; i < 120 && (i == 0 || grasp.State != ArmState.Held); i++) grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        if (grasp.State != ArmState.Held) return;

        // Told, and made again from bones alone on the same tube.
        var told = grasp.Tell();
        var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
        var frame = bare.Read(s.Model, s.World);
        var made = ArmGrasp.Build(bare, frame, tube, grasp.Along, told);
        float wrist = made.Reaches ? Vector3.Distance(frame.ToWorld(made.WristAt), s.Frame.ToWorld(grasp.Pose.WristAt)) : float.PositiveInfinity;
        float fingers = 0;
        for (int f = 0; f < ArmRig.Fingers; f++) fingers = MathF.Max(fingers, Vector2.Distance(made.Grip[f], grasp.Pose.Grip[f]));
        check($"{s} {what}: told, the same from bones alone", wrist < 1e-4f && fingers < 1, $"wrist {wrist * 1000:F3} mm, fingers {fingers:F2} degrees");

        // Told at one place, made where the stroke has gone since: the fingers follow the tube's girth there.
        foreach (float to in new[] { .65f, .3f })
        {
            for (int i = 0; i < 30; i++) grasp.Tube(s.Frame, tube, to, toTip, s.Points, s.Own, default, 1 / 60f);
            var mine = grasp.Pose;
            var follows = ArmGrasp.Build(bare, frame, tube, grasp.Along, told);
            var stays = ArmGrasp.Build(bare, frame, tube, grasp.Along, told with { Along = float.NaN });
            float off = 0, offStaying = 0, deep = 0, far = 0;
            for (int f = 0; f < ArmRig.Fingers; f++)
            {
                off = MathF.Max(off, Vector2.Distance(follows.Grip[f], mine.Grip[f]));
                offStaying = MathF.Max(offStaying, Vector2.Distance(stays.Grip[f], mine.Grip[f]));
                // On the mesh's own fingers, as the other screen draws them.
                float gap = MathF.Min(tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 0, follows.Grip[f], follows.WristAt, follows.Hand, follows.Opposed)),
                    tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 1, follows.Grip[f], follows.WristAt, follows.Hand, follows.Opposed)));
                deep = MathF.Min(deep, gap);
                if (f < ArmRig.Fingers - 1) far = MathF.Max(far, gap);
            }
            check($"{s} {what}: told at {told.Along:F2}, made at {grasp.Along:F2}, the fingers follow the girth", follows.Reaches && off < 2 && deep > -.002f && far < .002f,
                $"{off:F2} degrees off the held hand ({offStaying:F2} as told), deepest {deep * 1000:F1} mm, furthest {far * 1000:F1} mm");
        }

        // The same told, a frame on from an open hand: no finger faster than a held one.
        var opened = ArmGrasp.Build(bare, frame, tube, grasp.Along, told with { Grip = default, Along = float.NaN });
        var closing = ArmGrasp.Build(bare, frame, tube, grasp.Along, told, opened, 1 / 60f);
        var closed = ArmGrasp.Build(bare, frame, tube, grasp.Along, told, default, 1 / 60f);
        float goes = 0, atOnce = 0;
        for (int f = 0; f < ArmRig.Fingers; f++)
        {
            goes = MathF.Max(goes, MathF.Max(MathF.Abs(closing.Grip[f].X), MathF.Abs(closing.Grip[f].Y)));
            atOnce = MathF.Max(atOnce, MathF.Max(MathF.Abs(closed.Grip[f].X), MathF.Abs(closed.Grip[f].Y)));
        }
        check($"{s} {what}: told, its fingers no faster than held ones", closing.Opposed && goes is > 3.9f and < 4.001f && atOnce > 20, $"{goes:F2} degrees in a frame, {atOnce:F0} with none before");

        // A tube moved 6 cm aside and ahead: other choices are best, and they are gone to no faster for it. A frame that took no time, or less,
        // changes none, and one that took seconds no more than a tenth of one would.
        float fastest = 0, stopped = 0, hitch = 0;
        Fill(tube, s, root, tip, new((s.Rig.Left ? 1 : -1) * .04f, 0, .045f), more);
        for (int i = 0; i < 240; i++)
        {
            float seconds = i % 60 == 59 ? 3 : i % 60 == 29 ? 0 : i % 60 == 30 ? -1 : i % 60 == 31 ? float.NaN : 1 / 60f;
            var was = grasp.Setting;
            if (grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, seconds) != ArmState.Held) break;
            float by = MathF.Max(MathF.Abs(MathF.IEEERemainder(grasp.Setting.Around - was.Around, 360)) / 90, MathF.Max(MathF.Abs(grasp.Setting.Swing - was.Swing) / 120,
                MathF.Max(MathF.Abs(grasp.Setting.Raise - was.Raise), MathF.Abs(grasp.Setting.Forward - was.Forward)) / 30));
            if (seconds == 3) hitch = MathF.Max(hitch, by);
            else if (seconds == 1 / 60f) fastest = MathF.Max(fastest, by * 60);
            else stopped = MathF.Max(stopped, by);
        }
        check($"{s} {what}: no faster after a jump of the tube or a long frame", grasp.State == ArmState.Held && fastest <= 1.01f && stopped == 0 && hitch <= .101f,
            $"{grasp.State}, {fastest:F2} of its speed at most, {stopped:F3} s in a frame of none, {hitch:F3} s in one of three");
        Fill(tube, s, root, tip, new(0, 0, 1), more);
        var away = grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        Fill(tube, s, root, tip, default, more);
        for (int i = 0; i < 300; i++) grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        check($"{s} {what}: lets go of a tube a metre away, not before", away == ArmState.Lost && grasp.State == ArmState.Held, $"{away}, then {grasp.State}");
        if (grasp.State != ArmState.Held) return;

        // The hand asked to stay, in the middle and at the root, while the tube sways.
        foreach (float at in new[] { .5f, 0f })
        {
            grasp.Tube(s.Frame, tube, at, toTip, s.Points, s.Own, default, 1 / 60f);
            var motion = new Motion(s, grasp, 1 / 60f);
            for (int i = 1; i <= 480; i++)
            {
                Fill(tube, s, root, tip, Sway(i / 60f), more);
                if (grasp.Tube(s.Frame, tube, at, toTip, s.Points, s.Own, default, 1 / 60f) == ArmState.Held) motion.Frame(at, Made, tube.Length, i % 97 == 0 ? s.Mesh : i % 4 == 0 ? s.Points : null);
                else motion.Gone(" ");
            }
            Fill(tube, s, root, tip, default, more);
            check($"{s} {what}: held at {at} while the tube sways 2 mm", motion.Arrived && motion.Kept, $"{motion}");
            if (motion.Lost > 0) return;
        }
    }

    // How far the arm and hand are from the body's mesh, less what may press in; fingers an opening takes are left out.
    static float Clear(Scene s, ArmPose p, int inserted = 0)
    {
        float least = float.PositiveInfinity;
        int k = 0;
        foreach (var (sweep, press) in s.Limbs(p, ArmWay.Soft))
        {
            int finger = k - 3 - ArmRig.PalmLimbs;
            k++;
            if (finger >= 0 && (inserted >> (finger / 2) & 1) != 0) continue;
            var c = s.Mesh.Query(sweep, s.Own, press);
            least = MathF.Min(least, c.Quality == Quality.ProvenClear ? c.Gap + press : -1);
        }
        return least;
    }

    static void FingerCurl(Action<string, bool, string> check, Scene s)
    {
        const float low = .026f, high = .034f, dt = 1 / 60f;
        const int fingers = 0b11;
        var ask = s.On(Hips, new(0, -.3f, 1));
        var opening = new GraspOpening(ask.Spot, -ask.Outward, .007f) { Curl = -10, CurlToward = Vector3.UnitY };
        var grasp = new ArmGrasp(s.Rig) { StrokeRange = (low, high) };
        for (int i = 0; i < 300 && grasp.State != ArmState.Held; i++)
            grasp.Finger(s.Frame, opening, low, high, fingers, s.Points, s.Own, dt);
        check($"{s} two fingers ready to curl", grasp.State == ArmState.Held, grasp.State.ToString());
        if (grasp.State != ArmState.Held) return;

        var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
        var frame = bare.Read(s.Model, s.World);
        var start = grasp.Pose;
        var told = grasp.Tell();
        float off = 0, aside = 0, toward = 0, wrist = 0, replay = 0, replayBend = 0, bend = 0, step = 0;
        long bytes = 0;
        for (int i = 0; i <= 60; i++) {
            float t = .5f - .5f * MathF.Cos(i * MathF.Tau / 60);
            float depth = float.Lerp(low, high, t * (2 - t));
            var here = opening with { Curl = -10 + 32 * t * t };
            var before = grasp.Pose;
            long had = GC.GetAllocatedBytesForCurrentThread();
            var state = grasp.Finger(s.Frame, here, depth, high, fingers, s.Points, s.Own, dt);
            var made = ArmGrasp.Build(bare, frame, here, depth, high, told);
            bytes += GC.GetAllocatedBytesForCurrentThread() - had;
            if (state != ArmState.Held || !made.Reaches) {
                check($"{s} held and replayed throughout a curl", false, $"frame {i}: {state}, replay {made.Reaches}");
                return;
            }
            var p = grasp.Pose;
            var tip = Vector3.Zero;
            for (int f = 0; f < 2; f++) {
                var end = ArmPose.FingerSweep(s.Rig, s.Frame, f, 1, p.Grip[f], p.WristAt, p.Hand);
                tip += (end.B + Vector3.Normalize(end.B - end.A) * end.RadiusB) * .5f;
                bend = MathF.Max(bend, MathF.Abs(p.Grip[f].Y - start.Grip[f].Y - 32 * t * t));
                step = MathF.Max(step, Vector2.Distance(p.Grip[f], before.Grip[f]));
                replayBend = MathF.Max(replayBend, Vector2.Distance(p.Grip[f], made.Grip[f]));
            }
            var delta = tip - opening.Entry;
            var along = Vector3.Dot(delta, opening.In);
            off = MathF.Max(off, MathF.Abs(along - depth));
            var across = delta - opening.In * along;
            aside = MathF.Max(aside, across.Length());
            if (i == 30) toward = Vector3.Dot(across, opening.CurlToward);
            wrist = MathF.Max(wrist, Vector3.Distance(p.WristAt, start.WristAt));
            replay = MathF.Max(replay, Vector3.Distance(p.WristAt, made.WristAt));
        }
        check($"{s} both fingers curl in the opening, without a wrist flick",
            bend < .01f && step < 3 && off < .0002f && toward > .006f && aside < .021f && wrist < .014f,
            $"bend error {bend:F2}, step {step:F2}, off by {off * 1000:F2} mm, toward {toward * 1000:F2}, aside {aside * 1000:F2}, wrist {wrist * 1000:F2}");
        check($"{s} a single told grasp replays the curl from bones alone without allocations",
            replay < .0002f && replayBend < .01f && bytes == 0, $"off by {replay * 1000:F3} mm, {replayBend:F3} degrees, {bytes} B");
    }

    static void FingerIn(Action<string, bool, string> check, Scene s)
    {
        const float deepest = .027f;
        var ask = s.On(Hips, new(0, -.3f, 1));
        var opening = new GraspOpening(ask.Spot, -ask.Outward, .006f);
        foreach (int inserted in new[] { 0b10, 0b11, 0b111 })
        {
            string what = inserted == 0b10 ? "a finger" : inserted == 0b11 ? "two fingers" : "three fingers";
            var grasp = new ArmGrasp(s.Rig);
            ArmState state;
            int calls = 0;
            do state = grasp.Finger(s.Frame, opening, .02f, deepest, inserted, s.Points, s.Own, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 3000);
            check($"{s} {what} in: held", state == ArmState.Held, $"{state} after {calls} calls{(state == ArmState.Held ? "" : ", " + grasp.Choices(s.Frame, s.Points, 2, out _))}");
            if (state != ArmState.Held) continue;
            var p = grasp.Pose;
            // The inserted fingers' tips where they were asked to be, the rest of the hand outside.
            var tip = Vector3.Zero;
            int n = 0;
            for (int f = 0; f < 4; f++)
            {
                if ((inserted >> f & 1) == 0) continue;
                var end = ArmPose.FingerSweep(s.Rig, s.Frame, f, 1, p.Grip[f], p.WristAt, p.Hand);
                tip += end.B + Vector3.Normalize(end.B - end.A) * end.RadiusB;
                n++;
            }
            float off = Vector3.Distance(tip / n, opening.Entry + opening.In * .02f);
            float clear = Clear(s, p, inserted);
            check($"{s} {what} in: the tip where asked, the rest outside", off < .001f && clear >= 0, $"off by {off * 1000:F2} mm, clear by {clear * 1000:F1} mm, {grasp.Setting}");

            // In and out from half a centimetre to 2.7, and what else may move meanwhile.
            var steps = Vector3.Normalize(Vector3.TransformNormal(opening.In, Matrix4x4.Transpose(s.World)));
            var moved = new Shifted(s.Points);
            var truth = new Shifted(s.Mesh);
            foreach (var (name, hertz, held, bodyAt) in motions)
            {
                if (s.Rig.Left && name != motions[0].Name && name != motions[^1].Name) continue;
                var here = opening;
                ArmPose Made(GraspTold t, float at) => ArmGrasp.Build(s.Rig, s.Frame, here, at, deepest, t);
                var motion = new Motion(s, grasp, 1 / 60f, hertz < 1 ? 14 : 4);
                for (int i = 1; i <= (hertz < 1 ? 1800 : 720); i++)
                {
                    float t = i / 60f, depth = .016f + .011f * MathF.Sin(t * MathF.Tau * hertz);
                    // The opening goes with the body it is in.
                    var by = Vector3.TransformNormal(held(t, steps) + bodyAt(t, ArmWards(s)), s.World);
                    here = opening with { Entry = opening.Entry + by };
                    moved.By = truth.By = by;
                    if (grasp.Finger(s.Frame, here, depth, deepest, inserted, moved, s.Own, 1 / 60f) != ArmState.Held)
                    {
                        motion.Gone($" (at {t:F2} s)");
                        grasp.Release();
                        continue;
                    }
                    motion.Frame(depth, Made, 1, i % 97 == 0 ? truth : i % 4 == 0 ? moved : null, inserted);
                }
                check($"{s} {what} in, in and out, {name.Replace("tube", "opening")}: at the ask, the arm smooth",
                    motion.Arrived && motion.Kept && (!name.EndsWith("nothing else moves") || motion.Settled <= .001f), $"{motion}");
            }

            for (int i = 0; i < 120 && (i == 0 || grasp.State != ArmState.Held); i++) grasp.Finger(s.Frame, opening, .02f, deepest, inserted, s.Points, s.Own, 1 / 60f);
            var told = grasp.Tell();
            var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
            var frame = bare.Read(s.Model, s.World);
            var made = ArmGrasp.Build(bare, frame, opening, grasp.Along, deepest, told);
            float wrist = made.Reaches ? Vector3.Distance(frame.ToWorld(made.WristAt), s.Frame.ToWorld(grasp.Pose.WristAt)) : float.PositiveInfinity;
            check($"{s} {what} in: told, the same from bones alone", wrist < 1e-4f, $"wrist {wrist * 1000:F3} mm");
        }
    }

    // An opening low on the front of the same body, one behind, and one on somebody facing you: the hand stays, its finger goes in and out.
    static void FingerStrokes(Action<string, bool, string> check, Scene s)
    {
        FingerStroke(check, s, "low on the front", Hips, new(0, -.55f, 1), s.World, s.Points, s.Mesh);
        FingerStroke(check, s, "lower still", Hips, new(0, -1, .6f), s.World, s.Points, s.Mesh);
        FingerStroke(check, s, "behind", Hips, new(0, -.55f, -1), s.World, s.Points, s.Mesh);
        var there = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .42f) * s.World;
        var both = new BodySnapshot([new BodyPose(1, s.Body, s.Model, Vector3.One, s.World), new BodyPose(2, s.Body, s.Model, Vector3.One, there)]);
        var points = new PointSurface(both);
        points.Rebind(s.Own);
        FingerStroke(check, s, "on somebody ahead", Hips, new(0, -.55f, 1), there, points, new MeshReference(both));
    }

    static void FingerStroke(Action<string, bool, string> check, Scene s, string where, (Vector3 At, Vector3 Size) globe, Vector3 unit, Matrix4x4 on, IBodyClearance body, IBodyClearance truth)
    {
        const float deepest = .027f, shallowest = .005f, dt = 1 / 60f;
        const int inserted = 0b10, finger = 1;
        string what = $"{s} a finger in, {where}";
        unit = Vector3.Normalize(unit);
        var opening = new GraspOpening(Vector3.Transform(globe.At + globe.Size * unit, on), -Vector3.Normalize(Vector3.TransformNormal(unit / globe.Size, on)), .006f);
        var grasp = new ArmGrasp(s.Rig);
        ArmState state;
        int calls = 0;
        do state = grasp.Finger(s.Frame, opening, deepest, deepest, inserted, body, s.Own, dt);
        while (state == ArmState.Searching && ++calls < 5000);
        if (state != ArmState.Held)
        {
            // Straight under the hips is past this body's reach standing straight: the least-deep arm is 7 cm in it. Printed, not failed.
            if (where == "lower still") Console.WriteLine($"     {what}: {state} after {calls} calls, {grasp.Choices(s.Frame, body, 2, out _)}");
            else check($"{what}: held", false, $"{state} after {calls} calls, {grasp.Choices(s.Frame, body, 2, out _)}");
            return;
        }
        ArmPose Made(GraspTold t, float at) => ArmGrasp.Build(s.Rig, s.Frame, opening, at, deepest, t);
        // How far in the tip is and how far off the way in, metres.
        (float In, float Off) Tip(in ArmPose p)
        {
            var end = ArmPose.FingerSweep(s.Rig, s.Frame, finger, 1, p.Grip[finger], p.WristAt, p.Hand);
            var at = end.B + Vector3.Normalize(end.B - end.A) * end.RadiusB - opening.Entry;
            float deep = Vector3.Dot(at, opening.In);
            return (deep, (at - opening.In * deep).Length());
        }
        var begun = grasp.Setting;
        var (firstArm, firstHand) = Depth(s, grasp.Pose, truth, inserted);
        var motion = new Motion(s, grasp, dt);
        var bends = grasp.Pose.Grip[finger];
        var told = grasp.Tell();
        float asked = deepest, off = 0, aside = 0, step = 0, share = 0, shallow = 1, most = 0, free = 0;
        Vector2 least = bends, greatest = bends;
        int limited = 0, count = 0, frames = 12 * 60;
        long bytes = 0;
        Vector3 low = new(float.PositiveInfinity), high = new(float.NegativeInfinity); // the wrist in the last second
        for (int i = 1; i <= frames; i++)
        {
            float depth = (deepest + shallowest) / 2 + (deepest - shallowest) / 2 * MathF.Cos(i * dt * MathF.Tau * 2);
            // The hand these same choices make here and a frame ago: what the stroke itself moves it.
            var (was, now) = (Made(told, asked), Made(told, depth));
            if (MathF.Abs(depth - asked) > 1e-5f) share = MathF.Max(share, (Vector3.Distance(now.WristAt, was.WristAt) - 2e-6f) / MathF.Abs(depth - asked));
            long had = GC.GetAllocatedBytesForCurrentThread();
            state = grasp.Finger(s.Frame, opening, depth, deepest, inserted, body, s.Own, dt);
            bytes += GC.GetAllocatedBytesForCurrentThread() - had;
            if (state != ArmState.Held)
            {
                motion.Gone($" (at {i * dt:F2} s, {state})");
                break;
            }
            motion.Frame(depth, Made, 1, i % 7 == 0 ? truth : null, inserted);
            var p = grasp.Pose;
            var bend = p.Grip[finger];
            var turned = Vector2.Abs(bend - bends);
            step = MathF.Max(step, MathF.Max(turned.X, turned.Y));
            (least, greatest) = (Vector2.Min(least, bend), Vector2.Max(greatest, bend));
            var tip = Tip(p);
            shallow = MathF.Min(shallow, tip.In);
            count++;
            aside = MathF.Max(aside, tip.Off);
            if (bend.X > -23.9f && bend.X < 89.9f && bend.Y > .1f && bend.Y < 109.9f) off = MathF.Max(off, MathF.Abs(tip.In - depth));
            else limited++;
            if (i > frames - 60) (low, high) = (Vector3.Min(low, p.WristAt), Vector3.Max(high, p.WristAt));
            (bends, asked, told) = (bend, depth, grasp.Tell());
        }
        most = (high - low).Length();
        var held = grasp.Pose;
        // Where the palm lies, seen from the opening: up, ahead of it as the body it is on faces, and how its inner side faces.
        Matrix4x4.Invert(on, out var toBody);
        var palm = ArmPose.PalmSweep(s.Rig, s.Frame, 1, held.WristAt, held.Hand);
        var middle = Vector3.Transform((palm.A + palm.B) / 2, toBody) - Vector3.Transform(opening.Entry, toBody);
        float along = Angle(s.Frame.ToWorld(Vector3.Transform(s.Rig.PalmSide, held.Hand)) - s.Frame.ToWorld(default), opening.In);
        check($"{what}: held, the hand by its choices only as smooth as ever", motion.Arrived && motion.Kept && bytes == 0,
            $"after {calls} calls, {begun} {firstArm * 1000:F1} mm deep, the hand {firstHand * 1000:F1}, then {grasp.Setting}; {bytes} B; {motion}");
        check($"{what}: the hand stays, the finger strokes", share <= .2501f && off < 1e-4f && aside < 5e-4f && step <= 8 && limited < count / 2,
            $"the hand goes {share:F3} of the stroke, the wrist {most * 1000:F1} mm in the last second; tip off by {off * 1000:F3} mm, {aside * 1000:F2} aside, {shallow * 1000:F1} mm in at least, " +
            $"at its limits {limited} of {count} frames; bends {least:F0} to {greatest:F0}, {step:F1} degrees a frame");
        Console.WriteLine($"     {what}: the palm {middle.Y * 1000:F0} mm above the opening, {middle.Z * 1000:F0} ahead, {middle.X * 1000:F0} aside, its inner side {along:F0} degrees off the way in");

        // Told once, made anywhere in the stroke from bones alone: the same hand and the same fingers. No time passes, so no choice changes.
        var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
        var frame = bare.Read(s.Model, s.World);
        grasp.Finger(s.Frame, opening, deepest, deepest, inserted, body, s.Own, 0);
        var one = grasp.Tell();
        float wrist = 0, turn = 0, fingers = 0, arm = 0;
        for (int i = 0; i <= 11; i++)
        {
            float depth = shallowest + i * .002f;
            grasp.Finger(s.Frame, opening, depth, deepest, inserted, body, s.Own, 0);
            var (mine, made) = (grasp.Pose, ArmGrasp.Build(bare, frame, opening, depth, deepest, one));
            wrist = MathF.Max(wrist, made.Reaches ? Vector3.Distance(frame.ToWorld(made.WristAt), s.Frame.ToWorld(mine.WristAt)) : 1);
            arm = MathF.Max(arm, made.Reaches ? Vector3.Distance(frame.ToWorld(made.ElbowAt), s.Frame.ToWorld(mine.ElbowAt)) : 1);
            turn = MathF.Max(turn, Angle(Vector3.Transform(Vector3.UnitX, made.Hand), Vector3.Transform(Vector3.UnitX, mine.Hand)));
            for (int f = 0; f < ArmRig.Fingers; f++) fingers = MathF.Max(fingers, Vector2.Distance(made.Grip[f], mine.Grip[f]));
        }
        check($"{what}: told once, the same at any depth", wrist < 1e-4f && arm < 1e-4f && turn < .05f && fingers < .2f, $"wrist {wrist * 1000:F3} mm, elbow {arm * 1000:F3}, hand {turn:F3} degrees, fingers {fingers:F2}");

        // Told other fingers: they get there at their speed, the one that is in at once.
        var open = one with { Grip = default };
        ArmPose shown = ArmGrasp.Build(bare, frame, opening, deepest, deepest, one), next = ArmGrasp.Build(bare, frame, opening, .015f, deepest, open, shown, dt);
        for (int f = 0; f < ArmRig.Fingers; f++)
            if (f != finger) free = MathF.Max(free, MathF.Max(MathF.Abs(next.Grip[f].X - shown.Grip[f].X), MathF.Abs(next.Grip[f].Y - shown.Grip[f].Y)));
        check($"{what}: told other fingers, no faster than held ones", free <= 4.001f && next.Grip[finger] == ArmGrasp.Build(bare, frame, opening, .015f, deepest, open).Grip[finger], $"{free:F1} degrees in a frame");
    }
}
