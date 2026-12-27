using Ape;
using System.Numerics;
using System.Runtime.InteropServices;

static partial class ArmTests
{
    public static void RunDriver(Action<string, bool, string> check)
    {
        var body = Body();
        foreach (bool left in new[] { false, true })
        {
            var s = new Scene(body, left, Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(3, 0, -2));
            var arms = new List<ArmPose>();
            foreach (var unit in new Vector3[] { new(.5f, -.6f, .8f), new(-.6f, .1f, .8f), new(.2f, .8f, .8f),
                new(.8f, .3f, .4f), new(.25f, -.25f, 1), new(-.3f, -.8f, .7f) })
                foreach (var globe in new[] { Torso, Hips })
                    if (s.Find(s.On(globe, unit with { X = unit.X * s.Rig.Out })) is { State: ArmState.Held } found)
                        arms.Add(found.Solver.Pose);
            bool Straight(ArmPose a, ArmPose b) => ArmFlow.Straight(s.Rig, s.Frame, a, b, s.Points, s.Own);
            var (first, far) = (from a in arms from b in arms where !Straight(a, b) select (a, b)).DefaultIfEmpty().MaxBy(p => Travel(p.a, p.b));
            var near = arms.FirstOrDefault(a => Travel(first, a) > .02f && Straight(first, a));
            check($"{s} has a straight change and a way round", first.Reaches && near.Reaches && far.Reaches, $"{arms.Count} held arms");
            if (!first.Reaches || !near.Reaches) continue;

            foreach (int fps in new[] { 30, 60, 144 })
            {
                DriverTrace(check, s, fps, first, near, far);
                DriverMotion(check, s, fps, first);
                DriverHold(check, s, fps, first, near, far);
            }
            DriverSearch(check, s, first, near, far);
            DriverWays(check, s, first, far);
            DriverElbow(check, s, first);
        }
    }

    static bool SameModel(Matrix4x4[] a, Matrix4x4[] b) =>
        MemoryMarshal.AsBytes(a.AsSpan()).SequenceEqual(MemoryMarshal.AsBytes(b.AsSpan()));

    // The placed hand, driven by hand. The script below decides when it leaves, stands and turns.
    sealed class PlacedHand(Scene s, float dt, bool bound = false)
    {
        readonly ArmWay way = new(s.Rig), over = new(s.Rig);
        readonly ArmFlow aim = new(s.Rig), flow = new(s.Rig);
        ArmPose shown, from;
        public float Weight, Share, Hung;
        public bool Moves => (from.Reaches ? over : way).Moves;
        public bool Across => from.Reaches;

        public void Leave()
        {
            (from, Share) = (shown, 0);
            over.Release();
            aim.Release();
            flow.Anew();
        }

        public ArmPose Stay()
        {
            from = default;
            aim.Release();
            flow.Anew();
            return shown;
        }

        public void Draw(ArmPose pose, Matrix4x4[] model, int direction, bool quick = false)
        {
            var arm = aim.Next(s.Frame, pose, dt);
            if (from.Reaches)
            {
                Weight = 1;
                way.Release();
                way.Keep(model);
                from.Write(s.Rig, s.Frame, model, s.World);
                var start = s.Rig.Read(model, s.World);
                Find(over, start);
                Share = over.Go(Share, direction, dt, start, model, s.World, arm, .15f, 1.25f, quick ? 3 : 1, bound);
                if (Share > 0) shown = over.Write(Share, start, arm, model, s.World, flow, dt);
                else (shown = flow.Next(s.Frame, from, dt)).Write(s.Rig, s.Frame, model, s.World);
                Hung = MathF.Min(1, Hung + dt / .25f);
                if (Hung < 1) way.Hang(Hung, model);
                if (Share >= 1) from = default;
            }
            else if (Weight >= 1 && direction > 0)
            {
                float came = way.Found ? way.Pushing : over.Found ? over.Pushing : 0;
                way.Release();
                over.Release();
                Hung = 1;
                (shown = flow.Next(s.Frame, arm, dt, pushed: came > 0 ? came : aim.Eases ? ArmFlow.Push : 0)).Write(s.Rig, s.Frame, model, s.World);
            }
            else
            {
                Find(way, s.Frame);
                Weight = way.Go(Weight, direction, dt, s.Frame, model, s.World, arm, direction < 0 ? .6f : .15f, 1.25f, direction < 0 ? 1 : 3, bound);
                shown = way.Write(Weight, s.Frame, arm, model, s.World, flow, dt, MathF.Min(1, Weight * 4));
                Hung = ArmWay.Hanging(way.At(Weight));
            }

            void Find(ArmWay path, ArmFrame frame)
            {
                if (!path.Found && !path.Find(frame, model, s.World, arm, s.Points, s.Own, 2500))
                    path.Take(frame, model, s.World, arm);
            }
        }
    }

    // Both hands get the same solved arm. Only the reference decides by hand how far to go and when to turn.
    static void DriverHold(Action<string, bool, string> check, Scene s, int fps, ArmPose first, ArmPose near, ArmPose far)
    {
        float dt = 1f / fps;
        var rig = s.Rig;
        var actual = s.Model.ToArray();
        var expected = s.Model.ToArray();
        var original = s.Model.ToArray();
        var last = s.Model.ToArray();
        var told = first.Tell(s.Frame);
        foreach (var trip in new[] { "out", "halt out", "held", "moving", "straight", "over", "halt over", "resume over",
            "change at rest", "live return", "elbow", "retake" })
        {
            // Same commands at the old pace for distances, and at the driver's pace for exact model and state checks.
            var old = new PlacedHand(s, dt);
            var hand = new PlacedHand(s, dt, true);
            ArmPose? stopped = null;
            var driver = new ArmDriver(rig);
            s.Model.CopyTo(actual, 0);
            var pose = first;
            bool ok = true, quick = trip == "change at rest";
            int frames = 0, different = 0;
            long bytes = 0;
            float step = 0;
            Vector3 error = default;
            var state = ArmProgress.Home;
            var drive = new ArmDrive(dt, Queries: 2500);

            void Frame(int direction, ArmPose goal, ArmDrive how)
            {
                actual.CopyTo(last, 0);
                s.Model.CopyTo(actual, 0);
                s.Model.CopyTo(expected, 0);
                s.Model.CopyTo(original, 0);
                old.Draw(stopped ?? pose, original, how.Back && !old.Across ? -1 : direction, quick);
                hand.Draw(pose, expected, direction, quick);
                long before = GC.GetAllocatedBytesForCurrentThread();
                state = driver.Write(how, s.Frame, goal, actual, s.World, s.Points, s.Own);
                bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                frames++;
                if (different == 0 && !SameModel(expected, actual)) different = frames;
                ok &= hand.Weight == driver.Weight && driver.Stands == (!hand.Moves && (!hand.Across || hand.Hung >= 1));
                ok &= hand.Across == (driver.Phase == ArmPhase.Over);
                for (int b = 0; b < actual.Length; b++)
                {
                    if (rig.Carrier[b] < 0) continue;
                    float miss = Measure(b, default);
                    if (b == rig.Fore) error.X = MathF.Max(error.X, miss);
                    if (b == rig.Hand) error.Y = MathF.Max(error.Y, miss);
                }
                foreach (var (b, finger, past, inHand) in rig.FingerParts)
                    if (past)
                    {
                        Matrix4x4.Invert(inHand, out var local);
                        error.Z = MathF.Max(error.Z, Measure(b, Vector3.Transform(rig.FingerLimbs[2 * finger + 1].B, local)));
                    }
            }

            float Measure(int b, Vector3 point)
            {
                var now = Vector3.Transform(point, actual[b]);
                step = MathF.Max(step, Vector3.Distance(now, Vector3.Transform(point, last[b])));
                return Vector3.Distance(now, Vector3.Transform(point, original[b]));
            }

            void Halt()
            {
                float start = hand.Across ? hand.Share : hand.Weight;
                ok &= !driver.Stands;
                for (int i = 0; i < fps && !driver.Stands; i++) Frame(0, default, drive with { Halt = true });
                float stop = hand.Across ? hand.Share : hand.Weight;
                ok &= driver.Stands && stop > start && stop < 1;
                for (int i = 0; i < fps / 4; i++) Frame(0, default, drive with { Halt = true });
                ok &= driver.Stands && stop == (hand.Across ? hand.Share : hand.Weight);
            }

            void Arrive()
            {
                for (int i = 0; i < 2 * fps; i++) Frame(1, pose, drive);
                ok &= driver.Phase == ArmPhase.There && driver.Weight == 1 && state == ArmProgress.There;
            }

            void Swing(float angle, bool back)
            {
                // The handle's positive turn is inward.
                pose = rig.Build(s.Frame, told with { Swing = told.Swing - angle }, out _);
                long before = GC.GetAllocatedBytesForCurrentThread();
                var target = rig.SwingElbow(s.Frame, first, -angle, 0, 1.2f, out var reached);
                bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                ok &= reached == -angle;
                Frame(back ? -1 : 1, target, drive with { Back = back });
            }

            while (hand.Weight < .2f && frames < fps) Frame(1, first, drive);
            ok &= driver.Phase == ArmPhase.Out && driver.Weight is > 0 and < 1;
            if (trip == "halt out" || quick) Halt();
            if (trip is not ("out" or "halt out") && !quick) Arrive();
            // Report the change itself without counting the first reach again. Still check every step.
            if (trip is not ("out" or "halt out" or "held")) error = default;
            if (trip == "straight")
            {
                pose = near;
                Frame(1, pose, drive with { Changed = true });
                ok &= driver.Phase == ArmPhase.There;
                Arrive();
            }
            if (trip == "moving")
            {
                for (int i = 1; i <= fps; i++)
                {
                    var move = Vector3.UnitY * (.015f * MathF.Sin(MathF.Tau * i / fps));
                    pose = rig.Build(s.Frame, told with { Wrist = told.Wrist + move }, out _);
                    Frame(1, pose, drive);
                    if (i == fps / 4) ok &= Travel(first, driver.Shown) > .01f;
                }
            }
            if (trip == "elbow")
                for (int i = 1; i <= fps; i++) Swing(8 * i * dt, false);
            if (trip is "over" or "halt over" or "resume over" or "live return" || quick)
            {
                hand.Leave();
                old.Leave();
                pose = far;
                Frame(1, pose, drive with { Changed = true, Quick = quick });
                for (int i = 0; hand.Share < .2f && i < fps; i++) Frame(1, pose, drive);
                ok &= driver.Phase == ArmPhase.Over && driver.Weight == 1;
                if (trip is "halt over" or "resume over") Halt();
                if (quick || trip == "resume over") Arrive();
                if (trip == "live return")
                {
                    for (int i = 0; hand.Across && i < 2 * fps; i++) Frame(1, pose, drive with { Back = true });
                    ok &= !hand.Across;
                }
            }
            if (trip == "retake")
            {
                for (int i = 0; i < fps && hand.Weight > .6f; i++) Frame(-1, default, drive);
                ok &= driver.Phase == ArmPhase.Back && driver.Weight is > 0 and < 1;
                Arrive();
            }
            // Release in each state, including partway over while the way is still moving.
            if (hand.Across)
            {
                for (int i = 0; (hand.Moves || hand.Hung < 1) && i < fps; i++) Frame(0, default, drive);
                pose = hand.Stay();
                stopped = old.Stay();
            }
            for (int i = 1; hand.Weight > 0 && i <= 2 * fps; i++)
            {
                if (trip == "elbow") Swing(8 * MathF.Max(.1f, 1 - i * dt), true);
                else if (trip == "live return") Frame(-1, pose, drive with { Back = true });
                else Frame(-1, default, drive);
                ok &= driver.Phase is ArmPhase.Back or ArmPhase.Home;
            }
            ok &= state == ArmProgress.Home && driver.Weight == 0 && SameModel(actual, s.Model);
            check($"{s} {fps} fps, skin hold, {trip}", ok && different == 0 && step <= .04f * 60 / fps && bytes == 0,
                $"elbow, wrist, tip {error * 1000} mm, step {step * 1000:F2} mm, states {ok}, first difference {different}, {bytes} B");
        }
    }

    static void DriverTrace(Action<string, bool, string> check, Scene s, int fps, ArmPose first, ArmPose near, ArmPose far)
    {
        float dt = 1f / fps;
        var animation = s.Model.ToArray();
        Grip curl = default;
        for (int i = 0; i < 4; i++) curl[i] = new(45, 50);
        ArmPose.Of(s.Rig, s.Frame, s.Model, s.World).With(curl).Write(s.Rig, s.Frame, animation, s.World);
        animation[s.Rig.WristHelp] = Matrix4x4.CreateRotationX(.4f) * animation[s.Rig.WristHelp];
        var (actual, expected) = (animation.ToArray(), animation.ToArray());
        foreach (var trip in new[] { "there and back", "straight", "over", "turn round", "sent elsewhere", "let go on the way over" })
        {
            var driver = new ArmDriver(s.Rig);
            var hand = new PlacedHand(s, dt);
            int frames = 0, different = 0;
            long bytes = 0;
            ArmProgress state = default;
            bool ok = true;
            var pose = first;
            bool changed = false;
            void Frame(int direction, ArmPose target)
            {
                animation.CopyTo(expected, 0);
                animation.CopyTo(actual, 0);
                hand.Draw(pose, expected, direction);
                long before = GC.GetAllocatedBytesForCurrentThread();
                state = driver.Write(s.Frame, target, actual, s.World, dt, s.Points, s.Own, 2500, changed);
                bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                changed = false;
                frames++;
                if (different == 0 && !SameModel(actual, expected)) different = frames;
            }

            while (hand.Weight < .35f && frames < fps) Frame(1, first);
            ok &= state == ArmProgress.Moving && hand.Weight is > 0 and < 1;
            if (trip == "turn round")
            {
                float before = hand.Weight;
                Frame(-1, default);
                ok &= hand.Weight > before;
                for (int i = 0; i < fps / 10; i++) Frame(-1, default);
                ok &= hand.Weight is > 0 and < 1;
            }
            if (trip != "sent elsewhere")
            {
                for (int i = 0; i < 2 * fps; i++) Frame(1, first);
                ok &= state == ArmProgress.There;
            }
            if (trip == "straight")
            {
                changed = true;
                pose = near;
                for (int i = 0; i < 2 * fps; i++) Frame(1, near);
                ok &= state == ArmProgress.There;
            }
            if (trip is "over" or "sent elsewhere" or "let go on the way over")
            {
                changed = true;
                for (int i = 0; hand.Moves && i < fps; i++) Frame(0, far);
                hand.Leave();
                pose = far;
                for (int i = 0; hand.Share < .35f && i < fps; i++) Frame(1, far);
                ok &= hand.Across && state == ArmProgress.Moving;
                if (trip == "let go on the way over")
                {
                    for (int i = 0; (hand.Moves || hand.Hung < 1) && i < fps; i++) Frame(0, default);
                    ok &= hand.Across && !hand.Moves;
                    pose = hand.Stay();
                }
                else
                {
                    for (int i = 0; i < 2 * fps; i++) Frame(1, far);
                    ok &= state == ArmProgress.There;
                }
            }
            for (int i = 0; hand.Weight > 0 && i < 2 * fps; i++) Frame(-1, default);
            ok &= state == ArmProgress.Home && !driver.Shown.Reaches && SameModel(actual, animation);
            check($"{s} {fps} fps, driver matches the placed hand, {trip}", ok && different == 0 && bytes == 0,
                $"{frames} frames, first difference {different}, states {ok}, {bytes} B");
        }
    }

    static void DriverWays(Action<string, bool, string> check, Scene s, ArmPose first, ArmPose far)
    {
        var driver = new ArmDriver(s.Rig);
        var worker = new ArmWay(s.Rig);
        var model = s.Model.ToArray();
        var drive = new ArmDrive(1 / 60f, Queries: 0);
        ArmProgress Draw(ArmPose pose, ArmDrive how)
        {
            s.Model.CopyTo(model, 0);
            return driver.Write(how, s.Frame, pose, model, s.World);
        }

        void Find(ArmPose to)
        {
            s.Model.CopyTo(model, 0);
            if (driver.Shown.Reaches) driver.Shown.Write(s.Rig, s.Frame, model, s.World);
            var start = s.Rig.Read(model, s.World);
            worker.Release();
            if (!worker.Find(start, model, s.World, to, s.Points, s.Own, 2500)) worker.Take(start, model, s.World, to);
        }

        Find(first);
        bool took = driver.Start(ref worker, over: false) && !worker.Found;
        Draw(first, drive);
        took &= driver.Weight > 0 && !driver.Searched && driver.Request(out _, out _) == 0;
        Find(far);
        took &= !driver.Start(ref worker, over: true) && worker.Found;
        for (int i = 0; i < 60 && !driver.Stands; i++) Draw(default, drive with { Halt = true });
        Find(far);
        took &= driver.Start(ref worker, over: true) && !worker.Found;
        Draw(far, drive);
        took &= driver.Phase == ArmPhase.Over && !driver.Searched && driver.Request(out _, out _) == 0;
        for (int i = 0; i < 120; i++) Draw(far, drive);
        check($"{s} takes the worker's way with the goal only at a stand", took && driver.Phase == ArmPhase.There &&
            Travel(driver.Goal, far) < .001f && Travel(driver.Shown, far) < .001f, $"took {took}, {driver.Phase}");

        Draw(default, drive);
        int request = driver.Request(out _, out _);
        Find(first);
        driver.Reset();
        check($"{s} a hand no longer drawn forgets the way", request != 0 && !driver.Take(request, ref worker) &&
            !driver.Goal.Reaches && !driver.Shown.Reaches && driver.Weight == 0 && driver.Phase == ArmPhase.Home, driver.Phase.ToString());

        int searches = 0;
        bool waits = true;
        for (int i = 0; i < 360; i++)
        {
            bool back = i >= 120, slot = i is >= 4 and < 120 or >= 240;
            Draw(back ? default : first, drive with { Queries = slot ? 2500 : null });
            if (driver.Searched) searches++;
            if (!slot) waits &= !driver.Searched && driver.Request(out _, out _) != 0 && driver.Weight == (back ? 1 : 0)
                && driver.Phase == (back ? ArmPhase.Back : ArmPhase.Out);
            if (i is 4 or 240) waits &= driver.Searched && driver.Request(out _, out _) == 0;
        }
        check($"{s} a told hand spends one slot on each way", waits && searches == 2 && driver.Phase == ArmPhase.Home,
            $"waited {waits}, {searches} searches, {driver.Phase}");

        for (int i = 0; i < 120; i++) Draw(first, drive with { Queries = 2500 });
        Draw(far, drive with { Changed = true });
        bool pending = driver.Phase == ArmPhase.Over && driver.Request(out _, out _) != 0;
        for (int i = 0; i < 240 && driver.Phase != ArmPhase.Home; i++) Draw(far, drive with { Back = true });
        check($"{s} release via a live arm outlasts a missing worker", pending && driver.Phase == ArmPhase.Home &&
            SameModel(s.Model, model), $"pending {pending}, {driver.Phase}");
    }

    static void DriverElbow(Action<string, bool, string> check, Scene s, ArmPose first)
    {
        var told = first.Tell(s.Frame);
        float allowed = MathF.Max(1.2f, ArmLimits.Keep(first.Angles).Most);
        float past = 0;
        for (int i = 10; i <= 180 && past == 0; i += 10)
        {
            var pose = s.Rig.Build(s.Frame, told with { Swing = told.Swing + i }, out _);
            if (pose.Reaches && ArmLimits.Keep(pose.Angles).Most > allowed) past = i;
        }
        var free = s.Rig.SwingElbow(s.Frame, first, past, 0, 100, out float all);
        var kept = s.Rig.SwingElbow(s.Frame, first, past, -5, allowed, out float by);
        var still = s.Rig.SwingElbow(s.Frame, first, past, 0, allowed, out float none);
        var off = s.Rig.SwingElbow(s.Frame, first, 0, -5, allowed, out float zero);
        check($"{s} the elbow stops at the last good turn without moving the hand", past != 0 && all == past && by == -5 &&
            none == 0 && zero == 0 && Travel(first, still) == 0 && Travel(first, off) == 0 &&
            Travel(free, kept) > .01f && Travel(first, kept) > .001f && Vector3.Distance(first.WristAt, kept.WristAt) < .00001f &&
            MathF.Abs(Quaternion.Dot(first.Hand, kept.Hand)) > .99999f && ArmLimits.Keep(kept.Angles).Most <= allowed,
            $"wanted {past}, reached {by} degrees");
    }

    static void DriverSearch(Action<string, bool, string> check, Scene s, ArmPose first, ArmPose near, ArmPose far)
    {
        const float dt = 1 / 60f;
        var driver = new ArmDriver(s.Rig);
        var model = s.Model.ToArray();
        int questions = 0, peak = 0, waits = 0;
        var body = new Says(s.Points, (_, room) => { questions++; return room; });
        ArmProgress Frame(ArmPose pose, int budget, bool changed = false)
        {
            questions = 0;
            s.Model.CopyTo(model, 0);
            return driver.Write(s.Frame, pose, model, s.World, dt, body, s.Own, budget, changed);
        }

        bool still = true;
        ArmProgress state = default;
        for (int i = 0; i < 240; i++)
        {
            state = Frame(first, 30);
            peak = Math.Max(peak, questions);
            if (driver.Request(out _, out _) == 0) continue;
            waits++;
            still &= SameModel(s.Model, model);
        }
        check($"{s} waits for a way a few questions at a time", still && waits > 1 && peak is > 0 and <= 54 && state == ArmProgress.There,
            $"{waits} frames waiting, {peak} questions at most, {state}");

        var last = model.ToArray();
        var worker = new ArmWay(s.Rig);
        Frame(far, 0, true);
        int request = driver.Request(out var start, out var end);
        for (int i = 0; i < 4; i++)
        {
            Frame(far, 0);
            still &= questions == 0 && SameModel(last, model) && request == driver.Request(out _, out _);
        }
        start.Write(s.Rig, s.Frame, last, s.World);
        worker.Find(s.Rig.Read(last, s.World), last, s.World, end, s.Points, s.Own, int.MaxValue);
        bool took = request != 0 && start.Reaches && !driver.Take(request + 1, ref worker) && driver.Take(request, ref worker) && !worker.Found;
        for (int i = 0; i < 120; i++) state = Frame(far, 0);
        check($"{s} takes a finished way from the last arm drawn", still && took && state == ArmProgress.There && Travel(driver.Shown, far) < .001f,
            $"stood {still}, took {took}, {state}");

        Frame(default, 0);
        request = driver.Request(out start, out end);
        worker.Find(s.Frame, s.Model, s.World, end, s.Points, s.Own, int.MaxValue);
        Frame(far, 0);
        check($"{s} ignores a way back after the hold resumes", request != 0 && !start.Reaches && !driver.Take(request, ref worker),
            $"request {request}");
        int asked = 0;
        for (int i = 0; i < 120; i++)
        {
            state = Frame(default, 0);
            asked += questions;
            if (i == 22)
            {
                model.CopyTo(last, 0);
                s.Model.CopyTo(model, 0);
                model[s.Rig.Hand] = default;
                var invalid = s.Rig.Read(model, s.World);
                state = driver.Write(invalid, default, model, s.World, dt, queries: 0);
                check($"{s} a missing wrist on the way back keeps the last arm", !invalid.IsValid &&
                    state == ArmProgress.Moving && SameModel(last, model), state.ToString());
            }
        }
        check($"{s} a missing answer cannot keep an arm from going home", state == ArmProgress.Home && asked == 0 && SameModel(s.Model, model),
            $"{state}, {asked} body questions");

        for (int i = 0; i < 120; i++) state = Frame(first, 250);
        var blocked = new Says(s.Points, (_, _) => new(-.1f, 0, default, Quality.ProvenInside));
        s.Model.CopyTo(model, 0);
        driver.Write(s.Frame, near, model, s.World, dt, blocked, s.Own, 0, changed: true);
        request = driver.Request(out start, out end);
        check($"{s} a body across the straight way makes the hand wait for a way round",
            state == ArmProgress.There && request != 0 && start.Reaches && Travel(start, first) < .001f && Travel(end, near) < .001f,
            $"request {request}");

        model.CopyTo(last, 0);
        int frames = 0;
        do
        {
            s.Model.CopyTo(model, 0);
            state = driver.Write(default, default, model, s.World, dt, s.Points, s.Own);
            if (++frames < 6) still &= SameModel(model, last);
        } while (state != ArmProgress.Home && frames < 120);
        check($"{s} prolonged loss while waiting keeps the arm briefly and then goes home", still && frames > 6 &&
            state == ArmProgress.Home && SameModel(s.Model, model) && driver.Request(out _, out _) == 0, $"{frames} frames, {state}");
    }

    static void DriverMotion(Action<string, bool, string> check, Scene s, int fps, ArmPose arm)
    {
        var driver = new ArmDriver(s.Rig);
        var model = s.Model.ToArray();
        var held = s.Model.ToArray();
        arm.Write(s.Rig, s.Frame, held, s.World);
        float dt = 1f / fps;
        for (int i = 0; i < 2 * fps; i++)
        {
            s.Model.CopyTo(model, 0);
            driver.Write(s.Frame, arm, model, s.World, dt);
        }
        // A 12 cm stroke on an arc about the shoulder, so the lengths never change.
        var pivot = held[s.Rig.Upper].Translation;
        var reach = held[s.Rig.Hand].Translation - pivot;
        var axis = Vector3.Normalize(Vector3.Cross(reach, Vector3.UnitZ));
        float turn = MathF.Asin(.06f / reach.Length()), worst = 0;
        var (wrist, velocity) = (arm.WristAt, Vector3.Zero);
        for (int i = 1; i <= 2 * fps; i++)
        {
            var rotation = Matrix4x4.CreateFromAxisAngle(axis, turn * MathF.Sin(MathF.Tau * 4 * i / fps));
            rotation.Translation = pivot - Vector3.Transform(pivot, rotation);
            Swing(held, rotation);
            var target = ArmPose.Of(s.Rig, s.Frame, model, s.World).With(arm.Grip);
            s.Model.CopyTo(model, 0);
            // From a stand to full speed in the first frame.
            var goes = (target.WristAt - wrist) / dt;
            driver.Write(s.Frame, target, model, s.World, dt, pushed: (goes - velocity).Length() / dt);
            (wrist, velocity) = (target.WristAt, goes);
            worst = MathF.Max(worst, Travel(target, driver.Shown));
        }
        check($"{s} {fps} fps, a deliberate stroke goes through both flows", worst < .001f, $"missed by {worst * 1000:F2} mm");

        var last = model.ToArray();
        s.Model.CopyTo(model, 0);
        var state = driver.Write(default, default, model, s.World, dt);
        check($"{s} {fps} fps, an unreadable frame keeps every bone", state == ArmProgress.Moving && SameModel(last, model), state.ToString());
        var animation = s.Model.ToArray();
        var before = s.Model.ToArray();
        pivot = s.Model[s.Rig.Upper].Translation;
        float radius = Vector3.Cross(s.Model[s.Rig.Hand].Translation - pivot, Vector3.UnitZ).Length();
        float step = 0;
        int frame = 0;
        while (++frame <= 2 * fps)
        {
            float angle = 4 / (radius * MathF.Tau * 2) * MathF.Sin(MathF.Tau * 2 * frame / fps);
            Swing(s.Model, Matrix4x4.CreateRotationZ(angle, pivot));
            model.CopyTo(animation, 0);
            state = driver.Write(s.Frame, default, model, s.World, dt);
            for (int b = 0; b < model.Length; b++)
                Measure(b, default);
            foreach (var (b, finger, past, inHand) in s.Rig.FingerParts)
                if (past)
                {
                    Matrix4x4.Invert(inHand, out var local);
                    Measure(b, Vector3.Transform(s.Rig.FingerLimbs[2 * finger + 1].B, local));
                }
            if (state == ArmProgress.Home) break;
            animation.CopyTo(before, 0);
            model.CopyTo(last, 0);
        }
        check($"{s} {fps} fps, home in a 4 m/s animation", frame <= 2 * fps && SameModel(animation, model) && step <= .04f * 60 / fps,
            $"{frame} frames, extra {step * 1000:F1} mm");

        void Measure(int b, Vector3 at)
        {
            float moved = Vector3.Distance(Vector3.Transform(at, last[b]), Vector3.Transform(at, model[b]));
            float free = Vector3.Distance(Vector3.Transform(at, before[b]), Vector3.Transform(at, animation[b]));
            step = MathF.Max(step, moved - free);
        }

        void Swing(Matrix4x4[] source, Matrix4x4 rotation)
        {
            for (int b = 0; b < model.Length; b++)
                model[b] = s.Rig.Carrier[b] >= 0 && s.Rig.Carrier[b] != s.Rig.Collar ? source[b] * rotation : source[b];
        }
    }
}
