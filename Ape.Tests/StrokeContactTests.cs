using Ape;
using System.Numerics;

static partial class ArmTests
{
    public static void RunStrokeContact(Action<string, bool, string> check)
    {
        var body = Body();
        TaperedGaps(check);
        var scene = new Scene(body, false, Matrix4x4.Identity);
        ArmClearance(check, scene);
        var spot = scene.On(Torso, new(scene.Rig.Out * .5f, -.3f, .8f));
        var clear = new Clearance(.05f, 0, default, Quality.ProvenClear);
        foreach (var answer in new[] { default(Clearance), clear with { Quality = Quality.Unknown }, clear })
        {
            var fingers = new Says(Nobody.There, (limb, _) => limb.RadiusA < .0095f ? answer : clear);
            var state = scene.Find(spot, null, fingers).State;
            check($"a held palm also needs finger measurements, {answer.Quality}",
                state == (answer.Quality == Quality.ProvenClear ? ArmState.Held : ArmState.Refused), state.ToString());
        }
        foreach (bool left in new[] { false, true })
        {
            var s = new Scene(body, left, Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(3, 0, -2));
            var tube = new GraspTube { Sliding = true };
            Fill(tube, s, new(0, .95f, .42f), new(0, .95f, .22f), default, 0);
            var range = ArmGrasp.StrokeShares(tube, .5f, .65f, tube.Length * .8f, (.2f, 1.1f));
            var contact = new ArmGrasp(s.Rig) { Regrip = true, StrokeRange = range };
            var control = new ArmGrasp(s.Rig) { Regrip = true };
            check($"{s} stroke endpoints about the measured point", MathF.Abs(range.From - .14f) < 1e-5f &&
                MathF.Abs(range.To - .86f) < 1e-5f, $"{range}");

            // Warm the shared candidate sort before measuring allocations. Exercise both live controls on the chosen grip.
            for (int i = 0; i < 6; i++) contact.TubeFree(s.Frame, tube, .5f, s.Points, s.Own, default, 1 / 60f);
            var thumb = contact.ThumbToTip;
            var pose = contact.Pose;
            var approach = Vector3.Normalize(s.Frame.ToWorld(pose.WristAt + Vector3.Transform(ArmGrasp.TubeContact(s.Rig, s.Frame),
                pose.Hand)) - tube.At(contact.Along).At);
            // The shaft points at the body: the palm comes to it from the arm's own side, as in a handshake, not round from the other.
            float facing = Vector3.Dot(Vector3.Transform(new(left ? 1 : -1, 0, 0), s.Frame.Turn), approach);
            check($"{s} automatic grip takes the shaft from outside, the elbow near its rest", contact.State == ArmState.Held && facing > .7f &&
                MathF.Abs(contact.Setting.Swing) <= 40, $"{contact.State}, {facing:F2}, {contact.Setting}");
            ArmState Directed() => contact.TubeToward(s.Frame, tube, .5f, thumb, approach, s.Points, s.Own, default, 1 / 60f);
            for (int i = 0; i < 6; i++) Directed();
            float start = contact.Setting.Swing;
            contact.PreferredSwing = -5;
            bool held = true;
            for (int i = 0; i < 30; i++) held &= Directed() == ArmState.Held;
            pose = contact.Pose;
            var actual = Vector3.Normalize(s.Frame.ToWorld(pose.WristAt + Vector3.Transform(ArmGrasp.TubeContact(s.Rig, s.Frame),
                pose.Hand)) - tube.At(contact.Along).At);
            check($"{s} directed stroke respects approach and live elbow", held && thumb == contact.ThumbToTip &&
                Vector3.Dot(actual, approach) > .9f && contact.Setting.Swing < start, $"side {Vector3.Dot(actual, approach):F2}, {start} to {contact.Setting.Swing:F1}");
            contact.PreferredSwing = 0;

            // The first point alone suggests an elbow that has to stop short at a later reversal.
            foreach (int fps in new[] { 30, 60, 144 })
            {
                contact.Release();
                control.Release();
                float dt = 1f / fps, miss = 0, oldMiss = 0, step = 0;
                bool kept = true, replay = true;
                var prev = default(ArmPose);
                GraspSetting? first = null;
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < fps * 2; i++)
                {
                    float at = .5f - .36f * MathF.Cos(MathF.Tau * dt * i);
                    if (contact.TubeFree(s.Frame, tube, at, s.Points, s.Own, default, dt) != ArmState.Held)
                    {
                        kept &= i < 8 && first == null;
                        continue;
                    }
                    first ??= contact.Setting;
                    kept &= contact.Setting == first && contact.Pose.Reaches && ArmLimits.Keep(contact.Pose.Angles).Most <= 1;
                    var rebuilt = ArmGrasp.Build(s.Rig, s.Frame, tube, contact.Along, contact.Tell());
                    replay &= rebuilt.Reaches && rebuilt.WristAt == contact.Pose.WristAt && rebuilt.Hand == contact.Pose.Hand;
                    miss = MathF.Max(miss, MathF.Abs(at - contact.Along) * tube.Length);
                    if (prev.Reaches) step = MathF.Max(step, Travel(contact.Pose, prev));
                    prev = contact.Pose;
                }
                long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                for (int i = 0; i < fps * 2; i++)
                {
                    float at = .5f - .36f * MathF.Cos(MathF.Tau * dt * i);
                    if (control.TubeFree(s.Frame, tube, at, s.Points, s.Own, default, dt) == ArmState.Held)
                        oldMiss = MathF.Max(oldMiss, MathF.Abs(at - control.Along) * tube.Length);
                }
                check($"{s} contact over both reversals at {fps} fps", first != null && kept && replay && bytes == 0 &&
                    miss < .001f && miss <= oldMiss && step * fps < .65f, $"miss {1000 * miss:F2} mm (control {1000 * oldMiss:F2}), " +
                    $"step {1000 * step:F2} mm, held {kept}, replay {replay}, {bytes} B");
            }

            foreach (bool plan in new[] { false, true }) SlantedGrip(check, s, plan);
            StrokeBend(check, s);
            StrokeObstruction(check, s, contact, tube);
            StrokeAllowance(check, s, tube);

            // Only part of this stroke is reachable. Keep the same grip on the reachable portion.
            Fill(tube, s, new(0, .95f, .48f), new(0, .95f, .28f), default, 0);
            contact.Release();
            ArmState Take(float at, IBodyClearance barrier) => contact.TubeFree(s.Frame, tube, at, barrier, s.Own, default, 1 / 60f);
            bool stays = true;
            float low = 1, high = 0;
            for (int i = 0; i < 180; i++)
            {
                float at = .5f - .36f * MathF.Cos(MathF.Tau * i / 60);
                var state = Take(at, s.Points);
                if (i < 6) continue;
                stays &= state == ArmState.Held && ArmLimits.Keep(contact.Pose.Angles).Most <= 1;
                low = MathF.Min(low, contact.Along);
                high = MathF.Max(high, contact.Along);
            }
            check($"{s} partial travel stays on the tube", stays && low > .14f && high - low > .25f && high <= .861f, $"{low:F3}..{high:F3}");

            var blocked = new Says(Nobody.There, (_, _) => new(-.1f, 0, default, Quality.ProvenInside));
            var hold = contact.Setting;
            bool keptGrip = Take(.6f, blocked) == ArmState.Held && contact.Queries == 0;
            check($"{s} brief obstruction preserves the grip", keptGrip && Take(.6f, s.Points) == ArmState.Held && contact.Setting == hold,
                $"{contact.State}, {contact.Setting}");
            Fill(tube, s, new(0, .95f, .48f), new(0, .95f, .28f), Vector3.UnitZ, 0);
            bool refused = false;
            for (int i = 0; i < 40; i++) refused |= Take(.6f, s.Points) == ArmState.Refused;
            Fill(tube, s, new(0, .95f, .42f), new(0, .95f, .22f), default, 0);
            for (int i = 0; i < 8; i++) Take(.6f, s.Points);
            check($"{s} retreat refuses and return retries without a new hold", refused && contact.State == ArmState.Held, $"{contact.State}");

            var ask = s.On(Hips, new(0, -.3f, 1));
            var opening = new GraspOpening(ask.Spot, -ask.Outward, .006f);
            contact.StrokeRange = (.005f, .027f);
            bool enters = true;
            for (int i = 0; i < 120; i++)
            {
                float depth = .016f - .011f * MathF.Cos(i * .1f);
                var state = contact.Finger(s.Frame, opening, depth, .027f, 0b10, s.Points, s.Own, 1 / 60f);
                if (i >= 10) enters &= state == ArmState.Held && MathF.Abs(depth - contact.Along) < .001f;
            }
            check($"{s} opening stroke tracks both depths", enters, $"{contact.State}");
        }
    }

    // Right in front of the body, where a palm square on the tube is past what the wrist can do.
    static void SlantedGrip(Action<string, bool, string> check, Scene s, bool plan)
    {
        var tube = new GraspTube { Sliding = true };
        foreach (var (near, high, pitch) in new[] { (.24f, 1.05f, 45f), (.28f, 1.05f, 45f), (.32f, 1.15f, 25f) })
        {
            var tip = new Vector3(0, high, near);
            var way = Vector3.Transform(Vector3.UnitZ, Quaternion.CreateFromAxisAngle(Vector3.UnitX, pitch * ArmRig.Degree));
            Fill(tube, s, tip + .2f * way, tip, default, 0);
            var hand = new ArmGrasp(s.Rig) { Regrip = true, StrokeRange = plan ? (.3f, .7f) : null };
            ArmState Take(float at) => hand.TubeFree(s.Frame, tube, at, s.Points, s.Own, default, 1 / 60f);
            int calls = 1;
            while (Take(.5f) == ArmState.Searching && calls < 30) calls++;
            var grip = hand.Setting;
            bool held = hand.State == ArmState.Held, same = held;
            float room = hand.Room, miss = 0;
            for (int i = 1; i <= 120 && held; i++)
            {
                float at = .5f + .2f * MathF.Sin(MathF.Tau * i / 60);
                held = Take(at) == ArmState.Held && hand.Setting.Slant == grip.Slant && ArmLimits.Keep(hand.Pose.Angles).Most <= 1;
                room = MathF.Min(room, hand.Room);
                miss = MathF.Max(miss, MathF.Abs(at - hand.Along) * tube.Length);
                // The slant isn't sent. How the hand lies on the tube is.
                var told = hand.Tell();
                var made = ArmGrasp.Build(s.Rig, s.Frame, tube, hand.Along, told with { Setting = told.Setting with { Slant = 0 } });
                same &= made.Reaches && made.WristAt == hand.Pose.WristAt && made.Hand == hand.Pose.Hand && made.ElbowAt == hand.Pose.ElbowAt;
            }
            check($"{s} a tube {100 * near:F0} cm in front, planned {plan}: a slanted hand holds it through the stroke",
                held && grip.Slant != 0 && MathF.Abs(grip.Around) <= 90 && room > -.01f && miss < .02f && calls < 25,
                $"{hand.State} after {calls} calls, {grip}, {1000 * room:F1} mm room, miss {1000 * miss:F1} mm");
            check($"{s} a tube {100 * near:F0} cm in front, planned {plan}: rebuilt without the slant", same, "");
        }
    }

    // Clearance limits taking hold. A body moving into the stroke afterwards cannot take the grip away.
    static void StrokeAllowance(Action<string, bool, string> check, Scene s, GraspTube tube)
    {
        float into = 0; // The same for every part of the arm and hand, wherever it goes.
        var all = new Says(Nobody.There, (_, _) => new(-into, 0, default, Quality.ProvenInside));
        var hand = new ArmGrasp(s.Rig) { StrokeRange = (.3f, .7f) };
        ArmState Take() => hand.TubeFree(s.Frame, tube, .5f, all, s.Own, default, 1 / 60f);
        ArmState Settle(float deep, int calls)
        {
            into = deep;
            for (int i = 0; i < calls; i++) Take();
            return hand.State;
        }
        Settle(0, 60);
        float press = hand.Room; // What the least yielding part may press in.
        bool level = hand.State == ArmState.Held;

        hand.Release();
        bool close = Settle(press + .007f, 60) == ArmState.Held;
        var grip = hand.Setting;
        bool kept = Settle(press + .012f, 60) == ArmState.Held && hand.Setting == grip;
        check($"{s} a grip 7 mm in is taken, and kept at 12 mm", level && close && kept, $"{hand.State}, {1000 * hand.Room:F1} mm");
        check($"{s} at 14 mm the same grip stays", Settle(press + .014f, 1) == ArmState.Held &&
            hand.Setting == grip && hand.Queries == 0, $"{hand.State}, {hand.Queries} queries");

        hand.Release();
        bool deep = Settle(press + .024f, 120) == ArmState.Held, sways = Settle(press + .029f, 60) == ArmState.Held;
        check($"{s} a grip 24 mm in is taken where there's none closer, and kept at 29 mm", deep && sways, $"{hand.State}, {1000 * hand.Room:F1} mm");
        grip = hand.Setting;
        check($"{s} at 31 mm the same grip stays", Settle(press + .031f, 120) == ArmState.Held &&
            hand.Setting == grip && hand.Queries == 0, $"{hand.State}, {hand.Queries} queries");
        hand.Release();
        check($"{s} none is taken 26 mm in", Settle(press + .026f, 120) == ArmState.Refused, $"{hand.State}");
        into = 0;
        int calls;
        for (calls = 0; hand.State != ArmState.Held && calls < 120; calls++) Take();
        check($"{s} once the way is free it's held again", hand.State == ArmState.Held && calls < 60, $"{hand.State} after {calls} calls");
    }

    // The measured centreline turns sharply for just one ring under a sliding hand.
    static void StrokeBend(Action<string, bool, string> check, Scene s)
    {
        var tube = new GraspTube { Sliding = true };
        var tilt = Matrix4x4.CreateRotationX(MathF.PI / 4) * Matrix4x4.CreateTranslation(0, 1.05f, .24f) * s.World;
        for (int i = 0; i <= 25; i++)
            tube.Add(Vector3.Transform(new Vector3(0, i == 19 ? .004f : 0, .2f - .008f * i), tilt), .02f);
        var hand = new ArmGrasp(s.Rig) { StrokeRange = (.38f, .73f) };
        ArmState Move(float at) => hand.TubeFree(s.Frame, tube, at, s.Points, s.Own, default, 1 / 60f);
        for (int i = 0; i < 10; i++) Move(.38f);
        var grip = hand.Setting;
        bool held = hand.State == ArmState.Held;
        float step = 0, miss = 0;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 1; i <= 120; i++)
        {
            float at = .555f - .175f * MathF.Cos(MathF.Tau * i / 60);
            var prev = hand.Pose;
            held &= Move(at) == ArmState.Held && hand.Setting == grip && ArmLimits.Keep(hand.Pose.Angles).Most <= 1;
            var made = ArmGrasp.Build(s.Rig, s.Frame, tube, hand.Along, hand.Tell());
            held &= made.WristAt == hand.Pose.WristAt && made.Hand == hand.Pose.Hand;
            step = MathF.Max(step, Travel(prev, hand.Pose));
            miss = MathF.Max(miss, MathF.Abs(at - hand.Along) * tube.Length);
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check($"{s} a short bend under the palm does not flick the wrist at reversal",
            held && step < .012f && miss < .001f && bytes == 0, $"held {held}, step {1000 * step:F2} mm, miss {1000 * miss:F2} mm, {bytes} B");
    }

    static void StrokeObstruction(Action<string, bool, string> check, Scene s, ArmGrasp hand, GraspTube tube)
    {
        ArmState Move(float at, IBodyClearance barrier) => hand.TubeFree(s.Frame, tube, at, barrier, s.Own, default, 1 / 60f);
        for (int i = 0; i < 20; i++) Move(.5f, s.Points);
        var grip = hand.Setting;
        var obstacle = new Says(Nobody.There, (_, _) => new(-.1f, 0, default, Quality.ProvenInside));
        bool held = hand.State == ArmState.Held;
        float step = 0, miss = 0;
        int queries = 0;
        for (int i = 1; i <= 120; i++)
        {
            float at = .5f + .36f * MathF.Sin(MathF.Tau * i / 60);
            var prev = hand.Pose;
            held &= Move(at, i <= 90 ? obstacle : s.Points) == ArmState.Held && hand.Setting == grip;
            queries += hand.Queries;
            miss = MathF.Max(miss, MathF.Abs(at - hand.Along) * tube.Length);
            step = MathF.Max(step, Travel(hand.Pose, prev));
        }
        check($"{s} a held stroke keeps moving through an obstruction and both reversals",
            held && queries == 0 && step < .012f && miss < .001f,
            $"held {held}, {queries} queries, step {1000 * step:F2} mm, miss {1000 * miss:F2} mm");
    }
}
