using Ape;
using System.Numerics;

static partial class ArmTests
{
    public static void RunStrokeContact(Action<string, bool, string> check)
    {
        var body = Body();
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
            var (point, axis, _) = tube.At(contact.Along);
            var near = s.Frame.Pivot - point;
            float facing = Vector3.Dot(Vector3.Normalize(near - axis * Vector3.Dot(near, axis)), approach);
            check($"{s} automatic grip approaches from the near side", contact.State == ArmState.Held && facing > .5f, $"{facing:F2}");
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
                        kept &= i < 4 && first == null;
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

            StrokeObstruction(check, s, contact, tube);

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
            var old = contact.Pose;
            var hold = contact.Setting;
            bool lost = Take(.6f, blocked) == ArmState.Lost && contact.Pose.WristAt == old.WristAt;
            check($"{s} brief obstruction preserves the grip", lost && Take(.6f, s.Points) == ArmState.Held && contact.Setting == hold,
                $"{contact.State}, {contact.Setting}");
            Fill(tube, s, new(0, .95f, .48f), new(0, .95f, .28f), Vector3.UnitZ, 0);
            bool refused = false;
            for (int i = 0; i < 40; i++) refused |= Take(.6f, s.Points) == ArmState.Refused;
            Fill(tube, s, new(0, .95f, .42f), new(0, .95f, .22f), default, 0);
            for (int i = 0; i < 5; i++) Take(.6f, s.Points);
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

    static void StrokeObstruction(Action<string, bool, string> check, Scene s, ArmGrasp hand, GraspTube tube)
    {
        ArmState Move(float at, IBodyClearance barrier) => hand.TubeFree(s.Frame, tube, at, barrier, s.Own, default, 1 / 60f);
        for (int i = 0; i < 20; i++) Move(.86f, s.Points);
        var end = ArmPose.PalmSweep(s.Rig, s.Frame, 0, hand.Pose.WristAt, hand.Pose.Hand);
        var obstacle = new Says(s.Points, (part, room) => part.RadiusA == end.RadiusA && Vector3.Distance(part.A, end.A) < .035f
            ? new(-.1f, 0, default, Quality.ProvenInside) : room);
        for (int i = 0; i < 20; i++) Move(.5f, s.Points);
        bool held = true;
        for (int i = 0; i <= 24; i++) held &= Move(.5f + .015f * i, obstacle) == ArmState.Held;
        float shortBy = (.86f - hand.Along) * tube.Length, step = 0;
        for (int i = 0; i < 24; i++)
        {
            var prev = hand.Pose;
            held &= Move(.86f, s.Points) == ArmState.Held;
            step = MathF.Max(step, Travel(hand.Pose, prev));
        }
        check($"{s} tracks again without jumping when a blocked end clears", held && shortBy > .03f &&
            step < .012f && MathF.Abs(.86f - hand.Along) < .001f, $"short {1000 * shortBy:F2} mm, step {1000 * step:F2} mm, end {hand.Along:F3}");
    }
}
