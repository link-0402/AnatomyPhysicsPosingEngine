using Ape;
using Ape.Posing;
using System.Numerics;

/// <summary>A placed hand whose shoulder the body takes along: down to a spot that was out of reach, and up again.</summary>
static class CarriedArmTests
{
    const float Slow = .18f;   // (m a second, for a wrist the body stands still under)

    public static void Run(Action<string, bool, string> check)
    {
        string[] names = ["j_sebo_c", "j_sako_l", "j_ude_a_l", "j_ude_b_l", "j_te_l"];
        var rig = new PoseRig("carried", [.. names.Select((name, i) => new RigBone(name, (short)(i - 1), MotionTransform.Identity))]);
        var arm = ArmBones.For(rig, "j_te_l")!;
        var hand = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathF.PI / 2);
        PalmGoal goal = new(new(.2f, .35f, .1f), hand, new(.06f, 0, 0), Vector3.UnitY, 0);
        var wrist = ArmPlacer.Wrist(goal);
        foreach (float fps in new[] { 30f, 60f, 144f })
        {
            ArmPlaceHistory history = default;
            var at = new Vector3(.14f, 1.35f, 0);
            Vector3 last = default, shoulder = at;
            float late = 0, over = 0, start = 0;
            // One second still and out of reach, half a second down, still, half a second up.
            for (int i = 0; i < 3 * fps; i++)
            {
                float time = i / fps, down = MathF.Min(1, MathF.Max(0, (time - 1) / .5f)) - MathF.Min(1, MathF.Max(0, (time - 2.25f) / .5f));
                var now = at - .5f * MotionMath.SmoothStep(down) * Vector3.UnitY;
                ArmHang hang = new(Quaternion.Identity, Quaternion.Identity, now, .3f, .3f);
                var got = ArmPlacer.Place(arm, hang, goal, history, 1 / fps, out history, default, 1, hand);
                if (i == 0) start = Vector3.Distance(got.Pose.Arm.Wrist, wrist);
                else over = MathF.Max(over, Vector3.Distance(got.Pose.Arm.Wrist, last) - Vector3.Distance(now, shoulder) - Slow / fps);
                if (time is > 1.5f and < 2.2f) late = MathF.Max(late, Vector3.Distance(got.Pose.Arm.Wrist, wrist));
                (last, shoulder) = (got.Pose.Arm.Wrist, now);
            }
            check($"a body that comes down to a spot brings its hand there with it, {fps} fps", start > .2f && late < .001f, $"{start * 1000:F1} mm off at first, {late * 1000:F2} mm once down");
            check($"...and the hand gains no more on the shoulder than at its own pace, {fps} fps", over < 1e-4f, $"{over * 1000:F3} mm in a frame");
        }
    }
}
