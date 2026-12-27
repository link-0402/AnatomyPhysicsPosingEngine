using Ape;
using Ape.Posing;
using System.Numerics;

/// <summary>An arm that follows a grip while its searches run beside the frame.</summary>
static class ArmGuideDriverTests
{
    static readonly Vector3 X = Vector3.UnitX, Y = Vector3.UnitY, Z = Vector3.UnitZ;
    static readonly Vector3 Shoulder = new(.1177f, 1.2934f, -.0137f);

    public static void Run(Action<string, bool, string> check)
    {
        void Test(string name, bool pass, string found = "") => check("arm guide driver: " + name, pass, found);
        var guide = Guide();
        // The palm inwards and the fingers ahead is easy anywhere here. Close before the throat and turned across the body no row fits.
        var low = new ArmGuideGoal(Shoulder + new Vector3(.10f, -.25f, .22f), Z, -X);
        var high = low with { Grip = Shoulder + new Vector3(.12f, -.05f, .30f) };
        var across = Quaternion.CreateFromAxisAngle(-Y, 40 * MathF.PI / 180);
        var hard = new ArmGuideGoal(Shoulder + new Vector3(-.15f, .15f, .06f), Vector3.Transform(Z, across), Vector3.Transform(-X, across));

        foreach (var (name, goal) in new[] { ("an easy", low), ("a strained", hard) })
        {
            var arm = new ArmGuideDriver(guide);
            var state = new ArmGuideState();
            var best = new float[ArmGuide.Joints];
            guide.Aim(goal, state, best);
            Test($"the first step is there at once with {name} arm", arm.Step(goal, .016f).Found && arm.Now.SequenceEqual(best) && arm.Request() == null);
        }

        foreach (var fps in new[] { 30, 60, 144 })
        {
            var dt = 1f / fps;
            ArmGuideGoal Between(ArmGuideGoal a, ArmGuideGoal b, float t) =>
                a with { Grip = Vector3.Lerp(a.Grip, b.Grip, MotionMath.SmoothStep(Math.Clamp(t, 0, 1))) };

            // Up and back down again on the way, as if every search were in the frame.
            var arm = new ArmGuideDriver(guide);
            var state = new ArmGuideState();
            float[] best = new float[ArmGuide.Joints], via = new float[ArmGuide.Joints], shown = new float[ArmGuide.Joints];
            float apart = 0;
            var asked = false;
            for (int i = 0; i < fps; i++)
            {
                var goal = Between(low, high, i < fps / 3 ? 2f * i / fps : 4 / 3f - 2f * i / fps);
                var start = state.Now.ToArray();
                guide.Aim(goal, state, best);
                var curved = i > 0 && guide.Plan(start, best, via, out _);
                guide.Step(goal, state, dt, best, curved ? via : default, shown);
                arm.Step(goal, dt);
                apart = MathF.Max(apart, Vector3.Distance(guide.Pose(arm.Now).Elbow, guide.Pose(shown).Elbow));
                asked |= arm.Request() != null;
            }
            // (at rest it stays until the grip is half a millimetre off)
            Test($"an easy arm waits for nothing at {fps} fps", apart < .0005f && !asked, $"{apart * 1000:F2} mm");

            // A jump to a hand it has to look for, the answer five frames late.
            arm = new(guide);
            arm.Step(low, dt);
            for (int i = 0; i < fps; i++) arm.Step(low, dt);
            var settled = arm.Settled;
            var before = guide.Pose(arm.Now);
            ArmGuideSearch? search = null;
            float moved = 0, step = 0;
            for (int i = 0; i < 5; i++)
            {
                var fit = arm.Step(hard, dt);
                var now = guide.Pose(arm.Now);
                // On the new grip already, or still where it was. Never half a way that nothing has checked.
                moved = MathF.Max(moved, MathF.Min(fit.Miss, Vector3.Distance(before.Grip, now.Grip)));
                Test($"one search at a time at {fps} fps, frame {i}", arm.Request() is { } next ? (search ??= next) == next && i == 0 : i > 0);
            }
            Test($"a jump waits for its arm at {fps} fps", settled && !arm.Settled && moved < .001f, $"{moved * 1000:F2} mm");
            search?.Find();
            var was = guide.Pose(arm.Now);
            var took = 0;
            for (int i = 0; i < 3 * fps && !arm.Settled; i++)
            {
                arm.Step(hard, dt);
                var now = guide.Pose(arm.Now);
                step = MathF.Max(step, Vector3.Distance(was.Elbow, now.Elbow) / dt);
                was = now;
                arm.Request()?.Find();
                took = i + 1;
            }
            Test($"and gets there at {fps} fps", arm.Settled && guide.Score(arm.Now, hard).Miss < .001f && step < 8,
                $"{(float)took / fps:F2} s, elbow up to {step:F1} m/s, miss {guide.Score(arm.Now, hard).Miss * 1000:F2} mm");

            // Off to the hard hand and back before the answer: it comes for a place the grip has left.
            arm = new(guide);
            for (int i = 0; i < fps; i++) arm.Step(low, dt);
            arm.Step(hard, dt);
            search = arm.Request();
            arm.Step(low, dt);
            var plain = arm.Now.ToArray();
            search!.Find();
            arm.Step(low, dt);
            Test($"a reversal ignores the answer at {fps} fps", guide.Apart(plain, arm.Now) < 40 && guide.Score(arm.Now, low).Miss < .001f && arm.Request() == null,
                $"{guide.Apart(plain, arm.Now):F1} degrees");

            // A moving goal with every answer five frames late ends where one with prompt answers does.
            arm = new(guide);
            var prompt = new ArmGuideDriver(guide);
            var twisted = hard with { Grip = hard.Grip + new Vector3(.03f, .02f, .01f) };
            arm.Step(hard, dt);
            prompt.Step(hard, dt);
            search = null;
            float miss = 0;
            for (int i = 0, due = 0; i < 3 * fps; i++)
            {
                var goal = Between(hard, twisted, 2f * i / fps);
                miss = MathF.Max(miss, arm.Step(goal, dt).Miss);
                prompt.Step(goal, dt);
                prompt.Request()?.Find();
                if (arm.Request() is { } next) (search, due) = (next, i + 4);
                if (search != null && i >= due) { search.Find(); search = null; }
            }
            var off = Vector3.Distance(guide.Pose(arm.Now).Elbow, guide.Pose(prompt.Now).Elbow);
            Test($"late answers follow a moving grip at {fps} fps", miss < .001f && off < .001f && !arm.Moving,
                $"{miss * 1000:F2} mm off it on the way, the elbow {off * 1000:F2} at the end");
        }

        {
            var arm = new ArmGuideDriver(guide);
            arm.Step(low, .016f);
            arm.Step(hard, .016f);
            var search = arm.Request();
            arm.Reset();
            arm.Step(high, .016f);
            var first = arm.Now.ToArray();
            arm.Step(hard, .016f);
            var busy = arm.Request() == null;
            search!.Find();
            arm.Reset();
            arm.Step(high, .016f);
            Test("a reset ignores the search still out", busy && arm.Now.SequenceEqual(first) && arm.Settled);
            arm.Step(hard, .016f);
            Test("and the next one can be asked for", arm.Request() != null);
        }

        {
            var arm = new ArmGuideDriver(guide);
            var start = new float[ArmGuide.Joints];
            guide.Aim(high, new(), start);
            arm.From(start);
            var fit = arm.Step(low, .016f);
            var way = guide.Pose(arm.Now);
            var there = new ArmGuideDriver(guide);
            there.Step(low, .016f);
            Test("from an arm it eases", guide.Apart(start, arm.Now) > 5 && guide.Apart(there.Now, arm.Now) > 5 && fit.Miss < .001f && !arm.Settled);
            Test("nonsense leaves it as it was", !arm.Step(low with { Fingers = new(float.NaN) }, .016f).Found && !arm.Step(low, -1).Found &&
                guide.Pose(arm.Now) == way);
        }

        {
            var arm = new ArmGuideDriver(guide);
            void Frames()
            {
                arm.Reset();
                for (int i = 0; i < 40; i++)
                {
                    arm.Step(i % 20 < 10 ? high : hard, .016f);
                    arm.Request()?.Find();
                }
            }
            Frames();
            var bytes = GC.GetAllocatedBytesForCurrentThread();
            Frames();
            bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
            Test("nothing allocated", bytes == 0, $"{bytes} bytes");
        }
    }

    // One sheet over the reach in front, the elbow down and out, the hand ahead with the palm inwards.
    internal static ArmGuide Guide()
    {
        const int nx = 8, ny = 10, nz = 8;
        var rows = new float[nx * ny * nz * ArmGuide.Columns];
        var valid = new byte[nx * ny * nz];
        Array.Fill(valid, (byte)1);
        for (int i = 0; i < valid.Length; i++)
        {
            var row = rows.AsSpan(i * ArmGuide.Columns, ArmGuide.Columns);
            (row[5], row[6], row[7]) = (.35f, -.9f, -.25f);
            row[10] = 1;
            row[11] = -1;
        }
        var side = new float[ArmGuide.Joints];
        side[ArmGuide.SwingZ] = .9f;
        side[ArmGuide.Elbow] = 1.5f;
        return new(new(new(0, 1.06f, -.005f), new(.0237f, 1.2639f, -.0193f), Shoulder, .2492f, .2112f, new(.060f, .028f)),
            new(-.21f, -.42f, 0), new(.07f), nx, ny, nz, rows, valid, side,
            [new Sweep(new(0, 1.0f, 0), new(0, 1.25f, 0), .11f, .10f)], [1],
            [new(-180, 18, 8), new(-90, 52, 28), new(0, 165, 80), new(90, 170, 90), new(180, 18, 8)]);
    }
}
