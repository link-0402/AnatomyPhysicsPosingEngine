using Ape.Posing;
using System.Numerics;

/// <summary>Turns, holds and elbows on their way: against the sums written out, on arms that move, at 30, 60 and 144 frames a second.</summary>
static class ArmTurnTests
{
    const float D = MathF.PI / 180;
    static readonly Vector3 X = Vector3.UnitX, Y = Vector3.UnitY, Z = Vector3.UnitZ;
    static ReadOnlySpan<int> Rates => [30, 60, 144];

    public static void Run(Action<string, bool, string> check)
    {
        void Test(string name, bool pass, string found = "") => check("arm turns: " + name, pass, found);
        var guide = ArmGuideDriverTests.Guide();
        var random = new Random(5);
        float R(float most) => (random.NextSingle() * 2 - 1) * most;
        Vector3 Way() => Vector3.Normalize(new(R(1), R(1), R(1) + .01f));

        Ways(guide, Test);

        // The bend and its price.
        var arm = new float[12];
        arm[ArmGuide.SwingZ] = .4f;
        arm[ArmGuide.Elbow] = 1.2f;
        var hand = guide.Pose(arm);
        var fore = Vector3.Normalize(hand.Wrist - hand.Elbow);
        var bent = Vector3.Transform(fore, Quaternion.CreateFromAxisAngle(Vector3.Normalize(Vector3.Cross(fore, X)), 70 * D));
        var palm = Vector3.Normalize(Vector3.Cross(bent, X));
        var asked = new ArmGuideGoal(hand.Wrist + bent * .060f + palm * .028f, bent, palm);
        Test("a fold in degrees", MathF.Abs(guide.Folded(arm, asked) - 70) < .01f && Vector3.Distance(guide.WristOf(asked), hand.Wrist) < 1e-6f &&
            MathF.Abs(guide.FoldCost(arm, hand.Wrist, bent) - (25 * 1.6f + 5 * 2.4f)) < .1f);
        arm[ArmGuide.Lift] = .2f;
        arm[ArmGuide.Forward] = .1f;
        var collar = ArmGuide.Collar(arm, MotionSide.Left);
        var up = Vector3.Transform(X, collar);
        Test("a collar rises and goes forward, on either side alike", MathF.Abs(up.Y - MathF.Sin(.2f)) < 1e-6f && up.Z > .09f &&
            Turned(MotionMirror.Rotation(collar), ArmGuide.Collar(arm, MotionSide.Right)) < 1e-3f);

        // Rotation vectors.
        float there = 0;
        for (int i = 0; i < 500; i++)
        {
            var vector = Way() * (i < 20 ? 1e-6f * i : random.NextSingle() * 3.1f);
            there = MathF.Max(there, Vector3.Distance(vector, MotionMath.RotationVector(MotionMath.FromRotationVector(vector))));
        }
        Test("a rotation vector there and back", there < 2e-3f, $"{there:E1}");

        Poles(Test, Way);

        // A direction with a top speed.
        var (limited, eased) = (MotionMath.EaseWay(X, Y, float.PositiveInfinity, 7, Z, 1 / 60f), MotionMath.EaseWay(X, Y, 24, 1000, Z, 1 / 60f));
        Test("a direction turns no faster than it may", MathF.Abs(MathF.Acos(limited.X) - 7 / 60f) < 1e-5f &&
            MathF.Abs(MathF.Acos(eased.X) - MathF.PI / 2 * (1 - MathF.Exp(-24 / 60f))) < 1e-5f && MotionMath.EaseWay(X, Y, float.PositiveInfinity, 1000, Z, 1 / 60f) == Y &&
            MotionMath.EaseWay(X, Y, float.PositiveInfinity, 7, Z, 0) == X &&
            Enumerable.Range(0, 500).Select(_ => (From: Way(), To: Way())).All(w => MotionMath.EaseWay(w.From, w.To, float.PositiveInfinity, 1000, Z, 1 / 60f) == w.To));

        // The soft end of a reach.
        float off = 0, last = 0;
        for (int i = 0; i <= 2000; i++)
        {
            var far = i * .001f;
            var got = MotionMath.SoftLimit(far, .8f, .9f);
            off = MathF.Max(off, MathF.Abs(got - (far <= .8f ? far : .8f + .1f * MathF.Tanh((far - .8f) / .1f))));
            if (got > .9f || got < last || got - last > .00101f) off = 9;
            last = got;
        }
        Test("a reach ends softly", off < 1e-6f && MotionMath.SoftLimit(3, .9f, .9f) == .9f, $"{off:E1}");

        // The arm in directions.
        var one = ArmSample.Of(new(.2f, -.9f, .1f), new(-.3f, .2f, .9f), new(-.2f, .3f, .9f), -X);
        var two = ArmSample.Of(new(.3f, .5f, .8f), new(.1f, .9f, .2f), new(.1f, .8f, .5f), new(-.9f, 0, .3f));
        var turn = Quaternion.CreateFromAxisAngle(Way(), .7f);
        var (swung, turned) = (one.AboutShoulder(turn), one.TurnHand(turn));
        Test("the arm about the shoulder, the hand about the wrist",
            Vector3.Distance(swung.Wrist(.25f, .21f), Vector3.Transform(one.Wrist(.25f, .21f), turn)) < 1e-6f && Turned(swung.Hand, turn * one.Hand) < 1e-3f &&
            Vector3.Distance(turned.Wrist(.25f, .21f), one.Wrist(.25f, .21f)) < 1e-6f && Turned(turned.Hand, turn * one.Hand) < 1e-3f);
        Test("the forearm's turn", MathF.Abs(ArmSample.ForearmTurn(one, swung) - .7f) < 1e-3f && ArmSample.ForearmTurn(one, turned) < 1e-3f);
        Test("by way of a third arm", ArmSample.Through(one, swung, two, 0) == one && ArmSample.Through(one, swung, two, 1) == two &&
            Vector3.Distance(ArmSample.Through(one, one, two, .5f).Upper, ArmSample.Between(one, two, new Vector3(.25f)).Upper) < 1e-5f);

        // A path's way.
        Vector3[] path = [default, .5f * X, .5f * X + .5f * Y];
        PinSolver.PathPoint(path, 0, .2f, out var along);
        PinSolver.PathPoint(path, 0, .7f, out var on);
        PinSolver.PathPoint(path, 0, 3, out var past);
        PinSolver.PathPoint(path, 1, .5f, out var corner);
        PinSolver.PathPoint(path, 0, -1, out var before);
        Test("a path's way, at its ends and in a corner too", along == X && on == Y && past == Y && before == X &&
            Vector3.Distance(corner, Vector3.Normalize(X + Y)) < 1e-6f && MathF.Abs(PinSolver.PathLength(path) - 1) < 1e-6f);

        // A palm that faces nearly right already.
        var start = new ArmTurns(Quaternion.Identity, default, Quaternion.Identity, .25f * X, Quaternion.Identity, .25f * X + .2f * Z, Quaternion.Identity);
        var nearly = Quaternion.CreateFromAxisAngle(Z, .01f);
        var goal2 = new PalmGoal(start.Wrist, nearly, default, X, 0);
        Span<ReachMove> moves = stackalloc ReachMove[3];
        ArmPlacer.ReachPalm(start, goal2, false, 0, 1, MathF.PI, moves, out _, localNormal: Y);
        var left = Total(moves);
        ArmPlacer.ReachPalm(start, goal2, false, 0, 1, MathF.PI, moves, out _, localNormal: Y, faceLeast: .005f);
        Test("a palm's last degree is left alone unless asked for", Turned(left, Quaternion.Identity) < 1e-3f && MathF.Abs(Turned(Total(moves), Quaternion.Identity) - .01f) < 1e-3f);
    }

    private static Quaternion Total(ReadOnlySpan<ReachMove> moves) => moves[2].Rotation * moves[1].Rotation * moves[0].Rotation;

    private static float Turned(Quaternion a, Quaternion b) => MotionMath.RotationVector(Quaternion.Inverse(a) * b).Length();

    private static Quaternion Frame(in ArmGuideGoal goal)
    {
        var x = Vector3.Cross(goal.Palm, goal.Fingers);
        return Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(new(x.X, x.Y, x.Z, 0, goal.Palm.X, goal.Palm.Y, goal.Palm.Z, 0,
            goal.Fingers.X, goal.Fingers.Y, goal.Fingers.Z, 0, 0, 0, 0, 1)));
    }

    // A hand on a bar that moves: every turn of it, tried one by one.
    private static void Ways(ArmGuide guide, Action<string, bool, string> test)
    {
        Span<ArmGuideWay> ways = stackalloc ArmGuideWay[24];
        Span<ArmGuideGoal> goals = stackalloc ArmGuideGoal[24];
        Span<float> joints = stackalloc float[12], shown = stackalloc float[12], found = stackalloc float[12], none = stackalloc float[12];
        int quick = 0, full = 0, rough = 0, frames = 0, prices = 0;
        for (int i = 0; i < 90; i++)
        {
            var t = i / 30f;
            var grip = new Vector3(.18f + .14f * MathF.Sin(t * 2), 1.2f + .15f * MathF.Sin(t * 1.3f), .27f + .08f * MathF.Cos(t));
            var bar = Vector3.Normalize(new(MathF.Sin(t), .4f, MathF.Cos(t)));
            var side = Vector3.Normalize(Vector3.Cross(bar, Y));
            for (int k = 0; k < 24; k++)
            {
                var f = Vector3.Transform(side, Quaternion.CreateFromAxisAngle(bar, k * 15 * D));
                ways[k] = new(new(grip, f, Vector3.Cross(bar, f)), k % 5 == 4 ? float.PositiveInfinity : MathF.Abs(k - 12) * .4f);
            }
            frames++;

            var (best, least) = (-1, float.MaxValue);
            for (int k = 0; k < 24; k++)
                if (float.IsFinite(ways[k].Extra) && guide.Estimate(ways[k].Goal, -1) + ways[k].Extra is var cost && cost < least) (best, least) = (k, cost);
            if (guide.Easiest(ways, -1, out var got) != best || MathF.Abs(got - least) > 1e-3f) quick++;

            float Of(in ArmGuideGoal goal, bool roughly, Span<float> near, Span<float> q)
            {
                var fit = guide.Fit(goal, near, .12f, false, MathF.PI, q, rough: roughly);
                return fit.Cost + guide.FoldCost(q, goal.Grip - goal.Fingers * .060f - goal.Palm * .028f, goal.Fingers);
            }
            var costs = new List<(float Cost, int Way)>();
            for (int k = 0; k < 24; k++)
            {
                goals[k] = ways[k].Goal;
                costs.Add((Of(goals[k], true, shown, joints), k));
            }
            costs.Sort();
            if (guide.Easiest(goals, shown, .12f, 0, found, out var fit) != costs[0].Way || MathF.Abs(fit.Cost - costs[0].Cost) > 1e-3f) rough++;
            var x = Of(goals[costs[0].Way], false, shown, joints);
            var y = Of(goals[costs[1].Way], false, shown, none);
            if (guide.Easiest(goals, shown, .12f, 2, found, out fit) != (y < x ? costs[1].Way : costs[0].Way) || MathF.Abs(fit.Cost - MathF.Min(x, y)) > 1e-3f ||
                !found.SequenceEqual(y < x ? none : joints)) full++;
            found.CopyTo(shown);

            // One that the price alone decides.
            ways[7] = ways[7] with { Extra = -1e5f };
            if (guide.Easiest(ways, -1, out _) != 7) prices++;
        }
        test("the easiest way, the cheap ones first", quick == 0 && prices == 0, $"{quick} and {prices} of {frames} wrong");
        test("the easiest way roughly", rough == 0, $"{rough} of {frames} wrong");
        test("the best two in full", full == 0, $"{full} of {frames} wrong");
        test("no ways at all", guide.Easiest([], 0, out var least_) == -1 && float.IsPositiveInfinity(least_) &&
            guide.Easiest([], default, 0, 2, found, out var no) == -1 && !no.Found, "");
    }

    // An elbow's side on a hand that swings past the wanted direction.
    private static void Poles(Action<string, bool, string> test, Func<Vector3> way)
    {
        foreach (var fps in Rates)
        {
            var spring = new PoleSpring();
            float square = 0, fastest = 0, dt = 1f / fps;
            var last = Vector3.Zero;
            for (int i = 0; i < 4 * fps; i++)
            {
                // The hand goes straight through the wanted direction at one second in, and round behind it.
                var t = i * dt;
                var reach = new Vector3(.4f * MathF.Sin(2 * (t - 1)), -.4f, .05f * MathF.Sin(t));
                var pole = spring.Step(reach, -Y, 15, dt);
                square = MathF.Max(square, MathF.Abs(Vector3.Dot(pole, Vector3.Normalize(reach))) + MathF.Abs(pole.Length() - 1));
                if (i > 0) fastest = MathF.Max(fastest, MathF.Acos(Math.Clamp(Vector3.Dot(pole, last), -1, 1)) / D * fps);
                last = pole;
            }
            test($"an elbow swings past, never jumps, at {fps} fps", square < 1e-5f && fastest < 1500, $"{fastest:F0} degrees a second");

            // It arrives and stays.
            var line = way();
            var to = way();
            for (int i = 0; i < 2 * fps; i++) last = spring.Step(line, to, 15, dt);
            var wanted = Vector3.Normalize(to - line * Vector3.Dot(to, line));
            test($"and settles at {fps} fps", Vector3.Distance(last, wanted) < 1e-3f &&
                Vector3.Distance(spring.Step(line, line, 15, dt), wanted) < 2e-3f, $"{Vector3.Distance(last, wanted):E1}");
        }
    }
}
