using Ape;
using Ape.Posing;
using System.Numerics;

static class ArmGuideTests
{
    const float D = MathF.PI / 180;
    static readonly Vector3 X = Vector3.UnitX, Y = Vector3.UnitY, Z = Vector3.UnitZ;
    static readonly Quaternion I = Quaternion.Identity;

    public static void Run(Action<string, bool, string> check)
    {
        void Test(string name, bool pass) => check("arm guide: " + name, pass, "");
        var reference = new ArmReference(new(0, 1.06f, -.005f), new(.0237f, 1.2639f, -.0193f),
            new(.1177f, 1.2934f, -.0137f), .2492f, .2112f, new(.060f, .028f));
        var grid = new float[16 * 14];
        var valid = new byte[16];
        for (int i = 0; i < 16; i++)
        {
            var row = grid.AsSpan(i * 14, 14);
            valid[i] = 1;
            row[6] = i == 7 ? 1 : -1;
            row[8] = i % 8;
            row[9] = -1;
            row[11] = i < 8 ? -1 : 1;
        }
        var via = new float[12];
        via[6] = 1;
        var guide = new ArmGuide(reference, default, new(.07f), 2, 2, 2, grid, valid, via, [], [],
            [new(-180, 160, 90), new(180, 160, 90)]);
        var zero = new float[12];
        var rest = guide.Pose(zero);
        var exact = new ArmGuideGoal(rest.Grip, -Y, -X);
        static float Sq(float x) => x * x;
        var oldCost = Sq(15 * .012f) + Sq(12f / (12 - 2) + 2 * .8f) + Sq(70 * .003f) + Sq(10 * .012f);
        Test("strain at rest", Math.Abs(guide.Score(zero, exact).Cost - oldCost) < .0001f);
        var by = new float[12];
        by[5] = .7f;
        var blocked = new ArmGuide(reference, default, new(.07f), 2, 2, 2, grid, valid, by,
            [Sweep.Ball(rest.Wrist, .02f)], [0], [new(-180, 160, 90), new(180, 160, 90)]);
        var beforeBlock = new float[12];
        var afterBlock = new float[12];
        beforeBlock[6] = -.9f;
        afterBlock[6] = .9f;
        Test("wrist clearance selects the curved path", Math.Abs(blocked.Score(zero, exact).Depth - (.026f + .02f)) < .00001f &&
            blocked.Plan(beforeBlock, afterBlock, via, out _) && via.SequenceEqual(by));
        Array.Clear(grid);
        var middle = reference.Shoulder + new Vector3(.0175f, .035f, .035f);
        // The last corner points the other way. Its share drops out before normalization.
        var expectedX = (.75f * (0 + 1 + 2 + 3) + .25f * (4 + 5 + 6)) / (4 * .75f + 3 * .25f);
        Test("corners, sheet and copied grid", Math.Abs(guide.Natural(middle, 0).Fingers.X - expectedX) < .001f &&
            guide.Natural(middle, 1).Palm.X > .999f && guide.Natural(reference.Shoulder, 0).Fingers.X == 0);

        float[] q = [.12f, -.05f, .09f, .3f, .07f, -.4f, .6f, .32f, 1.3f, -.56f, .23f, -.15f];
        var p = guide.Pose(q);
        var old = Forward(reference, q);
        Test("twelve angles and the grip offset", Vector3.Distance(old.Grip, p.Grip) < .00001f &&
            Vector3.Distance(old.Elbow, p.Elbow) < .00001f && Vector3.Distance(old.Palm, p.Palm) < .00001f);
        var goal = new ArmGuideGoal(old.Grip, old.Fingers, old.Palm);
        var result = new float[12];
        Test("refit from a bent elbow", guide.Refit(goal, q, 0, result).Miss < .0001f &&
            guide.Apart(q, result) < .05f);
        Array.Fill(result, 9);
        Test("a cost ceiling leaves the incumbent intact", !guide.Fit(goal, q, .12f, false, MathF.PI, result, 0).Found &&
            result.All(x => x == 9));
        Test("fixed trunk and a feasible miss", guide.Fit(goal with { Grip = 3 * Z }, q, .12f, false, MathF.PI, result).Miss > 1 &&
            result[0] == 0 && result[1] == 0 && result[2] == 0);
        var state = new ArmGuideState();
        state.From(q);
        var direct = !guide.Plan(q, q, via, out var duration);
        Test("no detour when still", direct && duration == .3f && state.Settled);
        var far = (float[])q.Clone();
        far[6] += 2;
        var crossing = goal with { Grip = new(0, 4, 0) };
        guide.Step(crossing, state, .01f, far, [], result);
        guide.Step(crossing, state, .01f, far, [], result);
        var u = .01f / Math.Clamp(2 / (420 * D), .30f, .55f);
        Test("crossing starts from the shown arm", state.Moving && Math.Abs(result[6] - (q[6] + 2 * u * u * (3 - 2 * u))) < .00001f);
        state.Reset();
        var fit = guide.Aim(goal, state, result);
        Test("the first frame takes the prepared pose", fit.Found && guide.Step(goal, state, .016f, result, [], result).Found && state.Settled);
        var windows = new Vector3(0, .03f, .14f);
        var ends = new Vector3(.94f, .97f, 1);
        ArmGuide.Travel(zero, q, default, true, .5f, windows, ends, out var progress, result);
        var halfway = (float[])result.Clone();
        ArmGuide.Travel(zero, q, progress, false, 0, windows, ends, out _, result);
        Test("reversing preserves all three staggered groups", progress.X > progress.Y && progress.Y > progress.Z && result.SequenceEqual(halfway));
        var rolled = new float[12];
        rolled[9] = MathF.Tau;
        Test("a full roll has a shorter way", guide.Straight(zero, rolled) && !guide.Straight(q, q));

        var hand = ArmSample.Of(X, Z, Z, Y);
        var other = ArmSample.Of(Y, X, X, -Z);
        var part = ArmSample.Between(hand, other, new(.5f, 0, 1));
        Test("independent progress", Vector3.Distance(part.Wrist(.25f, .2f), Vector3.Normalize(X + Y) * .25f + Z * .2f) < .00001f &&
            Math.Abs(Quaternion.Dot(part.Bend, other.Bend)) > .99999f);
        var opposite = hand with { Upper = Vector3.Normalize(-X + .01f * Z) };
        var half = Quaternion.Slerp(I, Quaternion.CreateFromAxisAngle(Z, MathF.PI), .5f);
        Test("near opposite keeps the half turn axis", Vector3.Distance(ArmSample.Between(hand, opposite, new(.5f)).Upper,
            Vector3.Transform(X, half)) < .00001f);
        var bent = hand with { Bend = Quaternion.CreateFromAxisAngle(X, 1.1f) };
        var softened = .70f + .26f * (1 - MathF.Exp(-(1.1f - .70f) / .26f));
        Test("soft wrist stop", Math.Abs(MathF.Acos(bent.Eased(.70f, .26f).Fingers.Z) - softened) < .00001f);
        Test("opposite poles keep their side", Vector3.Distance(ArmPlacer.BetweenPoles(X, -X, Z, .5f), Y) < .00001f);
        var pole = ArmPlacer.ExamplePole(Z, [new(Z, X), new(.8f * Z + .6f * X, Y), new(-Z, -X), new(-Z, X)], out var sure);
        Test("nearest three examples", sure == 1 && Vector3.Distance(pole,
            Vector3.Normalize(X * MathF.Pow(.5f, 4) + Y * MathF.Pow(.3f, 4))) < .00001f);
        var left = ArmPlacer.Collar(X, .34f, .57f, 31, 10);
        var right = ArmPlacer.Collar(-X, .34f, .57f, 31, 10);
        Test("mirrored collar", MathF.Abs(Quaternion.Dot(left, Quaternion.CreateFromAxisAngle(Y, -5 * D) *
            Quaternion.CreateFromAxisAngle(Z, 15.5f * D))) > .99999f && MotionMirror.Rotation(left) == right);

        var speed = 1f;
        var rise = MotionMath.Rise(.5f, ref speed, 0, .4f, .02f);
        var expected = 1 + (-1 / .4f - 1) * (1 - MathF.Exp(-.02f * 11));
        Test("reversal keeps velocity", speed == expected && rise == .5f + expected * .02f && MotionMath.RiseWeights(1) == Vector4.One);
        MotionTransform[] a = [new(default, I, new(3)), new(X, I, Vector3.One)];
        MotionTransform[] b = [new(default, Quaternion.CreateFromAxisAngle(Z, MathF.PI / 2), new(2)), new(2 * Y, I, Vector3.One)];
        var blend = new MotionTransform[2];
        MotionMath.BlendBranch([-1, 0], [0, 1], a, b, [1, 0], [.5f, .1f], blend);
        Test("rider keeps its final offset without double scale", Vector3.Distance(blend[1].Position, Vector3.Normalize(X + Y) * 2) < .00001f);
        Test("148 degree fold", JointLimits.ArmRange(.25f, .2f, .995f, 148, out var near, out _) &&
            MathF.Abs(near - MathF.Sqrt(.25f * .25f + .2f * .2f - .1f * MathF.Cos(MathF.PI - 148 * D))) < 1e-6f);
        Test("measured room and hinge", JointLimits.Measured("j_ude_a_l") is { } limit &&
            JointLimits.ClampLocal(I, Quaternion.CreateFromAxisAngle(X, 130 * D), limit, 15, out var turn) &&
            MathF.Abs(JointLimits.Angles(I, turn).X - 111.7f) < .001f &&
            JointLimits.ClampRotationVector(I, Quaternion.CreateFromAxisAngle(X, .2f), default, default, 5, out var kept) && kept == I);

        ArmTurns start = new(I, default, I, -.25f * Y, I, -.25f * Y + .2f * Z, I);
        var history = new ArmPresentHistory();
        var moves = new ReachMove[4];
        var shown = new ReachMove[4];
        var view = new ViewVolume(.4f * Z, Z, X, Y, .5f, 1);
        var hang = new ArmHang(I, I, default, .25f, .2f);
        var straight = start with { Wrist = -.45f * Y };
        var rules = new ArmPresentation(new(45, 20, 0), new(45, 60, 30), new(.1f, .4f), new(0, .5f), new(1, 1.2f));
        Test("presentation from the mirrored outside", ArmPlacer.Presentation(default, -X, -2 * X, -.5f * X, Y,
            MotionSide.Right, rules) == rules.UpperDegrees);
        Test("straight reach transports the last pole", Vector3.Distance(Y,
            ArmPlacer.Pole(hang with { Chest = Quaternion.CreateFromAxisAngle(Z, MathF.PI / 2) }, Z,
                new(Y, -Y, default, default, 0, 0, 0, 12), X, .016f)) < .00001f);
        var bones = ArmBones.For(PosingTests.Read.Value.Idle.Rig, "j_te_l")!;
        var placed = ArmPlacer.Bend(bones, hang, start.Wrist, -Y, I);
        var adjusted = ArmPlacer.Adjust(bones, placed, default, new(20, 0));
        Test("upper twist leaves descendants alone", placed.Found && adjusted.Arm.Upper != placed.Arm.Upper &&
            adjusted.Arm.Fore == placed.Arm.Fore && adjusted.Arm.Hand == placed.Arm.Hand);
        Test("predicted elbow helper bends halfway", ArmPlacer.Present(straight, new(45, 60, 30), false, true, .016f,
            ref history, moves, shown) && Math.Abs(moves[2].Rotation.W - MathF.Cos(15 * D)) < .00001f &&
            shown[0].Rotation != moves[0].Rotation);
        var strike = ArmPlacer.Strike(straight, straight.Wrist + .06f * Z, Z, X, -X, 3, .42f, .13f);
        Test("strike levers", Math.Abs(strike.Elbow - .42f * 3 / .2f) < .001f && Math.Abs(strike.Wrist + .13f * 3 / .06f) < .001f &&
            ArmPlacer.StrikeMoves(strike, straight, new(.01f, 0, .01f, .1f), 0, moves) > 0);
        // An upper arm hanging down with the elbow at a right angle: three quarters of the way from 60 to 100 degrees.
        float Lifted(Vector3 asked, ArmPresentRule? rule, out float bend)
        {
            var anew = new ArmPresentHistory();
            ArmPlacer.Present(start, asked, false, true, .016f, ref anew, moves, shown, rule: rule);
            bend = anew.Turn.Y;
            return 2 * MathF.Acos(Math.Clamp(MathF.Abs(moves[0].Rotation.W), 0, 1)) / D;
        }
        const float left3 = 1 - .75f * .75f * (3 - 2 * .75f);
        var usual = Lifted(new(45, 80, 0), null, out var bent0);
        Test("the usual rule for holding an arm forward", MathF.Abs(usual - 45 * left3) < .05f && MathF.Abs(bent0 - 20 * left3) < .01f &&
            Lifted(new(45, 80, 0), new(), out var bent1) == usual && bent1 == bent0);
        var free = Lifted(new(45, 80, 0), new() { FoldRange = new(100, 120), BendMost = 115, BendFree = 50 }, out var bent2);
        Test("a rule of one's own for holding an arm forward", MathF.Abs(free - 45) < .05f && MathF.Abs(bent2 - 25) < .01f);
        // A bent left arm across the body and the right arm that mirrors it, both on a chest with X left.
        ArmTurns leftArm = new(I, new(.1f, 0, 0), I, new(.17f, -.22f, .08f), I, new(.13f, -.12f, .27f), I);
        var rightArm = new ArmTurns(I, Mirrored(leftArm.Shoulder), I, Mirrored(leftArm.Elbow), I, Mirrored(leftArm.Wrist), I);
        static Vector3 Mirrored(Vector3 v) => v with { X = -v.X };
        static bool Mirrors(ReachMove[] a, ReachMove[] b) => Enumerable.Range(0, 3).All(i =>
            MathF.Abs(Quaternion.Dot(MotionMirror.Rotation(a[i].Rotation), b[i].Rotation)) > .999999f);
        var other3 = new ReachMove[3];
        Vector3 palmAt = leftArm.Wrist + new Vector3(.01f, .02f, .06f), palmWay = Vector3.Normalize(new Vector3(-.9f, .1f, .2f));
        var struck = Vector3.Normalize(new Vector3(.2f, .8f, -.5f));
        var leftStrike = ArmPlacer.Strike(leftArm, palmAt, Z, palmWay, struck, 3, .42f, .13f);
        var rightStrike = ArmPlacer.Strike(rightArm, Mirrored(palmAt), Z, Mirrored(palmWay), Mirrored(struck), 3, .42f, .13f);
        Test("a right arm strikes as the mirror of the left with the chest's X left for both", MathF.Abs(leftStrike.Round) > .2f &&
            MathF.Abs(leftStrike.Round - rightStrike.Round) < 1e-5f &&
            ArmPlacer.StrikeMoves(leftStrike, leftArm, new(.03f, .02f, .04f, .15f), 0, moves) == 3 &&
            ArmPlacer.StrikeMoves(rightStrike, rightArm, new(.03f, .02f, .04f, .15f), 0, other3, side: MotionSide.Right) == 3 && Mirrors(moves, other3));
        // The target turned with the whole arm since the strike was learned: the same moves, turned as well.
        var turnedBy = Quaternion.CreateFromYawPitchRoll(.3f, .5f, -.2f);
        Vector3 Carried(Vector3 v) => Vector3.Transform(v, turnedBy);
        var carriedArm = new ArmTurns(turnedBy, Carried(leftArm.Shoulder), turnedBy, Carried(leftArm.Elbow), turnedBy, Carried(leftArm.Wrist), turnedBy);
        ArmPlacer.StrikeMoves(leftStrike, leftArm, new(.03f, .02f, .04f, .15f), .004f, moves);
        Test("a strike follows a target that turns on the way", ArmPlacer.StrikeMoves(leftStrike, carriedArm, new(.03f, .02f, .04f, .15f), .004f, other3,
            normal: 2 * Carried(struck)) == 3 && Enumerable.Range(0, 3).All(i => MathF.Abs(Quaternion.Dot(other3[i].Rotation,
                Quaternion.Normalize(turnedBy * moves[i].Rotation * Quaternion.Inverse(turnedBy)))) > .999999f));
        ArmPlacer.StrikeMoves(leftStrike, leftArm, new(.03f, .02f, .04f, .15f), .004f, other3, normal: struck);
        Test("and the normal it was learned with changes nothing", Enumerable.Range(0, 3).All(i =>
            MathF.Abs(Quaternion.Dot(moves[i].Rotation, other3[i].Rotation)) > .9999999f));
        var touch = new PalmGoal(new(.05f, -.02f, .3f), I, .06f * Z, new(.2f, -1, 0), 40);
        Test("a right arm without bones swings outward too", ArmPlacer.ReachPalm(leftArm, touch, false, 0, .45f, 0, moves, out _) &&
            ArmPlacer.ReachPalm(rightArm, touch with { Point = Mirrored(touch.Point), Elbow = Mirrored(touch.Elbow) }, false, 0, .45f, 0, other3, out _,
                side: MotionSide.Right) && Mirrors(moves, other3));
        Test("a reach in the arm's own plane takes no swing", ArmPlacer.ReachPalm(leftArm, touch, true, 0, .45f, 0, moves, out _) &&
            ArmPlacer.ReachPalm(leftArm, touch with { Swing = 0 }, true, 0, .45f, 0, other3, out _) && moves.Take(3).SequenceEqual(other3));
        Test("palm miss at full extension", ArmPlacer.ReachPalm(start, new(Z, I, default, -Y, 0), false,
            0, .45f, 0, moves, out var miss) && Math.Abs(miss - .551f) < .0001f);
        Test("no projection behind the eye", ElbowSolver.Projected(start, default, new(400), new(50), default, 8, new(-90, 90)) == 8);
        var swing = ElbowSolver.Projected(new(I, default, I, X, I, Z, I), Matrix4x4.Identity, new(400), new(200, 0), default, 0, new(-180, 180));
        Test("projected drag recovers globally", MathF.Abs(swing - 90) < 1);
        foreach (var side in new[] { MotionSide.Left, MotionSide.Right })
        {
            // The picture looks along the arm's line, so a swing is an angle on the screen.
            float sign = side == MotionSide.Left ? 1 : -1;
            Vector3 On(float degrees) => .25f * new Vector3(MathF.Cos(degrees * D), sign * MathF.Sin(degrees * D), 0);
            var pull = new ProjectedElbow();
            float Drag(float to, float drawn, int frames)
            {
                var arm = new ArmTurns(I, default, I, On(drawn), I, .4f * Z, I);
                var at = On(to) with { Z = 0 };
                float got = 0;
                for (int i = 0; i < frames; i++)
                    got = ElbowSolver.Projected(arm, Matrix4x4.Identity, new(400), new(200 * (1 + at.X), 200 * (1 - at.Y)), null, 0, side, 1, .016f,
                        new(-180, 180), ref pull);
                return got;
            }
            Drag(0, 0, 1);
            var asked = Drag(60, 0, 20);
            pull.Kept(40, side);
            var held = pull.Swing;
            var on = Drag(50, 40, 20);
            check($"arm guide: a drag the arm went only part of goes on from there {side}", MathF.Abs(asked - 60) < 1 && held == 40 && MathF.Abs(on - 50) < 1, $"asked {asked:F1}, kept {held:F1}, then {on:F1} of 50");
        }
        Test("four passes keep a perpendicular grip", ArmPlacer.FitAxis(hang, .35f * Z, X, -Y, new(.06f, .03f), out var axis) &&
            MathF.Abs(Vector3.Dot(Vector3.Transform(Z, axis.Hand), X)) < .0001f);
        var visible = ArmPlacer.OutsideView(hang, start, view, default, out var previous, out var first);
        Test("display search starts and follows", visible &&
            ArmPlacer.OutsideView(hang, start, view, previous, out var next, out var display, .016f) && next.Turn == 1 &&
            next.Move is { } move && Vector3.Distance(display.Wrist, Vector3.Lerp(first.Wrist, start.Wrist +
                new Vector3(move.X, move.Y, move.Z), 1 - MathF.Exp(-.016f * 16))) < .00001f);
        // A hand bone's fingers go along its X on either arm.
        var tilted = start with { Hand = Quaternion.CreateFromYawPitchRoll(-1.2f, .3f, .4f) };
        var along = Vector3.Transform(X, tilted.Hand);
        ArmPlacer.OutsideView(hang, tilted, view, default, out _, out var given, fingers: along);
        Test("without a finger direction the view goes by the hand's X", ArmPlacer.OutsideView(hang, tilted, view, default, out _, out var plain) && plain == given);
        foreach (var side in new[] { "_l", "_r" })
        {
            var rig = PosingTests.Read.Value.Idle.Rig;
            var handed = ArmBones.For(rig, "j_te" + side)!;
            var pose = ArmPlacer.Bend(handed, hang, start.Wrist, -Y, handed.Zero.HandRest);
            Vector3 At(string bone) => rig.Bones.First(b => b.Name == bone + side).Reference.Position;
            var toward = Vector3.Normalize(At("j_naka_a"));
            var face = Vector3.Normalize(Vector3.Cross(At("j_hito_a") - At("j_ko_a"), toward));
            if (Vector3.Dot(face, At("j_oya_a")) < 0) face = -face;
            // Bend, side and twist in turn.
            var least = new[] { 30 * X, 30 * Y, 30 * Z }.Min(by => MathF.Abs(Quaternion.Dot(ArmPlacer.Adjust(handed, pose, by, default).Arm.Hand,
                ArmPlacer.Adjust(handed, pose, by, default, Vector3.Transform(toward, pose.Arm.Hand), Vector3.Transform(face, pose.Arm.Hand)).Arm.Hand)));
            check($"arm guide: a wrist turns about the measured hand's axes by default {side}", pose.Found && least > .999f, $"{least:F5}");
        }
        // A right hand whose fingers point the mirrored way. In the frame with X outward its turn has them on -X, so they are given.
        var rightHand = Quaternion.Normalize(MotionMirror.Rotation(tilted.Hand) * Quaternion.CreateFromAxisAngle(Z, MathF.PI));
        var fingers = MotionMirror.Position(Vector3.Transform(X, rightHand));
        Test("a right arm's view is the mirror of the left's", Vector3.Distance(fingers, along) < 1e-6f &&
            ArmPlacer.OutsideView(hang, tilted with { Hand = MotionMirror.Rotation(rightHand) }, view, default, out _, out var right2, fingers: fingers) &&
            right2.Wrist == given.Wrist && Vector3.Distance(Vector3.Transform(X, MotionMirror.Rotation(right2.Hand)),
                MotionMirror.Position(Vector3.Transform(X, given.Hand))) < 1e-5f);

        void Frame()
        {
            guide.Step(goal, state, .016f, q, [], result);
            ArmPlacer.Present(start, default, true, false, .016f, ref history, moves, shown);
            ArmPlacer.OutsideView(hang, start, view, previous, out _, out _);
            ArmPlacer.StrikeMoves(strike, start, new(.1f), 0, moves);
            ElbowSolver.Projected(start, Matrix4x4.Identity, new(400), new(50), X, 0, new(-90, 90));
        }
        Frame();
        var before = GC.GetAllocatedBytesForCurrentThread();
        Frame();
        Test("warm calls allocate nothing", before == GC.GetAllocatedBytesForCurrentThread());
    }

    // Compose the original local axes independently of the guide's matrix columns.
    static ArmGuidePose Forward(ArmReference r, float[] q)
    {
        static Quaternion Rot(Vector3 axis, float angle) => Quaternion.CreateFromAxisAngle(axis, angle);
        var torso = Rot(Y, -q[0]) * (Rot(X, q[1]) * Rot(Z, -q[2]));
        var collar = Rot(Y, -q[4]) * Rot(Z, q[3]);
        var shoulder = r.Waist + Vector3.Transform(r.Collar - r.Waist, torso) + Vector3.Transform(r.Shoulder - r.Collar, torso * collar);
        var axis = new Vector3(q[5], 0, q[6]);
        var upper = torso * Rot(Vector3.Normalize(axis), axis.Length());
        var elbow = shoulder + Vector3.Transform(-Y, upper) * r.Upper;
        var fore = upper * (Rot(Y, -q[7]) * Rot(X, -q[8]));
        var wrist = elbow + Vector3.Transform(-Y, fore) * r.Fore;
        var hand = fore * (Rot(Y, -q[9]) * (Rot(Z, -q[10]) * Rot(X, -q[11])));
        var fingers = Vector3.Transform(-Y, hand);
        var palm = Vector3.Transform(-X, hand);
        return new(shoulder, elbow, wrist, fingers, palm, wrist + fingers * r.GripOffset.X + palm * r.GripOffset.Y);
    }
}
