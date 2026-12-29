using Ape;
using Ape.Posing;
using System.Numerics;

static class PalmChoiceTests
{
    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok) => check("palm choice: " + name, ok, "");
        Palm(Check);
        Search(Check);
        Around(Check);
        Sliding(Check);
        Placement(Check);
        Bracing(check);
    }

    static bool Near(Vector3 a, Vector3 b) => Vector3.Distance(a, b) < 1e-5f;

    static void Palm(Action<string, bool> check)
    {
        var wrist = new Vector3(.1f, 1, -.2f);
        var middle = wrist + new Vector3(.07f, .01f, .02f);
        var across = new Vector3(.01f, .02f, .05f);
        var arm = new ArmTurns { Wrist = wrist, Hand = Quaternion.CreateFromYawPitchRoll(.3f, .6f, -.2f) };
        var point = new Vector3(.2f, .82f, .15f);
        var facing = new Vector3(1, 2, 0);
        var fingers = new Vector3(.3f, -.2f, 1);
        static Matrix4x4 Basis(Vector3 f, Vector3 n)
        {
            n = Vector3.Normalize(n);
            f = Vector3.Normalize(f - n * Vector3.Dot(f, n));
            var s = Vector3.Cross(f, n);
            return new(f.X, f.Y, f.Z, 0, n.X, n.Y, n.Z, 0, s.X, s.Y, s.Z, 0, 0, 0, 0, 1);
        }
        foreach (var side in new[] { MotionSide.Left, MotionSide.Right })
        foreach (bool knuckle in new[] { false, true })
        {
            var rest = PalmRest.From(side, wrist, middle, middle + across, middle, knuckle);
            var goal = ArmPlacer.Palm(arm, rest.Centre, rest.Normal, rest.Along, point, facing, fingers, -13);
            var n = Vector3.Normalize(Vector3.Cross(middle - wrist, across)) * (side == MotionSide.Left ? 1 : -1);
            var turn = Quaternion.CreateFromRotationMatrix(Matrix4x4.Transpose(Basis(middle - wrist, n)) * Basis(fingers, facing));
            var offset = Vector3.Transform(knuckle ? middle - wrist : Vector3.Lerp(wrist, middle, .6f) - wrist, Quaternion.Inverse(arm.Hand));
            var old = point - Vector3.Transform(offset, Quaternion.Normalize(turn * arm.Hand));
            check($"{side} knuckle {knuckle}", Near(ArmPlacer.Wrist(goal), old) && Near(goal.InHand, offset) && goal.Swing == -13);
        }
        check("edge-on fingers follow the reach", Near(ArmPlacer.FingersAcrossPalm(Vector3.UnitY, Vector3.UnitY,
            Vector3.UnitX, Vector3.Zero), Vector3.UnitX));
        var contact = new PalmContact(point, Vector3.UnitY, Vector3.UnitX);
        var undo = Matrix4x4.CreateScale(1, .8f, 1);
        var under = point + Vector3.UnitX * .02f;
        var moved = contact.BeforeDrawn(undo, out var shift, (under, .08f, .035f));
        float lift = 1 - Vector3.Distance(under, point) / .08f;
        var raised = point - Vector3.UnitY * (.035f * lift * lift * (3 - 2 * lift));
        check("lift before undoing the drawn change", Near(moved.Point, Vector3.Transform(raised, undo)) &&
            Near(shift, moved.Point - raised));
    }

    // At the limit all four measures are exactly on their thresholds.
    readonly record struct Trials(float Limit, bool KeepOnly = false, bool MissAll = false) : IPalmTrials
    {
        public PalmPlacement At(float radians)
        {
            var pose = new PlacedArm { Arm = new ArmTurns { Hand = Quaternion.Identity }, Strain = new(0, 1, 0) };
            float miss = MissAll ? .01f + MathF.Abs(radians - .375f) : .001f;
            return new(pose, new(0, KeepOnly ? 1.1f : 1, 0), default, miss, 5, 0)
                { Depth = MathF.Abs(radians) <= Limit ? .01f : .011f };
        }
    }

    static void Search(Action<string, bool> check)
    {
        GripTurnHistory h = default;
        var turn = ArmPlacer.GripTurn(new Trials(.671f), -1, 1, 0, ref h);
        check("eight intervals and four refinements", turn == -85f / 128 && h.Turn == turn);
        var eased = ArmPlacer.GripTurn(new Trials(2), 1, 1, .2f, ref h);
        check("ease is capped, choice stays whole", eased == turn + .25f && h.Turn == 1);
        ArmPlacer.GripTurn(new Trials(2, KeepOnly: true), 1.025f, 1, .01f, ref h);
        check("a small sway uses keep strain", h.Turn == 1.025f);
        ArmPlacer.GripTurn(new Trials(2, KeepOnly: true), 1.07f, 1, .01f, ref h);
        check("a larger turn needs take strain", h.Turn == 1.025f);
        var flipped = ArmPlacer.GripTurn(new Trials(2, MissAll: true), 1, -1, 0, ref h);
        check("no fit uses Prefer, changing thumb resets easing", flipped == .375f);
    }

    static void Around(Action<string, bool> check)
    {
        var (x, y) = ArmPlacer.GripFrame(new(0, -.35f, 1), Vector3.UnitY, Vector3.UnitY);
        check("carry across vertical", Near(x, Vector3.UnitX) && Near(y, -Vector3.UnitZ));
        var arc = new GripArc(default, Vector3.UnitZ, Vector3.UnitX, Vector3.UnitY, .04f, .01f, 12);
        var shoulder = new Vector3(0, .1f, -.4f);
        foreach (var side in new[] { MotionSide.Left, MotionSide.Right })
        {
            GripTurnHistory h = default;
            var got = ArmPlacer.Grip(arc, shoulder, side, GripSide.Over, 1, 0, ref h);
            float handed = side == MotionSide.Right ? 1 : -1;
            float slant = (12 + 10 * MathF.Abs(Vector3.Normalize(-shoulder).Z)) * MathF.PI / 180;
            var way = Vector3.Normalize(new Vector3(-handed, -1, 0));
            var face = Vector3.Normalize(Vector3.Cross(Vector3.UnitZ * handed, way));
            var fingers = Vector3.Normalize(way * MathF.Cos(slant) + Vector3.UnitZ * MathF.Sin(slant));
            check($"{side} starts 45 degrees from the side", Near(got.Facing, face) && Near(got.Fingers, fingers) &&
                Near(got.Point, -face * .04f - fingers * .01f));
            var start = ArmPlacer.Grip(arc, shoulder, side, GripSide.Over, -1, .05f, ref h);
            check($"{side} turns over from the last frame", Near(start.Facing, face) && Near(start.Fingers, fingers));
        }
        GripTurnHistory auto = default;
        ArmPlacer.Grip(arc, shoulder, MotionSide.Left, GripSide.Free, -1, 0, ref auto);
        for (int i = 0; i <= 4; i++) ArmPlacer.Grip(arc, shoulder, MotionSide.Left, GripSide.Free, 0, .1f, ref auto);
        bool waited = auto.Thumb == -1;
        var before = auto.Last;
        var next = ArmPlacer.Grip(arc, shoulder, MotionSide.Left, GripSide.Free, 0, .01f, ref auto);
        check("automatic reversal waits for sustained lean", waited && auto.Thumb == 1 && Near(before.Facing, next.Facing));

        // A reach just over the negative X axis would turn back the other way without the previous sign.
        var sway = new GripTurnHistory { Known = true, Thumb = 1, AroundThumb = 1, Around = MathF.PI + .1f };
        ArmPlacer.Grip(arc, new(.97f, -.21f, 0), MotionSide.Left, GripSide.Over, 1, .1f, ref sway);
        check("keep going across half a turn", sway.Around > MathF.PI + .1f);
    }

    static void Sliding(Action<string, bool> check)
    {
        // A moving grip just in front of the chest, near either end of the same stroke.
        foreach (var side in new[] { MotionSide.Left, MotionSide.Right })
        {
            float mirror = side == MotionSide.Left ? 1 : -1;
            var shoulder = new Vector3(.174f * mirror, 1.304f, -.030f);
            GripTurnHistory history = default;
            int thumb = 0;
            bool steady = true;
            for (int i = 0; i < 180; i++)
            {
                float t = .5f - .5f * MathF.Cos(i * .1f);
                var at = Vector3.Lerp(new(.108f * mirror, .947f, .142f), new(.122f * mirror, .886f, .203f), t);
                var axis = Vector3.Normalize(Vector3.Lerp(new(-.183f * mirror, .729f, -.66f), new(-.175f * mirror, .581f, -.795f), t));
                var (x, y) = ArmPlacer.GripFrame(new(0, -.35f, -1), Vector3.UnitY, axis);
                var arc = new GripArc(at, axis, x, y, .045f, .02f, 12) { Sliding = true };
                var palm = ArmPlacer.Grip(arc, shoulder, side, GripSide.Free, 0, 1 / 60f, ref history);
                if (i == 0) thumb = history.Thumb;
                var wrist = palm.Point - palm.Fingers * .04f;
                steady &= history.Thumb == thumb && (palm.Point.X - at.X) * mirror > 0 &&
                    Vector3.Distance(wrist, shoulder) < .46f && Near(palm.Point + palm.Fingers * arc.Along + palm.Facing * arc.Outward, at);
            }
            check($"{side} sliding grip stays on its side and in reach through the stroke", steady);
        }
    }

    static void Bracing(Action<string, bool, string> check)
    {
        var body = PosingTests.Read.Value.Idle;
        foreach (var (suffix, side, sign) in new[] { ("_l", MotionSide.Left, 1), ("_r", MotionSide.Right, -1) })
        {
            var bones = ArmBones.For(body.Rig, "j_te" + suffix)!;
            var arm = ArmTurns.Of(bones, body.Pose);
            var palm = PalmRest.From(side, arm.Wrist, body.Place("j_naka_a" + suffix),
                body.Place("j_hito_a" + suffix), body.Place("j_ko_a" + suffix));
            var hang = new ArmHang(arm.Chest, body.Pose[bones.Collar].Rotation, arm.Shoulder,
                Vector3.Distance(arm.Shoulder, arm.Elbow), Vector3.Distance(arm.Elbow, arm.Wrist));
            var goal = ArmPlacer.Palm(arm, palm.Centre, palm.Normal, palm.Along,
                new(sign * .09f, .62f, .366f), Vector3.UnitZ, -Vector3.UnitY, 0);
            var user = goal with { Swing = 20 };
            check($"braced {side} leaves a user turn alone", ArmPlacer.Brace(bones, hang, user, Vector3.UnitZ) == user, "");

            ArmPlaceHistory history = default;
            float off = 0, tilt = 0, shoulder = 0, wrist = 0, step = 0;
            bool valid = true;
            for (int i = 0; i <= 120; i++)
            {
                float down = .5f - .5f * MathF.Cos(i * MathF.Tau / 120);
                var from = hang with { Shoulder = new Vector3(sign * .11f, .92f - down * .24f, .06f + down * .12f) };
                var on = ArmPlacer.Brace(bones, from, goal, Vector3.UnitZ);
                var placed = ArmPlacer.Place(bones, from, on, history, 1f / 60, out var next, [], 1, arm.Hand);
                var turn = placed.Pose.Arm.Hand;
                valid &= placed.Pose.Found;
                if (i > 0) step = MathF.Max(step, 2 * MathF.Acos(Math.Min(1, MathF.Abs(Quaternion.Dot(history.Shown.Hand, turn)))));
                history = next;
                off = MathF.Max(off, placed.Miss);
                tilt = MathF.Max(tilt, Vector3.Distance(Vector3.UnitZ, Vector3.Transform(palm.Normal, turn * Quaternion.Inverse(arm.Hand))));
                shoulder = MathF.Max(shoulder, placed.Pose.Strain.Shoulder);
                wrist = MathF.Max(wrist, placed.Pose.Strain.Wrist);
            }
            check($"braced {side} keeps the palm flat through a deep crouch", valid && off < .001f && tilt < .01f &&
                shoulder <= 1.01f && wrist <= 1.01f && step < .1f,
                $"off {off * 1000:F2} mm, tilt {tilt:F3}, shoulder {shoulder:F2}, wrist {wrist:F2}, step {step * 180 / MathF.PI:F2} degrees");
        }
    }

    static void Placement(Action<string, bool> check)
    {
        var body = PosingTests.Read.Value.Idle;
        var bones = ArmBones.For(body.Rig, "j_te_l")!;
        var now = ArmTurns.Of(bones, body.Pose);
        var palm = PalmRest.From(MotionSide.Left, now.Wrist, body.Place("j_naka_a_l"), body.Place("j_hito_a_l"), body.Place("j_ko_a_l"));
        var collar = body.Pose[bones.Collar];
        var rule = new CollarRule(Vector3.UnitY, .3f, .2f, 10, 60, 40);
        var arc = new GripArc(now.Shoulder + new Vector3(.12f, -.24f, .18f), Vector3.UnitZ, Vector3.UnitX, Vector3.UnitY, .03f, .01f, 5);
        var undo = Matrix4x4.CreateScale(.95f, 1.05f, 1) * Matrix4x4.CreateTranslation(.01f, -.02f, 0);
        var original = new BodyLink(2, BodyArea.Hand, BodySide.Right, Sweep.Ball(new(2), .04f));
        BodyLink[] links = [original], scratch = new BodyLink[1];
        var arm = new GripPlacement(bones, now, collar.Rotation, palm, collar.Position, rule, links, 1, now.Hand)
            { Undo = undo, Scratch = scratch, Preferred = Vector3.UnitY, CollarDegrees = 10 };
        var search = new GripSearch(1);
        GripTurnHistory history = default;
        var best = ArmPlacer.Grip(arc, now.Shoulder, MotionSide.Left, GripSide.Over, 1, .016f, ref history, arm, search);
        var shown = ArmPlacer.PlaceGrip(arm, best, default, .016f, out var next, out var follow);
        var at = Vector3.Transform(best.Point, undo);
        var offset = at - best.Point;
        check("trials don't accumulate drawn corrections", links[0] == original &&
            Near(scratch[0].Shape.A, original.Shape.A + offset) && shown.Pose.Found && next.Elbow.HasValue);

        var hang = new ArmHang(now.Chest, collar.Rotation, now.Shoulder,
            Vector3.Distance(now.Shoulder, now.Elbow), Vector3.Distance(now.Elbow, now.Wrist));
        var delta = ArmPlacer.Follow(hang, collar.Position, at, rule, Quaternion.Identity, 1);
        var moved = ArmPlacer.Turn(hang, collar.Position, delta);
        var goal = ArmPlacer.Palm(now, palm.Centre, palm.Normal, palm.Along, at,
            Vector3.Normalize(Vector3.TransformNormal(best.Facing, undo)), Vector3.Normalize(Vector3.TransformNormal(best.Fingers, undo)), 0);
        var line = Vector3.Normalize(ArmPlacer.Wrist(goal) - moved.Shoulder);
        goal = goal with { Elbow = Vector3.Normalize(Vector3.UnitY - line * line.Y) };
        var old = ArmPlacer.Place(bones, moved, goal, default, .016f, out var expected, scratch, 1, now.Hand, collar: (collar.Position, 10));
        check("only the chosen arm advances", shown == old && follow == delta && next == expected);

        search.Reset();
        bool Keeps(in GripPlacement input, float change) => search.Keep(input, arc with { At = arc.At + Vector3.UnitY * change },
            GripSide.Over, 1, 1, moved, goal, scratch);
        check("small shifts add up from the search", !Keeps(arm, 0) && Keeps(arm, .002f) && Keeps(arm, .004f) && !Keeps(arm, .006f));
        scratch[0] = scratch[0] with { Shape = Sweep.Ball(new(3), .04f) };
        check("moving an obstacle asks again", !Keeps(arm, .006f));
        var invalid = arm with { Undo = default };
        var copy = history;
        check("invalid draw leaves the grip alone", ArmPlacer.Grip(arc, now.Shoulder, MotionSide.Left, GripSide.Over,
            1, .016f, ref copy, invalid) == default && copy == history);
    }
}
