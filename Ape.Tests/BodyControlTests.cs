using Ape.Posing;
using System.Numerics;

static class BodyControlTests
{
    const float Degree = MathF.PI / 180;
    static bool Near(Quaternion a, Quaternion b) => (MotionMath.Align(a, b) - b).Length() < 1e-5f;

    public static void Run(Action<string, bool, string> check)
    {
        GazeTests.Run(check);
        ChainTests.Run(check);
        var rig = ReachRig.Prepare(PosingTests.Read.Value.Idle.Rig);
        var model = rig.Rest.ToArray();
        var root = new MotionTransform(new(1, 2, 3), Quaternion.CreateFromAxisAngle(Vector3.UnitY, .5f), new(.8f, 1, 1.4f));
        var frame = new ReachFrame(rig, model, root);
        var back = rig.Back;
        var low = new Vector3(0, 1, 0);
        model[back[0]] = MotionTransform.Identity with { Position = low };
        model[back[2]] = MotionTransform.Identity with { Position = low + new Vector3(0, .3f, 0) };
        model[back[3]] = MotionTransform.Identity with { Position = low + new Vector3(0, .45f, 0) };
        model[back[4]] = MotionTransform.Identity with { Position = low + new Vector3(0, .55f, .1f) };
        model[rig.Left.Thigh] = model[rig.Left.Thigh] with { Position = low + .1f * Vector3.UnitX };
        model[rig.Right.Thigh] = model[rig.Right.Thigh] with { Position = low - .1f * Vector3.UnitX };
        var left = frame.ToWorld(model[back[2]].Position + Vector3.UnitX);
        var right = frame.ToWorld(model[back[2]].Position - Vector3.UnitX);
        var lean = Quaternion.CreateFromAxisAngle(Vector3.UnitX, .25f);
        Span<ReachMove> moves = stackalloc ReachMove[7];
        float yaw = -.1f;
        int n = BodyReach.TurnFor(frame, [left, right], [.75f, .25f], [lean, lean, lean], .03f, ref yaw, moves);
        float a = .75f * .75f * (3 - 2 * .75f), b = .25f * .25f * (3 - 2 * .25f);
        float want = (90 - 30) * Degree * .75f * (a - b) / (a + b);
        float expected = -.1f + (want + .1f) * (1 - MathF.Exp(-.03f * 5));
        check("back: two competing goals ease before the strongest weight", n == 3 && MathF.Abs(yaw - expected) < 1e-6f &&
            Near(moves[1].Rotation, lean * Quaternion.CreateFromAxisAngle(Vector3.UnitY, expected * a * .35f)), "");
        var saved = moves[0];
        float old = yaw;
        check("back: a short buffer leaves history and moves alone",
            BodyReach.TurnFor(frame, [left], [1], [], .1f, ref yaw, moves[..2]) == 0 && moves[0] == saved && yaw == old, "");
        n = BodyReach.TurnBack(frame, lean, new(.3f, -.1f, .2f), [.3f, .35f, .35f], moves);
        check("back: yaw, pitch and roll in the heading frame", n == 3 && Near(moves[0].Rotation,
            lean * Quaternion.CreateFromYawPitchRoll(.09f, -.03f, .06f) * Quaternion.Inverse(lean)), "");
        n = BodyReach.BendToward(frame, frame.ToWorld(low + Vector3.UnitZ), .6f, [.35f, .3f, .2f, .15f], .5f, 1, moves);
        var trunk = moves[2].Rotation * moves[1].Rotation * moves[0].Rotation;
        check("back: hanging arms undo only the turns above them", n == 7 &&
            Near(moves[5].Rotation * trunk, Quaternion.Identity) && Near(moves[6].Rotation * trunk, Quaternion.Identity) &&
            Near(moves[4].Rotation * moves[3].Rotation * trunk, Quaternion.CreateFromAxisAngle(Vector3.UnitX, .3f)), "");
        var ankle = model[rig.Left.Ankle];
        var bent = moves[..n].ToArray();
        model[rig.Left.Ankle] = ankle with { Rotation = default };
        check("back: it bends the same with a leg that can't be read", !frame.Valid && BodyReach.BendToward(frame,
            frame.ToWorld(low + Vector3.UnitZ), .6f, [.35f, .3f, .2f, .15f], .5f, 1, moves) == n && moves[..n].SequenceEqual(bent), "");
        model[rig.Left.Ankle] = ankle;
        var chest = model[back[2]];
        model[back[2]] = chest with { Rotation = default };
        check("back: none without one of its own joints", BodyReach.BendToward(frame, frame.ToWorld(low + Vector3.UnitZ), .6f,
            [.35f, .3f, .2f, .15f], .5f, 1, moves) == 0, "");
        model[back[2]] = chest;

        var head = model[back[4]].Position;
        var point = head + new Vector3(0, -.03f, .08f);
        n = BodyReach.Nod(frame, frame.ToWorld(point), frame.ToWorld(point - .01f * Vector3.UnitY), Vector3.UnitX, 15 * Degree, moves);
        var neck = model[back[3]].Position;
        var after = neck + Vector3.Transform(head - neck, moves[0].Rotation) +
            Vector3.Transform(point - head, moves[1].Rotation * moves[0].Rotation);
        check("back: both pivots move the point", n == 2 && Vector3.Distance(after, point - .01f * Vector3.UnitY) < .0005f, "");
        n = BodyReach.Nod(frame, frame.ToWorld(point), frame.ToWorld(point - Vector3.UnitY), Vector3.UnitX, 15 * Degree, moves);
        check("back: two passes have one budget per joint", n == 2 && MathF.Max(MathF.Abs(moves[0].Rotation.X),
            MathF.Abs(moves[1].Rotation.X)) <= MathF.Sin(7.5f * Degree) + 1e-6f, "");
        var by = new Vector3(0, -.04f, .025f);
        n = BodyReach.Rock(frame, Vector3.Transform(by * root.Scale, root.Rotation), .5f, 12 * Degree, .04f, moves);
        float lower = .3f, upper = new Vector2(.25f, .1f).Length(), longest = lower + upper;
        float Open(float length)
        {
            if (length > longest - .04f) length = longest - .04f * MathF.Exp(-(length - (longest - .04f)) / .04f);
            return MathF.Acos((lower * lower + upper * upper - length * length) / (2 * lower * upper));
        }
        float bend = Math.Clamp((Open((head + by - low).Length()) - Open((head - low).Length())) * .5f, -12 * Degree, 12 * Degree);
        check("back: softened change of opening leaves head orientation", n == 3 && moves[0].Bone == back[0] &&
            Near(moves[1].Rotation, Quaternion.CreateFromAxisAngle(-Vector3.UnitX, bend)) &&
            Near(moves[2].Rotation * moves[1].Rotation * moves[0].Rotation, Quaternion.Identity), "");
        Supports(check);
    }

    static void Supports(Action<string, bool, string> check)
    {
        var state = new SupportHistory();
        var stand = BodyReach.SupportHeight(new(.02f, .06f), new(.3f, .2f), .01f, 0, 1, .04f, ref state);
        var transfer = BodyReach.SupportHeight(new(-.2f), new(.3f), .01f, .6f, .7f, .04f, ref state, kneelTarget: true);
        var lost = BodyReach.SupportHeight(new(float.NaN), new(float.NaN), float.NaN, 1, 1, .08f, ref state, kneelTarget: true);
        float expected = .015f + (.03f + (.12f * .7f - .03f) * .6f - .015f) * .5f;
        check("support: standing baseline, clamped knees and missing measurements", MathF.Abs(stand - .015f) < 1e-6f &&
            MathF.Abs(transfer - expected) < 1e-6f && MathF.Abs(lost - .12f) < 1e-6f, "");
        float Level(float drop) => BodyReach.LevelForDrop(drop, 1, 1, .45f, .05f, 68 * Degree);
        float sit = .41f + .59f * MathF.Acos(1 - (.65f - .5f) / .45f) / (68 * Degree);
        check("support: choose the nearer side of the squat to kneel gap", Level(.38f) == .4f && Level(.4f) == .41f &&
            MathF.Abs(Level(.65f) - sit) < 1e-6f && MathF.Abs(Level(2) - 1) < 1e-6f, "");
        var end = new FootTarget(Vector3.UnitX, Quaternion.CreateFromAxisAngle(Vector3.UnitY, 1), Vector3.UnitZ, .2f);
        var foot = BodyReach.Step(new(default, Quaternion.Identity), end, Vector3.UnitY, .06f, .25f);
        check("support: smooth step with a squared sine lift", Vector3.Distance(foot.At, new(.15625f, .03f, 0)) < 1e-6f &&
            Near(foot.Turn, Quaternion.CreateFromAxisAngle(Vector3.UnitY, .15625f)), "");
        var across = BodyReach.Step(end with { Swing = 3 }, end with { Swing = -3 }, Vector3.UnitY, 0, .5f);
        check("support: the knee swing crosses the seam the short way", MathF.Abs(MathF.Abs(across.Swing) - MathF.PI) < 1e-6f, "");
        var shift = BodyReach.Align([default, default], [Vector3.UnitX, Vector3.UnitY], [3, 1], .1f);
        check("support: cap the mean shift, keep the order of separated reaches", Vector3.Distance(shift, .1f * Vector3.Normalize(new(3, 1, 0))) < 1e-6f &&
            BodyReach.SharedPoint(default, default, .25f, Vector3.UnitX, .25f, true).X == .75f &&
            BodyReach.SharedPoint(default, default, .25f, Vector3.UnitX, .25f, false).X == .5f, "");
    }
}
