using Ape.Posing;
using System.Numerics;

static class GazeTests
{
    const float Degree = MathF.PI / 180;
    static readonly Quaternion I = Quaternion.Identity;

    static bool Near(Quaternion a, Quaternion b) => (MotionMath.Align(a, b) - b).Length() < 1e-5f;

    public static void Run(Action<string, bool, string> check)
    {
        var chest = Quaternion.CreateFromYawPitchRoll(.32f, -.11f, .43f);
        var neck = Quaternion.CreateFromAxisAngle(Vector3.UnitX, .2f);
        var head = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -.5f);
        var frame = new GazeFrame(new(0, 1.4f, 0), new(.02f, 1.54f, .03f), new(0, .032f, .04f),
            chest, neck, head, Quaternion.Inverse(head), neck);
        var history = new GazeHistory();
        bool ok = true;
        Vector2? was = null;
        foreach (var local in new Vector3[] { new(.2f, .5f, .16f), new(0, .75f, 0), new(.01f, 0, -.7f), new(-.4f, -.6f, .32f) })
        {
            var target = frame.Head + Vector3.Transform(local, chest);
            var expected = Facing(frame, target, ref was);
            var actual = HeadSolver.Look(frame, target, .65f, .025f, ref history);
            ok &= Near(actual.NeckDelta, expected.NeckDelta) && Near(actual.HeadDelta, expected.HeadDelta) &&
                MathF.Abs(expected.Confidence - actual.Confidence) < 1e-5f;
        }
        check("gaze: moved eye origin, rolled chest and partial neck turn", ok, "");
        var before = history;
        HeadSolver.Look(frame with { HeadNow = default }, Vector3.One, 1, .1f, ref history);
        check("gaze: invalid pose leaves the last angles", before == history, "");
        var (hips, back) = HeadSolver.ShareYaw(-MathF.PI, true);
        check("gaze: the back takes what the hips leave", hips == -45 * Degree && back == -55 * Degree &&
            HeadSolver.ShareYaw(.2f, false) == (0f, 0f), "");

        var eye = new MotionTransform(new(.01f, 1.5f, 0), head, Vector3.One);
        var face = Quaternion.Normalize(head * Quaternion.Inverse(neck));
        Vector3 at = eye.Position + Vector3.Transform(new Vector3(0, 1, 0), face);
        Span<Quaternion> turned = stackalloc Quaternion[2];
        float high = 16 * Degree;
        float pitch = high * .6f + high * .4f * (1 - MathF.Exp(-(MathF.PI / 2 - high * .6f) / (high * .4f)));
        var want = face * Quaternion.CreateFromAxisAngle(Vector3.UnitX, -pitch) * Quaternion.Inverse(face);
        var one = HeadSolver.Eyes(frame, at, .5f, 32 * Degree, I, [eye], [neck], turned);
        check("gaze: one eye starts from its own neutral in a rolled head", one &&
            Near(turned[0], Quaternion.Slerp(head, Quaternion.Normalize(want * head * neck), .5f)), "");
        var other = eye with { Position = eye.Position + .06f * Vector3.UnitX };
        at = (eye.Position + other.Position) * .5f + Vector3.Transform(.07f * Vector3.UnitZ, face);
        check("gaze: both eyes look from the midpoint", HeadSolver.Eyes(frame, at, 1, .5f, neck, [eye, other], [I, I], turned)
            && Near(turned[0], face) && Near(turned[1], face), "");

        var neutral = new GazeFrame(default, Vector3.UnitY, default, I, I, I, I, I);
        var fade = new Vector2(105, 160) * Degree;
        var tracked = new GazeHistory();
        tracked.Track(neutral.Head + Vector3.UnitZ, 1, .1f);
        var (point, weight) = tracked.Track(neutral.Head + Vector3.UnitX, 1, .1f);
        float left = MathF.Exp(-1.5f);
        check("gaze: target and weight follow critically damped springs", point is { } p &&
            Vector3.Distance(p, neutral.Head + Vector3.Lerp(Vector3.UnitX, Vector3.UnitZ, 1.75f * MathF.Exp(-.75f))) < 1e-6f &&
            MathF.Abs(weight - (1 - 2.5f * left)) < 1e-6f, "");
        var follow = HeadSolver.Follow(neutral, neutral.Head + Vector3.UnitX, .5f, .52f, 34 * Degree, fade);
        var behind = HeadSolver.Follow(neutral, neutral.Head - Vector3.UnitZ, 1, .52f, 34 * Degree, fade);
        check("gaze: share the capped turn and fade behind", Near(follow.NeckDelta, Quaternion.CreateFromAxisAngle(Vector3.UnitY, 17 * Degree * .42f)) &&
            Near(follow.HeadDelta, Quaternion.CreateFromAxisAngle(Vector3.UnitY, 17 * Degree * .58f)) && behind.HeadDelta == I, "");
        var tipped = HeadSolver.Follow(neutral, neutral.Head + Vector3.UnitX, 0, .52f, 34 * Degree, fade, new Vector2(9, 14) * Degree);
        check("gaze: tipping is independent of attention", Near(tipped.HeadDelta * tipped.NeckDelta,
            Quaternion.CreateFromAxisAngle(Vector3.UnitX, -23 * Degree)), "");
        var keep = HeadSolver.Keep(neutral, -Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 2), .75f, 80 * Degree);
        check("gaze: counter-turn takes the short way and caps before weighting", Near(keep.NeckDelta, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 30 * Degree))
            && Near(keep.HeadDelta * keep.NeckDelta, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 60 * Degree)), "");
        var start = MotionTransform.Identity with { Position = Vector3.UnitZ };
        var guess = HeadSolver.Predict(start, default, Vector3.One - Vector3.UnitY, .52f, 34 * Degree, .7f);
        check("gaze: prediction about a pivot and pitch net of the last tilt", Vector3.Distance(guess.Position,
            Vector3.Transform(start.Position, Quaternion.CreateFromAxisAngle(Vector3.UnitY, 34 * Degree * .7f))) < 1e-6f &&
            MathF.Abs(HeadSolver.PitchNeeded(.2f, new(0, .1f, .995f), .04f, .5f) - (.24f - MathF.Asin(.1f))) < 1e-6f, "");
    }

    // The original two solves, with the second pivot carried by the full first turn.
    static GazeResult Facing(GazeFrame f, Vector3 target, ref Vector2? was)
    {
        static float Ease(float a, float b, float x)
        {
            float t = Math.Clamp((x - a) / (b - a), 0, 1);
            return t * t * (3 - 2 * t);
        }
        static float Soft(float x, float easy, float most) => MathF.Abs(x) <= easy ? x :
            MathF.Sign(x) * (easy + (most - easy) * (1 - MathF.Exp(-(MathF.Abs(x) - easy) / (most - easy))));
        static Quaternion Turn(float yaw, float pitch) => Quaternion.CreateFromYawPitchRoll(yaw, -pitch, 0);
        static Quaternion Neck(Vector2 a) => Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathF.Sin(a.X) * 6 * Degree)
            * Turn(a.X * .45f, a.Y * .42f);
        float sure = 0;
        Vector2 Want(Vector3 from)
        {
            var goal = Vector3.Transform(target - from, Quaternion.Inverse(f.Chest));
            float yaw = 0, pitch = 0;
            var to = goal;
            for (int i = 0; i < 4; i++)
            {
                to = goal - Vector3.Transform(f.EyeOffset, Turn(yaw, pitch));
                yaw = MathF.Atan2(to.X, to.Z);
                pitch = MathF.Atan2(to.Y, MathF.Sqrt(to.X * to.X + to.Z * to.Z));
            }
            float far = MathF.Max(to.Length(), 1e-4f);
            sure = Ease(.12f, .45f, MathF.Sqrt(to.X * to.X + to.Z * to.Z) / far) *
                Ease(0, .3f, (MathF.Abs(to.X) + MathF.Max(to.Z, 0)) / far);
            return new(Soft(yaw * sure, 52 * Degree, 74 * Degree), pitch > 0 ?
                Soft(pitch, 52 * Degree, 72 * Degree) : Soft(pitch, 34 * Degree, 52 * Degree));
        }
        var want = Want(f.Head);
        var goes = Quaternion.Normalize(f.Chest * Neck(want) * f.NeckRest);
        want = Want(f.Neck + Vector3.Transform(f.Head - f.Neck, goes * Quaternion.Inverse(f.NeckNow)));
        if (was is { } last) want = last + (want - last) * (1 - MathF.Exp(-.025f * 14));
        was = want;
        var neck = Quaternion.Slerp(I, Quaternion.Normalize(f.Chest * Neck(want) * f.NeckRest * Quaternion.Inverse(f.NeckNow)), .65f);
        var head = Quaternion.Slerp(I, Quaternion.Normalize(f.Chest * Turn(want.X, want.Y) * f.HeadRest *
            Quaternion.Inverse(Quaternion.Normalize(neck * f.HeadNow))), .65f);
        return new(neck, head, want.X, want.Y, sure);
    }
}
