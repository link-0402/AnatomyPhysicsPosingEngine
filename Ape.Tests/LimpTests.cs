using Ape;
using Ape.Posing;
using System.Numerics;

/// <summary>Limp parts, and whole poses kept as turns from rest.</summary>
static class LimpTests
{
    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok) => check("limp: " + name, ok, "");
        Hanging(Check);
        Riding(Check);
        Kept(Check);
        Limits(Check);
        Poses(Check);
    }

    static readonly Vector3 Gravity = new(0, -9.8f, 0);

    static void Hanging(Action<string, bool> check)
    {
        var pivot = new Vector3(1, 2, 3);
        var out_ = pivot + new Vector3(.3f, 0, 0);
        var rule = new LimpRule(0, 2, Gravity);
        foreach (int fps in new[] { 30, 60, 144 })
        {
            LimpState state = default;
            check($"it starts where it is posed, {fps} fps", LimpLimb.Hang(ref state, pivot, out_, default, rule, 1f / fps) == out_);
            float off = 0, step = 0;
            var was = out_;
            for (int i = 0; i < 8 * fps; i++)
            {
                var end = LimpLimb.Hang(ref state, pivot, out_, default, rule, 1f / fps);
                off = MathF.Max(off, MathF.Abs(Vector3.Distance(end, pivot) - .3f));
                step = MathF.Max(step, Vector3.Distance(end, was) * fps);
                was = end;
            }
            check($"it comes to hang straight down at its length, {fps} fps", off < 1e-6f && Vector3.Distance(was, pivot - new Vector3(0, .3f, 0)) < .002f && step < 3);

            // Put somewhere else, or read wrong for a frame: it starts again instead of flying there.
            var there = new Vector3(5, 0, 0);
            check($"a jump starts it again, {fps} fps", LimpLimb.Hang(ref state, pivot + there, out_ + there, default, rule, 1f / fps) == out_ + there && state.Velocity == default);
            check($"a pose that is no number is given back and starts it again, {fps} fps", float.IsNaN(LimpLimb.Hang(ref state, pivot, new(float.NaN), default, rule, 1f / fps).X) &&
                LimpLimb.Hang(ref state, pivot, out_, default, rule, 1f / fps) == out_);

            // Moving along steadily: slowed against the goal it doesn't trail, against nothing it would.
            state = default;
            float behind = 0;
            for (int i = 0; i < 2 * fps; i++)
            {
                var along = new Vector3(3f * i / fps, 0, 0);
                var end = LimpLimb.Hang(ref state, pivot + along, out_ + along, out_ + along, new(40, 4, WithGoal: true, MostCarried: 25), 1f / fps);
                if (i > fps) behind = MathF.Max(behind, Vector3.Distance(end, out_ + along));
            }
            check($"carried along steadily it doesn't trail, {fps} fps", behind < .02f);
        }
        LimpState none = default;
        LimpLimb.Hang(ref none, pivot, out_, default, rule, .01f);
        check("no time gone: as posed", LimpLimb.Hang(ref none, pivot, out_, default, rule, 0) == out_);
    }

    static void Riding(Action<string, bool> check)
    {
        Vector3 pivot = new(.1f, 1, 0), posed = new(.1f, 1, .08f);
        var rule = new LimpRule(60, 9, Gravity, Steps: 4, MostSpeed: 3, Jolt: .6f);
        foreach (int fps in new[] { 30, 60, 144 })
        {
            float Off(Func<float, float> along, float turned, out float rest)
            {
                LimpState state = default;
                float most = 0;
                rest = 0;
                for (int i = 0; i < 4 * fps; i++)
                {
                    var body = new MotionTransform(new(along((float)i / fps), 0, 0), Quaternion.CreateFromAxisAngle(Vector3.UnitY, turned), Vector3.One);
                    var end = LimpLimb.Ride(ref state, body, pivot, posed, posed, rule, 1f / fps);
                    if (i == 3 * fps - 1) rest = end.X - pivot.X;
                    if (i >= 3 * fps) most = MathF.Max(most, MathF.Abs(end.X - pivot.X - rest));
                }
                return most;
            }
            // (after three seconds of the same it hangs still, then the body stops)
            float steady = Off(t => 4 * t, 0, out _), stopped = Off(t => 4 * MathF.Min(t, 3), 0, out _);
            check($"walking along steadily doesn't swing it, stopping does, {fps} fps", steady < 1e-3f && stopped > .01f);
            LimpState still = default;
            LimpLimb.Ride(ref still, MotionTransform.Identity, pivot, posed, posed, rule, 1f / fps);
            var moved = LimpLimb.Ride(ref still, MotionTransform.Identity, pivot + new Vector3(0, .05f, 0), posed, posed, rule, 1f / fps, still: true);
            check($"held still it goes with its pivot, {fps} fps", Vector3.Distance(moved, pivot + new Vector3(0, .05f, 0) + Vector3.Normalize(posed - pivot) * Vector3.Distance(posed, pivot + new Vector3(0, .05f, 0))) < 1e-6f &&
                still.Velocity == default);
        }
    }

    static void Kept(Action<string, bool> check)
    {
        var pivot = new Vector3(0, 1, 0);
        var body = new Sweep(new(0, .2f, .02f), new(0, .9f, .02f), .1f, .1f);
        LimpState state = default;
        float deepest = float.PositiveInfinity, last = 0;
        for (int i = 0; i < 600; i++)
        {
            var end = LimpLimb.Hang(ref state, pivot, pivot + new Vector3(0, -.2f, .4f), default, new(0, 3, Gravity), 1 / 60f, [body]);
            last = ReachCapsules.Distance(end, body.A, body.B);
            deepest = MathF.Min(deepest, last);
        }
        check("it comes to lie against a body, not in it", deepest > .098f && last < .102f);
        state = default;
        float lowest = float.PositiveInfinity;
        for (int i = 0; i < 600; i++) lowest = MathF.Min(lowest, LimpLimb.Hang(ref state, pivot, pivot + new Vector3(.4f, 0, 0), default, new(0, 3, Gravity), 1 / 60f, floor: .8f).Y);
        check("...and not through the ground", lowest > .795f && state.End.Y < .805f);
        // Right on a body's middle it still has a way out.
        Vector3 inside = new(0, .5f, .02f), speed = default;
        LimpLimb.Step(ref inside, ref speed, new(0, .5f, 1), 1, default, new(0, 0, Steps: 1), .01f, obstacles: [body]);
        check("a point in the very middle of a body gives numbers", float.IsFinite(inside.LengthSquared() + speed.LengthSquared()));
    }

    static void Limits(Action<string, bool> check)
    {
        Vector3 posed = Vector3.UnitX, hangs = -Vector3.UnitY * .4f;
        check("a joint lets it go as far as it can", LimpLimb.Within(posed, hangs, .5f, out var turn) &&
            MathF.Abs(MathF.Acos(Vector3.Dot(Vector3.Transform(posed, turn), posed)) - .5f) < 1e-4f && MathF.Abs(Vector3.Transform(posed, turn).Z) < 1e-6f);
        check("...and all the way within its range", !LimpLimb.Within(posed, hangs, 2, out turn) && Vector3.Distance(Vector3.Transform(posed, turn), -Vector3.UnitY) < 1e-6f);
        check("...to the other side as well", !LimpLimb.Within(posed, -posed, 4, out turn) && Vector3.Distance(Vector3.Transform(posed, turn), -posed) < 1e-5f);
        check("nothing to turn", !LimpLimb.Within(posed, posed * 2, 1, out turn) && turn == Quaternion.Identity && !LimpLimb.Within(posed, default, 1, out turn) && turn == Quaternion.Identity);
        var state = new LimpState { End = Vector3.Zero, Velocity = Vector3.UnitX };
        state.Stop(Vector3.UnitY, .5f, .2f, .5f);
        check("stopped by its joint", state.End == Vector3.UnitY && Vector3.Distance(state.Velocity, new(.5f, .4f, 0)) < 1e-6f);
    }

    static void Poses(Action<string, bool> check)
    {
        var random = new Random(3);
        float R(float a) => (random.NextSingle() * 2 - 1) * a;
        Quaternion Turn(float a) => Quaternion.CreateFromYawPitchRoll(R(a), R(a), R(a));
        short[] parents = [-1, 0, 1, 2, 1, 4, 5, 3];
        int n = parents.Length;
        float off = 0, turned = 0, kept = 0, lengths = 0;
        bool bad = true;
        for (int round = 0; round < 200; round++)
        {
            var rest = new Quaternion[n];
            var start = new MotionTransform[n];
            var other = new MotionTransform[n];
            // The same joints on two bodies: other lengths, another pose.
            for (int i = 0; i < n; i++)
            {
                rest[i] = Turn(3);
                start[i] = new(new(R(1), R(1), R(1)), Turn(3), Vector3.One);
                other[i] = new(new(R(1), R(1), R(1)), Turn(3), new(1.1f));
            }
            MotionTransform[] a = new MotionTransform[n], b = new MotionTransform[n];
            var mine = new RestPose(parents, rest, start, a);
            var theirs = new RestPose(parents, rest, other, b);
            for (int i = 0; i < n; i++)
            {
                if (!mine.Hangs(i)) { mine.Leave(i); theirs.Leave(i); continue; }
                mine.Put(i, mine.Change(i));
                theirs.Put(i, mine.Change(i));
            }
            for (int i = 0; i < n; i++)
            {
                // Its own turns put it back as it was.
                off = MathF.Max(off, Vector3.Distance(a[i].Position, start[i].Position));
                turned = MathF.Max(turned, 1 - MathF.Abs(Quaternion.Dot(a[i].Rotation, start[i].Rotation)));
                if (i == 0) continue;
                // Another body in the same pose: the same turn against the parent, its own lengths.
                Quaternion Local(MotionTransform[] of) => Quaternion.Inverse(of[parents[i]].Rotation * Quaternion.Inverse(rest[parents[i]])) * of[i].Rotation * Quaternion.Inverse(rest[i]);
                kept = MathF.Max(kept, 1 - MathF.Abs(Quaternion.Dot(Local(b), Local(start))));
                lengths = MathF.Max(lengths, MathF.Abs(Vector3.Distance(b[i].Position, b[parents[i]].Position) - Vector3.Distance(other[i].Position, other[parents[i]].Position)));
            }
            bad &= !mine.Put(3, new Quaternion(float.NaN, 0, 0, 1)) && a[3].Position == start[3].Position;
        }
        check("a pose's own turns from rest give the pose", off < 2e-6f && turned < 1e-6f);
        check("another body takes the same turns at its own lengths", kept < 1e-6f && lengths < 2e-6f);
        check("a turn that is no number leaves the bone as animated", bad);
    }
}
