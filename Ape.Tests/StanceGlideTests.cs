using Ape.Posing;
using System.Numerics;

// Hips, knees and feet on their way to a squat or a kneel at once (BodyReachStanceGlide.cs), frame by frame at sixty a second.
static class StanceGlideTests
{
    const float Degree = MathF.PI / 180, Step = .0488f;   // 3 a second

    static readonly StanceTarget Up = new(0, 0), Deep = new(0, .55f), Low = new(0, .55f, true, Over: .55f), Sat = Low with { Seat = 1 }, Risen = Low with { Drop = .35f };

    public static void Run(Action<string, bool, string> check)
    {
        var idle = PosingTests.Read.Value.Idle;
        var rig = ReachRig.Prepare(idle.Rig);
        foreach (float size in new[] { .7f, 1, 1.2f })
            foreach (float tilt in new[] { 0, 8 * Degree })
                Courses(check, idle.Rig, rig, size, tilt);
        TakenOver(check, idle.Rig, rig);
        Turned(check, idle.Rig, rig);
        Pinned(check, idle, rig);
        Feet(check, idle.Rig, rig);
        Elsewhere(check, idle.Rig, rig);
        Refused(check, idle.Rig, rig);
    }

    sealed class Body
    {
        public readonly PoseRig Skeleton;
        public readonly ReachRig Rig;
        public readonly MotionTransform[] Stands;
        public readonly float Size;
        public MotionTransform Root = MotionTransform.Identity;
        public MotionTransform[] Model;
        public StanceGlide Glide;
        public ReachState Pins;
        public readonly ReachMove[] Moves = new ReachMove[BodyReach.MaxMoves];

        // The hips rolled to one side by the tilt, the feet still where they stood.
        public Body(PoseRig skeleton, ReachRig rig, float size, float tilt = 0)
        {
            (Skeleton, Rig, Size) = (skeleton, rig, size);
            Stands = rig.Rest.ToArray();
            for (int i = 0; i < Stands.Length; i++)
                Stands[i] = Stands[i] with { Position = Stands[i].Position * size };
            if (tilt != 0)
            {
                var (left, right) = (Stands[rig.Left.Ankle], Stands[rig.Right.Ankle]);
                Turn(Stands, rig.Body, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, tilt), new(0, -.02f * size, 0));
                (Left, Right) = (new(left.Position, left.Rotation), new(right.Position, right.Rotation));
            }
            Model = Stands.ToArray();
        }

        public FootTarget? Left, Right;
        public ReachFrame Frame => new(Rig, Stands, Root, Size) { Left = Left, Right = Right };
        public Vector3 At(int bone) => Model[bone].Position;

        public ReachResult Go(in StanceTarget target, float weight = 1, Quaternion? turn = null, float step = Step)
        {
            var result = BodyReach.GlideStance(Frame, turn ?? Quaternion.Identity, target, step, weight, Moves, ref Glide, Pins);
            if (!result.Found)
                return result;
            Pins = result.Next;
            Model = Stands.ToArray();
            foreach (var move in Moves.AsSpan(0, result.MoveCount))
                Turn(Model, move.Bone, move.Rotation, move.Translation);
            Turn(Model, Rig.Body, turn ?? Quaternion.Identity);
            return result;
        }

        void Turn(MotionTransform[] pose, int bone, Quaternion turn, Vector3 by = default)
        {
            var pivot = pose[bone].Position;
            for (int i = bone; i < pose.Length; i++)
                if (i == bone || PinChains.IsBelow(Skeleton, i, bone))
                    pose[i] = pose[i] with { Position = pivot + by + Vector3.Transform(pose[i].Position - pivot, turn), Rotation = Quaternion.Normalize(turn * pose[i].Rotation) };
        }

        StanceLeg Leg(ReachRig.Leg l) => new(At(l.Knee), At(l.Ankle), At(l.Toe));
        public StanceJoints Shown => new(At(Rig.Body), Leg(Rig.Left), Leg(Rig.Right));
        public int[] Joints => [Rig.Body, Rig.Left.Thigh, Rig.Right.Thigh, Rig.Left.Knee, Rig.Right.Knee, Rig.Left.Ankle, Rig.Right.Ankle, Rig.Left.Toe, Rig.Right.Toe];
        public float Lowest => MathF.Min(MathF.Min(At(Rig.Left.Knee).Y, At(Rig.Right.Knee).Y), MathF.Min(MathF.Min(At(Rig.Left.Ankle).Y, At(Rig.Right.Ankle).Y), MathF.Min(At(Rig.Left.Toe).Y, At(Rig.Right.Toe).Y))) / Size;
    }

    static void Courses(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, float size, float tilt)
    {
        var name = $"a glide at size {size}{(tilt == 0 ? "" : ", the hips tilted")}";
        var body = new Body(skeleton, rig, size, tilt);
        var (soles, balls) = ((body.Left?.At ?? body.At(rig.Left.Ankle), body.Right?.At ?? body.At(rig.Right.Ankle)), MathF.Min(body.At(rig.Left.Toe).Y, body.At(rig.Right.Toe).Y) / size);
        float rest = rig.Rest[rig.Body].Position.Y, floor = MathF.Min(balls, .015f) - 1e-3f;
        body.Go(Up, 0);   // (as the pins have it)
        body.Glide = default;
        var last = body.Joints.Select(body.At).ToArray();
        float worst = 0, lowest = 1, knees = 0, planted = 0;
        bool found = true;
        int shown = 0;

        void Run(in StanceTarget target, int frames, bool down = false, bool feet = false)
        {
            for (int i = 0; i < frames; i++)
            {
                found &= body.Go(target, MotionMath.SmoothStep(MathF.Min(1, ++shown / 30f))).Found;
                var now = body.Joints.Select(body.At).ToArray();
                for (int j = 0; j < now.Length; j++)
                    worst = MathF.Max(worst, Vector3.Distance(now[j], last[j]) / size);
                last = now;
                lowest = MathF.Min(lowest, body.Lowest);
                if (down)
                    knees = MathF.Max(knees, MathF.Max(MathF.Abs(body.At(rig.Left.Knee).Y / size - .055f), MathF.Abs(body.At(rig.Right.Knee).Y / size - .055f)));
                if (feet)
                    planted = MathF.Max(planted, MathF.Max(Vector3.Distance(body.At(rig.Left.Ankle), soles.Item1), Vector3.Distance(body.At(rig.Right.Ankle), soles.Item2)) / size);
            }
        }
        Run(Deep, 160, feet: true);
        check($"{name}: down by the drop from where the rig rests", MathF.Abs(body.At(rig.Body).Y / size - (rest - .55f)) < .002f && planted < 5e-4f, $"hips at {body.At(rig.Body).Y / size:F4} from {rest:F4}, the feet moved {planted * 1000:F2} mm");
        float squat = body.At(rig.Body).Y;
        Run(Low, 160);
        float width = (body.At(rig.Left.Knee).X - body.At(rig.Right.Knee).X) / size, aside = 2 * MathF.Abs(rig.Rest[rig.Left.Thigh].Position.X);
        check($"{name}: on to the knees as high as the squat", MathF.Abs(body.At(rig.Body).Y - squat) / size < .003f, $"{(body.At(rig.Body).Y - squat) * 1000 / size:F1} mm");
        check($"{name}: level over both knees, as far apart as the hips or a little more", MathF.Abs(body.At(rig.Left.Thigh).Y - body.At(rig.Right.Thigh).Y) / size < .001f && width >= aside - .002f && width <= 1.5f * aside + .002f, $"{width:F3} for {aside:F3}");
        Run(Sat, 160, down: true);
        Run(Risen, 160, down: true);
        Run(Sat, 40, down: true);
        check($"{name}: sat back and risen, the knees keep to the floor", knees < .001f, $"{knees * 1000:F2} mm off at most");
        Run(Up, 200);
        check($"{name}: up again", body.Glide.Left / size < .002f, $"{body.Glide.Left * 1000:F1} mm left");
        check($"{name}: nothing through the floor", lowest >= floor, $"{lowest * 1000:F1} mm at the lowest, {floor * 1000:F1} allowed");
        check($"{name}: no jump", found && worst < .04f, $"{worst * 1000:F1} mm a frame at most");
    }

    // A kneel of another solver's, gone on with.
    static void TakenOver(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        foreach (var (what, target) in new[] { ("sat back", Sat), ("to a squat", Deep) })
        {
            var body = new Body(skeleton, rig, 1);
            var moves = new ReachMove[BodyReach.MaxMoves];
            var kneel = BodyReach.Kneel(body.Frame, new(0, .6f, KneeAhead: .12f, KneeWidth: .22f, LevelHips: 1), moves);
            var pose = new Body(skeleton, rig, 1);
            foreach (var move in moves.AsSpan(0, kneel.MoveCount))
                for (int i = pose.Model.Length - 1; i >= move.Bone; i--)
                    if (i == move.Bone || PinChains.IsBelow(skeleton, i, move.Bone))
                        pose.Model[i] = pose.Model[i] with { Position = pose.At(move.Bone) + move.Translation + Vector3.Transform(pose.At(i) - pose.At(move.Bone), move.Rotation), Rotation = Quaternion.Normalize(move.Rotation * pose.Model[i].Rotation) };
            body.Glide = new(pose.Shown, 1);
            var found = body.Go(target, step: 0).Found;
            float off = body.Joints.Max(j => Vector3.Distance(body.At(j), pose.At(j)));
            check($"a kneel gone on with, {what}: from just where it was", kneel.Found && found && off < .002f, $"{off * 1000:F2} mm off");
        }

        foreach (float weight in new[] { .025f, .25f, .5f, .75f })
        {
            var pose = new Body(skeleton, rig, 1);
            bool found = pose.Go(Sat, weight, step: 1).Found;
            var body = new Body(skeleton, rig, 1) { Glide = new(pose.Shown, weight) };
            found &= body.Go(Deep, weight, step: 0).Found;
            float off = body.Joints.Max(j => Vector3.Distance(body.At(j), pose.At(j)));
            check($"a glide taken over at weight {weight} keeps every joint at step zero", found && off < .0005f, $"{off * 1000:F3} mm off");
        }
    }

    // The body turned on its feet: they stay on their pins.
    static void Turned(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        var body = new Body(skeleton, rig, 1);
        var (left, right) = (body.At(rig.Left.Ankle), body.At(rig.Right.Ankle));
        var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, .3f);
        for (int i = 0; i < 160; i++)
            body.Go(Deep with { Drop = .3f }, turn: turn);
        var faces = Vector3.Transform(Vector3.UnitX, turn);
        var hips = Vector3.Normalize(body.At(rig.Left.Thigh) - body.At(rig.Right.Thigh));
        float off = MathF.Max(Vector3.Distance(body.At(rig.Left.Ankle), left), Vector3.Distance(body.At(rig.Right.Ankle), right));
        check("a squat turned: the body faces that way, the feet stand as they did", off < 5e-4f && Vector3.Dot(faces, hips) > .999f, $"{off * 1000:F2} mm");
    }

    // Measure after replay, including the caller's turn. A shallow squat from rest has no horizontal hip travel.
    static void Pinned(Action<string, bool, string> check, PosingTests.Figure idle, ReachRig rig)
    {
        foreach (string start in new[] { "rest", "idle", "unequal scale", "moving root", "handed over squat" })
        {
            var body = new Body(idle.Rig, rig, 1);
            if (start == "idle")
                idle.Pose.CopyTo(body.Stands, 0);
            if (start == "unequal scale")
                body.Root = new(new(2, 0, -3), Quaternion.CreateFromAxisAngle(Vector3.UnitY, .7f), new(1.3f, 1, .8f));
            var pins = Stood.Of(body.Frame);
            (body.Left, body.Right) = (pins.Left, pins.Right);
            bool moving = start is "moving root" or "handed over squat";
            var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, moving ? 0 : .3f);
            bool found = body.Go(Deep, turn: turn, step: 1).Found;
            if (start == "handed over squat")
            {
                body.Glide = new(body.Shown);
                found &= body.Go(Deep, step: 0).Found;
            }
            if (moving)
                body.Root = body.Root with { Position = new(.05f, 0, 0) };
            var result = body.Go(Deep, turn: turn);
            var frame = body.Frame;
            float error = MathF.Max(Vector3.Distance(frame.ToWorld(body.At(rig.Left.Ankle)), pins.Left.At),
                Vector3.Distance(frame.ToWorld(body.At(rig.Right.Ankle)), pins.Right.At));
            float hips = Vector3.Distance(frame.ToWorld(body.At(rig.Body)), result.Hips);
            check($"a deep squat keeps world pins from {start}", found && result.Found && error < .0005f && hips < .0005f,
                $"feet {error * 1000:F3} mm, hips {hips * 1000:F3} mm");
        }
    }

    static void Feet(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        foreach (var leg in new[] { rig.Left, rig.Right })
        {
            var body = new Body(skeleton, rig, 1);
            var toe = body.Stands[leg.Toe];
            body.Stands[leg.Toe] = toe with { Position = toe.Position + .03f * Vector3.UnitZ };
            bool found = body.Go(Deep, step: 1).Found;
            float lowest = float.PositiveInfinity;
            for (int i = 0; i < 320; i++)
            {
                found &= body.Go(i < 160 ? Low : Up).Found;
                lowest = MathF.Min(lowest, MathF.Min(body.At(rig.Left.Toe).Y, body.At(rig.Right.Toe).Y));
            }
            check($"a glide clears the floor with a longer {skeleton.Bones[leg.Toe].Name}", found && lowest >= Low.ToeHeight - .0005f,
                $"{lowest * 1000:F3} mm at the lowest");
        }
    }

    // The same anywhere in the world.
    static void Elsewhere(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        var here = new Body(skeleton, rig, 1);
        var there = new Body(skeleton, rig, 1) { Root = new(new(40, 7, -12), Quaternion.CreateFromAxisAngle(Vector3.UnitY, 2.1f), new(1.3f)) };
        float off = 0;
        bool found = true;
        for (int i = 0; i < 200; i++)
        {
            var target = i < 100 ? Sat : Up;
            var result = there.Go(target with { GroundY = 7 });
            found &= here.Go(target).Found && result.Found;
            off = MathF.Max(off, here.Joints.Max(j => Vector3.Distance(here.At(j), there.At(j))));
            found &= Vector3.Distance(result.Hips, there.Frame.ToWorld(there.At(rig.Body))) < 1e-3f;
        }
        check("a glide is the same wherever the body stands", found && off < 1e-3f, $"{off * 1000:F2} mm");
    }

    static void Refused(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        var body = new Body(skeleton, rig, 1);
        for (int i = 0; i < 20; i++)
            body.Go(Sat);
        var kept = body.Glide;
        var untouched = body.Moves.ToArray();
        bool none = true;
        void No(ReachResult result) => none &= !result.Found && kept.Equals(body.Glide) && untouched.AsSpan().SequenceEqual(body.Moves);
        No(body.Go(Sat with { Drop = -1 }));
        No(body.Go(Sat with { Drop = float.NaN }));
        No(body.Go(Sat with { GroundY = float.PositiveInfinity }));
        No(body.Go(Sat with { Seat = 2 }));
        foreach (float height in new[] { -.05f, float.NaN, float.PositiveInfinity })
        {
            No(body.Go(Sat with { KneeHeight = height }));
            No(body.Go(Sat with { AnkleHeight = height }));
            No(body.Go(Sat with { ToeHeight = height }));
        }
        No(body.Go(Sat, weight: float.NaN));
        No(body.Go(Sat, step: -.1f));
        No(body.Go(Sat, turn: default(Quaternion)));
        No(BodyReach.GlideStance(body.Frame, Quaternion.Identity, Sat, Step, 1, body.Moves.AsSpan(0, BodyReach.LegMoves), ref body.Glide));
        check("a glide without good numbers or room: refused, nothing written, the glide kept", none, "");

        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++)
            BodyReach.GlideStance(body.Frame, Quaternion.Identity, i < 50 ? Sat : Up, Step, 1, body.Moves, ref body.Glide);
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check("a glide allocates nothing", bytes == 0, $"{bytes} B");
    }
}
