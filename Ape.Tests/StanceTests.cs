using Ape.Posing;
using System.Numerics;

// The sums below are copies of the per-bone passes the solvers replaced. They stay here, in no library, to hold the look.
static class StanceTests
{
    const float Degree = MathF.PI / 180;

    public static void Run(Action<string, bool, string> check)
    {
        var skeleton = PosingTests.Read.Value.Idle.Rig;
        var rig = ReachRig.Prepare(skeleton);
        float head = 0, headTurn = 0, shaped = 0, shapedTurn = 0, hand = 0, handTurn = 0;
        bool found = true;
        foreach (float size in new[] { .84f, 1, 1.16f })
            foreach (bool mirrored in new[] { false, true })
                foreach (int seed in new[] { 1, 2 })
                {
                    var pose = new Pose(skeleton, rig, size, seed);
                    for (int step = 0; step <= 60; step++)
                    {
                        // In and out again with a jump on the way, never at rest.
                        float t = step / 60f, w = MotionMath.SmoothStep(MathF.Min(1, MathF.Min(3 * t, 3.4f - 3 * t)));
                        float side = (mirrored ? -1 : 1) * (.12f * MathF.Cos(5 * t) + (step > 30 ? .03f : 0));
                        var spot = new Vector3(side, 1.42f - .55f * t * seed / 2, .22f + .2f * MathF.Sin(3 * t)) * size;
                        found &= Lean(pose, spot, w, t, ref head, ref headTurn) & Shape(pose, spot, w, t, ref shaped, ref shapedTurn) &
                            Hand(pose, mirrored, new Vector3(3 * side, .5f + .3f * t, .55f) * size, w, ref hand, ref handTurn);
                    }
                }
        check("stance: a weighted, tilted reach is what the bone passes gave", found && head < .002f && headTurn < .5f * Degree, $"{head * 1000:F2} mm, {headTurn / Degree:F2} degrees");
        check("stance: a shaped back with its neck held is what the bone passes gave", found && shaped < .002f && shapedTurn < .5f * Degree, $"{shaped * 1000:F2} mm, {shapedTurn / Degree:F2} degrees");
        check("stance: a shoulder taken straight at its target and the head held up", found && hand < .002f && handTurn < .5f * Degree, $"{hand * 1000:F2} mm, {handTurn / Degree:F2} degrees");
        Legs(check, skeleton, rig);
        Knees(check, skeleton, rig);
        Straightened(check, skeleton, rig);
        Refused(check, skeleton, rig);
    }

    sealed class Pose
    {
        public readonly PoseRig Skeleton;
        public readonly ReachRig Rig;
        public readonly MotionTransform[] Model;
        public readonly float Size;

        public Pose(PoseRig skeleton, ReachRig rig, float size, int seed)
        {
            (Skeleton, Rig, Size) = (skeleton, rig, size);
            Model = rig.Rest.ToArray();
            for (int i = 0; i < Model.Length; i++)
                Model[i] = Model[i] with { Position = Model[i].Position * size };
            var random = new Random(seed);
            foreach (int bone in new[] { rig.Back[0], rig.Back[1], rig.Back[2], rig.Back[3], rig.Back[4], rig.Left.Thigh, rig.Left.Knee, rig.Right.Knee, rig.LeftShoulder, rig.RightShoulder })
                Turn(bone, Quaternion.CreateFromYawPitchRoll(Some(), (bone == rig.Left.Knee || bone == rig.Right.Knee ? .15f : 0) + Some(), Some()));
            float Some() => .14f * (random.NextSingle() - .5f);
        }

        Pose(Pose of) => (Skeleton, Rig, Size, Model) = (of.Skeleton, of.Rig, of.Size, of.Model.ToArray());
        public Pose Copy() => new(this);
        public ReachFrame Frame => new(Rig, Model, MotionTransform.Identity, Size);

        public void Turn(int bone, Quaternion turn, Vector3 by = default)
        {
            var pivot = Model[bone].Position;
            for (int i = bone; i < Model.Length; i++)
                if (i == bone || PinChains.IsBelow(Skeleton, i, bone))
                    Model[i] = Model[i] with { Position = pivot + by + Vector3.Transform(Model[i].Position - pivot, turn), Rotation = Quaternion.Normalize(turn * Model[i].Rotation) };
        }

        public void Put(ReadOnlySpan<ReachMove> moves)
        {
            foreach (var move in moves)
                Turn(move.Bone, move.Rotation, move.Translation);
        }

        public void Compare(Pose other, ReadOnlySpan<int> bones, ref float far, ref float turned)
        {
            foreach (int bone in bones)
            {
                far = MathF.Max(far, Vector3.Distance(Model[bone].Position, other.Model[bone].Position));
                turned = MathF.Max(turned, Angle(Model[bone].Rotation * Quaternion.Inverse(other.Model[bone].Rotation)));
            }
        }
    }

    static float Angle(Quaternion q) => 2 * MathF.Asin(MathF.Min(1, new Vector3(q.X, q.Y, q.Z).Length()));
    static Vector3 Normal(Vector3 v, Vector3 other) => v.LengthSquared() > 1e-10f ? Vector3.Normalize(v) : other;

    // A quarter of a degree or less was left alone.
    static Quaternion Onto(Vector3 a, Vector3 b) => Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)) > .99999f ? Quaternion.Identity : TwoBone.Between(a, b);

    static readonly Vector3 Lips = new(0, .03f, .09f);

    static Vector3 Mouth(Pose p, out Vector3 looks)
    {
        var bone = p.Model[p.Rig.Back[4]];
        var turned = Quaternion.Normalize(bone.Rotation * Quaternion.Inverse(p.Rig.Rest[p.Rig.Back[4]].Rotation));
        looks = Vector3.Transform(Vector3.UnitZ, turned);
        return bone.Position + Vector3.Transform(Lips * p.Size, turned);
    }

    // One pass up the back, each joint a share of the way to the target within the room it has left.
    static void Pass(Pose p, Vector3 aim, int joints, float share, ReadOnlySpan<float> room, Span<float> used)
    {
        for (int i = 0; i < joints; i++)
        {
            var pivot = p.Model[p.Rig.Back[i]].Position;
            Vector3 a = Mouth(p, out _) - pivot, b = aim - pivot;
            float angle = MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)), -1, 1));
            float step = MathF.Min(angle * share, room[i] - used[i]);
            if (!(step > .0005f))
                continue;
            p.Turn(p.Rig.Back[i], Quaternion.Slerp(Quaternion.Identity, Onto(a, b), step / angle));
            used[i] += step;
        }
    }

    static ReachGoal Goal(Pose p, Vector3 spot, Vector3 facing = default) => new(ReachPoint.HeadPoint, spot,
        Vector3.Transform(Lips * p.Size, Quaternion.Inverse(p.Rig.Rest[p.Rig.Back[4]].Rotation)), facing);

    static bool Lean(Pose start, Vector3 spot, float w, float t, ref float far, ref float turned)
    {
        ReadOnlySpan<float> most = [32, 32, 32, 40, 36];
        var facing = Vector3.Normalize(new Vector3(.3f * MathF.Sin(4 * t), -.2f, 1));
        var tilt = new Vector2(10 * MathF.Sin(9 * t), 6 * MathF.Cos(7 * t));
        const float meet = .7f;

        var old = start.Copy();
        Span<float> room = stackalloc float[5], used = stackalloc float[5];
        for (int i = 0; i < 5; i++)
            room[i] = most[i] * w * Degree;
        used.Clear();
        var aim = Vector3.Lerp(Mouth(old, out _), spot, w);
        for (int pass = 0; pass < 4; pass++)
            Pass(old, aim, 5, pass < 3 ? .4f : 1, room, used);
        Mouth(old, out var looks);
        float angle = MathF.Acos(Math.Clamp(Vector3.Dot(looks, facing), -1, 1));
        var turn = angle > .02f ? Quaternion.Slerp(Quaternion.Identity, TwoBone.Between(looks, facing), w * MathF.Min(1, 35 * Degree / angle)) : Quaternion.Identity;
        var forward = Normal(Vector3.Transform(looks, turn), Vector3.UnitZ);
        var across = Normal(Vector3.Cross(Vector3.UnitY, forward), Vector3.UnitX);
        turn = Quaternion.CreateFromAxisAngle(forward, tilt.X * w * Degree) * Quaternion.CreateFromAxisAngle(Vector3.UnitY, tilt.X * .35f * w * Degree) *
            Quaternion.CreateFromAxisAngle(across, tilt.Y * w * Degree) * turn;
        old.Turn(old.Rig.Back[4], turn);
        for (int i = 0; i < 5; i++)
            room[i] += 10 * w * Degree;
        for (int pass = 0; pass < 3; pass++)
            Pass(old, aim, 4, pass < 2 ? .5f : 1, room, used);
        var low = old.Model[old.Rig.Back[0]].Position;
        var mouth = Mouth(old, out _);
        if (TwoBone.InPlane(low, old.Model[old.Rig.Back[3]].Position, mouth, aim, out var bend, out _))
        {
            old.Turn(old.Rig.Back[3], Within(bend, room[3] - used[3]));
            old.Turn(old.Rig.Back[0], Within(TwoBone.Between(Mouth(old, out _) - low, aim - low), room[0] - used[0]));
        }
        Quaternion Within(Quaternion q, float left)
        {
            float by = 2 * MathF.Acos(MathF.Min(MathF.Abs(q.W), 1));
            return left > 0 && by > .0005f ? Quaternion.Slerp(Quaternion.Identity, q, MathF.Min(w, left / by) * meet) : Quaternion.Identity;
        }

        var now = start.Copy();
        Span<BackJoint> joints = stackalloc BackJoint[5];
        for (int i = 0; i < 5; i++)
            joints[i] = new(most[i] * w * Degree, Extra: (i == 4 ? 35 : 10 * w) * Degree);
        Span<ReachMove> moves = stackalloc ReachMove[5];
        Span<ReachMiss> miss = stackalloc ReachMiss[1];
        int n = BodyReach.BendBack(now.Frame, [Goal(now, spot, facing) with { Weight = w, Tilt = new Vector3(.35f * tilt.X, tilt.Y, tilt.X) * (w * Degree), Meet = meet, Bow = 0 }],
            moves, miss, joints);
        now.Put(moves[..n]);
        now.Compare(old, now.Rig.Back, ref far, ref turned);
        return n == 5 && Vector3.Distance(miss[0].At, Mouth(now, out _)) < 1e-4f;
    }

    static bool Shape(Pose start, Vector3 spot, float w, float t, ref float far, ref float turned)
    {
        ReadOnlySpan<float> shape = [30, 22, 12, -25, -30], slack = [25, 5, 5, 0, 0];
        float tipped = 8 * w * Degree, reach = MotionMath.SmoothStep(MathF.Min(1, 2 * t)), rock = 1.5f * MathF.Sin(8 * t) * Degree;
        var left = Normal(start.Model[start.Rig.Left.Thigh].Position - start.Model[start.Rig.Right.Thigh].Position, Vector3.UnitX);

        var old = start.Copy();
        for (int i = 0; i < 5; i++)
        {
            int bone = old.Rig.Back[i], below = i == 0 ? old.Rig.Body : old.Rig.Back[i - 1];
            var own = Quaternion.Inverse(old.Rig.Rest[below].Rotation) * old.Rig.Rest[bone].Rotation;
            var off = Quaternion.Normalize(old.Model[bone].Rotation * Quaternion.Inverse(own) * Quaternion.Inverse(old.Model[below].Rotation));
            if (off.W < 0)
                off = -off;
            float by = (shape[i] * Degree - 2 * MathF.Atan2(off.X * left.X + off.Y * left.Y + off.Z * left.Z, off.W)) * w;
            if (i == 0 && by > 0)
                by = MathF.Max(by - tipped, 0);
            old.Turn(bone, Quaternion.CreateFromAxisAngle(left, by));
        }
        Span<float> room = stackalloc float[5], used = stackalloc float[5];
        for (int i = 0; i < 5; i++)
            room[i] = slack[i] * w * Degree;
        used.Clear();
        var aim = Vector3.Lerp(Mouth(old, out _), spot, reach);
        for (int pass = 0; pass < 4; pass++)
            Pass(old, aim, 1, pass < 3 ? .5f : 1, room, used);
        for (int pass = 0; pass < 3; pass++)
            Pass(old, aim, 3, pass < 2 ? .5f : 1, room, used);
        for (int i = 0; i < 3; i++)
            old.Turn(old.Rig.Back[i], Quaternion.CreateFromAxisAngle(left, i == 0 ? -rock : .5f * rock));

        var now = start.Copy();
        Span<BackJoint> joints = stackalloc BackJoint[5];
        Span<float> angles = stackalloc float[5];
        for (int i = 0; i < 5; i++)
            (joints[i], angles[i]) = (new(slack[i] * w * Degree), shape[i] * Degree);
        Span<ReachMove> moves = stackalloc ReachMove[5];
        Span<ReachMiss> miss = stackalloc ReachMiss[1];
        bool ok = BodyReach.ShapeBack(now.Frame, angles, w, joints, tipped);
        int n = BodyReach.BendBack(now.Frame, [Goal(now, spot) with { Weight = reach, Bow = 0 }], moves, miss, joints);
        now.Put(moves[..n]);
        int pitched = BodyReach.Pitch(now.Frame, [-rock, .5f * rock, .5f * rock], moves);
        now.Put(moves[..pitched]);
        now.Compare(old, now.Rig.Back, ref far, ref turned);
        return ok && n == 5 && pitched == 3;
    }

    static bool Hand(Pose start, bool right, Vector3 spot, float w, ref float far, ref float turned)
    {
        int shoulder = right ? start.Rig.RightShoulder : start.Rig.LeftShoulder, head = start.Rig.Back[4];
        var headWas = start.Model[head].Rotation;
        float within = .5f * start.Size, most = 30 * w * Degree;
        Quaternion leftWas = start.Model[start.Rig.LeftShoulder].Rotation, rightWas = start.Model[start.Rig.RightShoulder].Rotation;

        var old = start.Copy();
        Span<float> used = stackalloc float[3];
        used.Clear();
        for (int pass = 0; pass < 4; pass++)
            for (int i = 0; i < 3; i++)
            {
                var at = old.Model[shoulder].Position;
                float away = Vector3.Distance(at, spot);
                if (away <= within)
                    continue;
                var pivot = old.Model[old.Rig.Back[i]].Position;
                Vector3 a = at - pivot, b = spot + (at - spot) / away * within - pivot;
                float angle = MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)), -1, 1));
                float step = MathF.Min(angle * (pass < 3 ? .4f : 1), most - used[i]);
                if (!(step > .0005f))
                    continue;
                old.Turn(old.Rig.Back[i], Quaternion.Slerp(Quaternion.Identity, Onto(a, b), step / angle));
                used[i] += step;
            }
        Back(head, headWas, back => 2 * MathF.Acos(MathF.Min(1, back.W)) is > .02f and var angle ? MathF.Min(.75f, 55 * Degree / angle) * w : 0);
        Back(old.Rig.LeftShoulder, leftWas, _ => .6f);
        Back(old.Rig.RightShoulder, rightWas, _ => .6f);
        void Back(int bone, Quaternion was, Func<Quaternion, float> share)
        {
            var back = Quaternion.Normalize(was * Quaternion.Inverse(old.Model[bone].Rotation));
            if (back.W < 0)
                back = -back;
            old.Turn(bone, Quaternion.Slerp(Quaternion.Identity, back, share(back)));
        }

        var now = start.Copy();
        Span<ReachMove> moves = stackalloc ReachMove[5];
        Span<ReachMiss> miss = stackalloc ReachMiss[1];
        int n = BodyReach.BendBack(now.Frame, [new(right ? ReachPoint.RightHand : ReachPoint.LeftHand, spot, Radius: within) { Bow = 0 }], moves, miss,
            [new(most), new(most), new(most)]);
        now.Put(moves[..n]);
        now.Put(moves[..BodyReach.RestoreHead(now.Frame, headWas, .75f, 55 * Degree, w, moves)]);
        now.Put(moves[..BodyReach.RestoreArms(now.Frame, leftWas, rightWas, .6f, moves)]);
        now.Compare(old, [.. now.Rig.Back, now.Rig.LeftShoulder, now.Rig.RightShoulder], ref far, ref turned);
        return n == 3;
    }

    // Somebody on their knees, shaken and turned at the hips in the pose, frame after frame.
    static void Knees(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        ReachMove[] moves = new ReachMove[BodyReach.LegMoves], plain = new ReachMove[BodyReach.LegMoves];
        float knee = 0, foot = 0, gave = 0, loose = 0, step = 0, share = 0, turned = 0;
        bool found = true, same = true;
        foreach (float size in new[] { .84f, 1, 1.16f })
            foreach (int sit in new[] { -12, 30, 68 })
            {
                var pose = new Pose(skeleton, rig, size, 1);
                float ground = MathF.Min(pose.Model[rig.Left.Toe].Position.Y, pose.Model[rig.Right.Toe].Position.Y);
                var down = BodyReach.Kneel(pose.Frame, new(ground, sit * Degree, .12f), moves);
                found &= down.Found;
                pose.Put(moves.AsSpan(0, down.MoveCount));
                var root = new MotionTransform(new(2, 1, -3), Quaternion.CreateFromAxisAngle(Vector3.UnitY, .7f), Vector3.One);
                ReachFrame Frame(Pose at) => new(rig, at.Model, root, size);
                var stood = Stood.Of(Frame(pose));

                Pose? last = null;
                for (int i = 0; i <= 120; i++)
                {
                    float t = i / 60f;
                    var by = new Vector3(.004f * MathF.Sin(9 * t), -.022f + .012f * MathF.Sin(6 * t), .018f * MathF.Cos(7 * t)) * size;
                    var shaken = pose.Copy();
                    shaken.Turn(rig.Body, Quaternion.CreateFromAxisAngle(Vector3.UnitX, 4 * Degree * MathF.Sin(5 * t)), by);
                    var hips = ReachMath.Transform(root, shaken.Model[rig.Body].Position);
                    Pose By(float share)
                    {
                        var result = BodyReach.KeepStance(Frame(shaken), hips, stood, share, moves);
                        found &= result.Found;
                        gave = MathF.Max(gave, result.Remaining.Length() - by.Length());
                        var made = shaken.Copy();
                        made.Put(moves.AsSpan(0, result.MoveCount));
                        return made;
                    }
                    var now = By(1);
                    now.Compare(pose, [rig.Left.Knee, rig.Right.Knee], ref knee, ref turned);
                    now.Compare(pose, [rig.Left.Ankle, rig.Right.Ankle], ref foot, ref turned);
                    if (last != null)
                        now.Compare(last, [rig.Body, rig.Left.Knee, rig.Right.Knee], ref step, ref turned);
                    last = now;
                    if (i % 30 != 0)
                        continue;
                    var before = By(0);
                    before.Compare(pose, [rig.Left.Knee, rig.Right.Knee], ref loose, ref turned);
                    for (int s = 1; s <= 50; s++)
                    {
                        var part = By(s / 50f);
                        part.Compare(pose, [rig.Left.Ankle, rig.Right.Ankle], ref foot, ref turned);
                        part.Compare(before, [rig.Body, rig.Left.Knee, rig.Right.Knee], ref share, ref turned);
                        before = part;
                    }
                }
                var there = ReachMath.Transform(root, pose.Model[rig.Body].Position);
                var free = BodyReach.KeepStance(Frame(pose), there, stood, 0, moves);
                same &= free.Found && BodyReach.KeepStance(Frame(pose), there, stood with { LeftKnee = new(5, 0, 0) }, 1, plain) == free && moves.AsSpan().SequenceEqual(plain) &&
                    !BodyReach.KeepStance(Frame(pose), there, default, 1, plain).Found;
            }
        check("stance: shaken on the knees, the knees and feet stay on their spots", found && knee < .0005f && foot < 1e-5f,
            $"knees {knee * 1000:F3} mm ({loose * 1000:F0} mm without), feet {foot * 1000:F3} mm");
        check("stance: the hips give little more than the shake, without a jump", gave < .02f && step < .004f && share < .002f,
            $"{gave * 1000:F1} mm past the shake, {step * 1000:F2} mm a frame, {share * 1000:F2} mm a fiftieth of the share");
        check("stance: knees out of reach stay free, and nothing stood on is refused", same, "");
    }

    // Somebody on their feet with nearly straight legs, the hips drawn back and up and let go again.
    static void Straightened(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        var moves = new ReachMove[BodyReach.LegMoves];
        float foot = 0, turned = 0, step = 0, gave = 0, straightest = 0, knee = 1;
        bool found = true;
        foreach (float lying in new[] { 0, -90, 90 })
            foreach (float size in new[] { .84f, 1, 1.16f })
                foreach (float bend in new[] { .02f, .06f, .12f, .3f })
                {
                    var laid = Quaternion.CreateFromAxisAngle(Vector3.UnitX, lying * Degree);
                    var pose = new Pose(skeleton, rig, size, 2);
                    foreach (var (leg, by) in new[] { (rig.Left, bend), (rig.Right, bend * 1.4f) })
                    {
                        pose.Turn(leg.Knee, TwoBone.Between(pose.Model[leg.Ankle].Position - pose.Model[leg.Knee].Position, pose.Model[leg.Knee].Position - pose.Model[leg.Thigh].Position));
                        pose.Turn(leg.Knee, Quaternion.CreateFromAxisAngle(Vector3.UnitX, 2 * by));
                    }
                    pose.Turn(rig.Body, laid);
                    var stood = Stood.Of(pose.Frame);
                    float was = MathF.Max(Out(pose, rig.Left), Out(pose, rig.Right));
                    Pose? last = null;
                    for (int i = 0; i <= 240; i++)
                    {
                        float wave = .5f - .5f * MathF.Cos(i / 60f * MathF.PI * 2);
                        var by = Vector3.Transform(new Vector3(0, .006f, -.023f) * (wave * size), laid);
                        var moved = pose.Copy();
                        // (forward and down instead: straight legs have to start bending)
                        if (i > 120)
                            by = -by;
                        moved.Turn(rig.Hips, Quaternion.CreateFromAxisAngle(Vector3.UnitX, 3.5f * Degree * wave), by);
                        var hips = moved.Model[rig.Body].Position;
                        var result = BodyReach.KeepStance(moved.Frame, hips, stood, 0, moves);
                        found &= result.Found;
                        moved.Put(moves.AsSpan(0, result.MoveCount));
                        moved.Compare(pose, [rig.Left.Ankle, rig.Right.Ankle], ref foot, ref turned);
                        gave = MathF.Max(gave, result.Remaining.Length() / size);
                        foreach (var leg in new[] { rig.Left, rig.Right })
                        {
                            var hip = moved.Model[leg.Thigh].Position;
                            var axis = Vector3.Normalize(moved.Model[leg.Ankle].Position - hip);
                            var bent = moved.Model[leg.Knee].Position - hip;
                            bent -= axis * Vector3.Dot(bent, axis);
                            if (bent.Length() > .02f * size)
                                knee = MathF.Min(knee, Vector3.Dot(Vector3.Normalize(bent), Vector3.Transform(Vector3.UnitZ, laid)));
                        }
                        straightest = MathF.Max(straightest, MathF.Max(Out(moved, rig.Left), Out(moved, rig.Right)) - MathF.Max(was, 1 - .001f / .82f));
                        if (last != null)
                            moved.Compare(last, [rig.Left.Knee, rig.Right.Knee], ref step, ref turned);
                        last = moved;
                    }
                }
        check("stance: hips drawn back over nearly straight legs keep the feet down", found && foot < 1e-5f && gave < .012f, $"{foot * 1000:F3} mm, the hips gave {gave * 1000:F1} mm");
        check("stance: ...and no knee locks or snaps", straightest < 1e-4f && step < .012f, $"{step * 1000:F1} mm a frame, {straightest:F5} straighter");
        check("stance: ...bending to the front, standing or lying", knee > .8f, $"{MathF.Acos(knee) / Degree:F0} degrees off it at most");

        // How far out the leg is, of its whole length.
        static float Out(Pose p, ReachRig.Leg leg) => Vector3.Distance(p.Model[leg.Thigh].Position, p.Model[leg.Ankle].Position) /
            (Vector3.Distance(p.Model[leg.Thigh].Position, p.Model[leg.Knee].Position) + Vector3.Distance(p.Model[leg.Knee].Position, p.Model[leg.Ankle].Position));
    }

    static void Legs(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        var moves = new ReachMove[BodyReach.MaxMoves];
        float pole = 0, level = 0, levelTurn = 0, planted = 0, under = 0, ends = 0, endsTurn = 0, jump = 0;
        bool found = true;
        foreach (float size in new[] { .84f, 1, 1.16f })
            foreach (int seed in new[] { 1, 2 })
            {
                var pose = new Pose(skeleton, rig, size, seed);
                var root = new MotionTransform(new(2, 1, -3), Quaternion.CreateFromAxisAngle(Vector3.UnitY, .7f), Vector3.One);
                FootTarget Foot(ReachRig.Leg leg) => new(ReachMath.Transform(root, pose.Model[leg.Ankle].Position), root.Rotation * pose.Model[leg.Ankle].Rotation,
                    Vector3.Transform(pose.Model[leg.Knee].Position - pose.Model[leg.Ankle].Position, root.Rotation));
                FootTarget left = Foot(rig.Left), right = Foot(rig.Right);
                ReachFrame Frame() => new(rig, pose.Model, root, size) { Left = left, Right = right };

                // The bend in the pose, less and less of it.
                foreach (float drop in new[] { 0, .03f, .09f, .12f, .3f })
                {
                    var ahead = BodyReach.KneesAhead(Frame(), drop);
                    foreach (var (leg, pin, was) in new[] { (rig.Left, ahead.Left!.Value, left), (rig.Right, ahead.Right!.Value, right) })
                    {
                        var hip = pose.Model[leg.Thigh].Position;
                        var axis = Vector3.Normalize(pose.Model[leg.Ankle].Position - hip);
                        var bend = pose.Model[leg.Knee].Position - hip;
                        bend = Vector3.Normalize(bend - axis * Vector3.Dot(bend, axis) + Vector3.UnitZ * (.012f * size));
                        var want = drop == 0 ? was.Pole : Vector3.Transform(Vector3.Lerp(bend, Vector3.UnitZ, MotionMath.SmoothStep(MathF.Min(drop / .12f, 1))), root.Rotation);
                        pole = MathF.Max(pole, Vector3.Distance(pin.Pole, want));
                    }
                }

                // The hips turned in the pose and turned back after, as against a roll given to the solver.
                var body = pose.Model[rig.Body].Position;
                var kept = new HipsLevel(Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .09f), new(rig.Back[0], default, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -.05f)),
                    new(rig.Back[1], default, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -.03f)), new(rig.Back[2], default, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -.01f)));
                foreach (float share in new[] { 1, .6f, .2f, 0 })
                {
                    var hips = ReachMath.Transform(root, body + new Vector3(.02f, -.2f * share, .03f) * size);
                    var roll = Quaternion.Slerp(Quaternion.Identity, kept.Hips, share);
                    var tipped = pose.Copy();
                    tipped.Turn(rig.Body, roll);
                    var result = BodyReach.PlaceHips(new ReachFrame(rig, tipped.Model, root, size) { Left = left, Right = right }, hips, moves);
                    found &= result.Found;
                    var old = pose.Copy();
                    moves[0] = moves[0] with { Rotation = roll };
                    old.Put(moves.AsSpan(0, result.MoveCount));
                    foreach (var turn in new[] { kept.Waist, kept.Back, kept.Chest })
                        old.Turn(turn.Bone, Quaternion.Slerp(Quaternion.Identity, turn.Rotation, share));
                    result = BodyReach.PlaceHips(Frame(), hips, kept, share, moves);
                    found &= result.Found;
                    var now = pose.Copy();
                    now.Put(moves.AsSpan(0, result.MoveCount));
                    now.Compare(old, [rig.Body, rig.Left.Knee, rig.Left.Ankle, rig.Right.Knee, rig.Right.Ankle, .. rig.Back], ref level, ref levelTurn);
                    planted = MathF.Max(planted, Vector3.Distance(ReachMath.Transform(root, now.Model[rig.Left.Ankle].Position), left.At));
                }

                // From a squat over to the same hips further down. Both ends are the placements themselves.
                Span<ReachMove> first = stackalloc ReachMove[BodyReach.MaxMoves], second = stackalloc ReachMove[BodyReach.MaxMoves];
                var frame = BodyReach.KneesAhead(Frame(), .3f);
                var from = BodyReach.PlaceHips(frame, ReachMath.Transform(root, body + new Vector3(.03f, -.1f, 0) * size), first);
                var to = BodyReach.Squat(frame, .3f * size, false, second);
                Pose? last = null;
                for (int i = 0; i <= 60; i++)
                {
                    var result = BodyReach.Between(frame, from, to, i / 60f, default, moves);
                    found &= result.Found;
                    var now = pose.Copy();
                    now.Put(moves.AsSpan(0, result.MoveCount));
                    planted = MathF.Max(planted, Vector3.Distance(ReachMath.Transform(root, now.Model[rig.Left.Ankle].Position), left.At));
                    if (i is 0 or 60)
                    {
                        var end = pose.Copy();
                        end.Put(i == 0 ? first[..from.MoveCount] : second[..to.MoveCount]);
                        now.Compare(end, [rig.Body, rig.Left.Knee, rig.Left.Ankle, rig.Right.Knee, rig.Right.Ankle], ref ends, ref endsTurn);
                    }
                    float turned = 0;
                    if (last != null)
                        now.Compare(last, [rig.Body, rig.Left.Knee, rig.Right.Knee], ref jump, ref turned);
                    last = now;
                }

                // From a foot standing on its toes behind to the live one. The toe never goes below the ground.
                var toe = Vector3.Transform(pose.Model[rig.Left.Toe].Position - pose.Model[rig.Left.Ankle].Position, Quaternion.Inverse(pose.Model[rig.Left.Ankle].Rotation));
                var shown = new FootTarget(left.At + new Vector3(0, .06f, -.3f) * size, Quaternion.CreateFromAxisAngle(Vector3.UnitX, 1.1f) * left.Turn, Vector3.UnitY * .4f);
                float ground = left.At.Y + Vector3.Transform(toe, left.Turn).Y;
                for (int i = 0; i <= 40; i++)
                {
                    float share = i / 40f;
                    var follow = BodyReach.Follow(Frame(), shown, default, share, ground);
                    var foot = follow.Left!.Value;
                    under = MathF.Max(under, ground - foot.At.Y - Vector3.Transform(toe, foot.Turn).Y);
                    var line = Vector3.Lerp(left.At, shown.At, share);
                    found &= follow.Right == right && MathF.Abs(foot.At.X - line.X) + MathF.Abs(foot.At.Z - line.Z) < 1e-5f && foot.At.Y >= line.Y - 1e-6f &&
                        Vector3.Distance(foot.Pole, Vector3.Lerp(left.Pole, shown.Pole, share)) < 1e-5f && (i > 0 || foot.At == left.At);
                }
            }
        check("stance: knees go over from their bend to straight ahead", pole < 1e-5f, $"{pole * 1000:F4} mm");
        check("stance: hips placed with some of their levelling left", found && level < 1e-4f && levelTurn < .05f * Degree, $"{level * 1000:F3} mm, {levelTurn / Degree:F3} degrees");
        check("stance: between two placements each end is that placement", found && ends < 1e-3f && endsTurn < .25f * Degree && jump < .02f, $"{ends * 1000:F3} mm, {endsTurn / Degree:F3} degrees, {jump * 1000:F1} mm at most in a step");
        check("stance: the feet stay planted", planted < .5e-3f, $"{planted * 1000:F3} mm");
        check("stance: feet eased to the live ones keep the toe off the ground", found && under < 1e-5f, $"{under * 1000:F3} mm");
    }

    static void Refused(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        var pose = new Pose(skeleton, rig, 1, 3);
        Span<ReachMove> moves = stackalloc ReachMove[5], plain = stackalloc ReachMove[5];
        Span<ReachMiss> miss = stackalloc ReachMiss[1];
        var goal = Goal(pose, new(.05f, 1.35f, .3f), Vector3.UnitZ);
        BodyReach.BendBack(pose.Frame, [goal], plain, miss);
        int n = BodyReach.BendBack(pose.Frame, [goal with { Weight = 1, Bow = 1 }], moves, miss);
        bool same = n == 5;
        for (int i = 0; i < 5; i++)
            same &= (moves[i].Rotation - plain[i].Rotation).Length() < 1e-6f;
        check("stance: all of the weight and the bow is the plain reach", same, "");
        n = BodyReach.BendBack(pose.Frame, [goal with { Weight = 0, Bow = 0 }], moves, miss, [new(0), new(0), new(0), new(0), new(0, Extra: .6f)]);
        bool still = n == 5;
        foreach (var move in moves)
            still &= Angle(move.Rotation) < 1e-4f;
        check("stance: no weight leaves the pose alone", still, "");
        float nan = float.NaN;
        var joints = new BackJoint[5];
        check("stance: invalid pitches leave every back joint alone",
            !BodyReach.ShapeBack(pose.Frame, [.1f, 0, nan, 0, 0], 1, joints) &&
            !BodyReach.ShapeBack(pose.Frame, [.1f, 0, 0, 0, float.PositiveInfinity], 1, joints) &&
            joints.All(joint => joint == default), "");
        check("stance: broken numbers and missing joints are refused",
            BodyReach.BendBack(pose.Frame, [goal with { Weight = nan }], moves, miss) == 0 && BodyReach.BendBack(pose.Frame, [goal with { Meet = 2 }], moves, miss) == 0 &&
            BodyReach.BendBack(pose.Frame, [goal with { Bow = -1 }], moves, miss) == 0 && BodyReach.BendBack(pose.Frame, [goal with { Tilt = new(nan) }], moves, miss) == 0 &&
            BodyReach.Pitch(pose.Frame, [nan], moves) == 0 && BodyReach.RestoreHead(pose.Frame, default, 1, 1, 1, moves) == 0 &&
            BodyReach.RestoreArms(pose.Frame, null, null, 1, moves) == 0 && !BodyReach.ShapeBack(pose.Frame, [1], 1, new BackJoint[5]) &&
            !BodyReach.Between(pose.Frame, default, default, .5f, default, new ReachMove[BodyReach.MaxMoves]).Found, "");
    }
}
