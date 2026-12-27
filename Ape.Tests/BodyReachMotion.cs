using Ape.Fixtures;
using Ape.Posing;
using System.Numerics;

// Run an idle on each race's own lengths, comparing each joint's step with its step in the unposed idle.
static class BodyReachMotion
{
    public static void Run(string cases, string recording, Action<string, bool, string> check)
    {
        using var idle = Fixture.Load(recording);
        var body = idle.Bodies.Single();
        if (cases == "level")
        {
            // Keep the actual hip spacing and live bone scales, even on a short recording.
            var skeleton = new PoseRig(idle.Header.Label, [.. body.Bones.Take(body.MainBones).Select(b => {
                var rest = b.Local!.Value;
                return new RigBone(b.Name, (short)b.Parent, new(rest.T, rest.R, rest.S));
            })]);
            int slot = body.SlotOf("in");
            var poses = new MotionTransform[body.Loaded][];
            for (int i = 0; i < poses.Length; i++)
            {
                var record = body.Record(i);
                var pose = poses[i] = new MotionTransform[body.MainBones];
                for (int j = 0; j < pose.Length; j++)
                {
                    var bone = record.Bone(slot, j);
                    pose[j] = new(bone.T, bone.R, bone.S);
                }
            }
            Level(skeleton, ReachRig.Prepare(skeleton), poses, check);
            return;
        }
        var bones = body.Bones.Take(body.MainBones).ToDictionary(b => b.Name, b => b.SkeletonIndex);
        var frames = Enumerable.Range(0, body.Loaded).Select(i => Local(body.Record(i))).ToArray();
        if (frames.Length < 100)
            throw new InvalidDataException("A running idle needs at least 100 frames.");

        var checks = new List<Sweep> {
            new("down 1 cm", Goal.Legs, drop: .01f), new("down 3 cm", Goal.Legs, drop: .03f),
            new("tiny drops from zero", Goal.Legs), new("tiptoe", Goal.Legs, drop: -.025f),
            new("kept kneel", Goal.Kneel, .002f),
            new("glide from standing onto both knees", Goal.Glide),
            new("glide from a squat onto both knees", Goal.Glide, drop: .2f),
            new("glide from standing to upright and back", Goal.Glide, sit: 0),
            new("glide from standing past upright and back", Goal.Glide, sit: -12 * MathF.PI / 180),
            new("glide from a squat just past upright and back", Goal.Glide, drop: .2f, sit: -.02f),
        };
        foreach (float step in new[] { 0, .003f })
        {
            checks.Add(new("head", Goal.Head, step));
            checks.Add(new("one hand", Goal.Hand, step));
            foreach (float height in new[] { -.5f, -.2f, .1f })
                foreach (float depth in new[] { .25f, .55f })
                    checks.Add(new($"both hands at {height} by {depth}", Goal.Both, step, height, depth));
        }
        foreach (var goal in new[] { Goal.Head, Goal.Hand, Goal.Both })
        {
            checks.Add(new($"{goal} glide standing", goal, height: 1.25f, destination: new ReachPosture()));
            checks.Add(new($"{goal} glide to squat", goal, height: .95f, destination: new(Drop: .28f)));
            checks.Add(new($"{goal} glide to tiptoe", goal, height: 1.72f, destination: new(Rise: .055f)));
            checks.Add(new($"{goal} glide to upright kneel", goal, height: .75f, destination: new(Sit: 0, KneeAhead: .12f)));
            checks.Add(new($"{goal} glide past upright", goal, height: .7f, depth: .6f,
                destination: new(Sit: -12 * MathF.PI / 180, KneeAhead: .12f)));
            checks.Add(new($"{goal} glide to deep kneel", goal, height: .4f, depth: .35f,
                destination: new(Sit: 68 * MathF.PI / 180, KneeAhead: .12f)));
            checks.Add(new($"{goal} change kneel to squat halfway and back at full reach", goal, height: .4f, depth: .35f,
                destination: new(Sit: 1.17f, KneeAhead: .12f), redirect: true));
        }
        checks.Add(new("change squat to kneel with both hands high and close", Goal.Both, height: 1.35f, depth: .05f,
            destination: new(Sit: 1.17f, KneeAhead: .12f), redirect: true));
        checks.Add(new("low head glide to upright kneel", Goal.Head, height: .2f, depth: .2f,
            destination: new(Sit: 0, KneeAhead: .12f)));
        var hands = new List<HandSweep>();
        foreach (float step in new[] { .0003f, .003f })
            foreach (var hand in new[] { ReachPoint.LeftHand, ReachPoint.RightHand })
            {
                hands.Add(new(hand, step, "standing", default));
                hands.Add(new(hand, step, "squatting", new(Drop: .24f)));
                hands.Add(new(hand, step, "kneeling", new(Sit: 0, KneeAhead: .12f)));
            }
        for (int race = 101; race <= 1801; race += 100)
        {
            var input = ReaderCases.Load(Path.Combine(cases, $"vanilla_c{race:0000}.json")).Skeletons[0];
            var skeleton = new PoseRig($"c{race:0000}", [.. input.Reference.Select((r, i) =>
                new RigBone(input.Bones[i], (short)input.Parents[i], new(r.At, r.Turn, r.Scale)))]);
            var rig = ReachRig.Prepare(skeleton);
            int[] map = [.. input.Bones.Select(name => bones.GetValueOrDefault(name, -1))];
            float unit = rig.Rest[rig.Body].Position.Y;
            var source = body.Bones[map[rig.Body]].Local!.Value;
            var poses = new MotionTransform[frames.Length][];
            for (int f = 0; f < frames.Length; f++)
            {
                var pose = poses[f] = new MotionTransform[map.Length];
                for (int i = 0; i < map.Length; i++)
                {
                    var bone = skeleton.Bones[i];
                    var local = bone.Reference;
                    if (map[i] >= 0 && body.Bones[map[i]].Local is { } rest)
                    {
                        var recorded = frames[f][map[i]];
                        local = local with { Rotation = local.Rotation * Quaternion.Inverse(rest.R) * recorded.Rotation };
                        if (i == rig.Body)
                            local = local with { Position = local.Position + (recorded.Position - source.T) * (unit / source.T.Y) };
                    }
                    pose[i] = bone.Parent < 0 ? local : ReachMath.Compose(pose[bone.Parent], local);
                }
            }
            LowSteps(skeleton, rig, poses, unit, check);
            // Staggering the feet makes one knee point out at touchdown before the thigh comes upright.
            var random = new Random(race + poses.Length);
            foreach (var sweep in checks)
            {
                sweep.Run(skeleton, rig, poses, unit);
                if (sweep.ThroughUpright)
                {
                    sweep.Run(skeleton, rig, poses, unit, random.Next(poses.Length), .04f * unit);
                    sweep.Run(skeleton, rig, poses, unit, random.Next(poses.Length), .08f * unit);
                }
            }
            foreach (var sweep in hands)
            {
                sweep.Run(skeleton, rig, poses, unit, new Random(race + poses.Length));
                sweep.Run(skeleton, rig, poses, unit);
            }
        }
        foreach (var sweep in checks)
            sweep.Report(check);
        foreach (var sweep in hands)
            sweep.Report(check);
    }

    public static void Level(PoseRig skeleton, ReachRig rig, MotionTransform[][] poses, Action<string, bool, string> check)
    {
        float unit = rig.Rest[rig.Body].Position.Y;
        BodyReachTests.LevelKnees(skeleton, rig, poses, unit, check);
        foreach (var sweep in new Sweep[] {
            new("kneel with level hips and rise", Goal.Transfer, level: true),
            new("level hips on both knees", Goal.Kneel, .002f, level: true),
            new("transfer to level hips and back", Goal.Glide, sit: 0, level: true),
            new("level hips past upright and back", Goal.Glide, sit: -12 * MathF.PI / 180, level: true),
            new("glide with level hips and release", Goal.Head, height: .75f, level: true,
                destination: new(Sit: 0, KneeAhead: .12f, KneeWidth: .185f, LevelHips: 1)),
        })
        {
            sweep.Run(skeleton, rig, poses, unit);
            sweep.Report(check);
        }
    }

    // In a fixed upright kneel the target can pass directly under a pivot. Track the head itself,
    // including when the goal is a marker off the bone or the shoulders are doing the reaching.
    public static void LowSteps(PoseRig skeleton, ReachRig rig, MotionTransform[][] poses, float unit,
        Action<string, bool, string> check)
    {
        ReadOnlySpan<(float Height, float Depth, Vector3 Direction)> tracks = [
            (.2f, .2f, Vector3.UnitX), (.2f, .2f, Vector3.UnitY), (.2f, .2f, Vector3.UnitZ),
            (.2f, .12f, Vector3.UnitZ), (.4f, .12f, Vector3.UnitZ), (.55f, .12f, Vector3.UnitZ),
            (.4f, .28f, Vector3.UnitZ), (.55f, .28f, Vector3.UnitZ),
            (.2f, .12f, Vector3.UnitY), (.4f, .12f, Vector3.UnitY), (.55f, .12f, Vector3.UnitY),
            (.4f, .2f, Vector3.UnitY), (.55f, .2f, Vector3.UnitY),
            // Just above the waist the target and the head can lie opposite each other about the middle joint.
            (.6f, .12f, Vector3.UnitY), (.6f, .2f, Vector3.UnitY), (.6f, .28f, Vector3.UnitY),
            (.6f, .16f, Vector3.UnitX),
        ];
        var kneel = new ReachPosture(Sit: 0, KneeAhead: .12f);
        var side = .12f * unit * Vector3.UnitX;
        var marker = Vector3.Transform(new Vector3(0, -.034f, .09f) * unit, Quaternion.Conjugate(rig.Rest[rig.Back[4]].Rotation));
        foreach (var kind in new[] { Goal.Head, Goal.HeadFacing, Goal.Marker, Goal.Facing, Goal.Both })
            foreach (float step in new[] { .002f, .003f })
            {
                float worst = 0;
                string where = "";
                foreach (var (height, depth, direction) in tracks)
                {
                    var centre = new Vector3(0, height, depth) * unit;
                    Track(centre, direction, true);
                    Track(centre, direction, false);
                }
                check($"body: {skeleton.Name} low {kind} steps on both knees, {1000 * step} mm per frame",
                    worst <= 10 * step, $"{1000 * worst:F2} mm {where}");

                void Track(Vector3 centre, Vector3 direction, bool rest)
                {
                    Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
                    Span<ReachMiss> misses = stackalloc ReachMiss[2];
                    Span<ReachGoal> goals = stackalloc ReachGoal[kind == Goal.Both ? 2 : 1];
                    var state = default(ReachState);
                    var last = Vector3.Zero;
                    int count = (int)(.11f * unit / step);
                    for (int i = 0; i <= 2 * count; i++)
                    {
                        int end = poses.Length - 1;
                        int at = end == 0 ? 0 : end - Math.Abs(end - i % (2 * end));
                        var frame = new ReachFrame(rig, rest ? rig.Rest : poses[at], MotionTransform.Identity, unit);
                        var target = centre + direction * ((i - count) * step);
                        if (kind == Goal.Both)
                        {
                            goals[0] = new(ReachPoint.LeftHand, target + side, Radius: .5f * unit);
                            goals[1] = new(ReachPoint.RightHand, target - side, Radius: .5f * unit);
                        }
                        else
                            goals[0] = new(ReachPoint.HeadPoint, target, kind is Goal.Head or Goal.HeadFacing ? default : marker,
                                kind is Goal.Facing or Goal.HeadFacing ? Vector3.UnitZ : default);
                        var result = BodyReach.SolvePosture(frame, goals, new(0), kneel, moves, misses, state);
                        if (!result.Found)
                            throw new InvalidDataException($"{skeleton.Name}, {kind}, {target}: no pose");
                        state = result.Next;
                        var turn = moves[0].Rotation;
                        var head = result.Hips;
                        int parent = rig.Body;
                        for (int j = 0; j < rig.Back.Length; j++)
                        {
                            int bone = rig.Back[j];
                            head += Vector3.Transform(frame.Model[bone].Position - frame.Model[parent].Position, turn);
                            turn = moves[BodyReach.LegMoves + j].Rotation * turn;
                            parent = bone;
                        }
                        float distance = Vector3.Distance(last, head);
                        if (!float.IsFinite(distance))
                            throw new InvalidDataException($"{skeleton.Name}, {kind}, {target}: nonfinite head step");
                        if (i > 0 && distance > worst)
                        {
                            worst = distance;
                            where = $"at {target} along {direction}, rest {rest}, frame {at}";
                        }
                        last = head;
                    }
                }
            }
    }

    static MotionTransform[] Local(FixtureRecord frame)
    {
        if (!frame.Has("in"))
            throw new InvalidDataException($"Frame {frame.Index} has no starting pose.");
        int slot = frame.Body.SlotOf("in");
        MotionTransform Read(int i)
        {
            var t = frame.Bone(slot, i);
            return new(t.T, t.R, t.S);
        }
        return [.. frame.Body.Bones.Take(frame.Body.MainBones).Select((b, i) =>
            b.Parent < 0 ? Read(i) : ReachMath.Relative(Read(b.Parent), Read(i)))];
    }

    sealed class HandSweep(ReachPoint hand, float step, string stance, ReachPosture posture)
    {
        float worst;
        string where = "";

        public void Run(PoseRig skeleton, ReachRig rig, MotionTransform[][] poses, float unit, Random? random = null)
        {
            Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
            Span<ReachMiss> misses = stackalloc ReachMiss[1];
            Span<Vector3> last = stackalloc Vector3[BodyReach.BackMoves];
            var state = default(ReachState);
            // One long sweep from low and near, crossing the body towards the reaching hand.
            float side = hand == ReachPoint.LeftHand ? 1 : -1;
            var at = new Vector3(-.12f * side, .2f, .01f) * unit;
            var travel = Vector3.Normalize(new Vector3(.35f * side, 1, .48f)) * step;
            for (int i = 0; i < poses.Length; i++)
            {
                // Short tracks in all three directions. Spend half of them close in and below the hips.
                bool start = i == 0 || random != null && i % 4 == 0;
                if (start && random != null)
                {
                    bool low = i % 8 == 0;
                    at = new Vector3((random.NextSingle() - .5f) * (low ? .6f : 1.5f),
                        random.NextSingle() * (low ? .9f : 2), random.NextSingle() * (low ? .2f : 1.1f)) * unit;
                    travel = ((i / 4 % 3) switch { 0 => Vector3.UnitZ, 1 => Vector3.UnitY, _ => Vector3.UnitX }) * step;
                    state = default;
                }
                else if (!start)
                    at += travel;
                var frame = new ReachFrame(rig, poses[i], MotionTransform.Identity, unit);
                var goal = new ReachGoal(hand, at, Radius: .52f * unit);
                var result = BodyReach.SolvePosture(frame, [goal], new(0), posture, moves, misses, state);
                if (!result.Found)
                    throw new InvalidDataException($"{skeleton.Name} {hand} {stance}, frame {i}: no pose");
                state = result.Next;
                var turn = moves[0].Rotation;
                var joint = result.Hips;
                int parent = rig.Body;
                for (int j = 0; j < rig.Back.Length; j++)
                {
                    int bone = rig.Back[j];
                    joint += Vector3.Transform(poses[i][bone].Position - poses[i][parent].Position, turn);
                    if (!start)
                    {
                        float idle = Vector3.Distance(poses[i - 1][bone].Position, poses[i][bone].Position);
                        float extra = Vector3.Distance(last[j], joint) - idle;
                        if (!float.IsFinite(extra))
                            throw new InvalidDataException($"{skeleton.Name} {hand} {stance}, frame {i}: nonfinite step");
                        if (extra > worst)
                        {
                            worst = extra;
                            where = $"{skeleton.Name} {skeleton.Bones[bone].Name} frame {i}, {at}";
                        }
                    }
                    last[j] = joint;
                    turn = moves[BodyReach.LegMoves + j].Rotation * turn;
                    parent = bone;
                }
            }
        }

        public void Report(Action<string, bool, string> check) =>
            check($"body: {hand} {stance}, {1000 * step} mm per frame", worst <= 5 * step + .002f,
                $"idle plus {1000 * worst:F2} mm, {where}");
    }

    enum Goal { Legs, Kneel, Transfer, Glide, Head, HeadFacing, Marker, Facing, Hand, Both }

    sealed class Sweep(string name, Goal goal, float step = 0, float height = 0, float depth = .5f, float drop = 0,
        float sit = .72f, ReachPosture? destination = null, bool redirect = false, bool level = false)
    {
        readonly float allowance = level ? 40 : goal == Goal.Legs ? 2 : goal == Goal.Glide || destination != null ? 20 : 10;
        float worst;
        string where = "";

        public bool ThroughUpright => goal == Goal.Glide && sit <= 0 || goal == Goal.Head && destination?.Sit <= 0;

        public void Run(PoseRig skeleton, ReachRig rig, MotionTransform[][] poses, float unit, int first = 0, float stagger = 0)
        {
            int[] watch = [rig.Body, rig.Hips, .. rig.Back, rig.LeftShoulder, rig.RightShoulder,
                rig.Left.Thigh, rig.Left.Knee, rig.Left.Calf, rig.Left.Ankle, rig.Left.Toe,
                rig.Right.Thigh, rig.Right.Knee, rig.Right.Calf, rig.Right.Ankle, rig.Right.Toe];
            if (level)
            {
                var index = MotionMath.Index(skeleton);
                watch = [.. watch, index["j_ude_b_l"], index["j_ude_b_r"], index[PinChains.HandL], index[PinChains.HandR]];
            }
            var last = new Vector3[watch.Length];
            var way = new Vector3[watch.Length];
            Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
            Span<ReachMiss> misses = stackalloc ReachMiss[2];
            Span<ReachGoal> goals = stackalloc ReachGoal[2];
            var state = default(ReachState);
            var shown = default(ReachGlide);
            var bounds = level ? new ReachBounds(0, KneeWidth: .185f, LevelHips: 1) : new ReachBounds(0);
            var middle = rig.Rest[rig.Body].Position;
            int previous = 0;
            bool transferring = goal is Goal.Glide or Goal.Transfer;
            int ticks = redirect ? 1001 : destination != null ? 601 : transferring ? Math.Max(401, poses.Length) : poses.Length;
            for (int tick = 0; tick < ticks; tick++)
            {
                // Play short recordings back and forth so the idle never skips at a loop boundary.
                int end = poses.Length - 1;
                int i = end - Math.Abs(end - (first + tick) % (2 * end));
                var frame = new ReachFrame(rig, poses[i], MotionTransform.Identity, unit);
                if (stagger != 0)
                {
                    var foot = poses[i][rig.Left.Ankle];
                    frame = frame with { Left = new FootTarget(foot.Position - stagger * Vector3.UnitZ, foot.Rotation) };
                }
                float transfer = MathF.Max(0, 1 - Math.Abs(200 - tick) / 200f);
                var active = destination;
                int count;
                if (destination is { } stance)
                {
                    bool release;
                    if (redirect)
                    {
                        // Ask for the next posture as soon as the choice changes, including at full reach.
                        var squat = new ReachPosture(Drop: .28f);
                        if (tick is > 100 and <= 400)
                            stance = squat;
                        if (tick is > 200 and <= 600)
                            active = squat;
                        transfer = tick <= 200 ? (100 - Math.Abs(100 - tick)) / 200f :
                            (200 - Math.Abs(200 - (tick - 200) % 400)) / 200f;
                        release = tick > 800;
                    }
                    else
                    {
                        // Finish and release, then lose the goal halfway through the next glide.
                        if (tick > 400)
                            transfer = (100 - Math.Abs(500 - tick)) / 200f;
                        release = tick is > 200 and <= 400 or > 500;
                    }
                    var target = new Vector3(0, height, depth) * unit;
                    var side = .12f * unit * Vector3.UnitX;
                    goals[0] = goal == Goal.Head ? new(ReachPoint.HeadPoint, target) :
                        new(ReachPoint.LeftHand, target + side, Radius: .48f * unit);
                    goals[1] = new(ReachPoint.RightHand, target - side, Radius: .52f * unit);
                    int wanted = release ? 0 : goal == Goal.Both ? 2 : 1;
                    var result = BodyReach.Glide(frame, goals[..wanted], new(0, Rise: .055f), stance,
                        tick == 0 ? 0 : .005f, moves, misses, ref shown);
                    if (shown.Posture != active || MathF.Abs(shown.Progress - transfer) > 1e-5f)
                        throw new InvalidDataException($"{skeleton.Name}, {name}, frame {tick}: wrong glide");
                    count = result.MoveCount;
                }
                else if (goal == Goal.Legs)
                {
                    float t = i / (poses.Length - 1f);
                    var result = drop < 0 ? BodyReach.Tiptoe(frame, -drop, moves, state) :
                        BodyReach.Squat(frame, drop == 0 ? .03f * t * t : drop, false, moves, state);
                    state = result.Next;
                    count = result.MoveCount;
                }
                else if (goal == Goal.Transfer)
                {
                    var target = new KneelTarget(0, 0, .12f, Transfer: transfer, KneeWidth: .185f, LevelHips: 1);
                    var result = BodyReach.Kneel(frame, target, moves, state);
                    state = result.Next;
                    count = result.MoveCount;
                }
                else if (goal == Goal.Kneel)
                {
                    var target = new Vector3(0, .52f, .1f) * unit - (i % 2 * step) * Vector3.UnitZ;
                    goals[0] = new(ReachPoint.HeadPoint, target);
                    var result = BodyReach.Solve(frame, goals[..1], bounds, moves, misses, state);
                    if (result.Next.Posture?.Sit == null || i > 0 && result.Next.Posture != state.Posture)
                        throw new InvalidDataException($"{skeleton.Name}, frame {i}: lost kneel {state.Posture} to {result.Next.Posture}");
                    state = result.Next;
                    count = result.MoveCount;
                }
                else if (goal == Goal.Glide)
                {
                    var target = sit <= 0 ? new Vector3(0, .7f, .6f) : new Vector3(0, .4f, .35f);
                    goals[0] = new(ReachPoint.HeadPoint, target * unit);
                    var kneel = new ReachPosture(Drop: drop, Sit: sit, KneeAhead: .12f);
                    var result = BodyReach.SolvePosture(frame, goals[..1], bounds, kneel, moves, misses, state, transfer: transfer);
                    state = result.Next;
                    count = result.MoveCount;
                }
                else
                {
                    float x = (Math.Abs(i % 120 - 60) - 30) * step;
                    var at = middle + new Vector3(x, height * unit, depth * unit);
                    goals[0] = goal == Goal.Head ? new(ReachPoint.HeadPoint, at + .3f * unit * Vector3.UnitY) :
                        new(ReachPoint.LeftHand, at + .1f * unit * Vector3.UnitX, Radius: .55f * unit);
                    goals[1] = new(ReachPoint.RightHand, at - .1f * unit * Vector3.UnitX, Radius: .55f * unit);
                    count = BodyReach.BendBack(frame, goals[..(goal == Goal.Both ? 2 : 1)], moves, misses);
                }
                if (count == 0)
                    throw new InvalidDataException($"{skeleton.Name}, {name}, frame {tick}: no pose");

                for (int j = 0; j < watch.Length; j++)
                    way[j] = poses[i][watch[j]].Position;
                foreach (var move in moves[..count])
                {
                    var pivot = way[Array.IndexOf(watch, move.Bone)];
                    for (int j = 0; j < watch.Length; j++)
                        if (watch[j] == move.Bone || PinChains.IsBelow(skeleton, watch[j], move.Bone))
                            way[j] = pivot + move.Translation + Vector3.Transform(way[j] - pivot, move.Rotation);
                }
                for (int j = 0; j < watch.Length; j++)
                {
                    int bone = watch[j];
                    if (destination != null && stagger == 0 && transfer == 0 && Vector3.Distance(way[j], poses[i][bone].Position) > 1e-5f)
                        throw new InvalidDataException($"{skeleton.Name}, {name}, frame {tick}: did not return to the idle");
                    if (transferring || destination != null)
                    {
                        bool kneel = transferring || active?.Sit != null;
                        bool toe = bone == rig.Left.Toe || bone == rig.Right.Toe;
                        bool ankle = bone == rig.Left.Ankle || bone == rig.Right.Ankle;
                        var pin = poses[i][bone].Position;
                        if (bone == rig.Left.Ankle || bone == rig.Left.Toe)
                            pin.Z -= stagger;
                        if ((!kneel || transfer <= .5f) && (toe || ankle && active is not { Rise: > 0 }) &&
                            Vector3.Distance(way[j], pin) > 1e-5f)
                            throw new InvalidDataException($"{skeleton.Name}, {name}, frame {tick}: foot slipped");
                        if (kneel && transfer >= .5f && (bone == rig.Left.Knee || bone == rig.Right.Knee) &&
                            MathF.Abs(way[j].Y - .055f * unit) > 1e-5f)
                            throw new InvalidDataException($"{skeleton.Name}, {name}, frame {tick}: knee off the floor");
                    }
                    if (tick > 0)
                    {
                        float idle = Vector3.Distance(poses[previous][bone].Position, poses[i][bone].Position);
                        float extra = 1000 * (Vector3.Distance(last[j], way[j]) - idle);
                        if (!float.IsFinite(extra))
                            throw new InvalidDataException($"{skeleton.Name}, {name}, frame {tick}: nonfinite joint step");
                        if (extra > worst)
                        {
                            worst = extra;
                            where = $"{skeleton.Name} {skeleton.Bones[bone].Name} frame {tick} from idle {first}, stagger {stagger}";
                        }
                    }
                    last[j] = way[j];
                }
                previous = i;
            }
        }

        public void Report(Action<string, bool, string> check) =>
            check($"body: {name}, {1000 * step} mm per frame", worst <= allowance,
                $"idle plus {worst:F2} mm (limit {allowance}), {where}");
    }
}
