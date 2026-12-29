using Ape.Posing;
using System.Numerics;
using System.Runtime.InteropServices;

static partial class BodyReachTests
{
    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check("body: " + name, ok, detail);

        var (idle, local, places) = PosingTests.Read.Value;
        var rig = ReachRig.Prepare(idle.Rig);
        Check("both legs on the recorded rig", rig.MissingBone == null && rig.CanTiptoe &&
            rig.Left.Calf == idle.At("j_asi_c_l") && rig.Right.Ankle == idle.At("j_asi_d_r"));

        var model = new MotionTransform[local.Length];
        float worst = 0;
        for (int i = 0; i < model.Length; i++)
        {
            int parent = idle.Rig.Bones[i].Parent;
            model[i] = parent < 0 ? local[i] : ReachMath.Compose(model[parent], local[i]);
            worst = MathF.Max(worst, Vector3.Distance(model[i].Position, places[i]));
        }
        Check("recorded locals give the places seen in game", worst < 1e-4f, $"{worst * 1000:F3} mm");

        var quarter = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2);
        var parentBone = new MotionTransform(new(1, 2, 3), quarter, new(2, 3, .5f));
        var child = new MotionTransform(new(1, 2, -4), Quaternion.CreateFromAxisAngle(Vector3.UnitX, .7f), new(.5f, 2, 4));
        var made = ReachMath.Compose(parentBone, child);
        Check("a parent stretches the offset along its own axes before turning it",
            Near(made.Position, new(-5, 4, 1)) && made.Scale == new Vector3(1, 6, 2) &&
            Near(Vector3.Transform(Vector3.UnitX, made.Rotation), Vector3.UnitY));
        var back = ReachMath.Relative(parentBone, made);
        Check("the child gets its own offset, turn and scale back", Near(back.Position, child.Position) &&
            (MotionMath.Align(back.Rotation, child.Rotation) - child.Rotation).Length() < 1e-5f && Near(back.Scale, child.Scale));
        Check("editor offsets still ignore parent scale", Near(MotionMath.Compose(parentBone, child).Position, new(-1, 3, -1)));

        var root = new MotionTransform(new(10, -2, 4), quarter, new(.5f, 2, 3));
        var frame = new ReachFrame(rig, model, root, unit: 1.4f);
        var other = new ReachFrame(rig, model, MotionTransform.Identity);
        Vector3 world = new(2, -4.5f, 7);
        Check("two roots on the same pose, independent of body size", frame.Valid && other.Valid &&
            Near(frame.ToWorld(made.Position), world) && Near(frame.ToModel(world), made.Position) &&
            Near(other.ToWorld(made.Position), made.Position));
        Vector3 normal = Vector3.Normalize(new Vector3(1, 1, 0));
        Check("a floor normal stays perpendicular under uneven scale",
            Near(frame.NormalToWorld(normal), Vector3.Normalize(new Vector3(-1, 4, 0))));

        Check("the recorded pose has a head and both shoulders", frame.ValidFor(ReachPoint.HeadPoint) &&
            frame.ValidFor(ReachPoint.LeftHand) && frame.ValidFor(ReachPoint.RightHand));
        var lost = new ReachFrame(Without("j_kao"), model, root);
        Check("a missing head leaves both shoulders", !lost.ValidFor(ReachPoint.HeadPoint) &&
            lost.ValidFor(ReachPoint.LeftHand) && lost.ValidFor(ReachPoint.RightHand));
        var one = new ReachFrame(Without("j_ude_a_l"), model, root);
        Check("each hand needs its own shoulder", !one.ValidFor(ReachPoint.LeftHand) && one.ValidFor(ReachPoint.RightHand));
        var broken = new ReachFrame(Without("j_sebo_b"), model, root);
        Check("a break in the back leaves only the hips", broken.ValidFor(ReachPoint.Hips) &&
            !broken.ValidFor(ReachPoint.HeadPoint) && !broken.ValidFor(ReachPoint.LeftHand) && !broken.ValidFor(ReachPoint.RightHand));

        ReachRig Without(string name) => ReachRig.Prepare(new("incomplete", idle.Rig.Bones.SetItem(idle.At(name),
            idle.Rig.Bones[idle.At(name)] with { Name = "other" })));

        // A short rig has just one joint for the knee. Its two thighs have different scales.
        var shortRig = ShortRig();
        var shortLegs = ReachRig.Prepare(shortRig);
        var rest = shortLegs.Rest;
        Check("the short chains keep their separate lengths", shortLegs.MissingBone == null && shortLegs.Left.Calf == -1 &&
            Near(rest[shortLegs.Left.Knee].Position, new(.1f, .4f, 0)) &&
            Near(rest[shortLegs.Right.Knee].Position, new(-.1f, .8f, 0)));
        var live = rest.ToArray();
        live[shortLegs.Left.Knee] = live[shortLegs.Left.Knee] with { Position = new(.1f, .5f, 0) };
        var body = new ReachFrame(shortLegs, live, MotionTransform.Identity);
        Check("live model positions are already scaled", body.Valid && Near(body.Model[shortLegs.Left.Knee].Position, new(.1f, .5f, 0)));

        var noKnee = ReachRig.Prepare(ShortRig(missing: "j_asi_b_r"));
        Check("one missing knee rules out moving either leg", noKnee.MissingBone == "j_asi_b_r" &&
            !new ReachFrame(noKnee, live, MotionTransform.Identity).Valid);
        var crossed = ReachRig.Prepare(ShortRig(crossed: true));
        Check("the right names on the wrong leg are no chain", crossed.MissingBone == "j_asi_d_r");
        var noToe = ReachRig.Prepare(ShortRig(missing: "j_asi_e_l"));
        Check("a missing toe rules out tiptoe alone", !noToe.CanTiptoe && new ReachFrame(noToe, live, MotionTransform.Identity).Valid);
        Check("a partial pose is refused", !new ReachFrame(rig, model.AsSpan(0, rig.Right.Ankle), root).Valid);

        var thigh = shortRig.Bones[shortLegs.Left.Thigh];
        var flat = shortRig.Bones.SetItem(shortLegs.Left.Thigh, thigh with { Reference = thigh.Reference with { Scale = new(0, 1, 1) } });
        Check("a singular rest leg is refused", ReachRig.Prepare(new("flat", flat)).MissingBone == thigh.Name);
        Check("a singular root or bad size is refused",
            !new ReachFrame(rig, model, root with { Scale = new(1, 0, 1) }).Valid &&
            !new ReachFrame(rig, model, root with { Rotation = default }).Valid &&
            !new ReachFrame(rig, model, root, float.NaN).Valid);
        var knee = live[shortLegs.Right.Knee];
        live[shortLegs.Right.Knee] = knee with { Scale = new(0, 1, 1) };
        Check("a singular leg is refused", !body.Valid);
        live[shortLegs.Right.Knee] = knee with { Position = new(float.NaN, 0, 0) };
        Check("a nonfinite leg is refused", !body.Valid);
        live[shortLegs.Right.Knee] = knee;

        long start = GC.GetAllocatedBytesForCurrentThread();
        bool ok = true;
        for (int i = 0; i < 100; i++)
        {
            var read = new ReachFrame(shortLegs, live, root);
            ok &= read.Valid && Near(read.ToModel(read.ToWorld(live[shortLegs.Right.Knee].Position)), knee.Position);
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
        Check("reading a prepared body allocates nothing", ok && bytes == 0, $"{bytes} B");

        Squats(Check);
        Feet(Check, idle, rig, root);
        Extension(Check, shortRig, shortLegs);
        Tiptoes(Check, idle, rig);
        Transfer(Check);
        Upright(Check);
        Staggered(Check, idle.Rig, rig, model);
        LevelHips(check, idle.Rig, rig, idle.Pose);
        Back(Check);
        BackOnRig(Check, idle, rig, lost, one);
        HandSteps(Check, idle, rig);
        BodyReachMotion.LowSteps(idle.Rig, rig, [idle.Pose.ToArray()], rig.Rest[rig.Body].Position.Y, check);
        Pitch(Check);
        Choices(Check);
        Grid(Check, idle, rig);
        InvalidResults(Check);
    }

    static void InvalidResults(Action<string, bool, string> check)
    {
        var skeleton = ShortRig(missing: "j_asi_e_l");
        var pelvis = skeleton.Bones[1];
        var rig = ReachRig.Prepare(new("turned pelvis", skeleton.Bones.SetItem(1,
            pelvis with { Reference = pelvis.Reference with { Rotation = new(.5f, .5f, .5f, .5f) } })));
        var live = rig.Rest.ToArray();
        var frame = new ReachFrame(rig, live, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        ReachGoal goal = new(ReachPoint.Hips, live[rig.Body].Position);
        ReachBounds standing = new(0, Drop: 0, Sit: null);
        var good = BodyReach.Solve(frame, [goal], standing, moves, misses);
        moves.Fill(new(-1, Vector3.One, Quaternion.Identity));
        misses.Fill(new(Vector3.One, Vector3.One));
        var saved = moves.ToArray();
        var old = misses.ToArray();

        // Without a toe the pole comes from the pelvis turn. Its square underflows after taking out rest.
        live[rig.Hips] = live[rig.Hips] with { Rotation = new(3e-23f, 0, 0, 0) };
        var bad = BodyReach.Solve(frame, [goal], standing, moves, misses);
        check("a nonfinite knee direction leaves the current pose and state alone",
            good.Found && bad == default && moves.SequenceEqual(saved) && misses.SequenceEqual(old), $"{bad.Next.LeftPole}");

        // A zero turn would become NaN when the caller normalizes the ankle on replay.
        live[rig.Hips] = rig.Rest[rig.Hips];
        var pinned = frame with { Right = new FootTarget(live[rig.Right.Ankle].Position, new(1e30f, 0, 0, 0)) };
        var foot = BodyReach.Squat(pinned, 0, false, moves);
        check("an overflowing foot turn writes neither leg", foot == default && moves.SequenceEqual(saved), $"{moves[6].Rotation}");

        var large = new ReachFrame(rig, live, MotionTransform.Identity with { Scale = new(1e16f) });
        var far = goal with { Target = new(1e22f, 0, 0) };
        var miss = BodyReach.SolvePosture(large, [far], standing, default, moves, misses);
        check("a hip miss must have a finite length in world space too",
            miss == default && moves.SequenceEqual(saved) && misses.SequenceEqual(old), $"{miss.Remaining.Length()}");
    }

    static bool Near(Vector3 a, Vector3 b) => Vector3.Distance(a, b) < 1e-5f;

    // Apply just what the caller gets, turning each whole branch about its new pivot.
    static MotionTransform[] Apply(PoseRig skeleton, ReadOnlySpan<MotionTransform> start, ReadOnlySpan<ReachMove> moves)
    {
        var pose = start.ToArray();
        foreach (var move in moves)
        {
            var pivot = pose[move.Bone].Position;
            for (int i = move.Bone; i < pose.Length; i++)
                if (i == move.Bone || PinChains.IsBelow(skeleton, i, move.Bone))
                    pose[i] = pose[i] with {
                        Position = pivot + move.Translation + Vector3.Transform(pose[i].Position - pivot, move.Rotation),
                        Rotation = Quaternion.Normalize(move.Rotation * pose[i].Rotation),
                    };
        }
        return pose;
    }

    static bool SameTurn(Quaternion a, Quaternion b) => (MotionMath.Align(a, b) - b).Length() < 1e-5f;

    static bool Planted(ReachRig.Leg leg, ReadOnlySpan<MotionTransform> start, MotionTransform[] pose) =>
        Near(start[leg.Ankle].Position, pose[leg.Ankle].Position) && SameTurn(start[leg.Ankle].Rotation, pose[leg.Ankle].Rotation) &&
        (leg.Toe < 0 || Near(start[leg.Toe].Position, pose[leg.Toe].Position));

    static void Squats(Action<string, bool, string> check)
    {
        // Side views in metres, forward and up, rounded to the nearest millimetre.
        var moves = new ReachMove[BodyReach.LegMoves];
        foreach (var (height, halfWidth, drop, straight, back, ahead, high) in new[] {
            (.95f, .085f, 0f, false, 0f, .015f, .470f), (.95f, .085f, .28f, false, .084f, .254f, .361f),
            (.95f, .085f, .30f, true, .046f, .284f, .330f), (.95f, .085f, .55f, true, .131f, .284f, .330f),
            (1.04f, .09f, 0f, false, 0f, .015f, .515f), (1.04f, .09f, .28f, false, .084f, .275f, .403f),
            (1.04f, .09f, .30f, true, .020f, .318f, .358f), (1.04f, .09f, .55f, true, .139f, .318f, .358f),
            (.84f, .08f, 0f, false, 0f, .015f, .416f), (.84f, .08f, .28f, false, .084f, .227f, .312f),
            (.84f, .08f, .30f, true, .071f, .242f, .295f), (.84f, .08f, .55f, true, .109f, .242f, .295f),
        })
        {
            var skeleton = ShortRig();
            var rig = ReachRig.Prepare(skeleton);
            var model = rig.Rest.ToArray();
            const float size = 1.25f;
            void Put(int bone, float side, float y, float z) => model[bone] = new(new Vector3(side, y, z) * size, Quaternion.Identity, Vector3.One);
            Put(rig.Body, 0, height, 0);
            Put(rig.Hips, 0, height, 0);
            foreach (var (leg, x) in new[] { (rig.Left, halfWidth), (rig.Right, -halfWidth) })
            {
                Put(leg.Thigh, x, height - .07f, .005f);
                Put(leg.Knee, x, .47f * height / .95f, .015f);
                Put(leg.Ankle, x, .075f, -.02f);
                Put(leg.Toe, x, .02f, .095f);
            }
            var frame = new ReachFrame(rig, model, MotionTransform.Identity, size);
            var result = BodyReach.Squat(frame, drop, straight, moves);
            var pose = Apply(skeleton, model, moves.AsSpan(0, result.MoveCount));
            var hips = pose[rig.Body].Position / size;
            var knee = pose[rig.Left.Knee].Position / size;
            check($"hips at {height} down {drop}", result.Found && Near(result.Hips, hips * size) &&
                Near(result.Remaining, new Vector3(0, height - drop, straight ? 0 : -.3f * drop) * size - result.Hips) &&
                MathF.Abs(hips.Z + back) < .00051f && MathF.Abs(hips.Y - height + drop) < 1e-5f &&
                MathF.Abs(knee.Z - ahead) < .00051f && MathF.Abs(knee.Y - high) < .00051f &&
                Planted(rig.Left, model, pose) && Planted(rig.Right, model, pose), $"hips {hips}, knee {knee}");
            if (drop == 0)
                Kneels(check, skeleton, frame, height);
        }
    }

    static void Kneels(Action<string, bool, string> check, PoseRig skeleton, in ReachFrame frame, float height)
    {
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
        Span<ReachMove> replay = stackalloc ReachMove[BodyReach.LegMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        var rig = frame.Rig;
        // Kneel writes Identity. SolvePosture turns zero radians about the floor's left axis,
        // which can carry a negative zero even on this level floor.
        var up = Vector3.UnitY;
        var forward = Vector3.Cross(up, Vector3.Cross(Vector3.UnitZ, up));
        var hinge = Quaternion.CreateFromAxisAngle(Vector3.Cross(up, forward), 0);
        var cases = height switch {
            .95f => new[] { (.200f, .526f), (-.090f, .480f), (-.265f, .279f), (-.185f, .335f) },
            1.04f => new[] { (.210f, .571f), (-.113f, .520f), (-.307f, .296f), (-.228f, .365f) },
            _ => new[] { (.189f, .472f), (-.062f, .432f), (-.214f, .258f), (-.130f, .297f) },
        };
        int i = 0;
        foreach (var (degrees, spread) in new[] { (-12, 0f), (30, 0f), (68, 0f), (55, .27f) })
        {
            var (ahead, high) = cases[i++];
            var target = new KneelTarget(0, degrees * MathF.PI / 180, .12f, spread);
            var result = BodyReach.Kneel(frame, target, moves);
            var explicitNull = BodyReach.Kneel(frame, target with { KneeWidth = null }, replay);
            bool direct = explicitNull == result && MemoryMarshal.AsBytes(moves).SequenceEqual(MemoryMarshal.AsBytes(replay));
            var stance = new ReachPosture(Sit: target.Sit, KneeAhead: .12f, Spread: spread, KneeWidth: null);
            var same = BodyReach.SolvePosture(frame, [new(ReachPoint.Hips, result.Hips)], new(0, Spread: spread),
                stance, replay, misses);
            ReadOnlySpan<ReachMove> bodies = [moves[0], replay[0]];
            ReadOnlySpan<ReachMove> expected = [
                new(rig.Body, moves[0].Translation, Quaternion.Identity), new(rig.Body, moves[0].Translation, hinge),
            ];
            bool body = MemoryMarshal.AsBytes(bodies).SequenceEqual(MemoryMarshal.AsBytes(expected));
            bool legs = MemoryMarshal.AsBytes(moves[1..]).SequenceEqual(MemoryMarshal.AsBytes(replay[1..]));
            check($"no width at {height} and {degrees} degrees replays bit for bit",
                result.Found && direct && same == result && body && legs,
                $"direct {direct}, prescribed result {same == result}, body {body}, legs {legs}");
            var pose = Apply(skeleton, frame.Model, moves[..result.MoveCount]);
            var hips = pose[rig.Body].Position / frame.Unit;
            bool held = result.Found && result.SupportError < 1e-5f && Near(result.Hips, hips * frame.Unit);
            foreach (var leg in new[] { rig.Left, rig.Right })
            {
                var knee = pose[leg.Knee].Position / frame.Unit;
                var ankle = pose[leg.Ankle].Position / frame.Unit;
                held &= MathF.Abs(knee.Y - .055f) < 1e-5f && MathF.Abs(ankle.Y - .045f) < 1e-5f &&
                    ankle.Z < knee.Z && pose[leg.Toe].Position.Z < pose[leg.Ankle].Position.Z &&
                    (spread == 0 || MathF.Abs(MathF.Abs(knee.X) - spread) < 1e-5f);
            }
            check($"hips at {height} kneeling {degrees} degrees", held && MathF.Abs(hips.Z - ahead) < .00051f &&
                MathF.Abs(hips.Y - high) < .00051f, $"hips {hips}, knee {pose[rig.Left.Knee].Position}");
        }
    }

    static void Tiptoes(Action<string, bool, string> check, PosingTests.Figure idle, ReachRig rig)
    {
        var root = new MotionTransform(new(1, 2, 3), Quaternion.CreateFromAxisAngle(Vector3.UnitY, .7f), new(.8f, 1.2f, 1.5f));
        var frame = new ReachFrame(rig, idle.Pose, root, .9f);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.TiptoeMoves];
        float error = 0, highest = 0;
        bool held = true;
        for (int i = -20; i <= 20; i++)
        {
            float rise = .055f * (20 - Math.Abs(i)) / 20;
            var result = BodyReach.Tiptoe(frame, rise, moves);
            var pose = Apply(idle.Rig, idle.Pose, moves[..result.MoveCount]);
            held &= result.MoveCount == BodyReach.TiptoeMoves && result.SupportError < 1e-5f;
            highest = MathF.Max(highest, pose[rig.Body].Position.Y - idle.Pose[rig.Body].Position.Y);
            foreach (var leg in new[] { rig.Left, rig.Right })
            {
                var toe = idle.Pose[leg.Toe];
                error = MathF.Max(error, Vector3.Distance(frame.ToWorld(toe.Position), frame.ToWorld(pose[leg.Toe].Position)));
                var ankle = idle.Pose[leg.Ankle].Position;
                float high = MathF.Min(ankle.Y + rise * frame.Unit, toe.Position.Y + Vector3.Distance(ankle, toe.Position));
                held &= MathF.Abs(pose[leg.Ankle].Position.Y - high) < 1e-5f && SameTurn(pose[leg.Toe].Rotation, toe.Rotation) &&
                    (rise > 0 || Planted(leg, idle.Pose, pose));
            }
        }
        check("both balls and toe turns stay planted up and back", held && highest > .03f && error < 1e-5f,
            $"rise {highest}, drift {error * 1000:F3} mm");

        var left = rig.Left;
        var pin = idle.Pose[left.Ankle].Position + new Vector3(.01f, .03f, .025f);
        var yaw = Quaternion.CreateFromAxisAngle(Vector3.UnitY, .35f);
        var placed = frame with { Left = new FootTarget(frame.ToWorld(pin), root.Rotation * yaw * idle.Pose[left.Ankle].Rotation) };
        var up = BodyReach.Tiptoe(placed, .3f, moves);
        var moved = Apply(idle.Rig, idle.Pose, moves[..up.MoveCount]);
        var offset = idle.Pose[left.Toe].Position - idle.Pose[left.Ankle].Position;
        var ball = pin + Vector3.Transform(offset, yaw);
        check("the arc ends above the pinned ball on a turned foot", up.Found && Near(moved[left.Toe].Position, ball) &&
            Near(moved[left.Ankle].Position, ball + Vector3.UnitY * offset.Length()) &&
            SameTurn(moved[left.Toe].Rotation, yaw * idle.Pose[left.Toe].Rotation), $"{moved[left.Ankle].Position}, ball {ball}");

        var saved = moves.ToArray();
        var missing = ReachRig.Prepare(ShortRig(missing: "j_asi_e_r"));
        var shortFrame = new ReachFrame(missing, missing.Rest, MotionTransform.Identity);
        check("tiptoe needs both toes, a finite rise and room for both toe turns",
            !BodyReach.Tiptoe(shortFrame, .02f, moves).Found && !BodyReach.Tiptoe(frame, float.NaN, moves).Found &&
            !BodyReach.Tiptoe(frame, .01f, moves[..^1]).Found && moves.SequenceEqual(saved) &&
            BodyReach.Kneel(shortFrame, new(0, .8f, .12f), moves).Found, "");
    }

    static void Transfer(Action<string, bool, string> check)
    {
        var skeleton = ShortRig();
        var rig = ReachRig.Prepare(skeleton);
        var model = rig.Rest.ToArray();
        // The left thigh is longer, the right shin is longer. The shoes lift the whole root by 6 cm.
        foreach (var (leg, x, y) in new[] { (rig.Left, .1f, .49f), (rig.Right, -.1f, .51f) })
        {
            model[leg.Thigh] = model[leg.Thigh] with { Position = new(x, .92f, .005f) };
            model[leg.Knee] = model[leg.Knee] with { Position = new(x, y, .015f) };
            model[leg.Ankle] = model[leg.Ankle] with { Position = new(x, .075f, -.02f) };
            model[leg.Toe] = model[leg.Toe] with { Position = new(x, .02f, .095f) };
        }
        const float ground = 2;
        var root = new MotionTransform(new(1, ground + .06f, 4), Quaternion.CreateFromAxisAngle(Vector3.UnitY, -.8f), new(.9f, 1.25f, .8f));
        var frame = new ReachFrame(rig, model, root);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.TiptoeMoves];
        var start = BodyReach.Squat(frame, .55f, true, moves);
        var squat = moves[..start.MoveCount].ToArray();
        var target = new KneelTarget(ground, 0, Drop: .55f, HipY: start.Hips.Y);
        bool pins = start.Found, knees = true, clear = true, continuous = true;
        float worst = 0, lowest = float.PositiveInfinity;
        var last = Apply(skeleton, model, squat);
        var legs = new[] { rig.Left, rig.Right };
        for (int i = 0; i <= 200; i++)
        {
            var result = BodyReach.Kneel(frame, target with { Transfer = i / 200f }, moves);
            var pose = Apply(skeleton, model, moves[..result.MoveCount]);
            continuous &= result.Found && result.SupportError < 1e-5f && (i != 0 || moves[..result.MoveCount].SequenceEqual(squat));
            foreach (var leg in legs)
            {
                if (i <= 100)
                    pins &= Planted(leg, model, pose);
                float high = frame.ToWorld(pose[leg.Knee].Position).Y;
                float floor = ground + .055f * root.Scale.Y;
                lowest = MathF.Min(lowest, high - floor);
                knees &= i < 100 ? high >= floor - 1e-5f : MathF.Abs(high - floor) < 1e-5f;
                clear &= frame.ToWorld(pose[leg.Toe].Position).Y >= ground - 1e-5f &&
                    frame.ToWorld(pose[leg.Ankle].Position).Y >= ground + .045f * root.Scale.Y - 1e-5f;
            }
            for (int j = 0; j < pose.Length; j++)
                worst = MathF.Max(worst, Vector3.Distance(pose[j].Position, last[j].Position));
            last = pose;
        }
        check("unequal legs transfer from flat feet to both knees before the feet leave", pins && knees,
            $"feet {pins}, knees {knees}, lowest {lowest}");
        check("the handover is continuous and matches the squat at both ends", continuous && worst < .015f &&
            Near(frame.ToWorld(last[rig.Body].Position), start.Hips), $"largest step {worst * 1000:F2} mm, end {frame.ToWorld(last[rig.Body].Position)}, start {start.Hips}");
        check("heels count once and the toes clear the floor as the feet turn back", clear &&
            MathF.Abs(frame.ToWorld(last[rig.Right.Ankle].Position).Y - ground - .045f * root.Scale.Y) < 1e-5f, "");

        var risen = BodyReach.Kneel(frame, target with { HipY = start.Hips.Y + .5f }, moves);
        var upright = Apply(skeleton, model, moves[..risen.MoveCount]);
        var right = rig.Right;
        check("rising stops at the shorter thigh and leaves the rest", risen.Found && risen.Hips.Y > start.Hips.Y &&
            MathF.Abs(risen.Hips.Y + risen.Remaining.Y - start.Hips.Y - .5f) < 1e-5f && risen.Remaining.Y > 0 &&
            MathF.Abs(upright[right.Knee].Position.Z - upright[right.Thigh].Position.Z) < .0003f, $"{risen.Hips}");
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        var tipped = BodyReach.SolvePosture(frame, [new(ReachPoint.Hips, start.Hips)], new(ground),
            new(Sit: .72f, KneeAhead: .12f), moves, misses, hinge: .6f);
        var down = Apply(skeleton, model, moves[..tipped.MoveCount]);
        bool supported = tipped.Found && SameTurn(down[rig.Hips].Rotation, Quaternion.CreateFromAxisAngle(Vector3.UnitX, .6f)) &&
            Near(tipped.Hips, frame.ToWorld(down[rig.Body].Position)) && Near(tipped.Remaining, start.Hips - tipped.Hips);
        foreach (var leg in legs)
            supported &= MathF.Abs(frame.ToWorld(down[leg.Knee].Position).Y - ground - .055f * root.Scale.Y) < 1e-5f &&
                MathF.Abs(frame.ToWorld(down[leg.Ankle].Position).Y - ground - .045f * root.Scale.Y) < 1e-5f;
        check("tipping the pelvis keeps uneven legs on the same floor under root scale", supported, $"{tipped.Hips}");
        var saved = moves.ToArray();
        check("kneeling rejects an impossible spread, bad ground and a short buffer without writing",
            !BodyReach.Kneel(frame, target with { Spread = 1 }, moves).Found &&
            !BodyReach.Kneel(frame, target with { KneeWidth = -.01f }, moves).Found &&
            !BodyReach.Kneel(frame, target with { KneeWidth = float.NaN }, moves).Found &&
            !BodyReach.Kneel(frame, target with { GroundY = float.NaN }, moves).Found &&
            !BodyReach.Kneel(frame, target, moves[..(BodyReach.LegMoves - 1)]).Found && moves.SequenceEqual(saved), "");
        long before = GC.GetAllocatedBytesForCurrentThread();
        bool ok = true;
        for (int i = 0; i < 100; i++)
            ok &= BodyReach.Kneel(frame, target with { Transfer = i / 100f }, moves).Found &&
                BodyReach.Kneel(frame, target with { Transfer = i / 100f, KneeWidth = .185f }, moves).Found &&
                BodyReach.Tiptoe(frame, .04f, moves).Found;
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check("changing supports allocates nothing", ok && bytes == 0, $"{bytes} B");
    }

    static void Upright(Action<string, bool, string> check)
    {
        var skeleton = ShortRig();
        var rig = ReachRig.Prepare(skeleton);
        var model = rig.Rest.ToArray();
        foreach (var (leg, x) in new[] { (rig.Left, .1f), (rig.Right, -.1f) })
        {
            model[leg.Thigh] = model[leg.Thigh] with { Position = new(x, .965f, 0) };
            model[leg.Knee] = model[leg.Knee] with { Position = new(x, .58f, .01f) };
            model[leg.Ankle] = model[leg.Ankle] with { Position = new(x, .075f, 0) };
            model[leg.Toe] = model[leg.Toe] with { Position = new(x, .02f, .1f) };
        }
        // Only the hinge changes on this still body. An upright thigh can round either side of vertical.
        Settle(200, .04f, 0, .6f);
        Settle(1600, .04f, 0, .6f);

        // At touchdown the right hip is half a flat shin length ahead of its ankle.
        // Set the left foot back so its knee points out, then ask it to turn in.
        float shin = Vector3.Distance(model[rig.Left.Knee].Position, model[rig.Left.Ankle].Position);
        Settle(200, MathF.Sqrt(shin * shin - .02f * .02f) * (MathF.Sqrt(.75f) - .5f), .03f, 0);

        void Settle(int steps, float stagger, float spread, float hinge)
        {
            var ankle = model[rig.Left.Ankle];
            var frame = new ReachFrame(rig, model, MotionTransform.Identity) {
                Left = new FootTarget(ankle.Position - stagger * Vector3.UnitZ, ankle.Rotation),
            };
            Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
            Span<ReachMiss> misses = stackalloc ReachMiss[1];
            var goal = new ReachGoal(ReachPoint.Hips, model[rig.Body].Position);
            var stance = new ReachPosture(Sit: 0, KneeAhead: .12f, Spread: spread);
            bool held = true;
            float worst = 0, forward = 0;
            Vector3 last = default, from = default, to = default;
            for (int i = steps / 2; i <= steps; i++)
            {
                float t = (float)i / steps;
                var result = BodyReach.SolvePosture(frame, [goal], new(0, Spread: spread), stance,
                    moves, misses, transfer: t, hinge: hinge * t);
                var pose = Apply(skeleton, model, moves[..result.MoveCount]);
                var knee = pose[rig.Left.Knee].Position;
                held &= result.Found && MathF.Abs(knee.Y - .055f) < 1e-5f;
                to = (knee - pose[rig.Left.Thigh].Position) with { Y = 0 };
                forward = MathF.Max(forward, to.Z);
                if (i == steps / 2)
                    from = to;
                else
                    worst = MathF.Max(worst, Vector3.Distance(last, knee));
                last = knee;
            }
            bool end = spread == 0 ? to.Length() < 1e-5f :
                Vector3.Dot(Vector3.Normalize(from), Vector3.Normalize(to)) < -.999f && forward > .1f;
            float limit = spread == 0 ? .008f : .02f;
            check($"settle to {(spread == 0 ? "upright" : "opposite knee offsets")} in {steps} steps",
                held && end && worst < limit * 200 / steps, $"held {held}, {from} to {to}, step {worst * 1000:F2} mm");
        }
    }

    static void Staggered(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
        foreach (float drop in new[] { 0f, .55f })
        {
            bool held = true;
            float worst = 0, low = float.PositiveInfinity, apart = float.PositiveInfinity;
            var legs = new[] { rig.Left, rig.Right };
            MotionTransform[]? last = null;
            for (int i = 0; i <= 200; i++)
            {
                var result = BodyReach.Kneel(frame, new(0, .8f, .12f, Drop: drop, Transfer: i / 200f), moves);
                var pose = Apply(skeleton, model, moves[..result.MoveCount]);
                held &= result.Found;
                apart = MathF.Min(apart, pose[rig.Left.Knee].Position.X - pose[rig.Right.Knee].Position.X);
                foreach (var leg in legs)
                {
                    if (i <= 100)
                        held &= Planted(leg, model, pose);
                    if (i >= 100)
                        held &= MathF.Abs(pose[leg.Knee].Position.Y - .055f) < 1e-5f;
                    low = MathF.Min(low, pose[leg.Knee].Position.Y);
                    if (last != null)
                    {
                        worst = MathF.Max(worst, Vector3.Distance(last[leg.Knee].Position, pose[leg.Knee].Position));
                        worst = MathF.Max(worst, Vector3.Distance(last[leg.Toe].Position, pose[leg.Toe].Position));
                    }
                }
                last = pose;
            }
            check($"both staggered feet hand over to the knees from drop {drop}", held && low > .05499f &&
                worst < .02f && apart > .08f, $"held {held}, lowest knee {low}, least apart {apart}, largest step {worst * 1000:F2} mm");
        }
    }

    static void Feet(Action<string, bool, string> check, PosingTests.Figure idle, ReachRig rig, MotionTransform root)
    {
        var start = idle.Pose.ToArray();
        var frame = new ReachFrame(rig, idle.Pose, root);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
        var down = BodyReach.Squat(frame, .55f, true, moves);
        var bent = Apply(idle.Rig, start, moves[..down.MoveCount]);
        bool kept = down.Found && down.SupportError < 1e-5f && bent[rig.Body].Position.Y < start[rig.Body].Position.Y - .54f;
        foreach (var leg in new[] { rig.Left, rig.Right })
        {
            var calf = ReachMath.Relative(start[leg.Knee], start[leg.Calf]);
            var now = ReachMath.Relative(bent[leg.Knee], bent[leg.Calf]);
            kept &= calf.Position.Length() > .05f && Near(calf.Position, now.Position) && SameTurn(calf.Rotation, now.Rotation) &&
                Planted(leg, start, bent);
        }
        check("a deep squat keeps both feet and the animated calf joints", kept, $"{down.SupportError * 1000:F3} mm");

        var left = start[rig.Left.Ankle];
        var pin = left.Position + new Vector3(.02f, .01f, .06f);
        var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, .5f) * left.Rotation;
        var target = frame.ToWorld(start[rig.Body].Position - .2f * Vector3.UnitY);
        var placed = frame with { Left = new FootTarget(frame.ToWorld(pin), root.Rotation * turn, Vector3.UnitX) };
        var reached = BodyReach.PlaceHips(placed, target, moves);
        var posed = Apply(idle.Rig, start, moves[..reached.MoveCount]);
        check("an independent world pin and foot turn under a rotated uneven root", reached.Found &&
            Near(reached.Hips, target) && Near(posed[rig.Left.Ankle].Position, pin) && SameTurn(posed[rig.Left.Ankle].Rotation, turn) &&
            Planted(rig.Right, start, posed) && reached.SupportError < 1e-5f, $"{reached.SupportError * 1000:F3} mm");
        check("trials leave the starting pose alone", start.AsSpan().SequenceEqual(idle.Pose), "");

        var previous = moves.ToArray();
        var tooFar = frame with { Right = new FootTarget(frame.ToWorld(new(5, 0, 0)), Quaternion.Identity) };
        var noTurn = frame with { Left = new FootTarget(frame.ToWorld(pin), default) };
        var missing = new ReachFrame(ReachRig.Prepare(ShortRig(missing: "j_asi_a_l")), ShortRig().RestModel(), root);
        check("no partial writes for impossible pins, missing bones, bad input or short output",
            !BodyReach.PlaceHips(tooFar, target, moves).Found && !BodyReach.Squat(missing, .2f, true, moves).Found &&
            !BodyReach.PlaceHips(noTurn, target, moves).Found &&
            !BodyReach.PlaceHips(frame, new(float.NaN), moves).Found && !BodyReach.Squat(frame, .1f, false, moves[..^1]).Found &&
            moves.SequenceEqual(previous), "");

        long before = GC.GetAllocatedBytesForCurrentThread();
        bool ok = true;
        for (int i = 0; i < 100; i++)
            ok &= BodyReach.Squat(frame, .3f, true, moves, down.Next).Found && BodyReach.PlaceHips(placed, target, moves).Found;
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check("placing both legs allocates nothing", ok && bytes == 0, $"{bytes} B");
    }

    static void Extension(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig)
    {
        var model = rig.Rest.ToArray();
        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
        var asked = new Vector3(.18f, 1.1f, 0);
        var far = BodyReach.PlaceHips(frame, asked, moves);
        var moved = Apply(skeleton, model, moves[..far.MoveCount]);
        var right = rig.Right;
        check("the shorter leg reaches exact extension and limits the hips", far.Found &&
            far.Hips.X > .1f && Near(far.Remaining, asked - moved[rig.Body].Position) &&
            MathF.Abs(Vector3.Distance(moved[right.Thigh].Position, moved[right.Ankle].Position) - .375f) < 1e-6f &&
            Planted(rig.Left, model, moved) && Planted(right, model, moved), $"{far.Hips}");

        var folded = BodyReach.PlaceHips(frame, new(0, .63f, 0), moves);
        moved = Apply(skeleton, model, moves[..folded.MoveCount]);
        check("descent stops at the difference of the lengths", folded.Found && Near(folded.Hips, new(0, .65f, 0)) &&
            Planted(rig.Left, model, moved) && Planted(right, model, moved), $"{folded.Hips}");
        var almost = BodyReach.PlaceHips(frame, new(0, .650003f, 0), moves);
        moved = Apply(skeleton, model, moves[..almost.MoveCount]);
        check("a knee just short of a half turn still pins the ankle", almost.Found &&
            moved[right.Knee].Position.Z > .0001f && Planted(right, model, moved), $"{almost.SupportError * 1000:F3} mm");

        // Two legs .375 long, each foot .225 farther out. Both reach their limit together, .3 above the pins.
        var left = rig.Left;
        model[left.Knee] = model[left.Knee] with { Position = new(.1f, .8f, 0) };
        model[left.Ankle] = model[left.Ankle] with { Position = new(.1f, .625f, 0) };
        model[left.Toe] = model[left.Toe] with { Position = new(.1f, .625f, .1f) };
        var wide = frame with {
            Left = new FootTarget(new(.325f, .625f, 0), Quaternion.Identity),
            Right = new FootTarget(new(-.325f, .625f, 0), Quaternion.Identity),
        };
        var both = BodyReach.PlaceHips(wide, Vector3.UnitY, moves);
        moved = Apply(skeleton, model, moves[..both.MoveCount]);
        check("the hips meet both limits without favouring a side", both.Found && Near(both.Hips, new(0, .925f, 0)) &&
            Near(moved[left.Ankle].Position, wide.Left!.Value.At) && Near(moved[right.Ankle].Position, wide.Right!.Value.At),
            $"{both.Hips}");

        var aside = frame with { Left = new FootTarget(model[left.Ankle].Position, Quaternion.Identity, Vector3.UnitX) };
        var state = BodyReach.Squat(aside, .1f, true, moves).Next;
        bool steady = true;
        for (int i = 0; i < 10; i++)
        {
            model[left.Knee] = model[left.Knee] with { Position = new(.1f, .8f, i % 2 == 0 ? .001f : -.001f) };
            var answer = BodyReach.Squat(frame, i % 3 == 0 ? 0 : .001f, true, moves, state);
            moved = Apply(skeleton, model, moves[..answer.MoveCount]);
            steady &= answer.Found && answer.Next.LeftPole.X > .99f && Planted(left, model, moved) &&
                (i % 3 == 0 || moved[left.Knee].Position.X > .11f);
            state = answer.Next;
        }
        check("near straight the knee keeps its side through extension", steady, "");

        // A breath either side of three degrees should not swap the idle's pole for the foot's.
        state = default;
        var lastKnee = Vector3.Zero;
        float jump = 0;
        for (int i = 0; i < 80; i++)
        {
            float bend = (3 + .03f * MathF.Sin(i * .2f)) * MathF.PI / 180;
            model[left.Knee] = model[left.Knee] with { Position = new(.1f + .2f * MathF.Tan(bend), .8f, 0) };
            var answer = BodyReach.Squat(frame, .03f, false, moves, state);
            moved = Apply(skeleton, model, moves[..answer.MoveCount]);
            var knee = moved[left.Knee].Position;
            if (i > 0)
                jump = MathF.Max(jump, Vector3.Distance(lastKnee, knee));
            lastKnee = knee;
            state = answer.Next;
            steady &= answer.Found && Planted(left, model, moved);
        }
        check("a constant squat stays still through three degrees", steady && jump < .002f, $"{jump * 1000:F2} mm");
        model[left.Knee] = model[left.Knee] with { Position = new(.1f, .8f, 0) };

        var handles = frame with {
            Left = new FootTarget(model[left.Ankle].Position, Quaternion.Identity, Vector3.UnitZ, .4f),
            Right = new FootTarget(model[right.Ankle].Position, Quaternion.Identity, Vector3.UnitZ, .4f),
        };
        var swung = BodyReach.Squat(handles, .12f, false, moves);
        moved = Apply(skeleton, model, moves[..swung.MoveCount]);
        check("the same knee swing mirrors and leaves the feet planted", swung.Found &&
            moved[left.Knee].Position.X < .06f && moved[right.Knee].Position.X > -.06f &&
            Planted(left, model, moved) && Planted(right, model, moved), "");
    }

    static void Back(Action<string, bool, string> check)
    {
        RigBone Joint(string name, short parent, Vector3 offset) =>
            new(name, parent, new(offset, Quaternion.Identity, Vector3.One));
        var skeleton = new PoseRig("back", [
            .. ShortRig().Bones,
            Joint("j_sebo_a", 0, new(0, -.01f, -.005f)), Joint("j_sebo_b", 10, new(0, .1f, -.005f)),
            Joint("j_sebo_c", 11, new(0, .13f, -.015f)), Joint("j_kubi", 12, new(0, .18f, -.005f)),
            Joint("j_kao", 13, new(0, .08f, .025f)), Joint("j_ude_a_l", 12, new(.14f, .12f, -.005f)),
            Joint("j_ude_a_r", 12, new(-.14f, .12f, -.005f)),
        ]);
        var rig = ReachRig.Prepare(skeleton);
        var frame = new ReachFrame(rig, rig.Rest, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.BackMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[3];
        int head = rig.Back[4];
        // The point aimed with is four millimetres ahead of the marker in the recorded poses.
        Vector3 marker = new(0, -.034f, .09f);
        var offset = marker + .004f * Vector3.UnitZ;
        Contacts(check, skeleton, rig, offset);
        foreach (var (target, chestAt, headAt, end) in new (Vector3, Vector3, Vector3, Vector3)[] {
            (new(.04f, 1.25f, .323f), new(.017f, 1.206f, .070f), new(.046f, 1.326f, .283f), new(.040f, 1.244f, .333f)),
            (new(-.03f, .55f, .453f), new(-.013f, 1.096f, .185f), new(-.028f, .920f, .371f), new(-.026f, .824f, .379f)),
            (new(.35f, 1.2f, .303f), new(.138f, 1.152f, .075f), new(.352f, 1.236f, .204f), new(.347f, 1.201f, .293f)),
        })
        {
            var goal = new ReachGoal(ReachPoint.HeadPoint, target, offset, Vector3.UnitZ);
            int count = BodyReach.BendBack(frame, [goal], moves, misses);
            var pose = Apply(skeleton, rig.Rest, moves[..count]);
            var chest = pose[rig.Back[2]].Position;
            var now = pose[head];
            var at = now.Position + Vector3.Transform(marker, now.Rotation);
            var reached = now.Position + Vector3.Transform(offset, now.Rotation);
            float off = MathF.Acos(Math.Clamp(Vector3.Transform(Vector3.UnitZ, now.Rotation).Z, -1, 1));
            check($"the recorded back, head and marker reaching {target}", count == BodyReach.BackMoves &&
                Vector3.Distance(chest, chestAt) < .001f && Vector3.Distance(now.Position, headAt) < .001f &&
                Vector3.Distance(at, end) < .001f && Near(reached, misses[0].At) && Near(target - reached, misses[0].Remaining) &&
                MathF.Abs(off - misses[0].FacingError) < 1e-5f && pose[rig.Body] == rig.Rest[rig.Body] &&
                Planted(rig.Left, rig.Rest, pose) && Planted(rig.Right, rig.Rest, pose),
                $"chest {chest}, head {now.Position}, marker {at}");
        }

        var headGoal = new ReachGoal(ReachPoint.HeadPoint, rig.Rest[head].Position, Facing: Vector3.UnitX);
        int used = BodyReach.BendBack(frame, [headGoal], moves, misses);
        check("the head turns at most 35 degrees and reports the angle left", used == 5 &&
            SameTurn(moves[4].Rotation, Quaternion.CreateFromAxisAngle(Vector3.UnitY, 35 * MathF.PI / 180)) &&
            MathF.Abs(misses[0].FacingError - 55 * MathF.PI / 180) < 1e-5f && Near(misses[0].Remaining, default), "");

        var close = new ReachGoal(ReachPoint.HeadPoint, new(0, 1.16f, .12f));
        int beforeTurn = BodyReach.BendBack(frame, [close], moves, misses);
        var beforeLook = misses[0].At;
        used = BodyReach.BendBack(frame, [close with { Facing = Vector3.UnitZ }], moves, misses);
        check("turning the head keeps its joint in place when reaching without an offset", beforeTurn == 5 && used == 5 &&
            !SameTurn(moves[4].Rotation, Quaternion.Identity) && Near(beforeLook, misses[0].At),
            $"{beforeLook} to {misses[0].At}");

        var aim = Quaternion.CreateFromAxisAngle(Vector3.UnitY, .3f);
        var tilt = Quaternion.CreateFromAxisAngle(Vector3.UnitX, -.2f);
        var turned = headGoal with { Facing = Vector3.Transform(Vector3.UnitZ, aim), Turn = tilt };
        used = BodyReach.BendBack(frame, [turned], moves, misses);
        check("the authored turn follows the facing correction", used == 5 && SameTurn(moves[4].Rotation, tilt * aim) &&
            misses[0].FacingError < .001f, $"{moves[4].Rotation}");

        var free = headGoal with { Target = new(.28f, 1.18f, .29f), Offset = offset, Facing = default };
        int countFree = BodyReach.BendBack(frame, [free], moves, misses);
        var plain = moves.ToArray();
        used = BodyReach.BendBack(frame, [free with { Turn = -Quaternion.Identity }], moves, misses);
        check("either sign of an identity turn leaves the same free reach", countFree == 5 && used == 5 &&
            moves.SequenceEqual(plain), "");

        var lower = rig.Rest[rig.Back[0]].Position;
        var pitch = Quaternion.CreateFromAxisAngle(Vector3.UnitX, .18f);
        var shaped = rig.Rest[head].Position + Vector3.Transform(offset, tilt);
        var about = free with { Target = lower + Vector3.Transform(shaped - lower, pitch) };
        used = BodyReach.BendBack(frame, [about], moves, misses,
            [new(.3f), new(.15f), new(.15f), default, new(0, tilt)]);
        check("with neck and head held the base reaches before the upper back bends", used == 5 &&
            SameTurn(moves[1].Rotation, Quaternion.Identity) && SameTurn(moves[2].Rotation, Quaternion.Identity) &&
            misses[0].Remaining.Length() < .001f, $"{misses[0]}");

        var l = rig.Rest[rig.LeftShoulder].Position;
        var r = rig.Rest[rig.RightShoulder].Position;
        var left = new ReachGoal(ReachPoint.LeftHand, l + .51f * Vector3.UnitZ, Radius: .42f);
        var right = new ReachGoal(ReachPoint.RightHand, r - .63f * Vector3.UnitZ, Radius: .55f);
        used = BodyReach.BendBack(frame, [left, right], moves, misses);
        var bent = Apply(skeleton, rig.Rest, moves[..used]);
        var leftAt = bent[rig.LeftShoulder].Position;
        var rightAt = bent[rig.RightShoulder].Position;
        check("opposite hand goals turn the shoulders, each within its own reach", used == 5 &&
            Vector3.Distance(leftAt, left.Target) <= left.Radius + .0005f &&
            Vector3.Distance(rightAt, right.Target) <= right.Radius + .0005f &&
            misses[0].Remaining.Length() < .0005f && misses[1].Remaining.Length() < .0005f,
            $"shoulders {leftAt} and {rightAt}, misses {misses[0].Remaining} and {misses[1].Remaining}");
        var first = moves.ToArray();
        used = BodyReach.BendBack(frame, [right, left], moves, misses);
        check("changing hand order leaves the pose alone and returns misses in request order",
            used == 5 && moves.SequenceEqual(first) && Near(misses[0].At + misses[0].Remaining, right.Target) &&
            Near(misses[1].At + misses[1].Remaining, left.Target), "");

        var within = right with { Radius = .9f };
        used = BodyReach.BendBack(frame, [left, within], moves, misses);
        bent = Apply(skeleton, rig.Rest, moves[..used]);
        check("the longer arm leaves the shorter one free to reach", used == 5 && misses[1].Remaining == default &&
            Vector3.Distance(bent[rig.LeftShoulder].Position, left.Target) <= left.Radius + .0005f, $"{misses[0]}");
        used = BodyReach.BendBack(frame, [within], moves, misses);
        check("a hand in reach leaves the back alone", used == 5 && misses[0].At == within.Target &&
            moves.ToArray().All(m => SameTurn(m.Rotation, Quaternion.Identity)), "");
        used = BodyReach.BendBack(frame, [left], moves, misses);
        bent = Apply(skeleton, rig.Rest, moves[..used]);
        check("one shoulder takes only the bend it needs and the head comes partway back up",
            used == 5 && misses[0].Remaining.Length() < .002f && bent[rig.LeftShoulder].Position.Z > l.Z + .08f &&
            MathF.Abs(bent[head].Rotation.W) > MathF.Abs(bent[rig.Back[2]].Rotation.W), $"{misses[0]}");
        ReadOnlySpan<float> shares = [.4f, .35f, .25f];
        float bow = BodyReach.PitchForReach([lower, rig.Rest[11].Position, rig.Rest[12].Position], shares,
            Vector3.UnitX, l, left.Target, left.Radius, MathF.PI / 4);
        bool shared = true;
        for (int i = 0; i < 3; i++)
            shared &= MathF.Abs(2 * MathF.Asin(moves[i].Rotation.X) - shares[i] * bow) < .001f;
        check("one hand shares a forward bow from the waist up", shared, $"{bow}, {moves[0].Rotation}");

        var low = left with { Target = new(l.X, .2f, .01f) };
        used = BodyReach.BendBack(frame, [low], moves, misses);
        bent = Apply(skeleton, rig.Rest, moves[..used]);
        check("a low close hand takes the head forward", used == 5 &&
            bent[head].Position.Z > rig.Rest[head].Position.Z + .15f, $"{bent[head].Position}");
        var ahead = left with { Target = left.Target - Vector3.UnitX * l.X };
        used = BodyReach.BendBack(frame, [ahead], moves, misses);
        bent = Apply(skeleton, rig.Rest, moves[..used]);
        var shoulder = bent[rig.LeftShoulder].Position;
        check("one hand needs no sideways dip when pitch reaches", used == 5 &&
            MathF.Abs(shoulder.X - l.X) < 1e-5f && misses[0].Remaining.Length() < .002f, $"{shoulder}, {misses[0]}");
        var aside = left with { Target = l + .2f * Vector3.UnitX, Radius = .15f };
        used = BodyReach.BendBack(frame, [aside], moves, misses);
        bent = Apply(skeleton, rig.Rest, moves[..used]);
        check("one hand can still dip sideways for the rest", used == 5 && bent[rig.LeftShoulder].Position.X > l.X + .045f &&
            misses[0].Remaining.Length() < .002f, $"{misses[0]}");

        used = BodyReach.BendBack(frame, [right, headGoal, left], moves, misses);
        check("a head goal reserves the back and both hands still report their own shortfall", used == 5 &&
            Near(misses[0].Remaining, -.08f * Vector3.UnitZ) && Near(misses[2].Remaining, .09f * Vector3.UnitZ) &&
            Near(misses[1].At, headGoal.Target), "");
    }

    static void BackOnRig(Action<string, bool, string> check, PosingTests.Figure idle, ReachRig rig,
        in ReachFrame noHead, in ReachFrame noLeft)
    {
        var root = new MotionTransform(new(1, -2, 4), Quaternion.CreateFromYawPitchRoll(.5f, -.4f, .3f), new(.8f, 1.6f, 1.1f));
        var frame = new ReachFrame(rig, idle.Pose, root, 1.3f);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.BackMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[2];
        Span<BackJoint> joints = stackalloc BackJoint[BodyReach.BackMoves];
        for (int i = 0; i < joints.Length; i++)
            joints[i] = new(0, Quaternion.CreateFromYawPitchRoll(.08f * i, -.06f, .05f));
        int head = rig.Back[4];
        var goal = new ReachGoal(ReachPoint.HeadPoint, frame.ToWorld(new(0, .4f, 2)), new(.02f, .09f, .01f), Vector3.UnitX);
        int used = BodyReach.BendBack(frame, [goal], moves, misses, joints);
        bool exact = used == 5;
        for (int i = 0; i < used; i++)
            exact &= moves[i].Bone == rig.Back[i] && SameTurn(moves[i].Rotation, joints[i].Bias);
        var shaped = Apply(idle.Rig, idle.Pose, moves[..used]);
        var at = frame.ToWorld(shaped[head].Position + Vector3.Transform(goal.Offset, shaped[head].Rotation));
        check("each bias survives a locked chain with a sized head offset", exact && Near(at, misses[0].At) &&
            Near(goal.Target - at, misses[0].Remaining), $"{at}, {misses[0]}");

        joints[0] = joints[0] with { Limit = .1f };
        joints[2] = joints[2] with { Limit = .05f };
        used = BodyReach.BendBack(frame, [goal], moves, misses, joints);
        var pose = Apply(idle.Rig, idle.Pose, moves[..used]);
        bool bounded = used == 5;
        var parent = Quaternion.Identity;
        for (int i = 0; i < used; i++)
        {
            int bone = rig.Back[i];
            var change = pose[bone].Rotation * Quaternion.Conjugate(shaped[bone].Rotation);
            float dot = MathF.Abs(Quaternion.Dot(change, parent));
            bounded &= dot >= MathF.Cos(joints[i].Limit * .5f) - 1e-6f;
            parent = change;
        }
        var reached = frame.ToWorld(pose[head].Position + Vector3.Transform(goal.Offset, pose[head].Rotation));
        var looks = Vector3.Transform(Vector3.UnitZ, pose[head].Rotation * Quaternion.Conjugate(rig.Rest[head].Rotation));
        float error = MathF.Acos(Vector3.Normalize(Vector3.Transform(looks * root.Scale, root.Rotation)).X);
        check("only the allowed joints reach beyond the bias, with a world miss under uneven scale", bounded &&
            Vector3.Distance(reached, goal.Target) < Vector3.Distance(at, goal.Target) && Near(reached, misses[0].At) &&
            Near(goal.Target - reached, misses[0].Remaining) && MathF.Abs(misses[0].FacingError - error) < 1e-5f,
            $"{at} to {reached}, {misses[0]}");

        var left = new ReachGoal(ReachPoint.LeftHand, frame.ToWorld(new(.3f, .4f, 1)), Radius: .45f);
        used = BodyReach.BendBack(frame, [left], moves, misses, joints[..3]);
        pose = Apply(idle.Rig, idle.Pose, moves[..used]);
        var shoulder = pose[rig.LeftShoulder].Position;
        var tip = shoulder + Vector3.Normalize(frame.ToModel(left.Target) - shoulder) * left.Radius;
        check("an unreachable hand reports the world excess beyond the arm's model length", used == 3 &&
            Near(frame.ToWorld(tip), misses[0].At) && Near(left.Target - frame.ToWorld(tip), misses[0].Remaining), "");

        var kept = moves.ToArray();
        var old = misses.ToArray();
        check("missing joints, a bad turn, duplicate targets or a short buffer write nothing",
            BodyReach.BendBack(noHead, [goal], moves, misses) == 0 &&
            BodyReach.BendBack(noLeft, [goal, left], moves, misses) == 0 &&
            BodyReach.BendBack(frame, [goal with { Turn = new(float.NaN, 0, 0, 1) }], moves, misses) == 0 &&
            BodyReach.BendBack(frame, [left, left], moves, misses) == 0 &&
            BodyReach.BendBack(frame, [goal], moves[..4], misses) == 0 &&
            BodyReach.BendBack(frame, [left, goal], moves, misses[..1]) == 0 &&
            moves.SequenceEqual(kept) && misses.SequenceEqual(old), "");
        check("a lost head still permits a shoulder reach", BodyReach.BendBack(noHead, [left], moves, misses) == 3, "");

        var right = left with { Point = ReachPoint.RightHand, Radius = .6f };
        Span<ReachMove> body = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> ends = stackalloc ReachMiss[3];
        var aim = goal with { Turn = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .3f) };
        ReadOnlySpan<ReachGoal> goals = [left, aim, right];
        var limits = new ReachBounds(root.Position.Y, Rise: .05f);
        var stance = new ReachPosture(Rise: .05f);
        var glide = default(ReachGlide);
        var startPose = BodyReach.Glide(frame, goals, limits, stance, 0, body, ends, ref glide, joints);
        bool still = startPose.Found;
        foreach (var move in body[..startPose.MoveCount])
            still &= Near(move.Translation, default) && SameTurn(move.Rotation, Quaternion.Identity);
        check("a glide starts in the animation even with joint biases and a head turn", still, "");
        var midway = BodyReach.Glide(frame, goals, limits, stance, .5f, body, ends, ref glide, joints);
        pose = Apply(idle.Rig, idle.Pose, body[..midway.MoveCount]);
        reached = frame.ToWorld(pose[head].Position + Vector3.Transform(aim.Offset, pose[head].Rotation));
        looks = Vector3.Transform(Vector3.UnitZ, pose[head].Rotation * Quaternion.Conjugate(rig.Rest[head].Rotation));
        var facing = Vector3.Normalize(Vector3.Transform(looks * root.Scale, root.Rotation));
        error = MathF.Acos(Vector3.Dot(facing, Vector3.Transform(aim.Facing, aim.Turn)));
        bool replay = midway.Found && Near(reached, ends[1].At) && Near(aim.Target - reached, midway.Remaining) &&
            Near(ends[1].Remaining, midway.Remaining) && MathF.Abs(ends[1].FacingError - error) < 1e-5f;
        foreach (int i in new[] { 0, 2 })
        {
            shoulder = pose[i == 0 ? rig.LeftShoulder : rig.RightShoulder].Position;
            tip = shoulder + Vector3.Normalize(frame.ToModel(goals[i].Target) - shoulder) * goals[i].Radius;
            replay &= Near(frame.ToWorld(tip), ends[i].At) && Near(goals[i].Target - ends[i].At, ends[i].Remaining);
        }
        check("a glide reports the head, facing and both hand misses as shown under uneven scale", replay, $"{ends[1]}");

        var savedEnds = ends.ToArray();
        var trial = glide;
        var targets = goals.ToArray();
        var shape = joints.ToArray();
        var further = BodyReach.Glide(frame, targets, limits, stance, .25f, body, ends, ref trial, shape);
        // The next search owns these buffers as soon as the call returns.
        Array.Clear(targets);
        Array.Clear(shape);
        var back = BodyReach.Glide(frame, [right], limits, stance, .25f, body, ends, ref trial, shape);
        bool retraced = back.Found && trial.Releasing && trial.GoalCount == 3 && trial.Progress == .5f &&
            ends.SequenceEqual(savedEnds) && Near(back.Hips, midway.Hips);
        // Even a second change during release must go through zero before using the latest request.
        var zero = BodyReach.Glide(frame, goals, limits, stance, .5f, body, ends, ref trial, joints);
        bool finished = trial.Releasing && trial.Progress == 0;
        var latest = BodyReach.Glide(frame, [left], limits, stance, .1f, body, ends, ref trial);
        check("a glide owns its last goals and joint turns until the animation takes over",
            further.Found && retraced && zero.Found && finished && latest.Found && !trial.Releasing &&
            trial.GoalCount == 1 && trial.Progress == .1f && Near(ends[0].At + ends[0].Remaining, left.Target) &&
            !glide.Releasing && glide.Progress == .5f, "");

        long start = GC.GetAllocatedBytesForCurrentThread();
        bool ok = true;
        for (int i = 0; i < 100; i++)
            ok &= BodyReach.BendBack(frame, [goal], moves, misses, joints) == 5 &&
                BodyReach.BendBack(frame, [left, right], moves, misses) == 5;
        long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
        check("reaching with the back allocates nothing", ok && bytes == 0, $"{bytes} B");
    }

    static void HandSteps(Action<string, bool, string> check, PosingTests.Figure idle, ReachRig rig)
    {
        var frame = new ReachFrame(rig, idle.Pose, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.BackMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[2];
        foreach (float step in new[] { .003f, .0003f })
        {
            var random = new Random(214);
            Vector3 Spot() => new(random.NextSingle() - .5f, .2f + 1.4f * random.NextSingle(), .05f + .8f * random.NextSingle());
            float worst = 0;
            string where = "";
            int half = (int)MathF.Round(.003f / step);
            int worse = 0;
            for (int i = 0; i < 2000; i++)
            {
                var a = Spot();
                var b = Spot();
                var last = Vector3.Zero;
                for (int t = -half; t <= half; t++)
                {
                    var left = new ReachGoal(ReachPoint.LeftHand, a + Vector3.UnitX * (step * t), Radius: .52f);
                    var right = new ReachGoal(ReachPoint.RightHand, b + Vector3.UnitY * (step * t), Radius: .48f);
                    int count = BodyReach.BendBack(frame, [left, right], moves, misses);
                    float l = MathF.Max(0, Vector3.Distance(left.Target, frame.Model[rig.LeftShoulder].Position) - left.Radius);
                    float r = MathF.Max(0, Vector3.Distance(right.Target, frame.Model[rig.RightShoulder].Position) - right.Radius);
                    if (misses[0].Remaining.LengthSquared() + misses[1].Remaining.LengthSquared() > l * l + r * r + 1e-6f)
                        worse++;
                    var head = frame.Model[rig.Back[0]].Position;
                    var turn = Quaternion.Identity;
                    for (int j = 0; j < count - 1; j++)
                    {
                        turn = moves[j].Rotation * turn;
                        var offset = frame.Model[moves[j + 1].Bone].Position - frame.Model[moves[j].Bone].Position;
                        head += Vector3.Transform(offset, turn);
                    }
                    float jump = Vector3.Distance(last, head);
                    if (count != 5 || t > -half && !(jump <= worst))
                    {
                        worst = count == 5 && float.IsFinite(jump) ? jump : float.PositiveInfinity;
                        where = $"{a}, {b}";
                    }
                    last = head;
                }
            }
            check($"both shoulders follow separate {1000 * step} mm steps", worst < 4 * step + .002f && worse == 0,
                $"{worst * 1000:F2} mm at {where}, {worse} worse than unbent");
        }
    }

    static void Pitch(Action<string, bool, string> check)
    {
        ReadOnlySpan<Vector3> pivots = [default, .12f * Vector3.UnitY, .25f * Vector3.UnitY];
        ReadOnlySpan<float> shares = [.4f, .35f, .25f];
        var shoulder = new Vector3(.1f, .4f, 0);
        var target = new Vector3(.1f, .25f, .6f);
        const float maximum = MathF.PI / 4;
        float pitch = BodyReach.PitchForReach(pivots, shares, Vector3.UnitX, shoulder, target, .5f, maximum);
        Vector3 Segment(float length, float turn) => new(0, length * MathF.Cos(turn), length * MathF.Sin(turn));
        float Far(float angle) => Vector3.Distance(target, .1f * Vector3.UnitX + Segment(.12f, .4f * angle) +
            Segment(.13f, .75f * angle) + Segment(.15f, angle));
        check("pitch stops at the first reach with the upper pivots carried along", pitch > 0 && pitch < maximum &&
            Far(pitch) <= .5f && Far(pitch - .001f) > .5f, $"{pitch}");
        check("no pitch for an easy reach and a bounded pitch for a far one",
            BodyReach.PitchForReach(pivots, shares, Vector3.UnitX, shoulder, target, .7f, maximum) == 0 &&
            BodyReach.PitchForReach(pivots, shares, Vector3.UnitX, shoulder, target, .1f, maximum) == maximum, "");
    }

    // Side-view choices on the recorded skeleton. Rows run from high to low, columns from near to far.
    static void Grid(Action<string, bool, string> check, PosingTests.Figure idle, ReachRig rig)
    {
        float unit = rig.Rest[rig.Body].Position.Y / .95f;
        var bounds = new ReachBounds(0, Rise: .055f);
        float[] heights = [1.55f, 1.4f, 1.35f, 1.25f, 1.15f, 1, .85f, .7f, .55f, .4f, .25f];
        float[] depths = [.08f, .12f, .16f, .2f, .25f, .3f, .4f, .5f, .6f, .7f];
        Span<ReachMove> pairMoves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> pair = stackalloc ReachMiss[2];
        foreach (bool live in new[] { false, true })
        {
            var frame = new ReachFrame(rig, live ? idle.Pose : rig.Rest, MotionTransform.Identity, unit);
            int reached = 0;
            foreach (float y in heights)
                foreach (float z in depths)
                {
                    var left = new ReachGoal(ReachPoint.LeftHand, new Vector3(.12f, y, z) * unit, Radius: .5f * unit);
                    var right = new ReachGoal(ReachPoint.RightHand, new Vector3(-.12f, y, z) * unit, Radius: .5f * unit);
                    var result = BodyReach.Solve(frame, [left, right], bounds, pairMoves, pair);
                    if (result.Found && pair[0].Remaining.Length() <= .002f * unit && pair[1].Remaining.Length() <= .002f * unit)
                        reached++;
                }
            check($"stance grid for both hands, idle {live}", reached >= (live ? 101 : 102), $"{reached} of 110 reached");
        }
        var still = new ReachPosture();
        var up = new ReachPosture(Rise: .055f);
        var half = new ReachPosture(Rise: .0275f);
        var low = new ReachPosture(Drop: .06f);
        var lower = new ReachPosture(Drop: .12f);
        var deep = new ReachPosture(Drop: .28f);
        static ReachPosture K(int milliradians) => new(Sit: MathF.Min(milliradians * .001f, 68 * MathF.PI / 180));
        ReachPosture[] hand = [
            still, still, still, still, still, still, still, still, still, still,
            still, still, still, still, still, still, still, still, still, still,
            still, still, still, still, still, still, still, still, still, still,
            K(0), still, still, still, still, still, still, still, still, still,
            K(0), still, still, still, still, still, still, still, still, still,
            K(0), still, still, still, still, still, still, still, still, K(-209),
            K(0), still, still, still, still, still, low, lower, K(0), K(-209),
            K(0), K(0), K(0), K(0), low, lower, deep, K(0), K(0), K(-209),
            K(0), K(0), K(0), K(0), K(0), K(0), K(0), K(0), K(-209), K(-209),
            K(0), K(0), K(0), K(0), K(0), K(0), K(0), K(-209), K(-209), K(-209),
            K(838), K(838), K(838), K(1187), K(1187), K(1187), K(-209), K(-209), K(-209), K(-209),
        ];
        Compare(ReachPoint.LeftHand, default, 104, 104, hand);
        Compare(ReachPoint.RightHand, default, 104, 104, hand);
        Compare(ReachPoint.HeadPoint, default, 75, 73, [
            up, up, up, up, up, up, up, up, up, up,
            half, up, up, up, up, up, up, up, up, up,
            half, half, half, up, up, up, up, up, up, up,
            still, still, still, still, still, half, up, up, up, up,
            still, still, still, still, low, still, up, up, up, up,
            K(73), K(73), K(34), still, low, low, still, still, K(-209), K(-209),
            K(304), K(304), K(264), K(174), K(49), K(-100), K(-209), K(-209), K(-209), K(-209),
            K(668), K(668), K(621), K(525), K(398), K(266), K(-21), K(-209), K(-209), K(-209),
            K(912), K(913), K(851), K(724), K(565), K(406), K(95), K(-209), K(-209), K(-209),
            K(1110), K(1110), K(1012), K(818), K(575), K(365), K(12), K(-209), K(-209), K(-209),
            K(1187), K(1187), K(1187), K(924), K(542), K(-93), K(-209), K(-209), K(-209), K(-209),
        ]);
        Compare(ReachPoint.HeadPoint, Vector3.UnitZ, 78, 77, [
            up, up, up, up, up, up, up, up, up, up,
            up, up, up, up, up, up, up, up, up, up,
            half, half, half, half, up, up, up, up, up, up,
            still, still, still, still, still, still, up, up, up, up,
            still, still, still, still, low, low, half, up, up, up,
            K(18), K(18), still, still, low, lower, still, still, still, K(-209),
            K(348), K(348), K(327), K(270), K(15), K(-197), K(-209), K(-209), K(-209), K(-209),
            K(865), K(865), K(808), K(718), K(599), K(475), K(205), K(-85), K(-209), K(-209),
            K(1140), K(1140), K(1081), K(947), K(777), K(610), K(291), K(-10), K(-209), K(-209),
            K(1187), K(1187), K(1187), K(1069), K(815), K(606), K(226), K(-82), K(-209), K(-209),
            K(1187), K(1187), K(1187), K(971), K(591), K(323), K(-42), K(-209), K(-209), K(-209),
        ]);

        void Compare(ReachPoint point, Vector3 facing, int atRest, int inIdle, ReachPosture[] expected)
        {
            bool head = point == ReachPoint.HeadPoint;
            var offset = head ? Vector3.Transform(new Vector3(0, -.034f, .09f) * unit,
                Quaternion.Conjugate(rig.Rest[rig.Back[4]].Rotation)) : default;
            Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
            Span<ReachMiss> misses = stackalloc ReachMiss[1];
            foreach (bool live in new[] { false, true })
            {
                var frame = new ReachFrame(rig, live ? idle.Pose : rig.Rest, MotionTransform.Identity, unit);
                int i = 0, wrong = 0, recovered = 0, lost = 0, reached = 0;
                string first = "";
                foreach (float y in heights)
                    foreach (float z in depths)
                    {
                        var goal = new ReachGoal(point, new Vector3(0, y, z) * unit, offset, facing, Radius: head ? 0 : .5f * unit);
                        var want = expected[i++];
                        if (want.Sit != null)
                            want = want with { KneeAhead = MathF.Min(.12f, z - .02f) };
                        var result = BodyReach.Solve(frame, [goal], bounds, moves, misses);
                        float reach = (head ? .03f : .002f) * unit;
                        if (result.Found && result.Remaining.Length() <= reach)
                            reached++;
                        // Only the two farthest goals on the top row and the last on the next four rows missed.
                        if (!head && i is not (9 or 10 or 20 or 30 or 40 or 50) &&
                            !(result.Found && result.Remaining.Length() <= reach))
                            lost++;
                        if (result.Next.Posture is { } got && got.Drop == want.Drop && got.Rise == want.Rise &&
                            got.Sit.HasValue == want.Sit.HasValue && MathF.Abs((got.Sit ?? 0) - (want.Sit ?? 0)) < .002f &&
                            MathF.Abs(got.KneeAhead - want.KneeAhead) < .0001f)
                            continue;

                        var same = BodyReach.SolvePosture(frame, [goal], bounds, want, moves, misses);
                        if (result.Found && same.Found && same.Remaining.Length() > reach && result.Remaining.Length() <= reach)
                            recovered++;
                        else if (++wrong == 1)
                            first = $"at {y} by {z} expected {want}, got {result.Next.Posture}";
                    }
                // Each head grid includes close targets the side view alone leaves out of reach.
                check($"stance grid for {point}, facing {facing.Z}, idle {live}",
                    i == expected.Length && reached >= (live ? inIdle : atRest) && wrong == 0 && lost == 0 && (!head || recovered > 0),
                    $"{reached} of {i} reached, {wrong} wrong, {lost} lost, {recovered} misses recovered. {first}");
            }
        }
    }

    static void Choices(Action<string, bool, string> check)
    {
        // Recorded side views, in order of decreasing target height. Negative drop means tiptoe.
        Choices(check, .95f, 1, .085f, [
            (0, null, 0, 4.541f), (0, null, 0, 6.589f), (0, null, 0, 0),
            (.060f, null, 0, .904f), (.060f, null, 0, 2.033f), (0, null, 0, 0),
            (0, -.091f, .120f, .835f), (0, -.209f, .120f, 1.168f), (0, null, 0, .086f),
            (0, .510f, .120f, 1.885f), (0, .546f, .120f, 2.810f), (.200f, null, 0, 1.172f),
            (0, .519f, .120f, 3.720f), (0, .584f, .120f, 3.967f), (0, .419f, .120f, 2.096f),
            (0, .377f, .120f, 7.259f), (0, -.096f, .120f, 6.529f), (0, 1.187f, .120f, 3.576f),
            (-.055f, null, 0, 5.863f), (-.055f, null, 0, 1.794f), (0, null, 0, 5.885f),
            (0, 1.012f, .460f, 1.479f), (0, 1.187f, .700f, 1.251f), (0, 1.187f, .560f, 14.177f),
            (0, 1.187f, .120f, 23.214f),
        ]);
        Choices(check, 1.04f, .9f, .09f, [
            (0, null, 0, 3.743f), (0, null, 0, 5.458f), (0, null, 0, 0),
            (.060f, null, 0, 1.179f), (.060f, null, 0, 2.338f), (0, null, 0, 0),
            (0, -.132f, .120f, .822f), (0, -.209f, .120f, 1.016f), (0, null, 0, .193f),
            (0, .396f, .120f, 2.002f), (0, .414f, .120f, 2.918f), (.280f, null, 0, 1.392f),
            (0, .281f, .120f, 4.030f), (0, .291f, .120f, 4.265f), (0, .419f, .120f, 2.116f),
            (0, .474f, .120f, 10.006f), (0, .237f, .120f, 9.549f), (0, 1.187f, .120f, 4.218f),
            (-.055f, null, 0, 4.362f), (-.028f, null, 0, 1.062f), (0, null, 0, 8.075f),
            (0, .942f, .460f, .975f), (0, 1.012f, .700f, 1.493f), (0, 1.187f, .560f, 11.681f),
            (0, 1.187f, .410f, 22.652f),
        ]);
        Choices(check, .84f, 1.08f, .08f, [
            (0, null, 0, 6.693f), (0, null, 0, 8.823f), (0, null, 0, 0),
            (0, null, 0, .509f), (0, null, 0, 1.735f), (0, null, 0, 0),
            (0, -.182f, .120f, .819f), (0, -.209f, .120f, .993f), (0, null, 0, .008f),
            (0, .623f, .120f, 1.739f), (0, .680f, .120f, 2.698f), (.120f, null, 0, .866f),
            (0, .894f, .120f, 3.155f), (0, .886f, .120f, 3.732f), (0, .419f, .120f, 2.032f),
            (0, .349f, .120f, 5.043f), (0, .231f, .120f, 4.715f), (0, 1.187f, .120f, 3.195f),
            (-.055f, null, 0, 8.703f), (-.055f, null, 0, 5.723f), (0, null, 0, 5.239f),
            (0, 1.148f, .455f, .864f), (0, 1.187f, .700f, 2.474f), (0, 1.012f, .120f, 15.462f),
            (0, 1.187f, .120f, 22.984f),
        ]);
    }

    static void Choices(Action<string, bool, string> check, float height, float back, float width,
        (float Drop, float? Sit, float Knees, float Cost)[] expected)
    {
        RigBone Joint(string name, short parent) => new(name, parent, MotionTransform.Identity);
        var skeleton = new PoseRig("side view", [
            .. ShortRig().Bones,
            Joint("j_sebo_a", 0), Joint("j_sebo_b", 10), Joint("j_sebo_c", 11), Joint("j_kubi", 12), Joint("j_kao", 13),
            Joint("j_ude_a_l", 12), Joint("j_ude_a_r", 12),
        ]);
        var rig = ReachRig.Prepare(skeleton);
        var model = rig.Rest.ToArray();
        void Put(int i, Vector3 at) => model[i] = MotionTransform.Identity with { Position = at };
        Put(rig.Body, new(0, height, 0));
        Put(rig.Hips, new(0, height, 0));
        foreach (var (leg, x) in new[] { (rig.Left, width), (rig.Right, -width) })
        {
            Put(leg.Thigh, new(x, height - .07f, .005f));
            Put(leg.Knee, new(x, .47f * height / .95f, .015f));
            Put(leg.Ankle, new(x, .075f, -.02f));
            Put(leg.Toe, new(x, .02f, .095f));
        }
        var p = model[rig.Body].Position;
        Put(10, p + new Vector3(0, .04f, -.005f));
        Put(11, p += new Vector3(0, .14f, -.01f) * back);
        Put(12, p += new Vector3(0, .13f, -.015f) * back);
        Put(13, p += new Vector3(0, .18f, -.005f) * back);
        Put(14, p += new Vector3(0, .08f, .025f) * back);
        // The side cases put the shoulder at the same endpoint as the head marker.
        Vector3 offset = new(0, -.034f, .09f);
        Put(15, p + offset);
        Put(16, p + offset);
        // These are also the lengths and offsets the chooser sees at rest.
        skeleton = new(skeleton.Name, [.. skeleton.Bones.Select((b, n) => b with {
            Reference = b.Parent < 0 ? model[n] : ReachMath.Relative(model[b.Parent], model[n]),
        })]);
        rig = ReachRig.Prepare(skeleton);
        var bias = new BackJoint[5];
        int j = 0;
        foreach (var (turn, room) in new[] { (14, 25), (-16, 5), (19, 5), (-16, 0), (-46, 0) })
            bias[j++] = new(room * MathF.PI / 180, Quaternion.CreateFromAxisAngle(Vector3.UnitX, turn * MathF.PI / 180));
        int i = 0;
        foreach (float y in new[] { 1.5f, 1.25f, 1, .7f, .4f, .1f })
        {
            One(.3f, y);
            One(.35f, y, Vector3.UnitZ);
            One(.45f, y, hand: true);
        }
        foreach (float y in new[] { 1.62f, 1.55f })
            One(.12f, y, new(0, .3f, .95f), rise: .055f);
        One(.3f, 1, locked: true);
        foreach (var (z, y) in new[] { (.35f, .85f), (.6f, .8f), (.45f, .6f), (.3f, .3f) })
            One(z, y, Vector3.UnitZ, shaped: true);
        if (height == .95f)
        {
            CloserKnees(check, new ReachFrame(rig, model, MotionTransform.Identity), offset);
            Retention(check, skeleton, rig, model);
            FromStanding(check, skeleton, rig, model);
            Redirect(check, skeleton, rig, model);
            Glide(check, skeleton, rig, model);
            PastUpright(check, skeleton, rig, model);
            KneeWidths(check, skeleton, rig, model);
        }

        void One(float z, float y, Vector3 facing = default, bool hand = false, float rise = 0, bool locked = false, bool shaped = false)
        {
            var frame = new ReachFrame(rig, model, MotionTransform.Identity);
            var goal = hand ? new ReachGoal(ReachPoint.LeftHand, new(0, y, z), Radius: .5f) :
                new ReachGoal(ReachPoint.HeadPoint, new(0, y, z), offset, facing);
            var bounds = locked ? new ReachBounds(0, Drop: 0, Sit: null) : shaped ?
                new ReachBounds(0, Spread: .27f, KneeAhead: MathF.Min(z + .11f, .7f), PreferredSit: 58 * MathF.PI / 180, FromBelow: true) :
                new ReachBounds(0, Rise: rise);
            Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
            Span<ReachMiss> misses = stackalloc ReachMiss[1];
            var result = BodyReach.Solve(frame, [goal], bounds, moves, misses, joints: shaped ? bias : []);
            var pose = Apply(skeleton, model, moves[..result.MoveCount]);
            var chosen = result.Next.Posture.GetValueOrDefault();
            var was = expected[i++];
            var point = pose[14].Position + Vector3.Transform(offset, pose[14].Rotation);
            bool matches = hand ? MathF.Abs(MathF.Max(0, Vector3.Distance(pose[15].Position, goal.Target) - .5f) -
                misses[0].Remaining.Length()) < 1e-5f : Near(point, misses[0].At);
            var carry = Quaternion.CreateFromAxisAngle(Vector3.UnitX, result.Hinge);
            matches &= Near(pose[10].Position, pose[rig.Body].Position + Vector3.Transform(model[10].Position - model[rig.Body].Position, carry));
            if (chosen.Sit != null)
            {
                matches &= SameTurn(pose[rig.Body].Rotation, carry) && SameTurn(pose[rig.Hips].Rotation, carry);
                foreach (var leg in new[] { rig.Left, rig.Right })
                    matches &= Near(pose[leg.Thigh].Position, result.Hips +
                        Vector3.Transform(model[leg.Thigh].Position - model[rig.Body].Position, carry)) &&
                        MathF.Abs(pose[leg.Knee].Position.Y - bounds.KneeHeight) < 1e-5f &&
                        MathF.Abs(pose[leg.Ankle].Position.Y - bounds.AnkleHeight) < 1e-5f;
            }
            if (i == 13)
                matches &= result.Hinge > .35f;
            if (shaped)
                matches &= result.Hinge == 0;
            Span<ReachMove> again = stackalloc ReachMove[BodyReach.MaxMoves];
            Span<ReachMiss> ends = stackalloc ReachMiss[1];
            var one = BodyReach.SolvePosture(frame, [goal], bounds, chosen, again, ends, joints: shaped ? bias : []);
            matches &= one.Next.Posture == null && one.Cost == 0 && result.Hinge == one.Hinge &&
                moves[..result.MoveCount].SequenceEqual(again[..one.MoveCount]) && misses.SequenceEqual(ends);
            check($"choice at height {height}, case {i}", result.Found && matches &&
                Near(result.Hips, pose[rig.Body].Position) && Near(goal.Target - misses[0].At, result.Remaining) &&
                MathF.Abs(chosen.Drop - chosen.Rise - was.Drop) < .001f && chosen.Sit.HasValue == was.Sit.HasValue &&
                MathF.Abs((chosen.Sit ?? 0) - (was.Sit ?? 0)) < .002f && MathF.Abs(chosen.KneeAhead - was.Knees) < .001f &&
                MathF.Abs(result.Cost - was.Cost) < .003f,
                $"was {was}, now {chosen}, cost {result.Cost:F4}, replay {matches}");
        }
    }

    static void KneeWidths(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        const float unit = 1.25f;
        var left = rig.Left;
        var right = rig.Right;
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
        foreach (var (lift, degrees) in new[] { (0f, 0), (.04f, 0), (0f, 25) })
        {
            var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, degrees * MathF.PI / 180);
            var start = Apply(skeleton, model, [
                new(rig.Body, new(.03f, 0, 0), Quaternion.Identity),
                new(left.Thigh, lift * Vector3.UnitY, turn), new(right.Thigh, default, Quaternion.Conjugate(turn)),
            ]);
            for (int i = 0; i < start.Length; i++)
                start[i] = start[i] with { Position = start[i].Position * unit };
            var frame = new ReachFrame(rig, start, MotionTransform.Identity, unit);
            foreach (var (sit, width) in new[] { (0f, .185f), (68 * MathF.PI / 180, .265f) })
            {
                var target = new KneelTarget(0, sit, .12f);
                var plain = BodyReach.Kneel(frame, target, moves);
                if (lift > 0 && sit == 0)
                {
                    // Upright without a width, the lower hip spends all its spare length sideways.
                    var hip = start[right.Thigh].Position;
                    var upper = start[right.Knee].Position - hip;
                    float h = moves[0].Translation.Y - (target.KneeHeight * unit - hip.Y);
                    float side = MathF.Sqrt((upper.Length() - h) * (upper.Length() + h));
                    var turnOut = TwoBone.Between(upper, new(-side, -h, 0));
                    check("without a width the lower hip still turns its knee out", plain.Found && moves[4].Rotation == turnOut, "");
                    var far = BodyReach.Kneel(frame, target with { HipY = plain.Hips.Y, KneeWidth = 2 }, moves);
                    var kept = Apply(skeleton, start, moves[..far.MoveCount]);
                    check("an unreachable width keeps the given hip height and uses the whole reach", far.Found &&
                        Near(plain.Hips, far.Hips) && MathF.Abs(hip.X - kept[right.Knee].Position.X - side) < .00001f, "");
                }
                var result = BodyReach.Kneel(frame, target with { KneeWidth = width }, moves);
                var pose = Apply(skeleton, start, moves[..result.MoveCount]);
                var a = pose[left.Knee].Position / unit;
                var b = pose[right.Knee].Position / unit;
                float centre = (start[left.Thigh].Position.X + start[right.Thigh].Position.X) / (2 * unit);
                bool ok = plain.Found && result.Found && MathF.Abs(a.X - b.X - width) <= .005f &&
                    MathF.Abs(.5f * (a.X + b.X) - centre) < .00001f && MathF.Abs(a.Y - .055f) <= .002f &&
                    MathF.Abs(b.Y - .055f) <= .002f && (lift == 0 ? MathF.Abs(a.Z - b.Z) < .001f : b.Z > a.Z + .01f) &&
                    result.Hips.X == plain.Hips.X && result.Hips.Z == plain.Hips.Z && MathF.Abs(result.Hips.Y - plain.Hips.Y) < .002f * unit;
                foreach (var leg in new[] { left, right })
                {
                    var ankle = pose[leg.Ankle].Position;
                    var toe = pose[leg.Toe].Position;
                    ok &= ankle.Z < pose[leg.Knee].Position.Z && toe.Z < ankle.Z && toe.Y >= 0;
                }
                check($"{width * 1000} mm across the knees, hip lift {lift}, toes out {degrees} degrees", ok,
                    $"{(a.X - b.X) * 1000:F2} mm, heights {a.Y * 1000:F2} and {b.Y * 1000:F2} mm, hips {result.Hips}");
            }
            if (lift > 0)
                WidthGlide(check, skeleton, rig, start, unit);
        }

        // Sweep past the reach of an upright thigh and back while the hips sway over four seconds.
        var last = model;
        var idle = model;
        float worst = 0, widest = 0;
        for (int i = 0; i <= 240; i++)
        {
            float sway = .02f * MathF.Sin(MathF.Tau * i / 240);
            var start = Apply(skeleton, model, [new(rig.Body, sway * Vector3.UnitX, Quaternion.Identity)]);
            var frame = new ReachFrame(rig, start, MotionTransform.Identity);
            float width = .185f + .18f * (1 - Math.Abs(120 - i) / 120f);
            var result = BodyReach.Kneel(frame, new(0, 0, .12f, KneeWidth: width), moves);
            if (!result.Found)
                throw new InvalidDataException($"No kneel at width {width}");
            var pose = Apply(skeleton, start, moves);
            widest = MathF.Max(widest, pose[left.Knee].Position.X - pose[right.Knee].Position.X);
            if (i > 0)
                for (int j = 0; j < pose.Length; j++)
                    worst = MathF.Max(worst, Vector3.Distance(last[j].Position, pose[j].Position) -
                        Vector3.Distance(idle[j].Position, start[j].Position));
            last = pose;
            idle = start;
        }
        check("a swaying kneel takes as much width as fits", widest > .24f && widest < .26f && worst <= .003f,
            $"widest {widest * 1000:F2} mm, largest extra step {worst * 1000:F2} mm");
    }

    public static void LevelKnees(PoseRig skeleton, ReachRig rig, MotionTransform[][] poses, float unit,
        Action<string, bool, string> check)
    {
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        var target = new KneelTarget(0, 0, .12f, KneeWidth: .185f, LevelHips: 1);
        ReadOnlySpan<int> upper = [rig.Back[2], rig.Back[4], rig.LeftShoulder, rig.RightShoulder];
        float depth = 0, shift = 0, width = 0;
        bool held = poses.Length > 0;
        foreach (var model in poses)
        {
            var frame = new ReachFrame(rig, model, MotionTransform.Identity, unit);
            var result = BodyReach.Kneel(frame, target, moves);
            var pose = Apply(skeleton, model, moves[..result.MoveCount]);
            var left = pose[rig.Left.Knee].Position;
            var right = pose[rig.Right.Knee].Position;
            depth = MathF.Max(depth, MathF.Abs(left.Z - right.Z));
            width = MathF.Max(width, MathF.Abs(left.X - right.X - .185f * unit));
            held &= result.Found && MathF.Abs(left.Y - .055f * unit) < 1e-5f && MathF.Abs(right.Y - .055f * unit) < 1e-5f &&
                MathF.Abs(pose[rig.Left.Thigh].Position.Y - pose[rig.Right.Thigh].Position.Y) < 1e-5f;
            foreach (int i in upper)
            {
                held &= SameTurn(pose[i].Rotation, model[i].Rotation);
                shift = MathF.Max(shift, Vector3.Distance(pose[i].Position - result.Hips,
                    model[i].Position - model[rig.Body].Position));
            }
        }
        check($"body: {skeleton.Name} upright with level hips", held && depth < .04f && shift < .015f && width < .005f,
            $"knees {1000 * depth:F2} mm apart in depth, width off {1000 * width:F2} mm, upper body moved {1000 * shift:F2} mm");
    }

    static void LevelHips(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        var poses = new MotionTransform[201][];
        for (int i = 0; i < poses.Length; i++)
        {
            float sway = MathF.Sin(i * MathF.Tau / 200);
            var turn = Quaternion.CreateFromYawPitchRoll(.32f * sway, .08f, .22f + .035f * sway);
            poses[i] = Apply(skeleton, rig.Rest, [new(rig.Body, .02f * sway * Vector3.UnitX, Quaternion.Identity),
                new(rig.Hips, default, turn)]);
        }
        BodyReachMotion.Level(skeleton, rig, poses, check);

        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        float worst = 0;
        var last = Vector3.Zero;
        foreach (var idle in poses)
        {
            var moving = new ReachFrame(rig, idle, MotionTransform.Identity);
            var half = BodyReach.Kneel(moving, new(0, 0, .12f, KneeWidth: .185f, LevelHips: .5f), moves);
            var now = Apply(skeleton, idle, moves[..half.MoveCount]);
            var across = idle[rig.Left.Thigh].Position - idle[rig.Right.Thigh].Position;
            var expected = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -.5f * MathF.Atan2(across.Y, across.X));
            if (!half.Found || !SameTurn(moves[0].Rotation, expected))
                throw new InvalidDataException("Lost half the hip tilt");
            var knee = now[rig.Right.Knee].Position;
            if (last != default)
                worst = MathF.Max(worst, Vector3.Distance(last, knee));
            last = knee;
        }
        check("body: a partly level knee stays on its side as the hips trade the lead", worst < .04f,
            $"largest step {1000 * worst:F2} mm");

        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        var target = new KneelTarget(0, 0, .12f, LevelHips: 1);
        var end = BodyReach.Kneel(frame, target, moves);
        var level = Apply(skeleton, model, moves[..end.MoveCount]);
        var span = level[rig.Left.Thigh].Position - level[rig.Right.Thigh].Position;
        var bounds = new ReachBounds(0, LevelHips: 1);
        ReadOnlySpan<ReachGoal> hips = [new(ReachPoint.Hips, end.Hips)];
        var choice = BodyReach.Solve(frame, hips, bounds, moves, misses);
        var pose = choice.Next.Posture.GetValueOrDefault();
        var kept = BodyReach.Solve(frame, hips, bounds, moves, misses, choice.Next);
        var replay = BodyReach.SolvePosture(frame, hips, new(0), pose, moves, misses);
        check("body: a chosen kneel keeps level hips without a width", end.Found && MathF.Abs(span.Y) < 1e-5f &&
            MathF.Abs(level[rig.Left.Knee].Position.X - level[rig.Right.Knee].Position.X - span.X) < .002f &&
            pose.LevelHips == 1 && kept.Next.Posture == pose && Near(replay.Hips, end.Hips) &&
            replay.MoveCount == BodyReach.LegMoves + 3, $"{pose}");

        const float hinge = .47f;
        ReadOnlySpan<ReachGoal> head = [new(ReachPoint.HeadPoint, new(0, .8f, .5f))];
        Span<BackJoint> held = stackalloc BackJoint[BodyReach.BackMoves];
        held.Clear();
        var full = BodyReach.SolvePosture(frame, head, bounds, pose, moves, misses, joints: held, hinge: hinge);
        var bowed = Apply(skeleton, model, moves[..full.MoveCount]);
        var forward = Quaternion.CreateFromAxisAngle(Vector3.UnitX, hinge);
        check("body: the back gives up just the roll, even with no bend left", full.Found && full.Hinge == hinge &&
            SameTurn(bowed[rig.Back[2]].Rotation, forward * model[rig.Back[2]].Rotation) &&
            Near(misses[0].At, bowed[rig.Back[4]].Position) &&
            MathF.Abs(bowed[rig.Left.Thigh].Position.Y - bowed[rig.Right.Thigh].Position.Y) < 1e-5f &&
            moves.Slice(BodyReach.LegMoves, 3).ToArray().All(m => m.Rotation != Quaternion.Identity), "");
        var glide = default(ReachGlide);
        held[0] = new(0, forward);
        var step = BodyReach.Glide(frame, head, bounds, pose, .5f, moves, misses, ref glide, held);
        var midway = Apply(skeleton, model, moves[..step.MoveCount]);
        var halfBow = Quaternion.CreateFromAxisAngle(Vector3.UnitX, hinge / 2);
        check("body: at touchdown the hips are level and the bow is halfway there", step.Found &&
            SameTurn(midway[rig.Back[2]].Rotation, halfBow * model[rig.Back[2]].Rotation) &&
            Near(misses[0].At, midway[rig.Back[4]].Position) &&
            MathF.Abs(midway[rig.Left.Thigh].Position.Y - midway[rig.Right.Thigh].Position.Y) < 1e-5f, "");
        var saved = moves.ToArray();
        check("body: bad levelling or too little room for the back writes nothing",
            !BodyReach.Kneel(frame, target with { LevelHips = float.NaN }, moves).Found &&
            !BodyReach.Kneel(frame, target, moves[..BodyReach.LegMoves]).Found &&
            !BodyReach.Solve(frame, hips, bounds with { LevelHips = 1.01f }, moves, misses).Found &&
            !BodyReach.SolvePosture(frame, hips, bounds, pose with { LevelHips = -.1f }, moves, misses).Found &&
            moves.SequenceEqual(saved), "");
        var shown = default(ReachGlide);
        bool ok = true;
        long start = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i <= 100; i++)
            ok &= BodyReach.Kneel(frame, target with { Transfer = i / 100f }, moves).Found &&
                BodyReach.Solve(frame, hips, bounds, moves, misses, choice.Next).Found &&
                BodyReach.SolvePosture(frame, head, bounds, pose, moves, misses, transfer: i / 100f).Found &&
                BodyReach.Glide(frame, head, bounds, pose, .01f, moves, misses, ref shown).Found;
        long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
        check("body: levelling through a transfer allocates nothing", ok && bytes == 0, $"{bytes} B");
    }

    static void WidthGlide(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model, float unit)
    {
        var frame = new ReachFrame(rig, model, MotionTransform.Identity, unit);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[3];
        foreach (var (sit, width) in new[] { (0f, .185f), (68 * MathF.PI / 180, .265f), (-12 * MathF.PI / 180, .185f) })
        {
            var bounds = new ReachBounds(0, KneeStop: .5f, KneeWidth: width);
            var end = BodyReach.Kneel(frame, new(0, sit, .12f, KneeWidth: width), moves);
            ReadOnlySpan<ReachGoal> goals = [new(ReachPoint.Hips, end.Hips)];
            var choice = BodyReach.Solve(frame, goals, bounds, moves, misses);
            var pose = choice.Next.Posture.GetValueOrDefault();
            var kept = BodyReach.Solve(frame, goals, bounds, moves, misses, choice.Next);
            var full = BodyReach.SolvePosture(frame, goals, bounds, pose with { KneeWidth = null }, moves, misses);
            var expected = Apply(skeleton, model, moves[..full.MoveCount]);
            bool held = end.Found && choice.Found && pose.Sit != null && pose.KneeWidth == width &&
                kept.Next.Posture == pose && full.Found && Near(full.Hips, choice.Hips);
            if (sit == 0)
            {
                var limit = BodyReach.SolvePosture(frame, goals, bounds with { KneeStop = .12f }, pose, moves, misses);
                var stopped = Apply(skeleton, model, moves[..limit.MoveCount]);
                check("the farther knee respects an explicit stop", limit.Found &&
                    MathF.Abs(stopped[rig.Right.Knee].Position.Z - .12f * unit) < .00001f, "");
            }
            var shown = default(ReachGlide);
            var last = model;
            float worst = 0;
            // 200 frames each way and a second at full reach. The chosen posture carries the width.
            for (int i = 0; i <= 460; i++)
            {
                var step = BodyReach.Glide(frame, i > 260 ? [] : goals, new(0), pose, i == 0 ? 0 : .005f,
                    moves, misses, ref shown);
                var now = Apply(skeleton, model, moves[..step.MoveCount]);
                held &= step.Found && shown.Posture == pose;
                if (shown.Progress >= .5f)
                    held &= MathF.Abs(now[rig.Left.Knee].Position.Y - bounds.KneeHeight * unit) < .002f &&
                        MathF.Abs(now[rig.Right.Knee].Position.Y - bounds.KneeHeight * unit) < .002f &&
                        now[rig.Left.Toe].Position.Y >= -.00001f && now[rig.Right.Toe].Position.Y >= -.00001f;
                for (int j = 0; j < now.Length; j++)
                {
                    worst = MathF.Max(worst, Vector3.Distance(now[j].Position, last[j].Position));
                    if (i is >= 200 and <= 260)
                        held &= Near(now[j].Position, expected[j].Position);
                    if (i == 460)
                        held &= Near(now[j].Position, model[j].Position);
                }
                if (i == 200)
                    held &= MathF.Abs((now[rig.Left.Knee].Position.X - now[rig.Right.Knee].Position.X) / unit - width) <= .005f;
                last = now;
            }
            check($"choose, hold and release a kneel {width * 1000} mm wide at {sit:F2} radians, 60 fps", held && worst <= .04f,
                $"{pose}, largest step {worst * 1000:F2} mm");
        }
    }

    static void FromStanding(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        var bounds = new ReachBounds(0);
        ReadOnlySpan<ReachGoal> goals = [new(ReachPoint.HeadPoint, new(0, .4f, .3f), new(0, -.034f, .09f))];
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        var choice = BodyReach.Solve(frame, goals, bounds, moves, misses);
        if (choice.Next.Posture is not { } destination)
        {
            check("choose a destination for the glide", false, "");
            return;
        }
        var shown = default(ReachGlide);
        var end = Apply(skeleton, model, moves[..choice.MoveCount]);
        var last = model;
        bool matches = destination.Sit != null && choice.Hinge > .35f;
        float worst = 0;
        int at = 0;
        for (int i = 0; i <= 600; i++)
        {
            // Go all the way and back, then break off at touchdown.
            float t = (i <= 400 ? 200 - Math.Abs(200 - i) : 100 - Math.Abs(500 - i)) / 200f;
            bool release = i is > 200 and <= 400 or > 500;
            var step = BodyReach.Glide(frame, release ? [] : goals, bounds, destination, i == 0 ? 0 : .005f,
                moves, misses, ref shown);
            var pose = Apply(skeleton, model, moves[..step.MoveCount]);
            var head = pose[rig.Back[4]];
            matches &= step.Found && step.Next.Posture == null && step.Cost == 0 &&
                MathF.Abs(shown.Progress - t) < 1e-5f && shown.Releasing == release &&
                Near(head.Position + Vector3.Transform(goals[0].Offset, head.Rotation), misses[0].At) &&
                Near(goals[0].Target - misses[0].At, step.Remaining);
            for (int j = 0; j < pose.Length; j++)
            {
                if (t == 0 || t == 1)
                {
                    var expected = t == 0 ? model[j] : end[j];
                    matches &= Near(pose[j].Position, expected.Position) && SameTurn(pose[j].Rotation, expected.Rotation);
                }
                float distance = Vector3.Distance(last[j].Position, pose[j].Position);
                if (distance > worst)
                {
                    worst = distance;
                    at = i;
                }
            }
            last = pose;
        }
        check("the glide starts and finishes in the animation, even on an early return", matches && worst < .02f,
            $"replay {matches}, largest step {1000 * worst:F2} mm at {at}");

        var wall = bounds with { Surface = new(-Vector3.UnitZ, .2f) };
        var clear = BodyReach.Glide(frame, goals, wall, destination, 1, moves, misses, ref shown);
        var saved = moves.ToArray();
        var old = misses[0];
        check("a blocked touchdown or invalid glide leaves the state and buffers alone", clear.Found &&
            !BodyReach.Glide(frame, [], wall, destination, .5f, moves, misses, ref shown).Found &&
            !BodyReach.Glide(frame, goals, bounds, destination, float.NaN, moves, misses, ref shown).Found &&
            !BodyReach.Glide(frame, goals, bounds, destination, 1.1f, moves, misses, ref shown).Found &&
            !BodyReach.Glide(frame, goals, bounds, destination, .5f, moves[..BodyReach.LegMoves], misses, ref shown).Found &&
            !BodyReach.Glide(frame, [], bounds, destination, .5f, moves, [], ref shown).Found &&
            shown.Progress == 1 && !shown.Releasing && moves.SequenceEqual(saved) && misses[0] == old, "");

        bool solved = true;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++)
            solved &= BodyReach.Glide(frame, i < 50 ? [] : goals, bounds, destination, .02f, moves, misses, ref shown).Found;
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check("gliding in both directions allocates nothing", solved && shown.Progress == 1 && bytes == 0, $"{bytes} B");
    }

    static void Redirect(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        var bounds = new ReachBounds(0);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[3];
        var low = new ReachGoal(ReachPoint.HeadPoint, new(0, .4f, .3f), new(0, -.034f, .09f));
        var high = low with { Target = new(0, 1.25f, .3f) };
        var shown = default(ReachGlide);
        var previous = default(ReachState);
        var poles = default(ReachState);
        var last = model;
        var distances = new float[3];
        bool matches = true;
        ReachPosture destination = default;
        for (int tick = 0; tick <= 1001; tick++)
        {
            // Interrupt a kneel halfway, change back at full reach, then lose the goal.
            ReadOnlySpan<ReachGoal> goals = tick > 800 ? [] : [tick is > 100 and <= 400 ? high : low];
            bool choose = tick is 0 or 101 or 401;
            bool firstFrame = tick == 0;
            if (choose && !goals.IsEmpty)
            {
                var choice = BodyReach.Solve(frame, goals, bounds, moves, misses, previous);
                if (choice.Next.Posture is not { } wanted)
                    throw new InvalidDataException($"No choice at {tick}");
                destination = wanted;
                previous = choice.Next;
                matches &= tick == 101 ? wanted.Drop > 0 : wanted.Sit != null;
            }
            if (goals.IsEmpty && shown.Progress == 0)
            {
                matches &= tick == 1001;
                break;
            }
            var step = BodyReach.Glide(frame, goals, bounds, destination, firstFrame ? 0 : .005f, moves, misses, ref shown);
            if (!step.Found || tick > 1000)
                throw new InvalidDataException($"Glide failed to finish at {tick}");
            float t = tick <= 200 ? (100 - Math.Abs(100 - tick)) / 200f :
                (200 - Math.Abs(200 - (tick - 200) % 400)) / 200f;
            bool release = tick is > 100 and <= 200 or > 400 and <= 600 or > 800;
            var active = tick is > 200 and <= 600 ? high : low;
            matches &= MathF.Abs(shown.Progress - t) < 1e-5f && shown.Releasing == release &&
                shown.GoalCount == 1 && Near(active.Target - misses[0].At, step.Remaining);
            var pose = Apply(skeleton, model, moves[..step.MoveCount]);
            var end = model;
            if (t == 1)
            {
                // The knees have followed the glide since the preview chose this posture.
                var full = BodyReach.SolvePosture(frame, goals, bounds, destination, moves, misses, poles);
                matches &= full.Found;
                end = Apply(skeleton, model, moves[..full.MoveCount]);
            }
            int part = tick <= 400 ? 0 : tick <= 800 ? 1 : 2;
            for (int j = 0; j < pose.Length; j++)
            {
                distances[part] = MathF.Max(distances[part], Vector3.Distance(last[j].Position, pose[j].Position));
                if (t == 0 || t == 1)
                    matches &= Near(pose[j].Position, end[j].Position);
            }
            poles = step.Next;
            last = pose;
        }
        check("change the glide halfway, at full reach and on losing the goal", matches && distances.Max() < .02f,
            $"complete {matches}, largest steps {string.Join(", ", distances.Select(d => $"{d * 1000:F2} mm"))}");
    }

    static void Glide(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        var bounds = new ReachBounds(0);
        var goal = new ReachGoal(ReachPoint.HeadPoint, new(0, .4f, .3f), new(0, -.034f, .09f));
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        var choice = BodyReach.Solve(frame, [goal], bounds, moves, misses);
        var kneel = choice.Next.Posture.GetValueOrDefault() with { Drop = .2f };
        var squat = BodyReach.SolvePosture(frame, [goal], bounds, new(Drop: kneel.Drop), moves, misses);
        var last = Apply(skeleton, model, moves[..squat.MoveCount]);
        var state = squat.Next;
        bool held = squat.Found && kneel.Sit != null && choice.Hinge > .35f;
        float worst = 0;
        int at = 0;
        for (int i = 0; i <= 400; i++)
        {
            float t = (200 - Math.Abs(200 - i)) / 200f;
            float hinge = choice.Hinge * t * t;
            var shown = BodyReach.SolvePosture(frame, [goal], bounds, kneel, moves, misses, state, transfer: t, hinge: hinge);
            var pose = Apply(skeleton, model, moves[..shown.MoveCount]);
            var head = pose[rig.Back[4]];
            held &= shown.Found && shown.Next.Posture == null && shown.Hinge == hinge &&
                SameTurn(pose[rig.Hips].Rotation, Quaternion.CreateFromAxisAngle(Vector3.UnitX, hinge)) &&
                Near(head.Position + Vector3.Transform(goal.Offset, head.Rotation), misses[0].At) &&
                Near(goal.Target - misses[0].At, shown.Remaining) && Near(shown.Hips, pose[rig.Body].Position);
            if (t <= .5f)
                held &= Planted(rig.Left, model, pose) && Planted(rig.Right, model, pose);
            if (t >= .5f)
                held &= MathF.Abs(pose[rig.Left.Knee].Position.Y - bounds.KneeHeight) < 1e-5f &&
                    MathF.Abs(pose[rig.Right.Knee].Position.Y - bounds.KneeHeight) < 1e-5f;
            if (t == 0 || t == 1)
                held &= Near(shown.Hips, t == 0 ? squat.Hips : choice.Hips) &&
                    Near(shown.Remaining, t == 0 ? squat.Remaining : choice.Remaining);
            for (int j = 0; j < pose.Length; j++)
            {
                float step = Vector3.Distance(last[j].Position, pose[j].Position);
                if (step > worst)
                {
                    worst = step;
                    at = i;
                }
            }
            state = shown.Next;
            last = pose;
        }
        check("glide from a squat to the chosen kneel and back with a caller-timed hinge", held && worst < .02f,
            $"held {held}, largest step {1000 * worst:F2} mm at {at}");

        var saved = moves.ToArray();
        var old = misses[0];
        check("an invalid or blocked prescribed pose leaves both buffers alone",
            !BodyReach.SolvePosture(frame, [goal], bounds, kneel, moves, misses, transfer: 1.1f).Found &&
            !BodyReach.SolvePosture(frame, [goal], bounds, kneel, moves, misses, hinge: float.NaN).Found &&
            !BodyReach.SolvePosture(frame, [goal], bounds with { Sit = null }, kneel, moves, misses).Found &&
            !BodyReach.SolvePosture(frame, [goal], bounds with { Surface = new(Vector3.UnitY, -.06f) }, kneel, moves, misses).Found &&
            !BodyReach.SolvePosture(frame, [goal], bounds, kneel, moves[..BodyReach.LegMoves], misses).Found &&
            moves.SequenceEqual(saved) && misses[0] == old, "");
        bool solved = true;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i <= 50; i++)
            solved &= BodyReach.SolvePosture(frame, [goal], bounds, kneel, moves, misses, transfer: i / 50f).Found;
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check("a prescribed glide allocates nothing", solved && bytes == 0, $"{bytes} B");
    }

    static void PastUpright(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
        var target = new KneelTarget(0, -12 * MathF.PI / 180, .12f);
        var legs = new[] { rig.Left, rig.Right };
        var last = model;
        bool held = true;
        float sideways = 0, worst = 0;
        for (int i = 0; i <= 400; i++)
        {
            float t = (200 - Math.Abs(200 - i)) / 200f;
            var result = BodyReach.Kneel(frame, target with { Transfer = t }, moves);
            var pose = Apply(skeleton, model, moves[..result.MoveCount]);
            held &= result.Found;
            foreach (var leg in legs)
            {
                var knee = pose[leg.Knee].Position;
                var hip = pose[leg.Thigh].Position;
                if (t <= .5f)
                    held &= Planted(leg, model, pose);
                if (t >= .5f)
                {
                    held &= MathF.Abs(knee.Y - .055f) < 1e-5f;
                    sideways = MathF.Max(sideways, MathF.Abs(knee.X - hip.X));
                }
                if (t == 1)
                    held &= MathF.Abs(knee.Z - .12f) < 1e-5f &&
                        MathF.Abs(MathF.Atan2(knee.Z - hip.Z, hip.Y - knee.Y) - target.Sit) < 1e-5f;
            }
            for (int j = 0; j < pose.Length; j++)
                worst = MathF.Max(worst, Vector3.Distance(last[j].Position, pose[j].Position));
            last = pose;
        }
        check("both thighs pass through upright without swinging sideways on the way down or up",
            held && sideways < .001f && worst < .02f, $"held {held}, sideways {1000 * sideways:F2} mm, step {1000 * worst:F2} mm");

        var mid = target with { Transfer = .75f, Sit = 0 };
        var upright = BodyReach.Kneel(frame, mid, moves);
        var a = Apply(skeleton, model, moves[..upright.MoveCount]);
        var justPast = BodyReach.Kneel(frame, mid with { Sit = -.0001f }, moves);
        var b = Apply(skeleton, model, moves[..justPast.MoveCount]);
        float change = 0;
        for (int j = 0; j < a.Length; j++)
            change = MathF.Max(change, Vector3.Distance(a[j].Position, b[j].Position));
        check("crossing zero sit during the transfer keeps the same footing",
            upright.Found && justPast.Found && change < .001f, $"{change * 1000:F2} mm");
    }

    static void Retention(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, MotionTransform[] model)
    {
        var frame = new ReachFrame(rig, model, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[2];
        var bounds = new ReachBounds(0, Sit: null);
        ReachGoal Hip(float down) => new(ReachPoint.Hips, new(0, .95f - down, -.3f * down));
        var start = BodyReach.Solve(frame, [Hip(.02f)], bounds, moves, misses);
        var other = BodyReach.Solve(frame, [Hip(.04f)], bounds, moves, misses);
        var state = start.Next;
        bool still = start.Next.Posture?.Drop == 0 && other.Next.Posture?.Drop == .06f;
        for (int i = 0; i < 20; i++)
        {
            var kept = BodyReach.Solve(frame, [Hip(i % 2 == 0 ? .04f : .02f)], bounds, moves, misses, state);
            still &= kept.Next.Posture?.Drop == 0;
            state = kept.Next;
        }
        var advanced = BodyReach.Solve(frame, [Hip(.09f)], bounds, moves, misses, state);
        var expensive = BodyReach.Solve(frame, [Hip(.09f)], bounds with { Margin = 10 }, moves, misses, state);
        check("oscillation holds a feasible stance until travel and price both justify leaving",
            still && advanced.Next.Posture?.Drop > 0 && expensive.Next.Posture?.Drop == 0, "");
        var blocked = BodyReach.Solve(frame, [Hip(.04f)], bounds with { Surface = new(-Vector3.UnitZ, .08f) },
            moves, misses, other.Next);
        var stopped = BodyReach.Solve(frame, [Hip(.06f)], bounds with { KneeStop = .11f }, moves, misses);
        check("a plane rules out a kept knee and the knee stop can make standing cheaper",
            blocked.Next.Posture?.Drop == 0 && stopped.Next.Posture?.Drop == 0, $"{blocked.Next.Posture}, {stopped.Next.Posture}");
        var deep = BodyReach.Solve(frame, [Hip(.2f)], bounds with { KneeStop = .11f }, moves, misses);
        var bent = Apply(skeleton, model, moves[..deep.MoveCount]);
        float knee = MathF.Max(bent[rig.Left.Knee].Position.Z, bent[rig.Right.Knee].Position.Z);
        check("a deep squat can still win with the full knee penalty", deep.Next.Posture?.Drop == .2f &&
            MathF.Abs(deep.Cost - (.7f + 30 * (knee - .01f))) < 1e-4f, $"{deep.Cost}, knee {knee}");

        var low = new ReachGoal(ReachPoint.HeadPoint, new(0, .52f, .1f), new(0, -.034f, .09f));
        var fixedLegs = new ReachBounds(0, Drop: 0, Sit: null);
        var free = BodyReach.Solve(frame, [low], fixedLegs, moves, misses);
        var across = BodyReach.Solve(frame, [low with { Facing = new(1, .01f, 0) }], fixedLegs, moves, misses);
        check("a sideways look turns the head without pricing a vertical bend",
            free.Found && across.Found && free.Cost == across.Cost && misses[0].FacingError > 0 &&
            !Near(across.Remaining, free.Remaining), $"{free.Cost}, {across.Cost}");
        var kneel = BodyReach.Solve(frame, [low], new(0), moves, misses);
        var nearer = low with { Target = low.Target - .002f * Vector3.UnitZ };
        var held = BodyReach.Solve(frame, [nearer], new(0), moves, misses, kneel.Next);
        var limited = BodyReach.Solve(frame, [nearer], new(0, KneeStop: .075f), moves, misses, kneel.Next);
        check("a kept kneel allows sway at the inferred stop and obeys an explicit one",
            kneel.Next.Posture?.Sit != null && held.Next.Posture == kneel.Next.Posture &&
            limited.Found && limited.Next.Posture?.KneeAhead <= .075f, $"{kneel.Next.Posture} to {held.Next.Posture}");

        var a = new ReachGoal(ReachPoint.LeftHand, new(.2f, .45f, .5f), Radius: .45f);
        var b = new ReachGoal(ReachPoint.RightHand, new(-.2f, .75f, .35f), Radius: .55f);
        var pair = BodyReach.Solve(frame, [a, b], new(0), moves, misses);
        var pose = Apply(skeleton, model, moves[..pair.MoveCount]);
        bool together = pair.Found;
        foreach (var (goal, bone, index) in new[] { (a, rig.LeftShoulder, 0), (b, rig.RightShoulder, 1) })
            together &= MathF.Abs(misses[index].Remaining.Length() -
                MathF.Max(0, Vector3.Distance(goal.Target, pose[bone].Position) - goal.Radius)) < 1e-5f;
        check("the chosen legs and back give both reported shoulder distances", together, "");
        var saved = moves.ToArray();
        var old = misses.ToArray();
        check("no partial choice on invalid input, blocked knees or a short buffer",
            !BodyReach.Solve(frame, [a], new(float.NaN), moves, misses).Found &&
            !BodyReach.Solve(frame, [a], new(0, Surface: new(Vector3.UnitY, -2)), moves, misses).Found &&
            !BodyReach.Solve(frame, [a], new(0), moves[..BodyReach.LegMoves], misses).Found &&
            moves.SequenceEqual(saved) && misses.SequenceEqual(old), "");
        long before = GC.GetAllocatedBytesForCurrentThread();
        bool ok = true;
        for (int i = 0; i < 50; i++)
            ok &= BodyReach.Solve(frame, [a], new(0), moves, misses).Found &&
                BodyReach.Solve(frame, [low], new(0), moves, misses).Found &&
                BodyReach.Solve(frame, [a, b], new(0), moves, misses).Found &&
                BodyReach.Solve(frame, [a, b], new(0), moves, misses, pair.Next).Found;
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check("searching and retaining allocate nothing", ok && bytes == 0, $"{bytes} B");
    }

    static PoseRig ShortRig(string? missing = null, bool crossed = false)
    {
        RigBone Bone(string name, short parent, Vector3 at, float height = 1) =>
            new(name == missing ? "other" : name, parent, new(at, Quaternion.Identity, new(1, height, 1)));
        return new("short legs", [
            Bone("n_hara", -1, Vector3.UnitY), Bone("j_kosi", 0, default),
            Bone("j_asi_a_l", 1, new(.1f, 0, 0), 1.5f), Bone("j_asi_b_l", 2, new(0, -.4f, 0)),
            Bone("j_asi_d_l", 3, new(0, -.35f, 0)), Bone("j_asi_e_l", 4, new(0, 0, .1f)),
            Bone("j_asi_a_r", 1, new(-.1f, 0, 0), .5f), Bone("j_asi_b_r", 6, new(0, -.4f, 0)),
            Bone("j_asi_d_r", crossed ? (short)3 : (short)7, new(0, -.35f, 0)), Bone("j_asi_e_r", 8, new(0, 0, .1f)),
        ]);
    }
}
