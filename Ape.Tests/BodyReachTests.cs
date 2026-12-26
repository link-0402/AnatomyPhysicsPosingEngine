using Ape.Posing;
using System.Numerics;

static class BodyReachTests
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
