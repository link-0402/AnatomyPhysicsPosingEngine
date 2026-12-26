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
    }

    static bool Near(Vector3 a, Vector3 b) => Vector3.Distance(a, b) < 1e-5f;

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
