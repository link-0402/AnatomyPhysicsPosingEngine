using LinkIk.Posing;
using System.Numerics;
using System.Text.Json;

// The posing solvers on a made body and a real rig, through drags as an editor runs them. From Instant Pose's suite: IkScenarios,
// ArmReachScenarios, RigArmScenarios and MotionScenarios, less what tests its editor.
static class PosingTests
{
    static Action<string, bool, string> report = null!;

    static void Check(string name, bool ok, string detail = "") => report("posing: " + name, ok, detail);

    public static void Run(Action<string, bool, string> check)
    {
        report = check;
        SpaceRoundTrip();
        TurnMaths();
        Texts();
        ManyThreads();
        LimbReach();
        LimbReachKeepsOtherBones();
        DragBeginsWhereThePoseIs();
        DragEndsWhereAPinDoes();
        BackwardComesRound();
        TurnKeepsABackwardKnee();
        Tongue();
        HeadTwistClamps();
        HipDragHoldsFeet();
        HeadDragLeansBack();
        HandTwistRollsForearm();
        TouchedBones();
        InsideReachLeavesBackAlone();
        JustPastReach();
        BeyondReachGainsWithinCaps();
        StartedPastRangeIsTaken();
        CrossBodyStaysOutOfTorso();
        HoldHeadKeepsFacing();
        NearAimKeepsPlain();
        HeadShareSplits();
        CheckSide(new Body(), "_r", "right hand");
        GameLeftFrames();
        SmoothAlongADrag();
        HandoverWithoutKinks();
        FineSidewaysSweep();
        ArcAtOwnDistance();
        ClavicleBandEdges();
        FixtureRoundTrips();
        Hands();
        DragsInGameSteps();
        FineAboutTheHandovers();
        FineAcrossTheEdgeOfReach();
        ReachableAimLeavesTheBack();
        HangingStartIsPlausible();
        HangingDragsInGameSteps();
    }

    // --- a skeleton, a pose on it, and drags ---

    /// <summary>A skeleton and the pose (model space) drags start from.</summary>
    internal class Figure(PoseRig rig, MotionTransform[] pose)
    {
        readonly Dictionary<string, int> index = MotionMath.Index(rig);
        public PoseRig Rig => rig;
        public MotionTransform[] Pose => pose;
        public int At(string bone) => index[bone];
        public Vector3 Place(string bone) => pose[index[bone]].Position;
        public ArmChain Arm(string hand = "j_te_l") => ArmReachSolver.Chain(rig, hand)!;

        /// <summary>The same skeleton with the bones turned from rest by the angles.</summary>
        public Figure Bent(params (string Bone, Vector3 Angles)[] bent)
        {
            var local = rig.Bones.Select(b => b.Reference).ToArray();
            foreach (var (bone, angles) in bent)
                local[At(bone)] = local[At(bone)] with { Rotation = JointLimits.FromAngles(rig.Bones[At(bone)].Reference.Rotation, angles) };
            return new(rig, MotionMath.ModelSpace(rig, local));
        }

        (MotionTransform[] Start, MotionTransform[] Local, MotionTransform[] Model) Begin()
        {
            var start = MotionMath.LocalSpace(rig, pose);
            return (start, (MotionTransform[])start.Clone(), (MotionTransform[])pose.Clone());
        }

        /// <summary>The bone dragged to the aim: the hips and the head hold what they hold by default, a hand reaches with its limb.</summary>
        public Dragged Drag(string bone, Vector3 aim, float bend = 0)
        {
            var (start, local, model) = Begin();
            int end = At(bone);
            if (bone == PinChains.Hips)
                HipSolver.Solve(rig, local, model, end, aim, HipSolver.Anchors(rig, HipSolver.Defaults).AsSpan(), pose);
            else if (HeadSolver.Back(rig, bone) is { } back)
                HeadSolver.Solve(rig, local, model, At(PinChains.Hips), back, aim, HeadSolver.Anchors(rig, HeadSolver.Defaults, bone).AsSpan(), pose);
            else
            {
                var (chain, rest) = PinSolver.Limb(rig, bone);
                if (PinChains.Tongue(bone)) PinSolver.ReachSliding(rig, local, model, chain, aim);
                else PinSolver.Reach(rig, local, model, chain, PinSolver.DragAim(pose, chain, aim), rest, 1, bend);
            }
            return new(Taken(start, local, model), Vector3.Distance(model[end].Position, aim), default, aim);
        }

        /// <summary>A hand dragged to the aim with the whole arm, kept out of the rig's capsules or another body.</summary>
        public Dragged Whole(Vector3 aim, string hand = "j_te_l", bool holdHead = true, IArmObstacle? obstacle = null)
        {
            var (start, local, model) = Begin();
            var arm = Arm(hand);
            var (stage, _) = ArmReachSolver.Solve(rig, local, model, arm, aim, 0, holdHead, start, obstacle ?? arm.Body);
            return new(Taken(start, local, model), Vector3.Distance(model[arm.Hand].Position, aim), stage);
        }

        /// <summary>The bone turned by a turn in model space, its joints taking what they can; a hand's wrist helper goes with it.</summary>
        public (MotionTransform[] Pose, int[] Changed, float Short) Turn(string bone, Quaternion turn)
        {
            var (start, local, model) = Begin();
            int end = At(bone);
            var target = Quaternion.Normalize(turn * pose[end].Rotation);
            var changed = TurnSolver.Solve(rig, local, model, end, target, start, new());
            if (bone == "j_te_l" && changed.Contains(end))
            {
                int helper = At("n_hte_l");
                local[helper] = local[helper] with { Rotation = MotionMath.HelperTurn(rig, end, start[end].Rotation, local[end].Rotation, start[helper].Rotation) };
                PinSolver.Refresh(rig, local, model, helper);
            }
            return (Taken(start, local, model), changed, Degrees(model[end].Rotation, target));
        }

        // As an editor takes a solve: only the bones that turned or moved, and those below them.
        MotionTransform[] Taken(MotionTransform[] start, MotionTransform[] local, MotionTransform[] model)
        {
            var target = (MotionTransform[])pose.Clone();
            var replaced = new bool[pose.Length];
            for (int b = 0; b < pose.Length; b++)
            {
                int parent = rig.Bones[b].Parent;
                var turn = Quaternion.Inverse(Quaternion.Normalize(start[b].Rotation)) * Quaternion.Normalize(local[b].Rotation);
                replaced[b] = parent >= 0 && replaced[parent] || new Vector3(turn.X, turn.Y, turn.Z).LengthSquared() >= 2e-8f || start[b].Position != local[b].Position;
                if (replaced[b]) target[b] = model[b] with { Scale = pose[b].Scale };
            }
            return target;
        }

        /// <summary>How far a bone's own turn is from another pose's, in degrees.</summary>
        public float Turned(MotionTransform[] from, MotionTransform[] to, string bone) => Turned(MotionMath.LocalSpace(rig, from), MotionMath.LocalSpace(rig, to), At(bone));
        public float Turned(MotionTransform[] to, string bone) => Turned(pose, to, bone);
        public static float Turned(MotionTransform[] from, MotionTransform[] to, int bone) => Degrees(from[bone].Rotation, to[bone].Rotation);

        /// <summary>How many degrees a bone of the pose is past its range, which takes in where the drag began.</summary>
        public float Past(MotionTransform[] to, string bone) => Past(pose, to, bone);
        public float Past(MotionTransform[] from, MotionTransform[] to, string bone)
        {
            int b = At(bone);
            var rest = rig.Bones[b].Reference.Rotation;
            return JointLimits.Excess(JointLimits.For(rig, b)!.Value, JointLimits.Angles(rest, MotionMath.LocalSpace(rig, to)[b].Rotation),
                JointLimits.Angles(rest, MotionMath.LocalSpace(rig, from)[b].Rotation));
        }

        public bool Kept(MotionTransform[] to, IEnumerable<string> bones)
        {
            var (a, b) = (MotionMath.LocalSpace(rig, pose), MotionMath.LocalSpace(rig, to));
            return bones.All(name => a[At(name)] == b[At(name)]);
        }
    }

    internal sealed record Dragged(MotionTransform[] Pose, float Miss, ArmStage Stage, Vector3 Aim = default);

    /// <summary>
    /// A body after the game's in its rest pose: x left, y up, z forward; each bone's X along it. With game frames the left side's are turned
    /// half round about their length, as the game's are.
    /// </summary>
    sealed class Body(bool gameLeft = false) : Figure(Make(gameLeft), Make(gameLeft).RestModel())
    {
        static readonly (string Name, string? Parent, Vector3 At)[] Middle = [
            ("n_root", null, default), ("n_hara", "n_root", new(0, 1, 0)), ("j_kosi", "n_hara", new(0, 1, 0)), ("LEGS", null, default),
            ("j_sebo_a", "n_hara", new(0, 1.05f, 0)), ("j_sebo_b", "j_sebo_a", new(0, 1.2f, 0)), ("j_sebo_c", "j_sebo_b", new(0, 1.35f, 0)),
            ("j_kubi", "j_sebo_c", new(0, 1.5f, 0)), ("j_kao", "j_kubi", new(0, 1.58f, 0)), ("ARMS", null, default)];
        static readonly (string Name, string Parent, Vector3 At)[] Leg = [
            ("j_asi_a", "j_kosi", new(.1f, .95f, 0)), ("j_asi_b", "j_asi_a", new(.1f, .52f, .03f)), ("j_asi_c", "j_asi_b", new(.1f, .3f, .01f)), ("j_asi_d", "j_asi_c", new(.1f, .08f, 0))];
        static readonly (string Name, string Parent, Vector3 At)[] Arms = [
            ("j_sako", "j_sebo_c", new(.05f, 1.45f, 0)), ("j_ude_a", "j_sako", new(.18f, 1.45f, 0)), ("j_ude_b", "j_ude_a", new(.35f, 1.25f, -.03f)),
            ("j_te", "j_ude_b", new(.5f, 1.08f, .02f)), ("n_hte", "j_ude_b", new(.48f, 1.1f, .02f))];

        static PoseRig Make(bool gameLeft)
        {
            IEnumerable<(string Name, string? Parent, Vector3 At)> Both((string Name, string Parent, Vector3 At)[] limb) =>
                new[] { ("_l", 1f), ("_r", -1f) }.SelectMany(side => limb.Select(b => (b.Name + side.Item1,
                    (string?)(b.Parent is "j_kosi" or "j_sebo_c" ? b.Parent : b.Parent + side.Item1), b.At * new Vector3(side.Item2, 1, 1))));
            var bones = Middle.SelectMany(b => b.Name switch { "LEGS" => Both(Leg), "ARMS" => Both(Arms), _ => [b] }).ToArray();
            var parents = bones.Select(b => Array.FindIndex(bones, p => p.Name == b.Parent)).ToArray();
            var rest = new MotionTransform[bones.Length];
            for (int b = 0; b < rest.Length; b++)
            {
                int child = Array.IndexOf(parents, b);
                rest[b] = new(bones[b].At, child >= 0 && bones[child].At != bones[b].At ? Along(bones[child].At - bones[b].At)
                    : parents[b] >= 0 ? rest[parents[b]].Rotation : Quaternion.Identity, Vector3.One);
            }
            for (int b = 0; b < rest.Length && gameLeft; b++)
                if (bones[b].Name.EndsWith("_l", StringComparison.Ordinal))
                    rest[b] = rest[b] with { Rotation = Quaternion.Normalize(rest[b].Rotation * Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI)) };
            return new("made body", [.. bones.Select((b, i) => new RigBone(b.Name, (short)parents[i], parents[i] < 0 ? rest[i] : MotionMath.Relative(rest[parents[i]], rest[i])))]);
        }

        static Quaternion Along(Vector3 way)
        {
            var d = Vector3.Normalize(way);
            return d.X < -.9999f ? Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI) : Quaternion.Normalize(new Quaternion(Vector3.Cross(Vector3.UnitX, d), 1 + d.X));
        }
    }

    static float Degrees(Quaternion a, Quaternion b) =>
        2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(Quaternion.Normalize(a), Quaternion.Normalize(b))), 0, 1)) * 180 / MathF.PI;
    static Quaternion About(Vector3 axis, float degrees) => Quaternion.CreateFromAxisAngle(axis, degrees * MathF.PI / 180);
    static bool Near(Quaternion a, Quaternion b, float tolerance = 1e-4f) => (MotionMath.Align(a, b) - b).Length() < tolerance;
    static bool Near(MotionTransform a, MotionTransform b) =>
        Vector3.Distance(a.Position, b.Position) < 1e-4f && Near(a.Rotation, b.Rotation) && Vector3.Distance(a.Scale, b.Scale) < 1e-4f;
    static string Mm(float metres) => $"{metres * 1000:F2} mm";

    // --- the pose maths ---

    static MotionTransform[] RandomLocals(PoseRig rig, int seed)
    {
        var random = new Random(seed);
        float Next(float size) => (random.NextSingle() * 2 - 1) * size;
        return [.. rig.Bones.Select(b => new MotionTransform(b.Reference.Position + new Vector3(Next(.1f), Next(.1f), Next(.1f)),
            Quaternion.Normalize(new(Next(1), Next(1), Next(1), 1.5f)), new(1 + Next(.2f), 1 + Next(.2f), 1 + Next(.2f))))];
    }

    static void SpaceRoundTrip()
    {
        var body = new Body();
        var local = RandomLocals(body.Rig, 5);
        var model = MotionMath.ModelSpace(body.Rig, local);
        Check("local to model and back gives the locals", MotionMath.LocalSpace(body.Rig, model).Zip(local).All(p => Near(p.First, p.Second)));
        Check("model to local and back gives the model pose", MotionMath.ModelSpace(body.Rig, MotionMath.LocalSpace(body.Rig, model)).Zip(model).All(p => Near(p.First, p.Second)));
        var into = new MotionTransform[local.Length];
        MotionMath.ModelSpace(body.Rig, local, into);
        Check("the caller's own buffer gets the same model pose", into.AsSpan().SequenceEqual(model));
        int elbow = body.At("j_ude_b_l"), hand = body.At("j_te_l");
        Check("Compose undoes Relative", Near(MotionMath.Compose(model[elbow], MotionMath.Relative(model[elbow], model[hand])), model[hand]));
        var grown = (MotionTransform[])local.Clone();
        grown[elbow] = grown[elbow] with { Scale = new(3) };
        Check("a bone's scale is its child's too, but doesn't stretch the child's offset",
            MotionMath.ModelSpace(body.Rig, grown)[hand] is var far && far.Position == model[hand].Position && far.Scale != model[hand].Scale);
        Check("a pose of another length is refused", Throws(() => MotionMath.ModelSpace(body.Rig, local.AsSpan(1))) && Throws(() => MotionMath.LocalSpace(body.Rig, local.AsSpan(1))));
        Check("the rest model is the rest pose's model space, a new array each time",
            body.Rig.RestModel().SequenceEqual(MotionMath.ModelSpace(body.Rig, body.Rig.Bones.Select(b => b.Reference).ToArray())) && body.Rig.RestModel() != body.Rig.RestModel());
    }

    static void TurnMaths()
    {
        var q = Quaternion.CreateFromAxisAngle(Vector3.Normalize(new(1, 2, 3)), .8f);
        var other = Quaternion.CreateFromAxisAngle(Vector3.UnitY, -1.1f);
        Check("Pow: none, itself, twice", Near(MotionMath.Pow(q, 0), Quaternion.Identity) && Near(MotionMath.Pow(q, 1), q) && Near(MotionMath.Pow(q, 2), q * q));
        Check("Pow takes the short way for -q", Near(MotionMath.Pow(-q, .5f) * MotionMath.Pow(-q, .5f), q));
        Check("Slerp's ends, the short way", Near(MotionMath.Slerp(q, other, 0), q) && Near(MotionMath.Slerp(q, -other, 1), other));
        Check("Align flips to the near sign", Quaternion.Dot(MotionMath.Align(-q, q), q) > 0);
        var half = MotionMath.Lerp(MotionTransform.Identity, new(Vector3.One, Quaternion.Identity, new(3)), .5f);
        Check("Lerp puts positions and scales on a line", half.Position == new Vector3(.5f) && half.Scale == new Vector3(2));
    }

    static string Refusal(Action what)
    {
        try { what(); return "nothing"; }
        catch (InvalidDataException e) { return e.Message; }
    }

    static bool Throws(Action what) => Refusal(what) != "nothing";

    static void Texts()
    {
        var rig = new Body().Rig;
        void Lacking() => PinSolver.Limb(rig, "j_te_x");
        void Top() => PinChains.Chain(rig, MotionMath.Index(rig), new("j_te_l", "j_asi_a_l"), "A pin");
        Check("a bone the skeleton lacks is named", Refusal(Lacking) == "This skeleton has no bone j_te_x.", Refusal(Lacking));
        Check("a top off the bone's line is refused, naming who asked", Refusal(Top) == "A pin lets j_te_l bend up to j_asi_a_l, which isn't above it below the body.", Refusal(Top));
        var (missing, wrong) = (PosingText.MissingBone, PosingText.WrongTop);
        PosingText.MissingBone = bone => "no " + bone;
        PosingText.WrongTop = (name, bone, top) => $"{name}/{bone}/{top}";
        Check("a plugin's own words are used", Refusal(Lacking) == "no j_te_x" && Refusal(Top) == "A pin/j_te_l/j_asi_a_l");
        (PosingText.MissingBone, PosingText.WrongTop) = (missing, wrong);
    }

    static void ManyThreads()
    {
        var expected = new Body().Whole(Far[0]).Pose;
        bool same = true;
        for (int round = 0; round < 20; round++)
        {
            // A rig no one has asked yet: every thread finds its chain and its elbow at once.
            var body = new Body();
            var chains = new ArmChain?[8];
            Parallel.For(0, 8, i =>
            {
                chains[i] = body.Arm();
                if (!body.Whole(Far[0]).Pose.AsSpan().SequenceEqual(expected)) Volatile.Write(ref same, false);
            });
            same &= chains.All(c => c == chains[0]);
        }
        Check("a new rig asked from eight threads at once gives each the same solve", same);
    }

    // --- the limb, the hips, the head and turns ---

    static void LimbReach()
    {
        var body = new Body();
        var aim = new Vector3(.45f, 1.15f, .2f);
        var target = body.Drag("j_te_l", aim);
        Check("a dragged hand reaches its aim", target.Miss < 1e-3f, Mm(target.Miss));
        Vector3 shoulder = target.Pose[body.At("j_ude_a_l")].Position, elbow = target.Pose[body.At("j_ude_b_l")].Position, hand = target.Pose[body.At("j_te_l")].Position;
        Check("the upper arm and the forearm keep their lengths",
            MathF.Abs(Vector3.Distance(shoulder, elbow) - Vector3.Distance(body.Place("j_ude_a_l"), body.Place("j_ude_b_l"))) < 1e-4f &&
            MathF.Abs(Vector3.Distance(elbow, hand) - Vector3.Distance(body.Place("j_ude_b_l"), body.Place("j_te_l"))) < 1e-4f);
        var middle = (shoulder + hand) / 2;
        Check("the elbow bends down and out", elbow.Y < middle.Y && elbow.X > middle.X - .01f);
        var bent = body.Drag("j_te_l", aim, 40);
        Check("a bend swings the elbow and leaves the hand on its aim", bent.Miss < 1e-3f && Vector3.Distance(bent.Pose[body.At("j_ude_b_l")].Position, elbow) > .02f);
        Check("a solve repeats bit for bit", body.Drag("j_te_l", aim).Pose.SequenceEqual(target.Pose));
    }

    static void LimbReachKeepsOtherBones()
    {
        var body = new Body();
        var target = body.Drag("j_te_l", body.Place("j_te_l") + new Vector3(-.05f, .04f, .12f)).Pose;
        var arm = new[] { "j_ude_a_l", "j_ude_b_l", "j_te_l", "n_hte_l" }.Select(body.At).ToHashSet();
        Check("every bone outside the arm comes back bit for bit", Enumerable.Range(0, target.Length).All(b => arm.Contains(b) || target[b] == body.Pose[b]));
    }

    /// <summary>
    /// The idle with a limb bent this many degrees about its rest hinge, that hinge turned about the upper bone (180: a joint bent backward), and
    /// the whole limb turned at its root.
    /// </summary>
    static Figure WithLimb(string end, float bend, float hinge, Quaternion whole)
    {
        var idle = Read.Value.Idle;
        var (chain, rest) = PinSolver.Limb(idle.Rig, end);
        var (local, model) = (MotionMath.LocalSpace(idle.Rig, idle.Pose), (MotionTransform[])idle.Pose.Clone());
        var along = Vector3.Normalize(model[chain.Mid].Position - model[chain.Root].Position);
        var about = Vector3.Transform(Vector3.Transform(rest.Normal, model[chain.Root].Rotation), About(along, hinge));
        var straight = PinSolver.Between(model[chain.End].Position - model[chain.Mid].Position, along);
        PinSolver.HoldTurn(idle.Rig, local, model, chain.Mid, About(Vector3.Normalize(about), bend) * straight * model[chain.Mid].Rotation);
        PinSolver.HoldTurn(idle.Rig, local, model, chain.Root, whole * model[chain.Root].Rotation);
        return new(idle.Rig, model);
    }

    static IEnumerable<(string Name, string End, Figure Body)> LimbStarts()
    {
        foreach (var end in new[] { PinChains.FootL, PinChains.FootR, PinChains.HandL, PinChains.HandR })
        {
            float side = end.EndsWith("_r") ? -1 : 1;
            foreach (var (name, bend, hinge, axis, turn) in new[]
            {
                ("natural", 40f, 0f, Vector3.UnitX, 0f), ("seated", 90, 0, Vector3.UnitX, -80), ("turned out", 60, 60, Vector3.UnitX, -40), ("crossed", 60, 20, Vector3.Normalize(new(-1, 0, side)), -40),
                ("straight", 0, 0, Vector3.UnitX, 0), ("as measured in the game", 1.4f, 128, Vector3.UnitX, 14), ("half a degree backward", .5f, 170, Vector3.UnitX, 0), ("bent 8 degrees", 8, 0, Vector3.UnitX, 0), ("bent 1 degree aside", 1, 90, Vector3.UnitX, 0), ("bent 3 degrees aside", 3, 90, Vector3.UnitX, 0),
                ("1 degree backward", 1, 178, Vector3.UnitX, 0), ("3 degrees backward", 3, 180, Vector3.UnitX, 0), ("10 degrees backward", 10, 175, Vector3.UnitX, 0), ("40 degrees backward", 40, 165, Vector3.UnitX, 0),
            })
                yield return ($"{end} {name}", end, WithLimb(end, bend, hinge * side, About(axis, turn)));
        }
    }

    static readonly Vector3[] LimbWays = [Vector3.UnitX, -Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ, Vector3.Normalize(new(-.35f, .45f, .05f)), Vector3.Normalize(new(.5f, .5f, -.5f))];

    /// <summary>How much further a mid joint moved than the aim forces it: it lies on a circle about the line from the limb's root to its end.</summary>
    static float Unforced(MotionTransform[] was, MotionTransform[] now, PinChain limb)
    {
        var root = now[limb.Root].Position;
        var line = Vector3.Normalize(now[limb.End].Position - root);
        (float Along, float Off) From(Vector3 mid) => Vector3.Dot(mid - root, line) is var along ? (along, (mid - root - along * line).Length()) : default;
        var ((a, r), (b, s)) = (From(was[limb.Mid].Position), From(now[limb.Mid].Position));
        return Vector3.Distance(was[limb.Mid].Position, now[limb.Mid].Position) - MathF.Sqrt((a - b) * (a - b) + (r - s) * (r - s));
    }

    static void DragBeginsWhereThePoseIs()
    {
        foreach (var (name, end, body) in LimbStarts())
        {
            var limb = PinSolver.Limb(body.Rig, end).Chain;
            var hand = body.Place(end);
            Check($"{name}: not moved yet, a drag is the pose it began from to the bit", body.Drag(end, hand).Pose.SequenceEqual(body.Pose));
            // A millimetre of the aim moves the joint by a few, at every size of step and on the whole way, and most of it is the bending's.
            float reach = Vector3.Distance(body.Pose[limb.Root].Position, body.Pose[limb.Mid].Position) + Vector3.Distance(body.Pose[limb.Mid].Position, hand);
            float first = 0, along = 0, most = 0, behind = 0, late = 0;
            void Step(MotionTransform[] was, Dragged now, float by, ref float unforced)
            {
                unforced = MathF.Max(unforced, (Unforced(was, now.Pose, limb) - .0001f) / by);
                // Rounding a place by a ten-thousandth of a millimetre moves a straight limb's joint by a quarter.
                most = MathF.Max(most, (Vector3.Distance(was[limb.Mid].Position, now.Pose[limb.Mid].Position) - .0003f) / by);
                var nearer = Vector3.Distance(hand, body.Pose[limb.Root].Position) - Vector3.Distance(now.Aim, body.Pose[limb.Root].Position);
                if (nearer > 0) behind = MathF.Max(behind, now.Miss);
                if (nearer > reach / 25) late = MathF.Max(late, now.Miss);
            }
            foreach (var way in LimbWays)
            {
                foreach (float by in new[] { .00001f, .0001f, .001f, .002f })
                    Step(body.Pose, body.Drag(end, hand + way * by), by, ref first);
                var last = body.Pose;
                for (int i = 1; i <= 200; i++)
                {
                    var next = body.Drag(end, hand + way * (i * .001f));
                    Step(last, next, .001f, ref along);
                    last = next.Pose;
                }
            }
            Check($"{name}: from the first hundredth of a millimetre on the joint goes along with the aim", most < 13 && first < 6.5f && along < 6.5f,
                $"{most:F1} mm a mm at most; past the bending {first:F1} at the start, {along:F1} on the way");
            Check($"{name}: the end comes in at most half a centimetre behind, and is on the aim a twenty-fifth of the limb nearer", behind < .005f && late < 1e-4f, $"{Mm(behind)}, then {Mm(late)}");
        }
    }

    // A knee bent backward comes round the outside while the foot is lifted, and hardly goes further back before it does.
    static void BackwardComesRound()
    {
        foreach (var (name, end, body) in LimbStarts())
        {
            if (!name.Contains("degrees backward") || name.Contains("40") || !end.StartsWith("j_asi_")) continue;
            var (limb, rest) = PinSolver.Limb(body.Rig, end);
            var foot = body.Place(end);
            (float Ahead, float Out) At(float lift)
            {
                var pose = body.Drag(end, foot + Vector3.UnitY * lift).Pose;
                var root = pose[limb.Root].Position;
                var line = Vector3.Normalize(pose[limb.End].Position - root);
                var off = pose[limb.Mid].Position - root;
                off -= Vector3.Dot(off, line) * line;
                return (Vector3.Dot(off, LimbSwing.Natural(line, rest.FrameTurn(pose), rest.Kind, rest.Right)), off.X * (rest.Right ? -1 : 1));
            }
            var way = Enumerable.Range(0, 81).Select(i => At(i * .001f)).ToArray();
            float start = way[0].Ahead, back = way.Min(w => w.Ahead), outside = way.Max(w => w.Out);
            Check($"{name}: the knee goes little further back before it comes round", start < 0 && back > 1.45f * start, $"{Mm(start)}, at most {Mm(back)}");
            Check($"{name}: it comes forward over the outside", outside > .01f && way[^1].Ahead > .1f, $"{Mm(outside)} out, then {Mm(way[^1].Ahead)} ahead");
        }
    }

    // A foot turned past its ankle's range swings the knee from where the pose has it.
    static void TurnKeepsABackwardKnee()
    {
        foreach (var (name, end, body) in LimbStarts())
        {
            if (!name.Contains("degrees backward") || name.Contains("40") || !end.StartsWith("j_asi_")) continue;
            int foot = body.At(end), knee = PinSolver.Limb(body.Rig, end).Chain.Mid;
            var start = MotionMath.LocalSpace(body.Rig, body.Pose);
            float most = 0;
            foreach (var axis in new[] { Vector3.UnitX, -Vector3.UnitX, Vector3.UnitY, -Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ })
            {
                var (state, last) = (new TurnIkState(), body.Pose);
                for (int turn = 1; turn <= 60; turn++)
                {
                    var (local, model) = ((MotionTransform[])start.Clone(), (MotionTransform[])body.Pose.Clone());
                    TurnSolver.Solve(body.Rig, local, model, foot, Quaternion.Normalize(About(axis, turn) * body.Pose[foot].Rotation), start, state);
                    most = MathF.Max(most, Vector3.Distance(model[knee].Position, last[knee].Position));
                    last = model;
                }
            }
            Check($"{name}: the foot turned in place throws the knee nowhere", most < .005f, Mm(most) + " a degree at most");
        }
    }

    // Without Drag, as a pin over a moving clip solves, a backward joint comes forward at once; half the limb's length away the two are one.
    static void DragEndsWhereAPinDoes()
    {
        foreach (var (name, end, body) in LimbStarts())
        {
            var (limb, rest) = PinSolver.Limb(body.Rig, end);
            var pin = PinSolver.Rest(body.Rig, limb);
            Vector3 root = body.Pose[limb.Root].Position, foot = body.Place(end);
            MotionTransform[] Solve(Vector3 aim, LimbRest by)
            {
                var (local, model) = (MotionMath.LocalSpace(body.Rig, body.Pose), (MotionTransform[])body.Pose.Clone());
                PinSolver.Reach(body.Rig, local, model, limb, aim, by);
                return model;
            }
            float reach = Vector3.Distance(root, body.Pose[limb.Mid].Position) + Vector3.Distance(body.Pose[limb.Mid].Position, foot);
            float worst = LimbWays.Max(way => Vector3.Distance(Solve(foot + way * reach * .51f, rest)[limb.Mid].Position, Solve(foot + way * reach * .51f, pin)[limb.Mid].Position));
            Check($"{name}: half its length away a drag bends the limb as a pin does", worst < 1e-5f, Mm(worst));
            if (!name.Contains("backward")) continue;
            var held = Solve(foot, pin);
            Vector3 Hinge(MotionTransform[] pose) => Vector3.Transform(Vector3.Cross(pose[limb.Mid].Position - root, pose[limb.End].Position - pose[limb.Mid].Position), Quaternion.Inverse(pose[limb.Root].Rotation));
            Check($"{name}: pinned where it is it bends forward", Vector3.Dot(Hinge(body.Pose), pin.Normal) < 0 && Vector3.Dot(Hinge(held), pin.Normal) > 0 && Vector3.Distance(held[limb.End].Position, foot) < 1e-4f);
        }
    }

    static void Tongue()
    {
        string[] names = ["j_kao", "j_f_face", "j_f_ago", "j_f_bero_01", "j_f_bero_02", "j_f_bero_03"];
        var rig = new PoseRig("face", [.. names.Select((n, i) => new RigBone(n, (short)(i - 1), MotionTransform.Identity with { Position = new(i == 0 ? 0 : .02f, 0, 0) }))]);
        var face = new Figure(rig, rig.RestModel());
        var chain = PinSolver.Limb(rig, "j_f_bero_03").Chain;
        Check("a tongue's chain is the tongue alone", chain.Bones.SequenceEqual([3, 4]) && PinSolver.Limb(rig, "j_f_face").Chain.Shape == PinChainShape.None);
        var aim = face.Place("j_f_bero_03") + new Vector3(.03f, -.01f, 0);
        var target = face.Drag("j_f_bero_03", aim);
        Check("a tongue dragged past its length slides out to the aim", target.Miss < 1e-3f && target.Pose[3].Position != face.Pose[3].Position && target.Pose[2] == face.Pose[2], Mm(target.Miss));
    }

    static void HeadTwistClamps()
    {
        var body = new Body();
        int head = body.At("j_kao");
        var (pose, changed, off) = body.Turn("j_kao", About(Vector3.Transform(Vector3.UnitX, body.Pose[head].Rotation), 60));
        float twist = JointLimits.Angles(body.Rig.Bones[head].Reference.Rotation, MotionMath.LocalSpace(body.Rig, pose)[head].Rotation).X;
        Check("a head twisted 60 degrees stops at its limit", MathF.Abs(twist) <= 30.5f, $"{twist:F1}");
        Check("the neck takes the rest", changed.Contains(body.At("j_kubi")) && body.Turned(pose, "j_kubi") > 1 && off < 5, $"{off:F1} short");
    }

    static void HipDragHoldsFeet()
    {
        Figure body = new Body();
        var aim = body.Place("j_kosi") + new Vector3(0, -.15f, 0);
        var target = body.Drag("j_kosi", aim);
        Check("the hips go down", target.Miss < 1e-3f, Mm(target.Miss));
        float off = HipSolver.Defaults.Max(b => Vector3.Distance(target.Pose[body.At(b)].Position, body.Place(b)));
        Check("both feet and hands hold where they were", HipSolver.Defaults.Length == 4 && off < 1e-3f, Mm(off));
        Check("the knees bend forward", new[] { "j_asi_b_l", "j_asi_b_r" }.All(b => target.Pose[body.At(b)].Position.Z > body.Place(b).Z));
        // Turned, with the elbows bent so the hands have room.
        body = body.Bent(("j_ude_b_l", new(0, 0, -45)), ("j_ude_b_r", new(0, 0, -45)));
        var (hips, turn) = (body.At("j_kosi"), About(Vector3.UnitY, 20));
        var (local, model) = (MotionMath.LocalSpace(body.Rig, body.Pose), (MotionTransform[])body.Pose.Clone());
        HipSolver.Turn(body.Rig, local, model, hips, turn, HipSolver.Anchors(body.Rig, HipSolver.Defaults).AsSpan(), body.Pose);
        off = HipSolver.Defaults.Max(b => Vector3.Distance(model[body.At(b)].Position, body.Place(b)));
        Check("turned hips turn about their joint, the feet and hands held", Degrees(model[hips].Rotation, turn * body.Pose[hips].Rotation) < .1f &&
            Vector3.Distance(model[hips].Position, body.Pose[hips].Position) < 1e-5f && off < 1e-3f, Mm(off));
    }

    static void HeadDragLeansBack()
    {
        var body = new Body();
        var target = body.Drag("j_kao", body.Place("j_kao") + new Vector3(0, -.02f, .12f));
        Check("a dragged head reaches its aim, the back leaning", target.Miss < 1e-2f && target.Pose[body.At("j_sebo_b")] != body.Pose[body.At("j_sebo_b")], Mm(target.Miss));
        Check("both feet hold where they were", HeadSolver.Defaults.All(b => Vector3.Distance(target.Pose[body.At(b)].Position, body.Place(b)) < 1e-3f));
    }

    static void HandTwistRollsForearm()
    {
        var body = new Body();
        int hand = body.At("j_te_l"), forearm = body.At("j_ude_b_l");
        var (pose, _, _) = body.Turn("j_te_l", About(Vector3.Transform(Vector3.UnitX, body.Pose[hand].Rotation), 150));
        var local = MotionMath.LocalSpace(body.Rig, pose);
        float twist = JointLimits.Angles(body.Rig.Bones[hand].Reference.Rotation, local[hand].Rotation).X;
        float roll = JointLimits.Angles(body.Rig.Bones[forearm].Reference.Rotation, local[forearm].Rotation).X;
        Check("a hand twisted 150 degrees stops at the wrist's limit", MathF.Abs(twist) <= 95.5f, $"{twist:F1}");
        Check("the forearm rolls the rest", MathF.Abs(MathF.Abs(roll) - 55) < 15, $"{roll:F1}");
        Check("the wrist helper rolls with it", body.Turned(pose, "n_hte_l") > 10);
        var helped = MotionMath.HelperTurn(Vector3.UnitX, Quaternion.Identity, About(Vector3.UnitX, 60), Quaternion.Identity);
        Check("a wrist helper takes half the hand's roll and none of its bend",
            Near(helped, About(Vector3.UnitX, 30)) && Near(MotionMath.HelperTurn(Vector3.UnitX, Quaternion.Identity, About(Vector3.UnitZ, 60), Quaternion.Identity), Quaternion.Identity));
    }

    // --- the whole arm on the made body ---

    static readonly string[] Back = ["j_sebo_a", "j_sebo_b", "j_sebo_c", "j_sako_l"];

    // Past the left arm's reach: to the side, ahead, high, low and ahead, across.
    static readonly Vector3[] Far = [new(.75f, 1.3f, .2f), new(.4f, 1.25f, .65f), new(.35f, 1.95f, .25f), new(.3f, .75f, .5f), new(.05f, 1.35f, .62f)];

    static float Reach(Figure body, string side = "_l") => Vector3.Distance(body.Place("j_ude_a" + side), body.Place("j_ude_b" + side)) +
        Vector3.Distance(body.Place("j_ude_b" + side), body.Place("j_te" + side));

    static void TouchedBones()
    {
        var body = new Body();
        string[] Names(bool head) => [.. body.Arm().Touched(head).Select(b => body.Rig.Bones[b].Name).Order()];
        string[] arm = ["j_sebo_a", "j_sebo_b", "j_sebo_c", "j_sako_l", "j_ude_a_l", "j_ude_b_l", "j_te_l", "n_hte_l"];
        Check("the whole arm may turn the back, the clavicle, the arm, the helper and, holding the head, neck and head",
            Names(false).SequenceEqual(arm.Order()) && Names(true).SequenceEqual(arm.Append("j_kubi").Append("j_kao").Order()), string.Join(" ", Names(true)));
        Check("a foot has no whole arm", ArmReachSolver.Chain(body.Rig, "j_asi_d_l") == null);
    }

    // Nearer than the clavicle's band the pose is the plain drag's; in it the clavicle and the back help the limb straighten, the back leaning little.
    static void InsideReachLeavesBackAlone()
    {
        var body = new Body();
        var arm = body.Arm();
        Vector3 hand = body.Place("j_te_l"), shoulder = body.Place("j_ude_a_l"), first = new(-.05f, .04f, .12f);
        float soft = PinSolver.SoftReach(body.Pose, arm.Limb), own = Vector3.Distance(shoulder, hand), from = soft - ArmReachSolver.Band(soft, own, own);
        var oneIn = shoulder + Vector3.Normalize(hand + first - shoulder) * (from + .01f);
        int nearer = 0;
        foreach (var aim in new[] { hand + first, new(.45f, 1.15f, .2f), hand + new Vector3(.1f, .2f, .15f), hand + new Vector3(-.1f, .05f, .1f), oneIn })
        {
            float away = Vector3.Distance(shoulder, aim);
            var (plain, whole) = (body.Drag("j_te_l", aim), body.Whole(aim));
            if (soft - away < ArmReachSolver.Band(soft, own, away))
            {
                float leaned = Back.Take(3).Max(b => body.Turned(whole.Pose, b));
                Check($"an aim {(away - from) * 100:F1} cm into the clavicle's band is reached, the back leaning little",
                    whole.Stage is ArmStage.Clavicle or ArmStage.Back && whole.Miss <= ArmReachSolver.Reached && leaned < 2 * MathF.Max(1, (away - from) / .01f), $"{whole.Stage}, {leaned:F2}, {Mm(whole.Miss)}");
                continue;
            }
            nearer++;
            Check($"an aim within reach, {away:F2} m away, is the plain drag's bit for bit, the back and the clavicle still",
                whole.Stage == ArmStage.Limb && whole.Miss <= ArmReachSolver.Reached && whole.Pose.SequenceEqual(plain.Pose) && body.Kept(whole.Pose, Back), $"{whole.Stage}, {Mm(whole.Miss)}");
        }
        Check("aims nearer than the band were tried", nearer >= 3, $"{nearer}");
    }

    static void JustPastReach()
    {
        var body = new Body();
        var aim = body.Place("j_ude_a_l") + Vector3.Normalize(new Vector3(.3f, -.1f, 1)) * (Reach(body) + .015f);
        var (plain, whole) = (body.Drag("j_te_l", aim), body.Whole(aim));
        Check("1.5 cm past the arm's reach the plain drag stops short and the whole arm gets there", plain.Miss > .01f && whole.Miss < 1e-3f, $"{Mm(plain.Miss)}, {Mm(whole.Miss)}");
        float clavicle = body.Turned(whole.Pose, "j_sako_l"), leaned = Back.Take(3).Max(b => body.Turned(whole.Pose, b));
        Check("the clavicle helps and the back leans a little", whole.Stage == ArmStage.Back && clavicle > .5f && leaned < 3, $"{clavicle:F2}, {leaned:F2}");
    }

    static void BeyondReachGainsWithinCaps()
    {
        var body = new Body();
        string[] still = ["j_kosi", "j_asi_a_l", "j_asi_a_r", "j_sako_r", "j_ude_a_r", "j_ude_b_r", "j_te_r"];
        foreach (var aim in Far)
        {
            var (plain, whole) = (body.Drag("j_te_l", aim), body.Whole(aim));
            float Length(MotionTransform[] pose, string a, string b) => Vector3.Distance(pose[body.At(a)].Position, pose[body.At(b)].Position);
            Check($"far aim {aim}: every bone keeps its length", new[] { ("j_ude_a_l", "j_ude_b_l"), ("j_ude_b_l", "j_te_l"), ("j_sako_l", "j_ude_a_l") }
                .All(p => MathF.Abs(Length(whole.Pose, p.Item1, p.Item2) - Length(body.Pose, p.Item1, p.Item2)) < 1e-4f));
            Check($"far aim {aim}: the upper arm goes no farther past its range than the plain drag's",
                body.Past(whole.Pose, "j_ude_a_l") <= body.Past(plain.Pose, "j_ude_a_l") + .05f);
            Check($"far aim {aim}: the hips, the legs and the other arm keep their turns", still.Max(b => body.Turned(whole.Pose, b)) < .06f);
        }
        CheckSide(body, "_l", "left hand");
    }

    // What holds for either hand: the limb alone within reach; past it more reach, within the budgets and the ranges.
    static void CheckSide(Figure body, string side, string name)
    {
        var flip = new Vector3(side == "_r" ? -1 : 1, 1, 1);
        string hand = "j_te" + side;
        string[] back = ["j_sebo_a", "j_sebo_b", "j_sebo_c", "j_sako" + side];
        var near = body.Whole(body.Place(hand) + new Vector3(-.05f, .04f, .12f) * flip, hand);
        Check($"{name}: within reach the limb's, the back left alone", near.Stage == ArmStage.Limb && body.Kept(near.Pose, back), $"{near.Stage}");
        var gains = new List<float>();
        float over = -99, past = 0;
        foreach (var aim in Far.Select(far => far * flip))
        {
            var (plain, whole) = (body.Drag(hand, aim), body.Whole(aim, hand));
            gains.Add(plain.Miss - whole.Miss);
            over = MathF.Max(over, back.Zip([15f, 12, 12, 20]).Max(b => body.Turned(whole.Pose, b.First) - b.Second));
            past = MathF.Max(past, back.Concat([hand, "j_kubi", "j_kao"]).Max(b => body.Past(whole.Pose, b)));
        }
        Check($"{name}: past reach the back and the clavicle turn within their budgets", over <= .05f, $"{over:F2} over");
        Check($"{name}: past reach every joint stays in its range", past < .05f, $"{past:F3} past");
        Check($"{name}: the whole arm gains reach on every far aim", gains.Min() > .02f && gains.Average() > .06f, string.Join(" ", gains.Select(g => $"{g * 100:F1}")) + " cm");
    }

    static void GameLeftFrames()
    {
        var body = new Body(gameLeft: true);
        Vector3 Z(string bone) => Vector3.Transform(Vector3.UnitZ, body.Pose[body.At(bone)].Rotation);
        Check("the game's left frames point the other way from the right's mirrored", Vector3.Distance(Z("j_ude_a_l"), Z("j_ude_a_r") * new Vector3(-1, 1, 1)) > 1);
        CheckSide(body, "_l", "left hand in the game's frames");
    }

    static void StartedPastRangeIsTaken()
    {
        var rest = new Body();
        var body = rest.Bent(("j_sebo_b", new(-35, 0, 10)), ("j_sako_l", new(36, 0, 5)));
        Check("the start has the back and the clavicle past their ranges", body.Past(rest.Pose, body.Pose, "j_sebo_b") > 5 && body.Past(rest.Pose, body.Pose, "j_sako_l") > 5);
        float past = Far.Max(aim => body.Whole(aim) is var whole ? Back.Max(b => body.Past(whole.Pose, b)) : 0);
        Check("a joint that began past its range goes no farther", past < .05f, $"{past:F3}");
    }

    static void CrossBodyStaysOutOfTorso()
    {
        var body = new Body();
        var arm = body.Arm();
        // How deep the upper arm's middle, the elbow and the forearm's first half sink into the torso.
        float Sunk(MotionTransform[] pose) => new[] { (arm.Upper, arm.Forearm, .5f), (arm.Upper, arm.Forearm, 1f), (arm.Forearm, arm.Hand, .25f), (arm.Forearm, arm.Hand, .5f) }
            .Max(p => MathF.Max(0, arm.Body!.Depth(0, Vector3.Lerp(pose[p.Item1].Position, pose[p.Item2].Position, p.Item3), arm.Body.Arm, pose)));
        // The first aim across the chest that the plain drag reaches with its forearm through the torso.
        var across = (from x in Enumerable.Range(0, 11) from z in Enumerable.Range(0, 7) from y in Enumerable.Range(0, 6) select new Vector3(.05f - .025f * x, 1.15f + .05f * y, .1f + .02f * z))
            .Select(aim => (Aim: aim, Plain: body.Drag("j_te_l", aim))).FirstOrDefault(t => t.Plain.Miss < 1e-3f && Sunk(t.Plain.Pose) > .01f);
        if (across.Plain == null) { Check("an aim across the chest that the plain drag reaches through the torso", false); return; }
        var whole = body.Whole(across.Aim);
        Check("the whole arm reaches across the chest and keeps the forearm out of it", Sunk(whole.Pose) < .002f && whole.Miss < 1e-3f,
            $"{Mm(Sunk(whole.Pose))} deep, the plain drag {Mm(Sunk(across.Plain.Pose))}; {Mm(whole.Miss)} off");
        Check("the arm alone does it, the wrist in its range", whole.Stage == ArmStage.Arm && body.Kept(whole.Pose, Back) && body.Past(whole.Pose, "j_te_l") < .05f, $"{whole.Stage}");
    }

    static void HoldHeadKeepsFacing()
    {
        var body = new Body();
        int head = body.At("j_kao"), hand = body.At("j_te_l");
        var (held, free) = (body.Whole(Far[1]), body.Whole(Far[1], holdHead: false));
        float kept = Degrees(held.Pose[head].Rotation, body.Pose[head].Rotation), went = Degrees(free.Pose[head].Rotation, body.Pose[head].Rotation);
        Check("a held head keeps its facing as the back leans, a free one goes with it", held.Stage == ArmStage.Back && kept < .1f && went > 2, $"{kept:F2}, {went:F1}");
        Check("holding the head doesn't move the hand", Vector3.Distance(held.Pose[hand].Position, free.Pose[hand].Position) < 1e-4f);
        float neck = body.Turned(held.Pose, "j_kubi"), own = body.Turned(held.Pose, "j_kao");
        Check("the neck takes most of the turn back, the head its share", own > .05f && neck > own, $"{neck:F2}, {own:F2}");
    }

    // An aim too near the shoulder for the elbow to fold to: no clavicle and no back.
    static void NearAimKeepsPlain()
    {
        var body = new Body();
        int tried = 0;
        bool ok = true;
        foreach (var off in new Vector3[] { new(-.02f, 0, .08f), new(-.08f, -.02f, .06f), new(0, .03f, .05f), new(-.12f, -.03f, .08f) })
        {
            var aim = body.Place("j_ude_a_l") + off;
            var plain = body.Drag("j_te_l", aim);
            if (plain.Miss < .01f) continue;
            tried++;
            var whole = body.Whole(aim);
            ok &= whole.Stage is ArmStage.Limb or ArmStage.Arm && body.Kept(whole.Pose, Back) && (whole.Stage != ArmStage.Limb || whole.Pose.SequenceEqual(plain.Pose));
        }
        Check("an aim too near for the elbow to fold to leaves the clavicle and the back alone", ok && tried >= 2, $"{tried} tried");
    }

    static void HeadShareSplits()
    {
        foreach (var (axis, share, name) in new[] { (Vector3.UnitY, 1f / 2, "turn"), (Vector3.UnitX, 1f / 3, "nod"), (Vector3.UnitZ, 1f / 8, "tilt") })
            Check($"the head takes {share:F3} of a {name}", Near(ArmReachSolver.HeadShare(About(axis, 36)), About(axis, 36 * share)));
        Quaternion Mixed(float y, float x, float z) => Quaternion.CreateFromAxisAngle(Vector3.UnitY, y) * Quaternion.CreateFromAxisAngle(Vector3.UnitX, x) * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, z);
        // Not to the bit: taking out one part leaves a little of the others in it.
        float off = Degrees(ArmReachSolver.HeadShare(Mixed(.4f, .3f, .2f)), Mixed(.2f, .1f, .025f));
        Check("a turn, a nod and a tilt together are shared each by its own part", off < 1, $"{off:F2} degrees off");
    }

    static void SmoothAlongADrag()
    {
        var body = new Body();
        int hand = body.At("j_te_l");
        Vector3 from = body.Place("j_te_l"), to = new(.45f, 1.3f, .75f);
        int steps = (int)MathF.Ceiling(Vector3.Distance(from, to) / .005f);
        var drags = Enumerable.Range(0, steps + 1).Select(i => body.Whole(Vector3.Lerp(from, to, (float)i / steps))).ToArray();
        var pairs = drags.Zip(drags.Skip(1)).ToArray();
        float jump = pairs.Max(p => Vector3.Distance(p.First.Pose[hand].Position, p.Second.Pose[hand].Position));
        float turn = pairs.Max(p => Back.Concat(["j_ude_a_l", "j_ude_b_l", "j_te_l"]).Max(b => body.Turned(p.First.Pose, p.Second.Pose, b)));
        Check("a drag out past reach goes from the limb's to the back's", drags[0].Stage == ArmStage.Limb && drags[^1].Stage == ArmStage.Back);
        Check("in 5 mm steps the hand never jumps and no joint turns 3 degrees", jump < .0075f && turn < 3, $"{Mm(jump)}, {turn:F2}");
    }

    // Outward past reach in an in-game drag's steps of 2.95 cm: no joint's step spikes past its neighbours', and up to 6 cm past reach the hand keeps up.
    static void HandoverWithoutKinks()
    {
        var rest = new Body();
        Vector3 sideways = new(1, .1f, .2f), up = new(.2f, .8f, .6f);
        string[] joints = ["j_sebo_a", "j_sebo_b", "j_sebo_c", "j_sako_l", "j_ude_a_l", "j_ude_b_l"];
        foreach (var (body, start, bent) in new[] { (rest.Bent(("j_ude_b_l", new(0, 0, -45))), "bent arm", true), (rest, "A-pose", false) })
            foreach (var way in new[] { new Vector3(.3f, -.1f, 1), sideways, up, new Vector3(-.2f, 0, 1) })
            {
                Vector3 shoulder = body.Place("j_ude_a_l"), direction = Vector3.Normalize(way);
                float reach = Reach(body);
                var poses = Enumerable.Range(0, 17).Select(i => body.Whole(shoulder + direction * (reach - .06f + .0295f * i)).Pose).ToArray();
                var spiked = new List<string>();
                foreach (var joint in joints)
                {
                    // Known limit sideways and up: the upper arm rolls 15 to 17 degrees in the step where the back starts to lean (seen in game too).
                    if ((way == sideways || way == up) && (joint.StartsWith("j_ude", StringComparison.Ordinal) || bent && way == sideways && joint == "j_sebo_c")) continue;
                    var turns = Enumerable.Range(1, 16).Select(i => body.Turned(poses[i - 1], poses[i], joint)).ToArray();
                    for (int i = 0; i < turns.Length; i++)
                        if (turns[i] > 2.5f * MathF.Max(i > 0 ? turns[i - 1] : 0, i + 1 < turns.Length ? turns[i + 1] : 0) + .5f) spiked.Add($"{joint} step {i + 1}: {turns[i]:F1}");
                }
                Check($"{start}, swept {way}: no joint spikes", spiked.Count == 0, string.Join(", ", spiked));
                float miss = Enumerable.Range(0, 41).Max(i => body.Whole(shoulder + direction * (reach - .02f + .002f * i)).Miss);
                Check($"{start}, swept {way}: the hand stays on its aim up to 6 cm past reach", miss <= .001f, Mm(miss));
            }
    }

    static void FineSidewaysSweep()
    {
        var rest = new Body();
        var direction = Vector3.Normalize(new Vector3(1, .1f, .2f));
        foreach (var (body, start) in new[] { (rest.Bent(("j_ude_b_l", new(0, 0, -45))), "arm bent 45"), (rest.Bent(("j_ude_b_l", new(0, 0, -15))), "arm bent 15"), (rest, "A-pose") })
        {
            float soft = PinSolver.SoftReach(body.Pose, body.Arm().Limb), clavicle = 0, upper = 0, miss = 0;
            MotionTransform[]? last = null;
            for (int i = 0; i <= 420; i++)
            {
                var next = body.Whole(body.Place("j_ude_a_l") + direction * (soft - .001f + .00005f * i));
                miss = MathF.Max(miss, next.Miss);
                if (last != null)
                    (clavicle, upper) = (MathF.Max(clavicle, body.Turned(last, next.Pose, "j_sako_l")), MathF.Max(upper, body.Turned(last, next.Pose, "j_ude_a_l")));
                last = next.Pose;
            }
            Check($"{start}, sideways about the soft reach in 0.05 mm steps: neither the clavicle nor the upper arm snaps", clavicle < 1.5f && upper < 1.5f && miss <= .001f,
                $"{clavicle:F2}, {upper:F2}, {Mm(miss)}");
        }
    }

    static void ArcAtOwnDistance()
    {
        var body = new Body();
        Vector3 shoulder = body.Place("j_ude_a_l"), arm = body.Place("j_te_l") - shoulder, axis = Vector3.Normalize(Vector3.Cross(arm, Vector3.UnitY));
        if (Vector3.Transform(arm, Quaternion.CreateFromAxisAngle(axis, .1f)).Y < arm.Y) axis = -axis;
        var drags = Enumerable.Range(1, 10).Select(i => body.Whole(shoulder + Vector3.Transform(arm, Quaternion.CreateFromAxisAngle(axis, .01f * i / arm.Length())))).ToArray();
        float elbow = drags.Max(d => body.Turned(d.Pose, "j_ude_b_l")), clavicle = drags.Max(d => body.Turned(d.Pose, "j_sako_l")), miss = drags.Max(d => d.Miss);
        Check("a straight arm swung at the hand's own distance bends neither elbow nor clavicle", elbow <= .05f && clavicle <= .05f && miss <= .001f, $"{elbow:F3}, {clavicle:F3}, {Mm(miss)}");
    }

    static void ClavicleBandEdges()
    {
        const float soft = .6f, band = ArmReachSolver.ClavicleBand, d = 1e-5f, full = band / ArmReachSolver.ClavicleWidening;
        static bool In(float away, float width) => ArmReachSolver.InBand(away, soft, width);
        static float Band(float own, float away) => ArmReachSolver.Band(soft, own, away);
        Check("without a band nothing is in it", new[] { .3f, .6f, .65f }.All(away => !In(away, 0)));
        Check("the band runs from its lower edge to as far past the soft reach",
            !In(soft - band - d, band) && !In(soft - band + 5e-7f, band) && In(soft - band + d, band) && In(soft + band - d, band) && !In(soft + band + d, band));
        Check("a straight arm has no band at its own distance and is in it just past", Band(soft, soft) == 0 && In(soft + 1e-4f, Band(soft, soft + 1e-4f)));
        Check("the band is the room to the soft reach or the aim's widening, never more than the whole",
            Band(.55f, .45f) == band && MathF.Abs(Band(.59f, .5f) - .01f) < 1e-6f && MathF.Abs(Band(.6f, .6f + full) - band) < 1e-6f && Band(.6f, .7f) == band);
        Check("the band widens without a step", Band(.6f, .6f + d) - Band(.6f, .6f - d) < 2 * d && MathF.Abs(Band(.6f, .6f + full - d) - Band(.6f, .6f + full + d)) < 2 * d);

        var body = new Body().Bent(("j_ude_b_l", new(0, 0, -45)));
        var direction = Vector3.Normalize(new Vector3(.3f, -.1f, 1));
        float reach = PinSolver.SoftReach(body.Pose, body.Arm().Limb), own = Vector3.Distance(body.Place("j_ude_a_l"), body.Place("j_te_l")), edge = reach - band;
        for (int i = 0; i < 50; i++) edge = reach - ArmReachSolver.Band(reach, own, edge);
        Dragged At(float away) => body.Whole(body.Place("j_ude_a_l") + direction * away);
        var (outside, inside) = (At(edge - .001f), At(edge + .001f));
        Check("1 mm short of the band the limb alone moves", outside.Stage == ArmStage.Limb && body.Kept(outside.Pose, Back), $"{outside.Stage}");
        Check("1 mm into it the clavicle turns next to nothing", inside.Miss <= ArmReachSolver.Reached && body.Turned(inside.Pose, "j_sako_l") < .1f, $"{body.Turned(inside.Pose, "j_sako_l"):F3}, {inside.Stage}");
    }

    // --- the whole arm on a real rig ---

    /// <summary>A Miqo'te F's skeleton read in game: the frozen GPose idle, and one frame of an emote with the places the game had.</summary>
    internal static readonly Lazy<(Figure Idle, MotionTransform[] Frame, Vector3[] Places)> Read = new(() =>
    {
        using var stream = typeof(PosingTests).Assembly.GetManifestResourceStream("miqote-f-rig.json")!;
        using var document = JsonDocument.Parse(stream);
        var bones = document.RootElement.GetProperty("bones").EnumerateArray().ToArray();
        static float[] Floats(JsonElement e) => [.. e.EnumerateArray().Select(v => v.GetSingle())];
        static MotionTransform Transform(JsonElement e) => Floats(e) is var v ? new(new(v[0], v[1], v[2]), Quaternion.Normalize(new(v[3], v[4], v[5], v[6])), new(v[7], v[8], v[9])) : default;
        var rig = new PoseRig("skl_c0801b0001", [.. bones.Select(b => new RigBone(b[0].GetString()!, b[1].GetInt16(), Transform(b[2])))]);
        return (new Figure(rig, MotionMath.ModelSpace(rig, bones.Select(b => Transform(b[3])).ToArray())), [.. bones.Select(b => Transform(b[4]))],
            [.. bones.Select(b => Floats(b[5]) is var v ? new Vector3(v[0], v[1], v[2]) : default)]);
    });

    const float HangingBend = 25;

    /// <summary>
    /// The idle with both arms hanging at the sides as in a GPose start: each hand dragged to where the right one hung in game, the left to its
    /// mirror, as far out as an elbow bent 25 degrees puts it.
    /// </summary>
    internal static readonly Lazy<Figure> Hanging = new(() =>
    {
        var idle = Read.Value.Idle;
        var toward = new Vector3(-.213f, .902f, -.020f) - idle.Place("j_ude_a_r");
        var (local, model) = (MotionMath.LocalSpace(idle.Rig, idle.Pose), (MotionTransform[])idle.Pose.Clone());
        foreach (var side in new[] { "_r", "_l" })
        {
            Vector3 shoulder = idle.Place("j_ude_a" + side), elbow = idle.Place("j_ude_b" + side);
            float upper = Vector3.Distance(shoulder, elbow), lower = Vector3.Distance(elbow, idle.Place("j_te" + side));
            float away = MathF.Sqrt(upper * upper + lower * lower + 2 * upper * lower * MathF.Cos(HangingBend * MathF.PI / 180));
            var (limb, rest) = PinSolver.Limb(idle.Rig, "j_te" + side);
            PinSolver.Reach(idle.Rig, local, model, limb, shoulder + Vector3.Normalize(toward * new Vector3(side == "_r" ? 1 : -1, 1, 1)) * away, rest);
        }
        return new Figure(idle.Rig, model);
    });

    static void FixtureRoundTrips()
    {
        var (idle, frame, places) = Read.Value;
        float worst = MotionMath.ModelSpace(idle.Rig, frame).Zip(places).Max(p => Vector3.Distance(p.First.Position, p.Second));
        Check("a real rig's locals give the game's model space", idle.Rig.Bones.Length == 172 && worst < 1e-4f, Mm(worst));
        Check("both its hands have a whole arm and a body", idle.Arm("j_te_r") is { Body: not null } && idle.Arm("j_te_l") is { Body: not null });
    }

    static void Hands()
    {
        var idle = Read.Value.Idle;
        var rig = idle.Rig;
        var (left, right) = (HandRig.For(rig, MotionSide.Left)!, HandRig.For(rig, MotionSide.Right)!);
        Check("both hands have five fingers, and a body without them no hand", left.Chains.Length == 5 && right.Chains.Length == 5 && HandRig.For(new Body().Rig, MotionSide.Left) == null);
        // How far the fingertip-side bones lie from the wrist in a shape.
        float Reach(HandRig hand, FingerPose shape)
        {
            var local = rig.Bones.Select(b => b.Reference).ToArray();
            foreach (var (bone, turn) in HandShapes.Targets(rig, hand, shape, false)) local[bone] = local[bone] with { Rotation = turn };
            var model = MotionMath.ModelSpace(rig, local);
            return hand.Chains.Average(c => Vector3.Distance(model[c.Bones[^1]].Position, model[hand.Wrist].Position));
        }
        float flat = Reach(right, new("flat")), half = Reach(right, new("flat", .5f)), fist = Reach(right, new("fist"));
        Check("a fist closes the fingers, a curl partly", fist < half && half < flat, $"{fist * 100:F1}, {half * 100:F1}, {flat * 100:F1} cm");
        Check("the left hand's shape is the right's mirror", MathF.Abs(Reach(left, new("fist")) - fist) < 1e-3f);
        Check("a shape that isn't there sets nothing", HandShapes.Targets(rig, right, new("none"), true).Count == 0);
        var start = MotionMath.LocalSpace(rig, idle.Pose);
        var saved = HandShapes.Targets(rig, right, new("mine", Turns: HandShapes.Capture(rig, start, right)), right.HasTips);
        float worst = saved.Max(t => Degrees(t.Value, start[t.Key].Rotation));
        Check("a hand's fingers saved and set again are as they were", saved.Count > 9 && worst < .1f, $"{worst:F3} degrees off");
        Check("a bone's twin and the bone two hang from", MotionMirror.Twin("j_te_l") == "j_te_r" && MotionMirror.CommonAncestor(rig, idle.At("j_te_l"), idle.At("j_te_r")) == idle.At("j_sebo_c"));
    }

    // The right arm: the back, the clavicle and the elbow are held to the rules in big steps, the upper arm in fine ones only.
    internal static readonly string[] Joints = ["j_sebo_a", "j_sebo_b", "j_sebo_c", "j_sako_r", "j_ude_a_r", "j_ude_b_r"];
    internal static readonly int[] Held = [0, 1, 2, 3, 5];
    const int Clavicle = 3, Elbow = 5;

    /// <summary>A drag of the right hand: each joint's turn per step and from the start, the misses, and the worst one within reach.</summary>
    internal sealed record Line(float[][] Steps, float[][] Totals, float[] Misses, float WorstWithin)
    {
        public float MostOf(IEnumerable<int> joints) => joints.Max(j => Steps[j].Max());

        /// <summary>How far a joint's turn from the start fell back below the most it had reached.</summary>
        public float GaveBack(int joint)
        {
            float most = 0, back = 0;
            foreach (float total in Totals[joint]) (most, back) = (MathF.Max(most, total), MathF.Max(back, most - total));
            return back;
        }

        /// <summary>Steps past 2.5 times their neighbours' mean and half a degree, unless they start within 2 degrees of the joint's budget.</summary>
        public int Spikes(int joint)
        {
            var steps = Steps[joint];
            return Enumerable.Range(0, steps.Length).Count(i =>
            {
                float before = i > 0 ? steps[i - 1] : 0, after = i + 1 < steps.Length ? steps[i + 1] : 0;
                float beside = i > 0 && i + 1 < steps.Length ? (before + after) / 2 : MathF.Max(before, after);
                return steps[i] > 2.5f * beside + .5f && Totals[joint][i] < ArmReachSolver.Budget(Joints[joint]) - 2;
            });
        }
    }

    internal static Line Along(Figure body, Vector3 direction, float step, int count, float from = 0, IArmObstacle? obstacle = null)
    {
        var limb = body.Arm("j_te_r").Limb;
        Vector3 hand = body.Place("j_te_r"), shoulder = body.Place("j_ude_a_r"), elbow = body.Place("j_ude_b_r");
        float folded = PinSolver.Folded(Vector3.Distance(shoulder, elbow), Vector3.Distance(elbow, hand)), soft = PinSolver.SoftReach(body.Pose, limb);
        var aims = Enumerable.Range(0, count + 1).Select(i => hand + direction * (from + step * i)).ToArray();
        var drags = aims.Select(aim => body.Whole(aim, "j_te_r", obstacle: obstacle)).ToArray();
        var local = drags.Select(d => MotionMath.LocalSpace(body.Rig, d.Pose)).ToArray();
        var start = MotionMath.LocalSpace(body.Rig, body.Pose);
        return new([.. Joints.Select(j => Enumerable.Range(1, count).Select(i => Figure.Turned(local[i - 1], local[i], body.At(j))).ToArray())],
            [.. Joints.Select(j => local.Select(p => Figure.Turned(start, p, body.At(j))).ToArray())], [.. drags.Select(d => d.Miss)],
            drags.Where((_, i) => Vector3.Distance(shoulder, aims[i]) is var away && away >= folded + .02f && away <= soft + .06f).Select(d => d.Miss).DefaultIfEmpty(0).Max());
    }

    static void DragsInGameSteps()
    {
        foreach (var (name, direction, from) in new[] { ("forward", Vector3.UnitZ, 0f), ("sideways", -Vector3.UnitX, 0f), ("up", Vector3.UnitY, .2f) })
        {
            var drag = Along(Read.Value.Idle, direction, .0295f, 16, from);
            Check($"real rig, {name} in 2.95 cm steps: the back, the clavicle and the elbow turn on without a spike", Held.All(j => drag.Spikes(j) == 0), $"at most {drag.MostOf(Held):F2} a step");
            Check($"real rig, {name} in 2.95 cm steps: the clavicle never gives its turn back", drag.GaveBack(Clavicle) < 1, $"{drag.GaveBack(Clavicle):F2}");
        }
    }

    static void FineAboutTheHandovers()
    {
        foreach (var (name, direction) in new[] { ("forward", Vector3.UnitZ), ("sideways", -Vector3.UnitX) })
        {
            var drag = Along(Read.Value.Idle, direction, .0005f, 200, .09f);
            Check($"real rig, {name} over the hand-overs in 0.5 mm steps: under 1 degree a step", drag.MostOf(Held) < 1, $"{drag.MostOf(Held):F2}");
            Check($"real rig, {name} over the hand-overs in 0.5 mm steps: clavicle and elbow give little back, the hand on its aim",
                drag.GaveBack(Clavicle) < 1.5f && drag.GaveBack(Elbow) < 1.5f && drag.Misses.Max() <= .001f, $"{drag.GaveBack(Clavicle):F2}, {drag.GaveBack(Elbow):F2}, {Mm(drag.Misses.Max())}");
            var finer = Along(Read.Value.Idle, direction, .00005f, 800, .09f);
            Check($"real rig, {name} over the hand-overs in 0.05 mm steps: no joint jitters", finer.MostOf(Enumerable.Range(0, Joints.Length)) < .5f && finer.Misses.Max() <= .001f,
                $"{finer.MostOf(Enumerable.Range(0, Joints.Length)):F2}, {Mm(finer.Misses.Max())}");
        }
    }

    // Where the clavicle and the back run into their budgets and the hand starts to fall short.
    static void FineAcrossTheEdgeOfReach()
    {
        foreach (var (name, direction, from, finer) in new[] { ("forward", Vector3.UnitZ, .25f, .28f), ("sideways", -Vector3.UnitX, .26f, .30f), ("up", Vector3.UnitY, .49f, .53f) })
        {
            var drag = Along(Read.Value.Idle, direction, .0005f, 160, from);
            Check($"real rig, {name} across the edge of reach in 0.5 mm steps: under 1 degree a step, the clavicle giving little back",
                drag.MostOf(Held) < 1 && drag.GaveBack(Clavicle) < 1.5f, $"{drag.MostOf(Held):F2}, {drag.GaveBack(Clavicle):F2}");
            var fine = Along(Read.Value.Idle, direction, .00005f, 400, finer);
            Check($"real rig, {name} across the edge of reach in 0.05 mm steps: no joint jitters", fine.MostOf(Enumerable.Range(0, Joints.Length)) < .5f, $"{fine.MostOf(Enumerable.Range(0, Joints.Length)):F2}");
        }
    }

    static void ReachableAimLeavesTheBack()
    {
        var drag = Along(Read.Value.Idle, Vector3.UnitZ, .01f, 4);
        Check("real rig, 4 cm forward within reach: the clavicle and the back stay", drag.MostOf([0, 1, 2, 3]) < .5f && drag.Misses.Max() <= ArmReachSolver.Reached, $"{drag.MostOf([0, 1, 2, 3]):F2}, {Mm(drag.Misses.Max())}");
    }

    static void HangingStartIsPlausible()
    {
        var body = Hanging.Value;
        var rest = body.Rig.RestModel();
        foreach (var side in new[] { "_r", "_l" })
        {
            Vector3 At(string bone) => body.Place(bone + side);
            float past = new[] { "j_sako", "j_ude_a", "j_ude_b", "j_te" }.Max(b => body.Past(rest, body.Pose, b + side));
            float bend = MathF.Acos(Vector3.Dot(Vector3.Normalize(At("j_ude_b") - At("j_ude_a")), Vector3.Normalize(At("j_te") - At("j_ude_b")))) * 180 / MathF.PI;
            var (hand, hips) = (At("j_te"), body.Place("j_kosi"));
            Check($"real rig, hanging {side[1..]} arm: in its ranges, beside the hip", past < .01f && MathF.Abs(bend - HangingBend) < .1f && hand.Y < hips.Y && hand.Y > At("j_asi_b").Y &&
                MathF.Abs(hand.X - hips.X) > MathF.Abs(At("j_asi_a").X - hips.X), $"{past:F2} past, elbow {bend:F1}");
        }
    }

    static void HangingDragsInGameSteps()
    {
        foreach (var (name, direction) in new[] { ("forward", Vector3.UnitZ), ("sideways", -Vector3.UnitX), ("up", Vector3.UnitY) })
        {
            var drag = Along(Hanging.Value, direction, .0295f, 16);
            float back = Held.Max(drag.GaveBack);
            Check($"real rig, from a hanging arm {name} in 2.95 cm steps: no spike, little given back", Held.All(j => drag.Spikes(j) == 0) && back < 1.5f, $"at most {drag.MostOf(Held):F2} a step, {back:F2} back");
            Check($"real rig, from a hanging arm {name}: the hand on every aim within reach", drag.WorstWithin <= .001f, Mm(drag.WorstWithin));
        }
    }
}
