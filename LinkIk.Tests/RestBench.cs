using LinkIk;
using LinkIk.Posing;
using System.Diagnostics;
using System.Numerics;

// "rests <folder> [name] [timed]": how natural a hand looks that was let go on a body (docs/posing.md).
static class RestBench
{
    /// <summary>
    /// One hand let go. Lengths in metres, angles in degrees, times in milliseconds of the processor. Back: how far past straight the most bent back base, middle and end joint lie, those
    /// left out that lie no further back than where the drag began; Spare: how far the wrist is from the nearest limit; Leaned: how deep the palm or a finger lies in the bodies as the pose let go of has them,
    /// the back's skin leaned with it.
    /// </summary>
    sealed record Rest(string Name, string Pose, string Place, string Shape, bool Left, bool Whole, bool Settled, float[] Back, float Wrist, float Spare, float Turned, float Palm, float Finger, float Gap,
        int Touching, double Took, double Frame, float Leaned);

    /// <summary>How far back a base, a middle and an end joint may go, degrees.</summary>
    internal static readonly float[] Natural = [30, 5, 10];

    static readonly string[] Bodies = ["standing", "striding", "sitting"], Arms = ["hanging", "forward"], Shapes = ["flat", "relaxed", "cupped", "grip"];

    public static bool Table(string folder, string only, bool timed)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        if (timed) Process.GetCurrentProcess().PriorityClass = ProcessPriorityClass.High;
        var all = new List<Rest>[files.Length];
        Parallel.For(0, files.Length, new() { MaxDegreeOfParallelism = timed ? 1 : 6 }, i => all[i] = Let(folder, files[i], timed));
        var rests = all.SelectMany(r => r).ToArray();
        static float At(IEnumerable<float> values, double share) => values.Order().ToArray() is { Length: > 0 } v ? v[Math.Min(v.Length - 1, (int)(v.Length * share))] : 0;
        void Line(string name, IEnumerable<Rest> some)
        {
            var of = some.ToArray();
            var on = of.Where(r => r.Settled).ToArray();
            if (on.Length == 0) return;
            string Joint(int j) => $"{100f * on.Count(r => r.Back[j] > Natural[j] + .5f) / on.Length,5:F1}% {At(on.Select(r => r.Back[j]), .5),3:F0} {on.Max(r => r.Back[j]),3:F0}";
            Console.WriteLine($"{name,-22} {of.Length,6} {on.Length,6} | {Joint(0)} | {Joint(1)} | {Joint(2)} | {100f * on.Count(r => r.Back[0] > 10) / on.Length,5:F1}% | {At(on.Select(r => r.Wrist), .5),4:F0} {At(on.Select(r => r.Wrist), .95),4:F0} {100f * on.Count(r => r.Spare < 15) / on.Length,5:F1}% | " +
                $"{At(on.Select(r => r.Turned), .5),4:F0} {At(on.Select(r => r.Turned), .95),4:F0} {on.Max(r => r.Turned),4:F0} | {of.Count(r => r.Palm > .0005f),4} {of.Count(r => r.Finger > HandContactDrag.TipInside + .002f),4} {of.Max(r => r.Finger) * 1000,4:F0} {100f * on.Count(r => r.Finger > HandContactDrag.FingerRadius + .002f) / on.Length,5:F1}% | " +
                $"{on.Count(r => MathF.Abs(r.Gap) <= .002f),6} {on.Count(r => r.Touching > 0),6} {on.Count(r => r.Touching > 2),6} {on.Sum(r => r.Touching),6} | {of.Average(r => r.Frame),5:F2} {of.Average(r => r.Took),5:F1} {At(of.Select(r => (float)r.Took), .95),5:F1} | " +
                $"{of.Count(r => r.Leaned > HandContactDrag.TipInside + .002f),4} {of.Max(r => r.Leaned) * 1000,4:F0}");
        }
        Console.WriteLine("drops, settled | bent back past where the drag began: base joints over 30, middle over 5, end over 10 (share, median, worst) | base over 10 | wrist off its rest (median, 95 %, within 15 of a limit) | letting go turns the hand (median, 95 %, most) | palm in, finger in, mm, over 10 mm of those settled | at gap, touch, three fingers, fingers | ms a frame, a release, 95 % | in the leaned bodies, mm");
        foreach (var by in new Func<Rest, string>[] { r => r.Place, r => r.Pose, r => r.Shape, r => r.Left ? "left" : "right", r => r.Whole ? "whole arm" : "limb" })
            foreach (var group in rests.GroupBy(by).OrderBy(g => g.Key)) Line(group.Key, group);
        Line("all", rests);
        string Say(Rest r) => $"  {r.Name} {r.Pose}, {r.Place}, {r.Shape}, {(r.Left ? "left" : "right")} {(r.Whole ? "whole arm" : "limb")}{(r.Settled ? "" : ", not settled")}: back {r.Back[0]:F0} {r.Back[1]:F0} {r.Back[2]:F0}, wrist {r.Wrist:F0}, turned {r.Turned:F0}, finger {r.Finger * 1000:F0} mm in";
        Console.WriteLine("the joints bent back most:");
        foreach (var r in rests.Where(r => r.Settled).OrderByDescending(r => Enumerable.Range(0, 3).Max(j => r.Back[j] - Natural[j])).Take(12)) Console.WriteLine(Say(r));
        Console.WriteLine("the deepest fingers:");
        foreach (var r in rests.OrderByDescending(r => r.Finger).Take(8)) Console.WriteLine(Say(r));
        Console.WriteLine("the deepest in the leaned bodies:");
        foreach (var r in rests.OrderByDescending(r => r.Leaned).Take(8)) Console.WriteLine($"{Say(r)}, {r.Leaned * 1000:F0} mm leaned");
        bool good = rests.Length > 0 && !rests.Any(r => r.Palm > .0005f) && !rests.Any(r => r.Settled && Enumerable.Range(0, 3).Any(j => r.Back[j] > Natural[j] + .5f));
        Console.WriteLine(good ? "\nrests: no joint bent back too far, no palm inside" : "\nrests: FAILED");
        return good;
    }

    [System.Runtime.InteropServices.DllImport("kernel32")] static extern bool QueryThreadCycleTime(nint thread, out ulong cycles);
    [System.Runtime.InteropServices.DllImport("kernel32")] static extern nint GetCurrentThread();
    static readonly double CyclesEach = Each();
    static ulong Cycles() => QueryThreadCycleTime(GetCurrentThread(), out ulong cycles) ? cycles : 0;

    static double Each()
    {
        double most = 0;
        for (int i = 0; i < 20; i++)
        {
            var (clock, from) = (Stopwatch.StartNew(), Cycles());
            while (clock.ElapsedMilliseconds < 5) { }
            most = Math.Max(most, (Cycles() - from) / clock.Elapsed.TotalMilliseconds);
        }
        return most;
    }

    static float Degrees(Quaternion a, Quaternion b) => 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(Quaternion.Normalize(a), Quaternion.Normalize(b))), 0, 1)) * 180 / MathF.PI;

    /// <summary>A bone's (twist, swing, bend) off its rest, degrees; a finger's bend is negative toward the palm.</summary>
    static Vector3 Angles(PoseRig rig, MotionTransform[] locals, int bone) => JointLimits.Angles(rig.Bones[bone].Reference.Rotation, locals[bone].Rotation);

    /// <summary>How far past straight the most bent back base, middle and end joint of the four fingers lie in a pose, those left out that lie no further back than in the start.</summary>
    internal static float[] Back(PoseRig rig, PalmRig palm, MotionTransform[] start, MotionTransform[] pose)
    {
        var (from, to) = (MotionMath.LocalSpace(rig, start), MotionMath.LocalSpace(rig, pose));
        var back = new float[3];
        foreach (var chain in palm.Fingers.Chains.Where(c => c.Finger != HandFinger.Thumb))
            for (int j = 0; j < chain.Bones.Length; j++)
                if (Angles(rig, to, chain.Bones[j]).Z is var now && now > Angles(rig, from, chain.Bones[j]).Z + .5f)
                    back[j] = MathF.Max(back[j], now);
        return back;
    }

    static List<Rest> Let(string folder, string file, bool timed)
    {
        var input = ReaderCases.Load(file);
        var (rig, skin) = (ContactBench.Rig(input), ContactSkin.From(ReaderCases.Reader(folder).Read(input)));
        // The fingers' end joints, which body mods' skeletons have and the game's own don't: on all but the men's.
        if (!Path.GetFileName(file).StartsWith("mens"))
            foreach (string finger in new[] { "hito", "naka", "kusu", "ko" })
                foreach (string side in new[] { "_l", "_r" })
                    if (MotionMath.Index(rig) is var known && !known.ContainsKey($"iv_{finger}_c{side}") && known.TryGetValue($"j_{finger}_b{side}", out int middle))
                        rig = new(rig.Name, rig.Bones.Add(new($"iv_{finger}_c{side}", (short)middle, new(rig.Bones[middle].Reference.Position / 2, Quaternion.Identity, Vector3.One))));
        var index = MotionMath.Index(rig);
        var rests = new List<Rest>();
        int turn = 0;
        foreach (string body in Bodies)
        {
            var (local, model) = (MotionMath.LocalSpace(rig, rig.RestModel()), rig.RestModel());
            Vector3 At(string bone) => model[index[bone]].Position;
            float arm = Vector3.Distance(At("j_ude_a_l"), At("j_ude_b_l")) + Vector3.Distance(At("j_ude_b_l"), At("j_te_l"));
            void Reach(string end, Vector3 aim) { var (chain, line) = PinSolver.Limb(rig, end); PinSolver.Reach(rig, local, model, chain, aim, line); }
            foreach (string side in new[] { "_l", "_r" })
            {
                float x = side == "_l" ? 1 : -1;
                float upper = Vector3.Distance(At("j_asi_a" + side), At("j_asi_b" + side)), lower = Vector3.Distance(At("j_asi_b" + side), At("j_asi_d" + side));
                if (body == "sitting") Reach("j_asi_d" + side, At("j_asi_a" + side) + new Vector3(.03f * x, -lower, upper));
                if (body == "striding") Reach("j_asi_d" + side, At("j_asi_a" + side) + new Vector3(.02f * x, -.93f, side == "_l" ? .3f : -.25f) * (upper + lower));
                Reach("j_te" + side, At("j_ude_a" + side) + Vector3.Normalize(new(.18f * x, -1, .03f)) * arm * .97f);
            }
            var pose = skin.Pose(rig, model);
            var alone = SurfaceBuilder.Build(new ContactBody(1, skin, pose, Matrix4x4.Identity));
            foreach (string side in new[] { "_l", "_r" })
            {
                string hand = "j_te" + side, across = side == "_l" ? "_r" : "_l";
                var world = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, (body == "sitting" ? 1.5f : .9f) * arm);
                var surface = new ContactSurface(SurfaceBuilder.Build(new ContactBody(1, skin, pose, Matrix4x4.Identity, LimbBones.Names(rig, hand)), new ContactBody(2, skin, pose, world)), Matrix4x4.Identity);
                var spots = Places(alone, At, side).Concat(Places(alone, At, across).Where(p => p.Name is "belly" or "chest" or "hip front" or "hip side" or "thigh front" or "waist side")
                    .Select(p => (Name: "partner's " + p.Name, At: Vector3.Transform(p.At, world), Out: Vector3.TransformNormal(p.Out, world)))).ToList();
                foreach (var (name, on, from) in new[] { ("shoulder", Vector3.Lerp(At("j_ude_a" + across), At("j_kubi"), .25f), new Vector3(0, 1, .35f)), ("upper arm", Vector3.Lerp(At("j_ude_a" + across), At("j_ude_b" + across), .5f), new Vector3(side == "_l" ? -.6f : .6f, 0, 1)) })
                    if (alone.Raycast(on + Vector3.Normalize(from) * .4f, -Vector3.Normalize(from), 1, true) is { } hit)
                    {
                        spots.Add((name, hit.Point, alone.PatchNormal(hit)));
                        spots.Add(("partner's " + name, Vector3.Transform(hit.Point, world), Vector3.TransformNormal(alone.PatchNormal(hit), world)));
                    }
                foreach (string held in Arms)
                {
                    var (begun, start) = ((MotionTransform[])local.Clone(), (MotionTransform[])model.Clone());
                    if (held == "forward")
                    {
                        var (limb, line) = PinSolver.Limb(rig, hand);
                        PinSolver.Reach(rig, begun, start, limb, At("j_ude_a" + side) + new Vector3(side == "_l" ? .25f : -.25f, -.45f, .6f) * arm, line);
                    }
                    var fingers = HandRig.For(rig, side == "_l" ? MotionSide.Left : MotionSide.Right)!;
                    foreach (string shape in Shapes)
                    {
                        var shaped = (MotionTransform[])begun.Clone();
                        foreach (var (bone, to) in HandShapes.Targets(rig, fingers, new(shape), true)) shaped[bone] = shaped[bone] with { Rotation = to };
                        var began = MotionMath.ModelSpace(rig, shaped);
                        var obstacle = new PosedSurface(surface, rig, began, ArmReachSolver.Chain(rig, hand)!.Touched(true), 1, limb: LimbBones.Of(rig, hand));
                        foreach (var (name, on, away) in spots)
                        {
                            // Every other one by the limb alone, from 1 to 5.5 cm off the skin.
                            bool whole = turn % 2 == 0;
                            float off = new[] { .01f, .025f, .04f, .055f }[turn / 2 % 4];
                            if (turn++ % 5 != 0 && timed) continue;
                            var drag = whole ? ContactArm.Whole(rig, hand)! : ContactArm.Limb(rig, hand)!;
                            drag.Obstacle = obstacle;
                            var contact = HandContactDrag.For(rig, hand, drag, whole ? ContactArm.Limb(rig, hand) : null)!;
                            (contact.Surface, contact.OwnActor) = (surface, 1);
                            if (!timed) contact.FullBudget = contact.LiftBudget = contact.OtherBudget = 1e6;
                            var palm = contact.Palm;
                            // The aim that has the plain drag's palm there.
                            var (goal, last) = (on + away * off, on);
                            for (int i = 0; i < 5; i++) last += goal - palm.CentreOf(drag.MoveTo(began, last, 0)[palm.Hand]);
                            MotionTransform[] shown = null!;
                            const int steps = 12;
                            ulong from = Cycles();
                            for (int i = 1; i <= steps; i++)
                            {
                                var aim = Vector3.Lerp(began[palm.Hand].Position, last, i / (float)steps);
                                shown = contact.Apply(began, drag.MoveTo(began, aim, 0), aim, 0, false);
                                drag.Keep();
                            }
                            double frame = (Cycles() - from) / CyclesEach / steps;
                            from = Cycles();
                            var let = contact.Apply(began, drag.MoveTo(began, last, 0), last, 0, true);
                            double took = (Cycles() - from) / CyclesEach;
                            var did = contact.Last!;
                            var locals = MotionMath.LocalSpace(rig, let);
                            var (wrist, limit) = (Angles(rig, locals, palm.Hand), JointLimits.For(rig, palm.Hand)!.Value);
                            static float Spare(JointRange range, float value) => MathF.Min(value - range.Lo, range.Hi - value);
                            rests.Add(new(Path.GetFileNameWithoutExtension(file), $"{body}, {held}", name, shape, side == "_l", whole, did is { Snapped: true, OutOfReach: false }, Back(rig, palm, began, let),
                                Degrees(rig.Bones[palm.Hand].Reference.Rotation, locals[palm.Hand].Rotation), MathF.Min(Spare(limit.Twist, wrist.X), MathF.Min(Spare(limit.SwingY, wrist.Y), Spare(limit.SwingZ, wrist.Z))),
                                Degrees(shown[palm.Hand].Rotation, let[palm.Hand].Rotation), -surface.Signed(palm.CentreOf(let[palm.Hand]), .15f, out _, true),
                                palm.Fingers.Chains.Max(c => ContactBench.Along(c, let).Max(x => -surface.Signed(x, .15f, out _, true))), (did.Gap ?? 0) - did.TargetGap - did.Lifted, did.Touching.Length, took, frame,
                                palm.Fingers.Chains.SelectMany(c => ContactBench.Along(c, let)).Append(palm.CentreOf(let[palm.Hand])).Max(x => Enumerable.Range(0, obstacle.Exact.Parts).Max(part => obstacle.Exact.Depth(part, x, .06f, let) - .06f))));
                        }
                    }
                }
            }
        }
        return rests;
    }

    /// <summary>Places on one side of a body, on its skin, and which way that faces.</summary>
    static IEnumerable<(string Name, Vector3 At, Vector3 Out)> Places(BodySurface body, Func<string, Vector3> at, string side)
    {
        var aside = new Vector3(side == "_l" ? 1 : -1, 0, 0);
        Vector3 root = at("j_asi_a" + side), knee = at("j_asi_b" + side), down = Vector3.Normalize(knee - root), front = Vector3.Normalize(Vector3.Cross(down, Vector3.UnitX)), outer = Vector3.Normalize(Vector3.Cross(front, down));
        if (Vector3.Dot(outer, aside) < 0) outer = -outer;
        Vector3 Along(float share) => Vector3.Lerp(root, knee, share);
        foreach (var (name, on, from, far) in new[]
        {
            ("hip front", root + new Vector3(0, .02f, 0), Vector3.UnitZ, .4f), ("hip side", root, aside, .4f), ("butt", root, -Vector3.UnitZ, .4f), ("thigh top front", Along(.2f), front, .4f), ("thigh front", Along(.45f), front, .4f),
            ("thigh outer", Along(.4f), outer, .4f), ("thigh inner", Along(.45f), -outer, MathF.Abs(Along(.45f).X)), ("belly", at("j_sebo_a") + aside * .03f, Vector3.UnitZ, .4f), ("waist side", at("j_sebo_a"), aside, .4f),
            ("lower back", at("j_sebo_a") + aside * .05f, -Vector3.UnitZ, .4f), ("chest", at("j_sebo_c") + aside * .06f, Vector3.UnitZ, .4f),
        })
            if (body.Raycast(on + from * far, -from, 1, true) is { } hit)
                yield return (name, hit.Point, body.PatchNormal(hit));
    }
}
