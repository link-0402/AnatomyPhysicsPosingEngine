using LinkIk;
using LinkIk.Posing;
using System.Diagnostics;
using System.Numerics;

// "contact <folder> [name]": palms settled on real characters and on a second one in front of them, and legs crossed (docs/posing.md).
static class ContactBench
{
    /// <summary>The bones of a character's skeletons as one rig, the first to name a bone giving it.</summary>
    static PoseRig Rig(CharacterInput input)
    {
        var (bones, at) = (new List<RigBone>(), new Dictionary<string, int>());
        foreach (var skeleton in input.Skeletons)
            for (int b = 0; b < skeleton.Bones.Length; b++)
            {
                if (at.ContainsKey(skeleton.Bones[b])) continue;
                int parent = skeleton.Parents[b] < 0 ? -1 : at.GetValueOrDefault(skeleton.Bones[skeleton.Parents[b]], -1);
                at[skeleton.Bones[b]] = bones.Count;
                var rest = skeleton.Reference[b];
                bones.Add(new(skeleton.Bones[b], (short)parent, new(rest.At, rest.Turn, rest.Scale)));
            }
        return new("character", [.. bones]);
    }

    static double Time(Action what)
    {
        var clock = Stopwatch.StartNew();
        what();
        return clock.Elapsed.TotalMilliseconds;
    }

    static double Middle(IEnumerable<double> times) => times.Order().ToArray() is var t ? t[t.Length / 2] : 0;

    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        bool good = files.Length > 0;
        var settledAll = new List<(float Gap, float Tip, float Finger)>();
        Console.WriteLine("millimetres and milliseconds; ms is the middle of five drops with the default time budget, everything else without one");
        foreach (string file in files)
        {
            var input = ReaderCases.Load(file);
            var (character, rig) = (ReaderCases.Reader(folder).Read(input), Rig(input));
            var (shape, rest, index) = (character.Shape(), rig.RestModel(), MotionMath.Index(rig));
            ContactSkin skin = null!;
            BodySurface both = null!;
            double from = Time(() => skin = ContactSkin.From(character));
            var pose = skin.Pose(rig, rest);

            // The partner is the same character at 0.9, facing this one from within arm's reach.
            float reach = Vector3.Distance(rest[index["j_ude_a_l"]].Position, rest[index["j_te_l"]].Position);
            var chest = shape.Torso[^1].Front;
            var away = Matrix4x4.CreateScale(.9f) * Matrix4x4.CreateRotationY(MathF.PI);
            away *= Matrix4x4.CreateTranslation(0, 0, chest.Rest.Z + reach * .75f - Vector3.Transform(chest.Rest, away).Z);
            ContactBody Partner() => new(2, skin, pose, away);
            ContactBody Self(string limb) => new(1, skin, pose, Matrix4x4.Identity, LimbBones.Names(rig, limb));
            double build = Middle(Enumerable.Range(0, 5).Select(_ => Time(() => both = SurfaceBuilder.Build(Self("j_te_l"), Partner()))));
            BodySurface near = null!;
            var middle = rest[index["j_sebo_b"]].Position;
            double trimmed = Middle(Enumerable.Range(0, 5).Select(_ => Time(() => near = SurfaceBuilder.Build([Self("j_te_l"), Partner()], middle, 1, false, out var _))));
            Console.WriteLine($"\n{Path.GetFileNameWithoutExtension(file)}: {character.Corners.Length / 3} triangles; skin {from:F1} ms; two bodies {both.TriangleCount} triangles in {build:F1} ms, within 1 m {near.TriangleCount} in {trimmed:F1} ms");

            var thigh = shape.Limbs.FirstOrDefault(l => l is { Area: BodyArea.Thigh, Side: BodySide.Left })?.Cuts;
            (string Name, BodySpot? Spot, Matrix4x4 On, int Actor)[] spots =
            [
                ("belly", shape.Waist?.Front, Matrix4x4.Identity, 1), ("thigh", thigh?[0].Front, Matrix4x4.Identity, 1), ("chest", chest, Matrix4x4.Identity, 1),
                ("lower back", shape.Waist?.Back, Matrix4x4.Identity, 1), ("other's chest", chest, away, 2),
            ];
            var surface = new ContactSurface(both, Matrix4x4.Identity);
            foreach (var (name, spot, on, actor) in spots)
            {
                if (spot == null) { Console.WriteLine($"  {name,-14} not measured"); continue; }
                var target = Vector3.Transform(spot.Rest + spot.RestFacing * .03f, on);
                HandContactDrag Contact(out ContactArm drag)
                {
                    drag = ContactArm.Whole(rig, "j_te_l")!;
                    var arm = ArmReachSolver.Chain(rig, "j_te_l")!;
                    drag.Obstacle = new PosedSurface(surface, rig, rest, arm.Touched(true), 1, limb: LimbBones.Of(rig, "j_te_l"));
                    var contact = HandContactDrag.For(rig, "j_te_l", drag, ContactArm.Limb(rig, "j_te_l"))!;
                    (contact.Surface, contact.OwnActor) = (surface, 1);
                    return contact;
                }
                var free = Contact(out var held);
                (free.FullBudget, free.LiftBudget) = (1e6, 1e6);
                var palm = free.Palm;
                var aim = target;
                for (int i = 0; i < 6; i++) aim += target - palm.CentreOf(held.MoveTo(rest, aim, 0)[palm.Hand]);
                var settled = free.Apply(rest, held.MoveTo(rest, aim, 0), aim, 0, true);
                var result = free.Last!;
                var times = Enumerable.Range(0, 5).Select(_ =>
                {
                    var timed = Contact(out var drag);
                    var plain = drag.MoveTo(rest, aim, 0);
                    return Time(() => timed.Apply(rest, plain, aim, 0, true));
                });
                if (!result.Snapped || result.OutOfReach)
                {
                    // A back or a short arm's reach may be too far; the hand then stays with the drag, which is what it should do.
                    float missed = Vector3.Distance(palm.CentreOf(settled[palm.Hand]), target);
                    Console.WriteLine($"  {name,-14} {(result.OutOfReach ? "out of reach" : "nothing near")}, the dragged palm {missed * 1000:F0} off its aim, {Middle(times):F1} ms");
                    continue;
                }
                var centre = palm.CentreOf(settled[palm.Hand]);
                float gap = MathF.Abs(surface.Signed(centre, .1f) - ContactFits.Gap(ContactFit.Natural));
                // In the skin, as fingers may pass through hair.
                var (finger, deepest) = palm.Fingers.Chains.Select(c => (c.Finger, PalmRig.Points(c, settled).Max(p => -surface.Signed(p, .05f, out _, true)))).MaxBy(f => f.Item2);
                float slid = Vector3.Distance(centre, target);
                float tip = palm.Fingers.Chains.Max(c => -surface.Signed(PalmRig.Points(c, settled)[^1], .1f, out _, true));
                // What the solve promises: its wrist in range, the body aimed at, and no tip deep inside unless it says so. The gap and the knuckles
                // it only does its best about.
                bool sound = (tip <= HandContactDrag.TipInside + .0005f || result.InsideFinger != null) && result.WristExcess < .5f && result.Actor == actor;
                settledAll.Add((gap, tip, deepest));
                good &= sound;
                Console.WriteLine($"  {name,-14} gap {gap * 1000,4:F1} off, deepest finger {MathF.Max(0, deepest) * 1000,4:F1} in{(deepest > 0 ? $" ({finger.ToString().ToLowerInvariant()}{(result.InsideFinger is { } stuck ? $", {stuck} said to be stuck" : "")})" : "")}, {result.Touching.Length} fingers touch, wrist {result.WristExcess:F1} past, palm {slid * 1000:F0} from its aim, {Middle(times):F1} ms{(sound ? "" : $"  WRONG (on actor {result.Actor})")}");
            }
            foreach (var cross in Enum.GetValues<Cross>()) good &= Crossed(rig, skin, shape, rest, index, cross);
        }
        Console.WriteLine($"\n{settledAll.Count} palms settled, {settledAll.Count(s => s.Gap <= .002f)} within 2 mm of the gap; a tip past {HandContactDrag.TipInside * 1000:F0} mm inside on {settledAll.Count(s => s.Tip > HandContactDrag.TipInside)}, a finger's knuckle or tip on {settledAll.Count(s => s.Finger > HandContactDrag.TipInside)}, up to {settledAll.Max(s => s.Finger) * 1000:F0}");
        Console.WriteLine(good ? "\ncontact: all sound" : "\ncontact: FAILED");
        return good;
    }

    enum Cross { Standing, SeatedAnkles, SeatedOverKnee }

    /// <summary>The left foot taken over the right leg in 1,000 steps: in front of the ankle standing or seated, or over the knee.</summary>
    static bool Crossed(PoseRig rig, ContactSkin skin, BodyShape shape, MotionTransform[] rest, Dictionary<string, int> index, Cross cross)
    {
        bool seated = cross != Cross.Standing;
        var (chain, line) = PinSolver.Limb(rig, "j_asi_d_l");
        Vector3 At(string bone, MotionTransform[] pose) => pose[index[bone]].Position;
        var start = (MotionTransform[])rest.Clone();
        if (seated)
        {
            var sitting = MotionMath.LocalSpace(rig, rest);
            foreach (string side in new[] { "_l", "_r" })
            {
                var (leg, legLine) = PinSolver.Limb(rig, "j_asi_d" + side);
                float upper = Vector3.Distance(At("j_asi_a" + side, rest), At("j_asi_b" + side, rest)), lower = Vector3.Distance(At("j_asi_b" + side, rest), At("j_asi_d" + side, rest));
                PinSolver.Reach(rig, sitting, start, leg, At("j_asi_a" + side, rest) + new Vector3(0, -lower, upper), legLine);
            }
        }
        var surface = new ContactSurface(SurfaceBuilder.Build(new ContactBody(1, skin, skin.Pose(rig, start), Matrix4x4.Identity)), Matrix4x4.Identity);
        var body = new PosedSurface(surface, rig, start, chain.Bones, 1, triangles: true, limb: LimbBones.Of(rig, "j_asi_d_l"));
        LimbClear clear = null!;
        double made = Time(() => clear = LimbClear.For(rig, "j_asi_d_l", start, body, shape)!);
        var to = cross switch
        {
            Cross.Standing => At("j_asi_d_r", start) + new Vector3(-.04f, .02f, .11f),
            Cross.SeatedAnkles => At("j_asi_d_r", start) + new Vector3(-.1f, .03f, .11f),
            _ => At("j_asi_b_r", start) + new Vector3(-.06f, .13f, .02f),
        };
        var foot = At("j_asi_d_l", start);
        const int steps = 1000;
        float before = 0, after = 0, most = 0, moved = 0, jump = 0, stuckJump = 0, plainJump = 0;
        bool wasClear = true;
        MotionTransform[]? last = null, lastPlain = null;
        int swung = 0, cleared = 0;
        var times = new List<double>();
        for (int i = 0; i <= steps; i++)
        {
            float t = i / (float)steps;
            var (local, model) = (MotionMath.LocalSpace(rig, start), (MotionTransform[])start.Clone());
            // Lifted on the way, over the other leg.
            PinSolver.Reach(rig, local, model, chain, Vector3.Lerp(foot, to, t) + new Vector3(0, .05f, .1f) * MathF.Sin(MathF.PI * t), line);
            MotionTransform[] pose = null!;
            double took = Time(() => pose = clear.Apply(model));
            var did = clear.Last;
            if (did.Before > LimbClear.Sinks) times.Add(took);
            (before, after, most) = (MathF.Max(before, did.Before), MathF.Max(after, did.After), MathF.Max(most, MathF.Abs(did.Angle)));
            moved = MathF.Max(moved, Vector3.Distance(pose[chain.End].Position, model[chain.End].Position));
            if (did.Angle != 0) swung++;
            bool isClear = did.After <= LimbClear.Sinks + .0005f;
            if (last != null)
            {
                float step = Vector3.Distance(last[chain.Mid].Position, pose[chain.Mid].Position);
                if (wasClear && isClear) jump = MathF.Max(jump, step);
                else stuckJump = MathF.Max(stuckJump, step);
                plainJump = MathF.Max(plainJump, Vector3.Distance(lastPlain![chain.Mid].Position, model[chain.Mid].Position));
            }
            (last, lastPlain, wasClear) = (pose, model, isClear);
            if (isClear && did.Angle != 0) cleared++;
        }
        // Where nothing clears the leg the least bad may lie elsewhere from one step to the next.
        bool sound = moved < 1e-4f && jump < .01f;
        Console.WriteLine($"  legs crossed {cross}: {before * 1000:F1} deep without, {after * 1000:F1} with, {swung} of {steps + 1} swung, {cleared} of them clear, up to {most:F0} degrees; the knee's step {jump * 1000:F1} at most while clear, {stuckJump * 1000:F1} while not, {plainJump * 1000:F1} without; {(times.Count == 0 ? 0 : Middle(times)):F2} ms a step that touches, {made:F1} to begin{(sound ? "" : "  WRONG")}");
        return sound;
    }
}
