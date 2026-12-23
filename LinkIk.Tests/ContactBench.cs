using LinkIk;
using LinkIk.Posing;
using System.Diagnostics;
using System.Numerics;

// "contact <folder> [name]": palms settled on real characters and on a second one in front of them, and legs crossed (docs/posing.md).
static class ContactBench
{
    /// <summary>The bones of a character's skeletons as one rig, the first to name a bone giving it.</summary>
    internal static PoseRig Rig(CharacterInput input)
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

    [System.Runtime.InteropServices.DllImport("kernel32")] static extern bool QueryThreadCycleTime(nint thread, out ulong cycles);
    [System.Runtime.InteropServices.DllImport("kernel32")] static extern nint GetCurrentThread();
    static ulong Cycles() => QueryThreadCycleTime(GetCurrentThread(), out ulong cycles) ? cycles : 0;
    static readonly Lazy<double> CyclesEach = new(() =>
    {
        // Nothing else to do on this thread for a while: what it counts then, the most of several tries as others take turns with it.
        double most = 0;
        for (int i = 0; i < 20; i++)
        {
            var (clock, from) = (Stopwatch.StartNew(), Cycles());
            while (clock.ElapsedMilliseconds < 5) { }
            most = Math.Max(most, (Cycles() - from) / clock.Elapsed.TotalMilliseconds);
        }
        return most;
    });

    /// <summary>What <paramref name="what"/> takes of the processor in milliseconds, whatever else the PC does.</summary>
    static double Worked(Action what)
    {
        ulong from = Cycles();
        what();
        return (Cycles() - from) / CyclesEach.Value;
    }

    static double Middle(IEnumerable<double> times) => times.Order().ToArray() is var t ? t[t.Length / 2] : 0;

    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        bool good = files.Length > 0;
        var settledAll = new List<(float Gap, float Tip, float Finger, bool Named, int Touching, double Took, bool Hidden, bool Lifted)>();
        var frames = new List<(string Name, (double Often, double Worst) Frame, double Release)>();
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
                (free.FullBudget, free.LiftBudget, free.OtherBudget) = (1e6, 1e6, 1e6);
                var palm = free.Palm;
                var aim = target;
                for (int i = 0; i < 6; i++) aim += target - palm.CentreOf(held.MoveTo(rest, aim, 0)[palm.Hand]);
                var settled = free.Apply(rest, held.MoveTo(rest, aim, 0), aim, 0, true);
                var result = free.Last!;
                bool hidden = false;
                float Deepest(HandChain c, MotionTransform[] p) => Along(c, p).Max(at => -surface.Signed(at, .1f, out _, true));
                var times = Enumerable.Range(0, 5).Select(_ =>
                {
                    var timed = Contact(out var drag);
                    var plain = drag.MoveTo(rest, aim, 0);
                    MotionTransform[] cut = null!;
                    double took = Time(() => cut = timed.Apply(rest, plain, aim, 0, true));
                    hidden |= timed.Last is { OutOfReach: false, InsideFinger: null } && palm.Fingers.Chains.Any(c => Deepest(c, cut) > HandContactDrag.TipInside + .002f);
                    return took;
                }).ToArray();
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
                var (finger, deepest) = palm.Fingers.Chains.Select(c => (c.Finger, Deepest(c, settled))).MaxBy(f => f.Item2);
                float slid = Vector3.Distance(centre, target);
                float tip = palm.Fingers.Chains.Max(c => -surface.Signed(PalmRig.Points(c, settled)[^1], .1f, out _, true));
                // What the solve promises: its wrist in range, the body aimed at, and no part of a finger deep inside unless it says so. The gap it
                // only does its best about.
                bool sound = (deepest <= HandContactDrag.TipInside + .002f || result.InsideFinger != null) && result.WristExcess < .5f && result.Actor == actor;
                settledAll.Add((gap, tip, deepest, result.InsideFinger != null, result.Touching.Length, Middle(times), hidden, result.Lifted > 0));
                good &= sound;
                Console.WriteLine($"  {name,-14} gap {gap * 1000,4:F1} off, deepest finger {MathF.Max(0, deepest) * 1000,4:F1} in{(deepest > 0 ? $" ({finger.ToString().ToLowerInvariant()}{(result.InsideFinger is { } stuck ? $", {stuck} said to be stuck" : "")}{(result.Lifted > 0 ? $", palm lifted {result.Lifted * 1000:F1}" : "")})" : "")}, {result.Touching.Length} fingers touch, wrist {result.WristExcess:F1} past, palm {slid * 1000:F0} from its aim, {Middle(times):F1} ms{(sound ? "" : $"  WRONG (on actor {result.Actor})")}");
            }
            foreach (var cross in Enum.GetValues<Cross>()) good &= Crossed(rig, skin, shape, rest, index, cross);
            var (frame, last) = Frames(rig, skin, rest);
            frames.Add((Path.GetFileNameWithoutExtension(file), frame, last));
        }
        Console.WriteLine($"\na drag's frame, the whole arm and the quick contact: 95 % within {frames.Max(f => f.Frame.Often):F1} ms and {frames.Max(f => f.Frame.Worst):F1} at most ({frames.MaxBy(f => f.Frame.Worst).Name}); the release {frames.Max(f => f.Release):F1} at most ({frames.MaxBy(f => f.Release).Name})");
        Console.WriteLine($"{settledAll.Count} palms settled, {settledAll.Count(s => s.Gap <= .002f)} within 2 mm of the gap, {settledAll.Count(s => s.Lifted)} lifted off it for a finger; a tip past {HandContactDrag.TipInside * 1000:F0} mm inside on {settledAll.Count(s => s.Tip > HandContactDrag.TipInside)}");
        Console.WriteLine($"any part of a finger past 0, 5, 10 and 15 mm inside on {string.Join(", ", new[] { 0, .005f, .01f, .015f }.Select(d => settledAll.Count(s => s.Finger > d)))}, up to {settledAll.Max(s => s.Finger) * 1000:F0}; past 15 and not named {settledAll.Count(s => s.Finger > HandContactDrag.TipInside && !s.Named)}; within the time budgets on {settledAll.Count(s => s.Hidden)}; {settledAll.Sum(s => s.Touching)} fingers touch; {settledAll.Average(s => s.Took):F1} ms a palm, at most {settledAll.Max(s => s.Took):F1}");
        Console.WriteLine(good ? "\ncontact: all sound" : "\ncontact: FAILED");
        return good;
    }

    /// <summary>A finger from a third of the way to its first joint past the base on to its tip, in twelfths of the way from joint to joint.</summary>
    internal static IEnumerable<Vector3> Along(HandChain chain, MotionTransform[] pose)
    {
        Vector3[] joints = [pose[chain.Bones[0]].Position, .. PalmRig.Points(chain, pose)];
        return Enumerable.Range(4, 12 * (joints.Length - 1) - 3).Select(i => i / 12 is var k && k + 1 < joints.Length ? Vector3.Lerp(joints[k], joints[k + 1], i % 12 / 12f) : joints[^1]);
    }

    /// <summary>
    /// The left hand dragged along five lines past its own body and a partner's, 300 frames each, the whole arm solved and the palm settled by the quick solve in each: what a
    /// frame takes, and the full solve on letting go at the end and twice on the way.
    /// </summary>
    static ((double Often, double Worst) Frame, double Release) Frames(PoseRig rig, ContactSkin skin, MotionTransform[] rest)
    {
        var arm = ArmReachSolver.Chain(rig, "j_te_l")!;
        Vector3 shoulder = rest[arm.Upper].Position, hip = rest[MotionMath.Index(rig)["j_kosi"]].Position;
        float reach = Vector3.Distance(shoulder, rest[arm.Forearm].Position) + Vector3.Distance(rest[arm.Forearm].Position, rest[arm.Hand].Position);
        var away = Matrix4x4.CreateScale(.9f) * Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, reach * .8f);
        var pose = skin.Pose(rig, rest);
        var surface = new ContactSurface(SurfaceBuilder.Build(new ContactBody(1, skin, pose, Matrix4x4.Identity, LimbBones.Names(rig, "j_te_l")), new ContactBody(2, skin, pose, away)), Matrix4x4.Identity);
        var body = new PosedSurface(surface, rig, rest, arm.Touched(true), 1, limb: LimbBones.Of(rig, "j_te_l"));
        var (frames, releases) = (new List<double>(), new List<double>());
        Vector3 By(float x, float y, float z) => new Vector3(x, y, z) * (reach / .5f);
        // The first round warms up.
        for (int round = 0; round < 2; round++)
            foreach (var (from, to) in new[]
            {
                (hip + By(.2f, .1f, .2f), hip + By(-.15f, .1f, .13f)), (hip + By(.25f, -.05f, .05f), hip + By(.05f, -.05f, .02f)), (shoulder + By(.1f, -.1f, .3f), shoulder + By(-.25f, -.1f, .12f)),
                (shoulder + By(.1f, -.1f, .3f), shoulder + By(-.3f, -.1f, .32f)), (hip + By(.25f, .05f, 0), hip + By(0, .08f, -.12f)),
            })
            {
                var drag = ContactArm.Whole(rig, "j_te_l")!;
                drag.Obstacle = body;
                var contact = HandContactDrag.For(rig, "j_te_l", drag, ContactArm.Limb(rig, "j_te_l"))!;
                (contact.Surface, contact.OwnActor) = (surface, 1);
                for (int i = 0; i <= 300; i++)
                {
                    var aim = Vector3.Lerp(from, to, i / 300f);
                    double took = Worked(() => contact.Apply(rest, drag.MoveTo(rest, aim, 0), aim, 0, false));
                    drag.Keep();
                    if (round == 0) continue;
                    frames.Add(took);
                    if (i > 0 && i % 100 == 0) releases.Add(Worked(() => contact.Apply(rest, drag.MoveTo(rest, aim, 0), aim, 0, true)));
                }
            }
        frames.Sort();
        var (often, worst) = (frames[(int)(frames.Count * .95)], frames[^1]);
        Console.WriteLine($"  a drag's frame, the whole arm and the quick contact: {Middle(frames):F1} ms, 95 % within {often:F1}, {worst:F1} at most; the release {Middle(releases):F1}, {releases.Max():F1} at most");
        return ((often, worst), releases.Max());
    }

    /// <summary>
    /// "armdrags &lt;folder&gt; [name]": the left hand dragged from hanging at the side past its own body and a partner's at 0.9, in 0.05 mm steps with the
    /// whole arm, each step kept: the largest turn of a joint and move of the elbow in one step, the elbow's whole way, how much deeper than at the start the arm is left by the
    /// bodies' triangles, how far the hand ends from an aim the arm alone reaches, and from any on average.
    /// </summary>
    public static bool Drags(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        var lines = new (string Name, Vector3 From, Vector3 Way)[]
        {
            ("forward", default, new(0, 0, .2f)), ("across the belly", new(0, .1f, .15f), new(-.3f, .05f, 0)), ("back", default, new(-.05f, 0, -.2f)),
            ("in at the hip", default, new(-.12f, 0, .05f)), ("up", default, new(0, .2f, 0)), ("across the chest", new(0, .35f, .2f), new(-.3f, 0, 0)),
        };
        var all = new (float Turn, float Elbow, float Travel, float Left, float Mean, float Miss, float Off, int Over, int Over2, int Over10, int Steps, double Took)[files.Length * lines.Length];
        Parallel.For(0, files.Length, new() { MaxDegreeOfParallelism = 4 }, f =>
        {
            var input = ReaderCases.Load(files[f]);
            var (character, rig) = (ReaderCases.Reader(folder).Read(input), Rig(input));
            var (skin, rest, index) = (ContactSkin.From(character), rig.RestModel(), MotionMath.Index(rig));
            var arm = ArmReachSolver.Chain(rig, "j_te_l")!;
            var (local, start) = (MotionMath.LocalSpace(rig, rest), (MotionTransform[])rest.Clone());
            Vector3 shoulder = rest[arm.Upper].Position, elbow = rest[arm.Forearm].Position;
            float reach = Vector3.Distance(shoulder, elbow) + Vector3.Distance(elbow, rest[arm.Hand].Position);
            PinSolver.Reach(rig, local, start, arm.Limb, shoulder + Vector3.Normalize(new(.18f, -1, .03f)) * reach * .97f, arm.Rest);
            var pose = skin.Pose(rig, start);
            var away = Matrix4x4.CreateScale(.9f) * Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, reach * .8f);
            var surface = new ContactSurface(SurfaceBuilder.Build(new ContactBody(1, skin, pose, Matrix4x4.Identity, LimbBones.Names(rig, "j_te_l")), new ContactBody(2, skin, pose, away)), Matrix4x4.Identity);
            var body = new PosedSurface(surface, rig, start, arm.Touched(true), 1, limb: LimbBones.Of(rig, "j_te_l"));
            var drag = ContactArm.Whole(rig, "j_te_l")!;
            drag.Obstacle = body;
            var exact = body.Exact;
            int[] joints = [.. arm.Spine, arm.Clavicle, arm.Upper, arm.Forearm];
            // The hand's own end left out: near its aim the body doesn't count.
            (int, int, float)[] balls = [(arm.Upper, arm.Forearm, .5f), (arm.Upper, arm.Forearm, 1), (arm.Forearm, arm.Hand, .25f), (arm.Forearm, arm.Hand, .5f)];
            float[] Sunk(MotionTransform[] p) => [.. balls.SelectMany(b => Enumerable.Range(0, exact.Parts).Select(part => MathF.Max(0, exact.Depth(part, Vector3.Lerp(p[b.Item1].Position, p[b.Item2].Position, b.Item3), arm.Body!.Arm, p))))];
            var begun = Sunk(start);
            for (int l = 0; l < lines.Length; l++)
            {
                var (from, way) = (start[arm.Hand].Position + lines[l].From * reach / .5f, lines[l].Way * reach / .5f);
                int steps = (int)(way.Length() / .00005f), over = 0, over2 = 0, over10 = 0, looked = 0;
                float turn = 0, moved = 0, travel = 0, left = 0, mean = 0, miss = 0, off = 0;
                MotionTransform[]? last = null, lastLocal = null;
                double took = Time(() =>
                {
                    for (int i = 0; i <= steps; i++)
                    {
                        var aim = from + way * i / steps;
                        var next = drag.MoveTo(start, aim, 0);
                        drag.Keep();
                        var nextLocal = MotionMath.LocalSpace(rig, next);
                        if (last != null)
                        {
                            float most = joints.Max(j => 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(Quaternion.Normalize(lastLocal![j].Rotation), Quaternion.Normalize(nextLocal[j].Rotation))), 0, 1)) * 180 / MathF.PI);
                            if (most > .5f) over++;
                            if (most > 2) over2++;
                            if (most > 10) over10++;
                            float step = Vector3.Distance(last[arm.Forearm].Position, next[arm.Forearm].Position);
                            (turn, moved, travel) = (MathF.Max(turn, most), MathF.Max(moved, step), travel + step);
                        }
                        if (i % 20 == 0)
                        {
                            float sunk = Sunk(next).Zip(begun).Max(p => p.First - p.Second);
                            float gone = Vector3.Distance(next[arm.Hand].Position, aim);
                            (left, mean, off) = (MathF.Max(left, sunk), mean + MathF.Max(0, sunk), off + gone);
                            looked++;
                            if (Vector3.Distance(shoulder, aim) < reach * .95f) miss = MathF.Max(miss, gone);
                        }
                        (last, lastLocal) = (next, nextLocal);
                    }
                });
                all[f * lines.Length + l] = (turn, moved, travel, left, mean / looked, miss, off / looked, over, over2, over10, steps, took / steps);
            }
        });
        Console.WriteLine("largest joint turn (degrees) and elbow move (mm) in 0.05 mm of aim, the elbow's whole way (mm), steps over 0.5, 2 and 10 degrees, mm deeper than at the start, mm off an aim within reach at most and off any on average, ms a step");
        for (int i = 0; i < all.Length; i++)
            if (all[i] is var r)
                Console.WriteLine($"{Path.GetFileNameWithoutExtension(files[i / lines.Length]),-14} {lines[i % lines.Length].Name,-17} turn {r.Turn,6:F2}  elbow {r.Elbow * 1000,6:F2}, {r.Travel * 1000,5:F0} in all  over {r.Over,4} {r.Over2,4} {r.Over10,4} of {r.Steps}  left {r.Left * 1000,5:F1}, mean {r.Mean * 1000,5:F2}  off {r.Miss * 1000,5:F2}, {r.Off * 1000,5:F2}  {r.Took:F2} ms");
        for (int l = 0; l < lines.Length; l++)
            if (all.Where((_, i) => i % lines.Length == l).ToArray() is var of)
                Console.WriteLine($"{lines[l].Name,-17} turn {of.Max(r => r.Turn):F2} at most, {of.Average(r => r.Turn):F2} on average; elbow {of.Max(r => r.Elbow) * 1000:F2}, {of.Average(r => r.Elbow) * 1000:F2}, {of.Average(r => r.Travel) * 1000:F0} in all; {of.Sum(r => r.Over)}, {of.Sum(r => r.Over2)}, {of.Sum(r => r.Over10)} steps over; left {of.Max(r => r.Left) * 1000:F1}, mean {of.Average(r => r.Mean) * 1000:F2}; off {of.Max(r => r.Miss) * 1000:F2}, {of.Average(r => r.Off) * 1000:F2}");
        return true;
    }

    /// <summary>One step of a dragged hand: how far its palm and the fingertip that went farthest came, the plain drag's palm and the elbow; how deep the plain palm lay, whether contact took hold or let go in it, whether the hand was dragged along the skin, and how far the palm went back on its step before while the plain drag's went on.</summary>
    sealed record Went(float Palm, float Tip, float Plain, float Elbow, float Deep, bool Changed, bool Along, float Back = 0);

    /// <summary>
    /// "steady &lt;folder&gt; [name]": how steadily a dragged hand moves. The left hand, by its limb and with the whole arm, is taken from hanging at the side to 10 cm off the shoulder, chest and waist of the
    /// folder's next character standing in front, then to 12 cm under the skin and half as far along it, and in 3 cm under the skin and 20 cm along it, either way, in steps of 1 and of 5 mm: how far palm and
    /// fingertips go in one step, how often the palm goes to and fro, how far they go when let go every 2 cm (without time budgets), and what a frame takes of the processor and the heap.
    /// </summary>
    public static bool Steady(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().ToArray();
        var picked = Enumerable.Range(0, files.Length).Where(i => Path.GetFileName(files[i]).Contains(only)).ToArray();
        var (went, let, frames) = (new Dictionary<int, List<Went>> { [1] = [], [5] = [] }, new List<Went>(), new List<(double Took, long Bytes)>());
        Parallel.For(0, picked.Length, new() { MaxDegreeOfParallelism = 6 }, f =>
        {
            var (rig, skin, start, index) = Standing(folder, files[picked[f]]);
            var (theirRig, theirSkin, theirs, at) = Standing(folder, files[(picked[f] + 1) % files.Length]);
            var (mine, partner) = (skin.Pose(rig, start), theirSkin.Pose(theirRig, theirs));
            var alone = SurfaceBuilder.Build(new ContactBody(2, theirSkin, partner, Matrix4x4.Identity));
            const string hand = "j_te_l";
            var arm = ArmReachSolver.Chain(rig, hand)!;
            foreach (float apart in new[] { .45f, .6f })
            {
                var world = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, apart);
                var surface = new ContactSurface(SurfaceBuilder.Build(new ContactBody(1, skin, mine, Matrix4x4.Identity, LimbBones.Names(rig, hand)), new ContactBody(2, theirSkin, partner, world)), Matrix4x4.Identity);
                var body = new PosedSurface(surface, rig, start, arm.Touched(true), 1, limb: LimbBones.Of(rig, hand));
                foreach (var spot in Enum.GetValues<Spot>())
                {
                    if (On(spot, "_l", alone, bone => theirs[at[bone]].Position, bone => start[index[bone]].Position, world) is not { } hit) continue;
                    var (skinAt, inward) = (Vector3.Transform(hit.Point, world), -Vector3.Normalize(Vector3.TransformNormal(alone.PatchNormal(hit), world)));
                    var along = Vector3.Normalize(Vector3.Cross(inward, MathF.Abs(inward.Y) < .9f ? Vector3.UnitY : Vector3.UnitX));
                    foreach (var turns in new Vector3[][] { [skinAt - inward * .1f, skinAt + inward * .12f + along * .11f], [skinAt - inward * .1f, skinAt + inward * .03f, skinAt + inward * .03f + along * .2f],
                        [skinAt - inward * .1f, skinAt + inward * .03f, skinAt + inward * .03f - along * .2f] })
                        foreach (bool whole in new[] { false, true })
                            foreach (int pace in new[] { 1, 5 })
                            {
                                var drag = whole ? ContactArm.Whole(rig, hand)! : ContactArm.Limb(rig, hand)!;
                                drag.Obstacle = body;
                                var contact = HandContactDrag.For(rig, hand, drag, whole ? ContactArm.Limb(rig, hand) : null)!;
                                (contact.Surface, contact.OwnActor, contact.FullBudget, contact.LiftBudget, contact.OtherBudget) = (surface, 1, 1e6, 1e6, 1e6);
                                var palm = contact.Palm;
                                Vector3 Centre(MotionTransform[] p) => palm.CentreOf(p[palm.Hand]);
                                float Elbow(MotionTransform[] a, MotionTransform[] b) => Vector3.Distance(a[palm.Forearm].Position, b[palm.Forearm].Position);
                                float Tips(MotionTransform[] a, MotionTransform[] b) => palm.Fingers.Chains.Max(c => Vector3.Distance(PalmRig.Points(c, a)[^1], PalmRig.Points(c, b)[^1]));
                                // The same for a hand whose fingers stay as they are: letting go curls them onto the skin.
                                float Turned(MotionTransform[] a, MotionTransform[] b) => palm.Fingers.Chains.Max(c => Vector3.Distance(PalmRig.Points(c, a)[^1], b[palm.Hand].Position +
                                    Vector3.Transform(PalmRig.Points(c, a)[^1] - a[palm.Hand].Position, Quaternion.Normalize(b[palm.Hand].Rotation) * Quaternion.Inverse(Quaternion.Normalize(a[palm.Hand].Rotation)))));
                                var (steps, drops, times) = (new List<Went>(), new List<Went>(), new List<(double, long)>());
                                MotionTransform[]? was = null, wasPlain = null;
                                var (before, plainBefore) = (Vector3.Zero, Vector3.Zero);
                                var (from, off, held, count) = (Centre(start), start[palm.Hand].Position - Centre(start), false, 0);
                                for (int leg = 0; leg < turns.Length; from = turns[leg++])
                                    for (int i = 1, n = (int)MathF.Ceiling(Vector3.Distance(from, turns[leg]) / (.001f * (leg == 0 ? 5 : pace))); i <= n; i++)
                                    {
                                        var aim = Vector3.Lerp(from, turns[leg], i / (float)n) + off;
                                        var plain = drag.MoveTo(start, aim, 0);
                                        MotionTransform[] pose = null!;
                                        long bytes = GC.GetAllocatedBytesForCurrentThread();
                                        double took = Worked(() => pose = contact.Apply(start, plain, aim, 0, false));
                                        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
                                        bool holds = contact.Last is { Snapped: true, OutOfReach: false };
                                        drag.Keep();
                                        if (leg > 0)
                                        {
                                            times.Add((took, bytes));
                                            float deep = -surface.Signed(Centre(plain), .3f, out _, true);
                                            var (now, plainly) = (Centre(pose) - Centre(was!), Centre(plain) - Centre(wasPlain!));
                                            float back = Vector3.Dot(now, before) < 0 && Vector3.Dot(plainly, plainBefore) > 0 ? MathF.Min(now.Length(), before.Length()) : 0;
                                            (before, plainBefore) = (now, plainly);
                                            steps.Add(new(now.Length(), Tips(was!, pose), plainly.Length(), Elbow(was!, pose), deep, holds != held, leg > 1, back));
                                            if (count++ % (20 / pace) == 0)
                                            {
                                                var left = contact.Apply(start, drag.MoveTo(start, aim, 0), aim, 0, true);
                                                drops.Add(new(Vector3.Distance(Centre(pose), Centre(left)), Turned(pose, left), Tips(pose, left), Elbow(pose, left), deep, holds != contact.Last is { Snapped: true, OutOfReach: false }, leg > 1));
                                                // The drag goes on from the frame shown.
                                                contact.Apply(start, drag.MoveTo(start, aim, 0), aim, 0, false);
                                            }
                                        }
                                        (was, wasPlain, held) = (pose, plain, holds);
                                    }
                                lock (let) { went[pace].AddRange(steps); let.AddRange(drops); frames.AddRange(times); }
                            }
                }
            }
        });
        static string Of(IEnumerable<float> way) => way.Order().ToArray() is { Length: > 0 } w
            ? $"{w[(int)(w.Length * .5)] * 1000,5:F1} {w[(int)(w.Length * .99)] * 1000,6:F1} {w[^1] * 1000,5:F0}  {w.Count(x => x > .02f) * 1000f / w.Length,5:F1} {w.Count(x => x > .05f) * 1000f / w.Length,5:F1}" : "none";
        Console.WriteLine("                                     steps | palm: middle, 99 %, longest, mm; over 2 and 5 cm of 1,000 | the fingertip that went farthest, the same | the plain drag's palm; let go: the fingertips with the fingers as they were, and as they curl | the elbow");
        void Line(string name, IEnumerable<Went> some)
        {
            var of = some.ToArray();
            Console.WriteLine($"{name,-34} {of.Length,7} | {Of(of.Select(s => s.Palm))} | {Of(of.Select(s => s.Tip))} | {Of(of.Select(s => s.Plain))} | {Of(of.Select(s => s.Elbow))}");
        }
        foreach (var (pace, steps) in went)
        {
            Line($"{pace} mm, all", steps);
            foreach (var (name, low, high) in new[] { ("outside", -1f, 0f), ("up to 6 cm deep", 0, .06f), ("deeper", .06f, 1) }) Line($"{pace} mm, {name}", steps.Where(s => s.Deep >= low && s.Deep < high));
            Line($"{pace} mm, contact takes hold or ends", steps.Where(s => s.Changed));
            Console.WriteLine($"{pace} mm: the palm goes back over 1.5 mm {steps.Count(s => s.Back > .0015f)} times, over 3 {steps.Count(s => s.Back > .003f)}, over 6 {steps.Count(s => s.Back > .006f)}, over 20 {steps.Count(s => s.Back > .02f)}, {steps.Max(s => s.Back) * 1000:F0} mm at most, while the plain drag goes on");
        }
        Line("let go", let);
        Line("let go, up to 6 cm deep", let.Where(s => s.Deep is >= 0 and < .06f));
        Line("let go, sliding along", let.Where(s => s.Along));
        Line("the same, contact as shown", let.Where(s => s.Along && !s.Changed));
        var sorted = frames.Select(t => t.Took).Order().ToArray();
        Console.WriteLine($"a frame's contact {Middle(sorted):F2} ms, 95 % within {sorted[(int)(sorted.Length * .95)]:F2}, 99 % {sorted[(int)(sorted.Length * .99)]:F2}; {frames.Average(t => t.Bytes) / 1024:F0} KB of garbage");
        return true;
    }
    enum Spot { Shoulder, Chest, Waist }

    /// <summary>One hand let go on a partner: what the bench reads off the pose and what the solve says of it. Lengths in metres, times in milliseconds.</summary>
    sealed record Drop(string Name, float Apart, float Scale, bool Left, bool Whole, Spot On, bool Into, bool Snapped, bool Reached, float Palm, float Finger, bool Named, float Gap, int Touching, float Turned,
        float ShownPalm, float ShownFinger, double Took, double Own, float Backed, float Began, float Moved)
    {
        public bool PalmIn => Palm > .0005f;
        public bool FingerIn => Finger > HandContactDrag.TipInside + .002f;
        /// <summary>Deeper than the bench, which looks at more places of a finger than the solve, can find one the solve has out.</summary>
        public bool Buried => PalmIn || Finger > HandContactDrag.TipInside + .005f;
    }

    /// <summary>
    /// "palms &lt;folder&gt; [name] [timed]": both hands dragged from hanging at the side to the shoulder, chest and waist of the folder's next character standing in front, 45 to 70 cm away and at
    /// 0.9 to 1.15, with the limb and with the whole arm, to 3 cm off the skin and to 3 cm under it, in twelve steps, and let go: how many leave the palm's middle or a part of a finger inside a body.
    /// Also how far the palm shown moves and its fingers turn with each millimetre of a drag that goes on to 12 cm under the skin. Without time budgets, several at once; with "timed" one after the other
    /// with the default ones, on every seventh, ahead of the PC's other programs, as the budgets go by the clock. Fails when a hand is left inside, named or not.
    /// </summary>
    public static bool Palms(string folder, string only, bool timed)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().ToArray();
        var picked = Enumerable.Range(0, files.Length).Where(i => Path.GetFileName(files[i]).Contains(only)).ToArray();
        if (timed) Process.GetCurrentProcess().PriorityClass = ProcessPriorityClass.High;
        var all = new List<Drop>[picked.Length];
        Parallel.For(0, picked.Length, new() { MaxDegreeOfParallelism = timed ? 1 : 6 }, i => all[i] = Dropped(folder, files[picked[i]], files[(picked[i] + 1) % files.Length], timed));
        var drops = all.SelectMany(d => d).ToArray();
        void Line(string name, IEnumerable<Drop> some)
        {
            var of = some.ToArray();
            var on = of.Where(d => d.Reached).ToArray();
            if (of.Length == 0) return;
            Console.WriteLine($"{name,-16} {of.Length,6} {of.Count(d => !d.Snapped),5} {of.Length - of.Count(d => !d.Snapped) - on.Length,5} | {of.Count(d => d.PalmIn),5} {of.Max(d => d.Palm) * 1000,5:F0} | {of.Count(d => d.FingerIn),5} {of.Max(d => d.Finger) * 1000,5:F0} {of.Count(d => d.FingerIn && !d.Named),5} | " +
                $"{on.Count(d => MathF.Abs(d.Gap) <= .002f),6} {on.Count(d => d.Touching > 0),6} {on.Count(d => d.Touching > 2),6} {on.Sum(d => d.Touching),6} | {on.Count(d => d.Turned > 35),5} | {of.Count(d => d.ShownPalm > .0005f),5} {of.Max(d => d.ShownPalm) * 1000,4:F0} {of.Count(d => d.ShownFinger > .017f),5} {of.Max(d => d.ShownFinger) * 1000,4:F0} | " +
                $"{of.Average(d => d.Took),5:F1} {of.Select(d => d.Took).Order().ElementAt((int)(of.Length * .95)),5:F1} {of.Max(d => d.Took),5:F1}");
        }
        Console.WriteLine("                  drops  none   out | palm in, mm | finger in, mm, unsaid | at gap  touch  three fingers | turned | shown: palm in, finger in | ms, 95 %, most");
        foreach (var spot in Enum.GetValues<Spot>()) Line(spot.ToString(), drops.Where(d => d.On == spot));
        foreach (float apart in Aparts) Line($"{apart:F2} m", drops.Where(d => d.Apart == apart));
        foreach (float scale in Scales) Line($"at {scale:F2}", drops.Where(d => d.Scale == scale));
        foreach (bool whole in new[] { false, true }) Line(whole ? "whole arm" : "limb", drops.Where(d => d.Whole == whole));
        foreach (bool into in new[] { false, true }) Line(into ? "dragged into it" : "dragged near", drops.Where(d => d.Into == into));
        foreach (bool reached in new[] { true, false }) Line(reached ? "settled" : "not", drops.Where(d => d.Reached == reached));
        Line("all", drops);
        if (drops.Where(d => d.Backed > HandContactDrag.MaxPalmLift).Select(d => (double)d.Backed * 1000).ToArray() is { Length: > 0 } backed)
            Console.WriteLine($"{backed.Length} backed out by more than a palm is lifted, {Middle(backed):F0} mm in the middle, {backed.Order().ElementAt((int)(backed.Length * .95)):F0} for 95 %, {backed.Max():F0} at most");
        Console.WriteLine($"letting go moves the palm over 5 cm {drops.Count(d => d.Moved > .05f)} times, over 20 cm {drops.Count(d => d.Moved > .2f)} times, {drops.Max(d => d.Moved) * 1000:F0} mm at most");
        static string Times(IEnumerable<double> took) => took.ToArray() is var of ? $"{Middle(of):F1} ms in the middle, {of.Order().ElementAt((int)(of.Length * .95)):F1} for 95 %, {of.Max():F1} at most" : "";
        Console.WriteLine($"letting go takes {Times(drops.Select(d => d.Took))}; the drag's own solve in it {Times(drops.Select(d => d.Own))}; contact {Times(drops.Select(d => d.Took - d.Own))}");
        var free = drops.Where(d => d.Reached && !d.PalmIn && !d.FingerIn).ToArray();
        Console.WriteLine($"settled with nothing inside: {free.Length}, {free.Count(d => MathF.Abs(d.Gap) <= .002f)} at their gap, {free.Count(d => d.Touching > 0)} touch, with {free.Sum(d => d.Touching)} fingers");
        foreach (var (low, high) in new[] { (-1f, 0f), (0, .06f), (.06f, 1) })
            if (steps.Where(s => s.Deep >= low && s.Deep < high).ToArray() is { Length: > 0 } some)
                Console.WriteLine($"a drag's steps of a millimetre with the palm {(low < 0 ? "outside" : low == 0 ? "up to 6 cm deep" : "deeper")}: {some.Length}, the palm's own {some.Select(s => s.Palm).Order().ElementAt((int)(some.Length * .99)) * 1000:F1} mm for 99 %, {some.Max(s => s.Palm) * 1000:F0} at most, {some.Count(s => s.Palm > .02f)} over 2 cm, {some.Count(s => s.Palm > .05f)} over 5 cm (the plain drag's {some.Max(s => s.Plain) * 1000:F0} at most, {some.Count(s => s.Plain > .02f)} over 2 cm)");
        if (steps.Where(s => s.Palm < .005f && s.Hand < 5).ToArray() is { Length: > 0 } calm)
            Console.WriteLine($"in the {calm.Length} of them with the palm moving under 5 mm and the hand turning under 5 degrees a finger's joint turns over 5 degrees {calm.Count(s => s.Finger > 5)} times, over 10 {calm.Count(s => s.Finger > 10)}, over 20 {calm.Count(s => s.Finger > 20)}, {calm.Max(s => s.Finger):F0} at most");
        Console.WriteLine("the worst:");
        foreach (var d in drops.OrderByDescending(d => MathF.Max(MathF.Max(d.Palm, 0) + .015f, d.Finger)).Take(16)) Console.WriteLine($"  {d.Name} {d.Apart:F2} m at {d.Scale:F2} {(d.Left ? "left" : "right")} {(d.Whole ? "whole" : "limb")} {d.On}{(d.Into ? " into" : "")}: {(d.Reached ? "settled" : d.Snapped ? "out of reach" : "nothing near")}, palm {d.Palm * 1000:F0}, finger {d.Finger * 1000:F0}{(d.Named ? " named" : "")}, touching {d.Touching}, backed {d.Backed * 1000:F0}; shown {d.ShownPalm * 1000:F0} and {d.ShownFinger * 1000:F0}; began {d.Began * 1000:F0}");
        bool good = drops.Length > 0 && !drops.Any(d => d.Buried);
        Console.WriteLine(good ? "\npalms: none left inside" : $"\npalms: FAILED, {drops.Count(d => d.Buried)} left inside");
        return good;
    }

    static readonly List<(float Deep, float Palm, float Plain, float Finger, float Hand)> steps = [];

    static readonly float[] Aparts = [.45f, .5f, .55f, .6f, .7f], Scales = [.9f, 1, 1.15f];

    /// <summary>A character of the folder standing, both arms hanging.</summary>
    static (PoseRig Rig, ContactSkin Skin, MotionTransform[] Pose, Dictionary<string, int> Index) Standing(string folder, string file)
    {
        var input = ReaderCases.Load(file);
        var (rig, skin) = (Rig(input), ContactSkin.From(ReaderCases.Reader(folder).Read(input)));
        var (local, model) = (MotionMath.LocalSpace(rig, rig.RestModel()), rig.RestModel());
        foreach (string hand in new[] { "j_te_l", "j_te_r" })
        {
            var (chain, line) = PinSolver.Limb(rig, hand);
            float reach = Vector3.Distance(model[chain.Root].Position, model[chain.Mid].Position) + Vector3.Distance(model[chain.Mid].Position, model[chain.End].Position);
            PinSolver.Reach(rig, local, model, chain, model[chain.Root].Position + Vector3.Normalize(new(hand == "j_te_l" ? .18f : -.18f, -1, .03f)) * reach * .97f, line);
        }
        return (rig, skin, model, MotionMath.Index(rig));
    }

    /// <summary>Where the partner <paramref name="alone"/>, standing at <paramref name="world"/>, is touched, in its own space: as a user looks at them, the shoulder from above, the others from the front.</summary>
    static SurfacePoint? On(Spot spot, string side, BodySurface alone, Func<string, Vector3> their, Func<string, Vector3> own, Matrix4x4 world)
    {
        Matrix4x4.Invert(world, out var back);
        string near = side == "_l" ? "_r" : "_l";
        var (on, from) = spot switch
        {
            Spot.Shoulder => (Vector3.Lerp(their("j_ude_a" + near), their("j_kubi"), .25f), new Vector3(0, 1, .35f)),
            Spot.Chest => (Vector3.Transform(Vector3.Transform(their("j_sebo_c"), world) + Vector3.Normalize(own("j_ude_a" + side) - own("j_sebo_c")) * .06f, back), Vector3.UnitZ),
            _ => (their("j_sebo_a"), new Vector3(near == "_l" ? .6f : -.6f, 0, 1)),
        };
        from = Vector3.Normalize(from);
        return alone.Raycast(on + from * .5f, -from, 1, true);
    }

    static List<Drop> Dropped(string folder, string file, string other, bool timed)
    {
        var (rig, skin, start, index) = Standing(folder, file);
        var (theirRig, theirSkin, theirs, at) = Standing(folder, other);
        var (mine, partner) = (skin.Pose(rig, start), theirSkin.Pose(theirRig, theirs));
        var alone = SurfaceBuilder.Build(new ContactBody(2, theirSkin, partner, Matrix4x4.Identity));
        float Turned(Quaternion a, Quaternion b) => 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(Quaternion.Normalize(a), Quaternion.Normalize(b))), 0, 1)) * 180 / MathF.PI;
        var drops = new List<Drop>();
        int drop = 0;
        foreach (float apart in Aparts)
            foreach (float scale in Scales)
                foreach (string side in new[] { "_l", "_r" })
                {
                    var world = Matrix4x4.CreateScale(scale) * Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, apart);
                    string hand = "j_te" + side;
                    var surface = new ContactSurface(SurfaceBuilder.Build(new ContactBody(1, skin, mine, Matrix4x4.Identity, LimbBones.Names(rig, hand)), new ContactBody(2, theirSkin, partner, world)), Matrix4x4.Identity);
                    var arm = ArmReachSolver.Chain(rig, hand)!;
                    var body = new PosedSurface(surface, rig, start, arm.Touched(true), 1, limb: LimbBones.Of(rig, hand));
                    foreach (var spot in Enum.GetValues<Spot>())
                    {
                        if (On(spot, side, alone, bone => theirs[at[bone]].Position, bone => start[index[bone]].Position, world) is not { } hit) continue;
                        var normal = alone.PatchNormal(hit);
                        if (!timed && scale == 1)
                            foreach (bool whole in new[] { false, true })
                            {
                                // On from 3 cm off the skin to 12 cm under it and as far along it, a millimetre at a time.
                                var drag = whole ? ContactArm.Whole(rig, hand)! : ContactArm.Limb(rig, hand)!;
                                drag.Obstacle = body;
                                var contact = HandContactDrag.For(rig, hand, drag, whole ? ContactArm.Limb(rig, hand) : null)!;
                                (contact.Surface, contact.OwnActor) = (surface, 1);
                                var (palm, inward) = (contact.Palm, -Vector3.Normalize(Vector3.TransformNormal(normal, world)));
                                var way = inward + .5f * Vector3.Normalize(Vector3.Cross(inward, MathF.Abs(inward.Y) < .9f ? Vector3.UnitY : Vector3.UnitX));
                                MotionTransform[]? was = null, wasPlain = null;
                                int[] fingers = [.. palm.Fingers.Chains.SelectMany(c => c.Bones)];
                                for (int i = 0; i <= 150; i++)
                                {
                                    var aim = start[palm.Hand].Position + Vector3.Transform(hit.Point, world) - inward * .03f + way * i * .001f - palm.CentreOf(start[palm.Hand]);
                                    var plain = drag.MoveTo(start, aim, 0);
                                    var pose = contact.Apply(start, plain, aim, 0, false);
                                    drag.Keep();
                                    float Moved(MotionTransform[] a, MotionTransform[] b) => Vector3.Distance(palm.CentreOf(a[palm.Hand]), palm.CentreOf(b[palm.Hand]));
                                    if (was != null)
                                    {
                                        var (a, b) = (MotionMath.LocalSpace(rig, was), MotionMath.LocalSpace(rig, pose));
                                        lock (steps) steps.Add((-surface.Signed(palm.CentreOf(plain[palm.Hand]), .3f, out _, true), Moved(was, pose), Moved(wasPlain!, plain), fingers.Max(f => Turned(a[f].Rotation, b[f].Rotation)),
                                            Turned(was[palm.Hand].Rotation, pose[palm.Hand].Rotation)));
                                    }
                                    (was, wasPlain) = (pose, plain);
                                }
                            }
                        foreach (bool into in new[] { false, true })
                            foreach (bool whole in new[] { false, true })
                            {
                                if (timed && drop++ % 7 != 0) continue;
                                var drag = whole ? ContactArm.Whole(rig, hand)! : ContactArm.Limb(rig, hand)!;
                                drag.Obstacle = body;
                                var contact = HandContactDrag.For(rig, hand, drag, whole ? ContactArm.Limb(rig, hand) : null)!;
                                (contact.Surface, contact.OwnActor) = (surface, 1);
                                if (!timed) contact.FullBudget = contact.LiftBudget = contact.OtherBudget = 1e6;
                                var palm = contact.Palm;
                                var move = Vector3.Transform(hit.Point, world) + Vector3.Normalize(Vector3.TransformNormal(normal, world)) * (into ? -.03f : .03f) - palm.CentreOf(start[palm.Hand]);
                                MotionTransform[] pose = null!, shown = null!;
                                var aim = start[palm.Hand].Position;
                                for (int i = 1; i <= 12; i++)
                                {
                                    aim = start[palm.Hand].Position + move * i / 12;
                                    shown = contact.Apply(start, drag.MoveTo(start, aim, 0), aim, 0, false);
                                    drag.Keep();
                                }
                                MotionTransform[] last = null!;
                                double own = Worked(() => last = drag.MoveTo(start, aim, 0)), took = own + Worked(() => pose = contact.Apply(start, last, aim, 0, true));
                                var did = contact.Last!;
                                float Palm(MotionTransform[] p) => -surface.Signed(palm.CentreOf(p[palm.Hand]), .15f, out _, true);
                                float Fingers(MotionTransform[] p) => palm.Fingers.Chains.Max(c => Along(c, p).Max(x => -surface.Signed(x, .15f, out _, true)));
                                float turned = Turned(shown[palm.Hand].Rotation, pose[palm.Hand].Rotation);
                                drops.Add(new(Path.GetFileNameWithoutExtension(file), apart, scale, side == "_l", whole, spot, into, did.Snapped, did is { Snapped: true, OutOfReach: false }, Palm(pose), Fingers(pose), did.InsideFinger != null,
                                    (did.Gap ?? 0) - did.TargetGap - did.Lifted, did.Touching.Length, did.Tilt == 0 ? turned : 0, Palm(shown), Fingers(shown), took, own, did.Lifted, MathF.Max(Palm(start) + HandContactDrag.TipInside, Fingers(start)),
                                    Vector3.Distance(palm.CentreOf(shown[palm.Hand]), palm.CentreOf(pose[palm.Hand]))));
                            }
                    }
                }
        return drops;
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
