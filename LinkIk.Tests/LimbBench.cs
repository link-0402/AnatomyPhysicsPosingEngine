using LinkIk;
using LinkIk.Posing;
using System.Diagnostics;
using System.Numerics;
using System.Text;

// "limbs <folder> [name]": which side of a body points are on, feet dragged in every direction, hips dragged under held feet, and palms on the
// face, each checked against the exact winding number (docs/posing.md).
static class LimbBench
{
    static readonly string[] Feet = ["j_asi_d_l", "j_asi_d_r"];

    /// <summary>One character, its body in any pose, and the thickness its leg's balls have in <see cref="LimbClear"/>.</summary>
    internal sealed class Person
    {
        public readonly string Name;
        public readonly PoseRig Rig;
        public readonly ContactSkin Skin;
        public readonly BodyShape Shape;
        public readonly MotionTransform[] Rest;
        public readonly Dictionary<string, int> Index;

        public Person(string folder, string file)
        {
            var input = ReaderCases.Load(file);
            var character = ReaderCases.Reader(folder).Read(input);
            (Name, Rig, Skin, Shape) = (Path.GetFileNameWithoutExtension(file), ContactBench.Rig(input), ContactSkin.From(character), character.Shape());
            (Rest, Index) = (Rig.RestModel(), MotionMath.Index(Rig));
        }

        public Vector3 At(string bone, MotionTransform[]? pose = null) => (pose ?? Rest)[Index[bone]].Position;

        public BodySurface Body(MotionTransform[] pose, params IEnumerable<string> without) =>
            SurfaceBuilder.Build(new ContactBody(1, Skin, Skin.Pose(Rig, pose), Matrix4x4.Identity, without.ToHashSet()));

        /// <summary>The bones a leg grows out of: the hips, the buttocks on them and the belly.</summary>
        public IEnumerable<string> Hips => Rig.Bones.Where(b => b.Name is "j_kosi" or "j_sebo_a" || b.Parent == Index["j_kosi"] && !b.Name.StartsWith("j_asi_") && !b.Name.StartsWith("n_sippo_") && !b.Name.StartsWith("j_sebo_")).Select(b => b.Name);

        public (int From, int To, float T, float Radius)[] Balls(string foot, BodyArea upper = BodyArea.Thigh, BodyArea lower = BodyArea.Shin)
        {
            var (chain, _) = PinSolver.Limb(Rig, foot);
            var side = foot.EndsWith("_l") ? BodySide.Left : BodySide.Right;
            (int, int, float, float) Ball(int from, int to, float t, BodyArea area)
            {
                var at = Vector3.Lerp(Rest[from].Position, Rest[to].Position, t);
                var cut = Shape.Limbs.FirstOrDefault(l => l.Area == area && l.Side == side)?.Cuts.MinBy(c => Vector3.DistanceSquared(c.Middle, at));
                return (from, to, t, cut == null ? .05f : (cut.Width + cut.Depth) / 4);
            }
            return [.. new[] { .5f, .75f, 1 }.Select(t => Ball(chain.Root, chain.Mid, t, upper)), .. new[] { .2f, .4f, .6f, .8f }.Select(t => Ball(chain.Mid, chain.End, t, lower))];
        }

        public (string Name, MotionTransform[] Pose)[] Poses()
        {
            MotionTransform[] With(Func<string, Vector3> foot)
            {
                var (pose, local) = ((MotionTransform[])Rest.Clone(), MotionMath.LocalSpace(Rig, Rest));
                foreach (string side in new[] { "_l", "_r" })
                {
                    var (leg, line) = PinSolver.Limb(Rig, "j_asi_d" + side);
                    PinSolver.Reach(Rig, local, pose, leg, At("j_asi_a" + side) + foot(side), line);
                }
                return pose;
            }
            Vector3 Sat(string side, float wide) => new(side == "_l" ? wide : -wide, -Vector3.Distance(At("j_asi_b" + side), At("j_asi_d" + side)), Vector3.Distance(At("j_asi_a" + side), At("j_asi_b" + side)));
            return [("standing", Rest), ("knees up", With(_ => new(0, -.12f, .22f))), ("seated", With(s => Sat(s, 0))), ("sat wide", With(s => Sat(s, .15f)))];
        }
    }

    /// <summary>
    /// How deep a leg really lies in the body as <paramref name="pose"/> has it, by <see cref="LimbClear"/>'s rule (a thigh thinner to the skin of
    /// the hips the nearer it is to them, all counted less towards the foot), but with the body built in that pose and the exact winding number.
    /// </summary>
    internal static float[] Real(Person who, string foot, MotionTransform[] pose, BodySurface body, BodySurface far) => Real(PinSolver.Limb(who.Rig, foot).Chain, who.Balls(foot), pose, body, far);

    internal static float[] Real(PinChain chain, (int From, int To, float T, float Radius)[] balls, MotionTransform[] pose, BodySurface body, BodySurface far, bool quick = false)
    {
        return [.. balls.Select(ball =>
        {
            var p = Vector3.Lerp(pose[ball.From].Position, pose[ball.To].Position, ball.T);
            float reach = ball.Radius + .005f, whole = body.ClosestSkin(p, reach)?.Distance ?? reach, rest = far.ClosestSkin(p, reach)?.Distance ?? reach;
            float thin = ball.From == chain.Root ? 2 * ball.T - 1 : 1;
            var touch = MathF.Max(MathF.Max(ball.Radius - rest, ball.Radius * thin * thin * (3 - 2 * thin) - whole), 0);
            // The quick way is the library's own winding number, which this bench holds against the exact one.
            if (quick ? body.Side(0, p) < 0 : Winding(body, p) > .6)
                touch = MathF.Max(ball.Radius - rest, ball.Radius * thin * thin * (3 - 2 * thin) - whole) + 2 * whole;
            var share = Math.Clamp(Vector3.Distance(p, pose[chain.End].Position) / (.35f * Vector3.Distance(pose[chain.Mid].Position, pose[chain.End].Position)), 0, 1);
            return touch * share * share * (3 - 2 * share);
        })];
    }

    static float Deeper(float[] now, float[] start) => now.Zip(start).Max(d => d.First - d.Second);

    /// <summary>The winding number of all a surface holds but hair, triangle by triangle.</summary>
    internal static double Winding(BodySurface s, Vector3 p)
    {
        double sum = 0;
        for (int t = 0; t < s.TriangleCount; t++)
        {
            if (s.IsHair(t)) continue;
            Vector3 a = s.Corner(t, 0) - p, b = s.Corner(t, 1) - p, c = s.Corner(t, 2) - p;
            double la = a.Length(), lb = b.Length(), lc = c.Length();
            sum += 2 * Math.Atan2(Vector3.Dot(a, Vector3.Cross(b, c)), la * lb * lc + Vector3.Dot(a, b) * lc + Vector3.Dot(b, c) * la + Vector3.Dot(c, a) * lb);
        }
        return sum / (4 * Math.PI);
    }

    static LimbClear Guard(Person who, ContactSurface surface, MotionTransform[] start, IEnumerable<int> turned, string foot) =>
        LimbClear.For(who.Rig, foot, start, new PosedSurface(surface, who.Rig, start, turned, 1, triangles: true, limb: LimbBones.Of(who.Rig, foot)), who.Shape)!;

    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        var texts = new string[files.Length];
        var totals = new SortedDictionary<string, double[]>();
        void Add(string key, params double[] values)
        {
            lock (totals)
            {
                if (!totals.TryGetValue(key, out var sum)) totals[key] = sum = new double[values.Length];
                // The last one is a largest, the others are counts.
                for (int i = 0; i < values.Length; i++) sum[i] = i == values.Length - 1 ? Math.Max(sum[i], values[i]) : sum[i] + values[i];
            }
        }
        Parallel.For(0, files.Length, new() { MaxDegreeOfParallelism = 6 }, f =>
        {
            var (who, text) = (new Person(folder, files[f]), new StringBuilder());
            Sides(who, text, Add);
            FeetInAir(who, text, Add);
            HipDrags(who, text, Add);
            HipSteps(who, text, Add);
            Palms(who, text, Add);
            texts[f] = text.ToString();
        });
        foreach (string text in texts) Console.Write(text);
        Console.WriteLine("\nall together (counts, the last one the largest)");
        foreach (var (key, sum) in totals) Console.WriteLine($"  {key}: {string.Join(", ", sum.Select(v => $"{v:0.##}"))}");
        // Times one after another, nothing else running here.
        foreach (string file in files.Where(f => Path.GetFileName(f) is "vanilla_c0201.json" or "worn.json")) Times(new Person(folder, file));
        return files.Length > 0;
    }

    static Vector3 Random(Random random) => new Vector3(random.NextSingle() - .5f, random.NextSingle() - .5f, random.NextSingle() - .5f);

    /// <summary>Points about the places where the nearest triangle's side was wrong, against the exact winding number.</summary>
    static void Sides(Person who, StringBuilder text, Action<string, double[]> add)
    {
        var body = who.Body(who.Rest);
        var surface = new ContactSurface(body, Matrix4x4.Identity);
        var (head, random) = (who.At("j_kao"), new Random(5));
        float tall = who.At("j_kao").Y / 1.5f;
        Vector3 Skin(Vector3 way) => body.Raycast(head + new Vector3(0, .05f, .02f) * tall + way * .4f, -way, .4f, true)?.Point ?? head;
        var ear = Enumerable.Range(0, body.TriangleCount).Where(t => !body.IsHair(t) && body.Corner(t, 0).Y > head.Y).MaxBy(t => body.Corner(t, 0).X);
        (string, Vector3, float)[] places =
        [
            ("fingers", who.At("j_naka_b_l"), .08f), ("thumb", who.At("j_oya_b_l"), .06f), ("chin", Skin(Vector3.Normalize(new(0, -.6f, 1))), .08f), ("cheek", Skin(Vector3.Normalize(new(1, -.2f, 1))), .08f),
            ("ear", body.Corner(ear, 0), .08f), ("crotch", (who.At("j_asi_a_l") + who.At("j_asi_a_r")) / 2 - new Vector3(0, .06f * tall, 0), .12f),
            ("thighs", (Vector3.Lerp(who.At("j_asi_a_l"), who.At("j_asi_b_l"), .4f) + Vector3.Lerp(who.At("j_asi_a_r"), who.At("j_asi_b_r"), .4f)) / 2, .12f), ("belly", who.At("j_sebo_a"), .3f),
        ];
        foreach (var (name, at, size) in places)
        {
            int count = body.TriangleCount > 50000 ? 150 : 600, unsure = 0, inAsOut = 0, outAsIn = 0;
            float worst = 0;
            for (int i = 0; i < count; i++)
            {
                var p = at + Random(random) * size * tall;
                double w = Winding(body, p);
                float signed = surface.Signed(p, .1f, out _, true);
                if (w is > .25 and < .75) { unsure++; continue; }
                if (w > .5 == signed < 0 || MathF.Abs(signed) < 1e-4f) continue;
                if (w > .5) inAsOut++; else outAsIn++;
                worst = MathF.Max(worst, body.ClosestSkin(p, .1f)?.Distance ?? .1f);
            }
            add($"sides {name} (points, winding between .25 and .75, inside read outside, outside read inside, mm off)", [count, unsure, inAsOut, outAsIn, worst * 1000]);
            if (inAsOut + outAsIn > 0) text.AppendLine($"{who.Name} sides {name}: {inAsOut} inside read as outside, {outAsIn} outside as inside of {count}, up to {worst * 1000:F0} mm");
        }
    }

    /// <summary>Each foot from standing and from seated to 26 directions, and four kicks back, in 100 steps: what swung with nothing really in the way.</summary>
    static void FeetInAir(Person who, StringBuilder text, Action<string, double[]> add)
    {
        Vector3[] ways = [.. from x in new[] { -1, 0, 1 } from y in new[] { -1, 0, 1 } from z in new[] { -1, 0, 1 } where (x, y, z) != (0, 0, 0) select Vector3.Normalize(new(x, y, z)) * .5f,
            new(.05f, .3f, -.5f), new(.1f, .5f, -.5f), new(.25f, .4f, -.4f), new(0, .15f, -.4f), new(0, .55f, .3f), new(.1f, .7f, .2f)];
        foreach (var (name, start) in who.Poses().Where(p => p.Name is "standing" or "seated"))
        {
            const string foot = "j_asi_d_l";
            var limb = LimbBones.Names(who.Rig, foot);
            var (body, far) = (who.Body(start, limb), who.Body(start, limb.Concat(who.Hips)));
            var surface = new ContactSurface(who.Body(start), Matrix4x4.Identity);
            var (chain, line) = PinSolver.Limb(who.Rig, foot);
            float length = Vector3.Distance(who.Rest[chain.Root].Position, who.Rest[chain.Mid].Position) + Vector3.Distance(who.Rest[chain.Mid].Position, who.Rest[chain.End].Position);
            var begun = Real(who, foot, start, body, far);
            foreach (var way in ways)
            {
                var guard = Guard(who, surface, start, chain.Bones, foot);
                int swung = 0, idle = 0, missed = 0;
                float most = 0, step = 0, plain = 0;
                Vector3? knee = null, was = null;
                for (int i = 0; i <= 100; i++)
                {
                    var (local, model) = (MotionMath.LocalSpace(who.Rig, start), (MotionTransform[])start.Clone());
                    PinSolver.Reach(who.Rig, local, model, chain, start[chain.End].Position + way * length * (i / 100f), line);
                    var pose = guard.Apply(model);
                    if (guard.Last.Angle != 0 || i % 10 == 0)
                    {
                        // A dense outfit's exact winding number only now and then.
                        float real = body.TriangleCount < 50000 || i % 20 == 0 ? Deeper(Real(who, foot, model, body, far), begun) : 1;
                        if (guard.Last.Angle != 0 && real < .0005f) (idle, most) = (idle + 1, MathF.Max(most, MathF.Abs(guard.Last.Angle)));
                        if (real is > .01f and < 1 && guard.Last.Before < .001f) missed++;
                    }
                    if (guard.Last.Angle != 0) swung++;
                    if (knee is { } k) (step, plain) = (MathF.Max(step, Vector3.Distance(k, pose[chain.Mid].Position)), MathF.Max(plain, Vector3.Distance(was!.Value, model[chain.Mid].Position)));
                    (knee, was) = (pose[chain.Mid].Position, model[chain.Mid].Position);
                }
                add($"foot from {name} (drags, that swung, that swung with nothing there, steps so, real ones missed, degrees for nothing)", [1, swung > 0 ? 1 : 0, idle > 0 ? 1 : 0, idle, missed, most]);
                if (idle > 0) text.AppendLine($"{who.Name} foot from {name} by {way}: swung on {swung}, for nothing on {idle} up to {most:F0} degrees; knee's step {step * 1000:F0} mm, {plain * 1000:F0} plain");
            }
        }
    }

    static readonly (string Name, Vector3 Way)[] HipWays = [("left", Vector3.UnitX), ("right", -Vector3.UnitX), ("down", -Vector3.UnitY), ("back", -Vector3.UnitZ), ("down and back", Vector3.Normalize(new(0, -1, -1))), ("down and ahead", Vector3.Normalize(new(0, -1, 1)))];

    internal static (int Hips, System.Collections.Immutable.ImmutableArray<HipAnchor> Anchors, int[] Turned) Hold(Person who)
    {
        var (anchors, hips) = (HipSolver.Anchors(who.Rig, HipSolver.Defaults), who.Index[PinChains.Hips]);
        return (hips, anchors, [.. HipSolver.Turned(anchors.AsSpan()).Concat(anchors.Select(a => a.Bone)).Append(hips).Append(HipSolver.Carried(who.Rig)).Distinct()]);
    }

    internal static MotionTransform[] Dragged(Person who, MotionTransform[] start, int hips, System.Collections.Immutable.ImmutableArray<HipAnchor> anchors, Vector3 by)
    {
        var (local, model) = (MotionMath.LocalSpace(who.Rig, start), (MotionTransform[])start.Clone());
        HipSolver.Solve(who.Rig, local, model, hips, start[hips].Position + by, anchors.AsSpan(), start);
        return model;
    }

    /// <summary>The hips dragged with hands and feet held: what the guard says against the body as that pose has it.</summary>
    static void HipDrags(Person who, StringBuilder text, Action<string, double[]> add)
    {
        var (hips, anchors, turned) = Hold(who);
        foreach (var (name, start) in who.Poses())
        {
            var surface = new ContactSurface(who.Body(start), Matrix4x4.Identity);
            foreach (string foot in Feet)
            {
                var limb = LimbBones.Names(who.Rig, foot);
                var guard = Guard(who, surface, start, turned, foot);
                var begun = Real(who, foot, start, who.Body(start, limb), who.Body(start, limb.Concat(who.Hips)));
                foreach (var (way, by) in HipWays)
                    foreach (float far in new[] { .05f, .1f, .2f, .3f })
                    {
                        var model = Dragged(who, start, hips, anchors, by * far);
                        guard.Apply(model);
                        float real = Deeper(Real(who, foot, model, who.Body(model, limb), who.Body(model, limb.Concat(who.Hips))), begun), said = guard.Last.Before;
                        bool ghost = said > .01f && real < .001f, miss = real > .01f && said < .001f, both = real > .01f && said >= .001f;
                        add($"hips from {name} (drags, really 1 cm in and caught, missed, told 1 cm with nothing there, mm told so)", [1, both ? 1 : 0, miss ? 1 : 0, ghost ? 1 : 0, ghost ? said * 1000 : 0]);
                        if (ghost || miss) text.AppendLine($"{who.Name} hips from {name} {way} {far * 100:F0} cm, {foot}: told {said * 1000:F0} mm, really {real * 1000:F0}");
                    }
            }
        }
    }

    /// <summary>The hips dragged 25 cm in 1 mm steps: the knee's step against the plain drag's.</summary>
    static void HipSteps(Person who, StringBuilder text, Action<string, double[]> add)
    {
        var (hips, anchors, turned) = Hold(who);
        foreach (var (name, start) in who.Poses())
        {
            var surface = new ContactSurface(who.Body(start), Matrix4x4.Identity);
            foreach (string foot in Feet)
                foreach (var (way, by) in HipWays.Take(4))
                {
                    var guard = Guard(who, surface, start, turned, foot);
                    var mid = PinSolver.Limb(who.Rig, foot).Chain.Mid;
                    Vector3? knee = null, was = null;
                    float step = 0, plain = 0, worst = 0;
                    int over = 0;
                    string at = "";
                    for (int i = 0; i <= 250; i++)
                    {
                        var model = Dragged(who, start, hips, anchors, by * .001f * i);
                        var pose = guard.Apply(model);
                        if (knee is { } k)
                        {
                            float now = Vector3.Distance(k, pose[mid].Position), without = Vector3.Distance(was!.Value, model[mid].Position);
                            if (now - without > .02f) over++;
                            if (now - without > worst) (worst, at) = (now - without, $"at {i} mm, {guard.Last.Before * 1000:F0} deep, {guard.Last.After * 1000:F0} after {guard.Last.Angle:F0} degrees");
                            (step, plain) = (MathF.Max(step, now), MathF.Max(plain, without));
                        }
                        (knee, was) = (pose[mid].Position, model[mid].Position);
                    }
                    add($"1 mm of hips from {name} (drags, steps of the knee 2 cm past the plain one's, mm past it)", [1, over, worst * 1000]);
                    if (over > 0) text.AppendLine($"{who.Name} 1 mm of hips from {name} {way}, {foot}: {over} knee steps 2 cm past the plain one's, up to {step * 1000:F0} mm ({plain * 1000:F1} plain) {at}");
                }
        }
    }

    /// <summary>The left palm settled on the chin, the cheek and the head: how deep its fingers really are and whether the result says so.</summary>
    static void Palms(Person who, StringBuilder text, Action<string, double[]> add)
    {
        var body = who.Body(who.Rest, LimbBones.Names(who.Rig, "j_te_l"));
        var surface = new ContactSurface(body, Matrix4x4.Identity);
        var middle = who.At("j_kao") + new Vector3(0, .05f, .02f) * who.At("j_kao").Y / 1.5f;
        foreach (var (name, toward) in new (string, Vector3)[] { ("chin", new(0, -.6f, 1)), ("cheek", new(1, -.2f, 1)), ("side of the head", new(1, .5f, 0)), ("forehead", new(.2f, .8f, 1)) })
        {
            var way = Vector3.Normalize(toward);
            if (body.Raycast(middle + way * .4f, -way, .4f, true) is not { } spot) continue;
            var drag = ContactArm.Whole(who.Rig, "j_te_l")!;
            var contact = HandContactDrag.For(who.Rig, "j_te_l", drag, ContactArm.Limb(who.Rig, "j_te_l"))!;
            (contact.Surface, contact.OwnActor, contact.FullBudget, contact.LiftBudget, contact.Placed) = (surface, 1, 1e6, 1e6, spot.Point);
            var pose = contact.Apply(who.Rest, drag.MoveTo(who.Rest, spot.Point + way * .05f, 0), spot.Point + way * .05f, 0, true);
            if (contact.Last is not { Snapped: true, OutOfReach: false } result) { add($"palms on the {name} (out of reach)", [1]); continue; }
            float real = contact.Palm.Fingers.Chains.SelectMany(c => PalmRig.Parts(c, pose)).Max(p => (body.ClosestSkin(p, .1f)?.Distance ?? .1f) * (Winding(body, p) > .5 ? 1 : -1));
            bool silent = real > HandContactDrag.TipInside + .002f && result.InsideFinger == null, wrongly = real < HandContactDrag.TipInside - .002f && result.InsideFinger != null;
            add($"palms on the {name} (settled, a finger 17 mm in and not said, said and not so, mm in)", [1, silent ? 1 : 0, wrongly ? 1 : 0, real * 1000]);
            if (silent || wrongly) text.AppendLine($"{who.Name} palm on the {name}: a finger really {real * 1000:F0} mm in, told {result.InsideFinger ?? "none"} {result.InsideDepth * 1000:F0}");
        }
    }

    /// <summary>Two bodies face to face: what building the surface and a leg's guard cost, and a hip drag's frames with both legs guarded.</summary>
    static void Times(Person who)
    {
        double Ms(Action what)
        {
            var clock = Stopwatch.StartNew();
            what();
            return clock.Elapsed.TotalMilliseconds;
        }
        string Spread(List<double> times) => times.Order().ToArray() is { Length: > 0 } t ? $"{t[t.Length / 2]:F2} median, {t[t.Length * 95 / 100]:F2} of 95 %, {t[^1]:F2} worst ({t.Length})" : "none";
        var (hips, anchors, turned) = Hold(who);
        var start = who.Poses()[2].Pose;
        var (pose, other) = (who.Skin.Pose(who.Rig, start), Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .45f));
        BodySurface both = null!;
        var builds = Enumerable.Range(0, 7).Select(_ => Ms(() => both = SurfaceBuilder.Build([new(1, who.Skin, pose, Matrix4x4.Identity), new(2, who.Skin, pose, other)], Vector3.Zero, float.PositiveInfinity, true, out var _))).ToList();
        var surface = new ContactSurface(both, Matrix4x4.Identity);
        double first = Ms(() => surface.Signed(who.At("j_sebo_b"), .01f));
        long before = GC.GetTotalMemory(true), given = GC.GetTotalAllocatedBytes(true);
        var guards = new List<LimbClear>();
        var made = Enumerable.Range(0, 5).Select(_ => Ms(() => guards = [.. Feet.Select(foot => Guard(who, surface, start, turned, foot))])).ToList();
        given = GC.GetTotalAllocatedBytes(true) - given;
        Console.WriteLine($"\n{who.Name}, {both.TriangleCount} triangles of two bodies: built in {Spread(builds)} ms, the first point {first:F1}; two legs' guards {Spread(made)} ms, {(GC.GetTotalMemory(true) - before) / 1e6:F1} MB kept, {given / 5e6:F1} MB used");
        foreach (var (name, by) in new[] { ("down and ahead", new Vector3(0, -.002f, .001f)), ("left", new(.002f, 0, 0)), ("back", new(0, 0, -.002f)) })
        {
            var (touching, clear) = (new List<double>(), new List<double>());
            for (int i = 0; i <= 120; i++)
            {
                var model = Dragged(who, start, hips, anchors, by * i);
                foreach (var guard in guards)
                {
                    double took = Ms(() => guard.Apply(model));
                    (guard.Last.Before > LimbClear.Sinks ? touching : clear).Add(took);
                }
            }
            Console.WriteLine($"  hips {name}, ms a leg: {Spread(touching)} touching; {Spread(clear)} not");
        }
        // Points about the skin, as a palm's search asks.
        var random = new Random(3);
        Vector3[] points = [.. Enumerable.Range(0, 20000).Select(_ => both.Corner(random.Next(both.TriangleCount), 0) + Random(random) * .06f)];
        Console.WriteLine($"  a point's depth {Ms(() => { foreach (var p in points) surface.Signed(p, .05f, out _, true); }) * 1000 / points.Length:F2} us, its closest skin alone {Ms(() => { foreach (var p in points) both.ClosestSkin(p, .05f); }) * 1000 / points.Length:F2}");
    }
}
