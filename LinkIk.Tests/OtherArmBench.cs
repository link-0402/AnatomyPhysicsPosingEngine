using LinkIk;
using LinkIk.Fixtures;
using System.Numerics;
using System.Text;

// `-- otherarm <recording> [frame] [outfits]`: how much of one's own other arm a hand can hold while that arm hangs at the side, and once
// it is swung forward to meet the hand. The outfits and the game's idle are looked for next to the recording.
static class OtherArmBench
{
    const float Tick = 1 / 60f, Apart = .035f, At = .008f; // At: metres off that still count as the spot itself, as in SlideBench
    static readonly string[] regions = ["outer shoulder", "upper arm", "elbow", "forearm", "wrist"], sides = ["front", "outside", "inside", "back"];

    /// <summary>What is done to the other arm first, degrees: the upper arm forward, the elbow bent further, the forearm in across the body.</summary>
    readonly record struct Way(string Name, float Forward = 0, float Elbow = 0, float Inward = 0);

    static readonly Way[] ways = [new("hangs"), new("34", 34), new("45", 45), new("45 20", 45, 20), new("45 60 30", 45, 60, 30), new("60 60", 60, 60)]; // forward, elbow, inward: Slappy has 45 20 for the upper arm and the elbow, 45 60 30 below

    /// <summary>Stray: held, but on other skin than that arm's. Deep: held, and on the mesh itself a limb is over 3 mm deeper than it may be. Stage: for a sample of the spots not held, how far the best of all arms gets (ArmBench.Exhaustive). -1: not looked at, or held.</summary>
    record struct Row(int Body, int Region, int Side, bool Held, float Off, int Calls, float Strain, bool Stray = false, bool Deep = false, int Stage = -1);

    // In every fourth spot, and only for these ways: it takes about a second.
    static readonly string[] looked = ["hangs", "45 20", "45 60 30"], stages = ["the hand itself", "the arm's length", "its joints", "forearm in the body", "upper arm in the body", "there is one"];

    /// <summary>The arm's bones against their parents in the game's own idle: collarbone, upper arm, forearm, hand. An emote begins in it;
    /// the clips named idle are only what is added on top of another.</summary>
    static Dictionary<string, Quaternion[]> Idle(string file)
    {
        using var r = new BinaryReader(File.OpenRead(file));
        if (Encoding.ASCII.GetString(r.ReadBytes(8)) != "ARMCLIP1") throw new InvalidDataException(file + ": not a clip file");
        int tracks = r.ReadInt32(), samples = r.ReadInt32();
        var names = Enumerable.Range(0, tracks).Select(_ => Encoding.UTF8.GetString(r.ReadBytes(r.ReadUInt16()))).ToArray();
        var track = Enumerable.Range(0, samples).Select(_ => r.ReadInt32()).ToArray();
        var found = new Dictionary<string, Quaternion[]>();
        for (int i = 0; i < samples; i++)
        {
            var turns = Enumerable.Range(0, 4).Select(_ => Quaternion.Normalize(new(r.ReadSingle(), r.ReadSingle(), r.ReadSingle(), r.ReadSingle()))).ToArray();
            if (names[track[i]].Contains(" emote/no_")) found.TryAdd(names[track[i]].Replace(" emote/no", ""), turns);
        }
        return found;
    }

    static void Rotate(BodyData body, Matrix4x4[] model, int bone, Quaternion turn)
    {
        var at = model[bone].Translation;
        var by = Matrix4x4.CreateTranslation(-at) * Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(turn)) * Matrix4x4.CreateTranslation(at);
        for (int b = 0; b < model.Length; b++)
            for (int a = b; a >= 0; a = body.Bones[a].Parent)
                if (a == bone) { model[b] *= by; break; }
    }

    static void Hang(ArmRig rig, Matrix4x4[] model, Quaternion[] idle)
    {
        ReadOnlySpan<int> bones = [rig.Chest, rig.Collar, rig.Upper, rig.Fore, rig.Hand];
        for (int i = 1; i < bones.Length; i++)
            Rotate(rig.Body, model, bones[i], ArmRig.Turn(model[bones[i - 1]]) * idle[i - 1] * Quaternion.Conjugate(ArmRig.Turn(model[bones[i]])));
    }

    // The body's own axes, as Slappy's MeetAxis has them.
    static (Vector3 Up, Vector3 Left, Vector3 Front) Axes(BodyData body, Matrix4x4[] model)
    {
        Vector3 Bone(string name) => model[Array.FindIndex(body.Bones.ToArray(), b => b.Name == name)].Translation;
        var up = Vector3.Normalize(Bone("j_kubi") - Bone("j_kosi"));
        var left = Bone("j_ude_a_l") - Bone("j_ude_a_r");
        left = Vector3.Normalize(left - up * Vector3.Dot(left, up));
        return (up, left, Vector3.Cross(left, up));
    }

    /// <summary>Degrees: the upper arm forward of straight down, out from it, and the elbow's bend forward.</summary>
    static (float Ahead, float Out, float Bend) Stance(ArmRig rig, Matrix4x4[] model)
    {
        var (up, left, front) = Axes(rig.Body, model);
        var upper = Vector3.Normalize(model[rig.Fore].Translation - model[rig.Upper].Translation);
        var fore = Vector3.Normalize(model[rig.Hand].Translation - model[rig.Fore].Translation);
        float down = -Vector3.Dot(upper, up);
        return (MathF.Atan2(Vector3.Dot(upper, front), down) / ArmRig.Degree, MathF.Atan2(Vector3.Dot(upper, left) * rig.Out, down) / ArmRig.Degree,
            MathF.Atan2(Vector3.Dot(Vector3.Cross(upper, fore), -left), Vector3.Dot(upper, fore)) / ArmRig.Degree);
    }

    // As Slappy's MeetTurn.
    static Matrix4x4[] Swung(ArmRig rig, Matrix4x4[] hanging, in Way way, in Matrix4x4 modelToWorld)
    {
        var model = hanging.ToArray();
        var (_, left, _) = Axes(rig.Body, model);
        Rotate(rig.Body, model, rig.Upper, Quaternion.CreateFromAxisAngle(-left, way.Forward * ArmRig.Degree));
        var upper = Vector3.Normalize(model[rig.Fore].Translation - model[rig.Upper].Translation);
        Rotate(rig.Body, model, rig.Fore, Quaternion.CreateFromAxisAngle(upper, way.Inward * rig.Out * ArmRig.Degree) * Quaternion.CreateFromAxisAngle(-left, way.Elbow * ArmRig.Degree));
        // Its helper bones follow as in the game's clips, and its fingers hang a little bent.
        var frame = rig.Read(model, modelToWorld);
        var grip = new Grip();
        for (int i = 0; i < ArmRig.Fingers - 1; i++) grip[i] = new(20, 30);
        ArmPose.Of(rig, frame, model, modelToWorld).With(grip).Write(rig, frame, model, modelToWorld);
        return model;
    }

    /// <summary>Every vertex as posed and the way its skin faces, none for what the reaching arm carries.</summary>
    static (Vector3[] At, Vector3[] Way) Skin(BodyPose pose, int without)
    {
        var body = pose.Body;
        var at = new Vector3[body.Positions.Length];
        var way = new Vector3[at.Length];
        var own = new bool[at.Length];
        Parallel.For(0, at.Length, v =>
        {
            at[v] = pose.Blend(v);
            float most = 0;
            foreach (var w in body.Weights(v)) if (w.Weight > most) (own[v], most) = (body.BoneRegions[w.Bone] == without, w.Weight);
        });
        foreach (var t in body.Faces(0))
        {
            if (own[t.A] || own[t.B] || own[t.C]) continue;
            var n = Vector3.Cross(at[t.B] - at[t.A], at[t.C] - at[t.A]);
            (way[t.A], way[t.B], way[t.C]) = (way[t.A] + n, way[t.B] + n, way[t.C] + n);
        }
        for (int v = 0; v < way.Length; v++) way[v] = way[v].LengthSquared() > 0 ? Vector3.Normalize(way[v]) : default;
        return (at, way);
    }

    /// <summary>Where on the other arm a vertex is: none on its hand, or where the arm has 0.3 or less of it (Slappy's OfArm).</summary>
    static int Region(ArmRig arm, int region, int vertex)
    {
        var body = arm.Body;
        float share = 0, hand = 0;
        foreach (var w in body.Weights(vertex))
        {
            if (body.BoneRegions[w.Bone] == region) share += w.Weight;
            for (int a = w.Bone; a >= 0; a = body.Bones[a].Parent) if (a == arm.Hand) { hand += w.Weight; break; }
        }
        if (share <= .3f || hand > .5f) return -1;
        Vector3 shoulder = body.Bones[arm.Upper].Reference.Translation, elbow = body.Bones[arm.Fore].Reference.Translation, wrist = body.Bones[arm.Hand].Reference.Translation;
        float Along(Vector3 a, Vector3 b) => Vector3.Dot(body.Positions[vertex] - a, b - a) / Vector3.DistanceSquared(a, b);
        float upper = Along(shoulder, elbow), fore = Along(elbow, wrist);
        return fore > .8f ? 4 : fore > .15f ? 3 : upper > .85f ? 2 : upper > .2f ? 1 : 0;
    }

    // How deep the other arm's own limbs are in the rest of the body, on the mesh itself, mm: upper arm, forearm and wrist, palm. Below zero: clear by so much.
    static float[] Depths(ArmRig arm, BodyPose pose, int region)
    {
        var bare = new ArmBench.Bare(pose, region);
        var frame = arm.Read(pose.Model, pose.ModelToWorld);
        var p = ArmPose.Of(arm, frame, pose.Model, pose.ModelToWorld);
        float palm = Enumerable.Range(0, ArmRig.PalmLimbs).Min(i => bare.Gap(ArmPose.PalmSweep(arm, frame, i, p.WristAt, p.Hand), .1f));
        return [-1000 * bare.Gap(p.UpperSweep(arm, frame), .1f), -1000 * MathF.Min(bare.Gap(p.ForeSweep(arm, frame), .1f), bare.Gap(p.WristSweep(arm, frame), .1f)), -1000 * palm];
    }

    static Row Click(ArmBench.Scene s, in ArmAsk ask, int body, int region, int side, Func<int, bool> ofArm)
    {
        var slide = new ArmSlide(s.Rig);
        ArmState state;
        int calls = 0;
        do state = slide.Update(s.Frame, ask, s.Points, s.Own, Tick);
        while (++calls < 2000 && state == ArmState.Searching);
        for (int i = 0; i < 60 && state == ArmState.Held; i++) state = slide.Update(s.Frame, ask, s.Points, s.Own, Tick); // where it comes to rest
        bool held = state == ArmState.Held;
        if (!held) return new(body, region, side, false, float.NaN, calls, float.NaN);
        int on = 0;
        for (int i = 1; i < s.At.Length; i++) if (Vector3.DistanceSquared(s.At[i], slide.Spot) < Vector3.DistanceSquared(s.At[on], slide.Spot)) on = i;
        var pose = slide.Solver.Pose;
        return new(body, region, side, true, Vector3.Distance(slide.Spot, ask.Spot), calls, ArmLimits.Take(pose.Angles).Most, !ofArm(on),
            ArmBench.Limbs(s, pose).Any(l => s.Truth.Gap(l.Sweep, l.Press) + l.Press < -.003f));
    }

    static void Measure(string name, BodyPose start, Func<bool, Quaternion[]> idle, int number, List<Row>[] rows, List<float[]>[] depths)
    {
        var data = start.Body;
        ArmRig[] rigs = [new(data, true), new(data, false)];
        var model = start.Model.ToArray();
        foreach (var rig in rigs)
        {
            var was = Stance(rig, model);
            bool hangs = MathF.Abs(was.Ahead) < 25 && MathF.Abs(was.Out) < 30 && was.Bend is > -5 and < 45;
            if (!hangs) Hang(rig, model, idle(rig.Left));
            var now = Stance(rig, model);
            Console.WriteLine($"  {(rig.Left ? "left" : "right")} arm {(hangs ? "hangs as it is" : $"was {was.Ahead:F0} forward, {was.Out:F0} out, elbow {was.Bend:F0}: put as in the idle")}: {now.Ahead:F0} forward, {now.Out:F0} out, elbow {now.Bend:F0} degrees");
        }
        // Built from the body at rest and bound to each pose, as the plugin does.
        Matrix4x4.Invert(Matrix4x4.CreateScale(start.RootScale), out var unscaled);
        var root = unscaled * start.ModelToWorld;
        var live = new ClearanceFrame(new BodySnapshot(new BodyPose(start.Actor, data, Array.ConvertAll(data.Bones.ToArray(), b => b.Reference), start.RootScale, root)));
        var points = new PointSurface(live.Snapshot);
        foreach (var rig in rigs)
        {
            var arm = rigs[rig.Left ? 1 : 0];
            int own = rig.Left ? ArmBench.LeftArm : ArmBench.RightArm, other = rig.Left ? ArmBench.RightArm : ArmBench.LeftArm;
            Part[] mask = [new(start.Actor, 0, own)];
            (int Vertex, int Region, int Side)[] spots = [];
            var told = new List<string>();
            for (int w = 0; w < ways.Length; w++)
            {
                if (!live.Bind([new(start.Actor, Swung(arm, model, ways[w], start.ModelToWorld), start.RootScale, root)])) throw new InvalidOperationException("no pose");
                points.Rebind(mask);
                var pose = live.Snapshot.Bodies[0];
                var (at, way) = Skin(pose, own);
                var open = Enumerable.Range(0, at.Length).AsParallel().AsOrdered().Where(v => way[v] != default && points.Query(Sweep.Ball(at[v] + way[v] * .008f), mask).Gap > .004f).ToArray();
                var s = new ArmBench.Scene
                {
                    Name = name, Pose = pose, Rig = rig, Frame = rig.Read(pose.Model, pose.ModelToWorld), Points = points, Truth = new ArmBench.Bare(pose, own), Own = mask,
                    At = [.. open.Select(v => at[v])], Way = [.. open.Select(v => way[v])]
                };
                s.Index();
                if (w == 0)
                {
                    // Clicked while it hangs, so on what lies open then, and the same skin every time.
                    var (up, left, front) = Axes(data, model);
                    Matrix4x4.Invert(root, out var back);
                    var picked = new List<(int Vertex, int Region, int Side)>();
                    foreach (int v in open.OrderBy(v => (uint)(v * 2654435761L)))
                    {
                        int region = Region(arm, other, v);
                        if (region < 0 || picked.Exists(o => Vector3.DistanceSquared(at[o.Vertex], at[v]) < Apart * Apart)) continue;
                        var facing = Vector3.TransformNormal(way[v], back);
                        float ahead = Vector3.Dot(facing, front), outward = Vector3.Dot(facing, left) * arm.Out;
                        picked.Add((v, region, MathF.Abs(ahead) > MathF.Abs(outward) ? ahead > 0 ? 0 : 3 : outward > 0 ? 1 : 2));
                    }
                    spots = [.. picked];
                }
                var found = new Row[spots.Length];
                bool look = looked.Contains(ways[w].Name);
                Parallel.For(0, spots.Length, i =>
                {
                    var ask = s.Spot(at[spots[i].Vertex], way[spots[i].Vertex]);
                    found[i] = Click(s, ask, number, spots[i].Region, spots[i].Side, on => Region(arm, other, open[on]) >= 0);
                    if (look && i % 4 == 0 && !found[i].Held) found[i].Stage = ArmBench.Exhaustive(s, ask, ArmBench.Square(ask.Outward), 180).Stage;
                });
                rows[w].AddRange(found);
                depths[w].Add(Depths(arm, pose, other));
                told.Add($"{ways[w].Name} {found.Count(r => r.Off <= At)}/{found.Count(r => r.Held)}");
            }
            Console.WriteLine($"  {(rig.Left ? "left" : "right")} hand, {spots.Length} spots, held at the spot/within 5 cm: {string.Join(", ", told)}");
        }
    }

    public static bool Table(string recording, int frame, string only)
    {
        string fixtures = Path.GetDirectoryName(Path.GetFullPath(recording))!;
        var idles = Idle(Path.Combine(fixtures, "clips", "arm.bin"));
        var rows = ways.Select(_ => new List<Row>()).ToArray();
        var depths = ways.Select(_ => new List<float[]>()).ToArray();
        int number = 0;
        Func<bool, Quaternion[]> Of(string race) => left => idles[race + (left ? "_l" : "_r")];
        using (var f = Fixture.Load(recording))
        {
            Console.WriteLine($"recording, frame {frame}");
            Measure("recording", ArmBench.Recorded(f, frame, false).Pose, Of("c0801"), number++, rows, depths);
        }
        foreach (var s in ArmBench.Outfitted(Path.Combine(fixtures, "outfits"), only, () => true))
        {
            Console.WriteLine(s.Name);
            Measure(s.Name, s.Pose, Of(s.Name[(s.Name.LastIndexOf('_') + 1)..]), number++, rows, depths);
        }

        Console.WriteLine($"\nall {number} bodies, both arms: held at the spot / within 5 cm, in % of the spots asked");
        Console.WriteLine($"{"",-24}{"spots",6}" + string.Concat(ways.Select(w => $"{w.Name,11}")));
        for (int r = 0; r < regions.Length; r++)
            for (int s = 0; s < sides.Length; s++) Line($"{regions[r]}, {sides[s]}", x => x.Region == r && x.Side == s);
        for (int r = 0; r < regions.Length; r++) Line(regions[r], x => x.Region == r);
        for (int s = 0; s < sides.Length; s++) Line(sides[s], x => x.Side == s);
        Line("all", _ => true);
        for (int b = 0; b < number; b++) Line($"body {b}", x => x.Body == b);
        Console.WriteLine("\nfor each way: spots that hold now and did not while it hung, and the other way round; share of the joints' limits; calls to an arm and to none; depth of that arm in the body, mm");
        for (int w = 0; w < ways.Length; w++)
        {
            var (now, was) = (rows[w], rows[0]);
            var held = now.Where(x => x.Held).ToArray();
            var none = now.Where(x => !x.Held).Select(x => (float)x.Calls).ToArray();
            int Changed(List<Row> a, List<Row> b, Func<Row, bool> good) => Enumerable.Range(0, a.Count).Count(i => good(a[i]) && !good(b[i]));
            string Deep(int limb) => $"p50 {ArmBench.Pick(depths[w].Select(d => d[limb]), .5f):F0} max {depths[w].Max(d => d[limb]):F0} more by at most {depths[w].Zip(depths[0], (d, h) => MathF.Max(d[limb], 0) - MathF.Max(h[limb], 0)).Max():F0}";
            Console.WriteLine($"{ways[w].Name,-10} spot +{Changed(now, was, x => x.Off <= At)} -{Changed(was, now, x => x.Off <= At)}, within 5 cm +{Changed(now, was, x => x.Held)} -{Changed(was, now, x => x.Held)}; of {held.Length} held {held.Count(x => x.Stray)} on other skin, {held.Count(x => x.Deep)} too deep on the mesh; " +
                $"strain p50 {ArmBench.Pick(held.Select(x => x.Strain), .5f):F2} p90 {ArmBench.Pick(held.Select(x => x.Strain), .9f):F2}; calls p50 {ArmBench.Pick(held.Select(x => (float)x.Calls), .5f):F0} p90 {ArmBench.Pick(held.Select(x => (float)x.Calls), .9f):F0}, none p50 {ArmBench.Pick(none, .5f):F0} p90 {ArmBench.Pick(none, .9f):F0}; " +
                $"upper arm {Deep(0)}, forearm {Deep(1)}, palm {Deep(2)}");
        }
        Console.WriteLine("\nof every fourth spot not held, what stops the best of all arms (exhaustive search, the spot itself)");
        for (int w = 0; w < ways.Length; w++)
            for (int r = 0; r < regions.Length && looked.Contains(ways[w].Name); r++)
                Console.WriteLine($"{ways[w].Name,-10} {regions[r],-15}" + string.Join(", ", stages.Select((name, i) => $"{name} {rows[w].Count(x => x.Region == r && x.Stage == i)}")));
        return true;

        void Line(string name, Func<Row, bool> which)
        {
            int of = rows[0].Count(which);
            if (of > 0) Console.WriteLine($"{name,-24}{of,6}" + string.Concat(rows.Select(r => $"{100f * r.Count(x => which(x) && x.Off <= At) / of,5:F0} /{100f * r.Count(x => which(x) && x.Held) / of,4:F0}")));
        }
    }
}
