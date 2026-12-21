using LinkIk;
using LinkIk.Fixtures;
using System.Diagnostics;
using System.Numerics;

// `-- points <folder>` and part of `-- fixture <folder>`: PointSurface on a recorded body against
// MeshReference, on points about the skin and on sweeps shaped like an arm.
static class RealPoints
{
    const int Left = 1, Right = 2, Shins = 3;

    /// <summary>False when a check failed.</summary>
    public static bool Table(Fixture f, bool own, bool every)
    {
        var holder = f.Bodies.FirstOrDefault(b => b.Skin != null);
        if (f.Frames.Count == 0 || holder == null) return true;
        bool ok = true;
        if (own) ok &= Scene(f, holder, true);
        if (every) ok &= Scene(f, holder, false);
        Console.WriteLine(ok ? "points: all checks passed" : "points: FAILED");
        return ok;
    }

    // The body as an arm meets it: its own skin alone, or skin and everything worn as one solid.
    static bool Scene(Fixture f, FixtureBody holder, bool ownSkin)
    {
        var skin = holder.Skin!;
        // The shins and feet are a region too: no hand's arm gets there, so a caller leaves them out.
        var regions = RealBody.Regions(holder.Bones);
        for (int b = 0; b < regions.Length; b++)
            for (int a = b, depth = 0; a >= 0 && depth < regions.Length; a = holder.Bones[a].Parent, depth++)
                if (holder.Bones[a].Name is "j_asi_c_l" or "j_asi_c_r") regions[b] = Shins;
        var byName = new Dictionary<string, int>();
        for (int b = 0; b < holder.Bones.Count; b++) byName.TryAdd(holder.Bones[b].Name, regions[b]);
        int Region(string name) => byName.GetValueOrDefault(name);
        var data = holder.ToBodyData(Region);
        if (ownSkin)
        {
            var full = data;
            data = holder.ToBodyData(Region, p => full.Pieces[p].Layer == Layer.Skin && full.Pieces[p].Mode == PieceMode.Closed
                ? full.Pieces[p] : full.Pieces[p] with { Mode = PieceMode.Ignore });
        }
        else data = data.Joined();
        int[] played = [.. Enumerable.Range(0, data.Pieces.Length).Where(p => data.Pieces[p].Mode != PieceMode.Ignore)];
        string name = ownSkin ? "own skin" : "joined";
        var clock = Stopwatch.StartNew();
        var layout = PointLayout.For(data, .01f);
        Console.WriteLine($"points, {name}: {played.Length} pieces, {played.Sum(p => data.Faces(p).Length)} triangles -> {layout.Samples.Count} samples " +
            $"({layout.Samples.Bone.Length / (float)layout.Samples.Count:F1} bones each), {layout.Guards.Count} guard balls " +
            $"({layout.Guards.Bone.Length / (float)Math.Max(1, layout.Guards.Count):F1} bones each), {layout.Inner} of the samples inner, built in {clock.ElapsedMilliseconds} ms");
        bool ok = true;
        foreach (int frame in new[] { 0, f.Frames.Count - 1 }.Distinct())
            foreach (int region in ownSkin ? new[] { -1, Right } : [Right])
                ok &= Frame(f, holder, data, frame, region, $"{name}, frame {frame}, {(region < 0 ? "nothing" : region == Left ? "left arm" : "right arm")} excluded", ownSkin);
        Costs(f, holder, data, name);
        return ok;
    }

    static bool Frame(Fixture f, FixtureBody holder, BodyData data, int frame, int region, string name, bool strict)
    {
        var origin = f.Record(frame, holder.Gen)!.Root(FixtureStage.Out).T;
        var snap = f.Snapshot(frame, FixtureStage.Out, b => b == holder ? data : b.ToBodyData(), origin);
        var pose = snap.Bodies.ToArray().First(p => p.Body == data);
        Part[] exclude = region < 0 ? [] : [.. Enumerable.Range(0, data.Pieces.Length).Select(p => new Part(pose.Actor, p, region))];
        var points = new PointSurface(snap);
        points.Rebind(exclude);
        var mesh = new MeshReference(snap);
        var (at, way) = Skin(pose, data, region);
        var random = new Random(7);

        // Points from 6 cm inside to 4 cm outside of evenly spread vertices.
        var balls = Enumerable.Range(0, 2400).Select(i =>
        {
            int v = (int)((long)i * at.Length / 2400);
            return Sweep.Ball(at[v] + way[v] * (random.NextSingle() * .10f - .06f));
        }).ToArray();
        var truth = Ask(mesh, balls, exclude);
        var got = Ask(points, balls, exclude);
        var errors = new List<float>();
        int wrong = 0, wrongIn = 0, skipped = 0;
        float deepest = 0;
        for (int i = 0; i < balls.Length; i++)
        {
            if (truth[i].Quality == Quality.Unknown || MathF.Abs(truth[i].Gap) > .049f)
            {
                skipped++;
                continue;
            }
            errors.Add(MathF.Abs(got[i].Gap - truth[i].Gap) * 1000);
            if (MathF.Abs(truth[i].Gap) < .005f || got[i].Gap > 0 == truth[i].Gap > 0) continue;
            wrong++;
            if (truth[i].Gap < 0) wrongIn++;
            if (MathF.Abs(truth[i].Gap) > deepest) deepest = MathF.Abs(truth[i].Gap);
        }
        errors.Sort();
        Console.WriteLine($"{name}: {balls.Length} points ({skipped} past the range or undecided by the reference), error p50 {At(errors, .5):F2} p95 {At(errors, .95):F2} " +
            $"p99 {At(errors, .99):F2} max {errors[^1]:F1} mm; wrong side deeper than 5 mm {wrong} ({wrongIn} really inside), deepest {deepest * 1000:F1} mm");

        // Sweeps shaped like a forearm and an upper arm, 25 cm along the skin at up to 40 degrees to it,
        // aimed from 3 cm in to 4 cm clear.
        Sweep Limb(int i, float length, float low, float high) => RealPoints.Limb(random, at, way, i, length, low, high);
        var sweeps = Enumerable.Range(0, 200).Select(i => Limb(i, .25f, -.03f, .04f)).ToArray();
        truth = Ask(mesh, sweeps, exclude);
        got = Ask(points, sweeps, exclude);
        // Asked with a metre of compression, the gap is the depth; the search never stops early.
        var depth = Ask(points, sweeps, exclude, 1);
        List<float> over = [], under = [];
        int clear = 0, inside = 0, unknown = 0, falseClear = 0, falseInside = 0, missed = 0, decided = 0;
        float worst = 0;
        for (int i = 0; i < sweeps.Length; i++)
        {
            if (truth[i].Quality == Quality.Unknown) continue;
            decided++;
            float real = truth[i].Gap, gap = depth[i].Gap;
            if (got[i].Quality == Quality.ProvenClear) clear++;
            else if (got[i].Quality == Quality.ProvenInside) inside++;
            else unknown++;
            if (got[i].Quality == Quality.ProvenClear && real < 0)
            {
                falseClear++;
                worst = MathF.Min(worst, real);
            }
            if (got[i].Quality == Quality.ProvenInside && real >= 0) falseInside++;
            if (got[i].Quality != Quality.ProvenClear && real >= .005f) missed++;
            if (real > .049f || real < -.02f) continue;
            (gap > real ? over : under).Add(MathF.Abs(gap - real) * 1000);
        }
        over.Sort();
        under.Sort();
        Console.WriteLine($"  {decided} arm sweeps ({truth.Count(t => t.Quality == Quality.ProvenClear)} clear by the reference): clear {clear}, inside {inside}, undecided {unknown}; " +
            $"false clear {falseClear} (worst {worst * 1000:F1} mm), false inside {falseInside}, refused though 5 mm clear {missed}; " +
            $"reads too clear by p95 {At(over, .95):F2} max {At(over, 1):F1} mm, too near by p95 {At(under, .95):F2} max {At(under, 1):F1} mm");

        // Limbs sunk 3 to 12 cm, of a forearm's and a hand's length. Nearly all are inside, so only the
        // answers that say clear need the slow reference.
        int sunk = 0;
        float sunkWorst = 0;
        foreach (float length in new[] { .25f, .08f })
        {
            var deep = Enumerable.Range(0, 10000).Select(i => Limb(i, length, -.12f, -.03f)).ToArray();
            var said = Ask(points, deep, exclude);
            var suspects = Enumerable.Range(0, deep.Length).Where(i => said[i].Quality == Quality.ProvenClear).ToArray();
            var real = Ask(mesh, [.. suspects.Take(200).Select(i => deep[i])], exclude);
            int bad = real.Count(r => r.Quality == Quality.ProvenInside);
            float gap = real.Length == 0 ? 0 : MathF.Min(0, real.Min(r => r.Gap));
            sunk += bad;
            sunkWorst = MathF.Min(sunkWorst, gap);
            Console.WriteLine($"  {deep.Length} sunken limbs of {length * 100:F0} cm: inside {said.Count(r => r.Quality == Quality.ProvenInside)}, undecided {said.Count(r => r.Quality == Quality.Unknown)}, " +
                $"clear {suspects.Length} ({real.Length} checked, {bad} of them really inside, worst {gap * 1000:F1} mm)");
        }
        if (region == Right) OwnArm(points, mesh, pose, exclude);
        // A few near misses are the allowance at work; a clear answer over a millimetre in is a fault, and
        // so is refusing a limb that is well clear.
        return !strict || worst > -.001f && sunkWorst > -.001f && unknown <= .1f * decided && falseInside == 0 && missed == 0;
    }

    // A limb over the skin at a random vertex, its surface low to high metres off it, up to 40 degrees to it.
    internal static Sweep Limb(Random random, Vector3[] at, Vector3[] way, int i, float length, float low, float high)
    {
        int v = random.Next(at.Length);
        var n = way[v];
        var side = Vector3.Normalize(Vector3.Cross(n, MathF.Abs(n.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ));
        side = Vector3.Transform(side, Quaternion.CreateFromAxisAngle(n, random.NextSingle() * MathF.Tau));
        float lift = random.NextSingle() * .7f, aim = low + random.NextSingle() * (high - low), share = random.NextSingle();
        var along = Vector3.Normalize(side * MathF.Cos(lift) + n * MathF.Sin(lift));
        var (ra, rb) = i % 2 == 0 ? (.022f, .041f) : (.04f, .036f);
        var touch = at[v] + n * (aim + float.Lerp(ra, rb, share));
        return new Sweep(touch - along * length * share, touch + along * length * (1 - share), ra, rb);
    }

    // The excluded arm where the animation holds it, from the shoulder on: here the live arm starts.
    static void OwnArm(PointSurface points, MeshReference mesh, BodyPose pose, Part[] exclude)
    {
        var bones = pose.Body.Bones.ToArray();
        Vector3 Bone(string name) => Vector3.Transform(pose.Model[Array.FindIndex(bones, b => b.Name == name)].Translation, pose.ModelToWorld);
        Vector3 shoulder = Bone("j_ude_a_r"), elbow = Bone("j_ude_b_r");
        var row = new List<string>();
        for (int cm = 0; cm <= 14; cm += 2)
        {
            var at = Sweep.Ball(shoulder + Vector3.Normalize(elbow - shoulder) * cm * .01f);
            row.Add($"{cm}: {points.Query(at, exclude, 1).Gap * 1000:F0}/{mesh.Query(at, exclude).Gap * 1000:F0}");
        }
        Console.WriteLine($"  own upper arm's axis, cm from the shoulder: gap in mm by the points/the reference: {string.Join(", ", row)}");
    }

    static float At(List<float> sorted, double share) => sorted.Count == 0 ? 0 : sorted[(int)Math.Min(share * sorted.Count, sorted.Count - 1)];

    internal static Clearance[] Ask(IBodyClearance body, Sweep[] sweeps, Part[] exclude, float compression = 0)
    {
        var answers = new Clearance[sweeps.Length];
        Parallel.For(0, sweeps.Length, i => answers[i] = body.Query(sweeps[i], exclude, compression));
        return answers;
    }

    // Posed vertices of the skin in play with their outward normals: the largest solid of the skin layer.
    internal static (Vector3[] At, Vector3[] Way) Skin(BodyPose pose, BodyData data, params int[] without)
    {
        int piece = Enumerable.Range(0, data.Pieces.Length).Where(p => data.Pieces[p] is { Mode: PieceMode.Closed, Layer: Layer.Skin })
            .MaxBy(p => data.Faces(p).Length);
        var normal = new Dictionary<int, Vector3>();
        foreach (var part in data.Split(piece).Regions)
        {
            if (without.Contains(part.Id)) continue;
            foreach (var t in part.Faces)
            {
                Vector3 a = pose.Blend(t.A), b = pose.Blend(t.B), c = pose.Blend(t.C);
                var n = Vector3.Cross(b - a, c - a);
                foreach (int v in new[] { t.A, t.B, t.C }) normal[v] = normal.GetValueOrDefault(v) + n;
            }
        }
        var used = normal.Where(n => n.Value.LengthSquared() > 0).OrderBy(n => n.Key).ToArray();
        return ([.. used.Select(n => pose.Blend(n.Key))], [.. used.Select(n => Vector3.Normalize(n.Value))]);
    }

    static void Costs(Fixture f, FixtureBody holder, BodyData data, string name)
    {
        int last = f.Frames.Count - 1;
        var origin = f.Record(0, holder.Gen)!.Root(FixtureStage.Out).T;
        PoseInput[] Inputs(int frame) => [.. f.Frames[frame].Bodies.Select(r => f.Body(r.Gen)).Where(b => b == holder).Select(b =>
        {
            var record = f.Record(frame, b.Gen)!;
            var pose = b.Pose(record, FixtureStage.Out, data, origin);
            var root = record.Root(FixtureStage.Out);
            return new PoseInput(pose.Actor, pose.Model.ToArray(), pose.RootScale,
                Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(root.R)) * Matrix4x4.CreateTranslation(root.T - origin));
        })];
        var inputs = new[] { Inputs(0), Inputs(last) };
        var frame = new ClearanceFrame(new BodySnapshot(holder.Pose(f.Record(0, holder.Gen)!, FixtureStage.Out, data, origin)));
        int actor = inputs[0][0].Actor;
        Part[] mask = [.. Enumerable.Range(0, data.Pieces.Length).SelectMany(p => new Part[] { new(actor, p, Right), new(actor, p, Shins) })];
        var points = new PointSurface(frame.Snapshot);
        var binds = new List<double>();
        for (int i = 0; i < 400; i++)
        {
            frame.Bind(inputs[i % 2]);
            long start = Stopwatch.GetTimestamp();
            points.Rebind(mask);
            binds.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds);
        }
        binds.Sort();
        var pose = frame.Snapshot.Bodies[0];
        var (at, way) = Skin(pose, data, Right, Shins);
        double[] Time(Func<Vector3, Vector3, Vector3, Sweep> make)
        {
            var costs = new List<double>();
            for (int i = 0; i < 200; i++)
            {
                int v = (int)((long)i * at.Length / 200);
                var side = Vector3.Normalize(Vector3.Cross(way[v], MathF.Abs(way[v].Y) < .9f ? Vector3.UnitY : Vector3.UnitZ));
                var sweep = make(at[v], way[v], side);
                var batch = new double[3];
                for (int k = 0; k < 3; k++)
                {
                    long start = Stopwatch.GetTimestamp();
                    for (int j = 0; j < 20; j++) points.Query(sweep, mask);
                    batch[k] = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 20;
                }
                costs.Add(batch.Order().ElementAt(1));
            }
            costs.Sort();
            return [.. costs];
        }
        var ball = Time((p, n, _) => Sweep.Ball(p + n * .03f, .02f));
        var touching = Time((p, n, s) => new(p + n * .04f - s * .125f, p + n * .04f + s * .125f, .036f, .03f));
        var far = Time((p, n, s) => new(p + n * .2f - s * .125f, p + n * .2f + s * .125f, .036f, .03f));
        var buried = Time((p, n, s) => new(p - n * .02f - s * .125f, p - n * .02f + s * .125f, .036f, .03f));
        string Row(double[] c) => $"median {c[c.Length / 2]:F2}, p90 {c[c.Length * 9 / 10]:F2}, max {c[^1]:F1}";
        Console.WriteLine($"{name} costs, us, right arm and shins excluded: rebind {points.Size.Samples} samples and {points.Size.Guards} balls median {binds[200]:F0}, p90 {binds[360]:F0}; " +
            $"ball {Row(ball)}; 25 cm sweep 4 mm off the skin {Row(touching)}; 20 cm off {Row(far)}; axis 2 cm in {Row(buried)}");
    }
}
