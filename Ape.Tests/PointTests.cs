using Ape;
using System.Numerics;

// PointSurface on made-up bodies, against MeshReference. The recorded bodies are in RealPoints.
static class PointTests
{
    static readonly Matrix4x4 I = Matrix4x4.Identity;

    public static void Run(Action<string, bool, string> check)
    {
        Shapes(check);
        Contract(check);
        Anchors(check);
        Sheets(check);
        Placement(check);
        Nested(check);
        Dressed(check);
        HumanBody(check);
        Windings(check);
        Hems(check);
        Kept(check);
    }

    // Skin that goes on under cloth, in one piece with it: what is hidden is told from what is bare right up to the hem, and neither has a hole.
    static void Hems(Action<string, bool, string> check)
    {
        Vector3 size = new(.12f, .30f, .11f);
        var parts = Synthetic.Globes((default, size), (default, size + new Vector3(.006f)));
        var body = new BodyData(parts.Bones.ToArray(), parts.Positions.ToArray(), [.. parts.Positions.ToArray().Select((_, v) => parts.Weights(v).ToArray())],
            [new("skin"), new("shirt", PieceMode.Barrier, Layer.Clothing)],
            [parts.Faces(0).ToArray(), [.. parts.Faces(1).ToArray().Where(t => MathF.Abs(parts.Positions[t.A].Y + parts.Positions[t.B].Y + parts.Positions[t.C].Y) < .45f)]]).Joined();
        var exact = new RigidSurface(new BodySnapshot(new BodyPose(0, body, [.. body.Bones.ToArray().Select(b => b.Reference)], Vector3.One, I)));
        var layout = PointLayout.For(body, .01f);
        var samples = Enumerable.Range(0, layout.Samples.Count).Select(i =>
        {
            var at = Vector4.Zero;
            for (int k = layout.Samples.First[i]; k < layout.Samples.First[i + 1]; k++) at += layout.Samples.At[k];
            return (At: new Vector3(at.X, at.Y, at.Z) / at.W, Inner: layout.Depth[i] < 0);
        }).ToArray();
        var way = new Vector3[body.Positions.Length];
        foreach (var t in body.Faces(0))
        {
            var n = Vector3.Cross(body.Positions[t.B] - body.Positions[t.A], body.Positions[t.C] - body.Positions[t.A]);
            (way[t.A], way[t.B], way[t.C]) = (way[t.A] + n, way[t.B] + n, way[t.C] + n);
        }
        int bare = 0, hidden = 0, holes = 0;
        for (int v = 0; v < way.Length; v++)
        {
            if (!(way[v].LengthSquared() > 0)) continue;
            var over = Vector3.Normalize(way[v]) * .002f;
            float above = MathF.Abs(exact.WindingAt(0, 0, body.Positions[v] + over, default, true, out _)), below = MathF.Abs(exact.WindingAt(0, 0, body.Positions[v] - over, default, true, out _));
            if (below < .85f || above is > .65f and < .85f) continue; // (too close to call)
            bool inner = above > .75f;
            (bare, hidden) = inner ? (bare, hidden + 1) : (bare + 1, hidden);
            if (!samples.Any(s => s.Inner == inner && Vector3.DistanceSquared(s.At, body.Positions[v]) <= .01001f * .01001f)) holes++;
        }
        check("points: skin is sampled without a hole under cloth, beside its hem and bare", bare > 100 && hidden > 100 && holes == 0,
            $"{holes} of {bare} bare and {hidden} hidden spots without a sample, {samples.Count(s => s.Inner)} of {samples.Length} samples hidden");
    }

    static bool Same(PointLayout a, PointLayout b)
    {
        static bool Bits<T>(T[] x, T[] y) where T : unmanaged =>
            System.Runtime.InteropServices.MemoryMarshal.AsBytes(x.AsSpan()).SequenceEqual(System.Runtime.InteropServices.MemoryMarshal.AsBytes(y.AsSpan()));
        static bool Points(PointLayout.Rigged x, PointLayout.Rigged y) => Bits(x.First, y.First) && Bits(x.Bone, y.Bone) && Bits(x.At, y.At) && Bits(x.Way, y.Way);
        return a.Inner == b.Inner && Bits(a.Bones, b.Bones) && a.Patches.SequenceEqual(b.Patches) && Bits(a.Ball, b.Ball) && Bits(a.Depth, b.Depth) && Points(a.Samples, b.Samples) && Points(a.Guards, b.Guards);
    }

    // The same skin made into a body anew isn't built again; one that differs in anything is.
    static void Kept(Action<string, bool, string> check)
    {
        KeptLayouts.Clear();
        var from = Synthetic.Sphere().Snapshot.Bodies[0].Body;
        BodyData Made(Func<Bone[], Bone[]>? bones = null, Action<Vector3[]>? at = null, Action<Influence[][]>? weights = null, Func<Triangle[], Triangle[]>? faces = null, PieceMode? mode = null, int region = 0)
        {
            var (positions, all) = (from.Positions.ToArray(), Enumerable.Range(0, from.Positions.Length).Select(v => from.Weights(v).ToArray()).ToArray());
            at?.Invoke(positions);
            weights?.Invoke(all);
            var rig = from.Bones.ToArray();
            rig = bones?.Invoke(rig) ?? rig;
            var skin = from.Faces(0).ToArray();
            return new(rig, positions, all, [from.Pieces[0] with { Mode = mode ?? from.Pieces[0].Mode }], [faces?.Invoke(skin) ?? skin], [.. Enumerable.Repeat(region, rig.Length)]);
        }
        var original = Made();
        var first = PointLayout.For(original, .01f);
        var copies = Enumerable.Range(0, 8).Select(_ => Made()).ToArray();
        var redraws = copies.AsParallel().Select(b => PointLayout.For(b, .01f)).ToArray();
        check("points: redraws share samples and guards but keep their own identity",
            redraws.Append(first).Distinct().Count() == copies.Length + 1 && redraws.All(l => l.Samples == first.Samples && l.Guards == first.Guards), "");
        Bone[] More(Bone[] b) => [.. b, new("more", 0, I)];
        var others = new (string Name, BodyData Body)[] {
            ("a vertex", Made(at: p => p[3] *= 1.0001f)), ("a bone's rest", Made(bones: b => [.. b[..^1], b[^1] with { Reference = b[^1].Reference * Matrix4x4.CreateTranslation(0, .001f, 0) }])),
            ("another bone", Made(bones: More)), ("a face less", Made(faces: f => f[1..])), ("the mode", Made(mode: PieceMode.Barrier)), ("the region", Made(region: 1)) };
        var same = others.Where(o => PointLayout.For(o.Body, .01f).Samples == first.Samples).Select(o => o.Name).ToArray();
        check("points: changes to geometry, rig, regions or spacing require a new layout", same.Length == 0 && PointLayout.For(Made(), .02f).Samples != first.Samples, string.Join(", ", same));
        BodyData Weighted(float share) => Made(bones: More, weights: w => w[5] = [new(0, share), new(from.Bones.Length, 1 - share)]);
        check("points: weights alone invalidate the layout", PointLayout.For(Weighted(.5f), .01f).Samples != PointLayout.For(Weighted(.75f), .01f).Samples, "");
        for (int i = 0; i < KeptLayouts.Most; i++) PointLayout.For(Made(at: p => p[0] *= 1 + .001f * (i + 1)), .02f);
        var anew = PointLayout.For(Made(), .01f);
        check("points: eviction preserves live bodies and rebuilding gives identical samples", PointLayout.For(original, .01f) == first && anew.Samples != first.Samples && Same(anew, first), "");
    }

    // The estimate a layout is built with, against the exact winding number: closed, and with a hole cut into it.
    static void Windings(Action<string, bool, string> check)
    {
        var human = Human.Build();
        var sphere = Synthetic.Sphere().Snapshot.Bodies[0].Body;
        var open = new BodyData(sphere.Bones.ToArray(), sphere.Positions.ToArray(),
            Enumerable.Range(0, sphere.Positions.Length).Select(v => sphere.Weights(v).ToArray()).ToArray(), sphere.Pieces.ToArray(),
            [sphere.Faces(0).ToArray().Where(t => (sphere.Positions[t.A] + sphere.Positions[t.B] + sphere.Positions[t.C]).Y < .2f).ToArray()]);
        foreach (var (name, body) in new[] { ("human", human), ("sphere with a hole", open) })
        {
            var exact = new RigidSurface(new BodySnapshot(new BodyPose(0, body, body.Bones.ToArray().Select(b => b.Reference).ToArray(), Vector3.One, I)));
            using var estimate = new RestWinding(body, 0);
            var low = body.Positions.ToArray().Aggregate(Vector3.Min);
            var high = body.Positions.ToArray().Aggregate(Vector3.Max);
            var random = new Random(3);
            var neighbours = new Random(4);
            float worst = 0, apart = 0;
            int part = 0;
            Span<Vector3> beside = new Vector3[11], same = new Vector3[11];
            Span<float> sizes = new float[11];
            for (int i = 0; i < 4000; i++)
            {
                var p = low + (high - low) * (new Vector3(random.NextSingle(), random.NextSingle(), random.NextSingle()) * 1.2f - new Vector3(.1f));
                float w = MathF.Abs(exact.WindingAt(0, 0, p, default, true, out float bound));
                if (bound > .01f) continue;
                if (w is > .1f and < .9f) part++;
                float scalar = estimate.At(p);
                worst = MathF.Max(worst, MathF.Abs(scalar - w));
                // Many in one walk: this one with others round it, and only this one.
                foreach (ref var other in beside) other = p + new Vector3(neighbours.NextSingle(), neighbours.NextSingle(), neighbours.NextSingle()) * .02f;
                beside[i % beside.Length] = p;
                estimate.At(beside, 1, sizes);
                worst = MathF.Max(worst, MathF.Abs(sizes[i % beside.Length] - w));
                same.Fill(p);
                estimate.At(same, 1, sizes);
                foreach (float size in sizes) apart = MathF.Max(apart, MathF.Abs(size - scalar));
            }
            check($"points: ...and the same for many points at once as for one, {name}", apart < 1e-3f, $"{apart:E1} apart at most");
            check($"points: the quick winding number is near the exact one, {name}", worst < RestWinding.Slack && (name == "human" || part > 100),
                $"off by {worst:F3} at most, {part} points part way");
        }
    }

    static void Shapes(Action<string, bool, string> check)
    {
        foreach (var (name, scene) in new (string, BodySnapshot)[] {
            ("sphere", Synthetic.Sphere().Snapshot), ("pill", Synthetic.Pill().Snapshot), ("bent tube", Synthetic.Bent().Snapshot),
            ("pair", Synthetic.Pair().Snapshot), ("sphere and barrier", Synthetic.Sheet(PieceMode.Barrier).Snapshot) })
        {
            var points = new PointSurface(scene);
            var mesh = new MeshReference(scene);
            Compare(check, name, points, mesh, Probes(scene.Bodies[0], 7, 1500, 300), []);
        }

        // A scaled bone pulls the samples apart like a scaled root does.
        var human = Human.Build();
        var grown = Human.Pose(false);
        for (int i = 0; i < grown.Length; i++) grown[i] = Matrix4x4.CreateScale(1.5f, new(0, 1, 0)) * grown[i];
        var large = new BodySnapshot(new BodyPose(1, human, grown, Vector3.One, I));
        var enlarged = new PointSurface(large);
        enlarged.Rebind(Human.Mask);
        Compare(check, "human with bones scaled 1.5, arm excluded", enlarged, new MeshReference(large),
            Probes(large.Bodies[0], 5, 600, 60, Human.Mask[0].Region), Human.Mask, 1.5f);

        // Which way round a skin is wound makes no difference.
        var body = Synthetic.Sphere().Snapshot.Bodies[0].Body;
        var turned = new BodyData(body.Bones.ToArray(), body.Positions.ToArray(),
            Enumerable.Range(0, body.Positions.Length).Select(v => body.Weights(v).ToArray()).ToArray(), body.Pieces.ToArray(),
            [body.Faces(0).ToArray().Select(t => new Triangle(t.A, t.C, t.B)).ToArray()]);
        var inside = Sweep.Ball(new(.07f, 0, 0));
        var outside = Sweep.Ball(new(.13f, 0, 0));
        var (a, b) = (new PointSurface(Snap(body)), new PointSurface(Snap(turned)));
        check("points: a skin wound inside out answers the same", b.Query(inside).Quality == Quality.ProvenInside &&
            b.Query(outside).Quality == Quality.ProvenClear && Near(a.Query(inside).Gap, b.Query(inside).Gap, .001f) &&
            Near(a.Query(outside).Gap, b.Query(outside).Gap, .001f), $"{a.Query(inside).Gap} / {b.Query(inside).Gap}, {a.Query(outside).Gap} / {b.Query(outside).Gap}");
    }

    static void Contract(Action<string, bool, string> check)
    {
        var body = Synthetic.Sphere().Snapshot.Bodies[0].Body;
        var frame = new ClearanceFrame(Snap(body));
        var points = new PointSurface(frame.Snapshot);
        var near = new Sweep(new(.15f, -.1f, 0), new(.15f, .1f, 0), .03f, .02f);
        var answer = points.Query(near);
        var far = points.Query(Sweep.Ball(new(0, 3, 0), .02f));
        check("points: a gap past the range is the range, clear and of no part", far == new Clearance(points.Range, answer.Error, default, Quality.ProvenClear) &&
            answer.Part == new Part(1, 0), $"{far} / {answer}");

        var deep = new Sweep(new(0, -.02f, 0), new(0, .02f, 0), .02f, .02f);
        float depth = points.Query(deep, compression: 1).Gap;
        check("points: a metre of compression measures a depth", points.Query(deep).Quality == Quality.ProvenInside &&
            depth < -.06f && points.Query(deep, compression: 1).Quality == Quality.ProvenClear, $"{depth}");
        var touch = Sweep.Ball(new(.115f, 0, 0), .02f);
        check("points: compression allows a press-in", points.Query(touch).Quality == Quality.ProvenInside &&
            points.Query(touch, compression: .01f).Quality == Quality.ProvenClear, $"{points.Query(touch)}");

        check("points: invalid questions are unavailable",
            points.Query(new Sweep(new(float.NaN, 0, 0), default, 0, 0)).Quality == Quality.Unavailable &&
            points.Query(near, compression: -1).Quality == Quality.Unavailable &&
            points.Query(near, [new(1, 0)]).Quality == Quality.Unavailable, "");
        frame.Bind([new(1, [I], Vector3.One, Matrix4x4.CreateTranslation(1, 0, 0))]);
        bool stale = points.Query(near).Quality == Quality.Unavailable;
        points.Rebind();
        bool moved = points.Query(near) is { Quality: Quality.ProvenClear } gone && gone.Gap == points.Range;
        frame.Bind([]);
        points.Rebind();
        check("points: a stale or missing frame is unavailable, a rebind follows the body", stale && moved &&
            points.Query(near).Quality == Quality.Unavailable, "");

        // A face turned against its neighbours makes the skin unreliable as a solid.
        var broken = new BodyData([new("bone", -1, I)], [default, Vector3.UnitX * .1f, Vector3.UnitY * .1f, Vector3.UnitZ * .1f],
            Enumerable.Range(0, 4).Select(_ => new Influence[] { new(0, 1) }).ToArray(), [new("flipped"), new("sound")],
            [[new(0, 1, 2), new(0, 1, 3), new(1, 2, 3), new(2, 0, 3)], [new(0, 2, 1), new(0, 1, 3), new(1, 2, 3), new(2, 0, 3)]]);
        var mixed = new PointSurface(Snap(broken));
        var off = Sweep.Ball(new(-.03f, .02f, .02f), .01f);
        check("points: an unreliable piece in play proves nothing", !broken.Reliable(0) && broken.Reliable(1) &&
            mixed.Query(off).Quality == Quality.Unknown && mixed.Query(off, [new(1, 0)]).Quality == Quality.ProvenClear, $"{mixed.Query(off, [new(1, 0)])}");
    }

    static void Anchors(Action<string, bool, string> check)
    {
        var body = Synthetic.Sphere().Snapshot.Bodies[0].Body;
        var frame = new ClearanceFrame(Snap(body));
        var fine = new PointSurface(frame.Snapshot, .005f);
        var coarse = new PointSurface(frame.Snapshot, .02f);
        var other = new PointSurface(Snap(body), .005f);
        var up = Vector3.UnitY;
        var at = .1f * up;
        var anchor = fine.Anchor(at, up);
        var sparse = coarse.Anchor(at, up);
        check("points: anchors transfer between surfaces with the same layout",
            other.Where(anchor) is { } spot && Vector3.Distance(spot.At, at) < 1e-5f && coarse.Where(sparse) != null, "");
        check("points: a different spacing rejects out-of-range and in-range sample numbers",
            coarse.Where(anchor) == null && fine.Where(sparse) == null, "");

        var first = frame.Snapshot.Bodies[0];
        var second = new BodyPose(2, body, [I], Vector3.One, Matrix4x4.CreateTranslation(1, 0, 0));
        var both = new PointSurface(new BodySnapshot(first, second));
        var reversed = new PointSurface(new BodySnapshot(second, first));
        var pair = both.Anchor(at, up);
        check("points: actors sharing one layout cannot trade anchors", both.Where(pair) != null && reversed.Where(pair) == null, "");
        var redrawn = new PointSurface(Snap(Synthetic.Sphere().Snapshot.Bodies[0].Body), .005f);
        check("points: a replacement body with the same sample count rejects the old anchor",
            redrawn.Size == fine.Size && redrawn.Where(anchor) == null, "");

        frame.Bind([new(1, [I], Vector3.One, Matrix4x4.CreateTranslation(1, 0, 0))]);
        var shifted = at + Vector3.UnitX;
        check("points: before rebind only existing anchors can follow the new pose",
            fine.Anchor(at, up).Count == 0 && fine.Where(anchor) is { } prior && Vector3.Distance(prior.At, shifted) < 1e-5f, "");
        fine.Rebind();
        check("points: old anchors follow the new pose while fresh ones need nearby skin",
            fine.Where(anchor) is { } moved && Vector3.Distance(moved.At, shifted) < 1e-5f &&
            fine.Anchor(at, up).Count == 0 && fine.Anchor(shifted, up).Count > 0, "");
        frame.Bind([]);
        fine.Rebind();
        check("points: an incomplete frame cannot create or locate anchors",
            fine.Anchor(shifted, up).Count == 0 && fine.Where(anchor) == null, "");
    }

    static void Sheets(Action<string, bool, string> check)
    {
        // The barrier stands at x = .12, 2 cm off a sphere of 10 cm.
        var barrier = new PointSurface(Synthetic.Sheet(PieceMode.Barrier).Snapshot);
        var behind = Sweep.Ball(new(.135f, 0, 0), .01f);
        var through = new Sweep(new(.16f, 0, 0), new(.16f, .04f, 0), .05f, .05f);
        var hit = barrier.Query(through);
        check("points: a barrier blocks from either side and has no inside", barrier.Query(behind) is { Quality: Quality.ProvenClear } free &&
            Near(free.Gap, .005f, .0005f) && hit.Quality == Quality.ProvenInside && hit.Part == new Part(1, 1), $"{barrier.Query(behind)} / {hit}");
        var ignored = new PointSurface(Synthetic.Sheet(PieceMode.Ignore).Snapshot);
        check("points: an ignored sheet is not there", ignored.Query(Sweep.Ball(new(.125f, 0, 0), .01f)).Quality == Quality.ProvenClear, "");
    }

    // Buckets are hashed from cells, so a body may stand anywhere, turned, in any size.
    static void Placement(Action<string, bool, string> check)
    {
        var body = Human.Build();
        var pose = Human.Pose(true);
        var here = new PointSurface(new BodySnapshot(new BodyPose(1, body, pose, Vector3.One, I)));
        var root = Matrix4x4.CreateRotationY(2) * Matrix4x4.CreateTranslation(-40, 3, 25);
        var there = new PointSurface(new BodySnapshot(new BodyPose(1, body, pose, Vector3.One, root)));
        float worst = 0;
        foreach (var s in Human.Balls().Concat(Human.Sweeps()))
        {
            var moved = new Sweep(Vector3.Transform(s.A, root), Vector3.Transform(s.B, root), s.RadiusA, s.RadiusB);
            worst = MathF.Max(worst, MathF.Abs(here.Query(s, compression: 1).Gap - there.Query(moved, compression: 1).Gap));
        }
        check("points: a turned, moved body gives the same gaps", worst < 5e-4f, $"{worst * 1000:F3} mm");
    }

    // Solids inside solids, too many regions, and layers close together.
    static void Nested(Action<string, bool, string> check)
    {
        (Vector3, Vector3) trunk = (default, new(.12f, .30f, .11f)), buried = (default, new(.03f)), organ = (new(0, .1f, 0), new(.06f));
        var limb = new Sweep(new(0, -.11f, 0), new(0, .11f, 0), .022f, .041f);
        BodyPose Pose(int actor, BodyData body, Vector3 moved = default) => new(actor, body,
            [.. Enumerable.Range(0, body.Bones.Length).Select(b => b == 0 ? I : Matrix4x4.CreateTranslation(moved))], Vector3.One, I);
        var alone = new PointSurface(new BodySnapshot(Pose(1, Synthetic.Globes(trunk)))).Query(limb);
        var inOne = new PointSurface(new BodySnapshot(Pose(1, Synthetic.Globes(trunk, buried)))).Query(limb);
        var inTwo = new PointSurface(new BodySnapshot(Pose(1, Synthetic.Globes(trunk)),
            new BodyPose(2, Synthetic.Globes(trunk, buried), [I, I], Vector3.One, Matrix4x4.CreateTranslation(2, 0, 0)))).Query(limb);
        check("points: a solid buried in another leaves the guard standing, its own actor's and any other's",
            alone.Quality == Quality.ProvenInside && inOne.Quality == Quality.ProvenInside && inTwo.Quality == Quality.ProvenInside, $"{alone.Gap} / {inOne.Gap} / {inTwo.Gap}");

        // The organ is hidden by the trunk at rest. Without the trunk, or moved out of it, it is in the way.
        var both = Synthetic.Globes(trunk, organ);
        var through = new Sweep(new(-.12f, .1f, 0), new(.12f, .1f, 0), .022f, .041f);
        var within = new Sweep(new(-.01f, .1f, 0), new(.01f, .1f, 0), .022f, .022f);
        var beside = new Sweep(new(-.12f, -.02f, 0), new(.12f, -.02f, 0), .022f, .022f);
        Part[] noTrunk = [new(1, 0)];
        var out30 = new Vector3(.3f, 0, 0);
        Sweep Moved(Sweep s) => new(s.A + out30, s.B + out30, s.RadiusA, s.RadiusB);
        bool ok = true;
        string detail = "";
        foreach (var (scene, mask, shift) in new[] { (Pose(1, both), noTrunk, false), (Pose(1, both, out30), [], true) })
        {
            var snap = new BodySnapshot(scene);
            var points = new PointSurface(snap);
            points.Rebind(mask);
            var mesh = new MeshReference(snap);
            foreach (var s in new[] { through, within, beside })
            {
                var probe = shift ? Moved(s) : s;
                var (got, truth) = (points.Query(probe, mask), mesh.Query(probe, mask));
                ok &= got.Quality == truth.Quality && truth.Quality == (s == beside ? Quality.ProvenClear : Quality.ProvenInside);
                detail += $"{got.Quality}/{truth.Quality} ";
            }
        }
        check("points: skin hidden at rest is there once the solid over it is excluded or left", ok, detail);

        var bones = new int[70, 24];
        for (int i = 0; i < 70; i++)
            for (int j = 0; j < 24; j++) bones[i, j] = i;
        var banded = Tube.Build(70, 24, (i, j) => Tube.Ring(.12f, i * .008f - .28f, j, 24), bones, 70);
        var many = new PointSurface(new BodySnapshot(new BodyPose(1, banded, [.. Enumerable.Repeat(I, 70)], Vector3.One, I)));
        check("points: a piece of more than 64 regions is unknown", banded.Reliable(0) && many.Query(limb).Quality == Quality.Unknown, $"{many.Query(limb)}");

        // Two layers of one garment 3 mm apart, facing the same way, the inner one listed first.
        var sheet = new List<Vector3>();
        var faces = new List<Triangle>();
        foreach (float x in new[] { 0, .003f })
            for (int i = 0; i <= 20; i++)
                for (int j = 0; j <= 20; j++)
                {
                    int a = sheet.Count;
                    sheet.Add(new(x, i * .008f - .08f, j * .008f - .08f));
                    if (i < 20 && j < 20) faces.AddRange([new(a, a + 21, a + 1), new(a + 21, a + 22, a + 1)]);
                }
        var layered = new PointSurface(Snap(new BodyData([new("bone", -1, I)], sheet.ToArray(),
            [.. sheet.Select(_ => new Influence[] { new(0, 1) })], [new("cloth", PieceMode.Barrier)], [faces.ToArray()])));
        float most = 0;
        for (int i = 0; i < 400; i++)
            most = MathF.Max(most, layered.Query(Sweep.Ball(new(.033f, i % 20 * .003f - .03f, i / 20 * .003f - .03f))).Gap - .03f);
        check("points: the outer of two close layers keeps its own samples", most <= .0005f, $"{most * 1000:F2} mm too clear");
    }

    // An outfit has no skin under it: the trunk's middle is cloth alone, one sheet 6 mm further out, with hair behind it.
    static void Dressed(Action<string, bool, string> check)
    {
        Vector3 size = new(.12f, .30f, .11f), over = size + new Vector3(.006f);
        var parts = Synthetic.Globes((default, size), (default, over), (new(0, .1f, -.25f), new(.05f)));
        float Height(Triangle t) => MathF.Abs(parts.Positions[t.A].Y + parts.Positions[t.B].Y + parts.Positions[t.C].Y) / 3;
        BodyData Dress(PieceMode hair, bool badSeam) => new(parts.Bones.ToArray(), parts.Positions.ToArray(),
            [.. parts.Positions.ToArray().Select((_, v) => parts.Weights(v).ToArray())],
            [new("skin"), new("shirt", PieceMode.Barrier, Layer.Clothing), new("hair", hair, Layer.Clothing)],
            [[.. parts.Faces(0).ToArray().Where(t => Height(t) > .2f)],
             [.. parts.Faces(1).ToArray().Where(t => Height(t) < .23f).Select((t, i) => badSeam && i == 40 ? new Triangle(t.A, t.C, t.B) : t)],
             parts.Faces(2).ToArray()]);
        BodySnapshot At(BodyData body) => new(new BodyPose(1, body, [I, I, I], Vector3.One, I));
        var apart = Dress(PieceMode.Ignore, false);
        var body = apart.Joined();
        var sunk = new Sweep(new(0, -.05f, 0), new(0, .05f, 0), .022f, .041f);
        var clear = new Sweep(new(.166f, -.08f, 0), new(.166f, .08f, 0), .03f, .03f);
        check("joined: a limb in the hollow under cloth reads clear while skin and cloth are apart",
            new PointSurface(At(apart)).Query(sunk).Quality == Quality.ProvenClear, "");
        var scene = At(body);
        foreach (IBodyClearance p in new IBodyClearance[] { new PointSurface(scene), new RigidSurface(scene), new MeshReference(scene) })
        {
            var (inside, off, hair) = (p.Query(sunk), p.Query(clear), p.Query(Sweep.Ball(new(0, .1f, -.25f), .03f)));
            check($"joined: {p.GetType().Name} takes skin and cloth as one solid and measures from the cloth",
                body.Pieces.Length == 1 && body.Reliable(0) && inside.Quality == Quality.ProvenInside &&
                off.Quality == Quality.ProvenClear && MathF.Abs(off.Gap - .01f) <= .0025f && hair.Quality == Quality.ProvenClear,
                $"{inside} / {off} / {hair}");
        }
        var worn = new PointSurface(At(Dress(PieceMode.Barrier, false).Joined()));
        check("joined: what isn't ignored takes part", worn.Query(Sweep.Ball(new(0, .1f, -.25f), .03f)).Quality == Quality.ProvenInside, "");
        var bad = Dress(PieceMode.Ignore, true).Joined();
        check("joined: one face wound the wrong way doesn't make the body unknown", bad.Reliable(0) &&
            new PointSurface(At(bad)).Query(sunk).Quality == Quality.ProvenInside, "");
    }

    static void HumanBody(Action<string, bool, string> check)
    {
        var body = Human.Build();
        foreach (bool across in new[] { false, true })
        {
            var frame = new ClearanceFrame(new BodySnapshot(new BodyPose(1, body, Human.Pose(across), Vector3.One, I)));
            var points = new PointSurface(frame.Snapshot);
            points.Rebind(Human.Mask);
            Compare(check, $"human, arm {(across ? "across" : "raised")} and excluded", points, new MeshReference(frame.Snapshot),
                Probes(frame.Snapshot.Bodies[0], 11, 600, 120, Human.Mask[0].Region), Human.Mask);
            if (across) continue;

            check("points: a region skipped at the rebind cannot be asked for",
                points.Query(Sweep.Ball(new(0, 1, .3f))).Quality == Quality.Unavailable &&
                points.Query(Sweep.Ball(new(0, 1, .3f)), [.. Human.Mask, new(1, 0, 2)]).Quality == Quality.ProvenClear, "");
            Part[] unknown = [.. Human.Mask, new(9, 4, 4)];
            points.Rebind(unknown);
            check("points: a mask may name parts that do not exist",
                points.Query(Sweep.Ball(new(0, 1, .3f)), Human.Mask).Quality == Quality.ProvenClear, "");

            // Raised and across in turn, with the masks changing, after one round to grow into.
            PoseInput[] poses = [new(1, Human.Pose(true), Vector3.One, I)], back = [new(1, Human.Pose(false), Vector3.One, I)];
            var probes = Human.Balls().Concat(Human.Sweeps()).ToArray();
            long bytes = 0;
            for (int round = 0; round < 3; round++)
            {
                if (round == 1) bytes = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < 4; i++)
                {
                    frame.Bind(i % 2 == 0 ? poses : back);
                    points.Rebind(i < 2 ? Human.Mask : default);
                    foreach (var s in probes) points.Query(s, Human.Mask);
                }
            }
            bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
            check("points: rebinds and queries allocate nothing", bytes == 0, $"{bytes} B");
        }
    }

    // Points from 6 cm in to 5 cm out of the skin, and limbs from sunken to clear.
    static (Sweep[] Balls, Sweep[] Limbs) Probes(BodyPose pose, int seed, int balls, int limbs, int without = -1)
    {
        var random = new Random(seed);
        var faces = pose.Body.Split(0).Regions.Where(r => r.Id != without).SelectMany(r => r.Faces).ToArray();
        (Vector3 At, Vector3 Way) Spot()
        {
            var t = faces[random.Next(faces.Length)];
            Vector3 a = pose.Blend(t.A), b = pose.Blend(t.B), c = pose.Blend(t.C);
            return ((a + b + c) / 3, Vector3.Normalize(Vector3.Cross(b - a, c - a)));
        }
        return ([.. Enumerable.Range(0, balls).Select(_ =>
            {
                var (at, way) = Spot();
                return Sweep.Ball(at + way * (random.NextSingle() * .11f - .06f));
            })],
            [.. Enumerable.Range(0, limbs).Select(i =>
            {
                var (at, way) = Spot();
                var side = Vector3.Normalize(Vector3.Cross(way, MathF.Abs(way.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ));
                side = Vector3.Transform(side, Quaternion.CreateFromAxisAngle(way, random.NextSingle() * MathF.Tau));
                float share = random.NextSingle(), length = i % 3 == 0 ? .08f : .25f;
                var middle = at + way * (random.NextSingle() * .14f - .05f);
                return new Sweep(middle - side * length * share, middle + side * length * (1 - share), .022f, .041f);
            })]);
    }

    // Points: right side when deeper than half the samples' spacing, within the allowance off the skin. Limbs: never clear when
    // really in by a millimetre, never inside when really clear, few undecided.
    static void Compare(Action<string, bool, string> check, string name, PointSurface points, MeshReference mesh,
        (Sweep[] Balls, Sweep[] Limbs) probes, Part[] exclude, float scale = 1)
    {
        int sided = 0, wrong = 0, falseClear = 0, falseInside = 0, undecided = 0, decided = 0;
        float over = 0, under = 0, worst = 0, deepest = 0;
        Clearance[] Ask(IBodyClearance body, Sweep[] all, float compression = 0)
        {
            var answers = new Clearance[all.Length];
            Parallel.For(0, all.Length, i => answers[i] = body.Query(all[i], exclude, compression));
            return answers;
        }
        foreach (var (truth, got) in Ask(mesh, probes.Balls).Zip(Ask(points, probes.Balls, 1)))
        {
            if (truth.Quality == Quality.Unknown) continue;
            if (MathF.Abs(truth.Gap) > .005f * scale)
            {
                sided++;
                if (truth.Gap > 0 != got.Gap > 0)
                {
                    wrong++;
                    deepest = MathF.Max(deepest, MathF.Abs(truth.Gap));
                }
            }
            if (truth.Gap < 0 || truth.Gap >= points.Range) continue;
            over = MathF.Max(over, got.Gap - truth.Gap);
            under = MathF.Max(under, truth.Gap - got.Gap);
        }
        foreach (var (truth, got) in Ask(mesh, probes.Limbs).Zip(Ask(points, probes.Limbs)))
        {
            if (truth.Quality == Quality.Unknown) continue;
            decided++;
            if (got.Quality == Quality.Unknown) undecided++;
            if (got.Quality == Quality.ProvenClear && truth.Gap < -.001f) falseClear++;
            if (got.Quality == Quality.ProvenInside && truth.Gap > .001f) falseInside++;
            if (got.Quality == Quality.ProvenClear && truth.Gap < points.Range) worst = MathF.Max(worst, got.Gap - truth.Gap);
        }
        // Too near only costs room; too clear must stay within the allowance.
        check($"points: {name} against the reference", wrong == 0 && over <= .002f && under <= .006f * scale && worst <= .002f && falseClear == 0 &&
            falseInside == 0 && undecided <= .1f * decided && sided > 0 && decided > 0,
            $"{wrong} of {sided} points on the wrong side (by {deepest * 1000:F1} mm at most), off the skin at most {over * 1000:F2} mm too clear and {under * 1000:F2} too near; " +
            $"{decided} limbs: {falseClear} false clear, {falseInside} false inside, {undecided} undecided, at most {worst * 1000:F2} mm too clear");
    }
    static BodySnapshot Snap(BodyData body) => new(new BodyPose(1, body, [I], Vector3.One, I));
    static bool Near(float a, float b, float tolerance = 1e-5f) => MathF.Abs(a - b) <= tolerance;
}
