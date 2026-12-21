using LinkIk;
using System.Numerics;

// Edge cases of the region split (A1 to A5) and truths that do not depend on the region split (B).
static class RoundThree
{
    static readonly Matrix4x4 Identity = Matrix4x4.Identity;

    static BodySnapshot Snap(BodyData body, Matrix4x4[] model) =>
        new(new BodyPose(1, body, model, Vector3.One, Identity));

    static bool Covers(Clearance hit, Clearance truth, float slack = 1e-5f) =>
        float.IsFinite(hit.Gap) && float.IsFinite(truth.Gap) &&
        MathF.Abs(hit.Gap - truth.Gap) <= hit.Error + truth.Error + slack;

    // A clear answer is false when the truth lies wholly below the allowed press-in.
    static bool FalseClear(Clearance hit, Clearance truth, float compression) =>
        hit.Quality == Quality.ProvenClear && truth.Gap + truth.Error < -compression;

    public static void Run(Action<string, bool, string> check)
    {
        var split = Human.Build();
        var whole = Human.Build(split: false);
        UnionNearCaps(check, split, whole);
        BoneScale(check);
        TaperedNearSkin(check, split);
        Bowtie(check);
        Waist(check);
        Turns(check);
        Analytic(check, split, whole);
    }

    // A6: the ear test sees the same corners in different orders. Near-collinear corners must
    // give exactly opposite turns for opposite orientations, which the naive formula does not.
    static void Turns(Action<string, bool, string> check)
    {
        static double Naive(RegionSplit.Corner a, RegionSplit.Corner b, RegionSplit.Corner c) =>
            (b.U - a.U) * (c.V - a.V) - (b.V - a.V) * (c.U - a.U);
        var random = new Random(6);
        int broken = 0, naive = 0;
        const int trials = 100000;
        for (int k = 0; k < trials; k++)
        {
            // Three points rounded onto a line in double precision. (On float coordinates the
            // naive formula happens to be exact, so the test needs full double mantissas.)
            double u0 = random.NextDouble(), v0 = random.NextDouble(), du = random.NextDouble() - .5, dv = random.NextDouble() - .5;
            RegionSplit.Corner At(int index, double t) => new(index, u0 + t * du, v0 + t * dv);
            RegionSplit.Corner a = At(random.Next(1000), random.NextDouble()), b = At(1000 + random.Next(1000), random.NextDouble()),
                c = At(2000 + random.Next(1000), random.NextDouble());
            double t = RegionSplit.Turn(a, b, c);
            if (RegionSplit.Turn(b, c, a) != t || RegionSplit.Turn(c, a, b) != t ||
                RegionSplit.Turn(b, a, c) != -t || RegionSplit.Turn(a, c, b) != -t || RegionSplit.Turn(c, b, a) != -t)
                broken++;
            double n = Naive(a, b, c);
            if (Math.Sign(Naive(b, c, a)) != Math.Sign(n) || Math.Sign(Naive(c, a, b)) != Math.Sign(n) ||
                Math.Sign(Naive(b, a, c)) != -Math.Sign(n) || Math.Sign(Naive(a, c, b)) != -Math.Sign(n))
                naive++;
        }
        check("A6 turn is exactly antisymmetric for near-collinear corners", broken == 0 && naive > 0,
            $"{broken} of {trials} inconsistent; the naive formula disagrees with itself in {naive}");
    }

    // A1 and B: with nothing excluded, a split body is the unsplit mesh, next to caps too.
    static void UnionNearCaps(Action<string, bool, string> check, BodyData split, BodyData whole)
    {
        Vector3[] caps = [new(.2f, 1.34f, 0), new(-.2f, 1.34f, 0), new(.09f, .775f, 0), new(-.09f, .775f, 0),
            new(0, 1.485f, 0)];
        const float compression = .003f;
        foreach (bool across in new[] { false, true })
        {
            var model = Human.Pose(across);
            var scene = Snap(split, model);
            var truth = new MeshReference(Snap(whole, model));
            IBodyClearance[] providers = [new RigidSurface(scene), new MeshReference(scene)];
            string pose = across ? "across" : "raised";

            var probe = Sweep.Ball(Human.Shoulder, .002f);
            var expected = truth.Query(probe, default, compression);
            foreach (var provider in providers)
            {
                var hit = provider.Query(probe, default, compression);
                check($"A1 {provider.GetType().Name} {pose}: the shoulder inside the body is not clear",
                    hit.Quality == Quality.ProvenInside && Covers(hit, expected), $"{hit} vs {expected}");
            }

            foreach (var provider in providers)
            {
                int falseClear = 0, uncovered = 0, unknown = 0, total = 0;
                string first = "";
                foreach (var centre in caps)
                    for (int i = 0; i < 216; i++)
                    {
                        var offset = new Vector3(i % 6, i / 6 % 6, i / 36) * .016f - new Vector3(.04f);
                        var ball = Sweep.Ball(centre + offset, .002f);
                        var hit = provider.Query(ball, default, compression);
                        var t = truth.Query(ball, default, compression);
                        total++;
                        if (hit.Quality == Quality.Unknown) unknown++;
                        bool bad = FalseClear(hit, t, compression);
                        if (bad) falseClear++;
                        if (!Covers(hit, t))
                        {
                            uncovered++;
                            if (first.Length == 0) first = $"{ball.A}: {hit} vs {t}";
                        }
                    }
                check($"B {provider.GetType().Name} {pose}: split with nothing excluded matches the unsplit mesh near caps",
                    falseClear == 0 && uncovered == 0,
                    $"{falseClear} false clear, {uncovered} uncovered, {unknown} unknown of {total}. {first}");
            }
        }
    }

    // A2: centres follow bone scale, so radii and error must as well.
    static void BoneScale(Action<string, bool, string> check)
    {
        var (sphere, fits) = Synthetic.Sphere();
        var body = sphere.Bodies[0].Body;
        foreach (var scale in new[] { new Vector3(1.5f), new Vector3(1.5f, 1, 1) })
        {
            var scene = new BodySnapshot(new BodyPose(1, body, [Matrix4x4.CreateScale(scale)], Vector3.One, Identity));
            var caps = new CapsuleBody(scene, fits);
            var refined = new RefinedClearance(caps, new RigidSurface(scene));
            var reference = new MeshReference(scene);
            foreach (var at in new[] { .12f * Vector3.UnitX, .12f * Vector3.UnitZ, .17f * Vector3.UnitX })
            {
                var ball = Sweep.Ball(at, .006f);
                var truth = reference.Query(ball);
                var cheap = caps.Query(ball);
                var both = refined.Query(ball);
                check($"A2 bone scale {scale} at {at}: capsules and composite cover the mesh",
                    !FalseClear(cheap, truth, 0) && Covers(cheap, truth) &&
                    both.Quality == truth.Quality && Covers(both, truth), $"{cheap}, {both} vs {truth}");
            }
        }
    }

    // A3 and D: a tapered forearm resting a few millimetres off the trunk is decided, not refused.
    static void TaperedNearSkin(Action<string, bool, string> check, BodyData split)
    {
        var raised = Human.Pose(false);
        var scene = Snap(split, raised);
        var fits = Human.Capsules();
        var plain = new RigidSurface(scene);
        var fast = new RigidSurface(scene, useGrid: true);
        (string Name, IBodyClearance Provider)[] providers = [("RigidSurface", plain), ("Rigid + grid", fast),
            ("RefinedClearance", new RefinedClearance(new CapsuleBody(scene, fits), fast))];
        var reference = new MeshReference(scene);
        const float y = 1.08f;
        float front = Human.Depth(y);
        foreach (float off in new[] { .001f, .002f, .003f, .004f })
        {
            var sweep = new Sweep(new(-.03f, y, front + .012f + off), new(.03f, y, front + .014f + off), .012f, .014f);
            var truth = reference.Query(sweep, Human.Mask);
            foreach (var (name, provider) in providers)
            {
                var hit = provider.Query(sweep, Human.Mask);
                check($"A3 {name} proves a 12 to 14 mm sweep {off * 1000:F0} mm off the skin clear",
                    truth.Quality == Quality.ProvenClear && hit.Quality == Quality.ProvenClear && Covers(hit, truth),
                    $"{hit} vs {truth}");
            }
        }
    }

    // A4: one branched cut vertex spoils only the pair of regions it joins.
    static void Bowtie(Action<string, bool, string> check)
    {
        const int rings = 21, columns = 32;
        var bone = new int[rings, columns];
        for (int i = 0; i < rings; i++)
            for (int j = 0; j < columns; j++)
                bone[i, j] = i < 6 ? 2 : i > 14 ? 1 : 0;
        // A cone, so that neighbouring rings do not project onto each other along the axis.
        Vector3 At(int i, int j) => Tube.Ring(.04f + .002f * i, -.1f + .01f * i, j, columns);
        var faces = Tube.Build(rings, columns, At, bone, 3).Faces(0).ToArray();

        // Search the vertices next to the 0-1 cut for a relabel that leaves one four-way vertex.
        int Index(int i, int j) => 1 + i * columns + j;
        int[] Labels()
        {
            var labels = new int[rings * columns + 2];
            labels[0] = bone[0, 0];
            labels[^1] = bone[rings - 1, 0];
            for (int i = 0; i < rings; i++)
                for (int j = 0; j < columns; j++) labels[Index(i, j)] = bone[i, j];
            return labels;
        }
        var window = Enumerable.Range(13, 4).SelectMany(i => Enumerable.Range(0, 6).Select(j => (i, j))).ToArray();
        (int, int)[]? found = null;
        for (int a = 0; a < window.Length && found == null; a++)
            for (int b = a; b < window.Length && found == null; b++)
            {
                var flip = a == b ? new[] { window[a] } : new[] { window[a], window[b] };
                foreach (var (i, j) in flip) bone[i, j] = 1 - bone[i, j];
                if (Tube.Branches(Labels(), faces).Count == 1) found = flip;
                else foreach (var (i, j) in flip) bone[i, j] = 1 - bone[i, j];
            }
        if (found == null)
        {
            check("A4 bowtie fixture", false, "no single-bowtie relabel found");
            return;
        }
        var body = Tube.Build(rings, columns, At, bone, 3);
        var scene = Snap(body, [Identity, Identity, Identity]);
        var deep = Sweep.Ball(new(0, -.02f, 0));
        var near = Sweep.Ball(new(.06f, -.05f, 0), .002f);
        Part top = new(1, 0, 1), bottom = new(1, 0, 2);
        foreach (var provider in new IBodyClearance[] { new RigidSurface(scene), new MeshReference(scene) })
        {
            string name = provider.GetType().Name;
            var whole = provider.Query(deep);
            var withoutBottom = provider.Query(deep, [bottom]);
            var outside = provider.Query(near, [bottom]);
            var withoutTop = provider.Query(deep, [top]);
            check($"A4 {name}: a bowtie on one cut leaves the other cut and the whole piece certain",
                whole.Quality == Quality.ProvenInside && withoutBottom.Quality == Quality.ProvenInside &&
                outside.Quality == Quality.ProvenClear && withoutTop.Quality == Quality.Unknown,
                $"flipped {string.Join(" ", found)}: {whole.Quality}, {withoutBottom.Quality}, {outside.Quality}, {withoutTop.Quality}");
        }
    }

    // A5: across a waist the flat cap leaves the skin. Excluding the upper region must
    // never make the lower region claim air outside the original solid.
    static void Waist(Action<string, bool, string> check)
    {
        const int rings = 41, columns = 48;
        const float amplitude = .03f;
        static float Radius(float y) => .04f + .06f * MathF.Min(1, y * y / (amplitude * amplitude));
        // The cut waves between 3 and 29 mm above the narrowest point, where the radius only grows,
        // so its projection along Y stays simple while the surface is a saddle.
        Vector3 At(int i, int j)
        {
            float y = -.12f + .006f * i + .016f + .013f * MathF.Sin(2 * j * MathF.Tau / columns);
            return Tube.Ring(Radius(y), y, j, columns);
        }
        var bone = new int[rings, columns];
        for (int i = 0; i < rings; i++)
            for (int j = 0; j < columns; j++) bone[i, j] = i <= 20 ? 0 : 1;
        var body = Tube.Build(rings, columns, At, bone, 2);
        var scene = Snap(body, [Identity, Identity]);
        var truth = new MeshReference(Snap(Tube.Build(rings, columns, At, new int[rings, columns], 2), [Identity, Identity]));
        Part[] upper = [new(1, 0, 1)];
        // Probe just off both sides of every cap triangle whose centre lies outside the skin.
        List<Vector3> probes = [];
        int excursions = 0;
        foreach (var t in body.Split(0).Pairs.Single().Cap)
        {
            Vector3 a = body.Positions[t.A], b = body.Positions[t.B], c = body.Positions[t.C];
            var centre = (a + b + c) / 3;
            if (!(truth.Query(Sweep.Ball(centre)).Gap > 1e-5f)) continue;
            excursions++;
            var normal = Vector3.Normalize(Vector3.Cross(b - a, c - a));
            foreach (float offset in new[] { -.0005f, -.0001f, .0001f, .0005f }) probes.Add(centre + offset * normal);
        }
        foreach (var provider in new IBodyClearance[] { new RigidSurface(scene), new MeshReference(scene) })
        {
            int samples = 0, claimed = 0;
            float worst = float.PositiveInfinity;
            string first = "";
            foreach (var at in probes)
            {
                var ball = Sweep.Ball(at);
                var t = truth.Query(ball);
                if (!(t.Gap > 1e-5f)) continue;
                samples++;
                var hit = provider.Query(ball, upper);
                // Outside the original solid the masked answer can only be farther.
                float margin = hit.Gap + hit.Error - (t.Gap - t.Error);
                if (hit.Quality == Quality.ProvenInside || !(margin >= -1e-6f))
                {
                    claimed++;
                    if (first.Length == 0) first = $"{ball.A}: {hit} vs {t}";
                }
                worst = MathF.Min(worst, margin);
            }
            var deep = provider.Query(Sweep.Ball(new(0, -.08f, 0)), upper);
            check($"A5 {provider.GetType().Name}: a cap across a waist claims no air outside the skin",
                excursions > 0 && claimed == 0 && deep.Quality == Quality.ProvenInside,
                $"{excursions} cap faces outside the skin, {claimed} of {samples} outside points claimed, worst {worst * 1000:F2} mm, deep {deep.Quality}. {first}");
        }
    }

    // B: truths without regions. Front and back of the trunk are known exactly, and far
    // from the excluded arm the masked answer is the unsplit mesh's answer.
    static void Analytic(Action<string, bool, string> check, BodyData split, BodyData whole)
    {
        Part[] armOnly = [new(1, 0, 0), new(1, 0, 2), new(1, 0, 3), new(1, 0, 4), new(1, 0, 5)];
        foreach (bool across in new[] { false, true })
        {
            var model = Human.Pose(across);
            var scene = Snap(split, model);
            var reference = new MeshReference(scene);
            var unsplit = new MeshReference(Snap(whole, model));
            IBodyClearance[] providers = [new RigidSurface(scene), new RigidSurface(scene, useGrid: true), reference];
            string pose = across ? "across" : "raised";
            foreach (var provider in providers)
            {
                string name = provider is RigidSurface r && provider != providers[0] ? "Rigid + grid" : provider.GetType().Name;
                int bad = 0, count = 0;
                string first = "";
                foreach (float y in new[] { 1.08f, 1.30f })
                    foreach (float side in new[] { 1f, -1f })
                        foreach (float d in new[] { -.03f, -.01f, -.004f, .004f, .01f, .03f })
                            foreach (float compression in new[] { 0f, .003f })
                            {
                                var ball = Sweep.Ball(new(0, y, side * (Human.Depth(y) + d)));
                                var hit = provider.Query(ball, Human.Mask, compression);
                                count++;
                                const float shape = .0003f;
                                bool ok = MathF.Abs(hit.Gap - d) <= hit.Error + shape &&
                                    (hit.Quality != Quality.ProvenClear || d + shape >= -compression) &&
                                    (hit.Quality != Quality.ProvenInside || d - shape < -compression);
                                if (!ok)
                                {
                                    bad++;
                                    if (first.Length == 0) first = $"y {y} side {side} d {d} c {compression}: {hit}";
                                }
                            }
                check($"B {name} {pose}: trunk front and back match the analytic depth with the arm excluded",
                    bad == 0, $"{bad} of {count} wrong. {first}");

                int far = 0, uncovered = 0;
                first = "";
                foreach (var ball in Human.Balls())
                {
                    var t = unsplit.Query(ball);
                    if (reference.Query(ball, armOnly).Gap <= MathF.Abs(t.Gap) + .005f) continue;
                    far++;
                    var hit = provider.Query(ball, Human.Mask);
                    if (!Covers(hit, t) || FalseClear(hit, t, 0))
                    {
                        uncovered++;
                        if (first.Length == 0) first = $"{ball.A}: {hit} vs {t}";
                    }
                }
                check($"B {name} {pose}: far from the excluded arm the answer is the unsplit mesh's",
                    uncovered == 0 && far > 60, $"{uncovered} of {far} uncovered. {first}");
            }
        }
    }
}
