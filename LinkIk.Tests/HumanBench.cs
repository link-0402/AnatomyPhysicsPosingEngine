using LinkIk;
using System.Diagnostics;
using System.Numerics;

static class HumanBench {
    public static void Run(Action<string, bool, string> check) {
        long start = Stopwatch.GetTimestamp();
        var body = Human.Build();
        double bodyMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        var raised = Human.Pose(false);
        var across = Human.Pose(true);
        var frame = new ClearanceFrame(new BodySnapshot(new BodyPose(1, body, raised, Vector3.One, Matrix4x4.Identity)));
        var snapshot = frame.Snapshot;
        PoseInput[] inputs = [new(1, raised, Vector3.One, Matrix4x4.Identity)];
        var fits = Human.Capsules();
        var balls = Human.Balls();
        var sweeps = Human.Sweeps();
        var probes = balls.Concat(sweeps).ToArray();
        start = Stopwatch.GetTimestamp();
        var cheap = new CapsuleBody(snapshot, fits);
        double capMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        start = Stopwatch.GetTimestamp();
        var rigid = new RigidSurface(snapshot);
        double treeMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        start = Stopwatch.GetTimestamp();
        var fast = new RigidSurface(snapshot, useGrid: true);
        double gridMs = treeMs + Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        var both = new RefinedClearance(cheap, fast);
        start = Stopwatch.GetTimestamp();
        var reference = new MeshReference(snapshot);
        double meshMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;

        var truth = probes.Select(p => reference.Query(p, Human.Mask)).ToArray();
        check("reference covers the realistic probes", truth.All(t => float.IsFinite(t.Gap)), "");
        var other = new MeshReference(new BodySnapshot(new BodyPose(1, body, across, Vector3.One, Matrix4x4.Identity)));
        var shoulder = Sweep.Ball(Human.Shoulder + .012f * Vector3.UnitX);
        float expected = other.Query(shoulder, Human.Mask).Gap;
        inputs[0] = inputs[0] with { Model = across };
        frame.Bind(inputs);
        check("stale live and offline views are unavailable", new IBodyClearance[] { cheap, rigid, both, reference }
            .All(p => p.Query(shoulder).Quality == Quality.Unavailable), "");
        rigid.Rebind(Human.Mask);
        check("region skipped at rebind cannot be requested", rigid.Query(shoulder).Quality == Quality.Unavailable, "");
        check("rebound cap matches independent pose", Math.Abs(rigid.Query(shoulder, Human.Mask).Gap - expected) < .00001f, "");
        fast.Rebind();
        bool covered = true;
        foreach (var ball in balls)
            covered &= Covers(fast.Query(ball), other.Query(ball));
        // Check the moving arm itself as well as the surrounding body.
        for (int i = 0; i < 32; i++) {
            float t = .02f * i;
            var p = Vector3.Transform(Human.Shoulder + new Vector3(t, .044f, 0), across[t < .32f ? 8 : 11]);
            var ball = Sweep.Ball(p, .005f);
            covered &= Covers(fast.Query(ball), other.Query(ball));
        }
        check("rebound grid covers the skinned mesh across the torso", covered, "128 balls");
        frame.Bind([]);
        rigid.Rebind();
        check("missing frame fails closed", rigid.Query(shoulder).Quality == Quality.Unavailable, "");
        inputs[0] = inputs[0] with { Model = raised };
        frame.Bind(inputs);
        rigid.Rebind();
        cheap.Rebind();
        reference = new MeshReference(snapshot);

        // A stress case for the refit. Even a small differential movement on every
        // weighted bone can force many more leaves to change than one large arm turn.
        var moving = Human.Pose(false);
        for (int i = 0; i < 40; i++)
            moving[i] *= Matrix4x4.CreateRotationX(.002f * MathF.Sin(i));
        Console.WriteLine($"Human {body.Faces(0).Length} triangles, {body.Bones.Length} bones, {balls.Length} balls + {sweeps.Length} sweeps. Body build {bodyMs:F1} ms");
        Console.WriteLine("Provider          p95/max mm    unknown    ball med/max us   sweep med/max us  bind masked/full/stress us  build ms");
        bool valid = true;
        Measure(cheap, capMs);
        Measure(rigid, treeMs);
        Measure(fast, gridMs);
        Measure(both, capMs + gridMs);
        Measure(reference, meshMs);
        check("human intervals, accuracy and zero live allocations", valid, "");

        void Measure(IBodyClearance provider, double build) {
            if (provider != reference) {
                rigid.Rebind(Human.Mask);
                fast.Rebind(Human.Mask);
            }
            var errors = new List<float>();
            int unknown = 0;
            for (int i = 0; i < probes.Length; i++) {
                var hit = provider.Query(probes[i], Human.Mask);
                if (hit.Quality == Quality.Unknown) unknown++;
                if (hit.Quality == Quality.Unknown && !float.IsFinite(hit.Gap)) continue;
                float diff = Math.Abs(hit.Gap - truth[i].Gap);
                if (!(diff <= hit.Error + truth[i].Error + 1e-6f) || !float.IsFinite(diff)) {
                    Console.WriteLine($"probe {i} {provider.GetType().Name} {hit} vs {truth[i]}");
                    valid = false;
                }
                errors.Add(diff * 1000);
            }
            errors.Sort();
            float p95 = errors.Count == 0 ? float.NaN : errors[(int)Math.Ceiling(.95 * errors.Count) - 1];
            float max = errors.Count == 0 ? float.NaN : errors[^1];
            if (provider is RigidSurface or RefinedClearance)
                valid &= p95 <= 3 && max <= 5 && unknown < probes.Length;
            bool offline = provider is MeshReference;
            var ball = Time(provider, balls, offline ? 1 : 64, ref valid);
            var sweep = Time(provider, sweeps, offline ? 1 : 16, ref valid);
            double bind, full, stress;
            if (offline) {
                // The independent oracle always reconstructs its posed mesh.
                start = Stopwatch.GetTimestamp();
                for (int j = 0; j < 3; j++) GC.KeepAlive(new MeshReference(snapshot));
                bind = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 3;
                stress = full = bind;
            } else {
                for (int i = 0; i < 32; i++) Update(i);
                long before = GC.GetAllocatedBytesForCurrentThread();
                start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 256; i++) Update(i);
                bind = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 256;
                start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 256; i++) Update(i, false);
                full = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 256;
                start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 64; i++) Update(i, false, moving);
                stress = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 64;
                valid &= before == GC.GetAllocatedBytesForCurrentThread();
                cheap.Rebind();
                rigid.Rebind();
                reference = new MeshReference(snapshot);
            }
            string name = provider == fast ? "Rigid + grid" : provider.GetType().Name;
            Console.WriteLine($"{name,-17}{p95,6:F3}/{max,6:F3} {unknown,4}/{probes.Length} {ball.Median,8:F3}/{ball.Max,8:F3} {sweep.Median,9:F3}/{sweep.Max,9:F3} {bind,8:F2}/{full,8:F2}/{stress,8:F2} {build,8:F2}");

            void Update(int i, bool masked = true, Matrix4x4[]? alternate = null) {
                inputs[0] = inputs[0] with { Model = i % 2 == 0 ? alternate ?? across : raised };
                frame.Bind(inputs, i);
                if (provider == cheap || provider == both) cheap.Rebind();
                if (provider != cheap) (provider == rigid ? rigid : fast).Rebind(masked ? Human.Mask : default);
            }
        }
    }

    static bool Covers(Clearance hit, Clearance truth) =>
        float.IsFinite(hit.Gap) && Math.Abs(hit.Gap - truth.Gap) <= hit.Error + truth.Error + 1e-6f;

    // Median of three batches per location. Report the typical and slowest locations.
    static (double Median, double Max) Time(IBodyClearance provider, Sweep[] probes, int repeats, ref bool valid) {
        var costs = new double[probes.Length];
        Span<double> samples = stackalloc double[3];
        for (int i = 0; i < probes.Length; i++) {
            for (int j = 0; j < samples.Length; j++) {
                long before = GC.GetAllocatedBytesForCurrentThread();
                long start = Stopwatch.GetTimestamp();
                for (int k = 0; k < repeats; k++) provider.Query(probes[i], Human.Mask);
                samples[j] = Stopwatch.GetElapsedTime(start).TotalMicroseconds / repeats;
                valid &= before == GC.GetAllocatedBytesForCurrentThread();
            }
            samples.Sort();
            costs[i] = samples[1];
        }
        Array.Sort(costs);
        return (costs[costs.Length / 2], costs[^1]);
    }
}
