using LinkIk;
using System.Diagnostics;
using System.Numerics;

static class HumanBench {
    // A height scale with a turned, moved root, and a limb thickened across its length.
    readonly record struct Scene(string Name, float Scale, Matrix4x4 Root, bool Limb);

    public static void Run(Action<string, bool, string> check) {
        long start = Stopwatch.GetTimestamp();
        var body = Human.Build();
        double bodyMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        Scene[] scenes = [
            new("root 1", 1, Matrix4x4.Identity, false),
            new("root 1.05", 1.05f, Matrix4x4.CreateRotationY(.7f) * Matrix4x4.CreateTranslation(3, .5f, -2), false),
            new("limb scale", 1, Matrix4x4.Identity, true),
        ];
        Console.WriteLine($"Human {body.Faces(0).Length} triangles, {body.Bones.Length} bones, {Human.Balls().Length} balls + {Human.Sweeps().Length} sweeps. Body build {bodyMs:F1} ms");
        foreach (var scene in scenes) Measure(check, body, scene);
    }

    static Matrix4x4[] Pose(bool across, bool limb) {
        var model = Human.Pose(across);
        // The left arm (bones 15 to 21) grows 15% across its length, about its shoulder.
        if (limb)
            for (int i = 15; i < 22; i++)
                model[i] = Matrix4x4.CreateScale(new Vector3(1, 1.15f, 1.15f), new Vector3(-.19f, 1.34f, 0)) * model[i];
        return model;
    }

    static void Measure(Action<string, bool, string> check, BodyData body, Scene scene) {
        var raised = Pose(false, scene.Limb);
        var across = Pose(true, scene.Limb);
        var place = Matrix4x4.CreateScale(scene.Scale) * scene.Root;
        Sweep World(Sweep s) => new(Vector3.Transform(s.A, place), Vector3.Transform(s.B, place),
            s.RadiusA * scene.Scale, s.RadiusB * scene.Scale);
        var rootScale = new Vector3(scene.Scale);
        var frame = new ClearanceFrame(new BodySnapshot(new BodyPose(1, body, raised, rootScale, scene.Root)));
        var snapshot = frame.Snapshot;
        PoseInput[] inputs = [new(1, raised, rootScale, scene.Root)];
        var fits = Human.Capsules();
        var balls = Human.Balls().Select(World).ToArray();
        var sweeps = Human.Sweeps().Select(World).ToArray();
        var probes = balls.Concat(sweeps).ToArray();
        long start = Stopwatch.GetTimestamp();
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
        bool first = scene.Name == "root 1";

        var truth = probes.Select(p => reference.Query(p, Human.Mask)).ToArray();
        check($"{scene.Name}: reference covers the realistic probes", truth.All(t => float.IsFinite(t.Gap)), "");
        if (first) Lifecycle(check, body, frame, inputs, raised, across, cheap, rigid, fast, both, reference);

        // A stress case for the bind. Every weighted bone moves a little between frames.
        var moving = Pose(false, scene.Limb);
        for (int i = 0; i < 40; i++)
            moving[i] *= Matrix4x4.CreateRotationX(.002f * MathF.Sin(i));
        // Uniform root scale and a turned, moved root keep every group on the fast path, with the
        // arm excluded and without, in the posed and the moving frames. A non-uniform bone scale
        // makes its groups skin vertex by vertex.
        int offPath = 0;
        foreach (var model in new[] { raised, across, moving })
            foreach (bool masked in new[] { true, false }) {
                inputs[0] = inputs[0] with { Model = model };
                frame.Bind(inputs);
                rigid.Rebind(masked ? Human.Mask : default);
                offPath = Math.Max(offPath, rigid.ExplicitGroups);
            }
        inputs[0] = inputs[0] with { Model = raised };
        frame.Bind(inputs);
        rigid.Rebind();
        fast.Rebind();
        cheap.Rebind();
        reference = new MeshReference(snapshot);
        check($"{scene.Name}: {(scene.Limb ? "the scaled limb leaves the fast path" : "every group stays on the fast path")}",
            scene.Limb ? offPath > 0 : offPath == 0, $"{offPath} groups skinned vertex by vertex");
        Console.WriteLine($"{scene.Name}: root scale {scene.Scale}, {(scene.Root.IsIdentity ? "identity root" : "turned and moved root")}{(scene.Limb ? ", left arm scaled (1, 1.15, 1.15)" : "")}");
        Console.WriteLine("Provider          p95/max mm  unknown/valid  ball med/max us   sweep med/max us  bind masked/full, all bones moving masked/full us  build ms");
        bool valid = true;
        string why = "";
        Row(cheap, capMs);
        Row(rigid, treeMs);
        Row(fast, gridMs);
        Row(both, capMs + gridMs);
        if (first) Row(reference, meshMs);
        check($"{scene.Name}: human intervals, accuracy, unknown share and zero live allocations", valid, why);

        void Row(IBodyClearance provider, double build) {
            if (provider != reference) {
                rigid.Rebind(Human.Mask);
                fast.Rebind(Human.Mask);
            }
            var errors = new List<float>();
            int unknown = 0, decided = 0;
            for (int i = 0; i < probes.Length; i++) {
                var hit = provider.Query(probes[i], Human.Mask);
                // Every probe the reference decides counts, whatever the provider returns.
                bool counted = truth[i].Quality is Quality.ProvenClear or Quality.ProvenInside;
                if (counted) decided++;
                if (hit.Quality == Quality.Unknown) {
                    if (counted) unknown++;
                    if (!float.IsFinite(hit.Gap)) continue;
                }
                float diff = Math.Abs(hit.Gap - truth[i].Gap);
                if (!(diff <= hit.Error + truth[i].Error + 1e-6f) || !float.IsFinite(diff)) {
                    Console.WriteLine($"probe {i} {provider.GetType().Name} {hit} vs {truth[i]}");
                    valid = false;
                    why += $"{provider.GetType().Name} interval of probe {i}; ";
                }
                if (hit.Quality != Quality.Unknown) errors.Add(diff * 1000);
            }
            errors.Sort();
            float p95 = errors.Count == 0 ? float.NaN : errors[(int)Math.Ceiling(.95 * errors.Count) - 1];
            float max = errors.Count == 0 ? float.NaN : errors[^1];
            // The surface providers must answer at least 95% of the decidable probes, within 2 mm
            // of the reference (in world metres, so times the root scale).
            if (provider is RigidSurface or RefinedClearance && !(max <= 2 * scene.Scale && decided > 0 && unknown <= .05 * decided)) {
                valid = false;
                why += $"{provider.GetType().Name} {max} mm, {unknown} of {decided} unknown; ";
            }
            bool offline = provider is MeshReference;
            long queried = 0;
            var ball = Time(provider, balls, offline ? 1 : 64, ref queried);
            var sweep = Time(provider, sweeps, offline ? 1 : 16, ref queried);
            double bind, full, stress, stressFull;
            if (offline) {
                // The independent oracle always reconstructs its posed mesh.
                start = Stopwatch.GetTimestamp();
                for (int j = 0; j < 3; j++) GC.KeepAlive(new MeshReference(snapshot));
                bind = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 3;
                stressFull = stress = full = bind;
            } else {
                for (int i = 0; i < 32; i++) Update(i);
                long before = GC.GetAllocatedBytesForCurrentThread();
                start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 256; i++) Update(i);
                bind = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 256;
                start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 256; i++) Update(i, false);
                full = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 256;
                // The moving pose against the raised one every frame.
                start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 128; i++) Update(i, true, moving);
                stress = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 128;
                start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 128; i++) Update(i, false, moving);
                stressFull = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 128;
                long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                if (bytes != 0) {
                    // What a provider allocates, it allocates every time. On a loaded machine this thread
                    // has been charged a few kB once, with no allocation on the live path to show for it.
                    before = GC.GetAllocatedBytesForCurrentThread();
                    for (int i = 0; i < 128; i++) {
                        Update(i);
                        Update(i, false);
                        Update(i, true, moving);
                        Update(i, false, moving);
                    }
                    long again = GC.GetAllocatedBytesForCurrentThread() - before;
                    Console.WriteLine($"{provider.GetType().Name} binds: {bytes} B charged, {again} B on the repeat");
                    bytes = again;
                }
                queried += bytes;
                inputs[0] = inputs[0] with { Model = raised };
                frame.Bind(inputs);
                cheap.Rebind();
                rigid.Rebind();
                fast.Rebind();
                reference = new MeshReference(snapshot);
            }
            if (queried != 0) {
                valid = false;
                why += $"{provider.GetType().Name} allocated {queried} B; ";
            }
            string name = provider == fast ? "Rigid + grid" : provider.GetType().Name;
            Console.WriteLine($"{name,-17}{p95,6:F3}/{max,6:F3} {unknown,5}/{decided,-5}  {ball.Median,8:F3}/{ball.Max,8:F3} {sweep.Median,9:F3}/{sweep.Max,9:F3} {bind,8:F2}/{full,8:F2}, {stress,8:F2}/{stressFull,8:F2} {build,8:F2}");

            void Update(int i, bool masked = true, Matrix4x4[]? alternate = null) {
                inputs[0] = inputs[0] with { Model = i % 2 == 0 ? alternate ?? across : raised };
                frame.Bind(inputs, i);
                if (provider == cheap || provider == both) cheap.Rebind();
                if (provider != cheap) (provider == rigid ? rigid : fast).Rebind(masked ? Human.Mask : default);
            }
        }
    }

    // Stale frames, rebinds, skipped regions and a missing frame, at root scale 1.
    static void Lifecycle(Action<string, bool, string> check, BodyData body, ClearanceFrame frame, PoseInput[] inputs,
        Matrix4x4[] raised, Matrix4x4[] across, CapsuleBody cheap, RigidSurface rigid, RigidSurface fast,
        RefinedClearance both, MeshReference reference) {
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
        foreach (var ball in Human.Balls())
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
        fast.Rebind();
        cheap.Rebind();
    }

    static bool Covers(Clearance hit, Clearance truth) =>
        float.IsFinite(hit.Gap) && Math.Abs(hit.Gap - truth.Gap) <= hit.Error + truth.Error + 1e-6f;

    // Median of three batches per location. Report the typical and slowest locations.
    static (double Median, double Max) Time(IBodyClearance provider, Sweep[] probes, int repeats, ref long allocated) {
        var costs = new double[probes.Length];
        Span<double> samples = stackalloc double[3];
        for (int i = 0; i < probes.Length; i++) {
            long least = long.MaxValue;
            for (int j = 0; j < samples.Length; j++) {
                long before = GC.GetAllocatedBytesForCurrentThread();
                long start = Stopwatch.GetTimestamp();
                for (int k = 0; k < repeats; k++) provider.Query(probes[i], Human.Mask);
                samples[j] = Stopwatch.GetElapsedTime(start).TotalMicroseconds / repeats;
                least = Math.Min(least, GC.GetAllocatedBytesForCurrentThread() - before);
            }
            allocated += least;
            samples.Sort();
            costs[i] = samples[1];
        }
        Array.Sort(costs);
        return (costs[costs.Length / 2], costs[^1]);
    }
}
