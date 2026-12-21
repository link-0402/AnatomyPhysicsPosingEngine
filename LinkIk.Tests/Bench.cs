using System.Diagnostics;
using System.Numerics;
using LinkIk;

static class Bench
{
    const int Count = 64;

    public static bool Run()
    {
        Console.WriteLine($"Near-surface balls ({Count} per shape)   p95/max mm   unknown   us/query   bytes allocated");
        return Measure("sphere", Synthetic.Sphere(), Sphere)
            & Measure("pill", Synthetic.Pill(), (i, offset) => Tube(i, offset, false))
            & Measure("bent", Synthetic.Bent(), (i, offset) => Tube(i, offset, true))
            & Measure("sheet", Synthetic.Sheet(PieceMode.Barrier), (i, offset) =>
                new(.12f + offset, (i % 8 - 3.5f) * .012f, (i / 8 - 3.5f) * .012f))
            & Measure("pair", Synthetic.Pair(), (i, offset) =>
                Sphere(i, offset) + (i % 2) * new Vector3(.3f, 0, 0))
            & Measure("scaled", Synthetic.Scaled(), (i, offset) => Sphere(i, offset) * new Vector3(2, 1, .5f))
            & Sweeps();
    }

    static Vector3 Sphere(int i, float offset)
    {
        float y = (2 * i + 1f) / Count - 1;
        var (s, c) = MathF.SinCos(i * 2.399963f);
        float r = MathF.Sqrt(1 - y * y);
        return new Vector3(r * c, y, r * s) * (.1f + offset);
    }

    static Vector3 Tube(int i, float offset, bool bent)
    {
        float t = (i + .5f) / Count;
        var (s, c) = MathF.SinCos(i * 2.399963f);
        float r = (bent ? .06f : .1f) + offset;
        var v = new Vector3(r * c, (t - .5f) * .3f, r * s);
        return bent ? Vector3.Lerp(v, Vector3.Transform(v, Synthetic.Bend), t) : v;
    }

    static bool Measure(string name, (BodySnapshot Snapshot, Capsule[] Capsules) scene, Func<int, float, Vector3> at)
    {
        var probes = new Sweep[Count];
        for (int i = 0; i < Count; i++)
        {
            float offset = ((i * 37) % Count - 31.5f) * .00075f;
            probes[i] = Sweep.Ball(at(i, offset), .006f);
        }
        return Score(name, scene, probes);
    }

    static bool Sweeps()
    {
        Console.WriteLine("Tapered sweeps across the pill (8)    p95/max mm   unknown   us/query   bytes allocated");
        var probes = new Sweep[8];
        for (int i = 0; i < probes.Length; i++)
        {
            float start = -.156f + i * .0007f;
            probes[i] = new(new(start, 0, 0), new(start + .32f, 0, 0), .002f, .012f);
        }
        return Score("sweep", Synthetic.Pill(), probes);
    }

    static bool Score(string name, (BodySnapshot Snapshot, Capsule[] Capsules) scene, Sweep[] probes)
    {
        var reference = new MeshReference(scene.Snapshot);
        var cheap = new CapsuleBody(scene.Snapshot, scene.Capsules);
        var fine = new RigidSurface(scene.Snapshot);
        var truth = probes.Select(probe => reference.Query(probe)).ToArray();

        IBodyClearance[] providers = [cheap, fine, new RefinedClearance(cheap, fine), reference];
        bool ok = true;
        foreach (var provider in providers)
        {
            int unknown = 0;
            var errors = new float[probes.Length];
            for (int i = 0; i < probes.Length; i++)
            {
                var answer = provider.Query(probes[i]);
                if (answer.Quality == Quality.Unknown) unknown++;
                float difference = MathF.Abs(answer.Gap - truth[i].Gap);
                errors[i] = 1000 * difference;
                if (answer.Quality == Quality.Unavailable || !float.IsFinite(difference) ||
                    !(difference <= answer.Error + truth[i].Error + .000001f))
                {
                    Console.WriteLine($"{name} probe {i} gave {answer}, expected {truth[i]}");
                    ok = false;
                }
            }
            Array.Sort(errors);
            int p95 = (int)Math.Ceiling(.95 * probes.Length) - 1;
            if (provider is RigidSurface or RefinedClearance)
                ok &= unknown == 0 && errors[p95] <= 3 && errors[^1] <= 5;

            // Warm up the batch loop too. A tier change mid-loop can allocate runtime bookkeeping.
            int runs = provider is CapsuleBody ? 512 : provider is MeshReference ? 4 : 12;
            if (probes[0].A != probes[0].B) runs = provider is CapsuleBody ? 64 : 1;
            Batch(provider, probes, runs);
            var times = new double[5];
            long bytes = 0;
            for (int k = 0; k < times.Length; k++)
            {
                long start = Stopwatch.GetTimestamp();
                long before = GC.GetAllocatedBytesForCurrentThread();
                float sum = Batch(provider, probes, runs);
                bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                times[k] = Stopwatch.GetElapsedTime(start).TotalMicroseconds / (runs * probes.Length);
                ok &= float.IsFinite(sum);
            }
            Array.Sort(times);
            ok &= bytes == 0;
            Console.WriteLine($"{name,-8} {provider.GetType().Name,-19} {errors[p95],6:F3}/{errors[^1],6:F3} {unknown,7} {times[2],10:F3} {bytes,10}");
        }
        return ok;
    }

    static float Batch(IBodyClearance provider, Sweep[] probes, int runs)
    {
        float sum = 0;
        for (int j = 0; j < runs; j++)
            foreach (var probe in probes)
                sum += provider.Query(probe).Gap;
        return sum;
    }
}
