using Ape;
using System.Diagnostics;
using System.Numerics;

// "hits <folder> [name]": balls thrown at real characters, at the surface fluid flies against and at all of their triangles.
static class HitBench
{
    const int Poses = 8, Paths = 250;

    /// <summary>What the paths go by: not hands, ears and tail, as Slappy has it.</summary>
    static bool Take(HitPart part) => part.Area is not (BodyArea.Hand or BodyArea.Ear or BodyArea.Tail);

    /// <summary>How far off the posed surface a place is, no more than most.</summary>
    public static float Off(HitSurface surface, PosedHits pose, Vector3 at, float most)
    {
        for (int p = 0; p < surface.Patches.Length; p++)
        {
            var (middle, radius) = pose.Ball(p);
            if (Vector3.Distance(at, middle) - radius >= most) continue;
            var places = pose.Vertices(p);
            var patch = surface.Patches[p];
            for (int c = patch.FirstTriangle * 3; c < (patch.FirstTriangle + patch.TriangleCount) * 3; c += 3)
            {
                Vector3 x = places[surface.Corners[c]], y = places[surface.Corners[c + 1]], z = places[surface.Corners[c + 2]];
                var w = SurfaceMesh.ClosestOn(at, x, y, z);
                most = MathF.Min(most, Vector3.Distance(at, x * w.X + y * w.Y + z * w.Z));
            }
        }
        return most;
    }

    /// <summary>Joints turned at random, the limbs far, some bones made bigger as Customize+ does, the breasts not alike all ways.</summary>
    static Matrix4x4[] Posed(CharacterBody body, int seed)
    {
        var random = new Random(seed);
        float Any() => random.NextSingle() * 2 - 1;
        var model = new Matrix4x4[body.Bones.Length];
        for (int b = 0; b < model.Length; b++)
        {
            var (name, parent, reference) = body.Bones[b];
            float turn = name.Length == 9 && (name.StartsWith("j_ude_") || name.StartsWith("j_asi_a") || name.StartsWith("j_asi_b")) ? .8f : name.StartsWith("j_sebo") || name.StartsWith("j_kubi") || name.StartsWith("j_te") ? .2f : .05f;
            var size = name.StartsWith("j_mune") ? new(1.4f, 1.2f, 1.3f) : name.StartsWith("iv_shiri") ? new(1.3f) : name.StartsWith("iv_daitai") ? new(1.15f) : Vector3.One;
            var above = Matrix4x4.Identity;
            if (parent >= 0) Matrix4x4.Invert(body.Bones[parent].Reference, out above);
            var local = Matrix4x4.CreateScale(size) * Matrix4x4.CreateFromYawPitchRoll(Any() * turn, Any() * turn, Any() * turn) * reference * above;
            model[b] = parent >= 0 ? local * model[parent] : local;
        }
        return model;
    }

    /// <summary>In the open air: the ball has a clear way out, past everything from whichever side. What faces where isn't asked, as that is under test.</summary>
    static bool Open(PosedHits pose, Vector3 at, float radius, bool[] take)
    {
        for (int i = 0; i < 27; i++)
            if (i != 13 && !pose.Hit(at, at + Vector3.Normalize(new(i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1)) * 3, radius, take, out _, true, float.PositiveInfinity)) return true;
        return false;
    }

    static double Part(List<float> values, double at)
    {
        if (values.Count == 0) return double.NaN;
        values.Sort();
        return values[Math.Min((int)(values.Count * at), values.Count - 1)] * 1000;
    }

    /// <summary>Microseconds each, the quicker rounds': the slower ones shared the processor.</summary>
    static double Took(int rounds, int each, Action run)
    {
        var took = new double[rounds];
        for (int i = 0; i < rounds; i++)
        {
            long start = Stopwatch.GetTimestamp();
            run();
            took[i] = Stopwatch.GetElapsedTime(start).TotalMicroseconds / each;
        }
        Array.Sort(took);
        return took[rounds / 4];
    }

    readonly record struct Path(int Pose, Vector3 From, Vector3 To, float Radius, bool Hits, SkinHit Truth);

    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => System.IO.Path.GetFileName(f).Contains(only)).ToArray();
        Console.WriteLine($"{Poses * Paths} paths a body, of 1 to 12 cm through the open air at skin and clothes, these from both sides. missed: flown through, late: hit something over 1 cm further on. off: from where all the triangles have it, skin: off all of them. mm, half / 95 % / 99 %");
        List<float> place = [], skin = [];
        int struck = 0, missed = 0, late = 0, extra = 0, clear = 0;
        bool sound = true;
        double memory = 0, making = 0, garbage = 0, largest = 0;
        var people = new List<(HitSurface Surface, Matrix4x4[] Pose, bool[] Take)>();
        foreach (string file in files)
        {
            string name = System.IO.Path.GetFileNameWithoutExtension(file);
            var body = ReaderCases.Reader(folder).Read(ReaderCases.Load(file));
            if (HitSurface.Never(body.Race))
            {
                if (HitSurface.From(body) == null) continue;
                sound = false;
                Console.WriteLine($"{name,-14} MADE");
                continue;
            }
            if (people.Count == 0) HitSurface.From(body);
            long made = GC.GetAllocatedBytesForCurrentThread();
            var clock = Stopwatch.StartNew();
            var thin = HitSurface.From(body);
            double took = clock.Elapsed.TotalMilliseconds;
            made = GC.GetAllocatedBytesForCurrentThread() - made;
            var all = HitSurface.From(body, 0);
            if (thin == null || all == null)
            {
                sound = false;
                Console.WriteLine($"{name,-14} NONE");
                continue;
            }
            var poses = Enumerable.Range(1, Poses).Select(i => Posed(body, i)).ToArray();
            var (take, takeAll) = (thin.Where(Take), all.Where(Take));
            var (full, pose) = (new PosedHits(), new PosedHits());
            List<float> myPlace = [], mySkin = [];
            int myStruck = 0, myMissed = 0, myLate = 0, myExtra = 0;
            var paths = new List<Path>();
            for (int q = 0; q < Poses; q++)
            {
                full.Set(all, poses[q]);
                pose.Set(thin, poses[q]);
                var random = new Random(q);
                float Any() => random.NextSingle() * 2 - 1;
                for (int i = 0, kept = 0; i < Paths * 16 && kept < Paths; i++)
                {
                    int p = random.Next(all.Patches.Length), t = random.Next(all.Patches[p].TriangleCount) + all.Patches[p].FirstTriangle;
                    if (!takeAll[all.PartOf[t]]) continue;
                    var places = full.Vertices(p);
                    var (a, b, c) = (places[all.Corners[t * 3]], places[all.Corners[t * 3 + 1]], places[all.Corners[t * 3 + 2]]);
                    var normal = Vector3.Cross(b - a, c - a);
                    if (normal.LengthSquared() < 1e-14f) continue;
                    normal = Vector3.Normalize(normal);
                    if (all.Parts[all.PartOf[t]].TwoSided && random.Next(2) == 0) normal = -normal;
                    float radius = random.Next(2) == 0 ? .0095f : .016f;
                    var from = a + normal * (radius + .002f + random.NextSingle() * .06f) + new Vector3(Any(), Any(), Any()) * .02f;
                    var way = Vector3.Normalize(-normal + new Vector3(Any(), Any(), Any()) * 1.2f) * (.01f + random.NextSingle() * .11f);
                    if (full.Hit(from, from + way * .0001f, radius, takeAll, out _) || !Open(full, from, radius, takeAll)) continue;
                    var path = new Path(q, from, from + way, radius, full.Hit(from, from + way, radius, takeAll, out var truth, true, float.PositiveInfinity), truth);
                    kept++;
                    paths.Add(path);
                    if (path.Hits) myStruck++;
                    if (!pose.Hit(path.From, path.To, path.Radius, take, out var hit))
                    {
                        if (path.Hits) myMissed++;
                        continue;
                    }
                    mySkin.Add(Off(all, full, hit.At, 1));
                    if (path.Hits && (hit.Along - truth.Along) * way.Length() > .01f) myLate++;
                    if (path.Hits) myPlace.Add(Vector3.Distance(hit.At, truth.At));
                    else myExtra++;
                }
            }
            double bytes = thin.Bytes / 1048576.0;
            (struck, missed, late, extra, clear) = (struck + myStruck, missed + myMissed, late + myLate, extra + myExtra, clear + paths.Count - myStruck);
            (memory, largest, making, garbage) = (memory + bytes, Math.Max(largest, bytes), making + took, garbage + made / 1048576.0);
            place.AddRange(myPlace);
            skin.AddRange(mySkin);

            // The first pose's paths, all of them near the skin, then the same two metres off.
            pose.Set(thin, poses[0]);
            var near = paths.Where(p => p.Pose == 0).ToArray();
            double set = Took(40, 20, () => { for (int i = 0; i < 20; i++) pose.Set(thin, poses[0]); });
            double hits = Took(40, near.Length, () => { foreach (var p in near) pose.Hit(p.From, p.To, p.Radius, take, out _); });
            double away = Took(40, near.Length, () => { foreach (var p in near) pose.Hit(p.From + Vector3.UnitX * 2, p.To + Vector3.UnitX * 2, p.Radius, take, out _); });
            made = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 20; i++)
            {
                pose.Set(thin, poses[i % Poses]);
                foreach (var p in near) pose.Hit(p.From, p.To, p.Radius, take, out _);
            }
            made = GC.GetAllocatedBytesForCurrentThread() - made;
            if (made > 0) sound = false;
            people.Add((thin, poses[2], take));
            Console.WriteLine($"{name,-14} {all.PartOf.Length,6} triangles thinned to {thin.PartOf.Length,5} in {thin.Patches.Length,3} patches, {thin.Bones.Length,3} bones, {thin.Parts.Length,3} parts: {bytes:F2} MB, {pose.Bytes / 1024.0,3:F0} KB a person, made in {took,3:F0} ms | " +
                $"{myStruck,4} hit, missed {myMissed,2}, late {myLate,2}, extra {myExtra,2} | off {Part(myPlace, .5):F1} / {Part(myPlace, .95):F1} / {Part(myPlace, .99):F1}, skin {Part(mySkin, .5):F2} / {Part(mySkin, .95):F2} / {Part(mySkin, .99):F2} | " +
                $"us: set {set:F0}, near {hits:F1}, away {away:F3}{(made > 0 ? $"  {made} B OF GARBAGE" : "")}");
        }
        if (people.Count == 0) { Console.WriteLine("hits: nobody"); return false; }

        // The most moving points there can be, a third of them close by somebody.
        foreach (int count in new[] { 3, 24 })
        {
            var who = Enumerable.Range(0, count).Select(i => people[i % 4 * people.Count / 4]).ToArray();
            var poses = Enumerable.Range(0, count).Select(_ => new PosedHits()).ToArray();
            var random = new Random(9);
            float Any() => random.NextSingle() * 2 - 1;
            var stand = Enumerable.Range(0, count).Select(i => new Vector3(MathF.Cos(i * 2.4f), 0, MathF.Sin(i * 2.4f)) * (.5f + i * .1f)).ToArray();
            var air = Enumerable.Range(0, 186).Select(i => i % 3 == 0 ? stand[i % count] + new Vector3(Any() * .2f, 1 + Any() * .4f, .1f + Any() * .15f) : new Vector3(Any() * .5f, .8f + Any() * .5f, Any() * .5f))
                .Select(at => (From: at, To: at + new Vector3(Any(), Any(), Any()) * .06f)).ToArray();
            double frame = Took(200, 1, () =>
            {
                for (int i = 0; i < count; i++)
                {
                    poses[i].Set(who[i].Surface, who[i].Pose);
                    foreach (var (from, to) in air) poses[i].Hit(from - stand[i], to - stand[i], .013f, who[i].Take, out _);
                }
            });
            Console.WriteLine($"a frame of {count} people and 186 points in the air: {frame / 1000:F2} ms");
        }
        double share = 100.0 * missed / Math.Max(struck, 1), off = Part(skin, .95);
        Console.WriteLine($"all {people.Count}: {struck} hits, missed {share:F2} %, late {100.0 * late / Math.Max(struck, 1):F2} %, extra {100.0 * extra / Math.Max(clear, 1):F2} % of {clear}; off {Part(place, .5):F1} / {Part(place, .95):F1} / {Part(place, .99):F1} mm, skin {Part(skin, .5):F2} / {off:F2} / {Part(skin, .99):F2} mm; " +
            $"{memory / people.Count:F2} MB an outfit, {largest:F2} the largest, made in {making / people.Count:F0} ms with {garbage / people.Count:F0} MB of garbage");
        sound &= struck > 0 && share < 1 && off <= 1;
        Console.WriteLine(sound ? "hits: all sound" : "hits: FAILED");
        return sound;
    }
}
