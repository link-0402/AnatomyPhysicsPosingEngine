using LinkIk;
using System.Diagnostics;
using System.Numerics;

// "crowd <folder> [<folder>...]": what a crowd costs, everybody dressed differently: the reading, what stays in memory and a frame.
static partial class CrowdBench
{
    [System.Runtime.InteropServices.LibraryImport("kernel32")]
    private static partial int QueryThreadCycleTime(nint thread, out ulong cycles);

    /// <summary>What this thread itself worked, whatever else keeps the processor busy.</summary>
    static ulong Cycles() { QueryThreadCycleTime(-2, out ulong cycles); return cycles; }

    static double CyclesPerMs()
    {
        double most = 0;
        for (int i = 0; i < 40; i++)
        {
            long start = Stopwatch.GetTimestamp();
            ulong from = Cycles();
            while (Stopwatch.GetElapsedTime(start).TotalMilliseconds < 1) { }
            most = Math.Max(most, (Cycles() - from) / Stopwatch.GetElapsedTime(start).TotalMilliseconds);
        }
        return most;
    }

    static double Held()
    {
        for (int i = 0; i < 3; i++) { GC.Collect(2, GCCollectionMode.Forced, true, true); GC.WaitForPendingFinalizers(); }
        return GC.GetTotalMemory(true) / 1048576.0;
    }

    static double Part(double[] sorted, double at) => sorted[Math.Min((int)(sorted.Length * at), sorted.Length - 1)];

    /// <summary>Every number and name in it, to compare two ways of reading to the bit.</summary>
    public static ulong Digest(object? root)
    {
        ulong hash = 14695981039346656037;
        void Mix(long value) { hash = (hash ^ (ulong)value) * 1099511628211; hash ^= hash >> 29; }
        void Add(object? o)
        {
            switch (o)
            {
                case null: Mix(-1); return;
                case string s: foreach (char c in s) Mix(c); Mix(s.Length); return;
                case float f: Mix(BitConverter.SingleToInt32Bits(f)); return;
                case Vector3[] places: foreach (var p in places) { Mix(BitConverter.SingleToInt32Bits(p.X)); Mix(BitConverter.SingleToInt32Bits(p.Y)); Mix(BitConverter.SingleToInt32Bits(p.Z)); } return;
                case int[] numbers: foreach (int n in numbers) Mix(n); return;
                case Array a: Mix(a.Length); foreach (var x in a) Add(x); return;
            }
            var type = o.GetType();
            if (type.IsEnum || type.IsPrimitive) { Mix(Convert.ToInt64(o)); return; }
            foreach (var f in type.GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic).OrderBy(f => f.Name, StringComparer.Ordinal)) Add(f.GetValue(o));
        }
        Add(root);
        return hash;
    }

    /// <summary>"crowddigest": a line a person, for comparing with another version of the library.</summary>
    public static bool Digests(string[] folders)
    {
        foreach (var folder in folders)
            foreach (string file in Directory.GetFiles(folder, "*.json").Order())
            {
                var input = ReaderCases.Load(file);
                long made = GC.GetTotalAllocatedBytes(true);
                double Made() { long now = GC.GetTotalAllocatedBytes(true); double mb = (now - made) / 1048576.0; made = now; return mb; }
                var body = ReaderCases.Reader(folder).Read(input);
                double read = Made();
                var shape = body.Shape();
                double shaped = Made();
                var parts = body.Parts();
                double rest = Made();
                ulong all = Digest(new object[] { body.Rest, body.Normals, body.SkinBones, body.SkinWeights, body.Areas, body.Sides, body.Corners, body.Meshes, body.Problems, body.Bones });
                Console.WriteLine($"{Path.GetFileNameWithoutExtension(file),-30} body {all:X16} shape {Digest(shape):X16} parts {Digest(parts):X16} | {body.Rest.Length,7} vertices, garbage MB: read {read:F1} shape {shaped:F1} parts {rest:F1}, files {input.Models.Where(m => !m.Hidden).Sum(m => new[] { m.File, Path.Combine(folder, "files", m.File) }.Where(File.Exists).Take(1).Sum(f => new FileInfo(f).Length)) / 1048576.0:F1}");
            }
        return true;
    }

    sealed class Someone : CrowdPerson
    {
        public Matrix4x4[] Bones = [];
        public BodySpot[] Spots = [];
    }

    /// <summary>The fixtures as a game: the address is a person's number from 1, and a look reads all their file names as the real one does.</summary>
    sealed class Room(CharacterInput[] people, Dictionary<string, byte[]> names) : ICrowdGame
    {
        public uint Person(nint character) => (uint)character;
        public nint Drawn(nint character) => character;
        public string? RaceFile(nint character) => people[character - 1].RaceFile;
        public CharacterInput? Copy(nint character, out bool answered) { answered = true; return people[character - 1]; }
        public ulong Signature(nint character)
        {
            ulong hash = 14695981039346656037;
            foreach (var model in people[character - 1].Models)
            {
                foreach (byte b in names[model.File]) hash = (hash ^ b) * 1099511628211;
                hash = (hash ^ model.Attributes) * 1099511628211;
            }
            return hash ^ (ulong)character;
        }
    }

    static BodyReader Reader(string[] folders)
    {
        var readers = folders.Select(f => Path.Combine(f, "files")).ToArray();
        return new(path => readers.Select(f => Path.Combine(f, path)).FirstOrDefault(File.Exists) is { } file ? File.ReadAllBytes(file) : null);
    }

    static CharacterInput[] People(string[] folders) => [.. folders.SelectMany(f => Directory.GetFiles(f, "*.json").Order()).Select(ReaderCases.Load)];

    public static bool Table(string[] folders)
    {
        Bodies(folders);
        bool same = Same(folders);
        Measures(folders);
        return same;
    }

    // The spots that Slappy asks for.
    static IEnumerable<BodySpot> Spots(BodyShape s, BodyParts p) => new BodySpot?[] {
        s.Breast(true)?.Middle, s.Breast(true)?.Front, s.Breast(false)?.Middle, s.Breast(false)?.Front, s.Butt(true)?.Middle, s.Butt(true)?.Front, s.Butt(false)?.Middle, s.Butt(false)?.Front,
        p.Front?.Spot, p.Rear?.Spot }.OfType<BodySpot>().Concat(p.Front is { } f ? f.Left.Concat(f.Right) : []).Concat(p.Rear is { } r ? r.Left.Concat(r.Right) : []);

    // Everybody as LiveBody keeps them.
    static void Bodies(string[] folders)
    {
        var people = People(folders);
        var reader = Reader(folders);
        // Everything once, so that nothing below is the compiler's time.
        { var b = Reader(folders).Read(people[0]); b.Surface(); b.Shape(); b.Parts(); }

        double empty = Held();
        long made = GC.GetTotalAllocatedBytes(true);
        int full = GC.CollectionCount(2);
        List<double> read = [], surface = [], shape = [], parts = [];
        var kept = new List<object>();
        double paused = GC.GetTotalPauseDuration().TotalMilliseconds;
        foreach (var input in people)
        {
            var clock = Stopwatch.StartNew();
            var body = reader.Read(input);
            read.Add(clock.Elapsed.TotalMilliseconds); clock.Restart();
            kept.Add(body.Surface());
            surface.Add(clock.Elapsed.TotalMilliseconds); clock.Restart();
            body.Shape();
            shape.Add(clock.Elapsed.TotalMilliseconds); clock.Restart();
            body.Parts();
            parts.Add(clock.Elapsed.TotalMilliseconds);
            kept.Add(body);
        }
        paused = GC.GetTotalPauseDuration().TotalMilliseconds - paused;
        Console.WriteLine($"As whole bodies: {people.Length} people, {(GC.GetTotalAllocatedBytes(true) - made) / 1048576.0 / people.Length:F0} MB of garbage each, {GC.CollectionCount(2) - full} full collections, {paused:F0} ms of pauses");
        foreach (var (name, times) in new[] { ("read", read), ("surface", surface), ("shape", shape), ("parts", parts) })
        {
            var t = times.Order().ToArray();
            Console.WriteLine($"  {name,-8} ms: half {Part(t, .5),6:F0}, 95 % {Part(t, .95),6:F0}, worst {t[^1],6:F0}, all {t.Sum(),7:F0}");
        }
        Console.WriteLine($"  kept {Held() - empty:F0} MB, {reader.Kept / 1048576.0:F0} of them files");
        GC.KeepAlive(kept);
    }

    // The light way gives what the other one gives, whoever was read before with the same buffers.
    static bool Same(string[] folders)
    {
        var people = People(folders);
        var reader = Reader(folders);
        int off = 0, lacking = 0;
        List<double> garbage = [];
        foreach (int round in new[] { 0, 1 })
            foreach (var input in people)
            {
                long made = GC.GetAllocatedBytesForCurrentThread();
                var light = reader.Measure(input);
                made = GC.GetAllocatedBytesForCurrentThread() - made;
                if (round == 1) { garbage.Add(made / 1048576.0); continue; }
                var body = Reader(folders).Read(input);
                if (Digest(light.Shape) != Digest(body.Shape()) || Digest(light.Parts) != Digest(body.Parts()) || Digest(light.Bones) != Digest(body.Bones) || Digest(light.Problems) != Digest(body.Problems)) off++;
                var (all, some) = CrowdTests.Posed(light.Bones, light.Needed);
                if (!CrowdTests.Alike(light, all, some)) lacking++;
            }
        double buffers = Held();
        reader.Release();
        buffers -= Held();
        var g = garbage.Order().ToArray();
        Console.WriteLine($"As measures: {people.Length - off} of {people.Length} equal to the bit, {people.Length - lacking} with only the bones needed; garbage a reading, MB: half {Part(g, .5):F1}, worst {g[^1]:F1}, mean {g.Average():F1}; the buffers while reading {buffers:F0} MB, files kept {reader.Kept / 1048576.0:F2} MB");
        return off + lacking == 0;
    }

    // 48 people come in at once, all dressed differently, and are read beside the frames.
    static void Measures(string[] folders)
    {
        const int count = 48;
        // The modded ones first, they cost the most.
        CharacterInput[] people = [.. People(folders).OrderByDescending(p => p.Models.Count(m => Path.IsPathRooted(m.File))).Take(count)];
        var names = people.SelectMany(p => p.Models).Select(m => m.File).Distinct().ToDictionary(f => f, System.Text.Encoding.UTF8.GetBytes);
        var rest = people.Select(p => p.Skeletons).ToArray();
        var reader = Reader(folders);
        nint[] all = [.. Enumerable.Range(1, count)];
        { using var once = new Crowd<Someone>(new Room(people, names), reader.Measure, reader.Release, count); for (int i = 0; i < 50; i++) { once.Update(all, i * 50); Thread.Sleep(2); } while (once.Reading) once.Update(all, 9999); }

        double perMs = CyclesPerMs(), own = 0;
        double empty = Held();
        using var crowd = new Crowd<Someone>(new Room(people, names), reader.Measure, reader.Release, 96);
        long made = GC.GetTotalAllocatedBytes(true);
        int full = GC.CollectionCount(2), any = GC.CollectionCount(0);
        double paused = GC.GetTotalPauseDuration().TotalMilliseconds, worst = 0, before = paused, longest = 0, reading = 0, most = 0;
        var clock = Stopwatch.StartNew();
        var steps = new List<double>(100_000);
        int known = 0;
        while (crowd.Known < count || crowd.Reading)
        {
            long start = Stopwatch.GetTimestamp();
            ulong from = Cycles();
            crowd.Update(all, Environment.TickCount64);
            own = Math.Max(own, (Cycles() - from) / perMs);
            steps.Add(Stopwatch.GetElapsedTime(start).TotalMilliseconds);
            if (crowd.Known > known) { known = crowd.Known; reading += crowd.ReadMs; worst = Math.Max(worst, crowd.ReadMs); most = Math.Max(most, GC.GetTotalMemory(false) / 1048576.0 - empty); }
            double now = GC.GetTotalPauseDuration().TotalMilliseconds;
            (longest, before) = (Math.Max(longest, now - before), now);
            Thread.Sleep(4);
        }
        double seconds = clock.Elapsed.TotalSeconds;
        paused = before - paused;
        made = GC.GetTotalAllocatedBytes(true) - made;
        var t = steps.Order().ToArray();
        Console.WriteLine($"  {count} people come in: all known after {seconds:F1} s, {reading / 1000:F1} s of reading on one thread below normal priority (worst {worst:F0} ms), {made / 1048576.0 / count:F1} MB of garbage each, {GC.CollectionCount(0) - any} collections, {GC.CollectionCount(2) - full} of them full, pauses {paused:F0} ms together, {longest:F1} at most between two frames");
        Console.WriteLine($"  Update meanwhile, ms (looks and hand-overs, not the game's own copy): half {Part(t, .5):F4}, 95 % {Part(t, .95):F4}, worst {t[^1]:F3}, worst without waiting for the processor {own:F3}");
        // The reader's thread ends after two seconds and lets go of its buffers.
        Thread.Sleep(2500);
        foreach (nint who in all)
        {
            var person = crowd.Find(who)!;
            person.Bones = new Matrix4x4[person.Measures!.Bones.Length];
            person.Spots = [.. Spots(person.Measures.Shape, person.Measures.Parts)];
        }
        Console.WriteLine($"  kept {Held() - empty:F1} MB with every person's pose, {reader.Kept / 1048576.0:F2} of them files; most while reading about {most:F0} MB");

        // Normal frames: a look at one of them, everybody's bones as the pose read makes them, and their spots.
        var moves = Array.ConvertAll(rest, s => s.SelectMany(x => x.Reference).ToArray());
        foreach (bool some in new[] { false, true })
        {
            var frames = new double[2000];
            own = 0;
            Vector3 sum = default;
            long bytes = GC.GetAllocatedBytesForCurrentThread();
            int bones = 0;
            for (int i = 0; i < frames.Length; i++)
            {
                long start = Stopwatch.GetTimestamp();
                ulong from = Cycles();
                crowd.Update(all, 1L << 40 | (long)i * 16);
                bones = 0;
                foreach (nint who in all)
                {
                    var person = crowd.Find(who)!;
                    var move = moves[who - 1];
                    int[] needed = person.Measures!.Needed;
                    int read = some ? needed.Length : person.Bones.Length;
                    for (int b = 0; b < read; b++) { int bone = some ? needed[b] : b; person.Bones[bone] = move[bone].Matrix; }
                    bones += read;
                    foreach (var spot in person.Spots) sum += spot.At(person.Bones).At;
                }
                own = Math.Max(own, (Cycles() - from) / perMs);
                frames[i] = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            }
            bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
            Array.Sort(frames);
            Console.WriteLine($"  a frame with {(some ? "the bones needed" : "all bones")} ({bones / count} each) and {all.Sum(a => crowd.Find(a)!.Spots.Length)} spots, ms: half {Part(frames, .5):F3}, 95 % {Part(frames, .95):F3}, worst {frames[^1]:F3}, {own:F3} without waiting; {bytes} bytes of garbage in {frames.Length} frames ({sum.X:F0})");
        }
    }
}
