using LinkIk;
using System.Numerics;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Text;

// Measures without their body, the reading that is light enough for a crowd, and whom LiveCrowd looks at and reads. CrowdBench runs it on real people.
static class CrowdTests
{
    sealed class Someone : CrowdPerson;

    /// <summary>A game with people at addresses: who they are, what draws them and what they wear. Counts what it is asked.</summary>
    sealed class Room : ICrowdGame
    {
        public sealed record Guest(uint Who, nint Drawn, ulong Wears, string? RaceFile = null, bool Answered = true, string? File = null);
        public readonly Dictionary<nint, Guest> Guests = [];
        public readonly List<nint> Copies = [];
        public int Looks, Calls;
        public uint Person(nint character) => Guests[character].Who;
        public nint Drawn(nint character) => Guests[character].Drawn;
        public string? RaceFile(nint character) => Guests[character].RaceFile;
        public ulong Signature(nint character) { Looks++; return Guests[character].Wears; }
        public CharacterInput? Copy(nint character, out bool answered)
        {
            Copies.Add(character);
            var guest = Guests[character];
            answered = guest.Answered;
            // What it wears goes along as its race.
            return new((ushort)guest.Wears, [], guest.File != null ? [new(guest.File, null)] : [], guest.RaceFile);
        }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    static (BodyMeasures, WeakReference, WeakReference) Measured(BodyReader reader, CharacterInput input)
    {
        var body = reader.Read(input);
        return (body.Measures(), new(body), new(body.Rest));
    }

    /// <summary>Everything a thing holds on to.</summary>
    static HashSet<object> Held(object root)
    {
        var seen = new HashSet<object>(ReferenceEqualityComparer.Instance);
        var open = new Stack<object>([root]);
        while (open.TryPop(out var o))
        {
            if (o is Pointer or MemberInfo || !o.GetType().IsValueType && !seen.Add(o)) continue;
            if (o is Array { Length: var length } a && length > 0 && !a.GetType().GetElementType()!.IsPrimitive) foreach (var x in a) if (x != null) open.Push(x);
            for (var t = o.GetType(); t != null && !t.IsPrimitive && !t.IsArray && t != typeof(string); t = t.BaseType)
                foreach (var f in t.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly))
                    if (!f.FieldType.IsPrimitive && !f.FieldType.IsPointer && f.GetValue(o) is { } value) open.Push(value);
        }
        return seen;
    }

    /// <summary>All bones moved at random, and the same with nonsense wherever these don't need one.</summary>
    public static (Matrix4x4[] All, Matrix4x4[] Some) Posed(Bone[] bones, int[] needed)
    {
        var random = new Random(5);
        float Any() => random.NextSingle() - .5f;
        var all = Array.ConvertAll(bones, b => b.Reference * Matrix4x4.CreateScale(1 + Any() / 2) * Matrix4x4.CreateFromYawPitchRoll(Any(), Any(), Any()) * Matrix4x4.CreateTranslation(Any(), Any(), Any()));
        var some = new Matrix4x4[all.Length];
        Array.Fill(some, new Matrix4x4() with { M11 = float.NaN, M22 = float.NaN, M33 = float.NaN, M41 = float.NaN, M42 = 1e30f, M43 = float.NaN });
        foreach (int b in needed) some[b] = all[b];
        return (all, some);
    }

    /// <summary>Whether everything measured is in the same place in both poses, to the bit.</summary>
    public static bool Alike(BodyMeasures measures, Matrix4x4[] a, Matrix4x4[] b)
    {
        var (shape, parts) = (measures.Shape, measures.Parts);
        bool same = shape.Spots().Concat(parts.Spots()).All(s => s.At(a) == s.At(b));
        foreach (bool left in new[] { true, false })
            foreach (var ball in new[] { shape.Breast(left), shape.Butt(left) }.OfType<BodyBall>()) same &= ball.At(a) == ball.At(b);
        foreach (var ring in new[] { parts.Shaft, parts.Tail, parts.Ear(true), parts.Ear(false) }.OfType<BodyTube>().SelectMany(t => t.Rings)) same &= ring.At(a) == ring.At(b);
        foreach (var opening in new[] { parts.Front, parts.Rear }.OfType<BodyOpening>())
            same &= opening.HalfWidth(a, opening.Spot.At(a).At, Vector3.UnitY).Equals(opening.HalfWidth(b, opening.Spot.At(b).At, Vector3.UnitY));
        return same;
    }

    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check(name, ok, detail);

        // ---- What stays
        var (bare, bareFiles) = ShapeTests.Bare();
        var (whole, wholeFiles) = PartsTests.Everything();
        var files = bareFiles.Concat(wholeFiles).ToDictionary();
        var reader = new BodyReader(files.GetValueOrDefault);
        var (measures, body, places) = Measured(reader, bare);
        for (int i = 0; i < 3; i++) { GC.Collect(); GC.WaitForPendingFinalizers(); }
        Check("crowd: what was measured doesn't hold the body", !body.IsAlive && !places.IsAlive && measures.Shape.Waist != null && measures.BoneNamed("j_kosi") == 1 && measures.Bones[1].Name == "j_kosi" && measures.Race == 801);
        var light = reader.Measure(whole);
        var held = Held(light).Concat(Held(measures)).ToArray();
        Check("crowd: nor its arrays, the buffers or a file", held.Length > 100 && !held.Any(o => o is CharacterBody or Scratch or IKept or BodyReader or Delegate or Vector3[] or byte[] or ushort[] or BodyArea[]),
            string.Join(", ", held.Select(o => o.GetType().Name).Distinct()));

        // ---- The light reading
        bool same = true;
        foreach (int _ in new[] { 0, 1 })
            foreach (var input in new[] { bare, whole, bare })
            {
                var full = new BodyReader(files.GetValueOrDefault).Read(input);
                var again = reader.Measure(input);
                same &= CrowdBench.Digest(again.Shape) == CrowdBench.Digest(full.Shape()) && CrowdBench.Digest(again.Parts) == CrowdBench.Digest(full.Parts()) && again.Bones.SequenceEqual(full.Bones);
            }
        Check("crowd: a light reading measures the same, whoever was in the buffers before", same);
        Check("crowd: and keeps nothing it needn't", new BodyReader(files.GetValueOrDefault) is var fresh && fresh.Measure(whole) != null && fresh.Kept == 0 && fresh.FilesRead > 0);
        long made = GC.GetAllocatedBytesForCurrentThread();
        reader.Measure(whole);
        made = GC.GetAllocatedBytesForCurrentThread() - made;
        Check("crowd: a second one makes little garbage", made < 3 << 20, $"{made / 1048576.0:F1} MB");
        var broken = new BodyReader(_ => throw new InvalidOperationException("no game"));
        Check("crowd: a light reading survives lost files too", broken.Measure(whole) is { Whole: false, Problems.Length: > 0 } && reader.Measure(bare).Whole);

        // Files are kept by their size: more of them than fit, and the first is read again.
        string folder = Path.Combine(Path.GetTempPath(), $"linkik-{Guid.NewGuid():N}");
        Directory.CreateDirectory(folder);
        try
        {
            string disk = Path.Combine(folder, "c0801e0001_top.mdl");
            File.WriteAllBytes(disk, bareFiles.Values.First());
            var one = new CharacterInput(801, bare.Skeletons, [new(disk, "c0801e0001_top.mdl")]);
            var few = new BodyReader(_ => null);
            few.Read(one);
            long size = few.Kept;
            // The same model under other attribute masks counts as another file.
            int fit = (int)(BodyReader.Most / size);
            for (int i = 1; i <= Math.Min(fit, 3000); i++) few.Read(one with { Models = [one.Models[0] with { Attributes = (uint)i }] });
            Check("crowd: a reader's files stay within their bytes", size > 10_000 && few.Kept <= BodyReader.Most && few.Kept > BodyReader.Most - 2 * size, $"{few.Kept / 1048576.0:F1} MB, {fit} files");
            int read = few.FilesRead;
            few.Read(one with { Models = [one.Models[0] with { Attributes = (uint)fit }] });
            bool stays = few.FilesRead == read;
            few.Read(one);
            Check("crowd: and the longest unused goes first", stays && few.FilesRead == read + 1);
            Check("crowd: a mod's file measures as the game's own", CrowdBench.Digest(few.Measure(one with { Models = [one.Models[0] with { Shapes = 1 }] }).Shape) == CrowdBench.Digest(few.Read(one).Shape()));
        }
        finally { Directory.Delete(folder, true); }

        // ---- The bones needed
        foreach (var some in new[] { measures, light })
        {
            var (all, needed) = Posed(some.Bones, some.Needed);
            Check("crowd: the bones needed are enough, to the bit", some.Needed.Length > 0 && some.Needed.Length < some.Bones.Length && Alike(some, all, needed), $"{some.Needed.Length} of {some.Bones.Length}");
            Check("crowd: and every one of them is", !some.Needed.Any(b => { float was = needed[b].M41; needed[b].M41 = float.NaN; bool alike = Alike(some, all, needed); needed[b].M41 = was; return alike; }));
        }
        var tip = light.Parts.Shaft!.Tip;
        var (posed, only) = Posed(light.Bones, BodyMeasures.NeededBy(tip));
        Check("crowd: one spot's bones are enough for it", tip.At(posed) == tip.At(only) && BodyMeasures.NeededBy(tip).Length == tip.BoneCount && !Alike(light, posed, only));

        // ---- The bones in the game's skeletons
        var skeletons = new[] { bare.Skeletons[0], new SkeletonInput([bare.Skeletons[0].Bones[^1], "j_kami_é"], [-1, 0], [new(new(9, 9, 9), Quaternion.Identity, Vector3.One), new(Vector3.UnitY, Quaternion.Identity, Vector3.One)]) };
        var bones = reader.Read(bare with { Skeletons = skeletons }).Bones;
        (int Partial, int Bone)[]? Find(Bone[] of, SkeletonInput[] there)
        {
            var finder = new BoneFinder();
            finder.Start(of);
            for (int p = 0; p < there.Length; p++)
                for (int b = 0; b < there[p].Bones.Length; b++)
                    if (!finder.Add(p, b, Encoding.UTF8.GetBytes(there[p].Bones[b]), there[p].Parents[b], there[p].Reference[b])) return null;
            return finder.Finish();
        }
        var map = Find(bones, skeletons);
        Check("crowd: a body's bones are found in its skeletons", map != null && map.Length == bones.Length && map.Index().All(m => skeletons[m.Item.Partial].Bones[m.Item.Bone] == bones[m.Index].Name) && map[^1] == (1, 1) && map[^2].Partial == 0);
        var moved = skeletons[0] with { Reference = [.. skeletons[0].Reference.Select((t, i) => i == 2 ? t with { At = t.At + new Vector3(0, .001f, 0) } : t)] };
        Check("crowd: and not in another's", Find(bones, [skeletons[0]]) == null && Find(bones, [moved, skeletons[1]]) == null && Find(bones, [skeletons[1], skeletons[0]]) == null &&
            Find(bones, [.. skeletons, new(["more"], [-1], [skeletons[0].Reference[0]])]) == null);

        // ---- Whom it looks at and reads
        var room = new Room();
        int releases = 0;
        BodyMeasures Measure(CharacterInput input)
        {
            Interlocked.Increment(ref room.Calls);
            if (input.Race == 13) throw new InvalidOperationException("bad luck");
            // 20 and up: files missing.
            return input.Race >= 20 && input.Race < 30 ? broken.Measure(whole) : new BodyReader(_ => null).Measure(whole with { Models = [], Race = input.Race });
        }
        using var crowd = new Crowd<Someone>(room, Measure, () => Interlocked.Increment(ref releases), 4);
        long now = 1_000_000;
        // Some frames of 16 ms, and what is being read is waited for.
        void Frames(int ms, params nint[] who)
        {
            for (int i = 0; i < ms; i += 16)
            {
                int asked = room.Looks;
                crowd.Update(who, now += 16);
                most = Math.Max(most, room.Looks - asked);
                SpinWait.SpinUntil(() => crowd.Finished, 5000);
            }
        }
        room.Guests[1] = new(1, 101, 5);
        room.Guests[2] = new(2, 102, 6);
        room.Guests[3] = new(3, 103, 5);
        crowd.Update([1, 2, 3], now);
        Check("crowd: somebody new isn't there yet", crowd.Find(1) is { Measures: null, Failure: null } && crowd.Find(4) == null && room.Looks == 1);
        Frames(64, 1, 2, 3);
        Check("crowd: nobody is read before their clothes settle", room.Copies.Count == 0 && room.Looks == 3);
        // By now all of them have.
        now += 200;
        Frames(400, 2, 1, 3);
        Check("crowd: whoever comes first is read first, and the same clothes once", room.Copies.SequenceEqual([2, 1]) && crowd.Find(1)!.Measures is { Race: 5 } five && crowd.Find(3)!.Measures == five && crowd.Find(2)!.Measures is { Race: 6 });
        Check("crowd: one look or copy a frame", most == 1, $"{most}");

        room.Guests[1] = room.Guests[1] with { Wears = 7 };
        Frames(1100, 1, 2, 3);
        Check("crowd: other clothes are read", crowd.Find(1)!.Measures is { Race: 7 } && room.Copies.Count == 3);
        room.Guests[1] = room.Guests[1] with { Wears = 5 };
        Frames(1100, 1, 2, 3);
        Check("crowd: changing back costs nothing", crowd.Find(1)!.Measures == crowd.Find(3)!.Measures && room.Copies.Count == 3);
        room.Guests[1] = room.Guests[1] with { RaceFile = "other.pbd" };
        var before = crowd.Find(1)!.Measures;
        Frames(1100, 1, 2, 3);
        Check("crowd: only a race file changing isn't noticed", crowd.Find(1)!.Measures == before);
        crowd.ReadAgain(1);
        Check("crowd: until it is told to read again, and then the old one stays till the new is there", crowd.Find(1)!.Measures == before);
        Frames(400, 1, 2, 3);
        Check("crowd: a race file makes them another's", crowd.Find(1)!.Measures is { Race: 5 } other && other != before && crowd.Find(3)!.Measures == before && room.Copies.Count == 4);

        // Clothes that never settle, and a redraw that isn't there for a while.
        for (int i = 0; i < 60; i++)
        {
            room.Guests[2] = room.Guests[2] with { Wears = 100u + (ulong)i, Drawn = 1000 + i };
            Frames(16, 1, 2, 3);
        }
        Check("crowd: clothes that keep changing start no reading", room.Copies.Count == 4 && crowd.Find(2)!.Measures is { Race: 6 });
        room.Guests[2] = room.Guests[2] with { Wears = 0, Drawn = 0 };
        Frames(600, 1, 2, 3);
        room.Guests[2] = room.Guests[2] with { Wears = 6, Drawn = 122 };
        Frames(32, 1, 2, 3);
        Check("crowd: a redraw is looked at right away", crowd.Find(2) is { Measures.Race: 6, LookAt: var next } && next > now && room.Copies.Count == 4);

        // The address goes to somebody else.
        room.Guests[2] = new(9, 122, 7);
        crowd.Update([1, 2, 3], now += 16);
        Check("crowd: somebody else at the same address starts over", crowd.Find(2) is not { Measures.Race: 6 });
        Frames(32, 1, 2, 3);
        Check("crowd: and is known by their clothes", crowd.Find(2)!.Measures is { Race: 7 } && room.Copies.Count == 4);
        room.Guests[2] = new(0xE0000000, 130, 6);
        Frames(32, 1, 2, 3);
        room.Guests[2] = new(0xE0000000, 131, 0);
        crowd.Update([1, 2, 3], now += 16);
        Check("crowd: of those without a number a redraw is somebody else", crowd.Find(2)!.Measures == null);

        // Gone, and back.
        room.Guests[2] = new(2, 140, 6);
        Frames(32, 1, 2, 3);
        var known = crowd.Find(2)!.Measures;
        Frames(1900, 1, 3);
        bool stayed = crowd.Find(2) != null;
        Frames(300, 1, 3);
        bool gone = crowd.Find(2) == null;
        Frames(32, 1, 2, 3);
        Check("crowd: somebody gone is forgotten, not what they wore", known != null && stayed && gone && crowd.Find(2)!.Measures == known && room.Copies.Count == 4);

        // Room for four. 6, 7 and 5 with a race file are there; 7 was seen longest ago.
        room.Guests[4] = new(4, 104, 8);
        Frames(500, 1, 2, 3, 4);
        room.Guests[4] = room.Guests[4] with { Wears = 9 };
        Frames(1100, 1, 2, 3, 4);
        Check("crowd: only so many stay known", crowd.Known == 4 && crowd.Find(4)!.Measures is { Race: 9 });
        int copies = room.Copies.Count;
        room.Guests[4] = room.Guests[4] with { Wears = 6 };
        Frames(1100, 1, 2, 3, 4);
        bool old = room.Copies.Count == copies;
        room.Guests[4] = room.Guests[4] with { Wears = 7 };
        Frames(1100, 1, 2, 3, 4);
        Check("crowd: and what nobody wore for longest goes first", old && room.Copies.Count == copies + 1);

        // What goes wrong.
        crowd.Update([], now += 5000);
        room.Guests[5] = new(5, 105, 13);
        Frames(500, 5);
        copies = room.Copies.Count;
        Check("crowd: a reading that throws says why", crowd.Find(5) is { Measures: null, Failure: "bad luck" });
        Frames(9000, 5);
        bool waited = room.Copies.Count == copies;
        Frames(60_000, 5);
        Check("crowd: and is tried three times more, ten seconds apart", waited && room.Copies.Count == copies + 3, $"{room.Copies.Count - copies}");
        room.Guests[5] = room.Guests[5] with { Wears = 20 };
        Frames(1100, 5);
        var partly = crowd.Find(5)!.Measures;
        Frames(12_000, 5);
        Check("crowd: another try that did no better changes nothing", partly is { Whole: false } && crowd.Find(5)!.Measures == partly && room.Copies.Count == copies + 5 && crowd.Find(5)!.Failure == null, $"{room.Copies.Count - copies}");
        room.Guests[5] = room.Guests[5] with { Wears = 40, Answered = false };
        Frames(1100, 5);
        var unsure = crowd.Find(5)!.Measures;
        room.Guests[5] = room.Guests[5] with { Answered = true };
        Frames(12_000, 5);
        Check("crowd: without Penumbra's answer it is used, and read again", unsure is { Race: 40 } && crowd.Find(5)!.Measures is { Race: 40 } sure && sure != unsure);
        copies = room.Copies.Count;
        crowd.Misfit(crowd.Find(5)!);
        Frames(200, 5);
        Check("crowd: bones that don't fit are read again", room.Copies.Count == copies + 1);
        // Two redrawn at once whose last skeleton comes late, over and over. Only one a frame is looked at.
        room.Guests[9] = new(9, 109, 42);
        Frames(1100, 5, 9);
        copies = room.Copies.Count;
        for (int i = 0; i < 6; i++)
        {
            room.Guests[5] = room.Guests[5] with { Drawn = 2000 + i, Wears = 41 };
            room.Guests[9] = room.Guests[9] with { Drawn = 3000 + i, Wears = 43 };
            for (int f = 0; f < 5; f++)
            {
                crowd.Update([5, 9], now += 16);
                crowd.Misfit(crowd.Find(5)!);
                crowd.Misfit(crowd.Find(9)!);
            }
            room.Guests[5] = room.Guests[5] with { Wears = 40 };
            room.Guests[9] = room.Guests[9] with { Wears = 42 };
            Frames(600, 5, 9);
        }
        Check("crowd: a skeleton that comes late in a redraw starts no reading", room.Copies.Count == copies && crowd.Find(5)!.Measures is { Race: 40 } && crowd.Find(9)!.Measures is { Race: 42 }, $"{room.Copies.Count - copies}");
        for (int i = 0; i < 40; i++)
        {
            crowd.Misfit(crowd.Find(5)!);
            Frames(32, 5);
        }
        int tries = room.Copies.Count - copies;
        room.Guests[5] = room.Guests[5] with { Drawn = 2100 };
        Frames(64, 5);
        crowd.Misfit(crowd.Find(5)!);
        Frames(64, 5);
        Check("crowd: bones that never fit are given up, until the next redraw", tries is > 0 and <= 3 && room.Copies.Count - copies == tries + 1, $"{tries}");

        // A mod's file replaced under its name.
        string mod = Path.Combine(Path.GetTempPath(), $"linkik-{Guid.NewGuid():N}.mdl");
        try
        {
            File.WriteAllBytes(mod, new byte[10]);
            room.Guests[7] = new(7, 107, 60, File: mod);
            room.Guests[8] = new(8, 108, 60, File: mod);
            Frames(1100, 7, 8);
            var first = crowd.Find(7)!.Measures;
            copies = room.Copies.Count;
            room.Guests[7] = room.Guests[7] with { Drawn = 117 };
            Frames(200, 7, 8);
            Check("crowd: a redraw in the same files reads nothing", first is { Race: 60 } && room.Copies.Count == copies);
            File.WriteAllBytes(mod, new byte[11]);
            room.Guests[7] = room.Guests[7] with { Drawn = 127 };
            Frames(200, 7, 8);
            Check("crowd: a file replaced in place is read at the next redraw, once for all", room.Copies.Count == copies + 1 && crowd.Find(7)!.Measures is { Race: 60 } second && second != first && crowd.Find(8)!.Measures == second);
            File.WriteAllBytes(mod, new byte[12]);
            crowd.Update([], now += 5000);
            Frames(300, 7);
            Check("crowd: and when somebody comes back", room.Copies.Count == copies + 2);
        }
        finally { File.Delete(mod); }

        // One with a try to make that isn't there doesn't keep the others from being read.
        room.Guests[5] = room.Guests[5] with { Wears = 21 };
        Frames(1100, 5);
        room.Guests[5] = room.Guests[5] with { Wears = 0 };
        room.Guests[6] = new(6, 106, 50);
        now += 20_000;
        Frames(700, 5, 6);
        Check("crowd: somebody not drawn holds nobody up", crowd.Find(6)!.Measures is { Race: 50 });

        // Frames without anything new.
        crowd.Update([5, 6], now += 16);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++) crowd.Update([5, 6], now += 16);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("crowd: a normal frame makes no garbage", bytes == 0, $"{bytes} B");
        Check("crowd: left alone the reader lets go of its buffers", SpinWait.SpinUntil(() => Volatile.Read(ref releases) > 0, 6000));
        room.Guests[6] = room.Guests[6] with { Wears = 51 };
        Frames(1100, 5, 6);
        Check("crowd: and starts again", crowd.Find(6)!.Measures is { Race: 51 });

        // On a full processor starting the thread took seconds, and the game waited for it.
        using var stop = new CancellationTokenSource();
        for (int i = 0; i < Environment.ProcessorCount * 2; i++) new Thread(() => { while (!stop.IsCancellationRequested) { } }) { IsBackground = true }.Start();
        var measurers = Enumerable.Range(0, 9).Select(_ => new Measurer(_ => null!, () => { })).ToArray();
        var starts = Array.ConvertAll(measurers, m =>
        {
            long start = System.Diagnostics.Stopwatch.GetTimestamp();
            m.Start(new(whole, [], 0));
            return System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        });
        stop.Cancel();
        Array.Sort(starts);
        Check("crowd: a full processor doesn't hold up who starts a reading", starts[4] < 1, $"{starts[4]:F3} ms, worst {starts[^1]:F1}");
        foreach (var m in measurers) m.Dispose();
    }

    static int most;
}
