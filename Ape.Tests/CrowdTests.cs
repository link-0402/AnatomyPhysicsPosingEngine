using Ape;
using System.Numerics;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Text;

// Measures without their body, the reading that is light enough for a crowd, and whom LiveCrowd looks at and reads. CrowdBench runs it on real people.
static class CrowdTests
{
    sealed class Someone : CrowdPerson
    {
        public readonly Ape.Game.LivePose Pose = new();
        internal override void PreparePose(BodyMeasures measures, OutfitMap map) => Pose.Fit(measures.Bones, map.Indices);
    }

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

    // Let the unused files go even when the compiler keeps locals alive until the end of the method.
    [MethodImpl(MethodImplOptions.NoInlining)]
    static void Fill(BodyReader reader, int fit)
    {
        for (int i = 1; i < fit; i++) reader.OpenModel(i.ToString());
        reader.OpenModel("1");
        reader.OpenModel(fit.ToString());
        reader.OpenModel((fit + 1).ToString());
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
            foreach (var ball in new[] { shape.Breast(left), shape.Butt(left), parts.Testicle(left) }.OfType<BodyBall>()) same &= ball.At(a) == ball.At(b);
        foreach (var ring in new[] { parts.Shaft, parts.Tail, parts.Ear(true), parts.Ear(false), parts.Tongue }.OfType<BodyTube>().SelectMany(t => t.Rings.Append(t.Root).OfType<BodyRing>())) same &= ring.At(a) == ring.At(b);
        foreach (var opening in new[] { parts.Front, parts.Rear }.OfType<BodyOpening>())
            same &= opening.HalfWidth(a, opening.Spot.At(a).At, Vector3.UnitY).Equals(opening.HalfWidth(b, opening.Spot.At(b).At, Vector3.UnitY));
        return same;
    }

    internal static (int Partial, int Bone)[]? Find(Bone[] of, SkeletonInput[] there)
    {
        var finder = new BoneFinder();
        finder.Start(of);
        for (int p = 0; p < there.Length; p++)
            for (int b = 0; b < there[p].Bones.Length; b++)
                if (!finder.Add(p, b, Encoding.UTF8.GetBytes(there[p].Bones[b]), there[p].Parents[b], there[p].Reference[b])) return null;
        return finder.Finish();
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
        var fresh = new BodyReader(files.GetValueOrDefault);
        fresh.Measure(whole);
        int decoded = fresh.FilesRead;
        GC.Collect();
        fresh.Measure(whole);
        Check("crowd: and keeps nothing it needn't", decoded > 0 && fresh.Kept == 0 && fresh.FilesRead == 2 * decoded);
        long made = GC.GetAllocatedBytesForCurrentThread();
        reader.Measure(whole);
        made = GC.GetAllocatedBytesForCurrentThread() - made;
        Check("crowd: a second one makes little garbage", made < 3 << 20, $"{made / 1048576.0:F1} MB");
        var inputForSkin = OutfitInput.From(whole);
        var buffers = new Scratch();
        var answer = reader.PrepareMeasures(new(1, 1), inputForSkin);
        answer.Read(Make.Measures, buffers);
        var skin = reader.Open(inputForSkin);
        answer = OutfitAnswer.Ready(new(1, 1), skin);
        made = GC.GetAllocatedBytesForCurrentThread();
        var shared = answer.Read(Make.Measures, buffers);
        made = GC.GetAllocatedBytesForCurrentThread() - made;
        Check("crowd: measuring an active skin uses the warm buffers", shared.Measures == skin.Measures && made < 3 << 20,
            $"{made / 1048576.0:F1} MB");
        var broken = new BodyReader(_ => throw new InvalidOperationException("no game"));
        Check("crowd: a light reading survives lost files too", broken.Measure(whole) is { Whole: false, Problems.Length: > 0 } && reader.Measure(bare).Whole);

        // Of the first three files, the caller still has 0 and the reader used 1 again. Only 2 needs another read.
        var fileBytes = bareFiles.Values.First();
        var few = new BodyReader(_ => fileBytes);
        var inUse = few.OpenModel("0");
        long size = few.Kept;
        int fit = (int)(BodyReader.Most / size);
        Fill(few, fit);
        GC.Collect();
        Check("crowd: a reader's files stay within their bytes", size > 10_000 && few.Kept == fit * size, $"{few.Kept / 1048576.0:F1} MB, {fit} files");
        int read = few.FilesRead;
        few.OpenModel("1");
        bool stays = few.FilesRead == read;
        few.OpenModel("2");
        Check("crowd: and the longest unused goes first", stays && few.FilesRead == read + 1);
        Check("crowd: a file still in use survives eviction", few.OpenModel("0") == inUse && few.FilesRead == read + 1 && few.Kept <= BodyReader.Most);

        string folder = Path.Combine(Path.GetTempPath(), $"ape-{Guid.NewGuid():N}");
        Directory.CreateDirectory(folder);
        try
        {
            string disk = Path.Combine(folder, "c0801e0001_top.mdl");
            File.WriteAllBytes(disk, fileBytes);
            var one = new CharacterInput(801, bare.Skeletons, [new(disk, "c0801e0001_top.mdl")]);
            Check("crowd: a mod's file measures as the game's own", CrowdBench.Digest(few.Measure(one).Shape) == CrowdBench.Digest(few.Read(one).Shape()));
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
        var map = Find(bones, skeletons);
        Check("crowd: a body's bones are found in its skeletons", map != null && map.Length == bones.Length && map.Index().All(m => skeletons[m.Item.Partial].Bones[m.Item.Bone] == bones[m.Index].Name) && map[^1] == (1, 1) && map[^2].Partial == 0);
        var moved = skeletons[0] with { Reference = [.. skeletons[0].Reference.Select((t, i) => i == 2 ? t with { At = t.At + new Vector3(0, .001f, 0) } : t)] };
        Check("crowd: and not in another's", Find(bones, [skeletons[0]]) == null && Find(bones, [moved, skeletons[1]]) == null && Find(bones, [skeletons[1], skeletons[0]]) == null &&
            Find(bones, [.. skeletons, new(["more"], [-1], [skeletons[0].Reference[0]])]) == null);
        var leaf = skeletons[1].Reference[1];
        bool Fits(BoneTransform end) => Find(bones, [skeletons[0], skeletons[1] with { Reference = [skeletons[1].Reference[0], end] }]) != null;
        Check("crowd: the last bone turning or growing at rest changes the skeleton even at the same place",
            !Fits(leaf with { Turn = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2) }) &&
            !Fits(leaf with { Scale = new(1, 1, 1.1f) }) && Fits(leaf with { Scale = new(1, 1, 1.00001f) }));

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
        string mod = Path.Combine(Path.GetTempPath(), $"ape-{Guid.NewGuid():N}.mdl");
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
        Surfaces(check);
        Outfits(check);
    }

    static int most;

    sealed class Wardrobe : IOutfitSource
    {
        public readonly Dictionary<nint, OutfitVersion> Versions = [];
        public readonly Dictionary<nint, OutfitAnswer> Answers = [];
        public int Requests;
        public bool AskedForHits;
        public OutfitVersion Current(nint character) => Versions.GetValueOrDefault(character);
        public OutfitAnswer Acquire(nint character, bool hits)
        {
            Requests++;
            AskedForHits = hits;
            return Answers.GetValueOrDefault(character);
        }

        public void Set(nint character, OutfitAnswer answer)
        {
            Versions[character] = answer.Version;
            Answers[character] = answer;
        }
    }

    static void Outfits(Action<string, bool, string> check)
    {
        void Check(string name, bool ok) => check("crowd outfits: " + name, ok, "");
        var (bare, files) = ShapeTests.Bare();
        var input = OutfitInput.From(bare);
        var room = new Room();
        var source = new Wardrobe();
        for (int i = 1; i <= 5; i++) room.Guests[i] = new((uint)i, 100 + i, 99);
        int frame = Environment.CurrentManagedThreadId;
        bool onFrame = false;
        using var started = new ManualResetEventSlim();
        using var resume = new ManualResetEventSlim(true);
        var reader = new BodyReader(path =>
        {
            onFrame |= Environment.CurrentManagedThreadId == frame;
            started.Set();
            if (!resume.Wait(10_000)) throw new TimeoutException();
            return files.GetValueOrDefault(path);
        });
        var outfit = Task.Run(() => reader.Open(input)).Result;
        int opened = reader.FilesRead;
        using var released = new ManualResetEventSlim();
        using var crowd = new Crowd<Someone>(room, reader.Measure, () => { reader.Release(); released.Set(); }, 10, reader.MeasureHits, source);
        long now = 100_000;
        void Update(params ReadOnlySpan<nint> who) => crowd.Update(who, now += 16);
        void Finish(params ReadOnlySpan<nint> who)
        {
            if (!SpinWait.SpinUntil(() => crowd.Finished, 10_000)) throw new TimeoutException();
            Update(who);
        }
        source.Versions[1] = new(1, 1);
        source.Answers[1] = OutfitAnswer.Pending;
        source.Set(2, OutfitAnswer.Ready(new(2, 2), outfit));
        Update(1, 2);
        now += 150;
        Update(1, 2);
        Finish(1, 2);
        Check("pending doesn't hold up the next person", crowd.Find(1) is { Failure: null, Measures: null } &&
            crowd.Find(2)!.Measures == outfit.Measures && !source.AskedForHits);
        int asks = source.Requests;
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 30; i++) Update(1, 2);
        bool quiet = GC.GetAllocatedBytesForCurrentThread() == bytes;
        Check("pending polls make no garbage and cost no retry", quiet && source.Requests > asks);
        source.Set(1, OutfitAnswer.Ready(new(1, 1), outfit));
        crowd.WantHits(1, now);
        Update(1, 2);
        Finish(1, 2);
        Check("ready gets both from the same binding without a ten second wait", source.AskedForHits &&
            crowd.Find(1) is { Measures: { } first, Hits: not null } && first == outfit.Measures);
        var a = crowd.Find(1)!.Pose;
        var b = crowd.Find(2)!.Pose;
        Check("two draws share the binding's map and have their own matrices",
            a.Map == outfit.Map!.Indices && b.Map == a.Map && a.Bones.Length == a.Map.Length && a.Bones != b.Bones);
        crowd.WantHits(2, now);
        Update(1, 2);
        Finish(1, 2);
        var hit = crowd.Find(2)!.Hits;
        Check("late hits reuse the outfit without another capture, file read or measure", hit != null &&
            crowd.Find(2)!.Measures == outfit.Measures && room.Copies.Count == 0 && room.Looks == 0 && reader.FilesRead == opened);
        now += 10_001;
        Update(1, 2);
        Check("the hit expires before the outfit", crowd.Find(2)!.Hits == null && crowd.Find(2)!.Measures == outfit.Measures);

        var empty = new BodyReader(files.GetValueOrDefault);
        source.Answers[2] = empty.PrepareMeasures(new(22, 2), input);
        crowd.WantHits(2, now);
        Update(2);
        Check("late hits for another draw report the mismatch without losing measures",
            crowd.Find(2) is { Hits: null, Failure: not null } mismatch && mismatch.Measures == outfit.Measures && !crowd.Reading);
        source.Answers[2] = OutfitAnswer.Pending;
        Update(2);
        Check("pending clears the mismatch from the last answer", crowd.Find(2) is { Failure: null, Hits: null });
        source.Answers[2] = empty.PrepareMeasures(new(2, 2), input);
        Update(2);
        Finish(2);
        Check("late hits after eviction can use a copy", crowd.Find(2) is { Hits: not null, Failure: null } again &&
            again.Measures == outfit.Measures && empty.FilesRead > 0);
        source.Set(2, OutfitAnswer.Ready(new(20, 2), outfit));
        asks = source.Requests;
        room.Guests[2] = new(2, 202, 99);
        Update(2);
        Check("the same clothes are ready on the first frame of a redraw", crowd.Find(2) is { Hits: not null } redrawn &&
            redrawn.Measures == outfit.Measures && redrawn.Pose != b && source.Requests == asks);
        crowd.ReadAgain(2);
        Update(2);
        Check("asking again keeps the measures and hits until replaced", crowd.Find(2) is { Hits: not null } waiting &&
            waiting.Measures == outfit.Measures && waiting.Map == outfit.Map);

        nint[] group = [10, 11, 12, 13, 14, 15, 16, 17, 18, 19];
        foreach (int i in group)
        {
            room.Guests[i] = new((uint)i, 100 + i, 99);
            source.Set(i, OutfitAnswer.Ready(new((ulong)i, 10), outfit));
        }
        Update(group);
        crowd.WantHits(19, now);
        now += 150;
        Update(group);
        Finish(group);
        Check("ten draws share one reading including the last one's hits", source.Requests == asks + 1 &&
            group.All(i => crowd.Find(i)!.Measures == outfit.Measures) && crowd.Find(19)!.Hits != null);
        crowd.Misfit(crowd.Find(10)!);
        Check("a map mismatch is reported only on the affected draw", crowd.Find(10)!.Failure != null &&
            crowd.Find(11)!.Failure == null);
        var rig = input.Copy();
        rig.Partials[0].Skeleton.Bones[0] = "other";
        room.Guests[21] = new(21, 121, 99);
        room.Guests[22] = new(22, 122, 99);
        source.Set(21, reader.PrepareMeasures(new(21, 10), rig));
        source.Set(22, reader.PrepareMeasures(new(22, 10), input with { Race = 101 }));
        Update(21, 22);
        Check("the same files on another skeleton or race cannot borrow a reading",
            crowd.Find(21)!.Measures == null && crowd.Find(22)!.Measures == null);
        now += 150;
        Update(21, 22);
        Finish(21, 22);
        Finish(21, 22);
        Check("each reading has the wearer's own bones and race", crowd.Find(21)!.Measures?.Bones[0].Name == "other" &&
            crowd.Find(22)!.Measures?.Race == 101 && crowd.Find(10)!.Measures == outfit.Measures);
        source.Set(10, OutfitAnswer.Ready(new(110, 10), outfit));
        Update(10);
        Check("a new draw clears a bad fit and still shares the reading",
            crowd.Find(10) is { Failure: null } renewed && renewed.Measures == outfit.Measures);
        source.Versions[19] = new(19, 11);
        source.Answers[19] = OutfitAnswer.Pending;
        Update(group);
        Check("different files on the same draw keep the old pose map and surface while waiting",
            crowd.Find(19) is { Hits: not null } changing && changing.Map == outfit.Map && changing.Measures == outfit.Measures);
        source.Versions[19] = new(119, 11);
        Update(group);
        Check("another draw at the same address cannot borrow those measures",
            crowd.Find(19) is { Measures: null, Map: null, Hits: null });

        source.Set(3, OutfitAnswer.Failed(new(3, 3), "unavailable"));
        Update(3);
        now += 150;
        Update(3);
        asks = source.Requests;
        now += 9000;
        Update(3);
        Check("failure gives a reason and waits to retry", source.Requests == asks && crowd.Find(3) is { Failure: "unavailable" });
        var light = input.Copy();
        source.Set(3, reader.PrepareMeasures(new(3, 3), light));
        light.Partials[0].Skeleton.Bones[0] = "changed";
        now += 1100;
        Update(3);
        Finish(3);
        Check("a copied request finds an active skin even if the caller changed the input", crowd.Find(3) is { Failure: null } third &&
            third.Measures == outfit.Measures && third.Pose.Map == outfit.Map.Indices);

        // Change a file on the same draw between completion and collection.
        source.Set(4, OutfitAnswer.Ready(new(4, 4), outfit));
        Update(4);
        now += 150;
        Update(4);
        int known = crowd.Known;
        reader.Invalidate(input.Slots[0].Model.File);
        var replacement = Task.Run(() => reader.Open(input)).Result;
        source.Versions[4] = new(4, 44);
        Finish(4);
        Check("a finished job for the previous files is refused",
            replacement != outfit && crowd.Find(4)!.Measures == null && !crowd.Reading && crowd.Known == known);
        now += 150;
        Update(4);
        Check("a mismatched answer explains why the crowd cannot read", crowd.Find(4)!.Failure?.Contains("version") == true);
        source.Set(4, OutfitAnswer.Ready(new(4, 44), replacement));
        Update(4);
        Finish(4);
        Check("the new files can publish without a retry delay", crowd.Find(4) is { Failure: null } fourth &&
            fourth.Measures == replacement.Measures);

        source.Set(5, reader.PrepareMeasures(new(5, 5), input with { Partials = [] }));
        Update(5);
        now += 150;
        Update(5);
        Finish(5);
        Check("a worker failure leaves no body", crowd.Find(5) is { Measures: null, Failure: not null });
        crowd.ReadAgain(5);
        reader.Forget();
        started.Reset();
        resume.Reset();
        source.Set(5, reader.PrepareMeasures(new(5, 5), input));
        Update(5);
        now += 150;
        Update(5);
        bool running = started.Wait(5000);
        known = crowd.Known;
        source.Versions[5] = source.Versions[5] with { Draw = 6 };
        Update(5);
        resume.Set();
        Finish(5);
        Check("a draw that changed during a reading leaves no result", running && !onFrame &&
            crowd.Find(5)!.Measures == null && crowd.Known == known);
        source.Set(5, reader.PrepareMeasures(new(6, 5), input));
        now += 150;
        Update(5);
        source.Set(5, OutfitAnswer.Ready(new(6, 5), replacement));
        Finish(5);
        Check("binding during a measure keeps its answer", crowd.Find(5)!.Measures != null && !crowd.Reading);
        source.Set(5, reader.PrepareMeasures(new(6, 5), input));
        Update(5);
        Check("evicting a binding keeps the measures", crowd.Find(5)!.Measures != null);
        var measured = crowd.Find(5)!;
        var kept = measured.Measures;
        Check("measuring alone keeps the pose map but no files, body or binding", kept != null && measured.Pose.Map != null &&
            reader.Kept == 0 && !Held(measured).Any(o => o is Outfit or CharacterBody or BoundMesh or Scratch or IKept or BodyReader));
        crowd.WantHits(5, now);
        Update(5);
        Finish(5);
        Check("late hits from the same copy keep the measures", measured.Measures == kept && measured.Hits != null && room.Copies.Count == 0);

        crowd.ReadAgain(5);
        reader.Forget();
        started.Reset();
        resume.Reset();
        released.Reset();
        Update(5);
        now += 150;
        Update(5);
        running = started.Wait(5000);
        crowd.Dispose();
        crowd.Dispose();
        resume.Set();
        Check("letting go during work drops its answer and releases the buffers", running && released.Wait(10_000) &&
            !crowd.Reading && crowd.Find(5) == null && crowd.Known == 0);
    }

    /// <summary>The surfaces to hit: only for whom they are asked, beside the measures or after them, and never of another body than the measures.</summary>
    static void Surfaces(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check(name, ok, detail);
        var (bare, files) = ShapeTests.Bare();
        var reader = new BodyReader(files.GetValueOrDefault);
        var surface = reader.MeasureHits(bare, true).Surface!;
        Check("crowd hits: a surface holds nothing of the body, the buffers or a file", !Held(surface).Any(o => o is CharacterBody or Scratch or IKept or BodyReader or SurfaceMesh or SurfaceSource or BodyMeasures or Delegate));

        var room = new Room();
        int plain = 0, both = 0, alone = 0;
        bool torn = true;
        // Which clothes a measure or a surface is of, without holding on to it. Any thread.
        var clothes = new ConditionalWeakTable<object, object>();
        int Of(object? made) => made != null && clothes.TryGetValue(made, out var worn) ? (int)worn : -1;
        BodyMeasures Measure(CharacterInput input)
        {
            plain++;
            var measures = reader.Measure(input.Race == 1101 ? bare with { Race = 1101 } : bare);
            clothes.Add(measures, (int)input.Race);
            return measures;
        }
        // Closed, whoever is being read takes a while.
        using var gate = new ManualResetEventSlim(true);
        var lacking = bare with { Models = [.. bare.Models, new("c0801e0099_dwn.mdl", "c0801e0099_dwn.mdl")] };
        // Clothes 13 can't be made a surface of, the surface of 20 is never whole, 21's only later, of 22 a file is missing, 30 come on another skeleton.
        HitReading Make(CharacterInput input, bool only)
        {
            if (only) alone++; else both++;
            gate.Wait(5000);
            if (input.Race == 13 && only) throw new InvalidOperationException("bad luck");
            var made = reader.MeasureHits(input.Race == 22 ? lacking : bare, only);
            if (made.Measures != null) clothes.Add(made.Measures, (int)input.Race);
            clothes.Add(made.Surface!, (int)input.Race);
            return input.Race switch
            {
                13 => made with { Surface = null, Failure = "bad luck" },
                20 => made with { Whole = false },
                21 => made with { Whole = !torn },
                30 => made with { Bones = [.. made.Bones.Select(b => b with { Reference = b.Reference * 1.001f })] },
                _ => made,
            };
        }
        using var crowd = new Crowd<Someone>(room, Measure, () => { }, 40, Make);
        long now = 1_000_000;
        nint[] ask = [];
        bool apart = false;
        void Frames(int ms, params nint[] who)
        {
            for (int i = 0; i < ms; i += 16)
            {
                crowd.Update(who, now += 16);
                foreach (nint one in ask) crowd.WantHits(one, now);
                if (gate.IsSet) SpinWait.SpinUntil(() => crowd.Finished, 5000);
                foreach (nint one in who)
                    if (crowd.Find(one) is { Hits: { } hits } person && Of(hits) != Of(person.Measures)) apart = true;
            }
        }
        (int, int, int) Read() => (plain, both, alone);

        room.Guests[1] = new(1, 101, 5);
        room.Guests[2] = new(2, 102, 6);
        Frames(12_000, 1, 2);
        Check("crowd hits: nobody asks and nothing is made", Read() == (2, 0, 0) && room.Copies.Count == 2 && crowd.Find(1) is { Hits: null, Measures: not null } && !Held(crowd).Any(o => o is HitSurface or Hittable));

        room.Guests[3] = new(3, 103, 7);
        ask = [3];
        Frames(1100, 1, 2, 3);
        Check("crowd hits: of somebody not measured both come of one reading", Read() == (2, 1, 0) && crowd.Find(3) is { Hits: { } first, Measures: { } } && first.Bones.Length > 0 && crowd.Find(1)!.Hits == null);

        ask = [3, 1];
        var measures = crowd.Find(1)!.Measures;
        Frames(64, 1, 2, 3);
        var hit = crowd.Find(1)!.Hits;
        Check("crowd hits: of somebody measured the surface alone, and the measures stay the same object", Read() == (2, 1, 1) && hit != null && crowd.Find(1)!.Measures == measures && crowd.Find(1)!.Failure == null && crowd.Find(2)!.Hits == null);

        room.Guests[4] = new(4, 104, 5);
        ask = [3, 1, 4];
        Frames(1100, 1, 2, 3, 4);
        Check("crowd hits: the same clothes have the same one", Read() == (2, 1, 1) && crowd.Find(4)!.Hits == hit && hit != null);
        Frames(12_000, 1, 2, 3, 4);
        Check("crowd hits: it stays while it is asked for", Read() == (2, 1, 1) && crowd.Find(1)!.Hits == hit);
        crowd.Update([1, 2, 3, 4], now += 16);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 500; i++)
        {
            crowd.Update([1, 2, 3, 4], now += 16);
            foreach (nint one in ask) crowd.WantHits(one, now);
        }
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("crowd hits: asking makes no garbage", bytes == 0, $"{bytes} B");

        // Two in the same clothes, of whom one goes on asking.
        ask = [4];
        Frames(9900, 1, 2, 3, 4);
        bool stays = crowd.Find(1)!.Hits == hit && crowd.Find(3)!.Hits != null;
        Frames(200, 1, 2, 3, 4);
        bool gone = crowd.Find(1)!.Hits == null && crowd.Find(3)!.Hits == null;
        Check("crowd hits: ten seconds after the last ask it is let go of, not before", stays && gone && crowd.Find(4)!.Hits == hit);
        ask = [];
        Frames(10_200, 1, 2, 3, 4);
        Check("crowd hits: and then nothing holds one any more", !Held(crowd).Any(o => o is HitSurface) && crowd.Find(1)!.Measures == measures && Read() == (2, 1, 1));
        ask = [1];
        Frames(64, 1, 2, 3, 4);
        Check("crowd hits: asked for again it is made again", Read() == (2, 1, 2) && crowd.Find(1)!.Hits is { } again && again != hit);

        // Other clothes, new ones and then known ones: the old surface goes with the old measures.
        var (old, worn) = (crowd.Find(1)!.Hits, crowd.Find(1)!.Measures);
        room.Guests[1] = room.Guests[1] with { Wears = 8, Drawn = 111 };
        crowd.Update([1, 2, 3, 4], now += 16);
        crowd.Update([1, 2, 3, 4], now += 16);
        Check("crowd hits: until other clothes are read both old ones stay", crowd.Find(1) is { Reading: null } between && between.Measures == worn && between.Hits == old && old != null);
        Frames(1100, 1, 2, 3, 4);
        Check("crowd hits: and both new ones come at once", Read() == (2, 2, 2) && crowd.Find(1) is { Hits: { } } changed && changed.Hits != old && Of(changed.Hits) == 8);
        room.Guests[1] = room.Guests[1] with { Wears = 6, Drawn = 121 };
        crowd.Update([1, 2, 3, 4], now += 16);
        crowd.Update([1, 2, 3, 4], now += 16);
        bool without = crowd.Find(1) is { Hits: null } known && Of(known.Measures) == 6;
        Frames(64, 1, 2, 3, 4);
        Check("crowd hits: known clothes have none until theirs is made", without && Read() == (2, 2, 3) && Of(crowd.Find(1)!.Hits) == 6);

        // Whoever isn't measured yet goes first, wherever they stand in the order.
        room.Guests[5] = new(5, 105, 9);
        ask = [];
        Frames(32, 2, 3, 4, 5);
        now += 200;
        crowd.WantHits(3, now);
        Frames(16, 3, 2, 4, 5);
        bool newcomer = room.Copies[^1] == 5 && plain == 3;
        Frames(32, 3, 2, 4, 5);
        Check("crowd hits: a first reading of somebody else goes before a surface alone", newcomer && room.Copies[^1] == 3 && Read() == (3, 2, 4) && crowd.Find(3)!.Hits != null);

        // What goes wrong.
        room.Guests[6] = new(6, 106, 13);
        Frames(1100, 6);
        var good = crowd.Find(6)!.Measures;
        int before = alone;
        ask = [6];
        Frames(9000, 6);
        bool once = alone == before + 1;
        Frames(60_000, 6);
        Check("crowd hits: one that fails is tried three times more, ten seconds apart, and says why", once && alone == before + 4 && crowd.Find(6) is { Hits: null, Failure: null, HitsFailure: "bad luck" } failing && failing.Measures == good, $"{alone - before}");
        room.Guests[6] = room.Guests[6] with { Drawn = 116 };
        Frames(1100, 6);
        Check("crowd hits: and once more after a redraw", alone == before + 5);
        var reads = Read();
        crowd.ReadAgain(6);
        Frames(1100, 6);
        Check("crowd hits: one that fails beside the measures doesn't cost them", both == reads.Item2 + 1 && plain == reads.Item1 && crowd.Find(6) is { Hits: null, HitsFailure: "bad luck", Failure: null, Measures: { } fresh } && fresh != good);

        room.Guests[7] = new(7, 107, 20);
        reads = Read();
        ask = [7];
        Frames(1100, 7);
        var partly = crowd.Find(7)!.Hits;
        Frames(60_000, 7);
        Check("crowd hits: one of a body not read whole will do meanwhile, and is tried three times more", partly != null && crowd.Find(7)!.Hits == partly && Read() == (reads.Item1, reads.Item2 + 1, reads.Item3 + 3), $"{reads} then {Read()}");
        reads = Read();
        Frames(60_000, 7);
        Check("crowd hits: but not for good", Read() == reads);
        // Its measures aren't whole either: every try is one for both.
        room.Guests[13] = new(13, 113, 22);
        ask = [13];
        Frames(1100, 13);
        (partly, measures) = (crowd.Find(13)!.Hits, crowd.Find(13)!.Measures);
        Frames(120_000, 13);
        Check("crowd hits: and beside measures that aren't whole no reading is made twice", partly != null && measures is { Whole: false } && crowd.Find(13) is { Hits: not null } lame && lame.Hits == partly && lame.Measures == measures &&
            Read() == (reads.Item1, reads.Item2 + 4, reads.Item3), $"{reads} then {Read()}");
        ask = [];
        room.Guests[8] = new(8, 108, 21);
        Frames(1100, 8);
        (measures, before) = (crowd.Find(8)!.Measures, alone);
        ask = [8];
        Frames(1100, 8);
        partly = crowd.Find(8)!.Hits;
        torn = false;
        Frames(60_000, 8);
        Check("crowd hits: until it is whole, and the measures are none the wiser", partly != null && alone == before + 2 && crowd.Find(8) is { Hits: { } whole } better && whole != partly && better.Measures == measures, $"{alone - before}");
        room.Guests[9] = new(9, 109, 30);
        ask = [];
        Frames(1100, 9);
        before = alone;
        ask = [9];
        Frames(60_000, 9);
        Check("crowd hits: a surface on other bones than the measures' is never handed out", alone == before + 4 && crowd.Find(9) is { Hits: null, Measures: not null });
        room.Guests[10] = new(10, 110, 1101);
        ask = [];
        Frames(1100, 10);
        before = alone;
        ask = [10];
        Frames(1100, 10);
        Check("crowd hits: nor is one looked for on a Lalafell", alone == before && crowd.Find(10) is { Hits: null, Measures: not null });

        // Somebody asked for who isn't drawn holds nobody up.
        room.Guests[2] = room.Guests[2] with { Wears = 5 };
        ask = [];
        Frames(12_000, 2);
        room.Guests[2] = room.Guests[2] with { Wears = 0 };
        room.Guests[11] = new(11, 111, 50);
        ask = [2];
        Frames(700, 2, 11);
        Check("crowd hits: somebody not drawn holds nobody up", crowd.Find(11)!.Measures != null && crowd.Find(2)!.Hits == null);

        // A mod's file replaced under its name between the measures and the surface.
        string mod = Path.Combine(Path.GetTempPath(), $"ape-{Guid.NewGuid():N}.mdl");
        try
        {
            File.WriteAllBytes(mod, new byte[10]);
            room.Guests[12] = new(12, 112, 60, File: mod);
            ask = [];
            Frames(1100, 12);
            measures = crowd.Find(12)!.Measures;
            File.WriteAllBytes(mod, new byte[11]);
            reads = Read();
            ask = [12];
            Frames(64, 12);
            Check("crowd hits: of files replaced since nothing is made but both anew", Read() == (reads.Item1, reads.Item2 + 1, reads.Item3) && crowd.Find(12) is { Hits: { } } anew && anew.Measures != measures);
            measures = crowd.Find(12)!.Measures;
            File.WriteAllBytes(mod, new byte[12]);
            room.Guests[12] = room.Guests[12] with { Drawn = 122 };
            Frames(200, 12);
            Check("crowd hits: and a file replaced later is still noticed at the next redraw", both == reads.Item2 + 2 && crowd.Find(12)!.Measures != measures && crowd.Find(12)!.Hits != null);
        }
        finally { File.Delete(mod); }

        // A skeleton that isn't there whole for a frame, and a redraw while somebody else is being read.
        foreach (bool asked in new[] { false, true })
        {
            nint one = asked ? 20 : 14, two = one + 1, newcomer2 = one + 2;
            room.Guests[one] = new((uint)one, 100 + one, 70 + (ulong)one);
            room.Guests[two] = new((uint)two, 100 + two, 70 + (ulong)one);
            room.Guests[newcomer2] = new((uint)newcomer2, 100 + newcomer2, 90 + (ulong)one);
            ask = asked ? [one, two, newcomer2] : [newcomer2];
            Frames(2000, one, two);
            measures = crowd.Find(one)!.Measures;
            gate.Reset();
            Frames(1200, one, two, newcomer2);
            bool busy = crowd.Reading && !crowd.Finished;
            crowd.Misfit(crowd.Find(one)!);
            room.Guests[two] = room.Guests[two] with { Drawn = 300 + two };
            Frames(1200, one, two, newcomer2);
            busy &= crowd.Reading && !crowd.Finished;
            gate.Set();
            Frames(1100, one, two, newcomer2);
            bool anew2 = crowd.Find(one)!.Measures is { } next && next != measures && !crowd.Find(one)!.Reading!.Stale;
            ask = [one, two];
            Frames(1100, one, two, newcomer2);
            Check($"crowd hits: a redraw doesn't lose a reading that is due{(asked ? ", asked for all along" : "")}", busy && anew2 && crowd.Find(one)!.Hits != null && crowd.Find(one)!.Hits == crowd.Find(two)!.Hits, $"busy {busy}, read anew {anew2}, surface {crowd.Find(one)!.Hits != null}");
        }
        room.Guests[24] = new(24, 124, 120);
        ask = [];
        Frames(1100, 24);
        for (int i = 0; i < 40; i++)
        {
            crowd.Misfit(crowd.Find(24)!);
            Frames(32, 24);
        }
        reads = Read();
        ask = [24];
        Frames(1100, 24);
        Check("crowd hits: bones given up on don't keep a surface away", crowd.Find(24)!.Hits != null && Read() == (reads.Item1, reads.Item2, reads.Item3 + 1), $"{reads} then {Read()}");

        // The person who asked to read again leaves. The other can still ask for hits, even during a reading.
        foreach (bool during in new[] { false, true })
        {
            nint refresh = during ? 26 : 25, other = during ? 25 : 26;
            room.Guests[25] = new(25, 125, during ? 126u : 125u);
            room.Guests[26] = new(26, 126, room.Guests[25].Wears);
            ask = [];
            Frames(1100, 25, 26);
            var shared = crowd.Find(refresh)!.Measures;
            bool together = shared != null && crowd.Find(other)!.Measures == shared;
            ask = [other];
            if (during) {
                gate.Reset();
                Frames(32, 25, 26);
                together &= crowd.Reading;
            }
            crowd.ReadAgain(refresh);
            gate.Set();
            Frames(1100, other);
            Check($"crowd hits: another wearer still gets the surface after a refresh (reading {during})",
                together && crowd.Find(other) is { Hits: not null, HitsFailure: null } wearer && wearer.Measures == shared);
            ask = [];
            Frames(11_000, other);
            Check("crowd hits: the surface of an uncached outfit also expires", crowd.Find(other)!.Reading!.Hits == null);
        }
        Check("crowd hits: never of other clothes than the measures, in any frame", !apart);
    }
}
