using Ape;
using Ape.Game;
using System.Numerics;
using static MadeFiles;

// The body reader on made-up files. ReaderCases runs it on real ones.
static class ReaderTests
{
    static readonly BoneTransform Still = new(default, Quaternion.Identity, Vector3.One);
    static BoneTransform Up(float y) => Still with { At = new(0, y, 0) };

    // A trunk of three bones 30 cm apart, a hand beside it, and a face that repeats the bone it hangs from.
    static readonly SkeletonInput Body = new(["n_root", "j_kosi", "j_sebo_c", "j_kao", "j_te_l", "my_ring_l"], [-1, 0, 1, 2, 2, 4],
        [Still, Up(.9f), Up(.3f), Up(.3f), Still with { At = new(.5f, 0, 0) }, Up(-.02f)]);
    static readonly SkeletonInput Face = new(["j_kao", "j_f_eye_l"], [-1, 0], [Up(9), Up(.05f)]);

    static (string, byte)[][] On(int count, string bone) => [.. Enumerable.Repeat(new[] { (bone, (byte)255) }, count)];

    /// <summary>A closed ball of outward triangles.</summary>
    static Mesh Ball(string material, Vector3 at, float radius, string bone)
    {
        var positions = new List<Vector3> { Vector3.UnitY, -Vector3.UnitY };
        const int rings = 11, around = 24;
        for (int r = 1; r <= rings; r++)
            for (int a = 0; a < around; a++)
            {
                var (s, c) = MathF.SinCos(MathF.PI * r / (rings + 1));
                var (x, z) = MathF.SinCos(MathF.Tau * a / around);
                positions.Add(new(x * s, c, z * s));
            }
        int At(int r, int a) => 2 + (r - 1) * around + a % around;
        var triangles = new List<int>();
        for (int a = 0; a < around; a++)
        {
            triangles.AddRange([0, At(1, a), At(1, a + 1), 1, At(rings, a + 1), At(rings, a)]);
            for (int r = 1; r < rings; r++)
                triangles.AddRange([At(r, a), At(r + 1, a), At(r + 1, a + 1), At(r, a), At(r + 1, a + 1), At(r, a + 1)]);
        }
        return new(material, [.. positions.Select(p => at + p * radius)], [.. positions], On(positions.Count, bone), [new([.. triangles])]);
    }

    static void Sharing(Action<string, bool, string> check, byte[] masked, byte[] old)
    {
        void Check(string name, bool ok) => check("reader: " + name, ok, "");
        const string top = "c0801e0001_top.mdl";
        var input = new CharacterInput(801, [Body, Face], [new("0", top, 3), new("0", top, 1, 1), new("0", top, 0)]);
        var one = input with { Models = [input.Models[0]] };
        int calls = 0;
        var reader = new BodyReader(key => { Interlocked.Increment(ref calls); return key == "0" ? masked : old; });
        var body = reader.Read(input);
        var model = reader.OpenModel("0");
        Check("one file in several slots keeps each mask and shape", body.Whole &&
            body.Meshes is [{ CornerCount: 6 }, { CornerCount: 3 }, { CornerCount: 3 } last] &&
            body.Rest[last.FirstVertex] == model.Meshes.Span[0].Positions.Span[4] &&
            reader.Measure(input).Whole && reader.MeasureHits(input, true).Whole && calls == 1 && reader.FilesRead == 1);
        var drawn = model.Draw(new(3, 0), null);
        var measured = model.Draw(new(3, 0), new Scratch());
        Check("a measuring has its own projection even while a full read is using the model",
            !drawn.Meshes[0].View.Triangles.Equals(measured.Meshes[0].View.Triangles) &&
            drawn.Meshes[0].View.Triangles.Span.SequenceEqual(measured.Meshes[0].View.Triangles.Span));
        Check("opaque keys are distinct and V5 can be opened beside a body", reader.OpenModel("1").Version == DecodedModel.V5 &&
            reader.OpenModel("0") == model && calls == 2 && new BodyReader(_ => old).OpenModel("0").Version == DecodedModel.V5);

        const string path = "chara/equipment/" + top;
        var game = reader.OpenModel(path);
        string alias = path.ToUpperInvariant().Replace('/', '\\');
        bool same = reader.OpenModel(alias) == game;
        reader.Invalidate(alias);
        Check("game paths share spelling and invalidation, other files stay", same && reader.OpenModel(path) != game &&
            reader.OpenModel("0") == model && calls == 4);

        int tries = 0;
        var retry = new BodyReader(_ => ++tries switch { 1 => null, 2 => masked[..8], _ => masked });
        Check("missing and broken files can be tried again", !retry.Read(one).Whole && !retry.Read(one).Whole &&
            retry.Read(one).Whole && tries == 3 && retry.FilesRead == 1);

        // Hold the first caller inside the delegate. The other callers must join before opening any bytes.
        using var started = new ManualResetEventSlim();
        using var resume = new ManualResetEventSlim();
        var limit = TimeSpan.FromSeconds(15);
        int opens = 0;
        var together = new BodyReader(key =>
        {
            if (key != "0") return old;
            Interlocked.Increment(ref opens);
            started.Set();
            if (!resume.Wait(limit)) throw new TimeoutException();
            return masked;
        });
        var measuring = Task.Run(() => together.Measure(input));
        if (!started.Wait(limit)) throw new TimeoutException();
        using var ready = new CountdownEvent(4);
        var callers = Enumerable.Range(0, ready.InitialCount).Select(_ => Task.Factory.StartNew(() =>
        {
            ready.Signal();
            return together.OpenModel("0");
        }, TaskCreationOptions.LongRunning)).ToArray();
        try
        {
            if (!ready.Wait(limit)) throw new TimeoutException();
            Check("a different file can finish first", together.OpenModel("1").Version == DecodedModel.V5 && !measuring.IsCompleted);
        }
        finally { resume.Set(); }
        Task.WaitAll(callers);
        var shared = callers[0].Result;
        Check("simultaneous opens and a measuring read and decode once", measuring.Result.Whole && opens == 1 &&
            together.FilesRead == 2 && callers.All(t => t.Result == shared));
        together.Measure(one with { Models = [new("2", top)] });
        together.Release();
        Check("a shared model outlives the measuring buffers", together.OpenModel("0") == shared &&
            shared.Meshes.Span[0].Weights.Span.SequenceEqual(model.Meshes.Span[0].Weights.Span) &&
            shared.Meshes.Span[0].View().Corners.Span.SequenceEqual([2, 0, 1, 0, 2, 3]));

        foreach (bool all in new[] { false, true })
        {
            started.Reset();
            resume.Reset();
            int reads = 0;
            var changing = new BodyReader(_ =>
            {
                if (Interlocked.Increment(ref reads) != 1) return masked;
                started.Set();
                if (!resume.Wait(limit)) throw new TimeoutException();
                return old;
            });
            var first = Task.Run(() => changing.Read(one));
            if (!started.Wait(limit)) throw new TimeoutException();
            if (all) changing.Forget();
            else changing.Invalidate("0");
            DecodedModel replacement;
            try { replacement = changing.OpenModel("0"); }
            finally { resume.Set(); }
            Check($"a late read after {(all ? "Forget" : "Invalidate")} uses the replacement immediately",
                first.Result is { Whole: true, Meshes: [{ CornerCount: 6 }, { CornerCount: 3 }] } && replacement.Version == DecodedModel.V6 &&
                changing.OpenModel("0") == replacement && reads == 2);
        }

        int attempts = 0;
        BodyReader changingOften = null!;
        changingOften = new BodyReader(key =>
        {
            if (++attempts <= 3) changingOften.Invalidate(key);
            return attempts == 2 ? masked[..8] : masked;
        });
        var missed = changingOften.Read(one);
        Check("a file that keeps changing has a retry limit and can be read later",
            !missed.Whole && missed.Problems.Single().Contains("changed") && attempts == 3 && changingOften.Read(one).Whole && attempts == 4);
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    static (BodyMeasures, WeakReference, WeakReference) KeepMeasures(BodyReader reader, OutfitInput input)
    {
        var outfit = reader.Open(input);
        return (outfit.Measures, new(outfit), new(outfit.Slots.Span[0].Meshes.Span[0]));
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    static WeakReference Inspect(Outfit outfit)
    {
        var body = outfit.Body;
        if (body != outfit.Body || body.Shape() != outfit.Measures.Shape || body.Parts() != outfit.Measures.Parts)
            throw new InvalidOperationException("The inspector measured the same outfit again.");
        return new(body);
    }

    static void Binding(Action<string, bool, string> check, byte[] masked, byte[] old)
    {
        void Check(string name, bool ok) => check("outfit: " + name, ok, "");
        const string top = "c0801e0001_top.mdl";
        var shirt = new ModelInput("0", top, 3);
        var input = new OutfitInput(801, [new(0, Body), new(3, Face)], [
            new(4, shirt), new(7, shirt with { Attributes = 1, Shapes = 1 }), new(8, shirt),
            new(9, new("hidden", top, Hidden: true)), new(10, new("1", top, 2))]);
        int calls = 0;
        var reader = new BodyReader(key => { Interlocked.Increment(ref calls); return key == "0" ? masked : old; });
        var opened = new Outfit[6];
        Parallel.For(0, opened.Length, i => opened[i] = reader.Open(input.Copy()));
        var outfit = opened[0];
        var slots = outfit.Slots.Span;
        Check("simultaneous jobs share one binding, with a gap in the partials", opened.All(o => o == outfit) &&
            outfit.Input.Partials[1].Ordinal == 3 && calls == 2 && reader.FilesRead == 2);
        var first = slots[0].Meshes.Span[0];
        var second = slots[1].Meshes.Span[0];
        Check("one file in order, different shapes and a hidden slot", slots is [{ Slot: 4 }, { Slot: 7 }, { Slot: 8 },
            { Slot: 9, Model: null, Meshes.IsEmpty: true }, { Slot: 10 }] && slots[0].Model == slots[1].Model &&
            slots[2].Meshes.Span[0] == first && second.Source == first.Source && slots[1].Meshes.Span[1].Drawn.Hidden &&
            first.Drawn.OriginalVertices.Span.SequenceEqual([0, 1, 2, 3]) && second.Drawn.OriginalVertices.Span.SequenceEqual([0, 1, 4]) &&
            second.Vertices.Span[2].Rest == first.Source.Positions.Span[4]);
        var oldCloth = slots[4].Meshes.Span[1];
        Check("V5 keeps its material, parts and original vertices", oldCloth.Source.Material == "布" &&
            oldCloth.Source.Parts.Span[oldCloth.Drawn.FirstPart.Span[0]].Attributes == 2 &&
            slots[4].Model!.Attributes.Span[1] == "裾" && oldCloth.Drawn.OriginalVertices.Span.SequenceEqual([0, 2, 3]));
        var blend = first.Vertices.Span[1];
        var holds = first.Influences.Span.Slice(blend.FirstInfluence, blend.Count);
        Check("the missing eighth bone leaves seven in order", holds.Length == 7 &&
            holds[0] == new BoundInfluence(1, 0, 65f / 245) && holds[6] == new BoundInfluence(6, 6, 15f / 245) &&
            first.Vertices.Span[2].FirstInfluence == blend.FirstInfluence + 7);
        Check("rigid has no weights but the body gives it the root", slots[0].Meshes.Span[1].Influences.IsEmpty &&
            outfit.Body.SkinWeights[outfit.Body.Meshes[1].FirstVertex * CharacterBody.Slots] == 255);
        var ready = OutfitAnswer.Ready(new(1, 1), outfit);
        var buffers = new Scratch();
        var late = ready.Read(Make.Hits, buffers);
        var together = ready.Read(Make.Both, buffers);
        Check("late hits and measures use the same body", late.Measures == null && late.Surface != null &&
            late.Bones == outfit.Body.Bones && together.Measures == outfit.Measures && outfit.Measures.Shape == outfit.Body.Shape() &&
            outfit.Measures.Parts == outfit.Body.Parts() && calls == 2);

        var changed = input.Copy();
        changed.Partials[1] = new(2, Face);
        var reordered = input with { Slots = [.. input.Slots.Reverse()] };
        var switched = input.Copy();
        switched.Slots[1] = new(7, shirt);
        ulong Content(OutfitInput one) => reader.PrepareMeasures(new(2, 0), one).Version.Content;
        var content = OutfitAnswer.Ready(new(1, 0), outfit).Version.Content;
        Check("copies share content across draws, binding and eviction", content != 0 && content == Content(input.Copy()) &&
            content != OutfitAnswer.Ready(new(1, 1), outfit).Version.Content);
        var parent = input.Copy();
        parent.Partials[0].Skeleton.Parents[2] = 0;
        var reference = input.Copy();
        reference.Partials[0].Skeleton.Reference[2] = Up(.4f);
        Check("ordinals, parents and local references enter the content",
            Content(changed) != content && Content(parent) != content && Content(reference) != content);
        var hidden = input.Copy();
        hidden.Slots[3] = new(9, hidden.Slots[3].Model with { Hidden = false });
        Check("slots, masks, hidden gear and the race file enter the content", Content(reordered) != content &&
            Content(switched) != content && Content(hidden) != content && Content(input with { RaceFile = "other" }) != content);
        Check("ordinals, order and masks enter the revision", reader.Open(changed) != outfit && reader.Open(reordered) != outfit &&
            reader.Open(switched) != outfit && reader.Open(input) == outfit);
        reader.Invalidate("0");
        var newer = reader.Open(input);
        Check("a replaced file leaves the old binding intact", newer.Revision != outfit.Revision &&
            newer.Slots.Span[0].Model != slots[0].Model && newer.Slots.Span[4].Model == slots[4].Model &&
            first == outfit.Slots.Span[0].Meshes.Span[0] && calls == 3);

        var separate = new BodyReader(_ => masked);
        var one = input with { Slots = [input.Slots[0]] };
        var (measures, previous, mesh) = KeepMeasures(separate, one);
        GC.Collect();
        Check("keeping measures lets the binding go and the file can be used again",
            !previous.IsAlive && !mesh.IsAlive && separate.Open(one).Measures != measures && separate.FilesRead == 1);

        // A turned child of a scaled bone must not shear. Its extra chain repeats the parent in another place.
        var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2);
        var main = new SkeletonInput(["root", "joint"], [-1, 0], [
            new(new(1, 2, 3), Quaternion.Identity, new(2, 3, 4)), new(Vector3.UnitY, turn, Vector3.One)]);
        var extra = new SkeletonInput(["joint", "end"], [-1, 0], [Up(9), Still with { At = Vector3.UnitX }]);
        var rig = new OutfitInput(801, [new(0, main), new(2, extra)], [new(1, new("piece", null), 101)]);
        var file = Model([], new Mesh("cloth", [Vector3.One, Vector3.UnitX, Vector3.UnitY, Vector3.Zero],
            [Vector3.One, Vector3.One, Vector3.One, Vector3.One],
            [[("root", 255)], [("end", 255)], [("gone", 50), ("joint", 205)], [("gone", 255)]],
            [new([0, 1, 2, 0, 1, 3])]));
        var races = Races((101, -1, []), (201, 0, [("root", Matrix4x4.CreateScale(2, 1, 1)), ("end", Matrix4x4.CreateScale(3))]),
            (801, 1, [("root", Matrix4x4.CreateTranslation(0, 1, 0))]));
        var other = new BodyReader(key => key == "piece" ? file : races);
        var worn = other.Open(rig);
        extra.Reference[1] = Up(8);
        var bound = worn.Slots.Span[0].Meshes.Span[0];
        Check("the primary joint anchors the extra chain before scale and turn", worn.Bones.Length == 3 &&
            worn.Bones.Span[2].Parent == 1 && Vector3.Distance(worn.Rest.Span[2].At, new(1, 7, 3)) < 1e-5f &&
            worn.Rest.Span[2].Scale == new Vector3(2, 3, 4) && worn.Bones.Span[2].Reference.Translation == new Vector3(1, 9, 0));
        Check("the race steps move the point and normal, leaving an ancestor-only bone still",
            bound.Vertices.Span[0].Rest == new Vector3(2, 2, 1) && bound.Vertices.Span[1].Rest == Vector3.UnitX &&
            Vector3.Distance(bound.Vertices.Span[0].Normal, Vector3.Normalize(new(2, 1, 1))) < 1e-5f);
        Check("a missing first influence keeps the second, a missing last bone drops the triangle",
            bound.Influences.Span[2] == new BoundInfluence(1, 1, 1) && bound.Vertices.Span[3].Count == 0 &&
            worn.Body.Corners.SequenceEqual([0, 1, 2]) && worn.Body.Problems.Any(p => p.Contains("gone")));
        var low = other.Open(rig with { Slots = [new(1, new("piece", "c0101b0003_top.mdl"))] });
        Check("b0003 has reshaped points but contributes no triangles or missing bones to the body",
            low.Slots.Span[0].Meshes.Span is [var points] && points.Vertices.Span[0] == bound.Vertices.Span[0] &&
            points.Influences.Span.SequenceEqual(bound.Influences.Span) && low.Body.Meshes.Length == 0 &&
            low.Body.Problems.Length == 0);
        var both = other.Open(rig with { Slots = [low.Input.Slots[0], new(2, new("piece", "c0101e0001_top.mdl"))] });
        Check("a visible slot sharing the low-poly file keeps its triangles and diagnostics",
            both.Slots.Span[0].Meshes.Span[0] == both.Slots.Span[1].Meshes.Span[0] &&
            both.Body.Corners.SequenceEqual(worn.Body.Corners) && both.Body.Problems.SequenceEqual(worn.Body.Problems));
        var different = other.Open(rig);
        var inspected = Inspect(different);
        var kept = different.Measures;
        var meshBefore = different.Slots.Span[0].Meshes.Span[0];
        GC.Collect();
        Check("the binding can outlive the projection and measurements survive another inspection",
            !inspected.IsAlive && different.Body.Shape() == kept.Shape && different.Body.Parts() == kept.Parts &&
            different.Body.Problems.SequenceEqual(kept.Problems) && different.Slots.Span[0].Meshes.Span[0] == meshBefore);
        other.Invalidate(RaceDeformer.GamePath);
        Check("a changed reference or race file needs another outfit", different != worn && different.Rest.Span[2] != worn.Rest.Span[2] &&
            other.Open(rig) != different && worn.Input.Partials[1].Skeleton.Reference[1].At == Vector3.UnitX);
    }

    static void Capture(Action<string, bool, string> check, byte[] masked)
    {
        void Check(string name, bool ok) => check("capture: " + name, ok, "");
        static DrawScan Scan(bool copy = false, bool human = true, int character = 1, int drawn = 2,
            int face = 3, int handle = 4, uint flags = 0, uint shapes = 1)
        {
            var scan = new DrawScan(human ? (ushort)801 : (ushort)0, human, copy);
            if (character != 0) scan.Owner(character, 201, 0xE0000000, drawn, 5);
            scan.Slot(1, 1, 1, default, 0, 0, 0);
            scan.Slot(4, 2, handle, "0"u8, 3, 0, 1);
            scan.Slot(7, 3, handle, "0"u8, 1, shapes, 1);
            scan.Slot(9, 4, 6, "hidden"u8, 2, 0, flags);
            scan.Slot(10, 5, handle, "0"u8, 1, 0, 0);
            scan.Partial(0, new(7, Body.Bones.Length, 8), 9, "body"u8, copy ? Body : null);
            scan.Partial(1, default, 0, default, null);
            scan.Partial(2, new(face, Face.Bones.Length, 10), 11, "face"u8, copy ? Face : null);
            return scan;
        }

        var empty = new DrawScan(801, true, true);
        empty.Slot(0, 1, 1, "0"u8, 1, 0, 1);
        empty.Partial(0, default, 0, default, null);
        empty.Partial(1, new(1, 2, 1), 1, "face"u8, Face);
        Check("a face without the body isn't ready", empty.Signature == 0 && empty.Snapshot() == null);
        var draw = Scan(true).Snapshot()!;
        Check("a missing partial keeps its place and two slots keep their masks", draw.Signature == Scan().Signature &&
            draw.Partials is [{ Ordinal: 0 }, { Ordinal: 2 }] && draw.Slots is
            [{ Slot: 4, File: "0", Attributes: 3 }, { Slot: 7, File: "0", Attributes: 1, Shapes: 1 },
             { Slot: 9, Hidden: true }, { Slot: 10, Hidden: false }]);
        Check("only human gear has the hidden bit", Scan(true, false).Snapshot() is { Race: 0 } minion &&
            minion.Slots.All(s => !s.Hidden) && Scan(flags: 1).Signature != draw.Signature);
        Check("the editors' signature still goes by files alone", Scan(character: 0).Signature == 0x0841A9DCC979318A &&
            Scan(character: 0, drawn: 10, face: 20, handle: 30).Signature == 0x0841A9DCC979318A);

        var reader = new BodyReader(key => key == "0" ? masked : throw new Exception("Hidden file opened."));
        var input = new OutfitInput(draw.Race, draw.Partials, Array.ConvertAll(draw.Slots, s => new ModelSlot(s.Slot,
            new(s.File, "c0801e0001_top.mdl", s.Attributes, s.Shapes, s.Hidden))));
        var outfit = reader.Open(input);
        var pose = new LivePose(outfit, draw);
        Check("gear another piece hides has no geometry", outfit.Slots.Span[2] is { Model: null, Meshes.IsEmpty: true } &&
            outfit.Body.Whole && reader.FilesRead == 1);
        Check("the first anchor wins and the eye uses partial two", pose.Bones.Length == 7 &&
            pose.Map is [_, _, _, (0, 3), _, _, (2, 1)]);
        var copy = Scan(true, character: 20).Snapshot()!;
        var other = new LivePose(outfit, copy);
        bool Animated(ulong current) => pose.Matches(outfit, current, true, 0);
        Check("a prepared pose skips the first animated frame and starts over after a gap",
            !Animated(draw.Signature) && Animated(draw.Signature) && !Animated(0) && !Animated(draw.Signature) && Animated(draw.Signature));
        Check("each draw waits for its own animation", !other.Matches(outfit, copy.Signature, true, 0));
        var waiting = new LivePose(outfit, draw);
        bool WithoutControls(long now) => waiting.Matches(outfit, draw.Signature, false, now);
        Check("a readable pose without controls is accepted after a second",
            !WithoutControls(10) && !WithoutControls(1009) && WithoutControls(1010));
        Check("a missing pose or another draw starts the wait again",
            !waiting.Ready(0, false, 2010) && !WithoutControls(2011) && !waiting.Ready(copy.Signature, false, 3011) &&
            !waiting.Ready(copy.Signature, false, 4010) && waiting.Ready(copy.Signature, false, 4011));
        Check("controls arriving during the wait still skip their first frame",
            !WithoutControls(4100) && !waiting.Matches(outfit, draw.Signature, true, 4150) &&
            waiting.Matches(outfit, draw.Signature, true, 4160));
        Check("group pose copies share an outfit but their poses are separate", Animated(draw.Signature) &&
            !Animated(copy.Signature) && other.Matches(outfit, copy.Signature, true, 0) && other.Bones != pose.Bones);
        Check("a redraw, a new handle, a mask or a replaced partial rejects the old pose",
            !Animated(Scan(drawn: 20).Signature) && !Animated(Scan(handle: 20).Signature) &&
            !Animated(Scan(shapes: 0).Signature) && !Animated(Scan(face: 20).Signature));
        bool Refused(DrawSnapshot snapshot)
        {
            try { _ = new LivePose(outfit, snapshot); return false; }
            catch (ArgumentException) { return true; }
        }
        var changed = Face with { Reference = [Up(9), Up(.05f) with { Scale = new(1, 2, 1) }] };
        Check("a different ordinal, reference or slot cannot prepare the same outfit",
            Refused(draw with { Partials = [new(0, Body), new(1, Face)] }) &&
            Refused(draw with { Partials = [new(0, Body), new(2, changed)] }) && Refused(Scan(true, flags: 1).Snapshot()!));
        reader.Invalidate("0");
        Check("a replacement binding needs its own map", !Animated(draw.Signature) &&
            Animated(draw.Signature) && !pose.Matches(reader.Open(input), draw.Signature, true, 0));
        var extra = new SkeletonInput(["耳"], [-1], [Still]);
        Check("a changed name, parent or local reference fails even with the same bone count",
            LivePose.SameBone(extra, 0, "耳"u8, -1, Still) && !LivePose.SameBone(extra, 0, "目"u8, -1, Still) &&
            !LivePose.SameBone(Face, 1, "j_f_eye_l"u8, -1, Up(.05f)) &&
            !LivePose.SameBone(Face, 1, "j_f_eye_l"u8, 0, changed.Reference[1]));
        // The rejected face above stops before the ASCII name comparison. Warm the complete successful path.
        bool Prepared() => Animated(Scan().Signature) && LivePose.SameBone(extra, 0, "耳"u8, -1, Still) &&
            LivePose.SameBone(Face, 1, "j_f_eye_l"u8, 0, Up(.05f));
        bool good = Prepared();
        long start = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++)
            good &= Prepared();
        long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
        Check("the prepared draw and both bone names match every frame", good);
        check("capture: checking a prepared draw each frame allocates nothing", bytes == 0, $"{bytes} B in 1000 frames");
    }

    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check(name, ok, detail);
        static bool Near(Vector3 a, Vector3 b, float tolerance = 1e-4f) => Vector3.Distance(a, b) <= tolerance;

        // ---- Model files
        Vector3[] square = [new(0, 1, 0), new(.01f, 1, 0), new(.01f, 1.01f, 0), new(0, 1.01f, 0), new(0, 2, .5f)];
        var normals = Enumerable.Repeat(Vector3.UnitZ, 5).ToArray();
        (string, byte)[][] blends = [[("j_kosi", 255)], [("j_kosi", 128), ("j_sebo_c", 127)], [("j_sebo_c", 255)], [("j_te_l", 255)], [("j_kosi", 255)]];
        byte[] flat = Model(["atr_a", "atr_b"], new Mesh("/mt_c0201b0001_a.mtrl", square, normals, blends,
            [new([0, 1, 2]), new([0, 2, 3], 2)], [[(2, 4)]]), new Mesh("/mt_c0201e0001_top_a.mtrl", square, normals, blends, [new([2, 1, 0])], WeightType: 17));
        var all = DrawnModel.Read(flat, uint.MaxValue, 0);
        Check("reader: a model's vertices, weights and triangles", all.Meshes.Length == 2 && all.Meshes[0].Positions.SequenceEqual(square) &&
            all.Meshes[0].Triangles.SequenceEqual([0, 1, 2, 0, 2, 3]) && all.Meshes[0].Normals.All(n => Near(n, Vector3.UnitZ)) &&
            all.Meshes[0].Slots == 4 && all.Bones[all.Meshes[0].Bones[5]] == "j_sebo_c" && all.Meshes[0].Weights[5] == 127 &&
            all.Meshes[0].Bones[1] == -1);
        Check("reader: eight bones a vertex, and each mesh's material", all.Meshes[1].Slots == 8 && all.Meshes[1].Weights[9] == 127 &&
            all.Meshes[1].Material == "/mt_c0201e0001_top_a.mtrl" && all.Meshes[1].Triangles.SequenceEqual([2, 1, 0]));
        Check("reader: a part whose attribute is off isn't drawn", DrawnModel.Read(flat, 1, 0).Meshes[0].Triangles.SequenceEqual([0, 1, 2]));
        Check("reader: an enabled shape swaps its vertex", DrawnModel.Read(flat, uint.MaxValue, 1).Meshes[0].Triangles.SequenceEqual([0, 1, 4, 0, 2, 3]));

        // The real outfits have no shapes on. Here a shape replaces one use of a shared vertex.
        // A missing bone leaves seven shares to round.
        (string, byte)[] eight = [("j_kosi", 65), ("j_te_l", 50), ("j_sebo_c", 40), ("j_kao", 30),
            ("n_root", 25), ("my_ring_l", 20), ("j_f_eye_l", 15), ("gone", 10)];
        var masked = Model(["atr_a", "atr_b"],
            new Mesh("/mt_c0801b0001_a.mtrl", square, [.. Enumerable.Repeat(new Vector3(1, 2, -3), 5)],
                [blends[0], eight, blends[2], blends[3], blends[4]], [new([2, 0, 1], 1), new([0, 2, 3], 2)], [[(0, 4)]], WeightType: 17),
            new Mesh("/mt_c0801e0001_top_a.mtrl", square, normals, [], [new([3, 1, 2], 2)], Rigid: true));
        byte[] damaged = [.. masked];
        damaged[68 + 136 + 2] = 255; // Unknown position type in the hidden mesh's declaration.
        const string top = "c0801e0001_top.mdl";
        ReaderReference.Check(check, "masks and shapes", new(801, [Body, Face],
            [new("0", top, 3), new("0", top, 1, 1), new("0", top, 0), new("1", top, 1, 1)]),
            file => file == "0" ? masked : damaged, 0xE7ACAF3B46E63569, 0xC951E24266035A47, 0xBD78BF5B4FEAE3B2, 0x78F9374E136C578F);

        var shape = ShapeTests.Bare();
        ReaderReference.Check(check, "shape", shape.Input, file => shape.Files[file],
            0x3D57D8F396F0C0B7, 0x5C48DE9EC4C27FC3, 0x7AAB01BAED933EBF, 0x46FD241B57F5F1AC);
        var details = PartsTests.Everything();
        ReaderReference.Check(check, "parts", details.Input, file => details.Files[file],
            0xB1FF913B482B5CF8, 0x0C96975C1986EDB7, 0xE20E7F7FB1C6F9EF, 0x06645D292DFE7F44);

        var partial = new BodyReader(_ => damaged).Read(new(801, [Body, Face], [new("0", top, 3)]));
        Check("reader: a broken visible mesh is reported and the other one stands", !partial.Whole &&
            partial.Problems.Any(p => p.Contains("255")) && partial.Meshes is [{ CornerCount: 6 }]);

        var rigid = new Mesh("metal", square, normals, On(5, "j_te_l"), [new([0, 1, 2])], Rigid: true);
        var cloth = new Mesh("布", square, normals, [eight, eight, eight, eight, eight],
            [new([2, 0, 1], 3), new([0, 2, 3], 2)], [[(0, 3), (2, 9), (33, 1)], [(0, 4)]], WeightType: 17);
        string[] labels = ["atr_a", "裾"];
        byte[] old = Model(true, labels, rigid, cloth);
        Sharing(check, masked, old);
        Binding(check, masked, old);
        Capture(check, masked);
        string refused = "";
        try { DrawnModel.Read(old, 1, 0); } catch (NotSupportedException e) { refused = e.Message; }
        var oldBody = new BodyReader(_ => old).Read(new(801, [Body], [new("0", top)]));
        Check("reader: the body reader still refuses an old model by name", refused.Contains("Dawntrail") &&
            !oldBody.Whole && oldBody.Meshes.Length == 0 && oldBody.Problems.Single().Contains("Dawntrail"), refused);

        byte[] current = Model(labels, rigid, cloth);
        foreach (var (bytes, version) in new[] { (old, 5), (current, 6) })
        {
            var model = DecodedModel.Read(bytes);
            var first = model.Meshes.Span[0];
            var second = model.Meshes.Span[1];
            Check($"reader: V{version} names and separate palettes", model.Version == 0x01000000 + version &&
                model.Attributes.Span.SequenceEqual(labels) && model.AllBones.Length == 8 && second.Material == "布" &&
                first.Slots == 0 && first.Weights.IsEmpty && first.Palette.Length == 1 && model.AllBones.Span[first.Palette.Span[0]] == "j_te_l" &&
                second.Palette.Span.SequenceEqual<ushort>([1, 0, 2, 3, 4, 5, 6, 7]) && second.Parts.Span.SequenceEqual([new(0, 3, 3), new(3, 3, 2)]));
            var both = second.View(new(3, 3));
            Check($"reader: V{version} the last shape wins, invalid swaps do nothing", both.Corners.Span.SequenceEqual([4, 0, 1, 0, 2, 3]) &&
                both.FirstPart.Span.SequenceEqual([0, 0, 1, 1, 0]) && second.View(new(3, 1)).Corners.Span.SequenceEqual([3, 0, 1, 0, 2, 3]));
            var one = second.View(new(2, 0));
            var none = second.View(new(1, 0));
            Check($"reader: V{version} file order and first shown part", one.OriginalVertices.Span.SequenceEqual([0, 2, 3]) &&
                one.Corners.Span.SequenceEqual([0, 1, 2]) && one.FirstPart.Span.SequenceEqual([1, 1, 1]) &&
                second.Parts.Span[one.FirstPart.Span[0]].Attributes == 2 && none.Hidden && none.Corners.IsEmpty && none.OriginalVertices.IsEmpty);
            var raw = second.View();
            Check($"reader: V{version} no mask keeps spare vertices and original corners", !raw.Hidden &&
                raw.OriginalVertices.Span.SequenceEqual([0, 1, 2, 3, 4]) && raw.Corners.Span.SequenceEqual([2, 0, 1, 0, 2, 3]) &&
                raw.FirstPart.Span.SequenceEqual([-1, -1, -1, -1, -1]));
        }

        foreach (byte layout in new byte[] { 7, 10, 17 })
        {
            var file = Model(labels, cloth with { WeightType = layout, Halves = true });
            var mesh = DecodedModel.Read(file).Meshes.Span[0];
            Check($"reader: Half4 positions and eight influences in layout {layout}", file[68 + 2] == 14 && mesh.Positions.Span[4] == square[4] &&
                mesh.Positions.Span[1].X == (float)(Half).01f && mesh.Slots == 8 &&
                mesh.Weights.Span[8..16].SequenceEqual<byte>([65, 50, 40, 30, 25, 20, 15, 10]) &&
                mesh.Indices.Span[8..16].SequenceEqual<byte>([0, 1, 2, 3, 4, 5, 6, 7]));
        }
        var half = Model([], rigid with { Halves = true });
        half[68 + 2] = 13;
        Check("reader: a Half4 position marked as Half2 still gives all three coordinates",
            DecodedModel.Read(half).Meshes.Span[0].Positions.Span[4] == square[4]);
        var type16 = Model(labels, cloth with { WeightType = 16, Weights = blends });
        var four = DecodedModel.Read(type16).Meshes.Span[0];
        Check("reader: UShort2 takes four bytes for weights and four for indices", type16[68 + 16 + 1] == 16 &&
            four.Slots == 4 && four.Positions.Span.SequenceEqual(square) && four.Weights.Span[4..8].SequenceEqual<byte>([128, 127, 0, 0]) &&
            four.Indices.Span[4..8].SequenceEqual<byte>([0, 1, 0, 0]));

        int strings = 68 + 2 * 136 + 8;
        int header = strings + BitConverter.ToInt32(current, strings - 4);
        int meshes = header + 56 + 3 * 60;
        int parts = meshes + 2 * 36 + labels.Length * 4;
        int tables = parts + 3 * 16 + (2 + 8) * 4;
        byte[] undercount = [.. current];
        BitConverter.TryWriteBytes(undercount.AsSpan(header + 44), (ushort)2);
        var tail = DecodedModel.Read(undercount).Meshes.Span[1];
        Check("reader: a small bone array count cannot cut off a palette", tail.Palette.Span.SequenceEqual<ushort>([1, 0, 2, 3, 4, 5, 6, 7]) &&
            tail.View(new(3, 3)).Corners.Span[0] == 4);
        byte[] shortSize = [.. current];
        BitConverter.TryWriteBytes(shortSize.AsSpan(52), 6u);
        Check("reader: indices past a small buffer size are still in the file",
            DrawnModel.Read(shortSize, 3, 3).Meshes is [_, var rest] && rest.Triangles.SequenceEqual([4, 0, 1, 0, 2, 3]));
        byte[] packed = [.. current];
        BitConverter.TryWriteBytes(packed.AsSpan(tables + 4), ushort.MaxValue);
        var fallback = DecodedModel.Read(packed).Meshes.Span[1];
        Check("reader: a lost offset falls back to the next padded palette", fallback.Palette.Span.SequenceEqual<ushort>([1, 0, 2, 3, 4, 5, 6, 7]) &&
            fallback.View(new(3, 3)).Corners.Span[0] == 4);
        byte[] badLength = [.. current];
        BitConverter.TryWriteBytes(badLength.AsSpan(tables + 2), ushort.MaxValue);
        var intact = DecodedModel.Read(badLength);
        Check("reader: a broken palette cannot take the next one's bones or shapes", intact.Meshes.Span[0].Palette.IsEmpty &&
            intact.Meshes.Span[1].Palette.Length == 8 && intact.Meshes.Span[1].View(new(3, 3)).Corners.Span[0] == 4);

        var emptyTable = Model(labels, rigid with { Weights = [] }, cloth);
        emptyTable[meshes + 36 + 14] = 0; // The cloth names the rigid mesh's empty table.
        var unbound = new BodyReader(_ => emptyTable).Read(new(801, [Body], [new("0", top)]));
        Check("reader: an empty bone table leaves the body whole but its weighted triangles still drop out",
            unbound is { Whole: true, Meshes: [{ Material: "metal", CornerCount: 3 }] } &&
            unbound.Problems is [var lost] && lost.Contains("2 triangles follow no bone"));
        emptyTable[meshes + 36 + 14] = 2;
        var missingTable = new BodyReader(_ => emptyTable).Read(new(801, [Body], [new("0", top)]));
        Check("reader: a bone table past the last one leaves the body incomplete",
            !missingTable.Whole && missingTable.Problems.Any(p => p.Contains("bone table")));

        byte[] odd = [.. current];
        odd[meshes + 12] = 0; // No parts on the first mesh.
        odd[meshes + 14] = 255; // Rigid, with no palette.
        odd[meshes + 36 + 12] = 9; // The submesh list ends before that.
        odd[parts + 16] = 2; // The second mesh starts at 3.
        odd[parts + 16 + 4] = 4;
        BitConverter.TryWriteBytes(odd.AsSpan(parts + 32 + 4), uint.MaxValue);
        var clipped = DecodedModel.Read(odd);
        Check("reader: a mesh without parts is drawn whole even without a palette", clipped.Meshes.Span[0].Palette.IsEmpty &&
            clipped.Meshes.Span[0].View(new(0, 0)).Corners.Span.SequenceEqual([0, 1, 2]));
        Check("reader: part ranges stop at the mesh and the end of the table", clipped.Meshes.Span[1].View(new(3, 0)).Corners.Span.SequenceEqual([2, 0, 1, 0, 2, 3]));
        odd[meshes + 36 + 10] = 9;
        var lostParts = DecodedModel.Read(odd).Meshes.Span[1];
        Check("reader: a missing part list doesn't show the whole mesh", lostParts.View(new(3, 0)).Hidden && lostParts.View().Corners.Length == 6);
        var zeroPart = DecodedModel.Read(Model(labels, rigid with { Parts = [new([], 1), new([0, 1, 2], 2)] })).Meshes.Span[0];
        var hidden = zeroPart.View(new(1, 0));
        Check("reader: enabling only an empty part hides the mesh", hidden.Hidden && hidden.OriginalVertices.IsEmpty &&
            hidden.Corners.IsEmpty && !zeroPart.View(new(2, 0)).Hidden && zeroPart.View().OriginalVertices.Length == 5);

        var noVertices = new Mesh("empty", [], [], [], [new([0, 1, 2])], Rigid: true);
        var noIndices = new Mesh("unused", square, normals, [[], [], [], [], []], []);
        foreach (var empty in new[] { noVertices, noIndices })
        {
            var file = Model([], rigid, empty);
            var withEmpty = new BodyReader(_ => file).Read(new(801, [Body], [new("0", top)]));
            Check($"reader: a mesh declared with no {(empty == noVertices ? "vertices" : "indices")} leaves the body whole",
                withEmpty is { Whole: true, Problems.Length: 0, Meshes: [{ Material: "metal" }] });
        }

        byte[] shortFile = current[..(BitConverter.ToInt32(current, 16) + 3 * 12 + 5)];
        var prefix = DecodedModel.Read(shortFile).Meshes.Span[0];
        Check("reader: the vertices before a cut survive without normals or indices", prefix.Positions.Span.SequenceEqual(square.AsSpan(0, 3)) &&
            prefix.Normals.Span[2] == default && prefix.View(new(3, 0)).OriginalVertices.Span.SequenceEqual([0, 1, 2]));
        byte[] incomplete = Model([], rigid with { Parts = [new([0, 1, 2, 3]), new([2, 1, 12, 4, 3, 0])] });
        var visible = DecodedModel.Read(incomplete).Meshes.Span[0].View(new(0, 0));
        Check("reader: incomplete triangles keep their points without joining the next part", visible.OriginalVertices.Length == 5 &&
            visible.Corners.Span[6] == -1 && DrawnModel.Read(incomplete, 0, 0).Meshes[0].Triangles.SequenceEqual([0, 1, 2, 4, 3, 0]));

        byte[] cramped = [.. current];
        cramped[meshes + 36 + 32] = 27; // The last index would fall into the following vertex.
        var sound = DecodedModel.Read(cramped);
        Check("reader: an element can run into the following vertex", sound.Meshes.Span[1].Positions.Length == 5 &&
            sound.Meshes.Span[1].Indices.Span[7] == 7 && DrawnModel.Read(cramped, 3, 0).Meshes.Length == 2);
        cramped[meshes + 36 + 32] = 0;
        var repeated = DecodedModel.Read(cramped).Meshes.Span[1];
        Check("reader: a zero stride repeats the same bytes", repeated.Positions.Length == 5 &&
            repeated.Positions.Span[4] == square[0] && repeated.Indices.Span[39] == 7);
        var faint = Model([], rigid with { Normals = [Vector3.UnitZ, new(0, .00001f, 0), Vector3.UnitX, default, default] });
        var faintMesh = DecodedModel.Read(faint);
        Check("reader: the body keeps its smaller threshold for normals", faintMesh.Meshes.Span[0].Normals.Span[1] == default &&
            new DrawnModel(faintMesh, new(0, 0), null).Meshes[0].Normals.SequenceEqual([Vector3.UnitZ, Vector3.UnitY, Vector3.UnitX, default, default]));

        bool longName = false;
        try { DrawnModel.Read(Model([], new Mesh(new string('m', 600), square, normals, blends, [new([0, 1, 2])])), 1, 0); } catch (InvalidDataException) { longName = true; }
        Check("reader: a name without an end is refused", longName);

        // Any prefix, and any byte turned over, is read or refused. Nothing else may come out of it.
        int bad = 0;
        string worst = "";
        void Try(byte[] bytes, string what, Action<byte[]> read)
        {
            try { read(bytes); }
            catch (Exception e) when (e is InvalidDataException or NotSupportedException) { }
            catch (Exception e) { bad++; worst = $"{what}: {e.GetType().Name}"; }
        }
        void ReadModel(byte[] b)
        {
            var decoded = DecodedModel.Read(b);
            foreach (var mesh in decoded.Meshes.Span) mesh.View(new(uint.MaxValue, 1));
            _ = new DrawnModel(decoded, new(uint.MaxValue, 1), null);
        }
        for (int n = 0; n < flat.Length; n++) Try(flat[..n], $"cut at {n}", ReadModel);
        var random = new Random(3);
        for (int i = 0; i < flat.Length; i++)
            foreach (byte with in new byte[] { 0, 1, 0x7F, 0x80, 0xFF, (byte)random.Next(256) })
            {
                byte[] turned = [.. flat];
                turned[i] = with;
                Try(turned, $"byte {i} = {with}", ReadModel);
            }
        Check("reader: a damaged model is refused, never read outside of", bad == 0, bad == 0 ? $"{flat.Length * 7} files" : $"{bad}, {worst}");

        // ---- Race files
        var twice = Matrix4x4.CreateScale(2);
        var raise = Matrix4x4.CreateTranslation(0, 1, 0);
        byte[] races = Races((101, -1, []), (201, 0, [("j_kosi", twice), ("j_te_l", twice)]), (801, 1, [("j_kosi", raise)]), (901, 0, [("j_kosi", raise)]));
        var deformer = new RaceDeformer(races);
        var chain = deformer.Onto(801, 101)!;
        Check("reader: the oldest race's step comes first", Near(Vector3.Transform(Vector3.One, chain["j_kosi"]), new(2, 3, 2)),
            Vector3.Transform(Vector3.One, chain["j_kosi"]).ToString());
        Check("reader: a race's own entry says which bones move", !chain.ContainsKey("j_te_l") && deformer.Onto(201, 101)!.Count == 2);
        Check("reader: races not above the character's don't reshape", deformer.Onto(801, 901) == null && deformer.Onto(101, 201) == null &&
            deformer.Onto(1234, 101) == null && deformer.Onto(801, 801) == null);
        bad = 0;
        void ReadRaces(byte[] b)
        {
            var d = new RaceDeformer(b);
            foreach (int to in new[] { 101, 201, 801, 901 }) d.Onto(to, 101);
        }
        ReadRaces(races);
        for (int n = 0; n < races.Length; n++) Try(races[..n], $"cut at {n}", ReadRaces);
        for (int i = 0; i < races.Length; i++)
            foreach (byte with in new byte[] { 0, 1, 2, 0x7F, 0xFF })
            {
                byte[] turned = [.. races];
                turned[i] = with;
                Try(turned, $"byte {i} = {with}", ReadRaces);
            }
        Check("reader: a damaged race file is refused", bad == 0, worst);

        // ---- A body
        var chest = Ball("/mt_c0801b0001_a.mtrl", new(0, 1.2f, 0), .1f, "j_sebo_c");
        var shirt = Ball("/mt_c0101e0001_top_a.mtrl", new(0, 1.2f, 0), .12f, "j_sebo_c");
        var hand = Ball("/mt_c0101b0001_a.mtrl", new(.5f, 1.2f, 0), .04f, "j_te_l");
        var ring = Ball("/mt_c0101a0001_rir_a.mtrl", new(.5f, 1.16f, 0), .01f, "my_ring_l");
        var hair = Ball("/mt_c0801h0001_hir_a.mtrl", new(0, 1.7f, 0), .1f, "j_kao");
        var eye = Ball("/mt_c0801f0001_iri_a.mtrl", new(.03f, 1.55f, .08f), .01f, "j_f_eye_l");
        var files = new Dictionary<string, byte[]>
        {
            [RaceDeformer.GamePath] = Races((101, -1, []), (201, 0, [("j_te_l", raise)]), (801, 1, [("j_te_l", Matrix4x4.CreateTranslation(0, 0, .2f))])),
            ["c0801e0001_top.mdl"] = Model([], chest),
            ["c0801e0002_top.mdl"] = Model([], chest, shirt),
            ["c0101e0001_glv.mdl"] = Model([], hand, ring),
            ["c0801h0001_hir.mdl"] = Model([], hair),
            ["c0801f0001_fac.mdl"] = Model([], eye),
            ["c0801b0003_top.mdl"] = Model([], Ball("/mt_c0801b0001_a.mtrl", new(0, 1, 0), 1, "j_kosi")),
            ["c0801e0003_top.mdl"] = Model([], chest with { Weights = [.. chest.Weights.Select((w, i) => i == 0
                ? new (string, byte)[] { ("gone", 255) } : [("gone", 51), ("j_sebo_c", 204)])] }),
            ["c0801e0004_top.mdl"] = Model([], chest with { Rigid = true, Weights = [] }),
        };
        var reader = new BodyReader(path => files.GetValueOrDefault(path));
        ModelInput Drawn(string file) => new(file, file);
        CharacterInput Wearing(params ModelInput[] models) => new(801, [Body, Face], models);
        var dressed = reader.Read(Wearing(Drawn("c0801e0002_top.mdl"), Drawn("c0101e0001_glv.mdl"), Drawn("c0801h0001_hir.mdl"), Drawn("c0801f0001_fac.mdl")));
        Check("reader: skeletons merge by name, the body's bone counts", dressed.Bones.Length == 7 && dressed.BoneNamed("j_f_eye_l") == 6 &&
            Near(dressed.Bones[3].Reference.Translation, new(0, 1.5f, 0)) && dressed.Bones[6].Parent == 3 && dressed.BoneNamed("none") == -1);
        Check("reader: nothing to complain about", dressed.Problems.Length == 0, string.Join(" ", dressed.Problems));
        var covers = dressed.Meshes.Select(m => m.Cover).ToArray();
        Check("reader: materials tell what a mesh is", covers.SequenceEqual([Cover.Skin, Cover.Cloth, Cover.Skin, Cover.Accessory, Cover.Hair, Cover.Eyes]),
            string.Join(", ", covers));
        int glove = dressed.Meshes[2].FirstVertex;
        Check("reader: a men's glove takes both steps to a Miqo'te's hand", Near(dressed.Rest[glove], hand.Positions[dressed.Corners[dressed.Meshes[2].FirstCorner] - glove] + new Vector3(0, 1, .2f)));
        Check("reader: areas and sides follow the bones", dressed.Areas[glove] == BodyArea.Hand && dressed.Sides[glove] == BodySide.Left &&
            dressed.Areas[dressed.Meshes[4].FirstVertex] == BodyArea.Head);
        Check("reader: a bone it doesn't know counts for the one it hangs from", dressed.Areas[dressed.Meshes[3].FirstVertex] == BodyArea.Hand);
        var front = Enumerable.Range(0, dressed.Meshes[0].VertexCount).ToArray();
        Check("reader: the chest is in front, the back behind", front.All(v => MathF.Abs(dressed.Normals[v].Z) < .01f ||
            dressed.Areas[v] == (dressed.Normals[v].Z > 0 ? BodyArea.Chest : BodyArea.Back)));

        var naked = reader.Read(Wearing(Drawn("c0801e0001_top.mdl"), Drawn("c0101e0001_glv.mdl") with { Hidden = true }, Drawn("c0801b0003_top.mdl")));
        Check("reader: hidden gear and the low-poly body stay out", naked.Meshes.Length == 1 && naked.Problems.Length == 0);
        int read = reader.FilesRead;
        reader.Read(Wearing(Drawn("c0801e0001_top.mdl"), Drawn("c0801e0002_top.mdl")));
        Check("reader: a file read once is kept", reader.FilesRead == read);
        reader.Invalidate(RaceDeformer.GamePath);
        var gloveOnly = Wearing(Drawn("c0101e0001_glv.mdl"));
        Check("reader: the race file has its own revision and is kept after measuring", reader.Measure(gloveOnly).Whole &&
            reader.Read(gloveOnly).Rest[0] == dressed.Rest[glove] && reader.FilesRead == read + 1);

        var lame = reader.Read(Wearing(Drawn("c0801e0003_top.mdl"), Drawn("nothing.mdl"), Drawn("c0801e0004_top.mdl")));
        Check("reader: a lost bone's share goes to the others", lame.SkinWeights[0] == 255 && lame.SkinBones[0] == 2 &&
            lame.Meshes[0].CornerCount == (chest.Parts[0].Triangles.Length - 24 * 3));
        Check("reader: what is missing is said", lame.Problems.Length == 3 && lame.Problems.Any(p => p.Contains("gone")) && lame.Problems.Any(p => p.StartsWith("24 triangles")) &&
            lame.Problems.Any(p => p.Contains("nothing.mdl")), string.Join(" / ", lame.Problems));
        var lamed = Wearing(Drawn("c0801e0003_top.mdl"), Drawn("nothing.mdl"), Drawn("c0801e0004_top.mdl"));
        Check("reader: the light way says the same of a body with gaps", reader.Measure(lamed) is { Whole: false } light && light.Problems.SequenceEqual(lame.Problems) &&
            CrowdBench.Digest(light.Shape) == CrowdBench.Digest(lame.Shape()) && CrowdBench.Digest(new BodyReader(path => files.GetValueOrDefault(path)).Measure(lamed).Shape) == CrowdBench.Digest(lame.Shape()));
        Check("reader: a mesh without bones goes with the character", lame.Meshes.Length == 2 &&
            lame.SkinBones[lame.Meshes[1].FirstVertex * 8] == 0 && lame.SkinWeights[lame.Meshes[1].FirstVertex * 8] == 255);
        var unnamed = reader.Read(Wearing(new ModelInput("c0801e0001_top.mdl", "strange.mdl")));
        Check("reader: a model that doesn't say its race is read as it is, and said", unnamed.Meshes.Length == 1 && unnamed.Problems.Length == 1);

        string disk = Path.Combine(Path.GetTempPath(), $"ape-{Guid.NewGuid():N}.mdl");
        try
        {
            File.WriteAllBytes(disk, files["c0801e0001_top.mdl"]);
            var mod = new ModelInput(disk, "chara/equipment/e0001/model/c0801e0001_top.mdl");
            int before = reader.Read(Wearing(mod)).Meshes.Length;
            var first = reader.OpenModel(disk);
            var alias = Path.Combine(Path.GetDirectoryName(disk)!, ".", Path.GetFileName(disk));
            bool same = reader.OpenModel(alias) == first;
            File.SetLastWriteTimeUtc(disk, File.GetLastWriteTimeUtc(disk).AddMinutes(-1));
            Check("reader: equivalent disk paths share a file until even just its write time changes", same && reader.OpenModel(alias) != first);
            File.WriteAllBytes(disk, files["c0801e0002_top.mdl"]);
            Check("reader: a mod's file is read again once it has changed", before == 1 && reader.Read(Wearing(mod)).Meshes.Length == 2);
        }
        finally { File.Delete(disk); }

        // Bad numbers, and a way to the game's files that fails: the rest of the body stands and says so.
        var stray = chest.Positions.ToArray();
        stray[0] = new(1e20f, 0, 0);
        files["c0801e0005_top.mdl"] = Model([], chest with { Positions = stray });
        var far = reader.Read(Wearing(Drawn("c0801e0005_top.mdl")));
        Check("reader: a vertex far away is left out, and said", far.Problems.Length == 1 && far.Problems[0].StartsWith("24 triangles") &&
            far.Clearance(far.Surface()) != null, string.Join(" ", far.Problems));
        files["broken.pbd"] = Races((101, -1, []), (801, 0, [("j_te_l", new Matrix4x4 { M11 = float.NaN })]));
        var unshaped = reader.Read(Wearing(Drawn("c0101e0001_glv.mdl")) with { RaceFile = "broken.pbd" });
        Check("reader: a race file with bad numbers is refused, and said", unshaped.Problems.Length == 1 && Near(unshaped.Rest[0], hand.Positions[unshaped.Corners[0]]),
            string.Join(" ", unshaped.Problems));
        var stranger = reader.Read(Wearing(Drawn("c0801e0001_top.mdl"), Drawn("c0101e0001_glv.mdl")) with { Race = 1234 });
        Check("reader: a race the race file lacks is said once", stranger.Problems.Length == 1 && stranger.Problems[0].Contains("1234"), string.Join(" ", stranger.Problems));
        var failing = new BodyReader(_ => throw new InvalidOperationException("no game")).Read(Wearing(Drawn("c0801e0001_top.mdl")));
        Check("reader: a failing way to the game's files is a problem, not a crash", failing.Problems.Length == 1 && failing.Problems[0].Contains("no game"));
        Check("reader: a body knows whether every file was read", !failing.Whole && !lame.Whole && dressed.Whole && far.Whole);
        var bald = reader.Read(Wearing(Drawn("c0801h0001_hir.mdl")));
        Check("reader: a body with nothing solid has no clearance", failing.Clearance(failing.Surface()) == null && bald.Clearance(bald.Surface()) == null);

        files["c0801a0001_ear.mdl"] = Model([], Ball("/mt_c0801a0001_ear_a.mtrl", new(0, 1.5f, 0), .02f, "j_ex_earring_a_l"));
        var earring = reader.Read(new(801, [new(["j_kao", "j_ex_earring_a_l"], [-1, 0], [Up(1.5f), Still])], [Drawn("c0801a0001_ear.mdl")]));
        Check("reader: what dangles from an ear isn't solid", earring.Meshes.Length == 1 && earring.Clearance(earring.Surface()) == null);

        // A vertex in the middle: 40 on each side's bone and 40 between them is 120 of the groin's, over a quarter.
        var hips = new SkeletonInput(["j_kosi", "iv_inshin_l", "iv_inshin_r", "iv_kuritto"], [-1, 0, 0, 0], [Up(1), Still, Still, Still]);
        files["c0801e0006_dwn.mdl"] = Model([], new Mesh("/mt_c0801b0001_a.mtrl", square, normals,
            [.. Enumerable.Repeat(new (string, byte)[] { ("j_kosi", 135), ("iv_inshin_l", 40), ("iv_inshin_r", 40), ("iv_kuritto", 40) }, 5)], [new([0, 1, 2])]));
        var middle = reader.Read(new(801, [hips], [Drawn("c0801e0006_dwn.mdl")]));
        Check("reader: an area counts both its sides", middle.Areas.All(a => a == BodyArea.Groin), string.Join(", ", middle.Areas));

        // ---- What the rest of the library gets
        var surface = dressed.Surface();
        int eyes = Enumerable.Range(0, surface.Rest.Length).First(v => dressed.Meshes[surface.Model[v]].Cover == Cover.Eyes);
        int fingers = Enumerable.Range(0, surface.Rest.Length).First(v => surface.Model[v] == 2);
        Check("reader: the surface keeps the labels", surface.Kind[eyes] == SurfaceSource.NoKind && surface.ArmSide[fingers] == 0 &&
            surface.OwnSkin[fingers] && surface.Area[fingers] == (byte)BodyArea.Hand && surface.PieceCount == 6);
        var solid = dressed.Clearance(surface)!;
        var pose = Array.ConvertAll(dressed.Bones, b => b.Reference);
        var points = new PointSurface(new BodySnapshot(new BodyPose(1, solid, pose, Vector3.One, Matrix4x4.Identity)));
        var inside = points.Query(Sweep.Ball(new(0, 1.2f, 0), .01f));
        var shirtFront = points.Query(Sweep.Ball(new(0, 1.2f, .15f), .01f));
        var inHair = points.Query(Sweep.Ball(new(0, 1.7f, 0), .01f));
        Check("reader: the clearance has skin and clothes, and no hair", inside.Quality == Quality.ProvenInside &&
            MathF.Abs(shirtFront.Gap - .02f) < .004f && inHair.Quality == Quality.ProvenClear, $"{inside} / {shirtFront} / {inHair}");

        var regions = solid.BoneRegions.ToArray();
        Check("reader: the clearance knows the arms", BodyData.ArmRegions([new("j_sako_l", -1, default), new("j_ude_a_l", 0, default), new("j_te_l", 1, default),
            new("my_ring_l", 2, default), new("n_hkata_r", 0, default)]).SequenceEqual([0, 1, 1, 1, 2]) && regions.All(r => r == BodyData.Trunk));

        // ---- Spots
        int triangle = dressed.Meshes[0].FirstCorner / 3 + 40;
        var bary = new Vector3(.5f, .3f, .2f);
        var spot = BodySpot.On(dressed, triangle, bary);
        var turn = Matrix4x4.CreateFromYawPitchRoll(.4f, .3f, .2f) * Matrix4x4.CreateTranslation(.1f, .2f, .3f);
        var bent = Array.ConvertAll(pose, m => m * turn);
        Check("reader: a spot follows its bones", Near(spot.At(pose).At, spot.Rest) && Near(spot.At(pose).Facing, spot.RestFacing, 1e-3f) &&
            Near(spot.At(bent).At, Vector3.Transform(spot.Rest, turn)) && Near(spot.At(bent).Facing, Vector3.TransformNormal(spot.RestFacing, turn), 1e-3f) &&
            spot.Area is BodyArea.Chest or BodyArea.Back && spot.Cover == Cover.Skin);
        // Skin stretched along one axis keeps facing square to itself: a slope of 45 degrees doubled in X.
        int slope = Enumerable.Range(triangle, 400).First(t => dressed.Normals[dressed.Corners[t * 3]] is { X: > .4f, Y: > .4f });
        var sloped = BodySpot.On(dressed, slope, Vector3.UnitX);
        var wide = Array.ConvertAll(pose, m => m * Matrix4x4.CreateScale(2, 1, 1));
        var square_ = Vector3.Normalize(sloped.RestFacing with { X = sloped.RestFacing.X / 2 });
        Check("reader: a spot on stretched skin faces square to it", Near(sloped.At(wide).Facing, square_, 1e-3f), sloped.At(wide).Facing.ToString());
        var again = spot.Rebind(naked);
        var onShirt = BodySpot.On(dressed, dressed.Meshes[1].FirstCorner / 3 + 40, bary);
        var bare = onShirt.Rebind(naked);
        Check("reader: a spot is found again on the body read next", again != null && Near(again.Rest, spot.Rest) && Near(again.RestFacing, spot.RestFacing, 1e-3f));
        Check("reader: a spot on a shirt lands on the skin once that's off", bare is { Cover: Cover.Skin } && Vector3.Distance(bare.Rest, onShirt.Rest) is > .015f and < .025f);
        Check("reader: a spot with nothing left near it is gone", BodySpot.On(dressed, dressed.Meshes[2].FirstCorner / 3, bary).Rebind(naked) == null);

        var mirrored = Array.ConvertAll(pose, m => m * Matrix4x4.CreateScale(-1, 1, 1));
        Check("reader: a spot on a mirrored bone still faces out", Near(spot.At(mirrored).Facing, spot.RestFacing with { X = -spot.RestFacing.X }, 1e-3f));
        int picked = Enumerable.Range(0, surface.TriCount).First(t => surface.Model[surface.Tri[t * 3]] == 1);
        var fromSurface = BodySpot.On(dressed, surface, picked, bary);
        Check("reader: a spot picked on the surface is the body's there", fromSurface is { Cover: Cover.Cloth } &&
            Vector3.Distance(fromSurface.Rest, surface.RestAt(picked, bary)) < .003f);
        var reordered = reader.Read(Wearing(Drawn("c0101e0001_glv.mdl"), Drawn("c0801e0002_top.mdl")));
        Check("reader: a pick on the old surface can't index an empty or reordered replacement",
            BodySpot.On(failing, surface, picked, bary) == null && BodySpot.On(reordered, surface, picked, bary) == null &&
            BodySpot.On(dressed, surface, -1, bary) == null && BodySpot.On(dressed, surface, surface.TriCount, bary) == null);
        files["c0801e0007_top.mdl"] = Model([], chest with { Normals = new Vector3[chest.Normals.Length] });
        var plain = reader.Read(Wearing(Drawn("c0801e0007_top.mdl")));
        var onPlain = spot.Rebind(plain);
        Check("reader: a spot is found on a model without normals", onPlain != null && Near(onPlain.Rest, spot.Rest) && Vector3.Dot(onPlain.RestFacing, spot.RestFacing) > .95f);

        // ---- Names
        (string Material, char Kind, Cover Cover)[] materials = [
            ("/mt_c0201b0001_bibo.mtrl", 'e', Cover.Skin), ("/mt_c0801f0002_fac_a.mtrl", 'f', Cover.Skin), ("/mt_c0801f0002_etc_a.mtrl", 'f', Cover.Lashes),
            ("/mt_c0801f0002_iri_a.mtrl", 'f', Cover.Eyes), ("/mt_c1401t0001_a.mtrl", 't', Cover.Skin), ("/mt_c0801t0001_a.mtrl", 't', Cover.Fur),
            ("/mt_c1801z0001_fac_a.mtrl", 'z', Cover.Skin), ("/mt_c0801h0010_hir_a.mtrl", 'h', Cover.Hair), ("/mt_c0801h0010_acc_b.mtrl", 'h', Cover.Accessory),
            ("/mt_c0201e6023_glv_nails.mtrl", 'e', Cover.Nails), ("/mt_c0201e0279_dwn_pubes.mtrl", 'e', Cover.Hair), ("/mt_c0101a0001_nek_a.mtrl", 'a', Cover.Accessory),
            ("/mt_c0201b0001_piercings.mtrl", 'e', Cover.Accessory), ("/mt_c0201e0279_top_lcfur.mtrl", 'e', Cover.Fur), ("/leather.mtrl", 'e', Cover.Cloth), ("/whatever.mtrl", 'a', Cover.Accessory), ("", ' ', Cover.Cloth)];
        var wrong = materials.Where(m => BodyLabels.Of(m.Material, m.Kind) != m.Cover).Select(m => $"{m.Material} is {BodyLabels.Of(m.Material, m.Kind)}").ToArray();
        Check("reader: covers by material name", wrong.Length == 0, string.Join(", ", wrong));
        (string Bone, BodyArea Area)[] areas = [
            ("j_kosi", BodyArea.Hips), ("iv_kougan_l", BodyArea.Groin), ("iv_koumon", BodyArea.Groin), ("iv_ko_c_l", BodyArea.Hand), ("j_ko_a_r", BodyArea.Hand),
            ("j_kubi", BodyArea.Neck), ("j_kusu_b_l", BodyArea.Hand), ("iv_asi_ko_a_l", BodyArea.Foot), ("j_ex_h0010_ke_f", BodyArea.Hair),
            ("nf_shrt_j_mune_l", BodyArea.Breast), ("nf_pnty_nf_iv_daitai_phys_l", BodyArea.Thigh), ("n_sippo_c", BodyArea.Tail), ("nf_hipprop_a", BodyArea.None)];
        wrong = [.. areas.Where(a => BodyLabels.Area(a.Bone) != a.Area).Select(a => $"{a.Bone} is {BodyLabels.Area(a.Bone)}")];
        Check("reader: areas by bone name", wrong.Length == 0, string.Join(", ", wrong));
        Check("reader: a path says race and kind", BodyLabels.Model("chara/equipment/e0279/model/c0201e0279_dwn.mdl") == (201, 'e', 279) &&
            BodyLabels.Model(@"C:\mods\C0801H0010_hir.mdl") == (801, 'h', 10) && BodyLabels.Model("ivcs_dwn_gen_a.mdl") == null && BodyLabels.Model("c\u0660\u0661\u0660\u0661e0001_top.mdl") == null && BodyLabels.Model(null) == null);
        HandTests.Run(check);
    }
}
