using System.Numerics;
using System.Text.Json;

namespace Ape.Fixtures;

/// <summary>
/// A recording in the APE fixture format, version 1 (docs/fixture-format.md). Load reads and checks
/// every JSON file and the mesh; pose records stay on disk and are read one at a time by
/// FixtureBody.Record, so a long recording costs only its JSON in memory. Dispose closes the pose files.
/// </summary>
public sealed class Fixture : IDisposable {
    internal static readonly Matrix4x4 NaNMatrix = new(float.NaN, float.NaN, float.NaN, float.NaN, float.NaN,
        float.NaN, float.NaN, float.NaN, float.NaN, float.NaN, float.NaN, float.NaN, float.NaN, float.NaN, float.NaN, float.NaN);

    readonly Dictionary<int, FixtureBody> byGen;
    readonly Dictionary<(int Frame, int Side), FixtureHand> byHand;

    public string Folder { get; }
    public FixtureHeader Header { get; }
    /// <summary>In header.bodies order. Generation numbers can have gaps.</summary>
    public IReadOnlyList<FixtureBody> Bodies { get; }
    /// <summary>The complete frames: all of them unless Truncation says otherwise.</summary>
    public IReadOnlyList<FixtureFrame> Frames { get; }
    public IReadOnlyList<FixtureHand> Hands { get; }
    /// <summary>Null for a whole recording; else what was cut short and how many frames were kept.</summary>
    public string? Truncation { get; }

    Fixture(string folder, FixtureHeader header, FixtureBody[] bodies, List<FixtureFrame> frames, List<FixtureHand> hands,
        string? truncation) {
        Folder = folder;
        Header = header;
        Bodies = bodies;
        Frames = frames;
        Hands = hands;
        Truncation = truncation;
        byGen = bodies.ToDictionary(b => b.Gen);
        byHand = hands.ToDictionary(h => (h.Frame, h.Side));
    }

    public FixtureBody Body(int gen) =>
        byGen.TryGetValue(gen, out var body) ? body : throw new KeyNotFoundException($"No body generation {gen}.");
    public FixtureHand? Hand(int frame, int side) => byHand.GetValueOrDefault((frame, side));

    /// <summary>The frame's record of a generation, or null when that body wasn't recorded on the frame.</summary>
    public FixtureRecord? Record(int frame, int gen) {
        foreach (var b in Frames[frame].Bodies)
            if (b.Gen == gen) return Body(gen).Record(b.Record);
        return null;
    }

    public void Dispose() {
        foreach (var body in Bodies) body.Dispose();
    }

    /// <summary>
    /// Section 9: skin every checksum vertex of every record with flag 11 at stage out by the plain
    /// formula of section 7 and compare with the writer's. Reads every such record once.
    /// </summary>
    public FixtureChecksum Verify() {
        int records = 0, vertices = 0, unskinned = 0;
        float worst = -1;
        FixtureChecksum at = default;
        foreach (var body in Bodies) {
            if (body.Skin is not { } skin || body.Layout.ChecksumCount == 0) continue;
            int slot = body.SlotOf(FixtureStage.Out);
            for (int k = 0; k < body.Loaded; k++) {
                if ((body.Flags(k) & FixtureFlags.Checksum) == 0) continue;
                var record = body.Record(k);
                var m = body.SkinMatrices(record, slot);
                records++;
                for (int i = 0; i < body.Layout.ChecksumCount; i++) {
                    int v = skin.ChecksumVertices[i];
                    var expected = record.Checksum(i);
                    bool mine = body.TrySkin(m, v, out var actual, out _);
                    bool theirs = float.IsFinite(expected.X + expected.Y + expected.Z);
                    if (!mine && !theirs) {
                        unskinned++;
                        continue;
                    }
                    vertices++;
                    float d = mine && theirs ? Vector3.Distance(actual, expected) : float.PositiveInfinity;
                    if (float.IsNaN(d)) d = float.PositiveInfinity;
                    if (d > worst) {
                        worst = d;
                        at = new(0, 0, 0, d, body.Gen, record.Frame, k, i, v, expected, actual);
                    }
                }
            }
        }
        return at with { Records = records, Vertices = vertices, Unskinned = unskinned, Worst = vertices == 0 ? float.NaN : worst };
    }

    /// <summary>
    /// A snapshot of a frame at a stage, one pose per body with a surface mesh (bodies without one are
    /// left out). A body that doesn't record "solve" is taken at "in", as section 11's passStage does.
    /// Incomplete when a body's stage wasn't read or, unless allowStale, was out of model-space sync.
    /// Stamp is the frame index, Time its t. Origin is subtracted from every root position (world metres).
    /// </summary>
    public BodySnapshot Snapshot(int frame, string stage, Func<FixtureBody, BodyData> data, Vector3 origin = default,
        bool allowStale = false) {
        var f = Frames[frame];
        List<BodyPose> poses = [];
        bool complete = true;
        foreach (var b in f.Bodies) {
            var body = Body(b.Gen);
            if (body.Skin == null) continue;
            string at = body.Slot(stage) >= 0 ? stage : stage == FixtureStage.Solve ? FixtureStage.In :
                throw new ArgumentException($"Generation {body.Gen} does not record stage '{stage}'.", nameof(stage));
            var record = body.Record(b.Record);
            complete &= record.Has(at) && (allowStale || record.InSync(at));
            poses.Add(body.Pose(record, at, data(body), origin));
        }
        return new BodySnapshot(frame, f.T, stage, poses.ToArray(), complete);
    }

    // ---- Loading ----

    public static Fixture Load(string folder) {
        if (!Directory.Exists(folder)) throw new FixtureException($"{folder}: no such folder");
        if (!File.Exists(Path.Combine(folder, "header.json")))
            throw new FixtureException("header.json: missing (the writer writes it last: the recording is incomplete)");
        var header = ReadHeader(ReadJson(folder, "header.json"));
        foreach (var file in header.Files)
            if (!File.Exists(Path.Combine(folder, file))) throw new FixtureException($"{file}: missing (listed in header.json files)");

        List<FixtureBody> bodies = [];
        try {
            foreach (var entry in header.Bodies) bodies.Add(FixtureBody.Load(folder, entry));
            return Read(folder, header, bodies.ToArray());
        } catch {
            foreach (var body in bodies) body.Dispose();
            throw;
        }
    }

    static Fixture Read(string folder, FixtureHeader header, FixtureBody[] bodies) {
        var byGen = bodies.ToDictionary(b => b.Gen);
        if (!File.Exists(Path.Combine(folder, "frames.jsonl"))) throw new FixtureException("frames.jsonl: missing");
        var lines = ReadLines(folder, "frames.jsonl", out bool framesCut);
        if (lines.Count > header.Frames)
            throw new FixtureException($"frames.jsonl: {lines.Count} lines, more than header.json frames {header.Frames}");

        string? cut = framesCut ? "frames.jsonl's last line is cut short" : null;
        List<FixtureFrame> frames = [];
        var next = bodies.ToDictionary(b => b.Gen, _ => 0);
        foreach (var node in lines) {
            int index = frames.Count;
            var frame = ReadFrame(node, index, byGen, next);
            var missing = frame.Bodies.Where(b => b.Record >= byGen[b.Gen].Complete).ToArray();
            if (missing.Length > 0) {
                // A pose file that ends inside or before this frame's record: the recording was cut here.
                cut = $"{byGen[missing[0].Gen].Entry.Pose} ends before the end of record {missing[0].Record} (frame {index})";
                break;
            }
            foreach (var b in frame.Bodies) next[b.Gen]++;
            frames.Add(frame);
        }
        if (cut == null && frames.Count < header.Frames)
            cut = $"frames.jsonl has {frames.Count} lines, header.json frames {header.Frames}";

        // hands.jsonl: required when listed or when a frame lists hands.
        List<FixtureHand> hands = [];
        bool handsCut = false;
        bool listed = header.Files.Contains("hands.jsonl");
        if (File.Exists(Path.Combine(folder, "hands.jsonl"))) {
            var handLines = ReadLines(folder, "hands.jsonl", out handsCut);
            for (int i = 0; i < handLines.Count; i++) {
                var hand = ReadHand(handLines[i], i + 1, byGen);
                if (hand.Frame < 0 || hand.Frame >= frames.Count) {
                    // A hand of a frame that was cut goes with it.
                    if (cut != null && hand.Frame >= 0 && hand.Frame < header.Frames) continue;
                    throw handLines[i]["frame"].Fail($"a frame 0..{frames.Count - 1}");
                }
                if (!frames[hand.Frame].Hands.Contains(hand.Side))
                    throw handLines[i]["side"].Fail($"a side frames.jsonl lists for frame {hand.Frame}");
                if (hands.Any(h => h.Frame == hand.Frame && h.Side == hand.Side))
                    throw handLines[i]["side"].Fail($"one line per hand: frame {hand.Frame} side {hand.Side} repeats");
                hands.Add(hand);
            }
        } else if (listed || frames.Any(f => f.Hands.Count > 0)) throw new FixtureException("hands.jsonl: missing");
        if (handsCut) cut ??= "hands.jsonl's last line is cut short";

        // A frame whose hand lines aren't all there is incomplete, but only at a cut end.
        int kept = frames.Count;
        for (int f = 0; f < frames.Count && kept == frames.Count; f++)
            foreach (int side in frames[f].Hands)
                if (!hands.Any(h => h.Frame == f && h.Side == side)) {
                    if (!handsCut)
                        throw new FixtureException($"hands.jsonl: no line for frame {f} side {side}, which frames.jsonl lists");
                    kept = f;
                    break;
                }
        if (kept < frames.Count) {
            frames.RemoveRange(kept, frames.Count - kept);
            hands.RemoveAll(h => h.Frame >= kept);
        }

        foreach (var body in bodies) body.Loaded = 0;
        foreach (var f in frames) foreach (var b in f.Bodies) byGen[b.Gen].Loaded++;
        foreach (var body in bodies) {
            if (cut == null && body.Loaded != body.Entry.Records)
                throw new FixtureException($"{body.Entry.Body}: records {body.Entry.Records}, but frames.jsonl lists " +
                    $"{body.Loaded} records of generation {body.Gen}");
            body.flags = new FixtureFlags[body.Loaded];
        }
        // Each record must say it is the frame that lists it.
        foreach (var f in frames)
            foreach (var b in f.Bodies) {
                var body = byGen[b.Gen];
                var (index, flags) = body.Head(b.Record);
                if (index != f.Frame)
                    throw new FixtureException($"{body.Entry.Pose}: record {b.Record} (byte {(long)b.Record * body.Layout.Bytes}): " +
                        $"frame {index}, expected {f.Frame} (frames.jsonl line {f.Frame + 1})");
                body.flags[b.Record] = (FixtureFlags)flags;
            }

        string? truncation = cut == null ? null :
            $"cut short: {cut}; {frames.Count} of header.json's {header.Frames} frames loaded";
        return new Fixture(folder, header, bodies, frames, hands, truncation);
    }

    static FixtureHeader ReadHeader(Node h) {
        if (h["format"].Str() != "linkik-fixture") throw h["format"].Fail("\"linkik-fixture\"");
        if (h["version"].Int() != 1) throw h["version"].Fail("version 1 (this loader reads version 1 only)");
        List<FixtureBodyEntry> entries = [];
        foreach (var b in h["bodies"].Items()) {
            var entry = new FixtureBodyEntry(b["gen"].Int(), b["role"].Str(), b["objectIndex"].Int(), b["firstFrame"].Int(),
                b["records"].Int(), b["body"].Str(), b["pose"].Str(), b["mesh"].StrOrNull(), b["geometryHash"].StrOrNull(),
                b["rigHash"].Str());
            if (entry.Gen < 0 || entries.Any(e => e.Gen == entry.Gen)) throw b["gen"].Fail("a generation number 0 or more, listed once");
            if (entry.Records < 1) throw b["records"].Fail("1 or more (only generations with a record are written)");
            if ((entry.Mesh == null) != (entry.GeometryHash == null)) throw b["geometryHash"].Fail("a hash exactly when mesh is named");
            entries.Add(entry);
        }
        var files = Array.ConvertAll(h["files"].Items(), f => f.Str());
        foreach (var (b, entry) in h["bodies"].Items().Zip(entries))
            foreach (var name in new[] { entry.Body, entry.Pose, entry.Mesh })
                if (name != null && !files.Contains(name)) throw b.Fail($"files named in header.json files ({name} isn't)");
        var writer = h["writer"];
        var caps = h["caps"];
        return new(h["format"].Str(), 1, h["label"].StrOrNull() ?? "", writer["name"].Str(), writer["version"].Text(),
            h["startedUtc"].Str(), h["frames"].Int(), h["seconds"].Double(), h["stopReason"].Str(), caps["seconds"].Double(),
            caps["megabytes"].Double(), caps["hit"].Bool(), entries, files, h.Opt("settings")?.E ?? default,
            h.Opt("constants")?.E ?? default);
    }

    static FixtureFrame ReadFrame(Node n, int index, Dictionary<int, FixtureBody> byGen, Dictionary<int, int> next) {
        if (n["frame"].Int() != index) throw n["frame"].Fail($"{index}, the line's index");
        List<FixtureBodyRef> refs = [];
        foreach (var b in n["bodies"].Items()) {
            int gen = b["gen"].Int(), record = b["record"].Int();
            if (!byGen.TryGetValue(gen, out var body)) throw b["gen"].Fail("a generation listed in header.json bodies");
            if (refs.Any(r => r.Gen == gen)) throw b["gen"].Fail($"each generation once per frame ({gen} repeats)");
            // Section 6: records are in frame order, so a generation's records are 0, 1, 2, ... down the lines.
            if (record != next[gen]) throw b["record"].Fail($"record {next[gen]}, the next of generation {gen}");
            if (record == 0 && index != body.Entry.FirstFrame)
                throw b.Fail($"generation {gen} first on frame {body.Entry.FirstFrame} (its firstFrame)");
            if (record >= body.Entry.Records) throw b["record"].Fail($"a record under generation {gen}'s records {body.Entry.Records}");
            refs.Add(new(gen, record));
        }
        string? solve = n["solve"].StrOrNull();
        if (solve is not (null or "hands" or "afterKiss")) throw n["solve"].Fail("\"hands\", \"afterKiss\" or null");
        var sides = Array.ConvertAll(n["hands"].Items(), s => s.Int() is 0 or 1 ? s.Int() : throw s.Fail("side 0 or 1"));
        if (sides.Distinct().Count() != sides.Length) throw n["hands"].Fail("each side once");
        return new(index, n["renderFrame"].Long(), n["t"].Double(), n["dt"].Float(), n["dtReal"].Float(), refs, solve, sides);
    }

    static FixtureHand ReadHand(Node n, int line, Dictionary<int, FixtureBody> byGen) {
        int side = n["side"].Int();
        if (side is not (0 or 1)) throw n["side"].Fail("0 or 1");
        string target = n["target"].Str();
        if (target is not ("self" or "other" or "world" or "none" or "unrecorded"))
            throw n["target"].Fail("self, other, world, none or unrecorded");
        int targetGen = n["targetGen"].Int();
        if (targetGen != -1 && !byGen.ContainsKey(targetGen)) throw n["targetGen"].Fail("-1 or a recorded generation");
        CheckReferences(n, byGen);
        FixtureJson? Section(string name) => n.Opt(name) is { } s ? new(s) : null;
        var rounds = n.Opt("rounds") is { } r ? Array.ConvertAll(r.Items(), item => new FixtureJson(item)) : [];
        return new(line, n["frame"].Int(), side, n["hold"].Text(), n["zone"].Text(), n["zoneName"].StrOrNull(),
            n["zoneKind"].Text(), target, targetGen, new(n), Section("start"), Section("aim"), Section("seat"),
            Section("collar"), Section("swing"), rounds, Section("written"), Section("end"), Section("skinned"));
    }

    // Section 11: every {gen, tri, ...} and {gen, vertex} is on a recorded generation's mesh.
    static void CheckReferences(Node n, Dictionary<int, FixtureBody> byGen) {
        if (n.E.ValueKind == JsonValueKind.Array) {
            foreach (var item in n.Items()) CheckReferences(item, byGen);
            return;
        }
        if (n.E.ValueKind != JsonValueKind.Object) return;
        if (n.Opt("gen") is { } g && (n.Has("tri") || n.Has("vertex"))) {
            if (!byGen.TryGetValue(g.Int(), out var body) || body.Skin is not { } skin)
                throw g.Fail("a recorded generation with a mesh");
            if (n.Opt("tri") is { } tri && (uint)tri.Int() >= (uint)skin.Triangles)
                throw tri.Fail($"a triangle 0..{skin.Triangles - 1} of generation {body.Gen}");
            if (n.Opt("vertex") is { } vertex && vertex.E.ValueKind == JsonValueKind.Number &&
                (uint)vertex.Int() >= (uint)skin.Vertices)
                throw vertex.Fail($"a vertex 0..{skin.Vertices - 1} of generation {body.Gen}");
        }
        foreach (var property in n.E.EnumerateObject()) CheckReferences(n[property.Name], byGen);
    }

    internal static Node ReadJson(string folder, string file) {
        string path = Path.Combine(folder, file);
        if (!File.Exists(path)) throw new FixtureException($"{file}: missing");
        try {
            using var document = JsonDocument.Parse(File.ReadAllBytes(path));
            return new(document.RootElement.Clone(), file, "");
        } catch (JsonException e) {
            throw new FixtureException($"{file}: not valid JSON at line {e.LineNumber + 1}, byte {e.BytePositionInLine}: {e.Message}");
        }
    }

    // JSON lines. Only the very last line may be broken, and only when the file doesn't end with a line
    // break: that is a recording cut mid-write. A broken line anywhere else is an error.
    static List<Node> ReadLines(string folder, string file, out bool cut) {
        string text = File.ReadAllText(Path.Combine(folder, file));
        var parts = text.Split('\n');
        int count = text.EndsWith('\n') ? parts.Length - 1 : parts.Length;
        if (text.Length == 0) count = 0;
        cut = false;
        List<Node> lines = [];
        for (int i = 0; i < count; i++) {
            string line = parts[i].TrimEnd('\r');
            string where = $"{file} line {i + 1}";
            try {
                using var document = JsonDocument.Parse(line);
                if (document.RootElement.ValueKind != JsonValueKind.Object) throw new FixtureException($"{where}: expected an object");
                lines.Add(new(document.RootElement.Clone(), where, ""));
            } catch (JsonException e) {
                if (i == count - 1 && !text.EndsWith('\n')) {
                    cut = true;
                    break;
                }
                throw new FixtureException($"{where}: not valid JSON at byte {e.BytePositionInLine}: {e.Message}");
            }
        }
        return lines;
    }
}
