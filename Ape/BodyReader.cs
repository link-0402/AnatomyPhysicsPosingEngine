using System.Numerics;

namespace Ape;

/// <summary>A decoded file, and about how much memory it takes.</summary>
interface IKept {
    long Bytes { get; }
}

/// <summary>
/// Reads characters' bodies from their model files. Models and race files are kept, so a change of gloves reads
/// one file. gameFile gives the bytes of a path in the game's own files, null if there is none, and is called from
/// several threads. Any thread, but not the game's: a whole outfit takes a few tenths of a second.
/// For many people only Measure is light enough.
/// </summary>
public sealed class BodyReader(Func<string, byte[]?> gameFile) {
    /// <summary>Bytes of read files kept. A dozen usual outfits, or two of the largest.</summary>
    internal const long Most = 32 << 20;
    /// <summary>
    /// Of these race files, where there is only Measure: the game's own and two or three that come with skeleton mods. One is
    /// .25 to .9 MB.
    /// </summary>
    internal const long MostRaces = 2 << 20;
    // Read while a game runs, and each outfit once: more threads than this hardly bring it sooner.
    static readonly ParallelOptions Few = new() { MaxDegreeOfParallelism = Math.Clamp(Environment.ProcessorCount / 2, 1, 2) };
    /// <summary>Metres from the character's root. What lies further off at rest is a broken vertex.</summary>
    const float Far = 20;

    readonly record struct FileKey(string File, long Length, long Written, bool Race);

    // Removing the entry invalidates even a read still in progress. Only its own entry may publish a result.
    sealed class Entry {
        public Lazy<IKept?>? Opening;
        public WeakReference<IKept>? Live;
        public IKept? Kept;
        public long Used;
    }

    readonly Dictionary<FileKey, Entry> files = [];
    readonly List<WeakReference<Outfit>> outfits = [];
    long revision;
    int sweepAt = 64;
    long clock;
    readonly Lock measuring = new();
    Scratch scratch = new();

    /// <summary>How many files were read and decoded so far.</summary>
    public int FilesRead { get; private set; }

    /// <summary>What the files kept take, about.</summary>
    internal long Kept { get { lock (files) return files.Values.Sum(e => e.Kept?.Bytes ?? 0); } }

    /// <summary>Opens a model before masks and shapes. Throws if the file is missing, unreadable or keeps changing.</summary>
    public DecodedModel OpenModel(string file) => (DecodedModel)Load(file, false, null);

    public CharacterBody Read(CharacterInput input) => Prepare(OutfitInput.From(input), null, false).Body;

    /// <summary>
    /// The body's measures without the body, on the calling thread, one person at a time. Decoded models have their own
    /// arrays so concurrent callers can use them. Only the race file is kept. The buffers stay for the next one until Release.
    /// </summary>
    public BodyMeasures Measure(CharacterInput input) => Measure(OutfitInput.From(input), Make.Measures).Measures!;

    /// <summary>
    /// As Measure, and the body's surface to hit with it, or that alone. When only the surface goes wrong the measures are there all the
    /// same. The surface makes more garbage than the measures, 10 MB for the game's own clothes and about 50 for a mod's: only for who
    /// needs it.
    /// </summary>
    internal HitReading MeasureHits(CharacterInput input, bool alone) =>
        Measure(OutfitInput.From(input), alone ? Make.Hits : Make.Both);

    /// <summary>
    /// Copy the resolved input once on a worker for an outfit nobody needs to keep. The crowd can ask for hits
    /// later from this same copy. If the skin is wanted too, give it OutfitAnswer.Ready with the shared outfit.
    /// </summary>
    public OutfitAnswer PrepareMeasures(OutfitVersion version, OutfitInput input) => new(version, this, input.Copy());

    internal HitReading Measure(OutfitInput input, Make what, Scratch? buffers = null) {
        if (buffers != null) return Prepare(input, buffers, true).Read(what, buffers);
        lock (measuring) {
            using var _ = scratch.Open();
            return Prepare(input, scratch, false).Read(what, scratch);
        }
    }

    /// <summary>Lets go of Measure's buffers, some tens of megabytes. For when nobody is left to measure.</summary>
    public void Release() {
        lock (measuring) scratch = new();
    }

    /// <summary>
    /// Binds the drawn slots on the calling worker. Equal inputs share a live outfit until one of its files changes.
    /// Keep the result for all the jobs that need this skin.
    /// </summary>
    public Outfit Open(OutfitInput input) {
        var outfit = Prepare(input.Copy(), null, true);
        // Only finding the shared job needs a lock. Other outfits can bind at the same time.
        _ = outfit.Slots;
        return outfit;
    }

    Outfit Prepare(OutfitInput input, Scratch? scratch, bool drawn) {
        var slots = input.Slots;
        var models = new DecodedModel?[slots.Length];
        var errors = new string?[slots.Length];
        var firstSlot = new Dictionary<string, int>(StringComparer.Ordinal);
        for (int i = 0; i < slots.Length; i++)
            if (!slots[i].Model.Hidden) firstSlot.TryAdd(slots[i].Model.File, i);

        void OpenFile(int i) {
            try { models[i] = (DecodedModel)Load(slots[i].Model.File, false, scratch); }
            catch (Exception e) { errors[i] = e.Message; }
        }
        // A measuring beside the game with many people in it stays on its one thread.
        if (scratch == null) Parallel.ForEach(firstSlot.Values, Few, OpenFile);
        else foreach (int i in firstSlot.Values) OpenFile(i);

        RaceDeformer? races = null;
        string? raceError = null;
        for (int i = 0; i < slots.Length; i++) {
            var (_, model, fallback) = slots[i];
            if (model.Hidden) continue;
            int first = firstSlot[model.File];
            (models[i], errors[i]) = (models[first], errors[first]);
            if (races != null || models[i] is not { } loaded || !drawn && loaded.Version == DecodedModel.V5) continue;
            var made = BodyLabels.Model(model.GamePath ?? model.File);
            ushort race = made?.Race ?? fallback;
            if (race == 0 || race == input.Race) continue;
            try { races = (RaceDeformer)Load(input.RaceFile ?? RaceDeformer.GamePath, true, null); }
            catch (Exception e) {
                raceError = e.Message;
                races = RaceDeformer.None;
            }
        }

        if (!drawn) return Build(0, input, models, errors, races, raceError, scratch, false);

        // A live outfit holds its decoded files. Their identity includes disk stamps and explicit invalidation.
        lock (outfits) {
            for (int i = outfits.Count - 1; i >= 0; i--) {
                if (!outfits[i].TryGetTarget(out var known)) outfits.RemoveAt(i);
                else if (known.Matches(input, models, races)) return known;
            }
            // A skin may have been opened while a measurement waited its turn. Only bind in scratch if it wasn't.
            if (scratch != null) return Build(0, input, models, errors, races, raceError, scratch, true);
            var outfit = Build(++revision, input, models, errors, races, raceError, null, true);
            if (raceError == null && !errors.Any(e => e != null)) outfits.Add(new(outfit));
            return outfit;
        }
    }

    static Outfit Build(long revision, OutfitInput input, DecodedModel?[] models, string?[] errors,
        RaceDeformer? races, string? raceError, Scratch? scratch, bool worn) {
        var indices = worn ? new List<(int, int)>() : null;
        var (bones, byName, rest) = Merge(input.Partials, revision != 0, indices);
        if (bones.Length is 0 or > ushort.MaxValue) throw new ArgumentException("A character needs a skeleton.", nameof(input));
        var problems = new List<string>();
        bool whole = true;
        var missing = new SortedSet<string>(StringComparer.Ordinal);
        var unknown = new SortedSet<int>();
        var map = indices == null ? null : new OutfitMap(input.Partials, [.. indices]);
        return new(revision, input, models, races, bones, rest, map, Bind, Project);

        BoundSlot[] Bind() {
            var slots = new BoundSlot[input.Slots.Length];
            var steps = new Dictionary<int, IReadOnlyDictionary<string, Matrix4x4>?>();
            var shared = new Dictionary<(DecodedModel, ModelMask, ushort), (BoundMesh[] Meshes, string? Problem, HashSet<string>? Missing)>();
            for (int i = 0; i < slots.Length; i++) {
                var (slot, part, fallback) = input.Slots[i];
                var path = part.GamePath ?? part.File;
                var made = BodyLabels.Model(path);
                ushort race = made?.Race ?? fallback;
                slots[i] = new(slot, part, race, models[i], default);
                if (part.Hidden) continue;
                string name = Path.GetFileName(path);
                if (models[i] is not { } model) {
                    problems.Add($"{name}: {errors[i]}");
                    whole = false;
                    continue;
                }

                var mask = new ModelMask(part.Attributes, part.Shapes);
                var key = (model, mask, race);
                DrawnModel? drawn = null;
                if (!shared.TryGetValue(key, out var same)) {
                    try { drawn = new(model, mask, scratch, outfit: worn); }
                    catch (Exception e) when (e is NotSupportedException or InvalidDataException) {
                        problems.Add($"{name}: {e.Message}");
                        whole = false;
                        continue;
                    }
                }
                if ((drawn?.Problem ?? same.Problem) is { } problem) {
                    problems.Add($"{name}: {problem}");
                    whole = false;
                }
                bool low = made is { Kind: 'b', Set: 3 };
                IReadOnlyDictionary<string, Matrix4x4>? reshape = null;
                if (race == 0) problems.Add($"{name}: its name doesn't say which race it is made for, so it isn't reshaped.");
                else if (race != input.Race && races != null) {
                    if (!low && raceError != null) {
                        problems.Add($"The race file: {raceError}");
                        raceError = null;
                        whole = false;
                    }
                    if (!low && races != RaceDeformer.None)
                        foreach (int code in new[] { input.Race, race })
                            if (!races.Knows(code)) unknown.Add(code);
                    try { if (!steps.TryGetValue(race, out reshape)) steps[race] = reshape = races.Onto(input.Race, race); }
                    catch (InvalidDataException e) { if (!low) problems.Add($"{name}: {e.Message}"); }
                }

                if (drawn == null) {
                    slots[i] = slots[i] with { Meshes = same.Meshes };
                    if (!low && same.Missing != null) missing.UnionWith(same.Missing);
                    continue;
                }
                var index = new int[model.Bones.Length];
                var shape = reshape == null ? null : new Matrix4x4[index.Length];
                for (int b = 0; b < index.Length; b++) {
                    index[b] = byName.GetValueOrDefault(model.Bones[b], -1);
                    if (shape != null) shape[b] = reshape!.GetValueOrDefault(model.Bones[b], Matrix4x4.Identity);
                }
                HashSet<string>? absent = null;
                foreach (var mesh in drawn.Meshes)
                    if (!mesh.View.Triangles.IsEmpty)
                        for (int k = 0; k < mesh.Weights.Count; k++)
                            if (mesh.Bone(k) is >= 0 and var b && index[b] < 0) (absent ??= []).Add(model.Bones[b]);
                if (!low && absent != null) missing.UnionWith(absent);

                var bound = new BoundMesh[drawn.Meshes.Length];
                void BindMesh(int m) => bound[m] = new(drawn.Meshes[m], index, shape, scratch);
                if (scratch == null) Parallel.For(0, bound.Length, Few, BindMesh);
                else for (int m = 0; m < bound.Length; m++) BindMesh(m);
                slots[i] = slots[i] with { Meshes = bound };
                shared.Add(key, (bound, drawn.Problem, absent));
            }
            return slots;
        }

        CharacterBody Project(BoundSlot[] slots, Scratch? buffers, BodyMeasures? measured) {
            var meshes = new List<BodyMesh>();
            var plans = new List<Plan>();
            int vertices = 0, corners = 0, lost = 0;
            foreach (var slot in slots) {
                var (file, path) = (slot.Input.File, slot.Input.GamePath);
                var model = BodyLabels.Model(path ?? file);
                // Point readers use the low-poly body. It isn't part of the visible surface.
                if (model is { Kind: 'b', Set: 3 }) continue;
                char kind = model?.Kind ?? ' ';
                foreach (var mesh in slot.Meshes.Span) {
                    var (triangles, used, count) = Drawn(mesh, buffers);
                    lost += (mesh.Drawn.Triangles.Length - triangles.Length) / 3;
                    if (count == 0) continue;
                    string material = mesh.Source.Material;
                    meshes.Add(new(file, path, material, BodyLabels.Of(material, kind), vertices, count, corners, triangles.Length));
                    plans.Add(new(mesh, triangles, used));
                    vertices += count;
                    corners += triangles.Length;
                }
            }
            var issues = new List<string>(problems);
            if (missing.Count > 0) issues.Add($"The skeleton lacks bones the models follow: {string.Join(", ", missing)}.");
            if (lost > 0) issues.Add($"{lost} triangles follow no bone or lie over {Far} m away and are left out.");
            if (unknown.Count > 0) issues.Add($"The race file lacks race {string.Join(", ", unknown)}, so models aren't reshaped for it.");

            var body = new CharacterBody(bones, byName, [.. meshes], vertices, corners, [.. issues], buffers, measured) { Whole = whole, Race = input.Race };
            var labels = Labels(bones);
            void FillMesh(int i) => Fill(body, body.Meshes[i], plans[i], labels);
            if (buffers == null) Parallel.For(0, plans.Count, Few, FillMesh);
            else for (int i = 0; i < plans.Count; i++) FillMesh(i);
            return body;
        }
    }

    /// <summary>Forgets one file, including a read in progress. A model already in use stays valid.</summary>
    public void Invalidate(string file) {
        var name = Canonical(file);
        lock (files)
            foreach (var key in files.Keys)
                if (key.File == name) files.Remove(key);
    }

    /// <summary>Forgets all files, including reads in progress.</summary>
    public void Forget() {
        lock (files) files.Clear();
    }

    /// <summary>Used maps a view vertex to its place in the body mesh, from 1. Zero or less stays out.</summary>
    sealed record Plan(BoundMesh Mesh, ReadOnlyMemory<int> Triangles, ArraySegment<int> Used);

    // Reject a whole triangle when one corner can't follow. The distance check is in the file's race.
    static (ReadOnlyMemory<int> Triangles, ArraySegment<int> Used, int Count) Drawn(BoundMesh mesh, Scratch? scratch) {
        var triangles = mesh.Drawn.Triangles.Span;
        var vertices = mesh.Vertices.Span;
        var used = scratch?.Piece<int>(vertices.Length) ?? new int[vertices.Length];
        for (int i = 0; i < vertices.Length; i++) {
            int v = mesh.Drawn.OriginalVertices.Span[i];
            if (mesh.Source.Slots != 0 && vertices[i].Count == 0 || !(mesh.Source.Positions.Span[v].Length() < Far)) used[i] = -1;
        }
        int count = 0, kept = 0;
        ArraySegment<int> good = default;
        for (int t = 0; t < triangles.Length; t += 3) {
            var corners = triangles.Slice(t, 3);
            if (used[corners[0]] < 0 || used[corners[1]] < 0 || used[corners[2]] < 0) {
                if (good.Array == null) {
                    good = scratch?.Piece<int>(triangles.Length) ?? new int[triangles.Length];
                    triangles[..t].CopyTo(good.AsSpan());
                }
                continue;
            }
            foreach (int v in corners) {
                if (used[v] == 0) used[v] = ++count;
                if (good.Array != null) good[kept] = v;
                kept++;
            }
        }
        return (good.Array == null ? mesh.Drawn.Triangles : good.AsMemory(0, kept), used, count);
    }

    static void Fill(CharacterBody body, BodyMesh place, Plan plan, (BodyArea Area, BodySide Side)[] labels) {
        const int slots = CharacterBody.Slots;
        var mesh = plan.Mesh;
        var triangles = plan.Triangles.Span;
        for (int c = 0; c < triangles.Length; c++)
            body.Corners[place.FirstCorner + c] = place.FirstVertex + plan.Used[triangles[c]] - 1;
        int areas = Enum.GetValues<BodyArea>().Length;
        Span<int> shares = stackalloc int[areas], sides = stackalloc int[areas * 3];
        for (int v = 0; v < plan.Used.Count; v++) {
            if (plan.Used[v] <= 0) continue;
            int to = place.FirstVertex + plan.Used[v] - 1;
            var bones = body.SkinBones.AsSpan(to * slots, slots);
            var weights = body.SkinWeights.AsSpan(to * slots, slots);
            ref readonly var vertex = ref mesh.Vertices.Span[v];
            int count = vertex.Count;
            var holds = mesh.Influences.Span.Slice(vertex.FirstInfluence, count);
            // Round from the file's integers. Rounding the normalised floats can change a tie by one.
            int width = mesh.Source.Slots;
            var from = mesh.Source.Weights.Span.Slice(mesh.Drawn.OriginalVertices.Span[v] * width, width);
            int total = 0, main = 0, given = 0;
            foreach (var hold in holds) total += from[hold.Slot];
            for (int k = 0; k < count; k++) {
                bones[k] = holds[k].Bone;
                weights[k] = (byte)((from[holds[k].Slot] * 255 + total / 2) / total);
                given += weights[k];
                if (weights[k] > weights[main]) main = k;
            }
            // A mesh no bone moves goes with the character, on the root.
            weights[main] = (byte)(weights[main] + 255 - given);
            body.Rest[to] = vertex.Rest;
            body.Normals[to] = vertex.Normal;

            // The area most of its weight is on, all of the area's bones together. Breasts, butt and groin sit on
            // the trunk's bones and never have much over half themselves, so from a quarter it is theirs.
            shares.Clear();
            sides.Clear();
            for (int k = 0; k < Math.Max(count, 1); k++) {
                var (area, side) = labels[bones[k]];
                shares[(int)area] += weights[k];
                sides[(int)area * 3 + (int)side] += weights[k];
            }
            foreach (var detail in (ReadOnlySpan<BodyArea>)[BodyArea.Breast, BodyArea.Butt, BodyArea.Groin])
                if (shares[(int)detail] >= 64) shares[(int)detail] += 256;
            int where = Largest(shares);
            body.Areas[to] = (BodyArea)where is BodyArea.Chest or BodyArea.Belly && body.Normals[to].Z < 0 ? BodyArea.Back : (BodyArea)where;
            body.Sides[to] = (BodySide)Largest(sides.Slice(where * 3, 3));
        }
    }

    static int Largest(ReadOnlySpan<int> shares) {
        int best = 0;
        for (int i = 1; i < shares.Length; i++)
            if (shares[i] > shares[best]) best = i;
        return best;
    }

    // The body projection uses each partial's own reference matrix. Skin chains follow their nearest
    // body ancestor instead, composing scale and rotation separately as the game does.
    static (Bone[] Bones, Dictionary<string, int> ByName, BoneTransform[] Anchored) Merge(
        CapturedPartial[] partials, bool skin, List<(int, int)>? indices) {
        var bones = new List<Bone>();
        var byName = new Dictionary<string, int>(StringComparer.Ordinal);
        var rest = new List<BoneTransform>();
        int main = 0;
        foreach (var (ordinal, skeleton) in partials) {
            var at = new Matrix4x4[skeleton.Bones.Length];
            var chain = skin ? new BoneTransform[at.Length] : [];
            for (int b = 0; b < at.Length; b++) {
                int parent = skeleton.Parents[b];
                if (parent >= b) throw new ArgumentException("A bone comes before its parent.", nameof(partials));
                var local = skeleton.Reference[b];
                string name = skeleton.Bones[b];
                at[b] = parent >= 0 ? local.Matrix * at[parent] : local.Matrix;
                if (skin) {
                    if (byName.TryGetValue(name, out int anchor) && anchor < main) chain[b] = rest[anchor];
                    else if (parent < 0) chain[b] = local with { Turn = Quaternion.Normalize(local.Turn) };
                    else {
                        var above = chain[parent];
                        chain[b] = new(above.At + Vector3.Transform(local.At * above.Scale, above.Turn),
                            Quaternion.Normalize(above.Turn * local.Turn), above.Scale * local.Scale);
                    }
                }
                if (!byName.TryAdd(name, bones.Count)) continue;
                indices?.Add((ordinal, b));
                bones.Add(new(name, parent >= 0 ? byName[skeleton.Bones[parent]] : -1, at[b]));
                if (skin) rest.Add(chain[b]);
            }
            if (ordinal == 0) main = bones.Count;
        }
        return ([.. bones], byName, [.. rest]);
    }

    static (BodyArea Area, BodySide Side)[] Labels(Bone[] bones) {
        var labels = new (BodyArea Area, BodySide Side)[bones.Length];
        for (int b = 0; b < bones.Length; b++) {
            labels[b] = (BodyLabels.Area(bones[b].Name), BodyLabels.Side(bones[b].Name));
            if (labels[b].Area == BodyArea.None && bones[b].Parent >= 0) labels[b] = labels[bones[b].Parent];
        }
        return labels;
    }

    static string Canonical(string file) {
        if (Path.IsPathRooted(file)) {
            string path = Path.GetFullPath(file);
            return OperatingSystem.IsWindows() ? path.ToUpperInvariant() : path;
        }
        // A caller can also give us an opaque key instead of a game path.
        return file.Contains('/') || file.Contains('\\') ? file.Replace('\\', '/').ToLowerInvariant() : file;
    }

    static FileKey Key(string file, bool race) {
        string name = Canonical(file);
        if (!Path.IsPathRooted(file)) return new(name, 0, 0, race);
        var info = new FileInfo(file);
        if (!info.Exists) throw new FileNotFoundException("the file isn't there.");
        return new(name, info.Length, info.LastWriteTimeUtc.Ticks, race);
    }

    IKept Load(string file, bool race, Scratch? scratch) {
        // A redraw can overtake a read. Pick up its replacement now, before the body's next retry.
        for (int attempt = 0; attempt < 3; attempt++)
            if (TryLoad(file, race, scratch) is { } made) return made;
        throw new IOException("The file changed while it was being read.");
    }

    // Null means only that this revision is gone. Other failures go back to the caller.
    IKept? TryLoad(string file, bool race, Scratch? scratch) {
        var key = Key(file, race);
        Entry entry;
        Lazy<IKept?> opening;
        lock (files) {
            if (files.TryGetValue(key, out var known) && known.Live != null && known.Live.TryGetTarget(out var live))
                return Use(known, live, scratch == null);
            if (known?.Opening == null) {
                if (files.Count >= sweepAt) {
                    foreach (var (old, value) in files)
                        if (value.Live != null && !value.Live.TryGetTarget(out _)) files.Remove(old);
                    sweepAt = Math.Max(64, files.Count * 2);
                }
                known = files[key] = new();
                known.Opening = new(() => Decode(file, key, scratch, known));
            }
            entry = known;
            opening = entry.Opening!;
        }

        // Neither reading the bytes nor waiting for another caller may block a different file.
        var made = opening.Value;
        lock (files) {
            if (files.GetValueOrDefault(key) != entry) return null;
            if (made == null) {
                files.Remove(key);
                return null;
            }
            if (entry.Opening != null) {
                entry.Opening = null;
                entry.Live = new(made);
                FilesRead++;
            }
            return Use(entry, made, scratch == null);
        }
    }

    IKept? Decode(string file, FileKey key, Scratch? scratch, Entry entry) {
        bool disk = Path.IsPathRooted(file);
        try {
            IKept made;
            if (key.Race || !disk) {
                // A race file keeps its bytes.
                var bytes = (disk ? File.ReadAllBytes(file) : gameFile(file)) ?? throw new FileNotFoundException("the game has no such file.");
                made = key.Race ? new RaceDeformer(bytes) : DecodedModel.Read(bytes);
            } else {
                using var handle = File.OpenHandle(file);
                int size = checked((int)RandomAccess.GetLength(handle));
                using var lent = scratch == null ? new Rented<byte>(size) : default;
                var bytes = scratch != null ? scratch.File(size).AsSpan(0, size) : lent.Span;
                Whole(handle, bytes);
                made = DecodedModel.Read(bytes);
            }
            return disk && Key(file, key.Race) != key ? null : made;
        } catch {
            // Even a decode error may belong to a file that has already been replaced.
            lock (files) {
                if (files.GetValueOrDefault(key) != entry) return null;
                files.Remove(key);
            }
            if (disk && Key(file, key.Race) != key) return null;
            throw;
        }
    }

    // A measuring can use any live model, but doesn't keep it for the next person.
    IKept Use(Entry entry, IKept value, bool keep) {
        entry.Used = ++clock;
        if (keep && entry.Kept == null && value.Bytes <= (value is RaceDeformer ? MostRaces : Most)) {
            entry.Kept = value;
            if (value is RaceDeformer) Trim(MostRaces, true);
            Trim(Most, false);
        }
        return value;
    }

    // Eviction drops just the reader's reference. A caller may still have the same file.
    void Trim(long most, bool races) {
        var kept = files.Values.Where(e => e.Kept != null && (!races || e.Kept is RaceDeformer));
        for (long over = kept.Sum(e => e.Kept!.Bytes) - most; over > 0;) {
            var oldest = kept.MinBy(e => e.Used)!;
            over -= oldest.Kept!.Bytes;
            oldest.Kept = null;
        }
    }

    static void Whole(Microsoft.Win32.SafeHandles.SafeFileHandle handle, Span<byte> bytes) {
        for (int at = 0; at < bytes.Length;) {
            int read = RandomAccess.Read(handle, bytes[at..], at);
            if (read == 0) throw new EndOfStreamException("the file ends too early.");
            at += read;
        }
    }
}
