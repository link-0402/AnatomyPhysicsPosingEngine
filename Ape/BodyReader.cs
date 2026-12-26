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
    /// <summary>Metres from the character's root. What lies further off at rest is a broken vertex.</summary>
    const float Far = 20;

    readonly record struct FileKey(string File, long Length, long Written, uint Attributes, uint Shapes);
    readonly Dictionary<FileKey, (IKept Value, long Used)> kept = [];
    long clock;
    readonly Lock measuring = new();
    Scratch scratch = new();

    /// <summary>How many files were read and decoded so far.</summary>
    public int FilesRead { get; private set; }

    /// <summary>What the files kept take, about.</summary>
    internal long Kept { get { lock (kept) return kept.Values.Sum(k => k.Value.Bytes); } }

    public CharacterBody Read(CharacterInput input) => Read(input, null);

    /// <summary>
    /// The body's measures without the body, for whoever keeps many people: all on the calling thread, one at a time, and
    /// nearly without garbage. Of the files it reads only the race file is kept: it is small and most people need it, while
    /// models are rarely shared, and somebody measured needn't be read again. The buffers stay for the next one until Release.
    /// </summary>
    public BodyMeasures Measure(CharacterInput input) {
        lock (measuring) {
            using var _ = scratch.Open();
            var body = Read(input, scratch);
            return new(body, BodyShape.Measure(body, scratch), BodyParts.Measure(body, scratch));
        }
    }

    /// <summary>
    /// As Measure, and the body's surface to hit with it, or that alone. When only the surface goes wrong the measures are there all the
    /// same. The surface makes more garbage than the measures, 10 MB for the game's own clothes and about 50 for a mod's: only for who
    /// needs it.
    /// </summary>
    internal HitReading MeasureHits(CharacterInput input, bool alone) {
        lock (measuring) {
            using var _ = scratch.Open();
            var body = Read(input, scratch);
            var measures = alone ? null : new BodyMeasures(body, BodyShape.Measure(body, scratch), BodyParts.Measure(body, scratch));
            try { return new(measures, HitSurface.From(body), body.Bones, body.Whole, null); }
            catch (Exception e) { return new(measures, null, body.Bones, body.Whole, e.Message); }
        }
    }

    /// <summary>Lets go of Measure's buffers, some tens of megabytes. For when nobody is left to measure.</summary>
    public void Release() {
        lock (measuring) scratch = new();
    }

    CharacterBody Read(CharacterInput input, Scratch? scratch) {
        var problems = new List<string>();
        var (bones, byName) = Merge(input.Skeletons);
        if (bones.Length is 0 or > ushort.MaxValue) throw new ArgumentException("A character needs a skeleton.", nameof(input));
        var labels = Labels(bones);

        var shown = input.Models.Where(m => !m.Hidden).ToArray();
        var loads = new (DrawnModel? Model, string? Problem)[shown.Length];
        void Open(int i) => loads[i] = Load(shown[i].File, shown[i].Attributes, shown[i].Shapes, scratch,
            (bytes, size) => DrawnModel.Read(bytes, shown[i].Attributes, shown[i].Shapes, size, scratch));
        Each(shown.Length, Open);

        // Lay the meshes out one after the other, then fill them side by side.
        var meshes = new List<BodyMesh>();
        var plans = new List<Plan>();
        int vertices = 0, corners = 0, lost = 0;
        bool whole = true;
        RaceDeformer? races = null;
        var steps = new Dictionary<int, IReadOnlyDictionary<string, Matrix4x4>?>();
        var missing = new SortedSet<string>(StringComparer.Ordinal);
        var unknown = new SortedSet<int>();
        for (int i = 0; i < shown.Length; i++) {
            var (file, path) = (shown[i].File, shown[i].GamePath);
            string name = Path.GetFileName(path ?? file);
            if (loads[i].Model is not { } model) {
                problems.Add($"{name}: {loads[i].Problem}");
                whole = false;
                continue;
            }
            if (model.Problem != null) {
                problems.Add($"{name}: {model.Problem}");
                whole = false;
            }
            var made = BodyLabels.Model(path ?? file);
            // The low-poly body the game loads beside the others and never draws.
            if (made is { Kind: 'b', Set: 3 }) continue;
            IReadOnlyDictionary<string, Matrix4x4>? reshape = null;
            if (made == null) problems.Add($"{name}: its name doesn't say which race it is made for, so it isn't reshaped.");
            else if (made.Value.Race != input.Race) {
                if (races == null) {
                    (races, var problem) = Load(input.RaceFile ?? RaceDeformer.GamePath, 0, 0, null, (bytes, _) => new RaceDeformer(bytes));
                    if (problem != null) problems.Add($"The race file: {problem}");
                    whole &= problem == null;
                    // Without one nothing is reshaped, and saying so once is enough.
                    races ??= RaceDeformer.None;
                }
                if (races != RaceDeformer.None)
                    foreach (int race in new[] { input.Race, made.Value.Race })
                        if (!races.Knows(race)) unknown.Add(race);
                try { if (!steps.TryGetValue(made.Value.Race, out reshape)) steps[made.Value.Race] = reshape = races.Onto(input.Race, made.Value.Race); }
                catch (InvalidDataException e) { problems.Add($"{name}: {e.Message}"); }
            }

            var index = new int[model.Bones.Length];
            var shape = new Matrix4x4[index.Length];
            for (int b = 0; b < index.Length; b++) {
                index[b] = byName.GetValueOrDefault(model.Bones[b], -1);
                shape[b] = reshape != null && reshape.TryGetValue(model.Bones[b], out var m) ? m : Matrix4x4.Identity;
            }
            foreach (var mesh in model.Meshes) {
                foreach (int b in mesh.Bones)
                    if (b >= 0 && index[b] < 0) missing.Add(model.Bones[b]);
                var (triangles, used, count) = Drawn(mesh, index, scratch);
                lost += (mesh.Triangles.Count - triangles.Count) / 3;
                if (count == 0) continue;
                meshes.Add(new(file, path, mesh.Material, BodyLabels.Of(mesh.Material, made?.Kind ?? ' '), vertices, count, corners, triangles.Count));
                plans.Add(new(mesh, triangles, used, index, reshape == null ? null : shape));
                vertices += count;
                corners += triangles.Count;
            }
        }
        if (missing.Count > 0) problems.Add($"The skeleton lacks bones the models follow: {string.Join(", ", missing)}.");
        if (lost > 0) problems.Add($"{lost} triangles follow no bone or lie over {Far} m away and are left out.");
        if (unknown.Count > 0) problems.Add($"The race file lacks race {string.Join(", ", unknown)}, so models aren't reshaped for it.");

        var body = new CharacterBody(bones, byName, [.. meshes], vertices, corners, [.. problems], scratch) { Whole = whole, Race = input.Race };
        Each(plans.Count, i => Fill(body, body.Meshes[i], plans[i], labels));
        return body;

        // A reading beside the game with many people in it stays on its one thread.
        void Each(int count, Action<int> act) {
            if (scratch == null) Parallel.For(0, count, act);
            else for (int i = 0; i < count; i++) act(i);
        }
    }

    /// <summary>Forgets the files read, so the next body reads them again.</summary>
    public void Forget() {
        lock (kept) kept.Clear();
    }

    /// <summary>Used is per vertex of the mesh its place among the drawn ones, from 1, or 0.</summary>
    sealed record Plan(DrawnMesh Mesh, ArraySegment<int> Triangles, ArraySegment<int> Used, int[] Bones, Matrix4x4[]? Reshape);

    // The triangles whose corners all have a bone to follow and a sound place, and the vertices they use. Nothing
    // says where any other vertex would be. A mesh no bone moves is drawn whole.
    static (ArraySegment<int> Triangles, ArraySegment<int> Used, int Count) Drawn(DrawnMesh mesh, int[] bones, Scratch? scratch) {
        var follows = Take<bool>(mesh.Positions.Count);
        for (int v = 0; v < follows.Count; v++) {
            follows[v] = mesh.Slots == 0;
            for (int k = v * mesh.Slots; k < (v + 1) * mesh.Slots; k++)
                follows[v] |= mesh.Bones[k] >= 0 && bones[mesh.Bones[k]] >= 0;
            follows[v] &= mesh.Positions[v].Length() < Far;
        }
        // Nearly always that is all of them.
        bool whole = true;
        foreach (int v in mesh.Triangles.AsSpan()) whole &= follows[v];
        var triangles = whole ? mesh.Triangles : Take<int>(mesh.Triangles.Count);
        var used = Take<int>(follows.Count);
        int count = 0, kept = 0;
        for (int t = 0; t < mesh.Triangles.Count; t += 3) {
            var corners = mesh.Triangles.AsSpan(t, 3);
            if (!follows[corners[0]] || !follows[corners[1]] || !follows[corners[2]]) continue;
            foreach (int v in corners) {
                if (used[v] == 0) used[v] = ++count;
                if (!whole) triangles[kept] = v;
                kept++;
            }
        }
        return (triangles[..kept], used, count);

        ArraySegment<T> Take<T>(int length) => scratch != null ? scratch.Piece<T>(length) : new T[length];
    }

    static void Fill(CharacterBody body, BodyMesh place, Plan plan, (BodyArea Area, BodySide Side)[] labels) {
        const int slots = CharacterBody.Slots;
        var mesh = plan.Mesh;
        for (int c = 0; c < plan.Triangles.Count; c++)
            body.Corners[place.FirstCorner + c] = place.FirstVertex + plan.Used[plan.Triangles[c]] - 1;
        int areas = Enum.GetValues<BodyArea>().Length;
        Span<int> shares = stackalloc int[areas], sides = stackalloc int[areas * 3];
        for (int v = 0; v < plan.Used.Count; v++) {
            if (plan.Used[v] == 0) continue;
            int to = place.FirstVertex + plan.Used[v] - 1;
            var bones = body.SkinBones.AsSpan(to * slots, slots);
            var weights = body.SkinWeights.AsSpan(to * slots, slots);
            var from = mesh.Weights.AsSpan(v * mesh.Slots, mesh.Slots);
            var names = mesh.Bones.AsSpan(v * mesh.Slots, mesh.Slots);
            // Bones the skeleton lacks leave their share to the others.
            int total = 0, count = 0, main = 0;
            for (int k = 0; k < mesh.Slots; k++)
                if (names[k] >= 0 && plan.Bones[names[k]] >= 0) total += from[k];
            Matrix4x4 shape = default;
            int given = 0;
            for (int k = 0; k < mesh.Slots && total > 0; k++) {
                if (from[k] == 0 || names[k] < 0 || plan.Bones[names[k]] < 0) continue;
                bones[count] = (ushort)plan.Bones[names[k]];
                weights[count] = (byte)((from[k] * 255 + total / 2) / total);
                given += weights[count];
                if (weights[count] > weights[main]) main = count;
                if (plan.Reshape != null) shape += plan.Reshape[names[k]] * ((float)from[k] / total);
                count++;
            }
            // A mesh no bone moves goes with the character, on the root.
            if (count == 0) shape = Matrix4x4.Identity;
            weights[main] = (byte)(weights[main] + 255 - given);

            body.Rest[to] = mesh.Positions[v];
            body.Normals[to] = mesh.Normals[v];
            if (plan.Reshape != null) {
                body.Rest[to] = Vector3.Transform(mesh.Positions[v], shape);
                var normal = Vector3.TransformNormal(mesh.Normals[v], shape);
                body.Normals[to] = normal.LengthSquared() > 1e-12f ? Vector3.Normalize(normal) : default;
            }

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

    // All the skeletons' bones in one list. The skeletons repeat the bones they hang from (a face's head bone):
    // the first to name one, the body, gives it.
    static (Bone[] Bones, Dictionary<string, int> ByName) Merge(SkeletonInput[] skeletons) {
        var bones = new List<Bone>();
        var byName = new Dictionary<string, int>(StringComparer.Ordinal);
        foreach (var skeleton in skeletons) {
            var at = new Matrix4x4[skeleton.Bones.Length];
            for (int b = 0; b < at.Length; b++) {
                int parent = skeleton.Parents[b];
                if (parent >= b) throw new ArgumentException("A bone comes before its parent.", nameof(skeletons));
                at[b] = parent >= 0 ? skeleton.Reference[b].Matrix * at[parent] : skeleton.Reference[b].Matrix;
                if (byName.TryAdd(skeleton.Bones[b], bones.Count))
                    bones.Add(new(skeleton.Bones[b], parent >= 0 ? byName[skeleton.Bones[parent]] : -1, at[b]));
            }
        }
        return ([.. bones], byName);
    }

    static (BodyArea Area, BodySide Side)[] Labels(Bone[] bones) {
        var labels = new (BodyArea Area, BodySide Side)[bones.Length];
        for (int b = 0; b < bones.Length; b++) {
            labels[b] = (BodyLabels.Area(bones[b].Name), BodyLabels.Side(bones[b].Name));
            if (labels[b].Area == BodyArea.None && bones[b].Parent >= 0) labels[b] = labels[bones[b].Parent];
        }
        return labels;
    }

    // The decoded file, kept by what identifies it. A file on disk is read again when it has changed. With scratch it is read
    // into that and not kept.
    (T? Value, string? Problem) Load<T>(string file, uint attributes, uint shapes, Scratch? scratch, Func<byte[], int, T> decode) where T : class, IKept {
        try {
            bool disk = Path.IsPathRooted(file);
            var info = disk ? new FileInfo(file) : null;
            if (info is { Exists: false }) return (null, "the file isn't there.");
            var key = new FileKey(file, info?.Length ?? 0, info?.LastWriteTimeUtc.Ticks ?? 0, attributes, shapes);
            lock (kept)
                if (kept.TryGetValue(key, out var known) && known.Value is T value) {
                    kept[key] = (value, ++clock);
                    return (value, null);
                }
            int size = 0;
            var bytes = !disk ? gameFile(file) : scratch != null ? Whole(file, scratch, out size) : File.ReadAllBytes(file);
            if (bytes == null) return (null, "the game has no such file.");
            var made = decode(bytes, disk && scratch != null ? size : bytes.Length);
            lock (kept) {
                FilesRead++;
                if (scratch != null) return (made, null);
                kept[key] = (made, ++clock);
                Trim(MostRaces, k => k is RaceDeformer);
                Trim(Most, _ => true);
            }
            return (made, null);
        } catch (Exception e) {
            // Whatever is wrong with one file, or with the caller's way to it, the rest of the body stands.
            return (null, e.Message);
        }
    }

    // Until these take no more than that, the longest unused first.
    void Trim(long most, Func<IKept, bool> which) {
        for (long over = kept.Values.Where(k => which(k.Value)).Sum(k => k.Value.Bytes) - most; over > 0;) {
            var (oldest, (value, _)) = kept.Where(k => which(k.Value.Value)).MinBy(k => k.Value.Used);
            over -= value.Bytes;
            kept.Remove(oldest);
        }
    }

    static byte[] Whole(string file, Scratch scratch, out int size) {
        using var handle = File.OpenHandle(file);
        size = checked((int)RandomAccess.GetLength(handle));
        var bytes = scratch.File(size);
        for (int at = 0; at < size;) {
            int read = RandomAccess.Read(handle, bytes.AsSpan(at, size - at), at);
            if (read == 0) throw new EndOfStreamException("the file ends too early.");
            at += read;
        }
        return bytes;
    }
}
