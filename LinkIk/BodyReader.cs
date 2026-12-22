using System.Numerics;

namespace LinkIk;

/// <summary>
/// Reads characters' bodies from their model files. Models and race files are kept, so a change of gloves reads
/// one file. gameFile gives the bytes of a path in the game's own files, null if there is none, and is called from
/// several threads. Any thread, but not the game's: a whole outfit takes a few tenths of a second.
/// </summary>
public sealed class BodyReader(Func<string, byte[]?> gameFile) {
    const int KeptFiles = 128;
    /// <summary>Metres from the character's root. What lies further off at rest is a broken vertex.</summary>
    const float Far = 20;

    readonly record struct FileKey(string File, long Length, long Written, uint Attributes, uint Shapes);
    readonly Dictionary<FileKey, (object Value, long Used)> kept = [];
    long clock;

    /// <summary>How many files were read and decoded so far.</summary>
    public int FilesRead { get; private set; }

    public CharacterBody Read(CharacterInput input) {
        var problems = new List<string>();
        var (bones, byName) = Merge(input.Skeletons);
        if (bones.Length is 0 or > ushort.MaxValue) throw new ArgumentException("A character needs a skeleton.", nameof(input));
        var labels = Labels(bones);

        var shown = input.Models.Where(m => !m.Hidden).ToArray();
        var loads = new (DrawnModel? Model, string? Problem)[shown.Length];
        Parallel.For(0, shown.Length, i => loads[i] =
            Load(shown[i].File, shown[i].Attributes, shown[i].Shapes, bytes => DrawnModel.Read(bytes, shown[i].Attributes, shown[i].Shapes)));

        // Lay the meshes out one after the other, then fill them side by side.
        var meshes = new List<BodyMesh>();
        var plans = new List<Plan>();
        int vertices = 0, corners = 0, lost = 0;
        bool whole = true;
        RaceDeformer? races = null;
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
            var made = BodyLabels.Model(path ?? file);
            // The low-poly body the game loads beside the others and never draws.
            if (made is { Kind: 'b', Set: 3 }) continue;
            IReadOnlyDictionary<string, Matrix4x4>? reshape = null;
            if (made == null) problems.Add($"{name}: its name doesn't say which race it is made for, so it isn't reshaped.");
            else if (made.Value.Race != input.Race) {
                if (races == null) {
                    (races, var problem) = Load(input.RaceFile ?? RaceDeformer.GamePath, 0, 0, bytes => new RaceDeformer(bytes));
                    if (problem != null) problems.Add($"The race file: {problem}");
                    whole &= problem == null;
                    // Without one nothing is reshaped, and saying so once is enough.
                    races ??= RaceDeformer.None;
                }
                if (races != RaceDeformer.None)
                    foreach (int race in new[] { input.Race, made.Value.Race })
                        if (!races.Knows(race)) unknown.Add(race);
                try { reshape = races.Onto(input.Race, made.Value.Race); }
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
                var (triangles, used, count) = Drawn(mesh, index);
                lost += (mesh.Triangles.Length - triangles.Length) / 3;
                if (count == 0) continue;
                meshes.Add(new(file, path, mesh.Material, BodyLabels.Of(mesh.Material, made?.Kind ?? ' '), vertices, count, corners, triangles.Length));
                plans.Add(new(mesh, triangles, used, index, reshape == null ? null : shape));
                vertices += count;
                corners += triangles.Length;
            }
        }
        if (missing.Count > 0) problems.Add($"The skeleton lacks bones the models follow: {string.Join(", ", missing)}.");
        if (lost > 0) problems.Add($"{lost} triangles follow no bone or lie over {Far} m away and are left out.");
        if (unknown.Count > 0) problems.Add($"The race file lacks race {string.Join(", ", unknown)}, so models aren't reshaped for it.");

        var body = new CharacterBody(bones, byName, [.. meshes], vertices, corners, [.. problems]) { Whole = whole, Race = input.Race };
        Parallel.For(0, plans.Count, i => Fill(body, body.Meshes[i], plans[i], labels));
        return body;
    }

    /// <summary>Forgets the files read, so the next body reads them again.</summary>
    public void Forget() {
        lock (kept) kept.Clear();
    }

    /// <summary>Used is per vertex of the mesh its place among the drawn ones, from 1, or 0.</summary>
    sealed record Plan(DrawnMesh Mesh, int[] Triangles, int[] Used, int[] Bones, Matrix4x4[]? Reshape);

    // The triangles whose corners all have a bone to follow and a sound place, and the vertices they use. Nothing
    // says where any other vertex would be. A mesh no bone moves is drawn whole.
    static (int[] Triangles, int[] Used, int Count) Drawn(DrawnMesh mesh, int[] bones) {
        var follows = new bool[mesh.Positions.Length];
        for (int v = 0; v < follows.Length; v++) {
            follows[v] = mesh.Slots == 0;
            for (int k = v * mesh.Slots; k < (v + 1) * mesh.Slots; k++)
                follows[v] |= mesh.Bones[k] >= 0 && bones[mesh.Bones[k]] >= 0;
            follows[v] &= mesh.Positions[v].Length() < Far;
        }
        var triangles = new List<int>(mesh.Triangles.Length);
        var used = new int[follows.Length];
        int count = 0;
        for (int t = 0; t < mesh.Triangles.Length; t += 3) {
            var corners = mesh.Triangles.AsSpan(t, 3);
            if (!follows[corners[0]] || !follows[corners[1]] || !follows[corners[2]]) continue;
            foreach (int v in corners) {
                if (used[v] == 0) used[v] = ++count;
                triangles.Add(v);
            }
        }
        return ([.. triangles], used, count);
    }

    static void Fill(CharacterBody body, BodyMesh place, Plan plan, (BodyArea Area, BodySide Side)[] labels) {
        const int slots = CharacterBody.Slots;
        var mesh = plan.Mesh;
        for (int c = 0; c < plan.Triangles.Length; c++)
            body.Corners[place.FirstCorner + c] = place.FirstVertex + plan.Used[plan.Triangles[c]] - 1;
        int areas = Enum.GetValues<BodyArea>().Length;
        Span<int> shares = stackalloc int[areas], sides = stackalloc int[areas * 3];
        for (int v = 0; v < plan.Used.Length; v++) {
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

    // The decoded file, kept by what identifies it. A file on disk is read again when it has changed.
    (T? Value, string? Problem) Load<T>(string file, uint attributes, uint shapes, Func<byte[], T> decode) where T : class {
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
            var bytes = disk ? File.ReadAllBytes(file) : gameFile(file);
            if (bytes == null) return (null, "the game has no such file.");
            var made = decode(bytes);
            lock (kept) {
                FilesRead++;
                while (kept.Count >= KeptFiles) kept.Remove(kept.MinBy(k => k.Value.Used).Key);
                kept[key] = (made, ++clock);
            }
            return (made, null);
        } catch (Exception e) {
            // Whatever is wrong with one file, or with the caller's way to it, the rest of the body stands.
            return (null, e.Message);
        }
    }
}
