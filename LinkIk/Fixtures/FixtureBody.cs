using System.Numerics;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text.Json;
using Microsoft.Win32.SafeHandles;

namespace LinkIk.Fixtures;

/// <summary>A body generation's skin (section 4.1) and its surface mesh arrays (section 5).</summary>
public sealed class FixtureSkin {
    internal Vector3[] rest = [], normal = [];
    internal ushort[] slots = [];
    internal byte[] weights = [], kind = [], area = [], armSide = [], ownSkin = [], pieceSheet = [];
    internal int[] model = [], point = [], weld = [], piece = [], triangles = [];
    internal sbyte[] pieceSign = [];
    internal Matrix4x4[] bindInverse = [];

    public required IReadOnlyList<FixtureSlot> Slots { get; init; }
    public required IReadOnlyList<FixtureCapsule> Capsules { get; init; }
    public required IReadOnlyList<int> ChecksumVertices { get; init; }
    public required string File { get; init; }
    public required string GeometryHash { get; init; }
    public required int Vertices { get; init; }
    public required int Triangles { get; init; }
    public required int Pieces { get; init; }
    public required IReadOnlyDictionary<int, string> KindNames { get; init; }
    public required IReadOnlyDictionary<int, string> AreaNames { get; init; }

    public ReadOnlySpan<Vector3> Rest => rest;
    public ReadOnlySpan<Vector3> Normal => normal;
    /// <summary>8 per vertex: vertex v's influence k is at v * 8 + k.</summary>
    public ReadOnlySpan<ushort> SlotIndices => slots;
    public ReadOnlySpan<byte> Weights => weights;
    public ReadOnlySpan<byte> Kind => kind;
    public ReadOnlySpan<byte> Area => area;
    public ReadOnlySpan<byte> ArmSide => armSide;
    public ReadOnlySpan<byte> OwnSkin => ownSkin;
    public ReadOnlySpan<int> Model => model;
    public ReadOnlySpan<int> Point => point;
    public ReadOnlySpan<int> Weld => weld;
    public ReadOnlySpan<int> Piece => piece;
    /// <summary>3 corners per triangle.</summary>
    public ReadOnlySpan<int> TriangleCorners => triangles;
    public ReadOnlySpan<sbyte> PieceSign => pieceSign;
    public ReadOnlySpan<byte> PieceSheet => pieceSheet;
    /// <summary>Section 7's BindInv per slot: its bind's inverse, the identity for a null bind.</summary>
    public ReadOnlySpan<Matrix4x4> BindInverse => bindInverse;

    public Triangle Triangle(int t) => new(triangles[3 * t], triangles[3 * t + 1], triangles[3 * t + 2]);
    /// <summary>Section 4.1: a triangle's piece is its first corner's.</summary>
    public int TrianglePiece(int t) => piece[triangles[3 * t]];
}

/// <summary>One pose record (section 6), read whole on demand. Integer slots are reinterpreted bits.</summary>
public sealed class FixtureRecord {
    readonly float[] data;
    public FixtureBody Body { get; }
    public int Index { get; }
    public int Frame => BitConverter.SingleToInt32Bits(data[0]);
    public FixtureFlags Flags => (FixtureFlags)BitConverter.SingleToInt32Bits(data[1]);
    public ReadOnlySpan<float> Floats => data;

    internal FixtureRecord(FixtureBody body, int index, float[] data) {
        Body = body;
        Index = index;
        this.data = data;
    }

    /// <summary>The body records this stage and its read bit is set.</summary>
    public bool Has(string stage) => Body.Slot(stage) >= 0 && (Flags & FixtureStage.Read(stage)) != 0;
    /// <summary>The main pose and every other skeleton's pose were in model-space sync at this stage.</summary>
    public bool InSync(string stage) =>
        (Flags & FixtureStage.Sync(stage)) != 0 && (Flags & FixtureStage.OtherStale(stage)) == 0;

    public FixtureTransform Root(int slot) => At(Body.Layout.RootOffset + StageSlot(slot) * 10);
    public FixtureTransform Root(string stage) => Root(Body.SlotOf(stage));

    /// <summary>Bone b's model-space transform at stage slot s: floats bonesOffset + (s·N + b)·10.</summary>
    public FixtureTransform Bone(int slot, int bone) {
        if ((uint)bone >= (uint)Body.Bones.Count) throw new ArgumentOutOfRangeException(nameof(bone));
        return At(Body.Layout.BonesOffset + (StageSlot(slot) * Body.Bones.Count + bone) * 10);
    }

    /// <summary>Main bone b's delta (affine, model space); the identity for the other skeletons' bones.</summary>
    public Matrix4x4 Delta(int bone) {
        if ((uint)bone >= (uint)Body.Bones.Count) throw new ArgumentOutOfRangeException(nameof(bone));
        if (bone >= Body.MainBones) return Matrix4x4.Identity;
        var d = data.AsSpan(Body.Layout.DeltaOffset + bone * 12, 12);
        return new(d[0], d[1], d[2], 0, d[3], d[4], d[5], 0, d[6], d[7], d[8], 0, d[9], d[10], d[11], 1);
    }

    /// <summary>The writer's skinned model-space position of checksumVertices[i] at stage out.</summary>
    public Vector3 Checksum(int i) {
        if ((uint)i >= (uint)Body.Layout.ChecksumCount) throw new ArgumentOutOfRangeException(nameof(i));
        var c = data.AsSpan(Body.Layout.ChecksumOffset + i * 3, 3);
        return new(c[0], c[1], c[2]);
    }

    int StageSlot(int slot) =>
        (uint)slot < (uint)Body.Stages.Count ? slot : throw new ArgumentOutOfRangeException(nameof(slot));

    FixtureTransform At(int offset) {
        var f = data.AsSpan(offset, 10);
        return new(new(f[0], f[1], f[2]), new(f[3], f[4], f[5], f[6]), new(f[7], f[8], f[9]));
    }
}

/// <summary>One body generation: body-&lt;g&gt;.json, body-&lt;g&gt;.bin and the records of pose-&lt;g&gt;.bin.</summary>
public sealed class FixtureBody : IDisposable {
    readonly SafeFileHandle pose;
    readonly string poseFile;
    bool[]? used;

    public FixtureBodyEntry Entry { get; }
    public int Gen => Entry.Gen;
    public string Role => Entry.Role;
    public int ObjectIndex => Entry.ObjectIndex;
    public int Race { get; }
    public IReadOnlyList<string> Stages { get; }
    public IReadOnlyList<FixtureBone> Bones { get; }
    /// <summary>M: the first M bones are the main skeleton's.</summary>
    public int MainBones { get; }
    public FixtureLayout Layout { get; }
    /// <summary>Null when the body had no surface mesh yet.</summary>
    public FixtureSkin? Skin { get; }
    /// <summary>Whole records in pose-&lt;g&gt;.bin. Fewer than Entry.Records when the recording was cut short.</summary>
    public int Complete { get; }
    /// <summary>Records belonging to the frames that were loaded.</summary>
    public int Loaded { get; internal set; }
    internal FixtureFlags[] flags = [];
    /// <summary>A loaded record's flags, read at load without reading the record.</summary>
    public FixtureFlags Flags(int record) => flags[record];

    public int Slot(string stage) {
        for (int i = 0; i < Stages.Count; i++) if (Stages[i] == stage) return i;
        return -1;
    }

    public int SlotOf(string stage) => Slot(stage) is >= 0 and var slot ? slot :
        throw new ArgumentException($"Generation {Gen} does not record stage '{stage}'.", nameof(stage));

    FixtureBody(FixtureBodyEntry entry, int race, string[] stages, FixtureBone[] bones, int main, FixtureLayout layout,
        FixtureSkin? skin, SafeFileHandle pose, string poseFile, int complete) {
        Entry = entry;
        Race = race;
        Stages = stages;
        Bones = bones;
        MainBones = main;
        Layout = layout;
        Skin = skin;
        this.pose = pose;
        this.poseFile = poseFile;
        Complete = complete;
    }

    public void Dispose() => pose.Dispose();

    /// <summary>Reads record k from disk. Thread-safe; nothing of the pose file is kept in memory.</summary>
    public FixtureRecord Record(int index) {
        if ((uint)index >= (uint)Loaded) throw new ArgumentOutOfRangeException(nameof(index),
            $"Generation {Gen} has {Loaded} loaded records.");
        var data = new float[Layout.Floats];
        ReadAt(MemoryMarshal.AsBytes(data.AsSpan()), (long)index * Layout.Bytes);
        return new(this, index, data);
    }

    internal (int Frame, int Flags) Head(int index) {
        Span<int> head = stackalloc int[2];
        ReadAt(MemoryMarshal.AsBytes(head), (long)index * Layout.Bytes);
        return (head[0], head[1]);
    }

    void ReadAt(Span<byte> into, long offset) {
        while (into.Length > 0) {
            int read = RandomAccess.Read(pose, into, offset);
            if (read <= 0) throw new FixtureException($"{poseFile}: byte {offset}: unexpected end of file");
            into = into[read..];
            offset += read;
        }
    }

    // ---- Skinning (sections 7, 8, 12) ----

    /// <summary>
    /// Section 7's m(slot) = BindInv(slot) · Bone(bone(slot)) · Delta(bone(slot)) for every skin slot at
    /// stage slot s. All NaN for a slot that contributes nothing: not recorded, or its bone has a
    /// non-finite float at this stage. The plain formula: no kiss-drawn branch.
    /// </summary>
    public Matrix4x4[] SkinMatrices(FixtureRecord record, int slot) {
        var skin = RequireSkin();
        var m = new Matrix4x4[skin.Slots.Count];
        for (int i = 0; i < m.Length; i++) {
            int bone = skin.Slots[i].Bone;
            if (bone < 0 || record.Bone(slot, bone) is not { IsFinite: true } t) {
                m[i] = Fixture.NaNMatrix;
                continue;
            }
            m[i] = skin.bindInverse[i] * t.Matrix * record.Delta(bone);
        }
        return m;
    }

    /// <summary>
    /// Section 7: a vertex's model-space position and normal from SkinMatrices. False (and NaN) when
    /// under 1/100 of a full weight is found.
    /// </summary>
    public bool TrySkin(ReadOnlySpan<Matrix4x4> m, int vertex, out Vector3 position, out Vector3 normal) {
        var skin = RequireSkin();
        float total = 0;
        Vector3 p = default, n = default;
        for (int k = 0; k < 8; k++) {
            float w = skin.weights[vertex * 8 + k];
            int s = skin.slots[vertex * 8 + k];
            if (w == 0 || s >= m.Length || float.IsNaN(m[s].M44)) continue;
            total += w;
            p += w * Vector3.Transform(skin.rest[vertex], m[s]);
            n += w * Vector3.TransformNormal(skin.normal[vertex], m[s]);
        }
        if (!(total > 2.55f)) {
            position = normal = new(float.NaN);
            return false;
        }
        position = p / total;
        normal = Vector3.Normalize(n);
        return true;
    }

    /// <summary>
    /// Section 12: the spot at {tri, bary, sign}, model space. False when a corner fails to skin
    /// (the format doesn't say; no spot is made from two corners).
    /// </summary>
    public bool TrySpot(ReadOnlySpan<Matrix4x4> m, int tri, Vector3 bary, float sign, out Vector3 at, out Vector3 facing) {
        var t = RequireSkin().Triangle(tri);
        at = facing = new(float.NaN);
        if (!TrySkin(m, t.A, out var a, out var na) || !TrySkin(m, t.B, out var b, out var nb) ||
            !TrySkin(m, t.C, out var c, out var nc)) return false;
        at = a * bary.X + b * bary.Y + c * bary.Z;
        var n = na * bary.X + nb * bary.Y + nc * bary.Z;
        if (n.LengthSquared() < 1e-8f) n = Vector3.Cross(b - a, c - a);
        facing = Vector3.Normalize(n * sign);
        return true;
    }

    // ---- Into the library's types ----

    /// <summary>
    /// The body as a BodyData. Bones are the recorded bones in recorded order, so record bone b is BodyData
    /// bone b. A bone's Reference is the bind of the skin slots that follow it (identity for a null bind);
    /// a bone no slot follows takes its own finite bind, else the identity (it moves no vertex). Influences
    /// of unrecorded slots are dropped. Pieces are the spec's pieces; the default maps a sheet, or a piece with
    /// an edge two of its faces run the same way, to Barrier, any other piece to Closed (holes and edges of
    /// more faces are allowed), and hair or one with no triangles to Ignore, its layer from ownSkin.
    /// </summary>
    public BodyData ToBodyData(Func<string, int>? boneRegion = null, Func<int, Piece>? piece = null) {
        var skin = RequireSkin();
        int n = Bones.Count;
        var reference = new Matrix4x4?[n];
        var owner = new int[n];
        for (int s = 0; s < skin.Slots.Count; s++) {
            var slot = skin.Slots[s];
            if (slot.Bone < 0) continue;
            var bind = slot.Bind?.Matrix ?? Matrix4x4.Identity;
            // BodyData has one inverse bind per bone; the format has one per slot. Two slots on one
            // bone with different binds cannot be one BodyData bone: say so rather than pick one.
            if (reference[slot.Bone] is { } other && !Same(other, bind))
                throw new FixtureException($"{Entry.Body}: skin.slots[{owner[slot.Bone]}] and skin.slots[{s}] both " +
                    $"follow bone {slot.Bone} ('{Bones[slot.Bone].Name}') with different binds; BodyData holds one per bone");
            reference[slot.Bone] = bind;
            owner[slot.Bone] = s;
        }
        var bones = new Bone[n];
        for (int b = 0; b < n; b++)
            bones[b] = new(Bones[b].Name, Bones[b].Parent, reference[b] ??
                (Bones[b].Bind is { IsFinite: true } own ? own.Matrix : Matrix4x4.Identity));

        var inFace = new bool[skin.Vertices];
        foreach (int v in skin.triangles) inFace[v] = true;
        var weights = new Influence[skin.Vertices][];
        List<Influence> list = [];
        for (int v = 0; v < weights.Length; v++) {
            list.Clear();
            float total = 0;
            for (int k = 0; k < 8; k++) {
                byte w = skin.weights[v * 8 + k];
                if (w == 0) continue;
                int bone = skin.Slots[skin.slots[v * 8 + k]].Bone;
                if (bone < 0) continue;
                list.Add(new(bone, w));
                total += w;
            }
            if (!(total > 2.55f)) {
                if (inFace[v])
                    throw new FixtureException($"{skin.File}: vertex {v} is a triangle corner but has under 1/100 of a " +
                        "full weight on recorded slots (section 7: it fails to skin)");
                // A vertex in no triangle never reaches a surface, but BodyData needs a weight on every
                // vertex. Hang it on bone 0; it has no effect.
                weights[v] = [new(0, 1)];
                continue;
            }
            weights[v] = list.ToArray();
        }

        var faces = new List<Triangle>[skin.Pieces];
        for (int p = 0; p < faces.Length; p++) faces[p] = [];
        for (int t = 0; t < skin.Triangles; t++) faces[skin.TrianglePiece(t)].Add(skin.Triangle(t));
        var pieces = new Piece[skin.Pieces];
        for (int p = 0; p < pieces.Length; p++) {
            if (piece != null) {
                pieces[p] = piece(p);
                continue;
            }
            int corner = faces[p].Count > 0 ? faces[p][0].A : -1;
            string label = corner >= 0 && skin.KindNames.TryGetValue(skin.kind[corner], out var kind) ? $"piece{p} {kind}" : $"piece{p}";
            // A piece with an edge two faces run the same way has no reliable winding number: a barrier.
            // An arm may pass through hair.
            bool hair = corner >= 0 && skin.AreaNames.TryGetValue(skin.area[corner], out var area) && area == "Hair";
            var mode = faces[p].Count == 0 || hair ? PieceMode.Ignore :
                skin.pieceSheet[p] == 1 || !BodyData.Oriented([.. faces[p]], skin.rest) ? PieceMode.Barrier : PieceMode.Closed;
            var layer = corner >= 0 && skin.ownSkin[corner] == 0 ? Layer.Clothing : Layer.Skin;
            pieces[p] = new(label, mode, layer);
        }
        var regions = Array.ConvertAll(bones, b => boneRegion?.Invoke(b.Name) ?? 0);
        return new BodyData(bones, skin.rest, weights, pieces, Array.ConvertAll(faces, f => f.ToArray()), regions);
    }

    /// <summary>
    /// The pose of a record at a stage, for a BodyData made by ToBodyData. Model[b] = Bone(b) · Delta(b), so
    /// the library's inverse(reference) · model is section 7's m(slot). Placement: the root's rotation
    /// (normalised) and position minus origin; the root's scale is RootScale. A bone that is not finite
    /// and moves no surface or capsule takes its reference; any other leaves the pose incomplete.
    /// Actor is ObjectIndex.
    /// </summary>
    public BodyPose Pose(FixtureRecord record, string stage, BodyData data, Vector3 origin = default) {
        if (record.Body != this || data.Bones.Length != Bones.Count)
            throw new ArgumentException("Expected this generation's record and its BodyData.");
        int slot = SlotOf(stage);
        var moves = Used();
        var model = new Matrix4x4[Bones.Count];
        for (int b = 0; b < model.Length; b++) {
            var t = record.Bone(slot, b);
            model[b] = t.IsFinite ? t.Matrix * record.Delta(b) : moves[b] ? Fixture.NaNMatrix : data.Bones[b].Reference;
        }
        var root = record.Root(slot);
        // BodyPose wants a rigid placement; the format's root rotation is unit only to its float precision.
        var placement = Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(root.R)) * Matrix4x4.CreateTranslation(root.T - origin);
        return new BodyPose(ObjectIndex, data, model, root.S, placement);
    }

    /// <summary>
    /// Section 8's capsules for CapsuleBody, all on the given piece (the format doesn't say which piece a
    /// capsule covers). Skipped like section 8: a null bind or an unrecorded bone. The ends are mapped into
    /// the library's bone-local frame through BindInv; the radius takes BindInv's mean row length, so the
    /// posed radius matches section 8 while the bind's scale is uniform. FitError stays infinite: the
    /// format's fit is informational.
    /// </summary>
    public Capsule[] Capsules(int piece, Func<string, int>? boneRegion = null) {
        var skin = RequireSkin();
        List<Capsule> result = [];
        foreach (var c in skin.Capsules) {
            var slot = skin.Slots[c.Slot];
            if (slot.Bind is not { } rest || slot.Bone < 0) continue;
            var inverse = skin.bindInverse[c.Slot];
            var q = Quaternion.Normalize(rest.R);
            var a = Vector3.Transform(rest.T + Vector3.Transform(c.A, q), inverse);
            var b = Vector3.Transform(rest.T + Vector3.Transform(c.B, q), inverse);
            float scale = (new Vector3(inverse.M11, inverse.M12, inverse.M13).Length() +
                new Vector3(inverse.M21, inverse.M22, inverse.M23).Length() +
                new Vector3(inverse.M31, inverse.M32, inverse.M33).Length()) / 3;
            var part = new Part(ObjectIndex, piece, boneRegion?.Invoke(Bones[slot.Bone].Name) ?? 0);
            result.Add(new(part, slot.Bone, a, c.Radius * scale, slot.Bone, b, c.Radius * scale));
        }
        return result.ToArray();
    }

    // Bones that move a triangle corner or carry a capsule.
    bool[] Used() {
        if (used != null) return used;
        var skin = RequireSkin();
        var result = new bool[Bones.Count];
        foreach (int v in skin.triangles)
            for (int k = 0; k < 8; k++)
                if (skin.weights[v * 8 + k] > 0 && skin.Slots[skin.slots[v * 8 + k]].Bone is >= 0 and var bone)
                    result[bone] = true;
        foreach (var c in skin.Capsules)
            if (skin.Slots[c.Slot].Bone is >= 0 and var bone) result[bone] = true;
        return used = result;
    }

    FixtureSkin RequireSkin() => Skin ?? throw new InvalidOperationException($"Generation {Gen} has no surface mesh.");

    static bool Same(in Matrix4x4 a, in Matrix4x4 b) {
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 4; c++)
                if (MathF.Abs(a[r, c] - b[r, c]) > 1e-6f) return false;
        return true;
    }

    // ---- Loading ----

    static readonly (string Name, string Type, int Components, char Count)[] MeshArrays = [
        ("rest", "f32", 3, 'V'), ("normal", "f32", 3, 'V'), ("slots", "u16", 8, 'V'), ("weights", "u8", 8, 'V'),
        ("kind", "u8", 1, 'V'), ("area", "u8", 1, 'V'), ("armSide", "u8", 1, 'V'), ("ownSkin", "u8", 1, 'V'),
        ("model", "i32", 1, 'V'), ("point", "i32", 1, 'V'), ("weld", "i32", 1, 'V'), ("piece", "i32", 1, 'V'),
        ("triangles", "i32", 3, 'T'), ("pieceSign", "i8", 1, 'P'), ("pieceSheet", "u8", 1, 'P'),
    ];

    static int Size(string type) => type switch { "f32" or "i32" => 4, "u16" => 2, "u8" or "i8" => 1, _ => 0 };

    internal static FixtureBody Load(string folder, FixtureBodyEntry entry) {
        string file = entry.Body;
        var root = Fixture.ReadJson(folder, file);
        if (root["format"].Str() != "linkik-fixture-body") throw root["format"].Fail("\"linkik-fixture-body\"");
        if (root["version"].Int() != 1) throw root["version"].Fail("version 1");
        Expect(root["gen"], root["gen"].Int() == entry.Gen, $"{entry.Gen}, as in header.json");
        Expect(root["role"], root["role"].Str() == entry.Role, $"\"{entry.Role}\", as in header.json");
        Expect(root["objectIndex"], root["objectIndex"].Int() == entry.ObjectIndex, $"{entry.ObjectIndex}, as in header.json");
        Expect(root["firstFrame"], root["firstFrame"].Int() == entry.FirstFrame, $"{entry.FirstFrame}, as in header.json");
        Expect(root["records"], root["records"].Int() == entry.Records, $"{entry.Records}, as in header.json");
        Expect(root["rigHash"], root["rigHash"].Str() == entry.RigHash, "the rigHash in header.json");
        int race = root["race"].Int();

        var stageNodes = root["stages"].Items();
        var stages = Array.ConvertAll(stageNodes, s => s.Str());
        for (int i = 0; i < stages.Length; i++)
            if (FixtureStage.Index(stages[i]) < 0 || Array.IndexOf(stages, stages[i]) != i)
                throw stageNodes[i].Fail("a stage in, solve, out or drawn, each once");
        // Section 6: every body has "in"; the checksum needs "out".
        if (!stages.Contains(FixtureStage.In) || !stages.Contains(FixtureStage.Out))
            throw root["stages"].Fail("a list holding \"in\" and \"out\"");

        var boneNode = root["bones"];
        int n = boneNode["count"].Int(), m = boneNode["main"].Int();
        if (n < 1) throw boneNode["count"].Fail("at least one bone");
        if (m < 0 || m > n) throw boneNode["main"].Fail($"0..{n} (bones.count)");
        var list = boneNode["list"].Items(n);
        var bones = new FixtureBone[n];
        for (int b = 0; b < n; b++) {
            var e = list[b];
            int parent = e["parent"].Int(), skeleton = e["skeleton"].Int();
            if (parent < -1 || parent >= n || parent == b) throw e["parent"].Fail($"-1 or another bone 0..{n - 1}");
            if ((b < m) != (skeleton == 0) || skeleton < 0)
                throw e["skeleton"].Fail(b < m ? "0: the first bones.main bones are the main skeleton's" : "1 or more, after the main skeleton");
            bones[b] = new(e["name"].Str(), parent, skeleton, e["skeletonIndex"].Int(), e["local"].Transform(),
                e["bind"].Transform(), e.Opt("bindFrom")?.Str(), e.Opt("parentName")?.Str());
        }
        for (int b = 0; b < n; b++) {
            int depth = 0;
            for (int p = bones[b].Parent; p != -1; p = bones[p].Parent)
                if (++depth > n) throw list[b]["parent"].Fail("a parent chain that reaches a root (it loops)");
        }

        var rec = root["record"];
        var layout = new FixtureLayout(rec["floats"].Int(), rec["bytes"].Int(), rec["rootOffset"].Int(),
            rec["bonesOffset"].Int(), rec["deltaOffset"].Int(), rec["checksumOffset"].Int(), rec["checksumCount"].Int());
        int stageCount = stages.Length;
        if (layout.Bytes != layout.Floats * 4) throw rec["bytes"].Fail($"record.floats × 4 = {layout.Floats * 4}");
        if (layout.ChecksumCount < 0) throw rec["checksumCount"].Fail("0 or more");
        // Offsets are given, not implied: check that each block fits after the two integer slots and that
        // no two overlap, without assuming the writer's order.
        var blocks = new[] {
            ("rootOffset", layout.RootOffset, stageCount * 10), ("bonesOffset", layout.BonesOffset, stageCount * n * 10),
            ("deltaOffset", layout.DeltaOffset, m * 12), ("checksumOffset", layout.ChecksumOffset, layout.ChecksumCount * 3)
        };
        foreach (var (name, start, count) in blocks) {
            if (start < 2 || (long)start + count > layout.Floats)
                throw rec[name].Fail($"an offset with {count} floats inside 2..{layout.Floats} (record.floats)");
            foreach (var (other, start2, count2) in blocks)
                if (other != name && count > 0 && count2 > 0 && start < start2 + count2 && start2 < start + count)
                    throw rec[name].Fail($"a block not overlapping {other}");
        }

        FixtureSkin? skin = null;
        var skinNode = root.Opt("skin");
        if (skinNode is { } s) skin = LoadSkin(folder, entry, s, n, layout.ChecksumCount);
        else {
            if (entry.Mesh != null) throw root["skin"].Fail($"a skin, since header.json names mesh {entry.Mesh}");
            if (layout.ChecksumCount != 0) throw rec["checksumCount"].Fail("0 for a body with no skin");
        }

        string poseFile = Path.Combine(folder, entry.Pose);
        if (!System.IO.File.Exists(poseFile)) throw new FixtureException($"{entry.Pose}: missing (named by header.json)");
        var handle = System.IO.File.OpenHandle(poseFile, FileMode.Open, FileAccess.Read, FileShare.Read);
        long length = RandomAccess.GetLength(handle), expected = (long)entry.Records * layout.Bytes;
        if (length > expected) {
            handle.Dispose();
            throw new FixtureException($"{entry.Pose}: {length} bytes, more than records {entry.Records} × " +
                $"{layout.Bytes} bytes = {expected}");
        }
        return new(entry, race, stages, bones, m, layout, skin, handle, entry.Pose, (int)(length / layout.Bytes));
    }

    static void Expect(Node node, bool ok, string expected) {
        if (!ok) throw node.Fail(expected);
    }

    static FixtureSkin LoadSkin(string folder, FixtureBodyEntry entry, Node s, int boneCount, int checksumCount) {
        var slotNodes = s["slots"].Items();
        var slots = new FixtureSlot[slotNodes.Length];
        for (int i = 0; i < slots.Length; i++) {
            int bone = slotNodes[i]["bone"].Int();
            if (bone < -1 || bone >= boneCount) throw slotNodes[i]["bone"].Fail($"-1 or a recorded bone 0..{boneCount - 1}");
            slots[i] = new(slotNodes[i]["name"].Str(), bone, slotNodes[i]["bind"].Transform());
        }

        var mesh = s["mesh"];
        string file = mesh["file"].Str(), hash = mesh["geometryHash"].Str();
        if (file != entry.Mesh) throw mesh["file"].Fail($"\"{entry.Mesh}\", the mesh header.json names");
        if (!string.Equals(hash, entry.GeometryHash, StringComparison.OrdinalIgnoreCase))
            throw mesh["geometryHash"].Fail("the geometryHash in header.json");
        int v = mesh["vertices"].Int(), t = mesh["triangles"].Int(), p = mesh["pieces"].Int();
        if (v < 0) throw mesh["vertices"].Fail("0 or more");
        if (t < 0) throw mesh["triangles"].Fail("0 or more");
        if (p < 0) throw mesh["pieces"].Fail("0 or more");
        if (mesh["slotsPerVertex"].Int() != 8) throw mesh["slotsPerVertex"].Fail("8");

        string path = Path.Combine(folder, file);
        if (!System.IO.File.Exists(path)) throw new FixtureException($"{file}: missing (named by {entry.Body} skin.mesh.file)");
        var bin = System.IO.File.ReadAllBytes(path);
        string actual = Convert.ToHexString(SHA256.HashData(bin));
        if (!string.Equals(actual, hash, StringComparison.OrdinalIgnoreCase))
            throw new FixtureException($"{file}: SHA-256 {actual} does not match geometryHash {hash} in {entry.Body}");

        Dictionary<string, (int Offset, int Bytes)> arrays = [];
        long end = 0;
        foreach (var a in mesh["arrays"].Items()) {
            string name = a["name"].Str();
            int index = Array.FindIndex(MeshArrays, x => x.Name == name);
            int offset = a["offset"].Int(), bytes = a["bytes"].Int(), count = a["count"].Int(), components = a["components"].Int();
            string type = a["type"].Str();
            if (index < 0) {
                // An array this version doesn't define: an extension (section 13). Bounds only.
                if (offset < 0 || bytes < 0 || (long)offset + bytes > bin.Length) throw a["offset"].Fail($"an array inside {file} ({bin.Length} bytes)");
                end = Math.Max(end, offset + ((bytes + 3L) & ~3L));
                continue;
            }
            var spec = MeshArrays[index];
            int want = spec.Count switch { 'V' => v, 'T' => t, _ => p };
            if (type != spec.Type) throw a["type"].Fail($"\"{spec.Type}\" for array {name}");
            if (components != spec.Components) throw a["components"].Fail($"{spec.Components} for array {name}");
            if (count != want) throw a["count"].Fail($"{want} ({spec.Count}) for array {name}");
            if (bytes != count * components * Size(type)) throw a["bytes"].Fail($"count × components × {Size(type)} = {count * components * Size(type)}");
            if (offset < 0 || offset % 4 != 0) throw a["offset"].Fail("a 4-byte aligned offset");
            if ((long)offset + bytes > bin.Length) throw a["offset"].Fail($"an array ending inside {file} ({bin.Length} bytes)");
            if (!arrays.TryAdd(name, (offset, bytes))) throw a["name"].Fail($"array {name} once");
            end = Math.Max(end, offset + ((bytes + 3L) & ~3L));
        }
        foreach (var spec in MeshArrays)
            if (!arrays.ContainsKey(spec.Name)) throw mesh["arrays"].Fail($"an entry for array {spec.Name}");
        // Section 5: the arrays and their padding, nothing else.
        if (end != bin.Length) throw new FixtureException($"{file}: {bin.Length} bytes, but the arrays with their padding end at byte {end}");

        T[] Read<T>(string name) where T : struct {
            var (offset, bytes) = arrays[name];
            return MemoryMarshal.Cast<byte, T>(bin.AsSpan(offset, bytes)).ToArray();
        }

        var capsuleNodes = s["capsules"].Items();
        var capsules = new FixtureCapsule[capsuleNodes.Length];
        for (int i = 0; i < capsules.Length; i++) {
            var c = capsuleNodes[i];
            int slot = c["slot"].Int();
            if ((uint)slot >= (uint)slots.Length) throw c["slot"].Fail($"a skin slot 0..{slots.Length - 1}");
            Vector3? fit = c.Opt("fit") is { } f ? new(f["p10"].Float(), f["p50"].Float(), f["p90"].Float()) : null;
            capsules[i] = new(slot, c["a"].Vec3(), c["b"].Vec3(), c["radius"].Float(), fit);
        }

        var checksumNodes = s["checksumVertices"].Items();
        if (checksumNodes.Length > 64) throw s["checksumVertices"].Fail("at most 64 vertices");
        if (checksumNodes.Length != checksumCount)
            throw s["checksumVertices"].Fail($"{checksumCount} entries, record.checksumCount");
        var checksum = Array.ConvertAll(checksumNodes, c => (uint)c.Int() < (uint)v ? c.Int() : throw c.Fail($"a vertex 0..{v - 1}"));

        var skin = new FixtureSkin {
            Slots = slots, Capsules = capsules, ChecksumVertices = checksum, File = file, GeometryHash = hash,
            Vertices = v, Triangles = t, Pieces = p, KindNames = Names(mesh.Opt("kindNames")), AreaNames = Names(mesh.Opt("areaNames")),
            rest = Read<Vector3>("rest"), normal = Read<Vector3>("normal"), slots = Read<ushort>("slots"),
            weights = Read<byte>("weights"), kind = Read<byte>("kind"), area = Read<byte>("area"),
            armSide = Read<byte>("armSide"), ownSkin = Read<byte>("ownSkin"), model = Read<int>("model"),
            point = Read<int>("point"), weld = Read<int>("weld"), piece = Read<int>("piece"),
            triangles = Read<int>("triangles"), pieceSign = Read<sbyte>("pieceSign"), pieceSheet = Read<byte>("pieceSheet"),
            bindInverse = Array.ConvertAll(slots, slot =>
                slot.Bind is { } bind && Matrix4x4.Invert(bind.Matrix, out var inverse) ? inverse :
                slot.Bind is null ? Matrix4x4.Identity : Fixture.NaNMatrix),
        };

        // Values that index something must be in range; say which array and element.
        for (int i = 0; i < v * 8; i++)
            if (skin.weights[i] > 0 && skin.slots[i] >= slots.Length)
                throw Bad(file, "slots", arrays, i, 2, $"a skin slot 0..{slots.Length - 1} (vertex {i / 8}, influence {i % 8}), found {skin.slots[i]}");
        for (int i = 0; i < v; i++) {
            if ((uint)skin.weld[i] >= (uint)v) throw Bad(file, "weld", arrays, i, 4, $"a vertex 0..{v - 1}, found {skin.weld[i]}");
            if (skin.piece[i] < -1 || skin.piece[i] >= p) throw Bad(file, "piece", arrays, i, 4, $"-1 or a piece 0..{p - 1}, found {skin.piece[i]}");
        }
        for (int i = 0; i < t * 3; i++)
            if ((uint)skin.triangles[i] >= (uint)v) throw Bad(file, "triangles", arrays, i, 4, $"a vertex 0..{v - 1}, found {skin.triangles[i]}");
        for (int i = 0; i < t; i++)
            if (skin.TrianglePiece(i) < 0) throw Bad(file, "triangles", arrays, 3 * i, 4, $"a first corner in a piece (triangle {i}; its piece is -1)");
        return skin;
    }

    static FixtureException Bad(string file, string array, Dictionary<string, (int Offset, int Bytes)> arrays, int element, int size, string expected) =>
        new($"{file}: array {array} element {element} (byte {arrays[array].Offset + (long)element * size}): expected {expected}");

    // The format doesn't say how kindNames/areaNames are spelled. Accept a list indexed by code and an
    // object keyed by the code's decimal text.
    static Dictionary<int, string> Names(Node? node) {
        Dictionary<int, string> names = [];
        if (node is not { } n) return names;
        if (n.E.ValueKind == JsonValueKind.Array) {
            var items = n.Items();
            for (int i = 0; i < items.Length; i++) if (!items[i].IsNull) names[i] = items[i].Str();
        } else if (n.E.ValueKind == JsonValueKind.Object) {
            foreach (var property in n.E.EnumerateObject())
                names[int.TryParse(property.Name, out int code) ? code : throw n.Fail("names keyed by integer codes")] =
                    n[property.Name].Str();
        } else throw n.Fail("a list or an object of names");
        return names;
    }
}
