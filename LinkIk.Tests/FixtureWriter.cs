using LinkIk;
using System.Numerics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

// Writes a small recording from docs/fixture-format.md alone, for the loader's tests. It shares no code
// with the loader: its own JSON, its own binary layout and its own skinning (the quaternion formula of
// section 2, not matrices), so a misreading of the spec in one is not copied into the other.
//
// Gen 0 (self): the Tube body on three main bones plus one bone of another skeleton, a sheet piece, an
// isolated vertex and a slot that isn't recorded. Gen 2 (other, no mesh) joins on frame 1, so the
// generation numbers have a gap. Four frames; hands on frames 0 (both), 1 (left) and 3 (right).
static class FixtureWriter
{
    public const int Frames = 4;
    public static readonly string[] Names = ["root", "spine", "arm", "hair"];
    public static readonly int[] Parents = [-1, 0, 1, 1];
    // Slot order differs from bone order on purpose; "ghost" is not recorded.
    public static readonly (string Name, int Bone)[] Slots = [("arm", 2), ("root", 0), ("spine", 1), ("hair", 3), ("ghost", -1)];
    public static readonly string[][] Stages = [["in", "solve", "out", "drawn"], [], ["in", "out", "drawn"]];
    public static readonly string?[] Solve = ["hands", "hands", null, "afterKiss"];
    public static readonly int[][] HandSides = [[0, 1], [0], [], [1]];

    public static (Vector3 T, Quaternion R, Vector3 S) Bind(int bone) => bone switch
    {
        0 => (default, Quaternion.Identity, Vector3.One),
        1 => (new(0, .3f, 0), Quaternion.CreateFromAxisAngle(Vector3.UnitY, .5236f), Vector3.One),
        2 => (new(0, .55f, 0), Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .17f), new(1.05f)),
        _ => (new(0, .7f, .02f), Quaternion.Identity, Vector3.One),
    };

    // Slot binds: the root's slot has a null bind (identity), the ghost's too.
    public static (Vector3 T, Quaternion R, Vector3 S)? SlotBind(int slot) =>
        Slots[slot].Bone is var b && b > 0 ? Bind(b) : null;

    public sealed class Mesh
    {
        public Vector3[] Rest = [], Normal = [];
        public ushort[] Slot = [];
        public byte[] Weight = [], Kind = [], Area = [], ArmSide = [], OwnSkin = [], PieceSheet = [];
        public int[] Model = [], Point = [], Weld = [], Piece = [], Triangles = [];
        public sbyte[] PieceSign = [];
        public int[] Checksum = [];
    }

    public static Mesh BuildMesh()
    {
        int[,] bone = new int[7, 8];
        for (int i = 0; i < 7; i++) for (int j = 0; j < 8; j++) bone[i, j] = i < 2 ? 0 : i < 5 ? 1 : 2;
        var tube = Tube.Build(7, 8, (i, j) => Tube.Ring(.05f, .1f + .1f * i, j, 8), bone, 3);
        int tubeCount = tube.Positions.Length;
        List<Vector3> rest = [.. tube.Positions.ToArray(),
            new(.12f, .3f, -.03f), new(.12f, .3f, .03f), new(.12f, .4f, -.03f), new(.12f, .4f, .03f), new(0, .4f, 0)];
        int v = rest.Count;
        var tris = tube.Faces(0).ToArray().SelectMany(t => new[] { t.A, t.B, t.C }).ToList();
        int tubeTris = tris.Count / 3;
        tris.AddRange([tubeCount, tubeCount + 1, tubeCount + 2, tubeCount + 1, tubeCount + 3, tubeCount + 2]);
        var m = new Mesh { Rest = rest.ToArray(), Triangles = tris.ToArray() };
        int[] boneSlot = [1, 2, 0, 3];
        m.Slot = new ushort[v * 8];
        m.Weight = new byte[v * 8];
        m.Kind = new byte[v]; m.Area = new byte[v]; m.ArmSide = new byte[v]; m.OwnSkin = new byte[v];
        m.Model = new int[v]; m.Point = new int[v]; m.Weld = new int[v]; m.Piece = new int[v];
        List<int> checksum = [];
        for (int i = 0; i < v; i++)
        {
            m.Slot[i * 8 + 7] = 65535;  // an unused influence's slot carries no meaning
            m.Weld[i] = i;
            m.Point[i] = i < tubeCount ? i : -1;
            if (i < tubeCount)
            {
                int b = tube.Weights(i)[0].Bone;
                float y = rest[i].Y;
                bool seam = MathF.Abs(y - .3f) < .01f || MathF.Abs(y - .6f) < .01f;
                m.Slot[i * 8] = (ushort)boneSlot[b]; m.Weight[i * 8] = 200;
                m.Slot[i * 8 + 1] = (ushort)boneSlot[seam ? b - 1 : b]; m.Weight[i * 8 + 1] = 55;
                bool hair = y > .65f;
                if (hair) { m.Slot[i * 8 + 2] = 3; m.Weight[i * 8 + 2] = 30; }
                if (i % 5 == 0) { m.Slot[i * 8 + 3] = 4; m.Weight[i * 8 + 3] = 20; }
                m.Kind[i] = 1; m.OwnSkin[i] = 1; m.ArmSide[i] = (byte)(b == 2 ? 0 : 255); m.Piece[i] = 0;
                if (!hair && i % 2 == 0) checksum.Add(i);
            }
            else if (i < v - 1)
            {
                m.Slot[i * 8] = 2; m.Weight[i * 8] = 255;
                m.Kind[i] = 2; m.ArmSide[i] = 255; m.Model[i] = 1; m.Piece[i] = 1;
            }
            else
            {
                m.Slot[i * 8] = 4; m.Weight[i * 8] = 255;  // only the unrecorded slot
                m.Kind[i] = 255; m.OwnSkin[i] = 1; m.ArmSide[i] = 255; m.Piece[i] = -1;
            }
        }
        m.Normal = new Vector3[v];
        for (int t = 0; t < m.Triangles.Length / 3; t++)
        {
            int a = m.Triangles[3 * t], b = m.Triangles[3 * t + 1], c = m.Triangles[3 * t + 2];
            var n = Vector3.Cross(rest[b] - rest[a], rest[c] - rest[a]);
            m.Normal[a] += n; m.Normal[b] += n; m.Normal[c] += n;
        }
        for (int i = 0; i < v; i++) if (m.Normal[i] != Vector3.Zero) m.Normal[i] = Vector3.Normalize(m.Normal[i]);
        m.PieceSign = [1, -1];
        m.PieceSheet = [0, 1];
        m.Checksum = checksum.ToArray();
        return m;
    }

    static int StageIndex(string stage) => Array.IndexOf(Stages[0], stage);

    // Model-space bone transforms; NaN where the format says a stage or bone couldn't be read.
    public static (Vector3 T, Quaternion R, Vector3 S) BoneAt(int gen, int frame, string stage, int bone)
    {
        int s = StageIndex(stage);
        if (gen == 0 && (stage == "solve" && Solve[frame] == null || frame == 2 && bone == 3 && stage == "drawn"))
            return (new(float.NaN), new(float.NaN, float.NaN, float.NaN, float.NaN), new(float.NaN));
        float a = .1f * frame + .03f * s;
        return bone switch
        {
            0 => (new(.01f * frame, 0, .005f * s), Quaternion.CreateFromAxisAngle(Vector3.UnitY, a), Vector3.One),
            1 => (new(.01f * frame, .3f, .005f * s), Quaternion.CreateFromYawPitchRoll(.5236f + a, .05f * frame, .02f * s), Vector3.One),
            2 => (new(.02f * frame + .01f, .55f, .01f * s), Quaternion.CreateFromYawPitchRoll(a, .1f * frame, .17f + .02f * s),
                new(1.05f, 1.05f + .02f * frame, 1.05f)),
            _ => (new(.01f * frame, .7f, .02f), Quaternion.CreateFromYawPitchRoll(a, 0, 0), Vector3.One),
        };
    }

    public static (Vector3 T, Quaternion R, Vector3 S) RootAt(int gen, int frame, string stage)
    {
        if (gen == 0 && stage == "solve" && Solve[frame] == null)
            return (new(float.NaN), new(float.NaN, float.NaN, float.NaN, float.NaN), new(float.NaN));
        int s = StageIndex(stage);
        return (new(100 + .5f * frame + gen, 5, -200 + .1f * s), Quaternion.CreateFromAxisAngle(Vector3.UnitY, .2f * frame),
            new(frame < 2 ? 1 : 1.02f));
    }

    // Twelve affine floats: identity except the arm on frame 1, where another plugin "measured" a change.
    public static float[] DeltaAt(int frame, int bone) =>
        frame == 1 && bone == 2 ? [1.01f, 0, 0, 0, 1, 0, .002f, 0, 1, .002f, 0, 0] : [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0];

    public static int FlagsAt(int gen, int frame)
    {
        int flags = 1 | 4 | 8 | 64 | 256 | 512;
        if (gen != 0) return flags;
        if (Solve[frame] != null) flags |= 2 | 128;
        if (frame == 1) flags |= 16;
        if (frame == 2) flags |= 1024 | 32768;
        if (frame == 3) flags |= 32;
        return flags | 2048;
    }

    // ---- Skinning by section 2's formula, independent of the loader's matrices ----

    static Vector3 Rotate(Quaternion q, Vector3 v)
    {
        var u = new Vector3(q.X, q.Y, q.Z);
        return v + 2 * q.W * Vector3.Cross(u, v) + 2 * Vector3.Cross(u, Vector3.Cross(u, v));
    }

    // One slot's map of a point (or, with point false, of a direction): undo the bind, apply the bone, then the delta.
    static Vector3 Map(int slot, int frame, string stage, Vector3 p, bool point)
    {
        int bone = Slots[slot].Bone;
        var bind = SlotBind(slot) ?? (default, Quaternion.Identity, Vector3.One);
        var local = Rotate(Quaternion.Conjugate(bind.R), point ? p - bind.T : p) / bind.S;
        var x = BoneAt(0, frame, stage, bone);
        var model = (point ? x.T : default) + Rotate(x.R, x.S * local);
        var d = bone < 3 ? DeltaAt(frame, bone) : [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0];
        var result = new Vector3(model.X * d[0] + model.Y * d[3] + model.Z * d[6], model.X * d[1] + model.Y * d[4] + model.Z * d[7],
            model.X * d[2] + model.Y * d[5] + model.Z * d[8]);
        return point ? result + new Vector3(d[9], d[10], d[11]) : result;
    }

    public static (Vector3 At, Vector3 Normal)? Skin(Mesh m, int frame, string stage, int v)
    {
        float total = 0;
        Vector3 p = default, n = default;
        for (int k = 0; k < 8; k++)
        {
            int w = m.Weight[v * 8 + k];
            if (w == 0) continue;
            int slot = m.Slot[v * 8 + k];
            int bone = Slots[slot].Bone;
            if (bone < 0) continue;
            var x = BoneAt(0, frame, stage, bone);
            if (float.IsNaN(x.T.X)) continue;
            total += w;
            p += w * Map(slot, frame, stage, m.Rest[v], true);
            n += w * Map(slot, frame, stage, m.Normal[v], false);
        }
        if (total <= 2.55f) return null;
        return (p / total, Vector3.Normalize(n));
    }

    // ---- Writing ----

    public sealed class Written
    {
        public string Folder = "";
        public Mesh Mesh = new();
        public Dictionary<int, List<float[]>> Records = new() { [0] = [], [2] = [] };
        public string RigHash0 = "", RigHash2 = "", GeometryHash = "";
    }

    public static Written Write(string folder)
    {
        if (Directory.Exists(folder)) throw new IOException("A writer never writes into a folder that exists.");
        Directory.CreateDirectory(folder);
        var w = new Written { Folder = folder, Mesh = BuildMesh() };
        var m = w.Mesh;

        // body-0.bin: the arrays in table order, each on a 4-byte boundary.
        var bin = new MemoryStream();
        var arrays = new List<(string Name, string Type, int Comps, int Count, long Offset, long Bytes)>();
        void Array(string name, string type, int comps, int count, byte[] bytes)
        {
            arrays.Add((name, type, comps, count, bin.Position, bytes.Length));
            bin.Write(bytes);
            while (bin.Position % 4 != 0) bin.WriteByte(0);
        }
        byte[] Floats(Vector3[] v) => v.SelectMany(x => BitConverter.GetBytes(x.X).Concat(BitConverter.GetBytes(x.Y)).Concat(BitConverter.GetBytes(x.Z))).ToArray();
        byte[] Ints(int[] v) => v.SelectMany(BitConverter.GetBytes).ToArray();
        int V = m.Rest.Length, T = m.Triangles.Length / 3;
        Array("rest", "f32", 3, V, Floats(m.Rest));
        Array("normal", "f32", 3, V, Floats(m.Normal));
        Array("slots", "u16", 8, V, m.Slot.SelectMany(BitConverter.GetBytes).ToArray());
        Array("weights", "u8", 8, V, m.Weight);
        Array("kind", "u8", 1, V, m.Kind);
        Array("area", "u8", 1, V, m.Area);
        Array("armSide", "u8", 1, V, m.ArmSide);
        Array("ownSkin", "u8", 1, V, m.OwnSkin);
        Array("model", "i32", 1, V, Ints(m.Model));
        Array("point", "i32", 1, V, Ints(m.Point));
        Array("weld", "i32", 1, V, Ints(m.Weld));
        Array("piece", "i32", 1, V, Ints(m.Piece));
        Array("triangles", "i32", 3, T, Ints(m.Triangles));
        Array("pieceSign", "i8", 1, 2, m.PieceSign.Select(x => (byte)x).ToArray());
        Array("pieceSheet", "u8", 1, 2, m.PieceSheet);
        File.WriteAllBytes(Path.Combine(folder, "body-0.bin"), bin.ToArray());
        w.GeometryHash = Convert.ToHexString(SHA256.HashData(bin.ToArray())).ToLowerInvariant();
        w.RigHash0 = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(string.Join(",", Names)))).ToLowerInvariant();
        w.RigHash2 = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("root,spine"))).ToLowerInvariant();

        // Poses, records and frames.
        int[] boneCount = [4, 0, 2], mainCount = [3, 0, 2];
        int[] checksumCount = [m.Checksum.Length, 0, 0];
        foreach (int gen in new[] { 0, 2 })
        {
            using var pose = new BinaryWriter(File.Create(Path.Combine(folder, $"pose-{gen}.bin")));
            for (int f = gen == 0 ? 0 : 1; f < Frames; f++)
            {
                var record = new List<float> { BitConverter.Int32BitsToSingle(f), BitConverter.Int32BitsToSingle(FlagsAt(gen, f)) };
                void Add((Vector3 T, Quaternion R, Vector3 S) x) =>
                    record.AddRange([x.T.X, x.T.Y, x.T.Z, x.R.X, x.R.Y, x.R.Z, x.R.W, x.S.X, x.S.Y, x.S.Z]);
                foreach (var stage in Stages[gen]) Add(RootAt(gen, f, stage));
                foreach (var stage in Stages[gen])
                    for (int b = 0; b < boneCount[gen]; b++) Add(BoneAt(gen, f, stage, b));
                for (int b = 0; b < mainCount[gen]; b++) record.AddRange(DeltaAt(gen == 0 ? f : 0, gen == 0 ? b : 0));
                if (gen == 0)
                    foreach (int v in m.Checksum)
                        if (Skin(m, f, "out", v) is { } s) record.AddRange([s.At.X, s.At.Y, s.At.Z]);
                        else record.AddRange([float.NaN, float.NaN, float.NaN]);
                foreach (var x in record) pose.Write(x);
                w.Records[gen].Add(record.ToArray());
            }
        }

        WriteBody(folder, w, 0, boneCount[0], mainCount[0], checksumCount[0], arrays);
        WriteBody(folder, w, 2, boneCount[2], mainCount[2], 0, arrays);

        var frames = new StringBuilder();
        for (int f = 0; f < Frames; f++)
            frames.Append(Line(j =>
            {
                j.WriteNumber("frame", f);
                j.WriteNumber("renderFrame", 1000 + f);
                j.WriteNumber("t", f / 60.0);
                j.WriteNumber("dt", 1 / 60f);
                j.WriteNumber("dtReal", .017f);
                j.WriteStartArray("bodies");
                j.WriteStartObject(); j.WriteNumber("gen", 0); j.WriteNumber("record", f); j.WriteEndObject();
                if (f > 0) { j.WriteStartObject(); j.WriteNumber("gen", 2); j.WriteNumber("record", f - 1); j.WriteEndObject(); }
                j.WriteEndArray();
                if (Solve[f] is { } solve) j.WriteString("solve", solve); else j.WriteNull("solve");
                j.WriteStartArray("hands");
                foreach (int side in HandSides[f]) j.WriteNumberValue(side);
                j.WriteEndArray();
            }));
        File.WriteAllText(Path.Combine(folder, "frames.jsonl"), frames.ToString());

        var hands = new StringBuilder();
        for (int f = 0; f < Frames; f++)
            foreach (int side in HandSides[f]) hands.Append(Line(j => Hand(j, m, f, side)));
        File.WriteAllText(Path.Combine(folder, "hands.jsonl"), hands.ToString());

        // header.json last.
        File.WriteAllText(Path.Combine(folder, "header.json"), Json(j =>
        {
            j.WriteString("format", "linkik-fixture");
            j.WriteNumber("version", 1);
            j.WriteString("label", "loader test");
            j.WriteStartObject("writer"); j.WriteString("name", "LinkIk.Tests"); j.WriteString("version", "1.0"); j.WriteEndObject();
            j.WriteString("startedUtc", "2026-12-21T10:00:00Z");
            j.WriteNumber("frames", Frames);
            j.WriteNumber("seconds", (Frames - 1) / 60.0);
            j.WriteString("stopReason", "stopped");
            j.WriteStartObject("caps"); j.WriteNumber("seconds", 90); j.WriteNull("megabytes"); j.WriteBoolean("hit", false); j.WriteEndObject();
            j.WriteStartArray("bodies");
            foreach (int gen in new[] { 0, 2 })
            {
                j.WriteStartObject();
                j.WriteNumber("gen", gen);
                j.WriteString("role", gen == 0 ? "self" : "other");
                j.WriteNumber("objectIndex", gen == 0 ? 0 : 12);
                j.WriteNumber("firstFrame", gen == 0 ? 0 : 1);
                j.WriteNumber("records", gen == 0 ? Frames : Frames - 1);
                j.WriteString("body", $"body-{gen}.json");
                j.WriteString("pose", $"pose-{gen}.bin");
                if (gen == 0) { j.WriteString("mesh", "body-0.bin"); j.WriteString("geometryHash", w.GeometryHash); }
                else { j.WriteNull("mesh"); j.WriteNull("geometryHash"); }
                j.WriteString("rigHash", gen == 0 ? w.RigHash0 : w.RigHash2);
                j.WriteEndObject();
            }
            j.WriteEndArray();
            j.WriteStartArray("files");
            foreach (var file in new[] { "body-0.json", "body-0.bin", "pose-0.bin", "body-2.json", "pose-2.bin", "frames.jsonl", "hands.jsonl", "header.json" })
                j.WriteStringValue(file);
            j.WriteEndArray();
            j.WriteStartObject("settings"); j.WriteNumber("reach", .9); j.WriteEndObject();
            j.WriteStartObject("constants"); j.WriteNumber("Arm.Rate", 2.5); j.WriteEndObject();
        }));
        return w;
    }

    static void WriteBody(string folder, Written w, int gen, int n, int main, int checksum,
        List<(string Name, string Type, int Comps, int Count, long Offset, long Bytes)> arrays)
    {
        int stages = Stages[gen].Length;
        int rootOffset = 2, bonesOffset = rootOffset + stages * 10, deltaOffset = bonesOffset + stages * n * 10;
        int checksumOffset = deltaOffset + main * 12, floats = checksumOffset + checksum * 3;
        File.WriteAllText(Path.Combine(folder, $"body-{gen}.json"), Json(j =>
        {
            j.WriteString("format", "linkik-fixture-body");
            j.WriteNumber("version", 1);
            j.WriteNumber("gen", gen);
            j.WriteString("role", gen == 0 ? "self" : "other");
            j.WriteNumber("objectIndex", gen == 0 ? 0 : 12);
            j.WriteNumber("race", 1);
            j.WriteNumber("firstFrame", gen == 0 ? 0 : 1);
            j.WriteNumber("records", gen == 0 ? Frames : Frames - 1);
            j.WriteString("rigHash", gen == 0 ? w.RigHash0 : w.RigHash2);
            j.WriteStartArray("stages");
            foreach (var s in Stages[gen]) j.WriteStringValue(s);
            j.WriteEndArray();
            j.WriteStartObject("bones");
            j.WriteNumber("count", n);
            j.WriteNumber("main", main);
            j.WriteStartArray("list");
            for (int b = 0; b < n; b++)
            {
                j.WriteStartObject();
                j.WriteString("name", Names[b]);
                j.WriteNumber("parent", Parents[b]);
                j.WriteNumber("skeleton", b < main ? 0 : 1);
                j.WriteNumber("skeletonIndex", b < main ? b : 0);
                if (b < main)
                {
                    var bind = Bind(b);
                    var parent = Parents[b] < 0 ? (default, Quaternion.Identity, Vector3.One) : Bind(Parents[b]);
                    Transform(j, "local", (bind.T - parent.T, bind.R, Vector3.One));
                }
                else j.WriteNull("local");
                Transform(j, "bind", Bind(b));
                j.WriteString("bindFrom", "skin");
                if (b >= main) j.WriteString("parentName", "spine");
                j.WriteEndObject();
            }
            j.WriteEndArray();
            j.WriteEndObject();
            j.WriteStartObject("record");
            j.WriteNumber("floats", floats);
            j.WriteNumber("bytes", floats * 4);
            j.WriteNumber("rootOffset", rootOffset);
            j.WriteNumber("bonesOffset", bonesOffset);
            j.WriteNumber("deltaOffset", deltaOffset);
            j.WriteNumber("checksumOffset", checksumOffset);
            j.WriteNumber("checksumCount", checksum);
            j.WriteEndObject();
            if (gen != 0)
            {
                j.WriteNull("skin");
                return;
            }
            var m = w.Mesh;
            j.WriteStartObject("skin");
            j.WriteStartArray("slots");
            for (int s = 0; s < Slots.Length; s++)
            {
                j.WriteStartObject();
                j.WriteString("name", Slots[s].Name);
                j.WriteNumber("bone", Slots[s].Bone);
                if (SlotBind(s) is { } bind) Transform(j, "bind", bind); else j.WriteNull("bind");
                j.WriteEndObject();
            }
            j.WriteEndArray();
            j.WriteStartObject("mesh");
            j.WriteString("file", "body-0.bin");
            j.WriteString("geometryHash", w.GeometryHash);
            j.WriteNumber("vertices", m.Rest.Length);
            j.WriteNumber("triangles", m.Triangles.Length / 3);
            j.WriteNumber("pieces", 2);
            j.WriteNumber("slotsPerVertex", 8);
            j.WriteStartArray("arrays");
            foreach (var a in arrays)
            {
                j.WriteStartObject();
                j.WriteString("name", a.Name); j.WriteString("type", a.Type); j.WriteNumber("components", a.Comps);
                j.WriteNumber("count", a.Count); j.WriteNumber("offset", a.Offset); j.WriteNumber("bytes", a.Bytes);
                j.WriteEndObject();
            }
            j.WriteEndArray();
            j.WriteStartArray("kindNames"); j.WriteStringValue("none"); j.WriteStringValue("body"); j.WriteStringValue("cloak"); j.WriteEndArray();
            j.WriteStartArray("areaNames"); j.WriteStringValue("none"); j.WriteStringValue("Hair"); j.WriteEndArray();
            j.WriteEndObject();
            j.WriteStartArray("capsules");
            // The root's slot has a null bind: a loader skips that capsule (section 8).
            foreach (var (slot, a, b, r) in new[] { (1, new Vector3(0, .05f, 0), new Vector3(0, .25f, 0), .05f),
                (2, new Vector3(0, -.15f, 0), new Vector3(0, .2f, 0), .05f), (0, new Vector3(0, -.02f, 0), new Vector3(0, .1f, 0), .048f),
                (3, new Vector3(0, -.05f, -.02f), new Vector3(0, .02f, -.02f), .05f) })
            {
                j.WriteStartObject();
                j.WriteNumber("slot", slot);
                Vector(j, "a", a);
                Vector(j, "b", b);
                j.WriteNumber("radius", r);
                if (slot == 2) { j.WriteStartObject("fit"); j.WriteNumber("p10", -.001f); j.WriteNumber("p50", .002f); j.WriteNumber("p90", .004f); j.WriteEndObject(); }
                else j.WriteNull("fit");
                j.WriteEndObject();
            }
            j.WriteEndArray();
            j.WriteStartArray("checksumVertices");
            foreach (int v in m.Checksum) j.WriteNumberValue(v);
            j.WriteEndArray();
            j.WriteEndObject();
        }));
    }

    public static readonly Vector3 PalmFace = new(0, 0, 1);

    static void Hand(Utf8JsonWriter j, Mesh m, int f, int side)
    {
        j.WriteNumber("frame", f);
        j.WriteNumber("side", side);
        j.WriteNumber("hold", 7 + side);
        j.WriteNumber("zone", 3);
        j.WriteString("zoneName", "waist");
        j.WriteString("zoneKind", "body");
        j.WriteString("target", "self");
        j.WriteNumber("targetGen", 0);
        j.WriteStartObject("start");
        j.WriteNumber("weight", .5f);
        j.WriteNumber("flags", 3);
        j.WriteBoolean("cheap", false);
        j.WriteStartObject("asked");
        j.WriteNumber("point", 11);
        Hit(j, "hit", 3 + side, new(.2f, .3f, .5f), 1);
        j.WriteNumber("hitCameraSide", 1);
        j.WriteStartObject("vertex"); j.WriteNumber("gen", 0); j.WriteNumber("vertex", 12); j.WriteEndObject();
        j.WriteNumber("slidePoint", -1);
        j.WriteNull("slideHit");
        j.WriteNumber("slideHitCameraSide", 0);
        j.WriteNull("slideVertex");
        j.WriteEndObject();
        Hit(j, "anchor", 3 + side, new(.25f, .25f, .5f), -1);
        Vector(j, "spotWorld", new(100, 5.3f, -200));
        Vector(j, "outwardWorld", Vector3.UnitX);
        Vector(j, "upWorld", Vector3.UnitY);
        j.WriteStartObject("kept"); Vector(j, "pole", new(0, -1, 0)); j.WriteNumber("roll", .1f); j.WriteBoolean("hasRoll", true); j.WriteEndObject();
        j.WriteEndObject();
        j.WriteStartObject("aim");
        j.WriteBoolean("onSkin", true);
        Vector(j, "surface", f == 0 && side == 1 ? new(float.NaN) : new(.05f, .3f, 0));
        Vector(j, "outward", Vector3.UnitX);
        Vector(j, "palm", new(.06f, .3f, 0)); Vector(j, "face", -Vector3.UnitX); Vector(j, "fingers", Vector3.UnitY);
        j.WriteNull("judged");
        j.WriteEndObject();
        j.WriteStartObject("seat");
        j.WriteBoolean("seated", true);
        j.WriteNumber("lift", .004f);
        j.WriteStartArray("slope"); j.WriteNumberValue(.1f); j.WriteNumberValue(-.2f); j.WriteEndArray();
        j.WriteStartArray("handDelta");
        foreach (var x in new[] { 1, 0, 0, 0, 1, 0, 0, 0, 1, .01f, .02f, .03f }) j.WriteNumberValue(x);
        j.WriteEndArray();
        j.WriteEndObject();
        j.WriteStartObject("collar");
        Vector(j, "pivot", new(.1f, 1.4f, 0));
        Quat(j, "wanted", Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .1f));
        Quat(j, "applied", Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .05f));
        j.WriteEndObject();
        if (f != 1)
        {
            j.WriteStartObject("swing");
            j.WriteStartObject("ask");
            Vector(j, "shoulder", new(.19f, 1.34f, 0));
            j.WriteStartArray("capsules");
            j.WriteStartArray(); foreach (var x in new[] { 0, 1, 0, 0, 1.2f, 0, .1f }) j.WriteNumberValue(x); j.WriteEndArray();
            j.WriteEndArray();
            j.WriteEndObject();
            j.WriteStartObject("verdict"); j.WriteNumber("reachScore", .8f); j.WriteEndObject();
            j.WriteEndObject();
            j.WriteStartArray("rounds");
            for (int r = 0; r < 2; r++) { j.WriteStartObject(); j.WriteNumber("round", r); Vector(j, "wrist", new(.4f, 1.1f + r, .1f)); j.WriteEndObject(); }
            j.WriteEndArray();
            j.WriteStartObject("written");
            j.WriteNumber("blend", 1);
            j.WriteStartObject("joints");
            Transform(j, "collar", (new(.05f, 1.4f, 0), Quaternion.CreateFromAxisAngle(Vector3.UnitX, .3f), Vector3.One));
            j.WriteNull("upper");
            j.WriteEndObject();
            j.WriteEndObject();
        }
        j.WriteStartObject("end");
        j.WriteNumber("weight", .6f);
        j.WriteBoolean("released", false);
        j.WriteStartObject("accepted");
        j.WriteNumber("point", 11);
        Hit(j, "anchor", 3 + side, new(.25f, .25f, .5f), 1);
        j.WriteNumber("vertex", 12);
        j.WriteBoolean("sheet", false);
        j.WriteEndObject();
        j.WriteString("notes", "landed");
        j.WriteEndObject();
        j.WriteStartObject("skinned");
        j.WriteString("passStage", "solve");
        foreach (var (name, stage) in new[] { ("atPass", "solve"), ("atOut", "out") })
        {
            j.WriteStartObject(name);
            j.WriteNull("asked");
            if (Skin(m, f, stage, 12) is { } s)
            {
                j.WriteStartObject("askedVertex"); Vector(j, "at", s.At); Vector(j, "normal", s.Normal); j.WriteEndObject();
            }
            else j.WriteNull("askedVertex");
            j.WriteNull("accepted");
            j.WriteNull("acceptedVertex");
            j.WriteEndObject();
        }
        j.WriteEndObject();
    }

    // ---- JSON spelling: vectors as arrays, non-finite as null (section 2) ----

    static void Vector(Utf8JsonWriter j, string name, Vector3 v)
    {
        if (!float.IsFinite(v.X) || !float.IsFinite(v.Y) || !float.IsFinite(v.Z)) { j.WriteNull(name); return; }
        j.WriteStartArray(name); j.WriteNumberValue(v.X); j.WriteNumberValue(v.Y); j.WriteNumberValue(v.Z); j.WriteEndArray();
    }

    static void Quat(Utf8JsonWriter j, string name, Quaternion q)
    {
        j.WriteStartArray(name); j.WriteNumberValue(q.X); j.WriteNumberValue(q.Y); j.WriteNumberValue(q.Z); j.WriteNumberValue(q.W); j.WriteEndArray();
    }

    static void Transform(Utf8JsonWriter j, string name, (Vector3 T, Quaternion R, Vector3 S) x)
    {
        j.WriteStartObject(name); Vector(j, "t", x.T); Quat(j, "r", x.R); Vector(j, "s", x.S); j.WriteEndObject();
    }

    static void Hit(Utf8JsonWriter j, string name, int tri, Vector3 bary, int sign)
    {
        j.WriteStartObject(name);
        j.WriteNumber("gen", 0); j.WriteNumber("tri", tri); Vector(j, "bary", bary); j.WriteNumber("sign", sign);
        j.WriteEndObject();
    }

    static string Json(Action<Utf8JsonWriter> body)
    {
        var stream = new MemoryStream();
        using (var j = new Utf8JsonWriter(stream, new JsonWriterOptions { Indented = true }))
        {
            j.WriteStartObject();
            body(j);
            j.WriteEndObject();
        }
        return Encoding.UTF8.GetString(stream.ToArray());
    }

    static string Line(Action<Utf8JsonWriter> body)
    {
        var stream = new MemoryStream();
        using (var j = new Utf8JsonWriter(stream))
        {
            j.WriteStartObject();
            body(j);
            j.WriteEndObject();
        }
        return Encoding.UTF8.GetString(stream.ToArray()) + "\n";
    }
}
