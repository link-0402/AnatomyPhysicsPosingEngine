using System.Buffers.Binary;
using System.Numerics;
using System.Text;

namespace LinkIk;

/// <summary>
/// One mesh of a model file. Vertex v has Slots bones from v * Slots on, indices into the model's bones or -1,
/// with weights out of 255. Slots is 0 for a mesh no bone moves. Triangles are the drawn ones only.
/// </summary>
sealed record DrawnMesh(string Material, ArraySegment<Vector3> Positions, ArraySegment<Vector3> Normals, int Slots, ArraySegment<int> Bones, ArraySegment<byte> Weights, ArraySegment<int> Triangles) {
    public long Bytes => 24L * Positions.Count + 5L * Bones.Count + 4L * Triangles.Count;
}

/// <summary>
/// A model file at its highest detail, as the game draws it with one set of enabled attributes and shapes.
/// Reads the Dawntrail format (V6). The file may be anything: whatever is wrong with it ends in an
/// InvalidDataException or NotSupportedException, never in a read outside it or an endless one.
/// Came from Instant Edit's ModelMeshReader by way of Instant Pose's MdlReader and ContactModel.
/// </summary>
sealed class DrawnModel : IKept {
    const uint V5 = 0x01000005, V6 = 0x01000006;

    // Tables and ranges can overlap in a hostile file, so its size alone doesn't bound what they decode to.
    const long MaxVertices = 2_000_000, MaxTableEntries = 1 << 18, MaxShapeValues = 1 << 21, MaxParts = 1 << 20;
    const int MaxName = 512;

    const int FileHeader = 68, Declaration = 17 * 8, ModelHeader = 56, ElementId = 32, Lod = 60, ExtraLod = 40,
        Mesh = 36, ShadowMesh = 20, Submesh = 16, ShadowSubmesh = 12, Shape = 16, ShapeMesh = 12;

    readonly record struct Element(byte Stream, byte Offset, byte Type);
    /// <summary>A mesh's place in the file, and the indices its enabled shapes draw other vertices at.</summary>
    sealed record Range(int At, int Vertices, uint Start, uint Count, Dictionary<int, int> Swaps);

    // Only while reading. The array can be longer than the file.
    byte[] bytes;
    readonly int size;
    readonly Scratch? scratch;

    public string[] Bones { get; private set; } = [];
    public DrawnMesh[] Meshes { get; private set; } = [];

    public long Bytes => Meshes.Sum(m => m.Bytes) + 64L * Bones.Length;

    DrawnModel(byte[] bytes, int size, Scratch? scratch) => (this.bytes, this.size, this.scratch) = (bytes, size, scratch);

    /// <summary>
    /// Bit n of a mask enables the model's attribute or shape n. The file is the first size bytes. With scratch the meshes
    /// are made of it, and gone when it takes them back.
    /// </summary>
    public static DrawnModel Read(byte[] file, uint attributes, uint shapes, int size = -1, Scratch? scratch = null) {
        var model = new DrawnModel(file, size < 0 ? file.Length : size, scratch);
        try { model.Read(attributes, shapes); }
        catch (OverflowException) { throw new InvalidDataException("A place in the model lies outside the file."); }
        model.bytes = [];
        return model;
    }

    ArraySegment<T> Take<T>(int length) => scratch != null ? scratch.Piece<T>(length) : new T[length];

    void Read(uint attributes, uint shapes) {
        uint version = U32(0);
        if (version != V6)
            throw new NotSupportedException(version == V5 ? "The model has the format from before Dawntrail." : $"Unknown model version 0x{version:X8}.");
        int declarations = U16(12);
        uint vertexData = U32(16), indexData = U32(28), indexBytes = U32(52);
        if (Byte(64) == 0) throw new InvalidDataException("The model has no level of detail.");
        Require(indexData + (long)indexBytes <= size, "index buffer");

        int strings = checked(FileHeader + declarations * Declaration + 8);
        int stringBytes = checked((int)U32(strings - 4));
        int header = checked(strings + stringBytes);
        int meshCount = U16(header + 4), attributeCount = U16(header + 6), submeshCount = U16(header + 8),
            materialCount = U16(header + 10), boneCount = U16(header + 12), tableCount = U16(header + 14);
        int lods = checked(header + ModelHeader + U16(header + 24) * ElementId);
        int meshes = lods + 3 * Lod + ((Byte(header + 27) & 0x10) != 0 ? 3 * ExtraLod : 0);
        int submeshes = meshes + meshCount * Mesh + attributeCount * 4 + Byte(header + 26) * ShadowMesh;
        int materials = submeshes + submeshCount * Submesh + U16(header + 38) * ShadowSubmesh;
        int bones = materials + materialCount * 4, tables = bones + boneCount * 4;
        Require(tables <= size, "bone list");
        Bones = new string[boneCount];
        for (int b = 0; b < boneCount; b++) Bones[b] = Name(strings, stringBytes, U32(bones + b * 4));

        int first = U16(lods), count = U16(lods + 2);
        Require(first + count <= meshCount && first + count <= declarations, "mesh list");
        var ranges = new List<Range>();
        long vertices = 0;
        for (int m = first; m < first + count; m++) {
            int at = meshes + m * Mesh;
            var range = new Range(at, U16(at), U32(at + 16), U32(at + 4), []);
            if (range.Vertices == 0 || range.Count < 3) continue;
            if ((vertices += range.Vertices) > MaxVertices) throw new InvalidDataException("The model has too many vertices.");
            ranges.Add(range);
        }
        ReadShapes(tables + tableCount * 4 + U16(header + 44) * 2, U16(header + 16), U16(header + 18), U16(header + 20), shapes, ranges);

        var read = new List<DrawnMesh>();
        var runs = new List<(uint Start, uint Length)>();
        long tableEntries = 0, indices = 0, partsRead = 0;
        foreach (var range in ranges) {
            int mesh = range.At;
            int firstPart = U16(mesh + 10), parts = U16(mesh + 12);
            Require(firstPart + parts <= submeshCount, "submesh list");
            if ((partsRead += parts) > MaxParts) throw new InvalidDataException("The model has too many submeshes.");
            runs.Clear();
            int corners = 0;
            for (int s = firstPart; s < firstPart + Math.Max(parts, 1); s++) {
                int part = submeshes + s * Submesh;
                // A mesh without submeshes is drawn whole.
                var (start, length, needs) = parts == 0 ? (range.Start, range.Count, 0u) : (U32(part), U32(part + 4), U32(part + 8));
                if ((needs & ~attributes) != 0) continue;
                length -= length % 3;
                Require(((long)start + length) * 2 <= indexBytes, "submesh");
                // The parts of a model share out its index buffer, so together they are about as long.
                if ((indices += length) > indexBytes + 65536L) throw new InvalidDataException("The submeshes overlap too much.");
                runs.Add((start, length));
                corners += (int)length;
            }
            if (corners == 0) continue;
            var triangles = Take<int>(corners);
            int corner = 0;
            foreach (var (start, length) in runs)
                for (uint i = start; i < start + length; i++) {
                    int vertex = U16((int)(indexData + i * 2));
                    if (range.Swaps.TryGetValue((int)(i - range.Start), out int shaped)) vertex = shaped;
                    Require(vertex < range.Vertices, "vertex index");
                    triangles[corner++] = vertex;
                }

            Element? position = null, normal = null, weight = null, bone = null;
            int declaration = FileHeader + (mesh - meshes) / Mesh * Declaration;
            for (int e = declaration; e < declaration + Declaration && Byte(e) != 0xFF; e += 8) {
                var element = new Element(Byte(e), Byte(e + 1), Byte(e + 2));
                switch (Byte(e + 3)) {
                    case 0: position ??= element; break;
                    case 1: weight ??= element; break;
                    case 2: bone ??= element; break;
                    case 3: normal ??= element; break;
                }
            }
            var positions = Vectors(vertexData, mesh, range.Vertices, position ?? throw new NotSupportedException("A mesh has no positions."));
            var normals = normal is { } n ? Vectors(vertexData, mesh, range.Vertices, n) : Take<Vector3>(range.Vertices);
            for (int v = 0; v < normals.Count; v++) {
                float size = normals[v].Length();
                normals[v] = size > 1e-6f ? normals[v] / size : default;
            }
            int slots = 0;
            var skinBones = ArraySegment<int>.Empty;
            var skinWeights = ArraySegment<byte>.Empty;
            if (weight is { } w && bone is { } b) {
                int table = U16(mesh + 14);
                if (table >= tableCount) throw new InvalidDataException("A mesh names a bone table the model lacks.");
                // A table is its start, in steps of four bytes from here, and its length.
                int entry = tables + table * 4, names = entry + U16(entry) * 4, length = U16(entry + 2);
                if ((tableEntries += length) > MaxTableEntries) throw new InvalidDataException("The bone tables are too large.");
                slots = Math.Min(Width(w.Type), Width(b.Type));
                skinWeights = Stored(vertexData, mesh, range.Vertices, w, slots);
                var used = Stored(vertexData, mesh, range.Vertices, b, slots);
                skinBones = Take<int>(used.Count);
                for (int i = 0; i < used.Count; i++) {
                    skinBones[i] = skinWeights[i] > 0 && used[i] < length ? U16(names + used[i] * 2) : -1;
                    Require(skinBones[i] < boneCount, "bone table");
                }
            }
            string material = U16(mesh + 8) is var named && named < materialCount ? Name(strings, stringBytes, U32(materials + named * 4)) : "";
            read.Add(new(material, positions, normals, slots, skinBones, skinWeights, triangles));
        }
        Meshes = [.. read];
    }

    // While a shape is on, a mesh's index at a value's first number draws the vertex its second number says.
    void ReadShapes(int at, int shapeCount, int meshCount, int valueCount, uint enabled, List<Range> ranges) {
        int meshes = at + shapeCount * Shape, values = meshes + meshCount * ShapeMesh;
        Require(values + valueCount * 4 <= size, "shape list");
        // A shape names its mesh by where that starts in the index buffer.
        var starts = new Dictionary<uint, Range>();
        foreach (var range in ranges) starts.TryAdd(range.Start, range);
        long total = 0;
        for (int s = 0; s < Math.Min(shapeCount, 32); s++) {
            if ((enabled & 1u << s) == 0) continue;
            int first = U16(at + s * Shape + 4), count = U16(at + s * Shape + 10);
            Require(first + count <= meshCount, "shape");
            for (int m = first; m < first + count; m++) {
                uint start = U32(meshes + m * ShapeMesh), length = U32(meshes + m * ShapeMesh + 4), from = U32(meshes + m * ShapeMesh + 8);
                Require(from + (long)length <= valueCount, "shape value");
                if ((total += length) > MaxShapeValues) throw new InvalidDataException("The model's shapes are too large.");
                if (!starts.TryGetValue(start, out var range)) continue;
                for (int v = 0; v < length; v++) {
                    int value = values + (int)(from + v) * 4;
                    range.Swaps[U16(value)] = U16(value + 2);
                }
            }
        }
    }

    // Where a mesh keeps an element: the first vertex's place and the step to the next.
    (int At, int Step) Stream(uint data, int mesh, int vertices, Element element, int width) {
        if (element.Stream > 2) throw new InvalidDataException("A vertex element names a stream the mesh lacks.");
        int step = Byte(mesh + 32 + element.Stream);
        if (element.Offset + width > step) throw new InvalidDataException("A vertex element is larger than its vertex.");
        long at = (long)data + U32(mesh + 20 + element.Stream * 4) + element.Offset;
        Require(at + (vertices - 1L) * step + width <= size, "vertex buffer");
        return ((int)at, step);
    }

    ArraySegment<Vector3> Vectors(uint data, int mesh, int vertices, Element element) {
        int width = element.Type switch {
            2 => 12, 3 => 16, 8 => 4, 14 => 8,
            _ => throw new NotSupportedException($"Unknown vertex layout {element.Type}."),
        };
        var (at, step) = Stream(data, mesh, vertices, element, width);
        var result = Take<Vector3>(vertices);
        for (int v = 0; v < vertices; v++, at += step) {
            var p = element.Type switch {
                8 => new Vector3(bytes[at], bytes[at + 1], bytes[at + 2]) / 127.5f - Vector3.One,
                14 => new(Half(at), Half(at + 2), Half(at + 4)),
                _ => new(Single(at), Single(at + 4), Single(at + 8)),
            };
            result[v] = float.IsFinite(p.X + p.Y + p.Z) ? p : default;
        }
        return result;
    }

    ArraySegment<byte> Stored(uint data, int mesh, int vertices, Element element, int slots) {
        var (at, step) = Stream(data, mesh, vertices, element, Width(element.Type));
        var result = Take<byte>(vertices * slots);
        for (int v = 0; v < vertices; v++) bytes.AsSpan(at + v * step, slots).CopyTo(result.AsSpan(v * slots));
        return result;
    }

    static int Width(byte type) => type switch {
        5 or 8 => 4,
        17 => 8,
        _ => throw new NotSupportedException($"Unknown skin weight layout {type}."),
    };

    string Name(int strings, int length, uint offset) {
        Require(offset < length && strings + (long)length <= size, "name");
        int start = strings + (int)offset, end = Array.IndexOf(bytes, (byte)0, start, Math.Min(length - (int)offset, MaxName));
        Require(end >= 0, "name");
        return Encoding.UTF8.GetString(bytes, start, end - start);
    }

    byte Byte(int at) {
        Require((uint)at < (uint)size, "model data");
        return bytes[at];
    }

    ushort U16(int at) {
        Require(at >= 0 && at <= size - 2, "model data");
        return BinaryPrimitives.ReadUInt16LittleEndian(bytes.AsSpan(at));
    }

    uint U32(int at) {
        Require(at >= 0 && at <= size - 4, "model data");
        return BinaryPrimitives.ReadUInt32LittleEndian(bytes.AsSpan(at));
    }

    float Single(int at) => BinaryPrimitives.ReadSingleLittleEndian(bytes.AsSpan(at));
    float Half(int at) => (float)BinaryPrimitives.ReadHalfLittleEndian(bytes.AsSpan(at));

    static void Require(bool inside, string what) {
        if (!inside) throw new InvalidDataException($"The model's {what} lies outside the file.");
    }
}
