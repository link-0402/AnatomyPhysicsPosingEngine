using System.Buffers.Binary;
using System.Numerics;
using System.Text;

namespace Ape;

/// <summary>A model's highest detail, before choosing attributes or shapes. The arrays follow the file's order.</summary>
public sealed class DecodedModel : IKept {
    internal const uint V5 = 0x01000005, V6 = 0x01000006;

    public uint Version { get; }
    public ReadOnlyMemory<string> Attributes { get; }
    public ReadOnlyMemory<string> AllBones => Bones;
    public ReadOnlyMemory<DecodedMesh> Meshes { get; }
    internal string[] Bones { get; }
    readonly long bytes;
    long IKept.Bytes => bytes;
    volatile WeakReference<DrawnModel>? last;

    DecodedModel(uint version, string[] attributes, string[] bones, DecodedMesh[] meshes) {
        (Version, Attributes, Bones, Meshes) = (version, attributes, bones, meshes);
        bytes = 128 + meshes.Sum(m => m.Bytes) + attributes.Sum(Size) + bones.Sum(Size);

        static long Size(string name) => 32 + 2L * name.Length;
    }

    // Reuse a recent projection if it is still around. A measuring's arrays belong to that measuring alone.
    internal DrawnModel Draw(ModelMask mask, Scratch? scratch) {
        if (last is { } known && known.TryGetTarget(out var drawn) && drawn.Mask == mask) return drawn;
        var made = new DrawnModel(this, mask, scratch);
        if (scratch == null) last = new(made);
        return made;
    }

    public static DecodedModel Read(ReadOnlySpan<byte> file) {
        try { return new Decoder(file).Read(); }
        catch (OverflowException) { throw new InvalidDataException("A place in the model lies outside the file."); }
    }

    // Came from Instant Edit's ModelMeshReader by way of Instant Pose's MdlReader and ContactModel.
    readonly ref struct Decoder(ReadOnlySpan<byte> bytes) {
        readonly ReadOnlySpan<byte> file = bytes;
        const int Header = 68, Declaration = 136, Mesh = 36, Part = 16;
        // A small file can describe much more than fits in it by repeating or overlapping ranges.
        const int MaxVertices = 2_000_000, MaxTableEntries = 1 << 18, MaxShapeValues = 1 << 21, MaxParts = 1 << 20;
        const int MaxName = 512;

        public DecodedModel Read() {
            uint version = U32(0);
            if (version is not (V5 or V6)) throw new NotSupportedException($"Unknown model version 0x{version:X8}.");
            int declarations = U16(12);
            uint vertexData = U32(16), indexData = U32(28);
            int strings = Header + declarations * Declaration + 8;
            int header = checked(strings + (int)U32(strings - 4));
            Require(header <= file.Length - 56, "header");
            int meshCount = U16(header + 4), attributeCount = U16(header + 6), partCount = U16(header + 8),
                materialCount = U16(header + 10), boneCount = U16(header + 12), tableCount = U16(header + 14);
            int lod = header + 56 + U16(header + 24) * 32;
            int meshes = lod + 3 * 60 + ((file[header + 27] & 0x10) != 0 ? 3 * 40 : 0);
            int attributes = meshes + meshCount * Mesh;
            int parts = attributes + attributeCount * 4 + file[header + 26] * 20;
            int materials = parts + partCount * Part + U16(header + 38) * 12;
            int bones = materials + materialCount * 4, tables = bones + boneCount * 4;
            Require(tables >= header && tables <= file.Length, "bone list");
            var names = Names(strings, header, bones, boneCount);
            var labels = Names(strings, header, attributes, attributeCount);
            var palettes = Palettes(tables, tableCount, version == V5, U16(header + 44), out int after);
            var swaps = Shapes(after, U16(header + 16), U16(header + 18), U16(header + 20));

            int first = U16(lod), last = Math.Min(Math.Min(meshCount, declarations), first + U16(lod + 2));
            var result = new DecodedMesh[Math.Max(0, last - first)];
            long vertices = 0, ranges = 0, replacements = 0, indices = 0, corners = 0;
            long indexBytes = Math.Max(0, file.Length - (long)indexData);
            if (U32(52) != 0) indexBytes = Math.Min(indexBytes, U32(52));
            long indexLimit = indexBytes + 65536;
            for (int m = first; m < last; m++) {
                int mesh = meshes + m * Mesh;
                uint start = U32(mesh + 16), count = U32(mesh + 4);
                int number = U16(mesh), table = U16(mesh + 14), material = U16(mesh + 8);
                int from = U16(mesh + 10), partsWanted = U16(mesh + 12);
                int length = Math.Min(partsWanted, Math.Max(0, partCount - from));
                var changes = swaps.GetValueOrDefault(start);
                if ((vertices += number) > MaxVertices || (ranges += length) > MaxParts ||
                    (replacements += changes?.Count ?? 0) > MaxShapeValues)
                    throw new InvalidDataException("The model has too many vertices, parts or shape values.");

                // Without a readable index buffer keep the vertices for callers that don't need triangles.
                long at = indexData + 2L * start;
                int available = (int)Math.Min(count, Math.Max(0, indexBytes / 2 - start));
                if ((indices += available) > indexLimit) throw new InvalidDataException("The meshes overlap too much.");
                var raw = new ushort[available];
                for (int i = 0; i < available; i++) raw[i] = U16((int)at + i * 2);
                var pieces = new ModelPart[length];
                for (int i = 0; i < length; i++) {
                    int part = parts + (from + i) * Part;
                    long begin = (long)U32(part) - start;
                    int a = (int)Math.Clamp(begin, 0, available);
                    int b = (int)Math.Clamp(begin + U32(part + 4), 0, available);
                    pieces[i] = new(a, b - a, U32(part + 8));
                    if ((corners += b - a) > indexLimit) throw new InvalidDataException("The submeshes overlap too much.");
                }
                var decoded = new DecodedMesh(raw, partsWanted == 0 ? null : pieces, table < palettes.Length ? palettes[table] : [], changes);
                result[m - first] = decoded;
                try {
                    if (material < materialCount) decoded.Material = Name(strings, header, U32(materials + material * 4));
                    Vertices(decoded, vertexData, mesh, number, Header + m * Declaration);
                    if (available < count || decoded.Positions.Length < number) decoded.Problem = "The mesh ends early.";
                    else if (decoded.Slots > 0 && decoded.Palette.IsEmpty) decoded.Problem = "A mesh names a bone table the model lacks.";
                } catch (Exception e) when (e is InvalidDataException or NotSupportedException) {
                    // Its place, parts and palette still count, even if none of its vertices can be used.
                    decoded.Problem = e.Message;
                }
            }
            return new(version, labels, names, result);
        }

        ushort[][] Palettes(int tables, int count, bool old, int words, out int after) {
            var palettes = new ushort[count][];
            int packed = checked(tables + count * (old ? 132 : 4));
            Require(packed <= file.Length, "bone tables");
            after = checked(packed + (old ? 0 : words * 2));
            int end = words == 0 ? file.Length : Math.Min(after, file.Length);
            int total = 0;
            for (int i = 0; i < count; i++) {
                int entry = tables + i * (old ? 132 : 4);
                int length = old ? Math.Min(64, (int)file[entry + 128]) : U16(entry + 2);
                int at = entry;
                if (!old) {
                    // V6 offsets count four-byte steps from the pair itself. Some writers only get the order right.
                    at = checked(entry + U16(entry) * 4);
                    if (at < tables + count * 4 || at + 2L * length > end) at = packed;
                    if (at + 2L * length > end) {
                        palettes[i] = [];
                        continue;
                    }
                    packed = checked(at + ((length + 1) & ~1) * 2);
                }
                if ((total += length) > MaxTableEntries) throw new InvalidDataException("The bone tables are too large.");
                var palette = palettes[i] = new ushort[length];
                for (int b = 0; b < length; b++) palette[b] = U16(at + b * 2);
            }
            if (!old && words == 0) after = packed;
            return palettes;
        }

        // A shape names its mesh by where the mesh starts in the index buffer. Keep file order for ties.
        Dictionary<uint, List<ShapeSwap>> Shapes(int at, int count, int meshCount, int valueCount) {
            var result = new Dictionary<uint, List<ShapeSwap>>();
            int meshes = checked(at + count * 16), values = checked(meshes + meshCount * 12);
            Require(values + 4L * valueCount <= file.Length, "shape list");
            long total = 0;
            for (int s = 0; s < Math.Min(count, 32); s++) {
                int first = U16(at + 16 * s + 4), end = Math.Min(meshCount, first + U16(at + 16 * s + 10));
                for (int m = first; m < end; m++) {
                    int mesh = meshes + m * 12;
                    uint start = U32(mesh), from = U32(mesh + 8);
                    long stop = Math.Min(valueCount, from + (long)U32(mesh + 4));
                    if (from >= stop) continue;
                    if ((total += stop - from) > MaxShapeValues) throw new InvalidDataException("The model's shapes are too large.");
                    if (!result.TryGetValue(start, out var changes)) result.Add(start, changes = []);
                    for (int v = (int)from; v < stop; v++) {
                        int value = values + v * 4;
                        changes.Add(new(1u << s, U16(value), U16(value + 2)));
                    }
                }
            }
            return result;
        }

        readonly record struct Stream(int At, int Step, byte Type, int Count);

        // Only the bytes used by the element have to be there on the last vertex.
        Stream Element(uint data, int mesh, int declaration, int width) {
            int channel = file[declaration], offset = file[declaration + 1];
            if (channel > 2) throw new InvalidDataException("A vertex element names a stream the mesh lacks.");
            int step = file[mesh + 32 + channel];
            if (offset + width > step) throw new InvalidDataException("A vertex element is larger than its vertex.");
            long at = data + (long)U32(mesh + 20 + 4 * channel) + offset;
            int count = at + width > file.Length ? 0 : (int)((file.Length - at - width) / step + 1);
            return new(count == 0 ? 0 : (int)at, step, file[declaration + 2], count);
        }

        void Vertices(DecodedMesh output, uint data, int mesh, int count, int declaration) {
            int position = 0, normal = 0, weight = 0, bone = 0;
            for (int e = declaration; e < declaration + Declaration && file[e] != 255; e += 8)
                switch (file[e + 3]) {
                    case 0 when position == 0: position = e; break;
                    case 1 when weight == 0: weight = e; break;
                    case 2 when bone == 0: bone = e; break;
                    case 3 when normal == 0: normal = e; break;
                }
            if (position == 0) throw new NotSupportedException("A mesh has no positions.");
            int width = VectorWidth(file[position + 2]);
            if (width == 0) throw new NotSupportedException($"Unknown vertex layout {file[position + 2]}.");
            var p = Element(data, mesh, position, width);
            count = Math.Min(count, p.Count);
            if (weight != 0 && bone != 0) {
                int w = WeightWidth(file[weight + 2]), b = WeightWidth(file[bone + 2]);
                var weights = Element(data, mesh, weight, w);
                var indices = Element(data, mesh, bone, b);
                count = Math.Min(count, Math.Min(weights.Count, indices.Count));
                output.Slots = Math.Min(w, b);
                output.WeightData = Stored(weights, count, output.Slots);
                output.Indices = Stored(indices, count, output.Slots).AsMemory();
            }

            var places = new Vector3[count];
            var normals = new Vector3[count];
            for (int v = 0; v < count; v++) places[v] = Vector(p, v);
            output.Places = places;
            output.Facing = normals;
            output.Normals = normals.AsMemory();
            // A missing or unfamiliar normal leaves a usable place.
            int normalWidth = normal == 0 ? 0 : VectorWidth(file[normal + 2]);
            if (normalWidth == 0) return;
            var n = Element(data, mesh, normal, normalWidth);
            var facing = normals;
            for (int v = 0; v < Math.Min(count, n.Count); v++) {
                var value = Vector(n, v);
                float squared = value.LengthSquared();
                if (squared > 1e-8f) {
                    facing[v] = normals[v] = Vector3.Normalize(value);
                } else if (MathF.Sqrt(squared) > 1e-6f) {
                    // The body reader takes even these tiny normals. Only then does it need its own copy.
                    if (facing == normals) facing = (Vector3[])normals.Clone();
                    facing[v] = Vector3.Normalize(value);
                }
            }
            output.Facing = facing;
        }

        static int VectorWidth(byte type) => type switch {
            2 or 3 => 12, 8 => 3, 13 or 14 => 6, _ => 0,
        };

        Vector3 Vector(Stream stream, int vertex) {
            int at = stream.At + vertex * stream.Step;
            var p = stream.Type switch {
                8 => new Vector3(file[at], file[at + 1], file[at + 2]) / 127.5f - Vector3.One,
                13 or 14 => new(Half(at), Half(at + 2), Half(at + 4)),
                _ => new(Single(at), Single(at + 4), Single(at + 8)),
            };
            return float.IsFinite(p.X + p.Y + p.Z) ? p : default;
        }

        // Even the short layouts store individual bytes, up to eight weights or indices.
        static int WeightWidth(byte type) => type is 7 or 10 or 16 or 17 ? 8 : 4;

        ArraySegment<byte> Stored(Stream stream, int count, int slots) {
            var stored = new byte[count * slots];
            for (int v = 0; v < count; v++)
                file.Slice(stream.At + v * stream.Step, slots).CopyTo(stored.AsSpan(v * slots));
            return stored;
        }

        string[] Names(int strings, int end, int offsets, int count) {
            var names = new string[count];
            for (int i = 0; i < count; i++) names[i] = Name(strings, end, U32(offsets + i * 4));
            return names;
        }

        string Name(int strings, int end, uint offset) {
            if (offset >= end - strings) return "";
            int start = strings + (int)offset;
            var name = file.Slice(start, Math.Min(end - start, MaxName));
            int length = name.IndexOf((byte)0);
            Require(length >= 0, "name");
            return Encoding.UTF8.GetString(name[..length]);
        }

        ushort U16(int at) {
            Require((uint)at <= file.Length - 2L, "model data");
            return BinaryPrimitives.ReadUInt16LittleEndian(file[at..]);
        }

        uint U32(int at) {
            Require((uint)at <= file.Length - 4L, "model data");
            return BinaryPrimitives.ReadUInt32LittleEndian(file[at..]);
        }

        float Single(int at) => BinaryPrimitives.ReadSingleLittleEndian(file[at..]);
        float Half(int at) => (float)BinaryPrimitives.ReadHalfLittleEndian(file[at..]);

        static void Require(bool inside, string what) {
            if (!inside) throw new InvalidDataException($"The model's {what} lies outside the file.");
        }
    }
}

readonly record struct ShapeSwap(uint Mask, ushort Corner, ushort Vertex);
