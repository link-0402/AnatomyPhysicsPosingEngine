using Ape;
using System.Numerics;
using System.Text;

// Model and race files made up for the tests, in the game's formats.
static class MadeFiles
{
    public sealed record Part(int[] Triangles, uint Attributes = 0);

    /// <summary>Weights are per vertex (bone name, share of 255). Each shape swaps corners for other vertices.</summary>
    public sealed record Mesh(string Material, Vector3[] Positions, Vector3[] Normals, (string Bone, byte Weight)[][] Weights, Part[] Parts,
        (int Index, int Vertex)[][]? Shapes = null, byte WeightType = 5, bool Rigid = false, bool Halves = false);

    public static byte[] Model(string[] attributes, params Mesh[] meshes) => Model(false, attributes, meshes);

    public static byte[] Model(bool v5, string[] attributes, params Mesh[] meshes)
    {
        static byte Width(byte type) => type switch
        {
            5 or 8 or 16 => 4,
            7 or 10 or 17 => 8,
            _ => throw new ArgumentOutOfRangeException(nameof(type)),
        };

        var text = new MemoryStream();
        var offsets = new Dictionary<string, uint>();
        uint Name(string s)
        {
            if (offsets.TryGetValue(s, out uint at)) return at;
            offsets[s] = at = (uint)text.Length;
            text.Write(Encoding.UTF8.GetBytes(s + "\0"));
            return at;
        }
        string[] bones = [.. meshes.SelectMany(m => m.Weights).SelectMany(w => w).Select(w => w.Bone).Distinct()];
        var palettes = meshes.Select(m => m.Weights.SelectMany(w => w).Select(w => w.Bone).Distinct().ToArray()).ToArray();
        var shapes = meshes.SelectMany((m, i) => (m.Shapes ?? []).Select(s => (Index: i, Swaps: s))).ToArray();

        var vertices = new MemoryStream();
        var v = new BinaryWriter(vertices);
        var indices = new MemoryStream();
        var x = new BinaryWriter(indices);
        var meshTable = new MemoryStream();
        var t = new BinaryWriter(meshTable);
        var partTable = new MemoryStream();
        var p = new BinaryWriter(partTable);
        var starts = new uint[meshes.Length];
        int part = 0;
        for (int m = 0; m < meshes.Length; m++)
        {
            var mesh = meshes[m];
            int slots = mesh.Rigid ? 0 : Width(mesh.WeightType);
            uint stream0 = (uint)vertices.Length;
            for (int i = 0; i < mesh.Positions.Length; i++)
            {
                foreach (float f in new[] { mesh.Positions[i].X, mesh.Positions[i].Y, mesh.Positions[i].Z })
                    if (mesh.Halves) v.Write((Half)f); else v.Write(f);
                if (mesh.Halves) v.Write((Half)1);
                for (int k = 0; k < slots; k++) v.Write(k < mesh.Weights[i].Length ? mesh.Weights[i][k].Weight : (byte)0);
                for (int k = 0; k < slots; k++) v.Write(k < mesh.Weights[i].Length ? (byte)Array.IndexOf(palettes[m], mesh.Weights[i][k].Bone) : (byte)0);
            }
            uint stream1 = (uint)vertices.Length;
            foreach (var n in mesh.Normals)
                foreach (float f in new[] { n.X, n.Y, n.Z, 0 }) v.Write((Half)f);
            starts[m] = (uint)(indices.Length / 2);
            uint count = 0;
            int firstPart = part;
            foreach (var piece in mesh.Parts)
            {
                p.Write((uint)(indices.Length / 2)); p.Write((uint)piece.Triangles.Length); p.Write(piece.Attributes); p.Write(0);
                foreach (int i in piece.Triangles) x.Write((ushort)i);
                count += (uint)piece.Triangles.Length;
                part++;
            }
            t.Write((ushort)mesh.Positions.Length); t.Write((ushort)0); t.Write(count);
            t.Write((ushort)m); t.Write((ushort)firstPart); t.Write((ushort)mesh.Parts.Length); t.Write((ushort)m);
            t.Write(starts[m]); t.Write(stream0); t.Write(stream1); t.Write(0);
            t.Write((byte)((mesh.Halves ? 8 : 12) + slots * 2)); t.Write((byte)8); t.Write((byte)0); t.Write((byte)2);
        }

        var tables = new MemoryStream();
        var w = new BinaryWriter(tables);
        foreach (string a in attributes) w.Write(Name(a));
        w.Write(partTable.ToArray());
        foreach (var mesh in meshes) w.Write(Name(mesh.Material));
        foreach (string b in bones) w.Write(Name(b));
        int padded = 0;
        if (!v5)
            for (int i = 0; i < palettes.Length; i++)
            {
                w.Write((ushort)(palettes.Length - i + padded / 2));
                w.Write((ushort)palettes[i].Length);
                padded += (palettes[i].Length + 1) & ~1;
            }
        foreach (var palette in palettes)
        {
            foreach (string name in palette) w.Write((ushort)Array.IndexOf(bones, name));
            if (v5)
            {
                w.Write(new byte[(64 - palette.Length) * 2]);
                w.Write(palette.Length);
            }
            else if ((palette.Length & 1) != 0) w.Write((ushort)0);
        }
        for (int s = 0; s < shapes.Length; s++)
        {
            w.Write(Name("shp_" + s));
            foreach (int first in new[] { s, 0, 0 }) w.Write((ushort)first);
            foreach (int count in new[] { 1, 0, 0 }) w.Write((ushort)count);
        }
        int value = 0;
        foreach (var (index, swaps) in shapes)
        {
            w.Write(starts[index]); w.Write((uint)swaps.Length); w.Write((uint)value);
            value += swaps.Length;
        }
        foreach (var (_, swaps) in shapes)
            foreach (var (index, vertex) in swaps) { w.Write((ushort)index); w.Write((ushort)vertex); }
        w.Write(0); // Empty submesh bone map.
        while (text.Length % 4 != 0) text.WriteByte(0);

        var file = new MemoryStream();
        var f0 = new BinaryWriter(file);
        int strings = 68 + meshes.Length * 136 + 8;
        int data = strings + (int)text.Length + 56 + 3 * 60 + (int)meshTable.Length + (int)tables.Length;
        int padding = (8 - ((data + 1) & 7)) & 7;
        w.Write((byte)padding);
        w.Write(new byte[padding + (4 + bones.Length) * 32]); // Bounding boxes.
        data += 1 + padding + (4 + bones.Length) * 32;
        f0.Write(v5 ? 0x01000005u : 0x01000006u); f0.Write(meshes.Length * 136); f0.Write(data - strings + 8);
        f0.Write((ushort)meshes.Length); f0.Write((ushort)meshes.Length);
        f0.Write((uint)data); f0.Write(0); f0.Write(0);
        f0.Write((uint)(data + vertices.Length)); f0.Write(0); f0.Write(0);
        f0.Write((uint)vertices.Length); f0.Write(0); f0.Write(0);
        f0.Write((uint)indices.Length); f0.Write(0); f0.Write(0);
        f0.Write((byte)1); f0.Write((byte)0); f0.Write((byte)0); f0.Write((byte)0);
        foreach (var mesh in meshes)
        {
            byte type = mesh.WeightType, size = Width(type), at = (byte)(mesh.Halves ? 8 : 12);
            var elements = new List<byte[]> { new byte[] { 0, 0, (byte)(mesh.Halves ? 14 : 2), 0 } };
            if (!mesh.Rigid) elements.AddRange([[0, at, type, 1], [0, (byte)(at + size), type, 2]]);
            elements.Add([1, 0, 14, 3]);
            foreach (var e in elements) { f0.Write(e); f0.Write(0); }
            f0.Write(0xFFu);
            f0.Write(new byte[136 - elements.Count * 8 - 4]);
        }
        f0.Write((ushort)offsets.Count); f0.Write((ushort)0); f0.Write((uint)text.Length);
        f0.Write(text.ToArray());
        f0.Write(1f);
        foreach (int n in new[] { meshes.Length, attributes.Length, part, meshes.Length, bones.Length, palettes.Length, shapes.Length, shapes.Length, value }) f0.Write((ushort)n);
        f0.Write((byte)1); f0.Write((byte)0);
        f0.Write(new byte[44 - 24]);
        f0.Write((ushort)padded);
        f0.Write(new byte[56 - 46]);
        f0.Write((ushort)0); f0.Write((ushort)meshes.Length); f0.Write(new byte[40]);
        f0.Write((uint)vertices.Length); f0.Write((uint)indices.Length); f0.Write(data); f0.Write((uint)(data + vertices.Length));
        f0.Write(new byte[2 * 60]);
        f0.Write(meshTable.ToArray());
        f0.Write(tables.ToArray());
        f0.Write(vertices.ToArray());
        f0.Write(indices.ToArray());
        return file.ToArray();
    }

    /// <summary>A race file: each race with the index of the one above it, or -1, and its bones' matrices (row vectors).</summary>
    public static byte[] Races(params (int Race, int Above, (string Bone, Matrix4x4 Matrix)[] Bones)[] races)
    {
        var blocks = new List<byte[]>();
        foreach (var (_, _, bones) in races)
        {
            var block = new MemoryStream();
            var w = new BinaryWriter(block);
            int names = 4 + (bones.Length + (bones.Length & 1)) * 2 + bones.Length * 48;
            w.Write(bones.Length);
            foreach (var (bone, _) in bones) { w.Write((ushort)names); names += bone.Length + 1; }
            if ((bones.Length & 1) != 0) w.Write((ushort)0);
            foreach (var (_, m) in bones)
                for (int row = 0; row < 3; row++)
                    for (int column = 0; column < 4; column++) w.Write(m[column, row]);
            foreach (var (bone, _) in bones) w.Write(Encoding.ASCII.GetBytes(bone + "\0"));
            blocks.Add(block.ToArray());
        }
        var file = new MemoryStream();
        var f = new BinaryWriter(file);
        int at = 4 + races.Length * 20;
        f.Write(races.Length);
        for (int i = 0; i < races.Length; i++)
        {
            f.Write((ushort)races[i].Race); f.Write((short)i); f.Write(races[i].Bones.Length == 0 ? 0 : at); f.Write(1f);
            at += blocks[i].Length;
        }
        for (int i = 0; i < races.Length; i++) { f.Write((short)races[i].Above); f.Write((short)-1); f.Write((short)-1); f.Write((short)i); }
        foreach (var block in blocks) f.Write(block);
        return file.ToArray();
    }
}
