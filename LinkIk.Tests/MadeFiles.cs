using LinkIk;
using System.Numerics;
using System.Text;

// Model and race files made up for the tests, in the game's formats.
static class MadeFiles
{
    public sealed record Part(int[] Triangles, uint Attributes = 0);

    /// <summary>Weights are per vertex (bone name, share of 255). Shape swaps the index at a place for another vertex.</summary>
    public sealed record Mesh(string Material, Vector3[] Positions, Vector3[] Normals, (string Bone, byte Weight)[][] Weights, Part[] Parts,
        (int Index, int Vertex)[]? Shape = null, bool Wide = false, bool Rigid = false);

    /// <summary>A V6 model. Shape n is mesh n's swaps, if it has any.</summary>
    public static byte[] Model(string[] attributes, params Mesh[] meshes)
    {
        var names = new List<string>();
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
        var shapes = meshes.Select((m, i) => (Mesh: m, Index: i)).Where(m => m.Mesh.Shape != null).ToArray();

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
            int slots = mesh.Wide ? 8 : 4;
            uint stream0 = (uint)vertices.Length;
            for (int i = 0; i < mesh.Positions.Length; i++)
            {
                foreach (float f in new[] { mesh.Positions[i].X, mesh.Positions[i].Y, mesh.Positions[i].Z }) v.Write(f);
                for (int k = 0; k < slots && !mesh.Rigid; k++) v.Write(k < mesh.Weights[i].Length ? mesh.Weights[i][k].Weight : (byte)0);
                for (int k = 0; k < slots && !mesh.Rigid; k++) v.Write(k < mesh.Weights[i].Length ? (byte)Array.IndexOf(bones, mesh.Weights[i][k].Bone) : (byte)0);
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
            t.Write((ushort)m); t.Write((ushort)firstPart); t.Write((ushort)mesh.Parts.Length); t.Write((ushort)0);
            t.Write(starts[m]); t.Write(stream0); t.Write(stream1); t.Write(0);
            t.Write((byte)(mesh.Rigid ? 12 : 12 + slots * 2)); t.Write((byte)8); t.Write((byte)0); t.Write((byte)2);
        }

        var tables = new MemoryStream();
        var w = new BinaryWriter(tables);
        foreach (string a in attributes) w.Write(Name(a));
        w.Write(partTable.ToArray());
        foreach (var mesh in meshes) w.Write(Name(mesh.Material));
        foreach (string b in bones) w.Write(Name(b));
        int padded = bones.Length + (bones.Length & 1);
        w.Write((ushort)1); w.Write((ushort)bones.Length);
        for (int b = 0; b < padded; b++) w.Write((ushort)b);
        for (int s = 0; s < shapes.Length; s++)
        {
            w.Write(Name("shp_" + s));
            foreach (int first in new[] { s, 0, 0 }) w.Write((ushort)first);
            foreach (int count in new[] { 1, 0, 0 }) w.Write((ushort)count);
        }
        int value = 0;
        foreach (var (mesh, index) in shapes)
        {
            w.Write(starts[index]); w.Write((uint)mesh.Shape!.Length); w.Write((uint)value);
            value += mesh.Shape.Length;
        }
        foreach (var (mesh, _) in shapes)
            foreach (var (index, vertex) in mesh.Shape!) { w.Write((ushort)index); w.Write((ushort)vertex); }

        var file = new MemoryStream();
        var f0 = new BinaryWriter(file);
        int strings = 68 + meshes.Length * 136 + 8;
        int data = strings + (int)text.Length + 56 + 3 * 60 + (int)meshTable.Length + (int)tables.Length;
        f0.Write(0x01000006u); f0.Write(0); f0.Write(0);
        f0.Write((ushort)meshes.Length); f0.Write((ushort)meshes.Length);
        f0.Write((uint)data); f0.Write(0); f0.Write(0);
        f0.Write((uint)(data + vertices.Length)); f0.Write(0); f0.Write(0);
        f0.Write((uint)vertices.Length); f0.Write(0); f0.Write(0);
        f0.Write((uint)indices.Length); f0.Write(0); f0.Write(0);
        f0.Write((byte)1); f0.Write((byte)0); f0.Write((byte)0); f0.Write((byte)0);
        foreach (var mesh in meshes)
        {
            byte type = (byte)(mesh.Wide ? 17 : 5), size = (byte)(mesh.Wide ? 8 : 4);
            var elements = new List<byte[]> { new byte[] { 0, 0, 2, 0 } };
            if (!mesh.Rigid) elements.AddRange([[0, 12, type, 1], [0, (byte)(12 + size), type, 2]]);
            elements.Add([1, 0, 14, 3]);
            foreach (var e in elements) { f0.Write(e); f0.Write(0); }
            f0.Write(0xFFu);
            f0.Write(new byte[136 - elements.Count * 8 - 4]);
        }
        f0.Write((ushort)offsets.Count); f0.Write((ushort)0); f0.Write((uint)text.Length);
        f0.Write(text.ToArray());
        f0.Write(1f);
        foreach (int n in new[] { meshes.Length, attributes.Length, part, meshes.Length, bones.Length, 1, shapes.Length, shapes.Length, value }) f0.Write((ushort)n);
        f0.Write((byte)1); f0.Write((byte)0);
        f0.Write(new byte[44 - 24]);
        f0.Write((ushort)padded);
        f0.Write(new byte[56 - 46]);
        f0.Write((ushort)0); f0.Write((ushort)meshes.Length); f0.Write(new byte[3 * 60 - 4]);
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
