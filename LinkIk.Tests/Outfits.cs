using LinkIk;
using System.Diagnostics;
using System.Numerics;
using System.Text;

// `-- outfits <folder>`: vanilla outfits as joined bodies, in the rest pose, judged by the bare body of the same
// race. The files hold game meshes, so they stay out of the repository.
static class Outfits
{
    /// <summary>False when a check failed.</summary>
    public static bool Table(string folder, string only)
    {
        bool ok = true;
        var truths = new Dictionary<string, (RigidSurface Exact, Vector3[] At, Vector3[] Way)>();
        foreach (string file in Directory.GetFiles(folder, "*.gear").Order())
        {
            string name = Path.GetFileNameWithoutExtension(file), race = name[(name.LastIndexOf('_') + 1)..];
            if (name.StartsWith("bare") || !name.Contains(only)) continue;
            if (!truths.TryGetValue(race, out var bare))
            {
                var solid = Load(Path.Combine(folder, $"bare_solid_{race}.gear"));
                var snap = Rest(solid);
                var (at, way) = RealPoints.Skin(snap.Bodies[0], solid);
                truths[race] = bare = (new RigidSurface(snap), at, way);
            }
            var body = Load(file).Joined();
            var clock = Stopwatch.StartNew();
            var points = new PointSurface(Rest(body));
            long built = clock.ElapsedMilliseconds;
            var random = new Random(7);
            var limbs = Enumerable.Range(0, 6000).Select(i =>
                RealPoints.Limb(random, bare.At, bare.Way, i, i % 4 < 2 ? .25f : .08f, i % 3 == 0 ? -.03f : -.12f, i % 3 == 0 ? .04f : -.03f)).ToArray();
            var truth = RealPoints.Ask(bare.Exact, limbs, []);
            var said = RealPoints.Ask(points, limbs, []);
            // Cloth lies a few millimetres inside the bare body in places, so a shallow "clear" can be right.
            int deep = 0, shallow = 0, inside = 0;
            float worst = 0;
            for (int i = 0; i < limbs.Length; i++)
            {
                if (truth[i].Quality != Quality.ProvenInside) continue;
                inside++;
                if (said[i].Quality != Quality.ProvenClear) continue;
                worst = MathF.Min(worst, truth[i].Gap);
                if (truth[i].Gap < -.015f) deep++;
                else shallow++;
            }
            ok &= deep == 0 && inside > 2000;
            Console.WriteLine($"{(deep == 0 && inside > 2000 ? "ok  " : "FAIL")} {name}: {body.Faces(0).Length} faces -> {points.Size.Samples} samples, {points.Size.Guards} guard balls, " +
                $"built in {built} ms; of {inside} limbs inside the bare body {deep + shallow} read clear, {deep} of them over 15 mm in, deepest {-worst * 1000:F1} mm");
        }
        Console.WriteLine(ok ? "outfits: all checks passed" : "outfits: FAILED");
        return ok;
    }

    internal static BodySnapshot Rest(BodyData body) =>
        new(new BodyPose(0, body, Array.ConvertAll(body.Bones.ToArray(), b => b.Reference), Vector3.One, Matrix4x4.Identity));

    internal static BodyData Load(string file)
    {
        using var r = new BinaryReader(File.OpenRead(file));
        if (Encoding.ASCII.GetString(r.ReadBytes(8)) != "GEAR1\0\0\0") throw new InvalidDataException(file + ": not a gear file");
        string Text() => Encoding.UTF8.GetString(r.ReadBytes(r.ReadUInt16()));
        Vector3 Vector() => new(r.ReadSingle(), r.ReadSingle(), r.ReadSingle());
        var bones = new Bone[r.ReadInt32()];
        for (int i = 0; i < bones.Length; i++)
        {
            var (name, parent) = (Text(), r.ReadInt32());
            Vector3 x = Vector(), y = Vector(), z = Vector(), at = Vector();
            bones[i] = new(name, parent, new(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, at.X, at.Y, at.Z, 1));
        }
        var positions = new Vector3[r.ReadInt32()];
        for (int v = 0; v < positions.Length; v++) positions[v] = Vector();
        var slots = new ushort[positions.Length * 8];
        for (int i = 0; i < slots.Length; i++) slots[i] = r.ReadUInt16();
        var share = r.ReadBytes(slots.Length);
        var weights = Enumerable.Range(0, positions.Length).Select(v => Enumerable.Range(v * 8, 8).Where(i => share[i] > 0)
            .Select(i => new Influence(slots[i], share[i] / 255f)).ToArray()).ToArray();
        var pieces = new Piece[r.ReadInt32()];
        var faces = new Triangle[pieces.Length][];
        for (int p = 0; p < pieces.Length; p++)
        {
            pieces[p] = new(Text(), (PieceMode)r.ReadByte(), (Layer)r.ReadByte());
            faces[p] = new Triangle[r.ReadInt32()];
            for (int t = 0; t < faces[p].Length; t++) faces[p][t] = new(r.ReadInt32(), r.ReadInt32(), r.ReadInt32());
        }
        return new(bones, positions, weights, pieces, faces);
    }
}
