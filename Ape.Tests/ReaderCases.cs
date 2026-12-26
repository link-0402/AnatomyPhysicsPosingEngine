using Ape;
using System.Diagnostics;
using System.Numerics;
using System.Text.Json;

// "reader <folder> [name]": the body reader on real characters, kept outside the repository (docs/reader.md).
static class ReaderCases
{
    sealed record SkeletonFile(string[] Bones, int[] Parents, float[][] Reference);
    sealed record CaseFile(ushort Race, string? RaceFile, SkeletonFile[] Skeletons, ModelInput[] Models);

    public static CharacterInput Load(string file)
    {
        string folder = Path.GetDirectoryName(Path.GetFullPath(file))!;
        string At(string path) => path.StartsWith("mods/") ? Path.Combine(folder, path) : path;
        var read = JsonSerializer.Deserialize<CaseFile>(File.ReadAllText(file), new JsonSerializerOptions { PropertyNameCaseInsensitive = true })!;
        return new(read.Race, [.. read.Skeletons.Select(s => new SkeletonInput(s.Bones, s.Parents,
                [.. s.Reference.Select(r => new BoneTransform(new(r[0], r[1], r[2]), new(r[3], r[4], r[5], r[6]), new(r[7], r[8], r[9])))]))],
            [.. read.Models.Select(m => m with { File = At(m.File) })], read.RaceFile is { } races ? At(races) : null);
    }

    public static BodyReader Reader(string folder) => new(path =>
        Path.Combine(folder, "files", path) is var file && File.Exists(file) ? File.ReadAllBytes(file) : null);

    public static bool Table(string folder, string only)
    {
        var cases = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToDictionary(f => Path.GetFileNameWithoutExtension(f), Load);
        bool good = cases.Count > 0;
        Console.WriteLine("case            read ms  again  vertices  triangles  surface  build ms  hand skin  rims mm  problems");
        foreach (var (name, input) in cases)
        {
            var reader = Reader(folder);
            var clock = Stopwatch.StartNew();
            var body = reader.Read(input);
            double first = clock.Elapsed.TotalMilliseconds;
            clock.Restart();
            reader.Read(input);
            double second = clock.Elapsed.TotalMilliseconds;
            clock.Restart();
            var surface = body.Surface();
            var solid = body.Clearance(surface)!;
            double build = clock.Elapsed.TotalMilliseconds;

            int hands = 0;
            foreach (var mesh in body.Meshes.Where(m => m.Cover == Cover.Skin))
                for (int v = mesh.FirstVertex; v < mesh.FirstVertex + mesh.VertexCount; v++)
                    if (body.Areas[v] == BodyArea.Hand) hands++;
            // Numbers stay numbers, weights add up, and the solid holds the body's middle.
            var wrong = new List<string>();
            if (!body.Rest.All(p => float.IsFinite(p.X + p.Y + p.Z))) wrong.Add("PLACES");
            if (Enumerable.Range(0, body.Rest.Length).Any(v => body.SkinWeights.AsSpan(v * CharacterBody.Slots, CharacterBody.Slots).ToArray().Sum(w => w) != 255)) wrong.Add("WEIGHTS");
            var nowhere = Enumerable.Range(0, body.Rest.Length).Where(v => body.Areas[v] == BodyArea.None).Select(v => body.Bones[body.SkinBones[v * CharacterBody.Slots]].Name).Distinct().ToArray();
            if (nowhere.Length > 0) wrong.Add("NO AREA ON " + string.Join(", ", nowhere));
            var pose = Array.ConvertAll(body.Bones, b => b.Reference);
            var points = new PointSurface(new BodySnapshot(new BodyPose(1, solid, pose, Vector3.One, Matrix4x4.Identity)));
            var chest = points.Query(Sweep.Ball(pose[body.BoneNamed("j_sebo_b")].Translation, .01f));
            if (chest.Quality != Quality.ProvenInside) wrong.Add($"CHEST {chest.Quality} {chest.Gap:F3}");
            if (hands == 0 && name.StartsWith("vanilla")) wrong.Add("HANDS");
            good &= wrong.Count == 0;
            Console.WriteLine($"{name,-15} {first,7:F0} {second,6:F0} {body.Rest.Length,9} {body.Corners.Length / 3,10} {surface.TriCount,8} {build,9:F0} {hands,10} {Rims(body),8}  {string.Join(" ", wrong)} {string.Join(" ", body.Problems)}");
        }

        // The race file should take one race's bones onto the next one's: the models it is for follow them.
        var skeletons = cases.Where(c => c.Key.StartsWith("vanilla")).ToDictionary(c => (int)c.Value.Race, c => Places(c.Value.Skeletons[0]));
        string pbd = Path.Combine(folder, "files", RaceDeformer.GamePath);
        if (skeletons.Count > 1 && File.Exists(pbd))
        {
            var races = new RaceDeformer(File.ReadAllBytes(pbd));
            Console.WriteLine("\nbones of a race whose models another one wears, after reshaping (mm): median, left hand");
            foreach (var (to, wanted) in skeletons)
                foreach (var (from, bones) in skeletons)
                {
                    if (races.Onto(to, from) is not { } steps) continue;
                    var off = bones.Where(b => steps.ContainsKey(b.Key) && wanted.ContainsKey(b.Key) && !b.Key.StartsWith("j_kami") && !b.Key.StartsWith("n_sippo"))
                        .Select(b => (b.Key, Off: Vector3.Distance(Vector3.Transform(b.Value, steps[b.Key]), wanted[b.Key]) * 1000)).OrderBy(b => b.Off).ToArray();
                    if (off.Length == 0) continue;
                    Console.WriteLine($"  c{from:0000} on c{to:0000}: {off[off.Length / 2].Off,6:F1} {off.FirstOrDefault(b => b.Key == "j_te_l").Off,6:F1}{(off[off.Length / 2].Off > 1 ? "  over 1 mm" : "")}");
                }
        }
        Console.WriteLine(good ? "reader cases: all sound" : "reader cases: FAILED");
        return good;
    }

    internal static Dictionary<string, Vector3> Places(SkeletonInput skeleton)
    {
        var at = new Matrix4x4[skeleton.Bones.Length];
        for (int b = 0; b < at.Length; b++) at[b] = skeleton.Reference[b].Matrix * (skeleton.Parents[b] >= 0 ? at[skeleton.Parents[b]] : Matrix4x4.Identity);
        return Enumerable.Range(0, at.Length).ToDictionary(b => skeleton.Bones[b], b => at[b].Translation);
    }

    // How far the top's open wrist edges are from the gloves' skin: the worst of both hands, "-" without a pair.
    static string Rims(CharacterBody body)
    {
        var top = body.Meshes.Where(m => m.GamePath!.EndsWith("_top.mdl") && m.GamePath.Contains("/equipment/") && m.Cover == Cover.Skin).ToArray();
        var gloves = body.Meshes.Where(m => m.GamePath!.EndsWith("_glv.mdl") && m.Cover == Cover.Skin).ToArray();
        if (top.Length == 0 || gloves.Length == 0) return "-";
        var edges = new Dictionary<(Vector3, Vector3), int>();
        foreach (var mesh in top)
            for (int c = mesh.FirstCorner; c < mesh.FirstCorner + mesh.CornerCount; c++)
            {
                var (a, b) = (body.Rest[body.Corners[c]], body.Rest[body.Corners[c % 3 == 2 ? c - 2 : c + 1]]);
                if (!edges.Remove((b, a))) edges[(a, b)] = body.Corners[c];
            }
        float worst = -1;
        foreach (var ((at, _), v) in edges)
        {
            if (body.Areas[v] is not (BodyArea.Forearm or BodyArea.Hand)) continue;
            float near = gloves.Min(m => Enumerable.Range(m.FirstVertex, m.VertexCount).Min(g => Vector3.Distance(at, body.Rest[g])));
            worst = MathF.Max(worst, near * 1000);
        }
        return worst < 0 ? "-" : worst.ToString("F2");
    }
}
