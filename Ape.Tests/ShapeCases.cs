using Ape;
using System.Diagnostics;
using System.Numerics;

// "shape <folder> [name]": the measured build of real characters, and whether it lies on their mesh.
static class ShapeCases
{
    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        // A first body warms the code up, so the times below are the measuring's.
        if (files.Length > 0) _ = ReaderCases.Reader(folder).Read(ReaderCases.Load(files[0])).Shape();
        var said = new (bool Good, string Text)[files.Length];
        Parallel.For(0, files.Length, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(2, Environment.ProcessorCount / 4) }, i => said[i] = One(folder, files[i]));
        Console.WriteLine("mm, width x depth, s: skin, c: some cloth. Limbs: the left one's first and last cut. sides: the most left and right differ. ball: radius, middle, front spot. ms: measuring, us: following all of it once");
        foreach (var (_, text) in said) Console.WriteLine(text);
        bool good = files.Length > 0 && said.All(s => s.Good);
        Console.WriteLine(good ? "shape: all sound" : "shape: FAILED");
        return good;
    }

    static string Of(BodyCut? cut) => cut == null ? "-" : $"{cut.Width * 1000:F0}x{cut.Depth * 1000:F0}{On(cut.On)}";
    static char On(Ground on) => on == Ground.Skin ? 's' : 'c';
    static string Of(BodySpot? spot) => spot == null ? "-" : $"{spot.Rest.X * 1000:F0},{spot.Rest.Y * 1000:F0},{spot.Rest.Z * 1000:F0}";
    static string Of(BodyBall? ball) => ball == null ? "-" : $"{ball.Radius * 1000:F1} {ball.Middle.Rest.X * 1000:F0} {ball.Middle.Rest.Y * 1000:F0} {ball.Middle.Rest.Z * 1000:F0} {ball.Front.Rest.X * 1000:F0},{ball.Front.Rest.Y * 1000:F0},{ball.Front.Rest.Z * 1000:F0}{On(ball.On)}";

    /// <summary>
    /// For kneeling: how far the shin's front stands off the straight line from the knee's joint to the ankle's, at its first and last
    /// cut, and how far skin and cloth go straight ahead of the knee's joint, as the first cut lies well below it. The mean of both
    /// legs, first as measured, then on a body whose hips are 95 cm high.
    /// </summary>
    static string Kneeling(CharacterBody body, BodyShape shape)
    {
        float size = body.BoneNamed("n_hara") is var hara and >= 0 ? body.Bones[hara].Reference.Translation.Y / .95f : 1;
        var (first, last, ahead, at, to) = (0f, 0f, 0f, 0f, 0f);
        char on = 's', under = 's';
        foreach (var leg in shape.Limbs.Where(l => l.Area == BodyArea.Shin))
        {
            string end = leg.Side == BodySide.Left ? "_l" : "_r";
            var (knee, ankle) = (body.Bones[body.BoneNamed("j_asi_b" + end)].Reference.Translation, body.Bones[body.BoneNamed("j_asi_d" + end)].Reference.Translation);
            var way = Vector3.Normalize(ankle - knee);
            (float Off, float Along) Stands(BodySpot spot) => Vector3.Dot(spot.Rest - knee, way) is var along ? (Vector3.Distance(spot.Rest, knee + way * along), along / Vector3.Distance(knee, ankle)) : default;
            var (a, b) = (Stands(leg.Cuts[0].Front), Stands(leg.Cuts[^1].Front));
            (first, at, last, to, ahead) = (first + a.Off / 2, at + a.Along / 2, last + b.Off / 2, to + b.Along / 2, ahead + Ahead(body, knee) / 2);
            (on, under) = (On(leg.Cuts[0].On), On(leg.Cuts[^1].On));
        }
        string By(float is_, float was) => $"{is_ * 1000:F1} at size 1 {is_ / size * 1000:F1} ({(is_ / size - was) * 1000:+0.0;-0.0})";
        return $"\n    kneeling: size {size:F3} shin's first cut {at * 100:F0} % down {on} {By(first, .055f)}, last {to * 100:F0} % {under} {By(last, .045f)}; straight ahead of the knee {By(ahead, .055f)}";
    }

    /// <summary>How far ahead of a place the furthest skin or cloth is, 15 cm at most.</summary>
    static float Ahead(CharacterBody body, Vector3 at)
    {
        float far = 0;
        foreach (var mesh in body.Meshes.Where(m => m.Cover is Cover.Skin or Cover.Cloth))
            for (int c = mesh.FirstCorner; c < mesh.FirstCorner + mesh.CornerCount; c += 3)
            {
                var (p, q, r) = (body.Rest[body.Corners[c]] - at, body.Rest[body.Corners[c + 1]] - at, body.Rest[body.Corners[c + 2]] - at);
                static float Side(Vector3 a, Vector3 b) => a.X * b.Y - a.Y * b.X;
                float u = Side(q, r), v = Side(r, p), w = Side(p, q), sum = u + v + w;
                if (MathF.Abs(sum) < 1e-12f || u / sum < 0 || v / sum < 0 || w / sum < 0) continue;
                float z = (p.Z * u + q.Z * v + r.Z * w) / sum;
                if (z < .15f) far = MathF.Max(far, z);
            }
        return far;
    }

    static (bool, string) One(string folder, string file)
    {
        string name = Path.GetFileNameWithoutExtension(file);
        var body = ReaderCases.Reader(folder).Read(ReaderCases.Load(file));
        var clock = Stopwatch.StartNew();
        var shape = body.Shape();
        double took = clock.Elapsed.TotalMilliseconds;
        var pose = Array.ConvertAll(body.Bones, b => b.Reference);
        clock.Restart();
        for (int i = 0; i < 1000; i++) ShapeTests.Follow(shape, pose);
        double follow = clock.Elapsed.TotalMilliseconds;
        var wrong = new List<string>();
        bool lalafell = body.Race / 100 is 11 or 12, woman = body.Race / 100 % 2 == 0;

        if (shape.Limbs.Length != 8) wrong.Add("LIMBS");
        if (shape.Torso.Length < 6) wrong.Add("TORSO");
        if (shape.Shoulder(true) == null || shape.Shoulder(false) == null) wrong.Add("SHOULDERS");
        if (shape.Waist == null || shape.Hips == null || !lalafell && shape.Waist.Width >= shape.Hips.Width) wrong.Add("WAIST");
        // The game's men have no skin that goes with the breast bones.
        if (woman && !lalafell && (shape.Breast(true) == null || shape.Breast(false) == null)) wrong.Add("BREASTS");
        var steps = shape.Torso.Zip(shape.Torso.Skip(1), (a, b) => b.Middle.Y - a.Middle.Y).Order().ToArray();
        if (steps.Length > 0 && steps[^1] > steps[steps.Length / 2] * 1.6f && !name.Contains("coat")) wrong.Add("GAP IN THE TORSO");
        if (new[] { true, false }.Any(left => shape.Butt(left) is { } b && b.Front.Rest.X * (left ? 1 : -1) < .015f)) wrong.Add("BUTT'S FRONT IN THE MIDDLE");
        if (lalafell != (shape.Butt(true) == null || shape.Butt(false) == null)) wrong.Add("BUTT");

        if (shape.Neck == null != (lalafell || body.Race % 100 == 4)) wrong.Add("NECK");
        // Which of these chests are bare. Of the game's own men it can't be told everywhere.
        string? nipples = name switch
        {
            "worn" or "flat_larue" or "rue_small" or "rue_medium" or "rue_large" or "yab_medium" or "tbse_x" or "hrbody_chubby" => "lr",
            // Open on the left.
            "hempen_camise" => "l",
            "long_skirt" or "loose_tshirt" or "twosided_tulle" or "mens_overcoat" or "cotton_kurta" or "cotton_shirt" or "cotton_tabard" or "velveteen_shirt" or "woolen_robe" => "",
            _ => woman || lalafell ? "" : null,
        };
        if (nipples != null && nipples != (shape.Nipple(true) != null ? "l" : "") + (shape.Nipple(false) != null ? "r" : "")) wrong.Add("NIPPLES");
        Vector3? known = name switch { "rue_medium" => new(.073f, 1.196f, .14f), "tbse_x" => new(.111f, 1.327f, .135f), _ => null };
        if (known is { } tip && !(Vector3.Distance(shape.Nipple(true)?.Rest ?? default, tip) < .002f && Vector3.Distance(shape.Nipple(false)?.Rest ?? default, tip with { X = -tip.X }) < .002f)) wrong.Add("NIPPLE ELSEWHERE");

        // What the left side has against the right one's, seen in a mirror.
        static Vector3 Mirror(Vector3 p) => p with { X = -p.X };
        float apart = 0;
        void Pair(Vector3? a, Vector3? b) => apart = MathF.Max(apart, a is { } p && b is { } q ? Vector3.Distance(p, Mirror(q)) * 1000 : a == null && b == null ? 0 : 999);
        // Mods and coats aren't even; the game's bodies are. A hem can close round one leg and just miss the other.
        bool even = name.StartsWith("vanilla_") || name.StartsWith("mens_c");
        foreach (var pair in shape.Limbs.GroupBy(l => l.Area))
            if (pair.Count() == 2 && pair.First().Cuts.Length == pair.Last().Cuts.Length)
                foreach (var (a, b) in pair.First().Cuts.Zip(pair.Last().Cuts))
                {
                    Pair(a.Front.Rest, b.Front.Rest);
                    Pair(a.Back.Rest, b.Back.Rest);
                    Pair(a.Left.Rest, b.Right.Rest);
                    Pair(a.Right.Rest, b.Left.Rest);
                }
            else if (even || pair.Count() != 2 || Math.Abs(pair.First().Cuts.Length - pair.Last().Cuts.Length) > 1) apart = 999;
        Pair(shape.Shoulder(true)?.Rest, shape.Shoulder(false)?.Rest);
        if (nipples == "lr") Pair(shape.Nipple(true)?.Rest, shape.Nipple(false)?.Rest);
        foreach (var get in new[] { shape.Breast, (Func<bool, BodyBall?>)shape.Butt })
        {
            Pair(get(true)?.Middle.Rest, get(false)?.Middle.Rest);
            Pair(get(true)?.Front.Rest, get(false)?.Front.Rest);
        }
        if (apart > (even ? 3 : 40)) wrong.Add("SIDES");

        // Every spot on a triangle, facing away from the middle of what it was measured on.
        var spots = new List<(BodySpot Spot, Vector3 From)>();
        foreach (var cut in shape.Limbs.SelectMany(l => l.Cuts).Concat(shape.Torso).Concat(new[] { shape.Waist, shape.Hips, shape.Neck }.OfType<BodyCut>()))
            foreach (var spot in new[] { cut.Front, cut.Back, cut.Left, cut.Right }) spots.Add((spot, cut.Middle));
        foreach (bool left in new[] { true, false })
        {
            if (shape.Nipple(left) is { } nipple) spots.Add((nipple, nipple.Rest with { Z = 0 }));
            if (shape.Shoulder(left) is { } top) spots.Add((top, body.Bones[body.BoneNamed(left ? "j_ude_a_l" : "j_ude_a_r")].Reference.Translation));
            foreach (var ball in new[] { shape.Breast(left), shape.Butt(left) }.OfType<BodyBall>()) spots.Add((ball.Front, ball.Middle.Rest));
        }
        float off = spots.Max(s => Off(body, s.Spot.Rest)) * 1000;
        if (off > 1) wrong.Add("OFF THE MESH");
        wrong.AddRange(spots.Where(s => Vector3.Dot(s.Spot.RestFacing, s.Spot.Rest - s.From) <= 0).Select(s => $"{s.Spot.Side} {s.Spot.Area} at {s.Spot.Rest * 1000:F0} FACES IN"));

        string Limb(BodyArea area) => shape.Limbs.FirstOrDefault(l => l.Area == area) is { } l ? $"{l.Cuts.Length} {Of(l.Cuts[0])} {Of(l.Cuts[^1])}" : "-";
        string text = $"{name,-13} arm {Limb(BodyArea.UpperArm),-17} {Limb(BodyArea.Forearm),-15} leg {Limb(BodyArea.Thigh),-19} {Limb(BodyArea.Shin),-17}" +
            $" torso {shape.Torso.Length} waist {Of(shape.Waist),-9} at {shape.Waist?.Middle.Y * 1000:F0} hips {Of(shape.Hips),-9} at {shape.Hips?.Middle.Y * 1000:F0}" +
            $" neck {Of(shape.Neck),-9} at {shape.Neck?.Middle.Y * 1000:F0} shoulder {shape.Shoulder(true)?.Rest.Y * 1000:F0} breast {Of(shape.Breast(true)),-31} nipples {Of(shape.Nipple(true)),-12} {Of(shape.Nipple(false)),-13} butt {Of(shape.Butt(true)),-31} sides {apart:F1}  {took:F0} ms, {follow:F0} us  {string.Join(" ", wrong)}" +
            Kneeling(body, shape) + string.Concat(shape.Missing.Select(m => "\n    " + m));
        return (wrong.Count == 0, text);
    }

    public static float Off(CharacterBody body, Vector3 at)
    {
        float best = 1;
        for (int c = 0; c < body.Corners.Length; c += 3)
        {
            var (p, q, r) = (body.Rest[body.Corners[c]], body.Rest[body.Corners[c + 1]], body.Rest[body.Corners[c + 2]]);
            if (Vector3.Clamp(at, Vector3.Min(p, Vector3.Min(q, r)) - new Vector3(best), Vector3.Max(p, Vector3.Max(q, r)) + new Vector3(best)) != at) continue;
            var bary = SurfaceMesh.ClosestOn(at, p, q, r);
            best = MathF.Min(best, Vector3.Distance(at, p * bary.X + q * bary.Y + r * bary.Z));
        }
        return best;
    }
}
