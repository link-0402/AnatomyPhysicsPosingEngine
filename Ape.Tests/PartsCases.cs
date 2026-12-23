using Ape;
using System.Diagnostics;
using System.Numerics;

// "parts <folder> [name]": the measured openings, shaft, testicles, tail, ears, lips and tongue of real characters, and whether they lie on their mesh.
static class PartsCases
{
    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        // A first body warms the code up, so the times below are the measuring's.
        if (files.Length > 0) _ = ReaderCases.Reader(folder).Read(ReaderCases.Load(files[0])).Parts();
        var said = new (bool Good, string Text)[files.Length];
        Parallel.For(0, files.Length, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(2, Environment.ProcessorCount / 4) }, i => said[i] = One(folder, files[i]));
        Console.WriteLine("mm. opening: spot, half its width at rest, spots left+right. tube: rings, length, usual radius, the first ring's to the last one's, tip, c: some cloth. lips: upper, middle, lower as y,z, corners as x,y,z. ears: the most left and right differ. ms: measuring, us: following all of it once");
        foreach (var (_, text) in said) Console.WriteLine(text);
        bool good = files.Length > 0 && said.All(s => s.Good);
        Console.WriteLine(good ? "parts: all sound" : "parts: FAILED");
        return good;
    }

    static string P(Vector3 v) => $"{v.X * 1000:F0},{v.Y * 1000:F0},{v.Z * 1000:F0}";
    static string Yz(BodySpot spot) => $"{spot.Rest.Y * 1000:F0},{spot.Rest.Z * 1000:F0}";
    static string Of(BodyTube? tube) => tube == null ? "-" : $"{tube.Rings.Length} {tube.Length * 1000:F0} r{tube.Radius * 1000:F1} ({string.Join(" ", tube.Rings.Select(r => $"{r.Radius * 1000:F0}"))}) from {tube.Rings[0].Along:F2} tip {P(tube.Tip.Rest)}{(tube.On == Ground.Cloth ? "c" : "")}";
    /// <summary>How long the line is against the bones on it, and where the shaft leaves the body.</summary>
    static string Root(CharacterBody body, BodyTube tube)
    {
        float bones = tube.Bones.Zip(tube.Bones.Skip(1), (a, b) => Vector3.Distance(body.Bones[a].Reference.Translation, body.Bones[b].Reference.Translation)).Sum();
        string root = tube.Root is { } r ? $"r{r.Radius * 1000:F1} {P(r.Middle.Rest)}, {r.Along * tube.Run * 1000:F1} along, the first ring r{tube.Rings[0].Radius * 1000:F1} {P(tube.Rings[0].Middle.Rest)} {(tube.Rings[0].Along - r.Along) * tube.Run * 1000:F1} further" : "-";
        return $"\n    shaft: run {tube.Run * 1000:F1}, bones {bones * 1000:F1}, past them {tube.Run / bones - 1:F3}, root {root}, the last rings {string.Join(" ", tube.Rings[^Math.Min(3, tube.Rings.Length)..].Select(r => P(r.Middle.Rest)))}";
    }
    /// <summary>The lips' middle against the middle of the bones at the middle of both lips.</summary>
    static string Joints(CharacterBody body, BodyLips lips)
    {
        var joints = new[] { "j_f_ulip_01_l", "j_f_ulip_01_r", "j_f_dlip_01_l", "j_f_dlip_01_r" }.Select(body.BoneNamed).Where(b => b >= 0).Select(b => body.Bones[b].Reference.Translation).ToArray();
        return joints.Length == 4 ? $" (off their joints {P(lips.Middle.Rest - joints.Aggregate((a, b) => a + b) / 4)})" : "";
    }
    static string Of(BodyBall? ball) => ball == null ? "-" : $"r{ball.Radius * 1000:F1} {P(ball.Middle.Rest)}";
    static string Of(BodyOpening? hole, Matrix4x4[] pose) => hole == null ? "-" : $"{P(hole.Spot.Rest)} w{hole.HalfWidth(pose, hole.Spot.Rest, -hole.Spot.RestFacing) * 1000:F1} {hole.Left.Length}+{hole.Right.Length}";

    static (bool, string) One(string folder, string file)
    {
        string name = Path.GetFileNameWithoutExtension(file);
        var body = ReaderCases.Reader(folder).Read(ReaderCases.Load(file));
        var clock = Stopwatch.StartNew();
        var parts = body.Parts();
        double took = clock.Elapsed.TotalMilliseconds;
        var pose = Array.ConvertAll(body.Bones, b => b.Reference);
        PartsTests.Follow(parts, pose);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        clock.Restart();
        for (int i = 0; i < 1000; i++) PartsTests.Follow(parts, pose);
        double follow = clock.Elapsed.TotalMilliseconds;
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;

        var wrong = new List<string>();
        int race = body.Race / 100;
        bool never = race is 11 or 12 || body.Race % 100 == 4, woman = race % 2 == 0, vanilla = name.StartsWith("vanilla_") || name.StartsWith("mens_c");
        var ears = new[] { parts.Ear(true), parts.Ear(false) };
        // A few thousand bytes are the runtime's own.
        if (bytes > 20000) wrong.Add($"{bytes} B OF GARBAGE");
        if (never && (parts.Front ?? parts.Rear ?? (object?)parts.Shaft ?? parts.Tail ?? ears[0] ?? ears[1] ?? (object?)parts.Lips) != null) wrong.Add("MEASURED");
        if (vanilla && race is 7 or 8 or 13 or 14 or 15 or 16 != (parts.Tail != null)) wrong.Add("TAIL");
        if (vanilla && ears.Any(e => race is 5 or 6 or 7 or 8 or 17 or 18 != (e != null))) wrong.Add("EARS");
        if (woman && parts.Shaft != null) wrong.Add("SHAFT");
        if (!never && parts.Lips == null) wrong.Add("LIPS");
        if (name is "tbse_x" or "hrbody_chubby" != (parts.Shaft != null)) wrong.Add("SHAFT");
        // Both go over into the body before the first ring, about as thick there.
        if (parts.Shaft is { } own && !(own.Root is { } root && root.Along < own.Rings[0].Along && MathF.Abs(root.Radius / own.Rings[0].Radius - 1) < .2f)) wrong.Add("ROOT");
        if (new[] { parts.Tail, parts.Tongue, parts.Ear(true), parts.Ear(false) }.Any(t => t?.Root != null)) wrong.Add("ROOT OF ANOTHER PART");
        BodyBall? one = parts.Testicle(true), two = parts.Testicle(false);
        if (never && new object?[] { parts.Tongue, parts.Clit, one, two }.Any(p => p != null)) wrong.Add("MEASURED");
        if (!never && body.BoneNamed("j_f_bero_01") >= 0 != (parts.Tongue != null)) wrong.Add("TONGUE");
        // How large they are on the bodies that have them, and which show a clit.
        float? large = name switch { "tbse_x" => .027f, "hrbody_chubby" => .059f, _ => null };
        if (new[] { one, two }.Any(b => (b != null) != (large != null) || b != null && MathF.Abs(b.Radius - large!.Value) > .002f) || one != null && two != null && !(one.Middle.Rest.X > two.Middle.Rest.X)) wrong.Add("TESTICLES");
        if (name is "worn" or "long_skirt" != (parts.Clit != null)) wrong.Add("CLIT");
        else if (parts.Clit is { } clit && !(clit.Rest.Z > parts.Front!.Spot.Rest.Z + .02f && MathF.Abs(clit.Rest.X) < .003f)) wrong.Add("CLIT ELSEWHERE");

        // What the left ear has against the right one, seen in a mirror.
        static Vector3 Mirror(Vector3 p) => p with { X = -p.X };
        float apart = 0;
        if (ears[0] is { } l && ears[1] is { } r)
        {
            apart = l.Rings.Length != r.Rings.Length ? 999 : l.Rings.Zip(r.Rings, (a, b) => MathF.Max(Vector3.Distance(a.Middle.Rest, Mirror(b.Middle.Rest)), MathF.Abs(a.Radius - b.Radius))).Max() * 1000;
            apart = MathF.Max(apart, MathF.Max(MathF.Abs(l.Length - r.Length), Vector3.Distance(l.Tip.Rest, Mirror(r.Tip.Rest))) * 1000);
        }
        else if (ears[0] != ears[1]) apart = 999;
        if (vanilla && apart > 2) wrong.Add("EARS DIFFER");

        // Every spot on a triangle, facing out.
        var spots = new List<(string Name, BodySpot Spot, Vector3 Out)>();
        foreach (var (what, hole) in new[] { ("front", parts.Front), ("rear", parts.Rear) })
        {
            if (hole == null) continue;
            spots.Add((what, hole.Spot, -Vector3.UnitY));
            if (hole.Inner is { } inner) spots.Add((what + "'s canal", inner, -Vector3.UnitY));
            // The sides are folded skin and face all ways.
            spots.AddRange(hole.Left.Concat(hole.Right).Select(s => (what + "'s side", s, s.RestFacing)));
        }
        if (parts.Clit != null) spots.Add(("clit", parts.Clit, -Vector3.UnitY));
        foreach (var ball in new[] { one, two }.OfType<BodyBall>()) spots.Add(("testicle", ball.Front, ball.Front.Rest - ball.Middle.Rest));
        foreach (var (what, tube) in new[] { ("shaft", parts.Shaft), ("tail", parts.Tail), ("left ear", ears[0]), ("right ear", ears[1]), ("tongue", parts.Tongue) })
        {
            if (tube == null) continue;
            spots.Add((what + "'s tip", tube.Tip, tube.Rings[^1].Middle.RestFacing));
            if (tube.Rings.Zip(tube.Rings.Skip(1)).Any(p => p.First.Along >= p.Second.Along) || tube.Rings.Any(x => !(x.Radius > 0) || x.Along is < 0 or > 1)) wrong.Add(what + "'s RINGS");
        }
        if (parts.Lips is { } lips)
        {
            foreach (var spot in new[] { lips.Upper, lips.Lower, lips.LeftCorner, lips.RightCorner }) spots.Add(("lips", spot, Vector3.UnitZ));
            float at = lips.Middle.Rest.Y;
            if (!(lips.Upper.Rest.Y > at && at > lips.Lower.Rest.Y)) wrong.Add("LIPS OUT OF ORDER");
            // Straight in from the lips: 52 to 100 mm on the game's own.
            var deep = lips.Back is { } back ? lips.Middle.Rest - back.Rest : default;
            if (deep.Z is < .04f or > .12f || MathF.Abs(deep.X) > .005f || MathF.Abs(deep.Y) > .03f) wrong.Add($"MOUTH'S BACK {P(deep)}");
            // The tongue ends inside the mouth, 10 to 25 mm behind the lips.
            if (parts.Tongue is { } tongue && !(tongue.Tip.Rest.Z < lips.Middle.Rest.Z && tongue.Tip.Rest.Z > lips.Middle.Rest.Z - .03f && MathF.Abs(tongue.Tip.Rest.X) < .003f)) wrong.Add($"TONGUE'S TIP {P(tongue.Tip.Rest)}");
            if (!(lips.LeftCorner.Rest.X > MathF.Max(lips.Upper.Rest.X, lips.Lower.Rest.X) + .005f && lips.RightCorner.Rest.X < MathF.Min(lips.Upper.Rest.X, lips.Lower.Rest.X) - .005f)) wrong.Add("CORNERS");
        }
        // An opening's mouth lies between the skin before and behind it.
        float off = spots.Where(s => !s.Spot.Inside).Select(s => ShapeCases.Off(body, s.Spot.Rest)).DefaultIfEmpty().Max() * 1000;
        if (off > 1) wrong.Add("OFF THE MESH");
        wrong.AddRange(spots.Where(s => Vector3.Dot(s.Spot.RestFacing, s.Out) <= 0).Select(s => $"{s.Name} at {P(s.Spot.Rest)} FACES IN"));

        string mouth = parts.Lips is { } m ? $"{Yz(m.Upper)} {Yz(m.Middle)} {Yz(m.Lower)} {P(m.LeftCorner.Rest)} {P(m.RightCorner.Rest)} back {(m.Back is { } b ? Yz(b) : "-")}{Joints(body, m)}" : "-";
        string text = $"{name,-14} front {Of(parts.Front, pose)} rear {Of(parts.Rear, pose)} shaft {(parts.ShaftSoft ? "soft " : "")}{Of(parts.Shaft)} testicles {Of(one)} {Of(two)} clit {(parts.Clit is { } c ? P(c.Rest) : "-")} tail {Of(parts.Tail)} ear {Of(ears[0])} differ {apart:F1} lips {mouth} tongue {Of(parts.Tongue)}  {took:F0} ms, {follow:F0} us  {string.Join(" ", wrong)}" +
            (parts.Shaft is { } drawn ? Root(body, drawn) : "") + string.Concat(parts.Missing.Select(x => "\n    " + x));
        return (wrong.Count == 0, text);
    }
}
