using Ape;
using System.Numerics;
using static MadeFiles;

// Measuring made-up parts of known size. PartsCases runs it on real ones.
static class PartsTests
{
    const string Skin = "/mt_c0801b0001_a.mtrl", Cloth = "/mt_c0801e0001_dwn_a.mtrl", Fur = "/mt_c0801t0001_a.mtrl", Hair = "/mt_c0801h0001_hir_a.mtrl",
        Face = "/mt_c0801f0001_fac_a.mtrl", Brows = "/mt_c0801f0001_etc_a.mtrl";
    const string Legs = "c0801e0000_dwn.mdl", TailModel = "c0801t0001_til.mdl", HairModel = "c0801h0001_hir.mdl", FaceModel = "c0801f0001_fac.mdl", EarModel = "c0801z0001_zer.mdl";
    static readonly BoneTransform Still = new(default, Quaternion.Identity, Vector3.One);
    static readonly bool[] Both = [true, false];

    // Bones by their place in the body, metres. The hard shaft runs forward, the soft one down, the tail back and down.
    static readonly Vector3 TailRoot = new(0, 1, -.1f), TailWay = Vector3.Normalize(new(0, -.5f, -.87f)), Hole = new(0, .85f, 0), Mouth = new(0, 1.42f, .1f), Tongue = Mouth + new Vector3(0, -.004f, -.06f);
    static readonly Vector3 Bud = Hole + new Vector3(0, 0, .033f);
    static Vector3 TongueAt(float i) => Tongue + new Vector3(0, 0, .015f * i);
    static Vector3 BallAt(bool left) => new(left ? .02f : -.02f, .84f, .08f);
    static Vector3 HardAt(int i) => new(0, .9f, .1f + i * .03f);
    static Vector3 SoftAt(int i) => new(0, .88f - i * .025f, .1f);
    static Vector3 TailAt(int i) => TailRoot + TailWay * i * .15f;
    static readonly string[] Hard = Row("iv_ochinko_", "abcdef"), Soft = Row("iv_funyachin_phy_", "abcd"), Tail = Row("n_sippo_", "abcde");
    static string[] Row(string name, string letters) => [.. letters.Select(l => name + l)];
    static Vector3 EarAt(bool left) => new(left ? .06f : -.06f, 1.55f, 0);
    static readonly Vector3 EarWay = Vector3.Normalize(new(.5f, 1, -.3f));

    static SkeletonInput Bones(Func<string, bool>? has = null, BoneTransform? root = null, Func<int, Vector3>? tail = null)
    {
        var all = new List<(string Name, Vector3 At)> { ("n_root", default), ("j_kosi", new(0, 1, 0)), ("j_kao", new(0, 1.45f, 0)), ("j_f_bero_01", Tongue), ("j_f_bero_02", TongueAt(1)), ("j_f_bero_03", TongueAt(2)), ("iv_omanko", Hole + new Vector3(0, .03f, 0)), ("iv_koumon", Hole + new Vector3(0, .03f, -.05f)), ("iv_kuritto", Bud + new Vector3(0, .03f, 0)) };
        for (int i = 0; i < 6; i++) all.Add((Hard[i], HardAt(i)));
        for (int i = 0; i < 4; i++) all.Add((Soft[i], SoftAt(i)));
        for (int i = 0; i < 5; i++) all.Add((Tail[i], (tail ?? TailAt)(i)));
        foreach (string end in new[] { "_l", "_r" })
        {
            var side = new Vector3(end == "_l" ? 1 : -1, 1, 1);
            var ear = EarAt(end == "_l");
            all.AddRange([("iv_kougan" + end, BallAt(end == "_l") + new Vector3(0, .025f, 0)), ("iv_inshin" + end, Hole + new Vector3(.007f, 0, 0) * side), ("iv_koumon" + end, Hole + new Vector3(0, .03f, -.05f)), ("j_mimi" + end, ear),
                ("j_zera_a" + end, ear), ("j_zera_b" + end, ear + EarWay * side * .1f), ("j_zerb_a" + end, ear), ("j_zerb_b" + end, ear + EarWay * side * .1f),
                ("j_f_ulip_01" + end, Mouth + new Vector3(.005f, .01f, 0) * side), ("j_f_dlip_01" + end, Mouth + new Vector3(.005f, -.01f, 0) * side)]);
        }
        var kept = all.Where(b => has?.Invoke(b.Name) ?? true).ToArray();
        return new([.. kept.Select(b => b.Name)], [.. kept.Select((_, i) => i == 0 ? -1 : 0)], [.. kept.Select((b, i) => i == 0 && root is { } r ? r : Still with { At = b.At })]);
    }

    /// <summary>A pipe through these places, square to its way at each, closed by a point at the end if there is one.</summary>
    static Mesh Pipe(string material, Vector3[] middles, int around, Func<int, float> radius, Func<int, int, (string, byte)[]> on, Vector3? tip = null, float round = 1)
    {
        var (positions, normals, weights, triangles) = (new List<Vector3>(), new List<Vector3>(), new List<(string, byte)[]>(), new List<int>());
        for (int r = 0; r < middles.Length; r++)
        {
            var way = Vector3.Normalize(middles[Math.Min(r + 1, middles.Length - 1)] - middles[Math.Max(r - 1, 0)]);
            var side = Vector3.Normalize(Vector3.UnitX - way * way.X);
            var up = Vector3.Cross(way, side);
            for (int i = 0; i < around; i++)
            {
                var (sin, cos) = MathF.SinCos(MathF.Tau * round * i / (round < 1 ? around - 1 : around));
                var outward = side * cos + up * sin;
                positions.Add(middles[r] + outward * radius(r));
                normals.Add(outward);
                weights.Add(on(r, i));
                if (round < 1 && i == around - 1) continue;
                int here = r * around + i, next = r * around + (i + 1) % around;
                if (r + 1 < middles.Length) triangles.AddRange([here, next, here + around, next, next + around, here + around]);
                else if (tip != null) triangles.AddRange([here, next, middles.Length * around]);
            }
        }
        if (tip is { } end)
        {
            positions.Add(end);
            normals.Add(Vector3.Normalize(end - middles[^1]));
            weights.Add(on(middles.Length - 1, 0));
        }
        return new(material, [.. positions], [.. normals], [.. weights], [new([.. triangles])]);
    }

    static Vector3[] Line(Vector3 a, Vector3 b, int rings) => [.. Enumerable.Range(0, rings).Select(i => Vector3.Lerp(a, b, i / (rings - 1f)))];

    /// <summary>All of each ring on the nearest of the bones.</summary>
    static Func<int, int, (string, byte)[]> Nearest(Vector3[] middles, string[] bones, Func<int, Vector3> at) =>
        (r, _) => [(bones[Enumerable.Range(0, bones.Length).MinBy(b => Vector3.Distance(at(b), middles[r]))], 255)];

    /// <summary>A hard shaft with its skin off the bones' line by that much: 15 cm of bones, and 3 more to the tip.</summary>
    static Mesh Shaft(string material, float radius, int around = 6, int rings = 7, Vector3 off = default, float from = 0, float to = .16f, float? tip = .18f, float end = float.NaN)
    {
        var places = Line(HardAt(0) + new Vector3(0, 0, from), HardAt(0) + new Vector3(0, 0, to), rings);
        return Pipe(material, [.. places.Select(p => p + off)], around, r => float.IsNaN(end) ? radius : float.Lerp(radius, end, r / (rings - 1f)), Nearest(places, Hard, HardAt), tip is { } t ? HardAt(0) + new Vector3(0, 0, t) + off : null);
    }

    /// <summary>The same on a body: of its first 3 cm only what lies below that height, against its middle, is its own, and the hips hold the rest.</summary>
    static Mesh Grown(float below = .0001f, Vector3 off = default) => Shaft(Skin, .02f, 24, 33, off) is var whole ?
        whole with { Weights = [.. whole.Weights.Select((w, i) => whole.Positions[i].Z < .1301f && whole.Positions[i].Y > .9f + off.Y + below ? [("j_kosi", 200), (w[0].Bone, (byte)55)] : w)] } : null!;

    static Mesh TailMesh(int around, int rings, float radius = .03f, string material = Fur, string[]? bones = null, float length = .62f) =>
        Line(TailRoot, TailRoot + TailWay * length, rings) is var places ? Pipe(material, places, around, _ => radius, Nearest(places, bones ?? Tail, TailAt), TailRoot + TailWay * (length + .02f)) : null!;

    static Mesh EarMesh(string material, bool left, string bone, float round = 1, int around = 8, float length = .1f)
    {
        var way = EarWay * new Vector3(left ? 1 : -1, 1, 1);
        // The same side of both is open.
        var mesh = Pipe(material, Line(EarAt(left), EarAt(left) + way * length * .9f, 4), around, r => .03f - r * .008f, (r, _) => [(bone + (left ? "_l" : "_r"), 255)], round < 1 ? null : EarAt(left) + way * length, round);
        return mesh;
    }

    static Mesh Sheet(string material, int wide, int tall, Func<float, float, Vector3> at, Vector3 facing, Func<Vector3, (string, byte)[]> on)
    {
        var positions = Enumerable.Range(0, wide * tall).Select(i => at(i % wide / (wide - 1f), i / wide / (tall - 1f))).ToArray();
        var triangles = new List<int>();
        for (int i = 0; i < wide * (tall - 1); i++)
            if (i % wide < wide - 1) triangles.AddRange([i, i + 1, i + wide, i + 1, i + wide + 1, i + wide]);
        return new(material, positions, [.. positions.Select(_ => facing)], [.. positions.Select(on)], [new([.. triangles])]);
    }

    static (string, byte)[] Some(string bone, float share, string rest = "j_kosi") => (byte)MathF.Round(share * 255) is var w && w > 0 ? [(bone, w), (rest, (byte)(255 - w))] : [(rest, 255)];

    /// <summary>
    /// Skin that faces down with an opening in it, and a wall on each side of it, 4 cm long, one centimetre off its middle.
    /// In front of it the bone carries some more skin, less than half as much.
    /// </summary>
    static Mesh[] Opening(string material = Skin, float most = .5f, float sides = .33f, Vector3 off = default, string bone = "iv_omanko", string side = "iv_inshin", Func<bool, bool>? has = null, float apart = .01f) => [
        Sheet(material, 21, 21, (x, z) => Hole + off + new Vector3(x - .5f, 0, z - .5f) * .1f, -Vector3.UnitY, p => Some(bone, Vector3.Distance(p, Hole + off) is var far && far < .006f ? most : p.Z > Hole.Z + off.Z + .001f ? most * MathF.Max(0, .5f - far / .08f) : 0)),
        .. Both.Where(left => has?.Invoke(left) ?? true).Select(left => Sheet(material, 9, 3, (z, y) => Hole + off + new Vector3(left ? apart : -apart, y * .01f, (z - .5f) * .04f), left ? -Vector3.UnitX : Vector3.UnitX,
            _ => Some(side + (left ? "_l" : "_r"), sides)))];

    /// <summary>A little skin in front of the opening that its bone carries, less further out.</summary>
    static Mesh Small(string material = Skin, Vector3 off = default, float round = .012f, float flat = 0) => Sheet(material, 25, 25, (x, z) => Bud + off + new Vector3(x - .5f, 0, z - .5f) * round * 2, -Vector3.UnitY,
        p => Some("iv_kuritto", .76f * MathF.Max(flat, 1 - Vector3.Distance(p, Bud + off) / round)));

    const float BallRadius = .025f;
    /// <summary>The lower half of a ball and a little more, as skin that hangs from the body.</summary>
    static Mesh[] Balls(string material = Skin, float reach = 1.7f, float radius = BallRadius) => [.. Both.Select(left => ShapeTests.Cap(material, BallAt(left), radius, Vector3.Normalize(new(0, -.9f, .3f)), reach, 24, left ? "iv_kougan_l" : "iv_kougan_r"))];

    /// <summary>A tongue 48 mm long and that thick.</summary>
    static Mesh Lick(float radius = .008f, string material = Face)
    {
        var places = Line(TongueAt(0), TongueAt(3), 7);
        return Pipe(material, places, 12, _ => radius, Nearest(places, ["j_f_bero_01", "j_f_bero_02", "j_f_bero_03"], i => TongueAt(i)), TongueAt(3.2f));
    }

    /// <summary>A fifth of the wall is nearer than this to the line down through the opening, if it stands that far off it.</summary>
    static float Wall(float off) => MathF.Sqrt(off * off + .004f * .004f);

    /// <summary>
    /// A flat face with a mouth 4 cm wide: above and below it a lip carried by its bones, whole for a centimetre and then less.
    /// Behind it lies the inside of the mouth, on the upper lip's bones, and its teeth.
    /// </summary>
    static Mesh[] Lips(float open = 0, bool beard = false, Func<bool, bool>? has = null)
    {
        (string, byte)[] On(Vector3 p, bool upper)
        {
            float beside = MathF.Abs(p.X) - .02f, away = MathF.Abs(p.Y - Mouth.Y) - open / 2;
            float share = Math.Clamp(2 - away / .01f, 0, 1) * Math.Clamp(1 - beside / .02f, 0, 1);
            string end = p.X >= 0 ? "_l" : "_r", own = (upper ? "j_f_ulip_01" : "j_f_dlip_01") + end, other = (upper ? "j_f_dlip_01" : "j_f_ulip_01") + end;
            // From the corners on the skin is one, and at the mouth's height both hold it.
            float half = beside >= -1e-4f ? share * Math.Clamp(.5f - away / .01f, 0, .5f) : 0;
            return [(own, (byte)MathF.Round((share - half) * 255)), (other, (byte)MathF.Round(half * 255)), ("j_kao", (byte)(255 - MathF.Round((share - half) * 255) - MathF.Round(half * 255)))];
        }
        var lips = Both.Where(u => has?.Invoke(u) ?? true).Select(upper => Sheet(Face, 41, 21, (x, y) => Mouth + new Vector3((x - .5f) * .08f, (MathF.Abs(x - .5f) > .2499f ? 0 : open / 2) * (upper ? 1 : -1) + (upper ? y : -y) * .04f, 0), Vector3.UnitZ, p => On(p, upper)));
        return [.. lips,
            Sheet(Face, 9, 9, (x, y) => Mouth + new Vector3((x - .5f) * .05f, (y - .8f) * .05f, -.01f), Vector3.UnitZ, p => [(p.X >= 0 ? "j_f_ulip_01_l" : "j_f_ulip_01_r", 255)]),
            Sheet(Face, 5, 5, (x, y) => Mouth + new Vector3((x - .5f) * .03f, (y - .5f) * .02f, -.005f), Vector3.UnitZ, _ => [("j_kao", 255)]),
            .. beard ? [Sheet(Brows, 9, 9, (x, y) => Mouth + new Vector3((x - .3f) * .06f, (y - 1) * .05f, .004f), Vector3.UnitZ, _ => [("j_f_dlip_01_l", 255)])] : Array.Empty<Mesh>()];
    }

    static Mesh Loose(string material, string bone, params Vector3[] corners) =>
        new(material, corners, [.. corners.Select(_ => Vector3.UnitZ)], [.. corners.Select(_ => new[] { (bone, (byte)255) })], [new([0, 1, 2])]);

    static CharacterBody Body(ushort race, SkeletonInput? skeleton, params (string File, Mesh[] Meshes)[] models) =>
        Files(race, skeleton, models) is var (input, files) ? new BodyReader(files.GetValueOrDefault).Read(input) : null!;

    static (CharacterInput Input, Dictionary<string, byte[]> Files) Files(ushort race, SkeletonInput? skeleton, params (string File, Mesh[] Meshes)[] models)
    {
        var files = models.ToDictionary(m => m.File, m => Model([], m.Meshes));
        return (new(race, [skeleton ?? Bones()], [.. files.Keys.Select(f => new ModelInput(f, f))]), files);
    }

    /// <summary>Somebody with all the parts, as files.</summary>
    public static (CharacterInput Input, Dictionary<string, byte[]> Files) Everything() => Files(801, null, (Legs, [Grown(), .. Opening(), Small(), .. Balls()]), (TailModel, [TailMesh(8, 5)]),
        (HairModel, [.. Both.Select(left => EarMesh(Hair, left, "j_mimi"))]), (FaceModel, [.. Lips(), Lick()]));
    static BodyParts Legged(params Mesh[] meshes) => Body(801, null, (Legs, meshes)).Parts();
    static BodyParts Whole(ushort race, SkeletonInput? skeleton = null) => Body(race, skeleton, (Legs, [Shaft(Skin, .02f), .. Opening(), .. Opening(off: new(0, 0, -.05f), bone: "iv_koumon", side: "iv_koumon"), Small(), .. Balls()]),
        (TailModel, [TailMesh(8, 5)]), (HairModel, [.. Both.Select(left => EarMesh(Hair, left, "j_mimi"))]), (FaceModel, [.. Lips(), Lick()])).Parts();

    /// <summary>What a pipe of so many corners measures as: the mean distance of its sides from its middle.</summary>
    static float Mean(float radius, int around)
    {
        float inner = radius * MathF.Cos(MathF.PI / around), half = radius * MathF.Sin(MathF.PI / around), sum = 0;
        for (int i = 0; i < 100; i++) sum += MathF.Sqrt(inner * inner + MathF.Pow((i + .5f) / 100 * half, 2));
        return sum / 100;
    }

    /// <summary>The furthest any ring's middle is off this line and its radius off this one, in mm. The last ones may lie in the closing cone.</summary>
    static float Off(BodyTube? tube, Func<Vector3, Vector3> line, Func<Vector3, float> radius, float until = 1)
    {
        if (tube == null) return 999;
        float worst = 0;
        foreach (var ring in tube.Rings.Where(r => r.Along <= until))
            worst = MathF.Max(worst, MathF.Max(Vector3.Distance(ring.Middle.Rest, line(ring.Middle.Rest)), MathF.Abs(ring.Radius - radius(ring.Middle.Rest))) * 1000);
        return worst;
    }
    static float ShaftOff(BodyTube? tube, float radius, Vector3 off = default) => Off(tube, p => new(off.X, .9f + off.Y, p.Z), _ => radius, .88f);

    static float Apart(BodyTube? a, BodyTube? b) => a == null || b == null || a.Rings.Length != b.Rings.Length ? 999 :
        MathF.Max(a.Rings.Zip(b.Rings, (p, q) => MathF.Max(Vector3.Distance(p.Middle.Rest, q.Middle.Rest), MathF.Abs(p.Radius - q.Radius))).Max(), Vector3.Distance(a.Tip.Rest, b.Tip.Rest)) * 1000;

    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check(name, ok, detail);

        // ---- Tubes
        var bare = Legged(Shaft(Skin, .02f));
        var shaft = bare.Shaft;
        Check("parts: a shaft of six corners measures true", ShaftOff(shaft, Mean(.02f, 6)) < .1f && shaft!.On == Ground.Skin && MathF.Abs(shaft.Radius - Mean(.02f, 6)) < .0001f && shaft.Rings.Length >= 20, $"{ShaftOff(shaft, Mean(.02f, 6)):F2} mm, {shaft?.Rings.Length} rings");
        Check("parts: its tip is its furthest skin, its length from the first bone to there", shaft != null && Vector3.Distance(shaft.Tip.Rest, HardAt(0) + new Vector3(0, 0, .18f)) < 1e-4f && shaft.Tip.RestFacing.Z > .9f &&
            MathF.Abs(shaft.Length - .18f) < .0005f && !bare.ShaftSoft && shaft.Bones.Length == 6 && shaft.Rings.Zip(shaft.Rings.Skip(1)).All(p => p.First.Along < p.Second.Along) && shaft.Rings[^1].Along < 1, $"{shaft?.Tip.Rest} {shaft?.Length:F4}");
        var high = new Vector3(.004f, .012f, 0);
        Check("parts: skin off the bones' line is measured where it is", ShaftOff(Legged(Shaft(Skin, .02f, 24, off: high)).Shaft, Mean(.02f, 24), high) < .1f, $"{ShaftOff(Legged(Shaft(Skin, .02f, 24, off: high)).Shaft, Mean(.02f, 24), high):F2} mm");
        var cone = Legged(Shaft(Skin, .03f, 16, end: .014f)).Shaft;
        Check("parts: a tapering one gets thinner", Off(cone, p => new(0, .9f, p.Z), p => Mean(float.Lerp(.03f, .014f, (p.Z - .1f) / .16f), 16), .88f) < .1f && MathF.Abs(cone!.Radius - .021f) < .001f, $"{cone?.Radius:F4}");
        var gap = Body(801, Bones(b => b is not ("iv_ochinko_a" or "iv_ochinko_c")), (Legs, [Shaft(Skin, .02f)])).Parts().Shaft;
        Check("parts: a row with bones missing runs from the first there is", gap is { Bones.Length: 4 } && ShaftOff(gap, Mean(.02f, 6)) < .1f && MathF.Abs(gap.Length - .15f) < .0005f, $"{gap?.Length:F3}");

        // The upper half of the first centimetres goes with the hips.
        var rootless = Shaft(Skin, .02f, 12, 17);
        var merged = Legged(rootless with { Weights = [.. rootless.Weights.Select((w, i) => rootless.Positions[i] is { Z: < .145f, Y: > .9f } ? [("j_kosi", 200), (w[0].Bone, (byte)55)] : w)] }).Shaft;
        Check("parts: no rings where it isn't closed", merged != null && merged.Rings[0].Middle.Rest.Z is > .14f and < .16f && ShaftOff(merged, Mean(.02f, 12)) < .5f, $"{merged?.Rings[0].Middle.Rest} {ShaftOff(merged, Mean(.02f, 12)):F2} mm");
        Check("parts: how far its tip is along the bones' line", shaft is { Run: var far0 } && MathF.Abs(far0 - .18f) < 1e-5f && MathF.Abs(gap!.Run - .15f) < 1e-5f && shaft.Rings.All(r => MathF.Abs(r.Along * shaft.Run - (r.Middle.Rest.Z - .1f)) < 1e-4f), $"{shaft?.Run}");
        foreach (var beside in new[] { default, high })
        {
            var grown = Legged(Grown(off: beside)).Shaft;
            var root = grown?.Root;
            var whole = Legged(Shaft(Skin, .02f, 24, 33, beside)).Shaft!;
            Check("parts: where it leaves the body its root is the circle through what is there", root != null && Vector3.Distance(root.Middle.Rest, HardAt(0) + beside with { Z = root.Middle.Rest.Z - .1f }) < .0005f && MathF.Abs(root.Radius - .02f) < .0005f && root.Middle.Rest.Z < .101f && root.Along * grown!.Run < .001f &&
                Vector3.Dot(root.Middle.RestFacing, Vector3.UnitZ) > .999f, $"{root?.Middle.Rest} {root?.Radius:F4}, the first ring at {grown?.Rings[0].Middle.Rest}");
            Check("parts: which isn't one of its rings and changes none", grown != null && grown.Rings[0].Middle.Rest.Z > .12f && !grown.Rings.Contains(root!) && grown.Tip.Rest == whole.Tip.Rest && grown.Rings.Where(r => r.Middle.Rest.Z > .135f).All(r => whole.Rings.Any(c => c.Middle.Rest == r.Middle.Rest && c.Radius == r.Radius)));
        }
        Check("parts: with less than half there it lies as far up as half is", Legged(Grown(-.008f)).Shaft is { } sunk && (sunk.Root == null || sunk.Root.Middle.Rest.Z > .125f), $"{Legged(Grown(-.008f)).Shaft?.Root?.Middle.Rest}");
        Check("parts: rings from the first bone on need no root", shaft!.Rings[0].Along * shaft.Run < .001f && shaft.Root == null && cone!.Root == null);
        var torn = Legged(Shaft(Skin, .02f), Loose(Skin, Hard[5], HardAt(5), HardAt(4), default));
        Check("parts: a torn triangle moves nothing", Apart(shaft, torn.Shaft) < .01f, $"{Apart(shaft, torn.Shaft):F2} mm");

        // ---- The shaft's two rows, and what is worn on it
        var softPlaces = Line(SoftAt(0), SoftAt(3) - new Vector3(0, .02f, 0), 6);
        var soft = Pipe(Skin, softPlaces, 12, _ => .018f, Nearest(softPlaces, Soft, SoftAt), SoftAt(3) - new Vector3(0, .025f, 0));
        var limp = Legged(soft, Shaft(Skin, .004f, 6, 3, to: .03f, tip: .031f));
        Check("parts: the row with more skin on it is the shaft's", limp.ShaftSoft && limp.Shaft is { Bones.Length: 4 } s && MathF.Abs(s.Radius - Mean(.018f, 12)) < .0002f && !Legged(soft, Shaft(Skin, .03f, 12)).ShaftSoft, $"{limp.ShaftSoft} {limp.Shaft?.Radius:F4}");
        var briefs = Shaft(Cloth, .026f, 12, 9, from: -.02f, to: .19f, tip: .2f);
        var covered = Legged(Shaft(Skin, .02f), briefs);
        Check("parts: cloth over it doesn't count", Apart(shaft, covered.Shaft) < .01f && covered.Shaft!.On == Ground.Skin, $"{Apart(shaft, covered.Shaft):F2} mm");
        Mesh[] ended = [Shaft(Skin, .02f, 12, to: .14f, tip: null), Shaft(Cloth, .022f, 12, 3, from: .135f, to: .17f, tip: .19f)];
        var twoPart = Legged(ended).Shaft;
        Check("parts: an end piece of its own mesh does", twoPart is { On: Ground.Cloth } && MathF.Abs(twoPart.Tip.Rest.Z - .29f) < .0005f && MathF.Abs(twoPart.Rings.Last(r => r.Middle.Rest.Z < .27f).Radius - Mean(.022f, 12)) < .0005f, $"{twoPart?.On} {twoPart?.Tip.Rest}");
        var dressed = Legged([.. ended, Shaft(Cloth, .028f, 12, 9, from: -.02f, to: .2f, tip: .21f)]).Shaft;
        Check("parts: also under other cloth", Apart(twoPart, dressed) < .01f, $"{Apart(twoPart, dressed):F2} mm");
        // A ring through the tip, beside the line and further out than the skin.
        var ringAt = HardAt(5) + new Vector3(0, -.012f, .03f);
        var ring = Pipe(Cloth, [.. Enumerable.Range(0, 13).Select(i => ringAt + new Vector3(0, MathF.Cos(i * MathF.Tau / 12), MathF.Sin(i * MathF.Tau / 12)) * .01f)], 6, _ => .002f, (_, _) => [(Hard[5], 255)]);
        Check("parts: a ring worn in the tip doesn't", Apart(shaft, Legged(Shaft(Skin, .02f), ring).Shaft) < .01f, $"{Apart(shaft, Legged(Shaft(Skin, .02f), ring).Shaft):F2} mm");
        Check("parts: trousers alone are no shaft, and it says so", Legged(briefs) is { Shaft: null, ShaftSoft: false } clad && clad.Missing.Contains("Shaft: no skin goes with its bones."), string.Join(" ", Legged(briefs).Missing));
        Check("parts: nor are bones without skin, body hair or a scrap", Legged(Loose(Skin, "j_kosi", default, Vector3.UnitX * .01f, Vector3.UnitY * .01f)).Shaft == null && Legged(Shaft("/mt_c0801b0001_h.mtrl", .02f)).Shaft == null &&
            Legged(Loose(Skin, Hard[2], HardAt(2), HardAt(3), HardAt(3) + new Vector3(0, .02f, 0))) is { Shaft: null } scrap && scrap.Missing.Contains("Shaft: the skin doesn't go round its bones."));

        // ---- Tail
        CharacterBody Tailed(Mesh mesh, SkeletonInput? skeleton = null, string file = TailModel) => Body(801, skeleton, (file, [mesh]));
        Vector3 OnTail(Vector3 p) => TailRoot + TailWay * Vector3.Dot(p - TailRoot, TailWay);
        var tail = Tailed(TailMesh(4, 4)).Parts().Tail;
        Check("parts: a tail of four rings of four corners", Off(tail, OnTail, _ => Mean(.03f, 4), .95f) < .1f && tail!.Rings.Length >= 15 && MathF.Abs(tail.Length - .64f) < .001f && MathF.Abs(tail.Run - .64f) < .001f && tail.Root == null && tail.On == Ground.Skin, $"{Off(tail, OnTail, _ => Mean(.03f, 4), .95f):F2} mm, {tail?.Rings.Length} rings");
        var stub = Tailed(TailMesh(12, 9, length: .4f)).Parts().Tail;
        Check("parts: one that ends before its last bone ends there", stub != null && MathF.Abs(stub.Length - .42f) < .001f && Vector3.Distance(stub.Tip.Rest, TailRoot + TailWay * .42f) < 1e-4f, $"{stub?.Length:F3}");
        // Down, across and up again: a cut through one side goes through the other as well.
        Vector3[] hook = [new(0, 1, -.1f), new(0, .85f, -.1f), new(0, .85f, -.22f), new(0, 1, -.22f), new(0, 1.15f, -.22f)];
        Vector3[] round = [.. Enumerable.Range(0, 15).Select(i => new Vector3(0, 1 - i * .01f, -.1f)), .. Enumerable.Range(1, 11).Select(i => new Vector3(0, .85f, -.1f - i * .01f)), .. Enumerable.Range(1, 30).Select(i => new Vector3(0, .85f + i * .01f, -.22f))];
        var bent = Tailed(Pipe(Fur, round, 12, _ => .02f, Nearest(round, Tail, i => hook[i])), Bones(tail: i => hook[i])).Parts().Tail;
        float bentOff = bent == null ? 999 : bent.Rings.Max(r => round.Min(p => Vector3.Distance(p, r.Middle.Rest))) * 1000;
        Check("parts: a bent tail is cut one side at a time", bentOff < 8 && bent!.Rings.Count(r => MathF.Abs(r.Radius - Mean(.02f, 12)) < .0005f) >= 8 && bent.Rings.All(r => r.Radius < .03f) && MathF.Abs(bent.Length - .57f) < .03f, $"{bentOff:F1} mm, {bent?.Length:F3}, {string.Join(" ", bent?.Rings.Select(r => $"{r.Radius * 1000:F1}") ?? [])}");
        Check("parts: a tail is a tail model's", Tailed(TailMesh(12, 9), file: Legs).Parts().Tail == null && Tailed(Loose(Fur, Tail[1], TailAt(1), TailAt(2), TailAt(2) + new Vector3(.02f, 0, 0))).Parts().Tail == null);
        var other = Bones() is var b0 ? b0 with { Bones = [.. b0.Bones.Select(b => b.Replace("n_sippo", "j_sippo"))] } : null!;
        Check("parts: a tail on the other names", Tailed(TailMesh(12, 9, bones: Row("j_sippo_", "abcde")), other).Parts().Tail is { Bones.Length: 5 });

        // ---- Ears
        BodyParts Eared(params (string, Mesh[])[] models) => Body(801, null, models).Parts();
        var ears = Eared((HairModel, [.. Both.Select(left => EarMesh(Hair, left, "j_mimi")), Sheet(Hair, 5, 5, (x, y) => new((x - .5f) * .2f, 1.5f + y * .2f, -.05f), -Vector3.UnitZ, _ => [("j_kao", 255)])]));
        var way = EarWay;
        float EarOff(BodyTube? ear, bool left) => Off(ear, p => EarAt(left) + way * new Vector3(left ? 1 : -1, 1, 1) * Vector3.Dot(p - EarAt(left), way * new Vector3(left ? 1 : -1, 1, 1)),
            p => Mean(.03f - Vector3.Distance(p, EarAt(left)) / .03f * .008f, 8), .85f);
        Check("parts: ears in the hair's model, on one bone", Both.All(left => EarOff(ears.Ear(left), left) < .3f && Vector3.Distance(ears.Ear(left)!.Tip.Rest, EarAt(left) + way * new Vector3(left ? 1 : -1, 1, 1) * .1f) < .0005f),
            $"{EarOff(ears.Ear(true), true):F2} {EarOff(ears.Ear(false), false):F2} mm");
        var long_ = Eared((EarModel, [.. Both.Select(left => EarMesh("/mt_c0801z0001_a.mtrl", left, "j_zerb_a", length: .2f))]), (FaceModel, [.. Both.Select(left => EarMesh(Brows, left, "j_mimi"))]));
        Check("parts: ears of their own, on the bones that carry them", Both.All(left => long_.Ear(left) is { Bones.Length: 2 } e && MathF.Abs(e.Length - .2f) < .001f), $"{long_.Ear(true)?.Length:F3}");
        Check("parts: brows and hats are no ears", Eared((FaceModel, [EarMesh(Brows, true, "j_mimi")]), (Legs, [EarMesh(Cloth, false, "j_mimi")])) is var hat && hat.Ear(true) == null && hat.Ear(false) == null && hat.Missing.Any(m => m.StartsWith("Left ear")));
        var cup = Eared((HairModel, [EarMesh(Hair, true, "j_mimi", .55f, 12)]));
        Check("parts: an ear open to one side is one, and the other missing alone", cup.Ear(true) is { Rings.Length: >= 5 } && cup.Ear(false) == null && !cup.Missing.Any(m => m.StartsWith("Left ear")), $"{cup.Ear(true)?.Rings.Length} rings");

        // ---- Openings
        var openBody = Body(801, null, (Legs, [.. Opening(), .. Opening(off: new(0, 0, -.05f), bone: "iv_koumon", side: "iv_koumon")]));
        var open = openBody.Parts();
        var rest = Array.ConvertAll(openBody.Bones, b => b.Reference);
        Check("parts: an opening is where its bone carries the skin most", open.Front is { } f && Vector3.Distance(f.Spot.Rest, Hole) < .0015f && f.Spot.RestFacing.Y < -.99f && open.Rear is { } back && Vector3.Distance(back.Spot.Rest, Hole - new Vector3(0, 0, .05f)) < .0015f, $"{open.Front?.Spot.Rest} {open.Rear?.Spot.Rest}");
        var front = open.Front!;
        Check("parts: with 24 spots on each side, the nearest first", front.Left.Length == 24 && front.Right.Length == 24 && front.Left.All(s => s.Rest.X > .009f) && front.Right.All(s => s.Rest.X < -.009f) &&
            front.Left.Zip(front.Left.Skip(1)).All(p => Vector3.Distance(p.First.Rest, front.Spot.Rest) <= Vector3.Distance(p.Second.Rest, front.Spot.Rest) + 1e-6f), $"{front.Left.Length} {front.Right.Length}");
        float half = front.HalfWidth(rest, Hole, Vector3.UnitY);
        Check("parts: its half width is how far its sides stand off", MathF.Abs(half - Wall(.01f)) < .0004f, $"{half * 1000:F2} of {Wall(.01f) * 1000:F2} mm");
        var spread = (Matrix4x4[])rest.Clone();
        spread[openBody.BoneNamed("iv_inshin_l")] *= Matrix4x4.CreateTranslation(.015f, 0, 0);
        spread[openBody.BoneNamed("iv_inshin_r")] *= Matrix4x4.CreateTranslation(-.021f, 0, 0);
        half = front.HalfWidth(spread, Hole, new(0, -3, 0));
        // The bones carry a third of the skin there.
        float wanted = (Wall(.01f + .015f * 84 / 255) + Wall(.01f + .021f * 84 / 255)) / 2;
        Check("parts: and follows them apart", MathF.Abs(half - wanted) < .0004f, $"{half * 1000:F2} of {wanted * 1000:F2} mm");
        Check("parts: far from its sides or without a way there is no width", float.IsNaN(front.HalfWidth(rest, Hole + new Vector3(0, .05f, 0), Vector3.UnitY)) && float.IsNaN(front.HalfWidth(rest, Hole + new Vector3(.1f, 0, 0), Vector3.UnitY)) && float.IsNaN(front.HalfWidth(rest, Hole, default)));
        var lone = Legged(Opening(has: left => left)).Front;
        Check("parts: one side alone gives no width, but the place", lone is { Left.Length: 24, Right.Length: 0 } && float.IsNaN(lone.HalfWidth(rest, Hole, Vector3.UnitY)));
        // The skin goes in there, that wide from front to back, its end that much further forward than its mouth, and the bone
        // holds the skin a centimetre behind it the most.
        static Mesh Pocket(float wide, float deep = .02f, float lean = 0) => Sheet(Skin, 41, 101, (x, z) => Hole + new Vector3((x - .5f) * .08f, 0, (z - .5f) * .1f) + (MathF.Abs(x - .5f) < .1f && MathF.Abs(z - .5f) * .1f < wide / 2 ? new(0, deep, lean) : Vector3.Zero), -Vector3.UnitY,
            p => Some("iv_omanko", Vector2.Distance(new(p.X, p.Z), new(Hole.X, Hole.Z - .01f)) < .013f ? .5f : 0));
        foreach (float across in new[] { .004f, .012f, .022f })
        {
            var folded = Body(801, null, (Legs, [Pocket(across)]));
            var mouth = folded.Parts().Front?.Spot;
            Check($"parts: an opening {across * 1000:F0} mm wide is where the skin goes in, not where its bone holds the most", mouth != null && Vector3.Distance(mouth.Rest, Hole) < .0015f && mouth.RestFacing.Y < -.99f, $"{mouth?.Rest} {mouth?.RestFacing}");
            var moved = Array.ConvertAll(folded.Bones, b => b.Reference);
            moved[folded.BoneNamed("iv_omanko")] *= Matrix4x4.CreateTranslation(0, 0, -.01f);
            // Halfway between the skin before it, which stays, and the skin behind it, which goes half as far as the bone.
            Check("parts: and goes with the skin on both its sides", mouth != null && Vector3.Distance(mouth.At(moved).At, mouth.Rest - new Vector3(0, 0, across < .01f ? .005f : .0025f)) < .0005f, $"{mouth?.At(moved).At - mouth?.Rest}");
        }
        foreach (float lean in new[] { 0, .006f, -.006f })
        {
            var canal = Legged(Pocket(.012f, lean: lean)).Front;
            var into = canal?.Inner is { } inner ? inner.Rest - canal.Spot.Rest : default;
            Check($"parts: and its canal runs in from there, {lean * 1000:F0} mm forward", MathF.Abs(into.Y - .015f) < .001f && Vector3.Distance(into / into.Y * .02f, new(0, .02f, lean)) < .001f && Vector3.Dot(canal!.Inner!.RestFacing, Vector3.Normalize(into)) < -.999f, $"{into}");
        }
        Check("parts: one that isn't deep doesn't say which way it runs", Legged(Pocket(.012f, .007f)).Front is { Spot.Inside: true, Inner: null });
        {
            // The way in is asked for all the same: a plug has to point somewhere.
            var shallowBody = Body(801, null, (Legs, [Pocket(.012f, .007f)]));
            var shallow = shallowBody.Parts().Front;
            var still = Array.ConvertAll(shallowBody.Bones, b => b.Reference);
            var tip = Matrix4x4.CreateRotationX(.3f);
            var tipped = Array.ConvertAll(still, b => b * tip);
            Check("parts: but it goes in against the way the skin round it faces", shallow != null && shallow.Into(still).Y > .999f, $"{shallow?.Into(still)}");
            Check("parts: and that turns with the skin", shallow != null && Vector3.Distance(shallow.Into(tipped), Vector3.TransformNormal(shallow.Into(still), tip)) < .0001f && shallow.Into(tipped).Z > .25f, $"{shallow?.Into(tipped)}");
            var deepBody = Body(801, null, (Legs, [Pocket(.012f, lean: .006f)]));
            var deep = deepBody.Parts().Front;
            var deepStill = Array.ConvertAll(deepBody.Bones, b => b.Reference);
            Check("parts: a deep one goes in along its canal", deep is { Inner: { } far } && Vector3.Distance(deep.Into(deepStill), Vector3.Normalize(far.Rest - deep.Spot.Rest)) < .0001f && deep.Into(deepStill).Z > .2f, $"{deep?.Into(deepStill)}");   // (lean .006 over .015 deep)
        }
        // As deep as the disc is told apart from, but as round as a body is.
        var dip = Legged(Sheet(Skin, 41, 101, (x, z) => Hole + new Vector3((x - .5f) * .08f, .003f * (1 + MathF.Cos(Math.Clamp((z - .5f) * 2, -1, 1) * MathF.PI)), (z - .5f) * .1f), -Vector3.UnitY,
            p => Some("iv_omanko", Vector2.Distance(new(p.X, p.Z), new(Hole.X, Hole.Z - .01f)) < .013f ? .5f : 0))).Front;
        Check("parts: a gentle dip isn't one: there it is where its bone holds the most", dip != null && !dip.Spot.Inside && MathF.Abs(dip.Spot.Rest.Z - Hole.Z + .01f) < .002f, $"{dip?.Spot.Rest}");
        var wide = Legged(Opening(apart: .03f));
        Check("parts: a wide patch is no opening, and it says so", wide.Front == null && wide.Missing.Any(m => m.Contains("wide patch")) && Legged(Opening(apart: .017f)).Front != null);
        // The cloth and the hair lie to one side, and hold more.
        var over = Opening(Cloth, .9f, .9f, new(.02f, -.005f, .01f)).Concat(Opening("/mt_c0801b0001_h.mtrl", .9f, .9f, new(-.02f, -.004f, .01f))).ToArray();
        var under = Legged([.. Opening(), .. over]).Front;
        Check("parts: only skin makes an opening", under != null && Vector3.Distance(under.Spot.Rest, front.Spot.Rest) < 1e-5f && MathF.Abs(under.HalfWidth(rest, Hole, Vector3.UnitY) - front.HalfWidth(rest, Hole, Vector3.UnitY)) < 1e-5f && Legged(over).Front == null);
        Check("parts: no weight, no opening, and it says so", Legged(Shaft(Skin, .02f)) is { Front: null, Rear: null } closed && closed.Missing.Contains("Front opening: no skin goes with its bone.") && closed.Missing.Contains("Rear opening: no skin goes with its bone."));

        // ---- Lips
        BodyParts Faced(params Mesh[] meshes) => Body(801, null, (FaceModel, meshes)).Parts();
        // Whole for a centimetre and none after two, so half of it ends at 15 mm.
        static float LipsOff(BodyLips? lips, float open = 0) => lips == null ? 999 : new[] { Vector3.Distance(lips.Upper.Rest, Mouth + new Vector3(0, open / 2 + .0075f, 0)), Vector3.Distance(lips.Lower.Rest, Mouth - new Vector3(0, open / 2 + .0075f, 0)),
            Vector3.Distance(lips.Middle.Rest, Mouth) }.Max() * 1000;
        static float CornersOff(BodyLips? lips) => lips == null ? 999 : MathF.Max(Vector3.Distance(lips.LeftCorner.Rest, Mouth + new Vector3(.0215f, 0, 0)), Vector3.Distance(lips.RightCorner.Rest, Mouth - new Vector3(.0215f, 0, 0))) * 1000;
        var lips = Faced(Lips()).Lips;
        Check("parts: lips, corners and the middle between them", LipsOff(lips) < .8f && CornersOff(lips) < 2 && new[] { lips!.Upper, lips.Lower, lips.LeftCorner, lips.RightCorner, lips.Middle }.All(s => s.RestFacing.Z > .99f), $"{LipsOff(lips):F2} {CornersOff(lips):F2} mm: {lips?.Upper.Rest} {lips?.Lower.Rest} {lips?.LeftCorner.Rest}");
        var parted = Faced(Lips(.006f)).Lips;
        Check("parts: parted lips, with the inside of the mouth and teeth between them", LipsOff(parted, .006f) < .8f && CornersOff(parted) < 3, $"{LipsOff(parted, .006f):F2} {CornersOff(parted):F2} mm");
        var bearded = Faced(Lips(beard: true)).Lips;
        Check("parts: a beard changes nothing", LipsOff(bearded) < .8f && CornersOff(bearded) < 2, $"{LipsOff(bearded):F2} mm");
        Check("parts: one lip is none, and it says so", Faced(Lips(has: upper => upper)) is { Lips: null } single && single.Missing.Any(m => m.StartsWith("Lips")) && Body(801, null, (Legs, Lips())).Parts().Lips == null);

        var gaping = Array.ConvertAll(Body(801, null, (FaceModel, Lips())).Bones, b => b.Name.StartsWith("j_f_") ? b.Reference * Matrix4x4.CreateTranslation(0, -.02f, 0) : b.Reference * Matrix4x4.CreateTranslation(.1f, 0, 0));
        Check("parts: the back of the mouth is the tongue's root, faces the lips and goes with the head alone", lips!.Back is { } inmost && Vector3.Distance(inmost.Rest, Tongue) < 1e-5f && Vector3.Dot(inmost.RestFacing, Vector3.Normalize(lips.Middle.Rest - Tongue)) > .999f && Vector3.Distance(inmost.At(gaping).At, Tongue + new Vector3(.1f, 0, 0)) < 1e-5f);
        Check("parts: no tongue, no back, but lips", Body(801, Bones(b => b != "j_f_bero_01"), (FaceModel, Lips())).Parts().Lips is { Back: null } mute && LipsOff(mute) < .8f);

        // ---- Tongue
        var licked = Faced([.. Lips(), Lick()]);
        Check("parts: a tongue runs from its first bone to its tip", Off(licked.Tongue, p => TongueAt(0) with { Z = p.Z }, _ => Mean(.008f, 12), .88f) < .1f && Vector3.Distance(licked.Tongue!.Tip.Rest, TongueAt(3.2f)) < 1e-4f && MathF.Abs(licked.Tongue.Length - .048f) < .0005f &&
            licked.Tongue.Tip.RestFacing.Z > .9f && Vector3.Distance(licked.Lips!.Middle.Rest, lips!.Middle.Rest) < 1e-5f, $"{Off(licked.Tongue, p => TongueAt(0) with { Z = p.Z }, _ => Mean(.008f, 12), .88f):F2} mm, {licked.Tongue?.Length:F4}");
        Check("parts: one of a mouth's material as well", Apart(licked.Tongue, Faced(Lick(material: "/mt_c0801f0001_tongue_a.mtrl")).Tongue) < .01f);
        Check("parts: a mouth's bottom on its bones is no tongue, and it says so", Faced(Lick(.03f)) is { Tongue: null } broad && broad.Missing.Contains("Tongue: its bones carry something wider than long.") &&
            Faced(Lips()) is { Tongue: null } dumb && dumb.Missing.Contains("Tongue: no skin goes with its bones.") && Legged(Lick()).Tongue == null);

        // ---- Testicles
        float BallsOff(BodyParts p) => Both.Max(left => p.Testicle(left) is { } b ? MathF.Max(Vector3.Distance(b.Middle.Rest, BallAt(left)), MathF.Abs(b.Radius - BallRadius)) * 1000 : 999);
        var hung = Legged([Shaft(Skin, .02f), .. Balls()]);
        Check("parts: testicles are the balls they are made of", BallsOff(hung) < 1 && Both.All(left => hung.Testicle(left) is { On: Ground.Skin } b && b.Front.Rest.Y < BallAt(left).Y) && Apart(shaft, hung.Shaft) < .01f, $"{BallsOff(hung):F2} mm");
        Check("parts: a flat patch on their bones isn't one, and it says so", Legged(Balls(reach: .5f, radius: .06f)) is var smooth && Both.All(left => smooth.Testicle(left) == null) && smooth.Missing.Contains("Left testicle: the skin on its bones isn't round."), string.Join(" ", Legged(Balls(reach: .5f, radius: .06f)).Missing));
        Check("parts: nor are trousers or body hair", new[] { Cloth, "/mt_c0801b0001_h.mtrl" }.All(m => Legged(Balls(m)) is var worn && Both.All(left => worn.Testicle(left) == null) && worn.Missing.Contains("Right testicle: no skin goes with its bones.")));
        Check("parts: one alone is one", Legged(Balls()[0]) is var single1 && single1.Testicle(true) != null && single1.Testicle(false) == null);

        // ---- Clit
        BodyParts Budded(params Mesh[] more) => Legged([.. Opening(), .. more]);
        Check("parts: the clit is where its bone carries the skin most", Budded(Small()).Clit is { } bud && Vector3.Distance(bud.Rest, Bud) < .001f && bud.RestFacing.Y < -.99f, $"{Budded(Small()).Clit?.Rest}");
        Check("parts: only beside an opening", Legged(Small()) is { Clit: null } shut && shut.Missing.Contains("Clit: no opening was measured beside it."));
        foreach (var (what, mesh) in new[] { ("far from it", Small(off: new(0, 0, .04f))), ("behind it", Small(off: new(0, 0, -.06f))), ("on a wide patch", Small(round: .03f, flat: 1)) })
            Check($"parts: {what} it isn't one, and it says so", Budded(mesh) is { Clit: null, Front: not null } not && not.Missing.Contains("Clit: the skin on its bone isn't a small place in front of the opening."));
        Check("parts: nor is a coat on its bone", Budded(Small(Cloth)) is { Clit: null } coat && coat.Missing.Contains("Clit: no skin goes with its bone."));

        // ---- Never on these
        Check("parts: a grown body has them all", Whole(801) is { Front: not null, Rear: not null, Clit: not null, Shaft: not null, Tail: not null, Lips: not null, Tongue: not null, Missing.Length: 0 } all && Both.All(left => all.Ear(left) != null && all.Testicle(left) != null), string.Join(" ", Whole(801).Missing));
        foreach (ushort race in new ushort[] { 1101, 1201, 1104, 104, 1804 })
            Check($"parts: nothing on c{race:0000}, and it says so", Whole(race) is { Front: null, Rear: null, Clit: null, Shaft: null, ShaftSoft: false, Tail: null, Lips: null, Tongue: null, Missing.Length: 1 } small && Both.All(left => small.Ear(left) == null && small.Testicle(left) == null) && small.Missing[0].Contains("Lalafell"));

        // ---- Live
        var (input, files) = Everything();
        var full = new BodyReader(files.GetValueOrDefault).Read(input);
        var parts = full.Parts();
        var model = Array.ConvertAll(full.Bones, b => b.Reference);
        var turn = Matrix4x4.CreateFromYawPitchRoll(.5f, .2f, .1f) * Matrix4x4.CreateTranslation(1, 2, 3);
        var turned = Array.ConvertAll(model, m => m * turn);
        var third = parts.Shaft!.Rings.First(r => r.Middle.Rest.Z > .15f);
        var (at, radius) = third.At(turned);
        Check("parts: a ring goes with the body", Vector3.Distance(at, Vector3.Transform(third.Middle.Rest, turn)) < 1e-4f && MathF.Abs(radius - third.Radius) < 1e-4f && MathF.Abs(parts.Front!.HalfWidth(turned, Vector3.Transform(Hole, turn), Vector3.TransformNormal(Vector3.UnitY, turn)) - parts.Front.HalfWidth(model, Hole, Vector3.UnitY)) < 1e-5f);
        foreach (string bone in Hard) turned[full.BoneNamed(bone)] = Matrix4x4.CreateScale(1.5f) * turned[full.BoneNamed(bone)];
        Check("parts: and grows with its bones", MathF.Abs(third.At(turned).Radius - third.Radius * 1.5f) < 1e-4f && ReferenceEquals(full.Parts(), parts) && third.Middle.Rebind(full) == null && parts.Shaft.Tip.Rebind(full) == null && parts.Tail!.Tip.Rebind(full) != null);
        Follow(parts, model);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 10; i++) Follow(parts, model);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("parts: following it makes no garbage", bytes == 0, $"{bytes} B");

        // ---- Damaged bodies
        static bool Nothing(BodyParts p) => p is { Front: null, Rear: null, Clit: null, Shaft: null, Tail: null, Lips: null, Tongue: null } && Both.All(left => p.Ear(left) == null && p.Testicle(left) == null) && p.Missing.Length == 11;
        Check("parts: an empty body has nothing, and says so", Nothing(Body(801, null).Parts()) && Nothing(Whole(801, new(["n_root"], [-1], [Still]))), string.Join(" ", Body(801, null).Parts().Missing));
        foreach (var (name, root) in new[] { ("not a number", Still with { At = new(float.NaN) }), ("no size", Still with { Scale = default }), ("a turn of nothing", Still with { Turn = default }), ("far away", Still with { At = new(1e20f, 0, 0) }) })
            Check($"parts: bones with {name} give nothing", Nothing(Whole(801, Bones(root: root))), string.Join(" ", Whole(801, Bones(root: root)).Missing));
        var mirrored = Whole(801, Bones(root: Still with { Scale = new(-1, 1, 1) }));
        Check("parts: mirrored bones don't throw", mirrored.Shaft == null || float.IsFinite(mirrored.Shaft.Length + mirrored.Shaft.Radius));
        var blank = Body(801, null, (Legs, [.. new[] { Shaft(Skin, .02f) }.Concat(Opening()).Select(m => m with { Normals = new Vector3[m.Normals.Length] })]), (FaceModel, [.. Lips().Select(m => m with { Normals = new Vector3[m.Normals.Length] })])).Parts();
        Check("parts: a model without normals has the same shaft", Apart(shaft, blank.Shaft) < .01f, $"{Apart(shaft, blank.Shaft):F2} mm");
    }

    /// <summary>Every spot and ring, and both widths, once.</summary>
    public static void Follow(BodyParts parts, Matrix4x4[] model)
    {
        static void Tube(BodyTube? tube, Matrix4x4[] model)
        {
            if (tube == null) return;
            foreach (var ring in tube.Rings) ring.At(model);
            tube.Root?.At(model);
            tube.Tip.At(model);
        }
        static void Opening(BodyOpening? hole, Matrix4x4[] model)
        {
            if (hole == null) return;
            var (at, facing) = hole.Spot.At(model);
            hole.HalfWidth(model, at, -facing);
        }
        Opening(parts.Front, model);
        Opening(parts.Rear, model);
        Tube(parts.Shaft, model);
        Tube(parts.Tail, model);
        Tube(parts.Ear(true), model);
        Tube(parts.Ear(false), model);
        Tube(parts.Tongue, model);
        parts.Clit?.At(model);
        for (int side = 0; side < 2; side++)
        {
            parts.Testicle(side == 0)?.At(model);
            parts.Testicle(side == 0)?.Front.At(model);
        }
        if (parts.Lips is not { } lips) return;
        lips.Upper.At(model);
        lips.Lower.At(model);
        lips.LeftCorner.At(model);
        lips.RightCorner.At(model);
        lips.Middle.At(model);
        lips.Back?.At(model);
    }
}
