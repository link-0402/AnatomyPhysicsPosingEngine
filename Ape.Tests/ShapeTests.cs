using Ape;
using System.Numerics;
using static MadeFiles;

// Measuring bodies of known build. ShapeCases runs it on real ones.
static class ShapeTests
{
    const string Skin = "/mt_c0801b0001_a.mtrl", Cloth = "/mt_c0801e0001_top_a.mtrl";
    static readonly BoneTransform Still = new(default, Quaternion.Identity, Vector3.One);

    // Bones by their place in the body, metres.
    static readonly (string Name, string Parent, Vector3 At)[] Trunk = [
        ("n_root", "", default), ("j_kosi", "n_root", new(0, 1, 0)), ("j_sebo_a", "j_kosi", new(0, 1, 0)), ("j_sebo_b", "j_sebo_a", new(0, 1.12f, -.01f)),
        ("j_sebo_c", "j_sebo_b", new(0, 1.25f, -.01f)), ("j_kubi", "j_sebo_c", new(0, 1.37f, 0)), ("j_kao", "j_kubi", new(0, 1.47f, 0))];
    static readonly (string Name, string Parent, Vector3 At)[] Pairs = [
        ("j_sako", "j_sebo_c", new(.03f, 1.28f, 0)), ("j_ude_a", "j_sako", new(.16f, 1.3f, 0)), ("j_ude_b", "j_ude_a", new(.34f, 1.12f, -.02f)), ("j_te", "j_ude_b", new(.5f, .96f, 0)),
        ("j_asi_a", "j_kosi", new(.085f, .9f, 0)), ("j_asi_b", "j_asi_a", new(.085f, .55f, 0)), ("j_asi_c", "j_asi_b", new(.085f, .49f, 0)), ("j_asi_d", "j_asi_c", new(.085f, .09f, 0)),
        ("j_mune", "j_sebo_b", new(.035f, 1.2f, -.01f)), ("nf_nipple", "j_mune", new(.06f, 1.2f, .14f)), ("iv_shiri", "j_kosi", new(.07f, .92f, -.03f)), ("j_sk_b_a", "j_kosi", new(.05f, 1, -.1f))];

    static SkeletonInput Bones(Func<string, bool>? has = null, BoneTransform? root = null)
    {
        var all = Trunk.Concat(Pairs.SelectMany(b => new[] { ("_l", 1f), ("_r", -1f) }.Select(s => (Name: b.Name + s.Item1,
            Parent: Trunk.Any(t => t.Name == b.Parent) ? b.Parent : b.Parent + s.Item1, At: b.At with { X = b.At.X * s.Item2 })))).ToArray();
        var kept = all.Where(b => has?.Invoke(b.Name) ?? true).ToArray();
        int Parent(string name) => Array.FindIndex(kept, b => b.Name == name);
        return new([.. kept.Select(b => b.Name)], [.. kept.Select(b => Parent(b.Parent))],
            [.. kept.Select((b, i) => i == 0 && root is { } r ? r : Still with { At = b.At - (Parent(b.Parent) is var p and >= 0 ? kept[p].At : default) })]);
    }

    static Vector3 Place(string bone, bool left) => Pairs.First(b => b.Name == bone).At * new Vector3(left ? 1 : -1, 1, 1);

    /// <summary>An open sleeve round a line: half its width and depth by where along the line, and the bone each place goes with.</summary>
    static Mesh Tube(string material, Vector3 a, Vector3 b, int around, int rings, Func<float, Vector2> half, Func<float, (string, byte)[]> on, bool inside = false)
    {
        var axis = Vector3.Normalize(b - a);
        var front = Vector3.Normalize(Vector3.UnitZ - axis * axis.Z);
        var side = Vector3.Cross(front, axis);
        var (positions, normals, weights, triangles) = (new List<Vector3>(), new List<Vector3>(), new List<(string, byte)[]>(), new List<int>());
        for (int r = 0; r <= rings; r++)
            for (int i = 0; i < around; i++)
            {
                float t = r / (float)rings;
                var (sin, cos) = MathF.SinCos(MathF.Tau * i / around);
                var size = half(t);
                positions.Add(Vector3.Lerp(a, b, t) + side * cos * size.X + front * sin * size.Y);
                normals.Add(Vector3.Normalize(side * cos * size.Y + front * sin * size.X) * (inside ? -1 : 1));
                weights.Add(on(t));
                if (r == rings) continue;
                int here = r * around + i, next = r * around + (i + 1) % around;
                triangles.AddRange(inside ? [here, here + around, next, next, here + around, next + around] : [here, next, here + around, next, next + around, here + around]);
            }
        return new(material, [.. positions], [.. normals], [.. weights], [new([.. triangles])]);
    }

    /// <summary>The part of a ball within reach (radians) of the way out, all of it one bone's.</summary>
    public static Mesh Cap(string material, Vector3 at, float radius, Vector3 way, float reach, int around, string bone)
    {
        var side = Vector3.Normalize(Vector3.Cross(way, Vector3.UnitY));
        var up = Vector3.Cross(side, way);
        int rings = around / 3;
        var (positions, normals, triangles) = (new List<Vector3>(), new List<Vector3> { way }, new List<int>());
        for (int r = 1; r <= rings; r++)
            for (int i = 0; i < around; i++)
            {
                var (sin, cos) = MathF.SinCos(reach * r / rings);
                var (s, c) = MathF.SinCos(MathF.Tau * i / around);
                normals.Add(way * cos + (side * c + up * s) * sin);
                int At(int ring, int k) => ring == 0 ? 0 : 1 + (ring - 1) * around + k % around;
                triangles.AddRange([At(r - 1, i), At(r, i), At(r, i + 1)]);
                if (r > 1) triangles.AddRange([At(r - 1, i), At(r, i + 1), At(r - 1, i + 1)]);
            }
        return new(material, [.. normals.Select(n => at + n * radius)], [.. normals], [.. normals.Select(_ => new[] { (bone, (byte)255) })], [new([.. triangles])]);
    }

    static Mesh Loose(string material, string bone, params Vector3[] corners) =>
        new(material, corners, [.. corners.Select(_ => Vector3.UnitZ)], [.. corners.Select(_ => new[] { (bone, (byte)255) })], [new([0, 1, 2])]);

    // Half the torso's width and depth by height: widest at .9 (32 cm), narrowest at 1.1 (20 cm).
    static readonly (float Y, float Width, float Depth)[] Build = [(.8f, .13f, .1f), (.9f, .16f, .11f), (1.1f, .1f, .08f), (1.25f, .13f, .1f), (1.34f, .05f, .05f)];
    static Vector2 Torso(float y)
    {
        int i = 1;
        while (i < Build.Length - 1 && Build[i].Y < y) i++;
        var (a, b) = (Build[i - 1], Build[i]);
        return Vector2.Lerp(new(a.Width, a.Depth), new(b.Width, b.Depth), Math.Clamp((y - a.Y) / (b.Y - a.Y), 0, 1));
    }

    static Mesh Around(string material, int around, float from = .8f, float to = 1.34f, float more = 0, bool inside = false, string? bone = null) =>
        Tube(material, new(0, from, 0), new(0, to, 0), around, (int)MathF.Round((to - from) / .02f), t => Torso(float.Lerp(from, to, t)) + new Vector2(more),
            t => [(bone ?? (float.Lerp(from, to, t) is var y && y < 1 ? "j_kosi" : y < 1.12f ? "j_sebo_a" : y < 1.25f ? "j_sebo_b" : "j_sebo_c"), 255)], inside);

    static readonly (BodyArea Area, string From, string To, float A, float B)[] Limbs = [
        (BodyArea.UpperArm, "j_ude_a", "j_ude_b", .045f, .035f), (BodyArea.Forearm, "j_ude_b", "j_te", .035f, .025f),
        (BodyArea.Thigh, "j_asi_a", "j_asi_b", .08f, .055f), (BodyArea.Shin, "j_asi_c", "j_asi_d", .055f, .035f)];

    // The limb's skin runs a little past both joints.
    static Mesh Limb(string material, int limb, bool left, int around, int rings, float more = 0, bool inside = false)
    {
        var (_, from, to, a, b) = Limbs[limb];
        return Tube(material, Place(from, left), Place(to, left), around, rings, t => new(float.Lerp(a, b, t) + more), _ => [(from + (left ? "_l" : "_r"), 255)], inside);
    }

    const float Bust = .06f, Cheek = .08f;
    static readonly Vector3 BustWay = Vector3.Normalize(new(.02f, -.01f, .1f)), CheekWay = Vector3.Normalize(new(.01f, 0, -.07f));
    static Vector3 BustAt(bool left) => Place("j_mune", true) + BustWay * .1f is var p && !left ? p with { X = -p.X } : p;
    static Vector3 CheekAt(bool left) => Place("iv_shiri", true) + CheekWay * .07f is var p && !left ? p with { X = -p.X } : p;
    static Mesh Breast(string material, bool left, int around, float radius = Bust) =>
        Cap(material, BustAt(left), radius, BustWay * new Vector3(left ? 1 : -1, 1, 1), 1.6f, around, left ? "j_mune_l" : "j_mune_r");
    static Mesh Butt(string material, bool left, int around, bool ownBone = true) =>
        Cap(material, CheekAt(left), Cheek, CheekWay * new Vector3(left ? 1 : -1, 1, 1), 1.4f, around, ownBone ? left ? "iv_shiri_l" : "iv_shiri_r" : "j_kosi");

    /// <summary>A neck 11 cm wide and 10 deep.</summary>
    static Mesh Neck(string material, int around, float from = 1.33f, float to = 1.45f, float more = 0) =>
        Tube(material, new(0, from, 0), new(0, to, 0), around, 1, _ => new(.055f + more, .05f + more), _ => [("j_kubi", 255)]);

    /// <summary>The same with bumps on it where these lie, so many metres high and about as wide as a nipple.</summary>
    static Mesh Bumpy(Mesh mesh, float high, params Vector3[] at) => mesh with
    {
        Positions = [.. mesh.Positions.Select((p, i) => p + mesh.Normals[i] * (high * at.Sum(b => MathF.Exp(-Vector3.DistanceSquared(p, b) / (.006f * .006f)))))],
    };

    static IEnumerable<Mesh> Naked(int around = 8, int rings = 1, bool torso = true) => [
        Neck(Skin, around),
        .. new[] { true, false }.SelectMany(left => Enumerable.Range(0, 4).Select(l => Limb(Skin, l, left, around, rings))
            .Concat([Breast(Skin, left, around * 3), Butt(Skin, left, around * 3), Cap(Skin, Place("j_ude_a", left), .045f, Vector3.Normalize(new(left ? .1f : -.1f, 1, 0)), 1.4f, 24, left ? "j_ude_a_l" : "j_ude_a_r")])),
        .. torso ? [Around(Skin, around)] : Array.Empty<Mesh>()];

    static CharacterBody Body(IEnumerable<Mesh> meshes, ushort race = 801, SkeletonInput? skeleton = null) =>
        Files(meshes, race, skeleton) is var (input, files) ? new BodyReader(files.GetValueOrDefault).Read(input) : null!;

    static (CharacterInput Input, Dictionary<string, byte[]> Files) Files(IEnumerable<Mesh> meshes, ushort race = 801, SkeletonInput? skeleton = null)
    {
        // A model file has room for as many vertices as fit 16 bits.
        var files = meshes.Chunk(8).Select((m, i) => (Path: $"c{race:0000}e{i:0000}_top.mdl", Bytes: Model([], m))).ToDictionary(f => f.Path, f => f.Bytes);
        return (new(race, [skeleton ?? Bones()], [.. files.Keys.Select(f => new ModelInput(f, f))]), files);
    }

    /// <summary>Somebody with nothing on, as files.</summary>
    public static (CharacterInput Input, Dictionary<string, byte[]> Files) Bare() => Files(Naked());

    /// <summary>The furthest any limb is off its true size, in mm: widths, depths and middles.</summary>
    static float LimbsOff(BodyShape shape, float more = 0)
    {
        if (shape.Limbs.Length != 8) return 999;
        float worst = 0;
        foreach (var limb in shape.Limbs)
        {
            var (_, from, to, ra, rb) = Limbs.First(l => l.Area == limb.Area);
            var (a, b) = (Place(from, limb.Side == BodySide.Left), Place(to, limb.Side == BodySide.Left));
            // The butt's ball reaches into the thigh's first cut.
            foreach (var cut in limb.Cuts.Skip(limb.Area == BodyArea.Thigh ? 1 : 0))
            {
                float t = Vector3.Dot(cut.Middle - a, b - a) / (b - a).LengthSquared(), size = (float.Lerp(ra, rb, t) + more) * 2;
                foreach (float off in new[] { cut.Width - size, cut.Depth - size, Vector3.Distance(cut.Middle, Vector3.Lerp(a, b, t)) }) worst = MathF.Max(worst, MathF.Abs(off) * 1000);
            }
        }
        return worst;
    }

    static float BallOff(BodyBall? ball, Vector3 at, float radius) =>
        ball == null ? 999 : MathF.Max(Vector3.Distance(ball.Middle.Rest, at), MathF.Abs(ball.Radius - radius)) * 1000;
    static float BreastsOff(BodyShape shape) => MathF.Max(BallOff(shape.Breast(true), BustAt(true), Bust), BallOff(shape.Breast(false), BustAt(false), Bust));
    static float ButtOff(BodyShape shape) => MathF.Max(BallOff(shape.Butt(true), CheekAt(true), Cheek), BallOff(shape.Butt(false), CheekAt(false), Cheek));

    static IEnumerable<BodyCut> Cuts(BodyShape shape) => shape.Limbs.SelectMany(l => l.Cuts).Concat(shape.Torso).Concat(new[] { shape.Waist, shape.Hips, shape.Neck }.OfType<BodyCut>());

    /// <summary>What a shape lacks but for nipples: most bodies here have none.</summary>
    static string[] Lacks(BodyShape shape) => [.. shape.Missing.Where(m => !m.Contains("nipple"))];

    // How far apart two measurements of the same body are, in mm.
    static float Apart(BodyShape a, BodyShape b)
    {
        float worst = 0;
        void Pair(Vector3? p, Vector3? q) => worst = MathF.Max(worst, p is { } x && q is { } y ? Vector3.Distance(x, y) * 1000 : p == null && q == null ? 0 : 999);
        var (one, two) = (Cuts(a).ToArray(), Cuts(b).ToArray());
        if (one.Length != two.Length) return 999;
        foreach (var (p, q) in one.Zip(two))
            foreach (var (s, t) in new[] { (p.Front, q.Front), (p.Back, q.Back), (p.Left, q.Left), (p.Right, q.Right) }) Pair(s.Rest, t.Rest);
        foreach (bool left in new[] { true, false })
        {
            Pair(a.Shoulder(left)?.Rest, b.Shoulder(left)?.Rest);
            foreach (var get in new Func<BodyShape, BodyBall?>[] { s => s.Breast(left), s => s.Butt(left) })
            {
                Pair(get(a)?.Middle.Rest, get(b)?.Middle.Rest);
                Pair(get(a)?.Front.Rest, get(b)?.Front.Rest);
                worst = MathF.Max(worst, MathF.Abs((get(a)?.Radius ?? 0) - (get(b)?.Radius ?? 0)) * 1000);
            }
        }
        return worst;
    }

    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check(name, ok, detail);
        bool[] sides = [true, false];

        var body = Body(Naked());
        var bare = body.Shape();
        var dense = Body(Naked(48, 12)).Shape();
        Check("shape: limbs of eight corners measure true", LimbsOff(bare) < .5f && bare.Limbs.All(l => l.Cuts.Length >= 3 && l.Cuts.All(c => c.On == Ground.Skin)), $"{LimbsOff(bare):F2} mm");
        Check("shape: and dense ones", LimbsOff(dense) < .5f, $"{LimbsOff(dense):F2} mm");
        Check("shape: limbs from the body outwards, left before right", bare.Limbs.Select(l => (l.Area, l.Side)).SequenceEqual(Limbs.SelectMany(l => new[] { (l.Area, BodySide.Left), (l.Area, BodySide.Right) })) &&
            bare.Limbs.All(l => l.Cuts.Zip(l.Cuts.Skip(1)).All(p => p.First.Middle.Y > p.Second.Middle.Y)));
        // The scan steps one centimetre, so the narrowest place is missed by half of that at most.
        Check("shape: the waist is the narrowest and the hips the widest", bare.Waist is { } waist && bare.Hips is { } hips && MathF.Abs(waist.Width - .2f) < .004f && MathF.Abs(waist.Depth - .16f) < .003f &&
            MathF.Abs(waist.Middle.Y - 1.1f) < .012f && MathF.Abs(hips.Width - .32f) < .004f && MathF.Abs(hips.Middle.Y - .9f) < .012f, $"{bare.Waist?.Width:F3} at {bare.Waist?.Middle.Y:F3}, {bare.Hips?.Width:F3} at {bare.Hips?.Middle.Y:F3}");
        Check("shape: the torso goes up to the collarbones", bare.Torso.Length >= 8 && bare.Torso[0].Middle.Y < .9f && bare.Torso[^1].Middle.Y is > 1.2f and < 1.28f &&
            bare.Torso.Zip(bare.Torso.Skip(1)).All(p => p.First.Middle.Y < p.Second.Middle.Y));
        Check("shape: left is the character's own, and all spots face out", Cuts(bare).All(c => new[] { c.Front, c.Back, c.Left, c.Right }.All(s => Vector3.Dot(s.RestFacing, s.Rest - c.Middle) > 0) &&
            c.Left.Rest.X > c.Right.Rest.X && c.Front.Rest.Z > c.Back.Rest.Z));
        Check("shape: breasts and butt are the balls they are made of", BreastsOff(bare) < 2 && ButtOff(bare) < 3.5f && BreastsOff(dense) < 1 && ButtOff(dense) < 2,
            $"{BreastsOff(bare):F2} {ButtOff(bare):F2}, dense {BreastsOff(dense):F2} {ButtOff(dense):F2} mm");
        Check("shape: a breast's front is its furthest skin", sides.All(left => Vector3.Distance(dense.Breast(left)!.Front.Rest, BustAt(left) + BustWay * new Vector3(left ? 1 : -1, 1, 1) * Bust) < .004f));
        Check("shape: the shoulder's top is over its joint", sides.All(left => bare.Shoulder(left) is { } top && top.Rest.Y > 1.3f && MathF.Abs(top.Rest.X - Place("j_ude_a", left).X) < .01f && top.RestFacing.Y > .3f),
            $"{bare.Shoulder(true)?.Rest}");
        Check("shape: nothing missing, and measured once", Lacks(bare).Length == 0 && ReferenceEquals(body.Shape(), bare), string.Join(" ", bare.Missing));

        // ---- Neck
        Check("shape: the neck is cut a fifth of the way up to the head", bare.Neck is { On: Ground.Skin } neck && MathF.Abs(neck.Width - .11f) < .0005f && MathF.Abs(neck.Depth - .1f) < .0005f && MathF.Abs(neck.Middle.Y - 1.39f) < .0005f &&
            neck.Left.Rest.X > .05f && neck.Front.Rest.Z > .045f && dense.Neck != null, $"{bare.Neck?.Width:F4} {bare.Neck?.Depth:F4} at {bare.Neck?.Middle}");
        BodyShape Collared(float skin, float cloth) => Body([.. Naked().Skip(1), Neck(Skin, 8, skin), Neck(Cloth, 8, to: cloth, more: .02f)]).Shape();
        Check("shape: over a collar it is cut where the skin begins", Collared(1.394f, 1.396f).Neck is { On: Ground.Skin } above && MathF.Abs(above.Middle.Y - 1.395f) < .0005f && MathF.Abs(above.Width - .11f) < .0005f, $"{Collared(1.394f, 1.396f).Neck?.Middle}");
        Check("shape: under a high one there is none, and it says so", Collared(1.41f, 1.42f) is { Neck: null } high && Lacks(high).SequenceEqual(["Neck: no skin goes all the way round it."]), string.Join(" ", Collared(1.41f, 1.42f).Missing));
        Check("shape: a collar over a whole neck changes nothing", Apart(bare, Collared(1.33f, 1.45f)) < .01f);

        // ---- Nipples
        // A centimetre above the breast's front.
        static Vector3 Mirrored(Vector3 v, bool left) => v with { X = left ? v.X : -v.X };
        var tipWay = Vector3.Normalize(BustWay + new Vector3(0, .17f, 0));
        Vector3 TipAt(bool left, float more = 0) => BustAt(left) + Mirrored(tipWay, left) * (Bust + more);
        Mesh[] Chested(float high, params Vector3[] more) => [.. Naked().Where(m => !m.Weights[0][0].Bone.StartsWith("j_mune")), .. sides.Select(left => Bumpy(Breast(Skin, left, 150), high, [TipAt(left), .. more]))];
        float TipOff(BodyShape shape, float high = .0045f) => sides.Max(left => shape.Nipple(left) is { } s ? Vector3.Distance(s.Rest, TipAt(left, high)) * 1000 : 999);
        var tipped = Body(Chested(.0045f)).Shape();
        Check("shape: a nipple is where the skin stands out, not at the breast's front", TipOff(tipped) < 2 && sides.All(left => tipped.Nipple(left)!.RestFacing.Z > .8f && Vector3.Distance(tipped.Breast(left)!.Front.Rest, tipped.Nipple(left)!.Rest) > .005f) && tipped.Missing.Length == 0,
            $"{TipOff(tipped):F2} mm, front {Vector3.Distance(tipped.Breast(true)!.Front.Rest, TipAt(true)) * 1000:F1} beside it");
        Check("shape: a smooth breast or a faint bump has none, and it says so", sides.All(left => dense.Nipple(left) == null && Body(Chested(.001f)).Shape().Nipple(left) == null) && dense.Missing.Count(m => m.EndsWith("nipple: none stands out on bare skin.")) == 2);
        var second = BustAt(true) + Vector3.Normalize(BustWay + new Vector3(0, -.2f, 0)) * Bust;
        Check("shape: nor one with two alike", Body(Chested(.0045f, second)).Shape() is var twice && twice.Nipple(true) == null && twice.Nipple(false) != null);
        Check("shape: cloth over it hides it, a neckline beside it doesn't", TipOff(Body([.. Chested(.0045f), Cap(Cloth, BustAt(true), Bust + .009f, Vector3.Normalize(BustWay - new Vector3(0, .6f, 0)), .5f, 24, "j_mune_l")]).Shape()) < 2 &&
            Body([.. Chested(.0045f), Breast(Cloth, true, 24, Bust + .009f)]).Shape() is var covered && covered.Breast(true) is { On: Ground.Skin } && covered.Nipple(true) == null && covered.Nipple(false) != null);
        var cups = Body([.. Naked().Where(m => !m.Weights[0][0].Bone.StartsWith("j_mune")), .. sides.Select(left => Bumpy(Breast(Cloth, left, 150), .0045f, TipAt(left)))]).Shape();
        Check("shape: a bump in cloth isn't one", sides.All(left => cups.Breast(left) is { On: Ground.Cloth } && cups.Nipple(left) == null));
        // A ring and a bar through it, one with a name that says so and one that reads as cloth.
        var jewel = new[] { "/mt_c0201b0001_piercings.mtrl", Cloth }.Select(m => Tube(m, TipAt(true, .003f) - Vector3.UnitX * .007f, TipAt(true, .003f) + Vector3.UnitX * .007f, 8, 1, _ => new(.0015f), _ => [("j_mune_l", 255)]));
        Check("shape: a pierced one is one", TipOff(Body(Chested(.0045f).Concat(jewel)).Shape()) < 2);
        // The skin ends half a centimetre above it, as at the edge of a top that has none under it.
        static Mesh Hemmed(Mesh mesh, float y) => mesh with { Parts = [new([.. mesh.Parts[0].Triangles.Chunk(3).Where(t => t.All(v => mesh.Positions[v].Y < y)).SelectMany(t => t)])] };
        Check("shape: at a hem it can't be told", Body(Chested(.0045f).Select(m => m.Weights[0][0].Bone.StartsWith("j_mune") ? Hemmed(m, TipAt(true).Y + .005f) : m)).Shape() is var hem && sides.All(left => hem.Breast(left) != null && hem.Nipple(left) == null));
        // A chest without breasts: nothing goes with their bones.
        Vector3 Pec(bool left) => Mirrored(new(.075f, 1.2f, Torso(1.2f).Y * MathF.Sqrt(1 - MathF.Pow(.075f / Torso(1.2f).X, 2))), left);
        var trunk = Tube(Skin, new(0, 1.02f, 0), new(0, 1.34f, 0), 200, 160, t => Torso(float.Lerp(1.02f, 1.34f, t)), t => [(t < .6f ? "j_sebo_b" : "j_sebo_c", 255)]);
        Mesh[] man = [.. Naked(torso: false).Where(m => !m.Weights[0][0].Bone.StartsWith("j_mune")), Around(Skin, 8, to: 1.02f)];
        var flatMan = Body([.. man, Bumpy(trunk, .0045f, [.. sides.Select(Pec)])]).Shape();
        Check("shape: on a chest without breasts it is found by its place", sides.All(left => flatMan.Breast(left) == null && flatMan.Nipple(left) is { } s && Vector3.Distance(s.Rest with { Z = 0 }, Pec(left) with { Z = 0 }) < .003f), $"{flatMan.Nipple(true)?.Rest} of {Pec(true)}");
        var (smoothMan, cladMan) = (Body([.. man, trunk]).Shape(), Body([.. man, Bumpy(trunk, .0045f, [.. sides.Select(Pec)]), Around(Cloth, 8, more: .02f)]).Shape());
        Check("shape: and not on a smooth or a covered one", sides.All(left => smoothMan.Nipple(left) == null && cladMan.Nipple(left) == null) && cladMan.Torso[^1].On == Ground.Skin, $"{smoothMan.Nipple(true)?.Rest} {cladMan.Nipple(true)?.Rest}");
        var hipsOnly = Body([Around(Skin, 8, to: 1f)]).Shape();
        Check("shape: when the skin ends below the ribs the hips still measure",
            hipsOnly.Torso is [.., { On: Ground.Skin }] && hipsOnly.Hips != null && sides.All(left => hipsOnly.Nipple(left) == null));

        // ---- Clothes
        Mesh[] over = [Around(Cloth, 8, more: .04f), .. sides.SelectMany(left => Enumerable.Range(0, 4).Select(l => Limb(Cloth, l, left, 8, 1, .03f))), Breast(Cloth, true, 24, Bust + .01f), Breast(Cloth, false, 24, Bust + .01f)];
        Check("shape: loose clothes over skin change nothing", Apart(bare, Body(Naked().Concat(over)).Shape()) < .01f, $"{Apart(bare, Body(Naked().Concat(over)).Shape()):F2} mm");
        var clad = Body(over).Shape();
        Check("shape: clothes without skin under them are the body", LimbsOff(clad, .03f) < .5f && MathF.Abs(clad.Waist!.Width - .28f) < .004f && Cuts(clad).All(c => c.On == Ground.Cloth) &&
            clad.Breast(true) is { On: Ground.Cloth } bra && MathF.Abs(bra.Radius - Bust - .01f) < .002f, $"{LimbsOff(clad, .03f):F2} mm, waist {clad.Waist?.Width:F3}");
        Mesh[] backs = [Around(Cloth, 8, more: .04f, inside: true), .. sides.SelectMany(left => Enumerable.Range(0, 4).Select(l => Limb(Cloth, l, left, 8, 1, .03f, inside: true)))];
        Check("shape: two-sided cloth measures as its outside", Apart(clad, Body(over.Concat(backs)).Shape()) < .01f);
        var belt = new[] { Around(Cloth, 8, .86f, .94f, .09f, bone: "j_kosi"), Limb(Cloth, 1, true, 8, 1, .05f) };
        Check("shape: a belt and a cuff over other clothes aren't the body", Apart(clad, Body(over.Concat(belt)).Shape()) < 1,$"{Apart(clad, Body(over.Concat(belt)).Shape()):F2} mm");
        // Bare to the waist: skin above, trousers below, overlapping by two centimetres.
        var half = Body([.. Naked(torso: false), Around(Skin, 8, 1.02f), Around(Cloth, 8, .8f, 1.04f, .01f)]).Shape();
        Check("shape: skin above, cloth below", half.Hips is { On: Ground.Cloth } h && MathF.Abs(h.Width - .34f) < .004f && half.Waist is { On: Ground.Skin } w && MathF.Abs(w.Width - .2f) < .004f, $"{half.Hips?.Width:F3} {half.Waist?.Width:F3}");
        var skirt = Body([.. Naked(), Around(Cloth, 8, .8f, 1, .1f, bone: "j_sk_b_a_l")]).Shape();
        Check("shape: a skirt isn't the hips", Apart(bare, skirt) < .01f && Body([Around(Cloth, 8, .8f, 1.3f, .1f, bone: "j_sk_b_a_l")]).Shape() is { Torso.Length: 0, Hips: null });

        // A dress: nothing below the waist but a skirt.
        var dress = Body([.. Naked(torso: false), Around(Skin, 8, 1.02f), Around(Cloth, 8, .8f, 1.02f, .1f, bone: "j_sk_b_a_l")]).Shape();
        Check("shape: no hips where only a skirt is", dress is { Hips: null, Waist: not null } && dress.Missing.Any(m => m.StartsWith("Hips")), $"{dress.Hips?.Width} {string.Join(" ", dress.Missing)}");
        // Under a coat with a slit the skin closes at one height.
        var coat = Body([.. Naked(torso: false), Around(Cloth, 8, .8f, 1.08f, .1f), Around(Skin, 8, 1.07f, 1.13f), Around(Cloth, 8, 1.12f, 1.34f, .1f)]).Shape();
        Check("shape: skin that shows for a moment under a coat isn't the waist", coat.Waist is null or { On: Ground.Cloth } && coat.Torso.All(c => c.On == Ground.Cloth), $"{coat.Waist?.Width:F3} {string.Join(" ", coat.Torso.Select(c => $"{c.Middle.Y:F2}:{c.Width:F2}{c.On}"))}");

        // ---- Broken meshes
        var torn = Naked().Concat([Loose(Skin, "j_mune_l", BustAt(true), BustAt(true) + new Vector3(.01f, 0, 0), default), Loose(Skin, "j_ude_b_l", Place("j_ude_b", true), Place("j_te", true), default),
            Loose(Skin, "j_kosi", new(0, .9f, .1f), new(.02f, .9f, .1f), new(0, 0, 0))]);
        Check("shape: torn triangles move nothing", Apart(bare, Body(torn).Shape()) < .5f, $"{Apart(bare, Body(torn).Shape()):F2} mm");
        var stray = Naked().Concat([Loose(Skin, "j_mune_l", new(.05f, 1.1f, .3f), new(.055f, 1.1f, .3f), new(.05f, 1.105f, .3f)), Loose(Skin, "j_ude_b_l", new(.42f, 1.06f, .2f), new(.43f, 1.04f, .2f), new(.42f, 1.02f, .2f)),
            Loose(Skin, "j_kosi", new(-.01f, .88f, .3f), new(.01f, .88f, .3f), new(0, .92f, .3f))]);
        Check("shape: nor do scraps with a stray weight", Apart(bare, Body(stray).Shape()) < .5f, $"{Apart(bare, Body(stray).Shape()):F2} mm");
        var half8 = Naked().Select(m => m.Material == Skin && m.Weights[0][0].Bone.StartsWith("j_mune") ? m with { Weights = [.. m.Weights.Select(x => new (string, byte)[] { (x[0].Bone, 105), ("j_sebo_b", 150) })] } : m);
        Check("shape: a breast its bone carries less than half of is still one", BreastsOff(Body(half8).Shape()) < 2, $"{BreastsOff(Body(half8).Shape()):F2} mm");

        // A nipple with a bone of its own, off the furthest place.
        var tip = BustAt(true) + Vector3.Normalize(BustWay + new Vector3(0, .4f, 0)) * Bust;
        var pierced = Naked(48, 12).Select(m => m.Weights[0][0].Bone != "j_mune_l" ? m : m with { Weights = [.. m.Weights.Select((x, i) =>
            Vector3.Distance(m.Positions[i], tip) < .008f ? [("nf_nipple_l", (byte)200), ("j_mune_l", (byte)55)] : x)] });
        var owned = Body(pierced).Shape();
        Check("shape: the nipple's own bone says where the front is, and the ball stays", Vector3.Distance(owned.Breast(true)!.Front.Rest, tip) < .003f && BreastsOff(owned) < 1,
            $"{Vector3.Distance(owned.Breast(true)!.Front.Rest, tip) * 1000:F1} {BreastsOff(owned):F2} mm");

        // ---- Other builds
        var uneven = Body(Naked().Where(m => m.Weights[0][0].Bone is not ("j_mune_r" or "j_ude_b_r")).Concat([Breast(Skin, false, 24, .045f), Limb(Skin, 1, false, 8, 1, .01f)])).Shape();
        Check("shape: left and right are measured apart", BallOff(uneven.Breast(true), BustAt(true), Bust) < 2 && BallOff(uneven.Breast(false), BustAt(false), .045f) < 2 &&
            MathF.Abs(uneven.Limbs[3].Cuts[1].Width - uneven.Limbs[2].Cuts[1].Width - .02f) < .0005f);
        // A chest without breasts: the torso's own front goes with their bones.
        var chest = Around(Skin, 16);
        var flat = Body(Naked(torso: false).Where(m => !m.Weights[0][0].Bone.StartsWith("j_mune")).Append(chest with { Weights = [.. chest.Weights.Select((x, i) =>
            chest.Positions[i] is { Y: > 1.14f and < 1.26f, Z: > .03f } p && MathF.Abs(p.X) > .01f ? [(p.X > 0 ? "j_mune_l" : "j_mune_r", (byte)140), (x[0].Bone, (byte)115)] : x)] })).Shape();
        Check("shape: a flat chest gives small balls inside it", sides.All(left => flat.Breast(left) is { } b && b.Radius is > .01f and < .07f && b.Front.Rest.Z is > .05f and < .11f && b.Middle.Rest.Z < b.Front.Rest.Z),
            $"{flat.Breast(true)?.Radius:F3} at {flat.Breast(true)?.Middle.Rest}");
        var plain = Body(Naked().Where(m => !m.Weights[0][0].Bone.StartsWith("iv_shiri")).Concat(sides.Select(left => Butt(Skin, left, 24, false))), skeleton: Bones(b => !b.StartsWith("iv_shiri"))).Shape();
        Check("shape: a butt without bones is found by its place", ButtOff(plain) < 25 && sides.All(left => plain.Butt(left)!.Front.Rest is { Z: < -.13f } f && MathF.Abs(MathF.Abs(f.X) - CheekAt(true).X) < .02f), $"{ButtOff(plain):F1} mm, {plain.Butt(true)?.Radius:F3} at {plain.Butt(true)?.Middle.Rest}");
        // Big enough for a deep gap between them, as deep as the one between the thighs.
        var full = Body(Naked().Where(m => !m.Weights[0][0].Bone.StartsWith("j_mune")).Concat(sides.Select(left =>
            Cap(Skin, new(left ? .1f : -.1f, 1.19f, .13f), .1f, Vector3.UnitZ, 1.6f, 48, left ? "j_mune_l" : "j_mune_r")))).Shape();
        Check("shape: large breasts leave no hole in the torso", full.Torso.Length == bare.Torso.Length && Lacks(full).Length == 0 && full.Breast(true) is { } large && MathF.Abs(large.Radius - .1f) < .003f,
            $"{full.Torso.Length} of {bare.Torso.Length} cuts, {full.Breast(true)?.Radius:F3} {string.Join(" ", full.Missing)}");
        // A neck cloth in front of both, which goes with both alike.
        var scarf = Cap(Cloth, new(0, 1.19f, .06f), .13f, Vector3.UnitZ, 1.2f, 24, "j_sebo_c");
        var draped = Body(Naked(16).Append(scarf with { Weights = [.. scarf.Weights.Select(_ => new[] { ("j_mune_l", (byte)80), ("j_mune_r", (byte)80), ("j_sebo_c", (byte)95) })] })
            .Where(m => !(m.Material == Skin && m.Weights[0][0].Bone.StartsWith("j_mune"))).Concat(sides.Select(left => Breast(Cloth, left, 48)))).Shape();
        Check("shape: cloth that goes with both breasts alike is neither's", BreastsOff(draped) < 2, $"{BreastsOff(draped):F1} mm, {draped.Breast(true)?.Radius:F3} at {draped.Breast(true)?.Middle.Rest}");
        // An Au Ra's tail is skin and its root goes mostly with the hips.
        var tail = Tube("/mt_c1401t0001_a.mtrl", new(0, .97f, -.06f), new(0, .95f, -.3f), 8, 2, _ => new(.03f), _ => [("j_kosi", 140), ("n_root", 115)]);
        var files = new Dictionary<string, byte[]> { ["c1401e0000_top.mdl"] = Model([], [.. Naked()]), ["c1401t0001_til.mdl"] = Model([], [tail]) };
        CharacterBody Tailed(params string[] names) => new BodyReader(files.GetValueOrDefault).Read(new(1401, [Bones()], [.. names.Select(f => new ModelInput(f, f))]));
        Check("shape: a tail of skin is no part of the body", Apart(Tailed("c1401e0000_top.mdl").Shape(), Tailed([.. files.Keys]).Shape()) < .01f);
        var hairy = sides.SelectMany(left => Enumerable.Range(0, 4).Select(l => Limb("/mt_c0801b0001_h.mtrl", l, left, 8, 1, .01f)));
        Check("shape: nor is a shell of body hair", Apart(bare, Body(Naked().Concat(hairy)).Shape()) < .01f);
        foreach (ushort race in new ushort[] { 1101, 1201, 1104, 104, 1804 })
        {
            var small = Body(Chested(.0045f), race).Shape();
            Check($"shape: no neck, breasts and butt on c{race:0000}, and it says so", small.Neck == null && sides.All(l => small.Breast(l) == null && small.Nipple(l) == null && small.Butt(l) == null) && small.Limbs.Length == 8 && small.Waist != null &&
                small.Missing.Length == 1 && small.Missing[0].Contains("Lalafell"), string.Join(" ", small.Missing));
        }

        // ---- Live
        var model = Array.ConvertAll(body.Bones, b => b.Reference);
        int bust = body.BoneNamed("j_mune_l");
        var turn = Matrix4x4.CreateFromYawPitchRoll(.5f, .2f, .1f) * Matrix4x4.CreateTranslation(1, 2, 3);
        var turned = Array.ConvertAll(model, m => m * turn);
        var ball = bare.Breast(true)!;
        var (at, radius) = ball.At(turned);
        Check("shape: a ball goes with the body", Vector3.Distance(at, Vector3.Transform(ball.Middle.Rest, turn)) < 1e-4f && MathF.Abs(radius - ball.Radius) < 1e-4f);
        turned[bust] = Matrix4x4.CreateScale(1.5f) * turned[bust];
        (at, radius) = ball.At(turned);
        var (front, _) = ball.Front.At(turned);
        Check("shape: and grows with its bone", MathF.Abs(radius - ball.Radius * 1.5f) < 1e-4f && MathF.Abs(Vector3.Distance(front, at) - Vector3.Distance(ball.Front.Rest, ball.Middle.Rest) * 1.5f) < 1e-4f &&
            bare.Breast(false)!.At(turned).Radius is var other && MathF.Abs(other - bare.Breast(false)!.Radius) < 1e-4f, $"{radius / ball.Radius:F3}");
        // One large triangle whose corners go with different bones: the spot has to stay on it.
        var bent = Body([new(Skin, [new(0, .3f, 0), new(.2f, .5f, 0), new(-.2f, .7f, 0)], [Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitZ],
            [[("j_asi_a_l", 255)], [("j_asi_a_l", 100), ("j_kosi", 155)], [("j_kosi", 255)]], [new([0, 1, 2])])]);
        var third = new Vector3(.3f, .3f, .4f);
        var posed = Array.ConvertAll(bent.Bones, b => b.Reference);
        int leg = bent.BoneNamed("j_asi_a_l");
        posed[leg] = Matrix4x4.CreateRotationX(1.5f) * posed[leg];
        var corner = Enumerable.Range(0, 3).Select(i => BodySpot.On(bent, 0, i == 0 ? Vector3.UnitX : i == 1 ? Vector3.UnitY : Vector3.UnitZ).At(posed).At).ToArray();
        float gone = Vector3.Distance(BodySpot.On(bent, 0, third).At(posed).At, corner[0] * third.X + corner[1] * third.Y + corner[2] * third.Z);
        Check("shape: a spot stays on a large triangle that bends", gone < 1e-5f, $"{gone * 1000:F2} mm");
        Check("shape: a ball's middle isn't found again, its front is", ball.Middle.Rebind(body) == null && ball.Front.Rebind(body) != null);
        Follow(bare, model);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 10; i++) Follow(bare, model);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("shape: following it makes no garbage", bytes == 0, $"{bytes} B");

        // ---- Damaged bodies
        var empty = Body([]).Shape();
        Check("shape: an empty body has nothing, and says so", empty is { Limbs.Length: 0, Torso.Length: 0, Waist: null, Hips: null } && sides.All(l => empty.Breast(l) == null && empty.Butt(l) == null && empty.Shoulder(l) == null) && empty.Missing.Length >= 12);
        var lame = Body(Naked(), skeleton: Bones(b => b is not ("j_ude_b_l" or "j_kubi" or "j_mune_r"))).Shape();
        Check("shape: what a skeleton lacks is missing alone", lame.Limbs.Length == 6 && lame.Torso.Length == 0 && lame.Breast(true) != null && lame.Breast(false) == null && lame.Neck == null && Lacks(lame).Length == 5, string.Join(" ", lame.Missing));
        var strange = Body(Naked(), skeleton: new(["n_root"], [-1], [Still])).Shape();
        Check("shape: a skeleton of another kind gives nothing", strange.Limbs.Length == 0 && strange.Missing.Length > 0);
        foreach (var (name, root) in new[] { ("not a number", Still with { At = new(float.NaN) }), ("no size", Still with { Scale = default }), ("a turn of nothing", Still with { Turn = default }), ("far away", Still with { At = new(1e20f, 0, 0) }) })
        {
            var broken = Body(Naked(), skeleton: Bones(root: root)).Shape();
            Check($"shape: bones with {name} give nothing", broken is { Limbs.Length: 0, Torso.Length: 0, Waist: null } && broken.Breast(true) == null && broken.Missing.Length > 0);
        }
        var mirrored = Body(Naked(), skeleton: Bones(root: Still with { Scale = new(-1, 1, 1) })).Shape();
        Check("shape: mirrored bones don't throw", Cuts(mirrored).All(c => float.IsFinite(c.Width + c.Depth)));
        var none = Body(Naked().Select(m => m with { Normals = new Vector3[m.Normals.Length] })).Shape();
        Check("shape: a model without normals measures the same", none.Limbs.Length == 8 && LimbsOff(none) < .5f && MathF.Abs(none.Waist!.Width - bare.Waist!.Width) < .001f, $"{none.Limbs.Length} limbs");
    }

    /// <summary>Every spot and ball of a shape, once.</summary>
    public static void Follow(BodyShape shape, Matrix4x4[] model)
    {
        static void Cut(BodyCut? cut, Matrix4x4[] model)
        {
            if (cut == null) return;
            cut.Front.At(model);
            cut.Back.At(model);
            cut.Left.At(model);
            cut.Right.At(model);
        }
        foreach (var limb in shape.Limbs)
            foreach (var cut in limb.Cuts) Cut(cut, model);
        foreach (var cut in shape.Torso) Cut(cut, model);
        Cut(shape.Waist, model);
        Cut(shape.Hips, model);
        Cut(shape.Neck, model);
        for (int side = 0; side < 2; side++)
        {
            shape.Shoulder(side == 0)?.At(model);
            shape.Nipple(side == 0)?.At(model);
            foreach (var ball in (ReadOnlySpan<BodyBall?>)[shape.Breast(side == 0), shape.Butt(side == 0)])
            {
                ball?.At(model);
                ball?.Front.At(model);
            }
        }
    }
}
