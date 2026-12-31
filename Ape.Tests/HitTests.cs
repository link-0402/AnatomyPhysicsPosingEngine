using Ape;
using System.Numerics;
using static MadeFiles;

// Balls thrown at made-up bodies whose surface is known exactly. HitBench does it on real ones.
static class HitTests
{
    const string Skin = "/mt_c0801b0001_a.mtrl", Shell = "/mt_c0801b0001_h.mtrl", Cloth = "/mt_c0801e0001_top_a.mtrl", Hair = "/mt_c0801h0001_hir_a.mtrl", Eyes = "/mt_c0801f0001_iri_a.mtrl",
        Teeth = "/mt_c0801f0001_teeth.mtrl";
    static readonly Vector3 X = Vector3.UnitX, Y = Vector3.UnitY, Z = Vector3.UnitZ;

    // The box hangs on the first bone after the root, which is turned at rest, and what lies beside it on the next.
    static readonly SkeletonInput Skeleton = new(["n_root", "j_kosi", "j_sebo_c", "j_f_eye_l"], [-1, 0, 0, 0], [
        new(default, Quaternion.Identity, Vector3.One), new(new(0, 1, 0), Quaternion.CreateFromYawPitchRoll(.7f, .5f, .3f), Vector3.One),
        new(new(.6f, 1, 0), Quaternion.Identity, Vector3.One), new(new(0, 1.1f, 0), Quaternion.Identity, Vector3.One)]);

    static (string, byte)[][] On(int count, string bone) => [.. Enumerable.Repeat(new[] { (bone, (byte)255) }, count)];

    /// <summary>A closed box round a place, five squares along each edge.</summary>
    static Mesh Box(string material, Vector3 at, float half, string bone, int cells = 5)
    {
        var (positions, normals, triangles) = (new List<Vector3>(), new List<Vector3>(), new List<int>());
        foreach (var n in new[] { X, -X, Y, -Y, Z, -Z })
        {
            var u = MathF.Abs(n.X) > .5f ? Y : X;
            var v = Vector3.Cross(n, u);
            int first = positions.Count, row = cells + 1;
            for (int i = 0; i < row * row; i++)
            {
                positions.Add(at + (n + u * (i % row * 2f / cells - 1) + v * (i / row * 2f / cells - 1)) * half);
                normals.Add(n);
                if (i % row < cells && i / row < cells) triangles.AddRange([first + i, first + i + 1, first + i + row + 1, first + i, first + i + row + 1, first + i + row]);
            }
        }
        return new(material, [.. positions], [.. normals], On(positions.Count, bone), [new([.. triangles])]);
    }

    /// <summary>A flat square that faces forward, 20 cm wide.</summary>
    static Mesh Sheet(string material, Vector3 at, string bone)
    {
        Vector3[] positions = [.. Enumerable.Range(0, 36).Select(i => at + new Vector3(i % 6 * .04f - .1f, i / 6 * .04f - .1f, 0))];
        int[] triangles = [.. Enumerable.Range(0, 36).Where(i => i % 6 < 5 && i / 6 < 5).SelectMany(i => new[] { i, i + 1, i + 7, i, i + 7, i + 6 })];
        return new(material, positions, [.. positions.Select(_ => Z)], On(36, bone), [new(triangles)]);
    }

    /// <summary>Two in one mesh.</summary>
    static Mesh Join(Mesh a, Mesh b) => new(a.Material, [.. a.Positions, .. b.Positions], [.. a.Normals, .. b.Normals], [.. a.Weights, .. b.Weights],
        [new([.. a.Parts[0].Triangles, .. b.Parts[0].Triangles.Select(i => i + a.Positions.Length)])]);

    static CharacterBody Body(params Mesh[] meshes)
    {
        const string file = "c0801e0000_top.mdl";
        byte[] bytes = Model([], meshes);
        return new BodyReader(_ => bytes).Read(new(801, [Skeleton], [new(file, file)]));
    }

    static Matrix4x4[] Rest(CharacterBody body) => Array.ConvertAll(body.Bones, b => b.Reference);

    /// <summary>Every bone moved, turned and stretched at random, each way by another amount.</summary>
    static Matrix4x4[] Uneven(CharacterBody body, int seed)
    {
        var random = new Random(seed);
        float Any() => random.NextSingle() - .5f;
        return Array.ConvertAll(body.Bones, b => b.Reference * Matrix4x4.CreateScale(1 + Any(), 1 + Any(), 1 + Any()) *
            Matrix4x4.CreateFromYawPitchRoll(Any(), Any(), Any()) * Matrix4x4.CreateTranslation(Any() / 2, Any() / 2, Any() / 2));
    }

    static bool[] All(HitSurface surface) => surface.Where(_ => true);

    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check(name, ok, detail);
        static bool Near(Vector3 a, Vector3 b, float tolerance = 2e-5f) => Vector3.Distance(a, b) <= tolerance;

        // ---- What it is made of
        var (bareInput, bareFiles) = ShapeTests.Bare();
        var (wholeInput, wholeFiles) = PartsTests.Everything();
        var files = bareFiles.Concat(wholeFiles).ToDictionary();
        CharacterBody Read(CharacterInput input) => new BodyReader(files.GetValueOrDefault).Read(input);
        var (bare, whole) = (Read(bareInput), Read(wholeInput));
        var (bareHits, wholeHits) = (HitSurface.From(bare)!, HitSurface.From(whole)!);
        HitPart? Met(CharacterBody body, HitSurface surface, Vector3 from, Vector3 to)
        {
            var pose = new PosedHits();
            pose.Set(surface, Rest(body));
            return pose.Hit(from, to, .005f, All(surface), out var hit) ? surface.Parts[hit.Part] : null;
        }
        string Name(CharacterBody body, HitPart? part) => part is { } p ? body.Bones[p.Bone].Name : "-";
        var breast = Met(bare, bareHits, new(.0545f, 1.19f, .4f), new(.0545f, 1.19f, .1f));
        Check("hits: a breast is its own, left and skin", breast is { Cover: Cover.Skin, Area: BodyArea.Breast, Side: BodySide.Left, Sheet: false } && Name(bare, breast) == "j_mune_l", $"{breast}");
        var thigh = Met(bare, bareHits, new(-.085f, .7f, .4f), new(-.085f, .7f, 0));
        Check("hits: so is a thigh, on the right", thigh is { Area: BodyArea.Thigh, Side: BodySide.Right } && Name(bare, thigh) == "j_asi_a_r", $"{thigh}");
        var shaft = Met(whole, wholeHits, new(0, 1.2f, .19f), new(0, .9f, .19f));
        Check("hits: a shaft is told by its bone", shaft is { Area: BodyArea.Groin, Cover: Cover.Skin } && Name(whole, shaft).StartsWith("iv_ochinko"), $"{shaft}");
        var tail = Met(whole, wholeHits, new(0, 1.2f, -.4f), new(0, .7f, -.4f));
        Check("hits: a tail is there, fur, and the ears of a hair's model aren't", tail is { Area: BodyArea.Tail, Cover: Cover.Fur } && !wholeHits.Parts.Any(p => p.Cover == Cover.Hair) && whole.Meshes.Any(m => m.Cover == Cover.Hair), $"{tail}");
        Check("hits: its bones are the ones its vertices go with", bareHits.Bones.SequenceEqual(bareHits.Bones.Order().Distinct()) && bareHits.Bones.Length < bare.Bones.Length && bareHits.Bones.Contains(bare.BoneNamed("j_mune_l")) && !bareHits.Bones.Contains(bare.BoneNamed("n_root")) &&
            new PosedHits() is var few && Only(few));
        bool Only(PosedHits pose)
        {
            // Nonsense wherever it says it doesn't need a bone.
            var (full, some) = CrowdTests.Posed(bare.Bones, bareHits.Bones);
            pose.Set(bareHits, some);
            var other = new PosedHits();
            other.Set(bareHits, full);
            return Enumerable.Range(0, bareHits.Patches.Length).All(p => pose.Ball(p) == other.Ball(p) && pose.Vertices(p).SequenceEqual(other.Vertices(p)));
        }

        var plain = Body(Box(Skin, Y, .1f, "j_kosi"));
        var dressed = Body(Box(Skin, Y, .1f, "j_kosi"), Box(Shell, Y, .11f, "j_kosi"), Box(Hair, Y, .12f, "j_kosi"), Box(Eyes, Y, .13f, "j_f_eye_l"));
        Check("hits: body hair, hair and eyes aren't in the way", dressed.Meshes.Length == 4 && CrowdBench.Digest(HitSurface.From(dressed)) == CrowdBench.Digest(HitSurface.From(plain)));
        Check("hits: the inside of the mouth is", HitSurface.From(Body(Box(Teeth, Y, .1f, "j_kosi"))) is { Parts: [{ Cover: Cover.Mouth }] });
        foreach (ushort race in new ushort[] { 1101, 1201, 804 })
            Check($"hits: never made on c{race:0000}", HitSurface.From(Read(bareInput with { Race = race })) == null && Read(bareInput with { Race = race }).Vertices > 0);
        Check("hits: nor of nothing", HitSurface.From(Body(Box(Hair, Y, .1f, "j_kosi"))) == null && HitSurface.From(Body()) == null);

        // The big one first, so that the small one's arrays go on with its triangles.
        var reader = new BodyReader(files.GetValueOrDefault);
        bool same = true;
        foreach (var (input, alone) in new[] { (wholeInput, wholeHits), (bareInput, bareHits), (wholeInput, wholeHits) })
            foreach (bool only in new[] { true, false })
            {
                var made = reader.MeasureHits(input, only);
                same &= CrowdBench.Digest(made.Surface) == CrowdBench.Digest(alone) && only == (made.Measures == null) && made.Whole && made.Failure == null;
            }
        Check("hits: made in buffers another one used it is the same", same && bare.Vertices != whole.Vertices, $"{bare.Vertices} and {whole.Vertices} vertices, {bareHits.PartOf.Length} and {wholeHits.PartOf.Length} triangles");
        Check("hits: and the measures beside it too", reader.MeasureHits(bareInput, false).Measures is { } beside && CrowdBench.Digest(beside.Shape) == CrowdBench.Digest(bare.Shape()) && CrowdBench.Digest(beside.Parts) == CrowdBench.Digest(bare.Parts()));

        // ---- Patches
        float worst = 0;
        int seen = 0;
        foreach (var (body, surface) in new[] { (bare, bareHits), (whole, wholeHits), (plain, HitSurface.From(plain)!) })
        {
            var pose = new PosedHits();
            for (int seed = 0; seed < 20; seed++)
            {
                pose.Set(surface, Uneven(body, seed));
                for (int p = 0; p < surface.Patches.Length; p++)
                {
                    var (middle, radius) = pose.Ball(p);
                    foreach (var v in pose.Vertices(p)) (worst, seen) = (MathF.Max(worst, Vector3.Distance(v, middle) - radius), seen + 1);
                }
            }
        }
        Check("hits: every vertex is in its patch's ball, however uneven the bones grow", worst <= 0 && seen > 10_000, $"{worst * 1000:F3} mm over, {seen} vertices");

        // The worst there is: everything stretched just the way a patch's furthest vertex lies.
        worst = 0;
        float least = float.MaxValue;
        for (int p = 0; p < bareHits.Patches.Length; p++)
        {
            var patch = bareHits.Patches[p];
            var far = bareHits.Rest.AsSpan(patch.FirstVertex, patch.VertexCount).ToArray().MaxBy(v => Vector3.Distance(v, patch.Middle));
            var d = Vector3.Normalize(far - patch.Middle);
            var longer = new Matrix4x4(1 + d.X * d.X, d.X * d.Y, d.X * d.Z, 0, d.Y * d.X, 1 + d.Y * d.Y, d.Y * d.Z, 0, d.Z * d.X, d.Z * d.Y, 1 + d.Z * d.Z, 0, 0, 0, 0, 1);
            var pose = new PosedHits();
            pose.Set(bareHits, Array.ConvertAll(bare.Bones, b => b.Reference * longer));
            var (middle, radius) = pose.Ball(p);
            foreach (var v in pose.Vertices(p)) worst = MathF.Max(worst, Vector3.Distance(v, middle) - radius);
            pose.Set(bareHits, Rest(bare));
            least = MathF.Min(least, patch.Radius + 2e-5f - pose.Ball(p).Radius);
        }
        Check("hits: also when they grow just the wrong way, and at rest it is no larger than it has to be", worst <= 0 && least >= 0, $"{worst * 1000:F3} mm over");

        // ---- A ball against a box, 20 cm wide round (0, 1, 0), turned and moved with its bone
        var box = HitSurface.From(plain)!;
        var all = All(box);
        var model = Rest(plain);
        var turn = Matrix4x4.CreateFromYawPitchRoll(.4f, -.3f, .9f) * Matrix4x4.CreateTranslation(.3f, -.2f, .5f);
        int hip = plain.BoneNamed("j_kosi");
        model[hip] *= turn;
        var posed = new PosedHits();
        Check("hits: nothing before a pose", !posed.Hit(Y + Z, Y, .01f, all, out _));
        posed.Set(box, model);
        Vector3 Go(Vector3 p) => Vector3.Transform(p, turn);
        Vector3 Way(Vector3 v) => Vector3.TransformNormal(v, turn);
        bool Throw(Vector3 from, Vector3 to, float radius, out SkinHit hit) => posed.Hit(Go(from), Go(to), radius, all, out hit);
        bool Meets(Vector3 from, Vector3 to, float radius, float along, Vector3 at) => Throw(from, to, radius, out var hit) && MathF.Abs(hit.Along - along) < 1e-4f && Near(hit.At, Go(at));

        Vector3 front = new(.013f, 1.021f, .1f);
        Check("hits: a face, exactly", Meets(front + Z * .2f, front - Z * .1f, .01f, .19f / .3f, front) && Throw(front + Z * .2f, front - Z * .1f, .01f, out var flat) && Near(flat.Facing, Way(Z), 1e-4f), $"{(Throw(front + Z * .2f, front - Z * .1f, .01f, out var f) ? f : null)}");
        var aslant = Vector3.Normalize(new(.3f, .2f, -1));
        Check("hits: a face from aslant", Meets(front + Z * .01f - aslant * .1f, front + Z * .01f + aslant * .1f, .01f, .5f, front));
        Check("hits: and by a ball of no size", Meets(front + Z * .1f, front - Z * .1f, 0, .5f, front));
        foreach (float invalid in new[] { -.01f, float.NaN, float.PositiveInfinity, float.NegativeInfinity })
            Check($"hits: refuse radius {invalid}", !Throw(front + Z * .2f, front - Z * .2f, invalid, out var bad) && bad == default);
        float AcrossEdge(float dy) => BallSweep.Touch(new(.02f, -.01002f, 0), new(.06f, dy, 0), .01f, default, .1f * X, .1f * Y, 2, out _);
        Check("hits: a slight crossing midway along an almost parallel edge", MathF.Abs(AcrossEdge(.00004f) - .5f) < .0001f &&
            AcrossEdge(.00001f) == 2 && AcrossEdge(0) == 2);
        var edge = new Vector3(.1f, 1.03f, .1f);
        var outward = Vector3.Normalize(new(1, 0, 1));
        Check("hits: an edge, exactly", Meets(edge + outward * .2f, edge, .02f, .9f, edge));
        var corner = new Vector3(.1f, 1.1f, .1f);
        Check("hits: a corner, exactly", Meets(corner + Vector3.One * .1f, corner, .03f, 1 - .03f / (.1f * MathF.Sqrt(3)), corner));
        // Along the front, so high over it that the ball only just touches: it meets the edge a little before it is over it.
        float over = .0199f, early = MathF.Sqrt(.02f * .02f - over * over);
        Vector3 graze = new(.3f, 1.03f, .1f + over);
        Check("hits: a graze", Meets(graze, graze with { X = -.3f }, .02f, (.2f - early) / .6f, edge) && !Throw(graze + Z * .0002f, graze with { X = -.3f, Z = graze.Z + .0002f }, .02f, out _));
        Check("hits: not what the path ends before", !Throw(front + Z * .2f, front + Z * .0101f, .01f, out _) && Throw(front + Z * .2f, front + Z * .0099f, .01f, out var late) && late.Along > .999f);
        Vector3 close = new(.093f, 1.013f, .104f);
        Check("hits: touching already, the nearest place", Meets(close, close + Y * .1f, .01f, 0, close with { Z = .1f }) && Meets(close, close, .01f, 0, close with { Z = .1f }) && Meets(close with { X = .105f }, close + X, .01f, 0, new(.1f, 1.013f, .1f)));
        Check("hits: a path of no length away from it meets nothing", !Throw(front + Z * .05f, front + Z * .05f, .01f, out _));
        // From the middle of the box out, and from just under its skin.
        Check("hits: from inside the body nothing", !Throw(Y, Y + Z * .3f, .01f, out _) && !Throw(front - Z * .026f, front + Z * .1f, .005f, out _));
        Check("hits: but right under the skin it counts", Meets(front - Z * .024f, front + Z * .076f, .005f, .19f, front));
        var none = box.Where(p => p.Area != BodyArea.Hips);
        Check("hits: what isn't taken is passed through", none.Length == box.Parts.Length && !posed.Hit(Go(front + Z), Go(front - Z), .01f, none, out _));

        // A stretch along a line that goes slantwise through the face: the face's own normal still.
        var stretched = Rest(plain);
        stretched[hip] = stretched[hip] * Matrix4x4.CreateFromYawPitchRoll(.8f, .2f, 0) * Matrix4x4.CreateScale(1, 1, 2);
        var uneven = new PosedHits();
        uneven.Set(box, stretched);
        var by = Matrix4x4.CreateFromYawPitchRoll(.8f, .2f, 0) * Matrix4x4.CreateScale(1, 1, 2);
        var square = Vector3.Normalize(Vector3.Cross(Vector3.TransformNormal(X, by), Vector3.TransformNormal(Y, by)));
        var there = Vector3.Transform(front, by);
        Check("hits: facing stays square to stretched skin", uneven.Hit(there + square * .1f, there, .01f, all, out var on) && Near(on.At, there) && Near(on.Facing, square, 1e-4f) && MathF.Abs(on.Along - .9f) < 1e-4f, $"{on}");
        var reflected = Rest(plain);
        reflected[hip] *= Matrix4x4.CreateScale(-1, 1, 1);
        uneven.Set(box, reflected);
        Check("hits: reflected skin still admits entry, faces out and rejects exit",
            uneven.Hit(front + Z * .2f, front, .01f, all, out var mirror) && Near(mirror.Facing, Z) &&
            !uneven.Hit(front - Z * .08f, front + Z * .1f, .01f, all, out _));

        // ---- Cloth without thickness
        var cloth = Body(Sheet(Cloth, new(.6f, 1, 0), "j_sebo_c"), Box(Skin, Y, .1f, "j_kosi"));
        var clothHits = HitSurface.From(cloth)!;
        var both = new PosedHits();
        both.Set(clothHits, Rest(cloth));
        Vector3 spot = new(.62f, 1.01f, 0);
        bool Side(Vector3 way) => both.Hit(spot - way * .3f, spot + way * .1f, .01f, All(clothHits), out var hit) && Near(hit.At, spot) && Near(hit.Facing, -way) && clothHits.Parts[hit.Part] is { Sheet: true, Cover: Cover.Cloth };
        Check("hits: a sheet from both sides, facing where the ball is", Side(Z) && Side(-Z) && clothHits.Parts.Length == 2 && clothHits.Parts.Count(p => p.Sheet) == 1);

        // A skirt is no sheet: it goes all the way round, and a drop comes up into it.
        var skirt = Body(Box(Cloth, Y, .1f, "j_kosi"));
        var skirtHits = HitSurface.From(skirt)!;
        both.Set(skirtHits, Rest(skirt));
        bool Meet(Vector3 from, Vector3 to, Vector3 at, Vector3 facing) => both.Hit(from, to, .01f, All(skirtHits), out var hit) && Near(hit.At, at) && Near(hit.Facing, facing, 1e-4f);
        Check("hits: clothes that go all the way round are met from inside too, facing in", skirtHits.Parts is [{ Sheet: false }] && Meet(front - Z * .08f, front + Z * .1f, front, -Z) && Meet(front + Z * .08f, front - Z * .1f, front, Z));
        both.Set(skirtHits, reflected);
        Check("hits: reflected clothes still face the ball on either side", Meet(front - Z * .08f, front + Z * .1f, front, -Z) && Meet(front + Z * .08f, front - Z * .1f, front, Z));

        // A flat piece that touches a closed one in a single corner. Vertices at one spot are made one, and it is in both.
        var hung = HitSurface.From(Body(Join(Box(Skin, Y, .1f, "j_kosi"), Sheet(Skin, new(.2f, 1.2f, .1f), "j_kosi"))))!;
        int flats = hung.PartOf.Count(p => hung.Parts[p].Sheet);
        Check("hits: pieces that share only a corner stay two", flats == 50 && hung.PartOf.Length == 350, $"{flats} of {hung.PartOf.Length} flat, wanted 50 of 350");

        // A model can name a bone in two of a vertex's slots.
        (string, byte)[] split = [("j_kosi", 129), ("j_sebo_c", 63), ("j_sebo_c", 63)], thirds = [("j_kosi", 100), ("j_sebo_c", 78), ("j_sebo_c", 77)];
        CharacterBody Twice((string, byte)[] on) => Body(new Mesh(Skin, [new(0, .97f, 0), new(.03f, 1.03f, 0), new(-.03f, 1.03f, 0)], [Z, Z, Z], [on, on, on], [new([0, 1, 2])]));
        var twice = Twice(split);
        var twiceHits = HitSurface.From(twice)!;
        var torn = Rest(twice);
        torn[hip] *= Matrix4x4.CreateTranslation(0, 0, -.3f);
        torn[twice.BoneNamed("j_sebo_c")] *= Matrix4x4.CreateTranslation(0, 0, .3f);
        both.Set(twiceHits, torn);
        var (twiceAt, twiceRadius) = both.Ball(0);
        float beyond = both.Vertices(0).ToArray().Max(v => Vector3.Distance(v, twiceAt) - twiceRadius);
        Check("hits: a bone named twice counts with all it holds", beyond <= 0 && twiceHits.FirstHold[^1] == 6 && Name(twice, HitSurface.From(Twice(thirds))!.Parts[0]) == "j_sebo_c", $"{beyond * 1000:F1} mm out of its ball, {twiceHits.FirstHold[^1]} holds");

        // ---- The bones that hold a place
        var shared = Body(new Mesh(Skin, [new(0, .9f, 0), new(.2f, 1.1f, 0), new(-.2f, 1.1f, 0)], [Z, Z, Z], [[("j_kosi", 255)], [("j_kosi", 100), ("j_sebo_c", 155)], [("j_sebo_c", 255)]], [new([0, 1, 2])]));
        var sharedHits = HitSurface.From(shared)!;
        both.Set(sharedHits, Rest(shared));
        Vector3 third = new(0, 3.1f / 3, 0);
        bool touched = both.Hit(third + Z, third, .01f, All(sharedHits), out var held);
        var holds = new (int Bone, float Weight)[24];
        int count = sharedHits.Holding(held, holds);
        float hips = (1 + 100 / 255f) / 3;
        Check("hits: a place's bones by their share", touched && count == 2 && holds[0].Bone == shared.BoneNamed("j_sebo_c") && MathF.Abs(holds[0].Weight - (1 - hips)) < 1e-4f && holds[1].Bone == shared.BoneNamed("j_kosi") && MathF.Abs(holds[1].Weight - hips) < 1e-4f,
            $"{count}: {holds[0]} {holds[1]}, wanted {hips:F4}");
        Check("hits: into too short a span the largest", sharedHits.Holding(held, holds.AsSpan(5, 1)) == 1 && holds[5] == holds[0] && sharedHits.Holding(held, []) == 0);

        // ---- Of another surface: a new one can come under the same measures, with more parts, more bones or fewer triangles
        bool fine = true;
        string thrown = "";
        void Quiet(string what, Func<bool> refuses)
        {
            try { if (refuses()) return; thrown += $" {what}: taken"; }
            catch (Exception e) { thrown += $" {what}: {e.GetType().Name}"; }
            fine = false;
        }
        var mixed = new PosedHits();
        Quiet("fewer parts", () => mixed.Set(clothHits, Rest(cloth)) && !mixed.Hit(spot + Z, spot - Z, .01f, all, out _) && !mixed.Hit(spot + Z, spot - Z, .01f, [], out _) && mixed.Hit(spot + Z, spot - Z, .01f, All(clothHits), out _));
        Quiet("too few bones", () => mixed.Set(box, model) && !mixed.Set(clothHits, Rest(cloth).AsSpan(0, clothHits.Bones[^1])) && !mixed.Hit(spot + Z, spot - Z, .01f, All(clothHits), out _) && !mixed.Hit(Go(front + Z), Go(front - Z), .01f, all, out _));
        Quiet("too few bones for the same one", () => mixed.Set(clothHits, Rest(cloth)) && !mixed.Set(clothHits, []) && !mixed.Hit(spot + Z, spot - Z, .01f, All(clothHits), out _) && mixed.Set(clothHits, Rest(cloth)) && mixed.Hit(spot + Z, spot - Z, .01f, All(clothHits), out _));
        Quiet("another's hit", () => mixed.Hit(spot + Z, spot - Z, .01f, All(clothHits), out var other) && sharedHits.Holding(other, holds) == 0 && clothHits.Holding(other with { Triangle = -1 }, holds) == 0 &&
            clothHits.Holding(other with { Part = 99 }, holds) == 0 && clothHits.Holding(other, holds) == 1);
        Check("hits: what belongs to another surface is refused, never thrown on", fine, thrown);

        // ---- Any path against looking at every triangle
        var random = new Random(8);
        float Any() => random.NextSingle() * 2 - 1;
        int differ = 0, hits = 0, wrong = 0;
        foreach (var (body, surface) in new[] { (bare, bareHits), (whole, wholeHits), (cloth, clothHits) })
        {
            var (pose, take) = (new PosedHits(), All(surface));
            for (int q = 0; q < 6; q++)
            {
                pose.Set(surface, Uneven(body, 100 + q));
                for (int i = 0; i < 300; i++)
                {
                    var vertices = pose.Vertices(random.Next(surface.Patches.Length));
                    var from = vertices[random.Next(vertices.Length)] + new Vector3(Any(), Any(), Any()) * .1f;
                    var to = from + new Vector3(Any(), Any(), Any()) * .15f;
                    bool culled = pose.Hit(from, to, .013f, take, out var one), full = pose.Hit(from, to, .013f, take, out var two, false);
                    if (culled != full || one != two) differ++;
                    if (full) hits++;
                }
            }
        }
        Check("hits: the same with and without leaving out what is far off", differ == 0 && hits > 500, $"{differ} of 5400, {hits} hits");
        hits = 0;
        for (int i = 0; i < 1000; i++)
        {
            // From outside the box, so no skin is met from its inside.
            var from = Go(Y + Vector3.Normalize(new(Any(), Any(), Any())) * .2f);
            var to = Go(Y + new Vector3(Any(), Any(), Any()) * .17f);
            const float radius = .012f;
            bool hit = posed.Hit(from, to, radius, all, out var first);
            float until = hit ? first.Along : 1;
            for (int s = 0; s <= 40; s++)
                if (HitBench.Off(box, posed, Vector3.Lerp(from, to, until * s / 40), 1) < radius - 2e-5f) { wrong++; break; }
            if (!hit) continue;
            hits++;
            var ball = Vector3.Lerp(from, to, first.Along);
            if (MathF.Abs(Vector3.Distance(ball, first.At) - radius) > 2e-5f || HitBench.Off(box, posed, first.At, 1) > 1e-5f) wrong++;
        }
        Check("hits: up to the first touch the ball touches nothing", wrong == 0 && hits is > 300 and < 1000, $"{wrong} wrong, {hits} of 1000 hit");

        // ---- Frames
        var taken = All(wholeHits);
        Matrix4x4[][] poses = [Uneven(whole, 1), Uneven(whole, 2)];
        var frame = new PosedHits();
        int Frames(int frames)
        {
            int found = 0;
            for (int i = 0; i < frames; i++)
            {
                frame.Set(wholeHits, poses[i % 2]);
                for (int k = 0; k < 20; k++)
                    if (frame.Hit(new(0, 1.4f - k * .05f, .5f), new(0, 1.4f - k * .05f, -.5f), .012f, taken, out var hit)) found += wholeHits.Holding(hit, holds);
            }
            return found;
        }
        Frames(2);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        int any = Frames(50);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("hits: frames make no garbage", bytes == 0 && any > 0, $"{bytes} B");
    }
}
