using Ape;
using Ape.Posing;
using System.Numerics;

// Contact with bodies on made shapes: the surface's queries against brute force, its building, a body that follows its pose, a palm settling on
// it, and limbs swung out of it. From Instant Pose's suite: SurfaceScenarios, ArmSurfaceScenarios, HandContactScenarios and the surface half of
// RigArmScenarios, less what tests its reader and its editor. LimbClear's are new.
static class ContactTests
{
    static Action<string, bool, string> report = null!;

    static void Check(string name, bool ok, string detail = "") => report("contact: " + name, ok, detail);

    public static void Run(Action<string, bool, string> check)
    {
        report = check;
        ClosestMatchesBruteForce();
        RaycastMatchesBruteForce();
        OuterLayerOnNestedShells();
        OuterLayerMatchesBruteForce();
        FacingSheets();
        SkinIsWhereTheSideChanges();
        PatchNormal();
        TrimmedByRadius();
        TrimmedByBones();
        MissingBonesAndLongEdges();
        Skinning();
        SkinOfACharacter();
        ManyBodies();
        LimbsByBones();
        PartsRideTheirBones();
        SurfaceFollowsALean();
        UnmovedPoseReadsAsTheStaticSurface();
        LimbLeftOut();
        CreaseReadsOutside();
        SidesOfThinAndTurnedShapes();
        HolesReadSmoothly();
        LinedClothKeepsTheBodyInside();
        BodyCarriedWhole();
        OwnHipCountsLess();
        CrossBodyArmStaysOut();
        ExactIsTheTriangles();
        ArmRoundABodyInSmallSteps();
        ArmKeepsItsWay();
        NothingNearChangesNoBit();
        HairLeftOut();
        ScaledTurnedFarWorld();
        HangingArmAgainstTheSurface();
        DepthOfAHand();
        PalmFromBones();
        PadsFollowLastJoint();
        Settles();
        FitSetsTheGap();
        SlidesIntoReach();
        OutOfReachStaysAsDragged();
        NothingNearLeavesTheDrag();
        LockedFingersKeepTheirPose();
        SettlesThroughAGaze();
        DrawnHandSettles();
        WholeArmLeansOnlyForAPartner();
        BudgetCutsTheSearch();
        DeepInsideReadsInside();
        ThumbOutOfABump();
        ThumbOutOfAHill();
        PalmLiftedForAThumb();
        LastSolveIsThePoseKept();
        PalmElsewhereForAFinger();
        PalmDraggedDeepComesOut();
        HandOutOfReachIsBackedOut();
        BackedOutTheNearestWay();
        FingersOpenSteadily();
        CurledHandOnTheHip();
        FlatHandOnTheHip();
        FingersPastStraightStay();
        PalmLeansForWhatIsAhead();
        WristKeepsAwayFromItsEnds();
        ContactLeavesTheDragsOwnWay();
        LettingGoKeepsTheTurn();
        HandGoesWithTheMouse();
        DeepPalmKeepsItsSide();
        DeepPalmStaysCalm();
        SpotOutOfReachIsLeft();
        ContactComesInSteadily();
        HandGetsThereAtRest();
        LettingGoCostsNoWholeArm();
        ContactKeepsScales();
        PalmKeepsItsTurn();
        KneeOutOfTheOtherThigh();
        SwingKeepsItsSide();
        SwingAtTheEdgeAndKept();
        ClearInSmallSteps();
        ClearLimbStays();
        NoDeeperThanItBegan();
        LeastBadWhenNothingClears();
        ScalesStay();
        ElbowOutOfTheTorso();
        DrawnPoseFollowsAProfile();
        DrawnPoseTellsWhatIsHandedOn();
        DrawnPoseUnderAGaze();
        ArmOutWhereItIsDrawn();
        KneeOutWhereItIsDrawn();
    }

    // --- made shapes ---

    internal sealed record Mesh(Vector3[] Positions, Vector3[] Normals, int[] Triangles)
    {
        public Mesh Moved(Matrix4x4 by) => new([.. Positions.Select(p => Vector3.Transform(p, by))], [.. Normals.Select(n => Vector3.Normalize(Vector3.TransformNormal(n, by)))], Triangles);
    }

    /// <summary>Rings of corners about an axis, each ring a centre and how much its normal leans along the axis and out from it.</summary>
    static Mesh Rings(Vector3 axis, IReadOnlyList<(Vector3 Centre, float Along, float Out)> rings, float radius, int segments = 48)
    {
        Vector3 u = Vector3.Normalize(axis), v = Vector3.Normalize(Vector3.Cross(u, MathF.Abs(u.Y) < .9f ? Vector3.UnitY : Vector3.UnitX)), w = Vector3.Cross(u, v);
        var (positions, normals, triangles) = (new List<Vector3>(), new List<Vector3>(), new List<int>());
        foreach (var (centre, along, outward) in rings)
            for (int s = 0; s < segments; s++)
            {
                var (sin, cos) = MathF.SinCos(MathF.Tau * s / segments);
                var normal = u * along + (v * cos + w * sin) * outward;
                positions.Add(centre + normal * radius);
                normals.Add(normal);
            }
        for (int r = 0; r + 1 < rings.Count; r++)
            for (int s = 0; s < segments; s++)
            {
                int a = r * segments + s, b = r * segments + (s + 1) % segments, c = a + segments, d = b + segments;
                triangles.AddRange([a, c, b, b, c, d]);
            }
        return new([.. positions], [.. normals], [.. triangles]);
    }

    internal static Mesh Capsule(Vector3 from, Vector3 to, float radius)
    {
        const int cap = 8, length = 24;
        const float quarter = MathF.PI / 2 * .95f;
        var rings = new List<(Vector3, float, float)>();
        for (int i = 0; i <= cap; i++) rings.Add((from, MathF.Sin(quarter * (i / (float)cap - 1)), MathF.Cos(quarter * (i / (float)cap - 1))));
        for (int i = 1; i < length; i++) rings.Add((from + (to - from) * i / length, 0, 1));
        for (int i = 0; i <= cap; i++) rings.Add((to, MathF.Sin(quarter * i / cap), MathF.Cos(quarter * i / cap)));
        return Rings(to - from, rings, radius);
    }

    static Mesh Ball(Vector3 centre, float radius, int count = 24, int segments = 48) => Rings(Vector3.UnitY,
        [.. Enumerable.Range(0, count).Select(r => MathF.PI * .95f * (r / (count - 1f) - .5f)).Select(l => (centre, MathF.Sin(l), MathF.Cos(l)))], radius, segments);

    /// <summary>A flat sheet of squares, from a corner along two sides.</summary>
    static Mesh Sheet(Vector3 corner, Vector3 across, Vector3 up, int columns, int rows, Vector3 normal)
    {
        var (positions, triangles) = (new List<Vector3>(), new List<int>());
        for (int x = 0; x <= columns; x++)
            for (int y = 0; y <= rows; y++) positions.Add(corner + across * x + up * y);
        for (int x = 0; x < columns; x++)
            for (int y = 0; y < rows; y++)
            {
                int a = x * (rows + 1) + y, b = a + 1, c = a + rows + 1, d = c + 1;
                triangles.AddRange([a, b, c, b, d, c]);
            }
        return new([.. positions], [.. Enumerable.Repeat(normal, positions.Count)], [.. triangles]);
    }

    static Mesh Wall(float z) => Sheet(new(-.1f, .8f, z), Vector3.UnitX * .02f, Vector3.UnitY * .02f, 40, 45, -Vector3.UnitZ);
    static readonly Mesh Torso = Capsule(new(0, .98f, 0), new(0, 1.38f, 0), .13f);

    const int Own = 200, Partner = 201;

    /// <summary>A shape on an actor (0 the posed one, 1 a partner), each corner on the bone the rule names.</summary>
    internal readonly record struct Shell(Mesh Mesh, int Actor = 0, Func<Vector3, string>? Bone = null, bool Hair = false);

    static Shell On(Mesh mesh, string bone, int actor = 0, bool hair = false) => new(mesh, actor, _ => bone, hair);

    internal static BodySurface Surface(params Shell[] shells)
    {
        var (positions, normals, triangles, actors, hair) = (new List<Vector3>(), new List<Vector3>(), new List<int>(), new List<int>(), new List<bool>());
        var (bones, names) = (new List<int>(), new List<string>());
        foreach (var (mesh, actor, bone, isHair) in shells)
        {
            triangles.AddRange(mesh.Triangles.Select(c => c + positions.Count));
            positions.AddRange(mesh.Positions);
            normals.AddRange(mesh.Normals);
            actors.AddRange(Enumerable.Repeat(actor, mesh.Triangles.Length / 3));
            hair.AddRange(Enumerable.Repeat(isHair, mesh.Triangles.Length / 3));
            foreach (var at in mesh.Positions)
            {
                if (bone == null) { bones.Add(-1); continue; }
                string name = bone(at);
                if (!names.Contains(name)) names.Add(name);
                bones.Add(names.IndexOf(name));
            }
        }
        return new([.. positions], [.. normals], [.. triangles], [.. actors], [.. hair], [.. bones], [.. names], [Own, Partner]);
    }

    static ContactSurface Here(params Shell[] shells) => new(Surface(shells), Matrix4x4.Identity);

    static Vector3 Any(Random random, float size) => new Vector3(random.NextSingle() * 2 - 1, random.NextSingle() * 2 - 1, random.NextSingle() * 2 - 1) * size;
    static float Between(Random random, float from, float to) => from + (to - from) * random.NextSingle();
    static bool Near(Vector3 a, Vector3 b, float tolerance = 1e-5f) => Vector3.Distance(a, b) <= tolerance;
    static string Mm(float metres) => $"{metres * 1000:F2} mm";
    static float Degrees(Quaternion a, Quaternion b) =>
        Quaternion.Normalize(Quaternion.Inverse(Quaternion.Normalize(a)) * Quaternion.Normalize(b)) is var d ? 2 * MathF.Atan2(new Vector3(d.X, d.Y, d.Z).Length(), MathF.Abs(d.W)) * 180 / MathF.PI : 0;

    // --- the surface's queries ---

    static BodySurface Plain(Vector3[] positions, int[] triangles, float? cell = null) => new(positions, new Vector3[positions.Length], triangles,
        new int[triangles.Length / 3], new bool[triangles.Length / 3], [.. Enumerable.Repeat(-1, positions.Length)], [], [0], cell);

    // Mostly small triangles, some up to 20 cm, which span many cells.
    static BodySurface Soup(Random random, int count, float size, float? cell = null)
    {
        var positions = new Vector3[count * 3];
        for (int t = 0; t < count; t++)
        {
            var centre = Any(random, size);
            float reach = random.NextDouble() < .1 ? .2f : .02f;
            for (int k = 0; k < 3; k++) positions[t * 3 + k] = centre + Any(random, reach);
        }
        return Plain(positions, [.. Enumerable.Range(0, count * 3)], cell);
    }

    static void ClosestMatchesBruteForce()
    {
        var random = new Random(11);
        foreach (float? cell in new float?[] { null, .05f })
        {
            var surface = Soup(random, 2000, .4f, cell);
            int wrong = 0, found = 0;
            for (int q = 0; q < 400; q++)
            {
                var point = Any(random, .6f);
                float max = Between(random, .01f, .4f);
                float best = Enumerable.Range(0, surface.TriangleCount).Min(t => Vector3.Distance(point, SkinMath.Closest(point, surface.Corner(t, 0), surface.Corner(t, 1), surface.Corner(t, 2), out _)));
                var hit = surface.Closest(point, max, outerOnly: false);
                if (best > max * 1.001f) wrong += hit == null ? 0 : 1;
                else if (best < max * .999f)
                {
                    found++;
                    wrong += hit is { } spot && MathF.Abs(spot.Distance - best) <= 1e-5f && MathF.Abs(Vector3.Distance(spot.Point, point) - best) <= 1e-5f ? 0 : 1;
                }
            }
            Check($"the closest spot is brute force's, cell {cell?.ToString() ?? "its own"}", wrong == 0 && found > 100, $"{found} found, {wrong} wrong");
        }
        var empty = Plain([], []);
        empty.ComputeOuterLayer();
        Check("an empty surface has nothing", empty.Closest(Vector3.Zero, 1) == null && empty.OuterCount() == 0);
    }

    static void RaycastMatchesBruteForce()
    {
        var random = new Random(12);
        var surface = Soup(random, 2000, .4f);
        int wrong = 0, hits = 0;
        for (int q = 0; q < 400; q++)
        {
            var origin = Vector3.Normalize(Any(random, 1)) * Between(random, .1f, 1.5f);
            var direction = Vector3.Normalize(Any(random, .3f) - origin);
            float max = Between(random, .2f, 3);
            float best = Enumerable.Range(0, surface.TriangleCount).Min(t =>
                SkinMath.Hit(origin, direction, surface.Corner(t, 0), surface.Corner(t, 1), surface.Corner(t, 2), out float d, out _) && d <= max ? d : float.PositiveInfinity);
            var hit = surface.Raycast(origin, direction, max);
            if (float.IsFinite(best)) hits++;
            wrong += float.IsFinite(best) ? hit is { } spot && MathF.Abs(spot.Distance - best) <= 1e-4f && Near(spot.Point, origin + direction * best, 1e-4f) ? 0 : 1 : hit == null ? 0 : 1;
        }
        Check("a ray's first hit is brute force's", wrong == 0 && hits > 100 && surface.Raycast(new(5), Vector3.UnitX, 10) == null, $"{hits} hits, {wrong} wrong");
        foreach (float bad in new[] { float.NaN, float.PositiveInfinity })
            Check($"a ray with {bad} coordinates misses", surface.Raycast(default, new(bad, 0, -1), 1) == null &&
                surface.Raycast(new(0, bad, 0), Vector3.UnitZ, 1) == null);
    }

    static (int Outer, int Covered) Count(BodySurface surface, int from, int to)
    {
        int outer = Enumerable.Range(from, to - from).Count(surface.IsOuter);
        return (outer, to - from - outer);
    }

    static Shell Around(float radius, int actor = 0, bool hair = false) => new(Ball(Vector3.Zero, radius), actor, Hair: hair);

    static void OuterLayerOnNestedShells()
    {
        int n = Ball(Vector3.Zero, 1).Triangles.Length / 3;
        var surface = Surface(Around(.1f), Around(.13f));
        Check("a shell 3 cm under another is covered, the one over it isn't", Count(surface, 0, n).Covered == n && Count(surface, n, 2 * n).Outer == n);
        Check("a shell 10 cm under another isn't", Count(Surface(Around(.1f), Around(.2f)), 0, n).Outer == n);
        var from = new Vector3(0, .002f, .105f);
        Check("the closest spot on any layer is on the shell beneath", surface.Closest(from, .1f, false) is { } low && MathF.Abs(low.Distance - .005f) < .002f);
        Check("on the outer layer it is on the shell over it", surface.Closest(from, .1f) is { Actor: Own } high && MathF.Abs(high.Distance - .025f) < .002f && high.Triangle >= n &&
            Vector3.Dot(high.Normal, Vector3.Normalize(high.Point)) > .99f);
        surface.ComputeOuterLayer();
        Check("worked out all at once it is the same", surface.OuterCount() == n);
        var hair = Surface(Around(.1f), Around(.13f, hair: true));
        Check("hair covers nothing, and a ray hits it", Count(hair, 0, n).Outer == n && hair.Raycast(new(0, .001f, 1), -Vector3.UnitZ, 2) is { } hit && hair.IsHair(hit.Triangle) && MathF.Abs(hit.Distance - .87f) < .002f);
        var other = Surface(Around(.1f), Around(.13f, 1));
        Check("another actor covers nothing", Count(other, 0, n).Outer == n && other.ActorOf(n) == Partner && other.ActorOf(0) == Own);
    }

    // The fast cover test against every triangle tried, far from the world's middle and with actors far apart too.
    static void OuterLayerMatchesBruteForce()
    {
        static bool Outer(BodySurface surface, int t)
        {
            var face = surface.FaceNormal(t);
            var origin = (surface.Corner(t, 0) + surface.Corner(t, 1) + surface.Corner(t, 2)) / 3 + face * .0005f;
            for (int u = 0; u < surface.TriangleCount && face != Vector3.Zero; u++)
                if (u != t && surface.ActorOf(u) == surface.ActorOf(t) && !surface.IsHair(u) && Vector3.Dot(surface.FaceNormal(u), face) > 0 &&
                    SkinMath.Hit(origin, face, surface.Corner(u, 0), surface.Corner(u, 1), surface.Corner(u, 2), out float distance, out _) && distance <= BodySurface.CoverRay) return false;
            return true;
        }
        var random = new Random(31);
        Vector3 far = new(800, 20, -650), here = new(0, 1, 0), there = new(300, 1.2f, 40);
        foreach (var (name, surface) in new[]
        {
            ("a dense soup", Soup(random, 3000, .15f)), ("a sparse soup", Soup(random, 3000, .4f)),
            ("nested shells", Surface(Around(.1f), Around(.12f), Around(.14f, 1), Around(.16f, hair: true), Around(.17f))),
            ("shells 1 km out", Surface(new Shell(Ball(far, .1f, 40, 80)), new Shell(Ball(far, .115f, 40, 80)))),
            ("actors 300 m apart", Surface(new Shell(Ball(here, .1f, 40, 80)), new Shell(Ball(here, .113f, 40, 80)), new Shell(Ball(there, .1f, 40, 80), 1), new Shell(Ball(there, .113f, 40, 80), 1))),
        })
        {
            surface.ComputeOuterLayer();
            int wrong = Enumerable.Range(0, surface.TriangleCount).Count(t => surface.IsOuter(t) != Outer(surface, t)), covered = surface.TriangleCount - surface.OuterCount();
            Check($"the outer layer is brute force's on {name}", wrong == 0 && covered > 0, $"{covered} of {surface.TriangleCount} covered, {wrong} wrong");
        }
    }

    static Mesh Floor(float y, Vector3 normal) => Sheet(new(0, y, 0), Vector3.UnitX * .01f, Vector3.UnitZ * .01f, 20, 20, normal);

    static void FacingSheets()
    {
        var facing = Surface(new Shell(Floor(0, Vector3.UnitY)), new Shell(Floor(.02f, -Vector3.UnitY)));
        int n = facing.TriangleCount;
        Check("two sheets facing each other 2 cm apart, an arm against the side, are both outer", Count(facing, 0, n).Outer == n);
        var stacked = Surface(new Shell(Floor(0, Vector3.UnitY)), new Shell(Floor(.02f, Vector3.UnitY)));
        Check("one over the other facing the same way covers it", Count(stacked, 0, n / 2).Covered > n / 2 * .9 && Count(stacked, n / 2, n).Outer == n / 2);
    }

    static void SkinIsWhereTheSideChanges()
    {
        int n = Ball(Vector3.Zero, 1).Triangles.Length / 3;
        var layers = Surface(Around(.1f), Around(.13f));
        Check("a layer under another is no skin, the one over it is", Enumerable.Range(0, 2 * n).All(t => layers.IsSkin(t) == t >= n));
        // A thin limb 2 cm beside the chest: its far side faces as the chest does there, and lies within the cover ray.
        var limb = Capsule(new(0, 1, .17f), new(0, 1.35f, .17f), .02f);
        foreach (var (name, surface) in new[] { ("", Here(new Shell(Torso), new Shell(limb))), (" at 0.85", Out(new Shell(Torso), new Shell(limb))) })
        {
            var body = surface.Surface;
            int hidden = Enumerable.Range(0, body.TriangleCount).Count(t => !body.IsOuter(t)), wrong = 0;
            float before = surface.Signed(new(0, 1.2f, .131f), .1f), after = surface.Signed(new(0, 1.2f, .129f), .1f);
            for (int t = 0; t < body.TriangleCount; t++) if (!body.IsSkin(t)) wrong++;
            Check($"skin that faces other skin close by is skin all the same, and no depth jumps there{name}", hidden > 0 && wrong == 0 && MathF.Abs(before - .001f) < .0006f && MathF.Abs(after + .001f) < .0006f,
                $"{hidden} covered, {wrong} no skin; {Mm(before)} off before it, {Mm(after)} after");
        }
        // With the limb left out the layer it covered from is judged anew.
        var cut = Surface(new Shell(Ball(Vector3.Zero, .1f), Bone: _ => "a"), new Shell(Ball(Vector3.Zero, .13f), Bone: _ => "b"));
        Check("what covered it left out, the layer under it is skin", !cut.IsSkin(0) && cut.Without(Own, [.. Enumerable.Range(0, cut.BoneCount).Select(b => cut.BoneName(b) == "b")]) is var bare &&
            Enumerable.Range(0, n).All(bare.IsSkin));
    }

    static void PatchNormal()
    {
        var tilted = Vector3.Normalize(new Vector3(.3f, 1, 0));
        var surface = Surface(new Shell(Floor(0, tilted)));
        var spot = surface.Closest(new(.1f, .02f, .1f), .1f)!.Value;
        Check("a spot's normal is its corners', a patch's the faces' around it", Vector3.Dot(spot.Normal, tilted) > .999f && Vector3.Dot(surface.PatchNormal(spot), Vector3.UnitY) > .999f);
    }

    // --- building one ---

    static MotionTransform At(Vector3 position, Quaternion? turn = null) => new(position, turn ?? Quaternion.Identity, Vector3.One);

    /// <summary>A skin whose bones stand at their places at rest, each vertex with the bones and weights the rule gives it.</summary>
    static ContactSkin Skin((string Name, MotionTransform At)[] bones, Vector3[] positions, int[] triangles, Func<int, (ushort Bone, byte Weight)[]> held)
    {
        const int slots = 8;
        var (on, weights) = (new ushort[positions.Length * slots], new byte[positions.Length * slots]);
        for (int v = 0; v < positions.Length; v++)
            foreach (var ((bone, weight), k) in held(v).Select((h, k) => (h, k))) (on[v * slots + k], weights[v * slots + k]) = (bone, weight);
        return new([.. bones.Select(b => b.Name)], [.. bones.Select(b => SkinMath.Matrix(b.At))], positions, [.. Enumerable.Repeat(Vector3.UnitY, positions.Length)], slots, on, weights,
            triangles, new bool[triangles.Length / 3]);
    }

    static readonly (string Name, MotionTransform At)[] Ends = [("a", At(Vector3.Zero)), ("b", At(Vector3.UnitX))];

    /// <summary>A strip of 2 cm triangles along x from 0 to 1 m, on bone a up to 0.48 and on b from 0.5.</summary>
    static ContactSkin Strip(params Vector3[] more)
    {
        var positions = Enumerable.Range(0, 51).SelectMany(i => new Vector3[] { new(i * .02f, 0, 0), new(i * .02f, 0, .02f) }).Concat(more).ToArray();
        var triangles = Enumerable.Range(0, 50).SelectMany(i => new[] { 2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 1, 2 * i + 3, 2 * i + 2 }).Concat(Enumerable.Range(102, more.Length)).ToArray();
        return Skin(Ends, positions, triangles, v => [(v < 102 && positions[v].X > .49f ? (ushort)1 : (ushort)0, 255)]);
    }

    static ContactBody Resting(ContactSkin skin, (string, MotionTransform)[]? pose = null, Matrix4x4? world = null, IReadOnlySet<string>? exclude = null) =>
        new(Partner, skin, skin.Pose(pose ?? Ends), world ?? Matrix4x4.Identity, exclude);

    static void TrimmedByRadius()
    {
        var strip = Strip();
        var all = SurfaceBuilder.Build([Resting(strip)], Vector3.Zero, float.PositiveInfinity, true, out var full);
        Check("a build without a radius keeps everything", all.TriangleCount == 100 && full.Bodies[0] == new SurfaceBodyStats(102, 100, 0, 0) && all.OuterCount() == 100);
        var near = SurfaceBuilder.Build([Resting(strip)], Vector3.Zero, .31f, false, out var stats);
        bool Reaches(BodySurface s, int t) => Enumerable.Range(0, 3).Any(k => s.Corner(t, k).Length() <= .31f);
        Check("a radius keeps the triangles that reach into it and skins no far bone's", near.TriangleCount == 32 && Enumerable.Range(0, 100).Count(t => Reaches(all, t)) == 32 &&
            Enumerable.Range(0, 32).All(t => Reaches(near, t)) && stats.Bodies[0].Skinned == 50, $"{stats.Bodies[0]}");
    }

    static void TrimmedByBones()
    {
        var surface = SurfaceBuilder.Build(Resting(Strip(), exclude: new HashSet<string> { "a" }));
        Check("without bone a its triangles and those touching it go", surface.TriangleCount == 50 && Enumerable.Range(0, 50).All(t => Enumerable.Range(0, 3).All(k => surface.Corner(t, k).X > .49f)));
        Check("a spot names its bone and actor", surface.Closest(new(.8f, .01f, .01f), .05f) is { Bone: "b", Actor: Partner });
        var whole = SurfaceBuilder.Build(Resting(Strip()));
        var later = whole.Without(Partner, [true, false]);
        int[] left = [.. Enumerable.Range(0, whole.TriangleCount).Where(t => !later.IsLeftOut(t))];
        Check("bones taken out of a surface later leave the same triangles under their numbers, and another actor's bones nothing", left.Length == 50 && later.TriangleCount == 100 && later.Cell == whole.Cell &&
            Enumerable.Range(0, 50).All(t => Enumerable.Range(0, 3).All(k => later.Corner(left[t], k) == surface.Corner(t, k))) && ReferenceEquals(whole.Without(Own, [true, false]), whole));
        var random = new Random(8);
        Check("a query finds what it would on one built without them", Enumerable.Range(0, 500).All(_ => new Vector3(Between(random, -.1f, 1.1f), Between(random, -.1f, .1f), Between(random, -.1f, .1f)) is var at &&
            later.Closest(at, .5f)?.Distance == surface.Closest(at, .5f)?.Distance && later.Raycast(at, -Vector3.UnitY, .5f)?.Distance == surface.Raycast(at, -Vector3.UnitY, .5f)?.Distance));
        var big = Surface(On(Ball(default, 1, 200, 400), "a", 1), On(Ball(default, .5f), "b"));
        long before = GC.GetAllocatedBytesForCurrentThread();
        big.Without(Own, [false, true]);
        long took = GC.GetAllocatedBytesForCurrentThread() - before;
        Check("leaving a limb out costs a byte or two a triangle", took < 2 * big.TriangleCount + 2000, $"{took} bytes for {big.TriangleCount} triangles");
    }

    static void MissingBonesAndLongEdges()
    {
        var surface = SurfaceBuilder.Build([Resting(Strip(), [Ends[0]])], Vector3.Zero, float.PositiveInfinity, false, out var stats);
        Check("triangles on a bone the pose lacks are dropped and counted", surface.TriangleCount == 48 && stats.Bodies[0] is { Kept: 48, MissingBone: 52, LongEdge: 0 }, $"{stats.Bodies[0]}");
        SurfaceBuilder.Build([Resting(Strip(new(0, .1f, 0), new(.6f, .1f, 0), new(0, .7f, 0)))], Vector3.Zero, float.PositiveInfinity, false, out stats);
        Check("a triangle with a 60 cm edge is dropped and counted", stats.Bodies[0] is { Kept: 100, MissingBone: 0, LongEdge: 1 }, $"{stats.Bodies[0]}");
    }

    static void Skinning()
    {
        Vector3[] Corner(Vector3 at) => [at, at + Vector3.UnitX * .01f, at + Vector3.UnitZ * .01f];
        // A bone at rest under a turned parent, posed elsewhere.
        var (rest, posed) = (At(new(0, 1, -.5f), Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 2)), At(new(.3f, 1.2f, .1f), Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 6)));
        var vertex = new Vector3(.1f, 1, -.5f);
        var one = Skin([("bone", rest)], Corner(vertex), [0, 1, 2], _ => [(0, 255)]);
        Check("at rest a vertex stays where the model has it", Near(SurfaceBuilder.Build(Resting(one, [("bone", rest)])).Corner(0, 0), vertex));
        var world = Matrix4x4.CreateScale(.85f) * Matrix4x4.CreateRotationY(MathF.PI / 2) * Matrix4x4.CreateTranslation(10, 0, -5);
        var expected = Vector3.Transform(posed.Position + Vector3.Transform(Vector3.Transform(vertex - rest.Position, Quaternion.Inverse(rest.Rotation)), posed.Rotation), world);
        Check("the pose, then the world with its scale, move it", Near(SurfaceBuilder.Build(Resting(one, [("bone", posed)], world)).Corner(0, 0), expected, 2e-6f));
        var loose = Skin([("bone", rest)], Corner(vertex), [0, 1, 2], _ => []);
        Check("one without weights goes with the world only", Near(SurfaceBuilder.Build(Resting(loose, [("bone", posed)], world)).Corner(0, 0), Vector3.Transform(vertex, world), 2e-6f));

        var eight = Enumerable.Range(0, 8).Select(i => ($"j_{i}", At(Vector3.Zero))).ToArray();
        Vector3 Off(int i) => new(i * .01f, -i * .02f, i * .005f);
        byte Share(int i) => (byte)(i == 0 ? 31 : 32);
        var many = Skin(eight, Corner(vertex), [0, 1, 2], _ => [.. Enumerable.Range(0, 8).Select(i => ((ushort)i, Share(i)))]);
        var mean = Enumerable.Range(0, 8).Aggregate(Vector3.Zero, (sum, i) => sum + Off(i) * Share(i) / 255f);
        Check("one on eight bones goes where they take it together", Near(SurfaceBuilder.Build(Resting(many, [.. eight.Select((b, i) => (b.Item1, At(Off(i))))])).Corner(0, 0), vertex + mean));
    }

    static void SkinOfACharacter()
    {
        // Two meshes of a made character: a square of skin and one of hair over it.
        Vector3[] square = [new(0, 1, 0), new(.02f, 1, 0), new(0, 1.02f, 0), new(.02f, 1.02f, 0)];
        MadeFiles.Mesh Part(string material, float z, string bone) => new(material, [.. square.Select(p => p with { Z = z })], [.. square.Select(_ => Vector3.UnitZ)],
            [.. square.Select(_ => new[] { (bone, (byte)200), ("n_root", (byte)55) })], [new([0, 1, 2, 1, 3, 2])]);
        var reader = new BodyReader(path => path switch
        {
            "chara/human/c0101/obj/body/b0001/model/c0101b0001_top.mdl" => MadeFiles.Model([], Part("/mt_c0101b0001_a.mtrl", 0, "j_kosi")),
            "chara/human/c0101/obj/hair/h0001/model/c0101h0001_hir.mdl" => MadeFiles.Model([], Part("/mt_c0101h0001_acc_a.mtrl", .03f, "j_kao")),
            _ => null,
        });
        BoneTransform Up(float y) => new(new(0, y, 0), Quaternion.Identity, Vector3.One);
        var body = reader.Read(new(101, [new(["n_root", "j_kosi", "j_kao"], [-1, 0, 1], [Up(0), Up(1), Up(.5f)])],
            [new("chara/human/c0101/obj/body/b0001/model/c0101b0001_top.mdl", null), new("chara/human/c0101/obj/hair/h0001/model/c0101h0001_hir.mdl", null)]));
        var skin = ContactSkin.From(body);
        Check("a character's skin has every triangle, the hair model's as hair", skin.Triangles.Length == 12 && skin.Hair.SequenceEqual([false, false, true, true]) &&
            skin.Main.SequenceEqual([1, 1, 1, 1, 2, 2, 2, 2]), string.Join(" ", body.Problems));
        var pose = skin.Pose([("n_root", At(Vector3.Zero)), ("j_kosi", At(new(0, 1.1f, 0))), ("j_kosi", At(new(9, 9, 9))), ("j_kao", At(new(0, 1.5f, 0)))]);
        var surface = SurfaceBuilder.Build(new ContactBody(Own, skin, pose, Matrix4x4.Identity));
        Check("posed by name, the first to name a bone giving it", Near(surface.Corner(0, 0), new(0, 1 + .1f * 200 / 255, 0)) && surface.IsHair(2), $"{surface.Corner(0, 0)}");
    }

    static void ManyBodies()
    {
        var strip = Strip();
        Matrix4x4 left = Matrix4x4.CreateScale(.85f) * Matrix4x4.CreateTranslation(2, 0, 0), right = Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(-2, 0, 0);
        var both = SurfaceBuilder.Build([new(7, strip, strip.Pose(Ends), left), new(9, strip, strip.Pose([Ends[1], ("a", At(new(0, .2f, 0)))]), right)], Vector3.Zero, float.PositiveInfinity, false, out var stats);
        Check("two bodies in one surface, each with its own pose, place and scale", both.TriangleCount == 200 && stats.Bodies.Count == 2 && both.ActorOf(0) == 7 && both.ActorOf(199) == 9 &&
            both.Actors.SequenceEqual([7, 9]) && Near(both.Corner(0, 1), Vector3.Transform(new(0, 0, .02f), left)) && Near(both.Corner(100, 1), Vector3.Transform(new(0, .2f, .02f), right)));
    }

    // --- a body with hands ---

    static readonly (string Name, string? Parent, Vector3 At)[] BodyBones =
    [
        ("n_root", null, Vector3.Zero), ("n_hara", "n_root", new(0, 1, 0)), ("j_kosi", "n_hara", new(0, 1, 0)),
        ("j_asi_a_l", "j_kosi", new(.1f, .95f, 0)), ("j_asi_b_l", "j_asi_a_l", new(.1f, .52f, .03f)), ("j_asi_c_l", "j_asi_b_l", new(.1f, .3f, .01f)), ("j_asi_d_l", "j_asi_c_l", new(.1f, .08f, 0)),
        ("j_asi_a_r", "j_kosi", new(-.1f, .95f, 0)), ("j_asi_b_r", "j_asi_a_r", new(-.1f, .52f, .03f)), ("j_asi_c_r", "j_asi_b_r", new(-.1f, .3f, .01f)), ("j_asi_d_r", "j_asi_c_r", new(-.1f, .08f, 0)),
        ("j_sebo_a", "n_hara", new(0, 1.05f, 0)), ("j_sebo_b", "j_sebo_a", new(0, 1.2f, 0)), ("j_sebo_c", "j_sebo_b", new(0, 1.35f, 0)), ("j_kubi", "j_sebo_c", new(0, 1.5f, 0)), ("j_kao", "j_kubi", new(0, 1.58f, 0)),
        ("j_sako_l", "j_sebo_c", new(.05f, 1.45f, 0)), ("j_ude_a_l", "j_sako_l", new(.18f, 1.45f, 0)), ("j_ude_b_l", "j_ude_a_l", new(.35f, 1.25f, -.03f)),
        ("j_te_l", "j_ude_b_l", new(.5f, 1.08f, .02f)), ("n_hte_l", "j_ude_b_l", new(.48f, 1.1f, .02f)),
        ("j_sako_r", "j_sebo_c", new(-.05f, 1.45f, 0)), ("j_ude_a_r", "j_sako_r", new(-.18f, 1.45f, 0)), ("j_ude_b_r", "j_ude_a_r", new(-.35f, 1.25f, -.03f)),
        ("j_te_r", "j_ude_b_r", new(-.5f, 1.08f, .02f)), ("n_hte_r", "j_ude_b_r", new(-.48f, 1.1f, .02f)),
    ];

    sealed record Doll(PoseRig Rig, MotionTransform[] Pose)
    {
        readonly Dictionary<string, int> index = MotionMath.Index(Rig);
        public int At(string bone) => index[bone];
        public Vector3 Place(string bone) => Pose[index[bone]].Position;
    }

    static readonly Doll Bare = Make(false), Whole = Make(true);

    /// <summary>
    /// Each hand hangs along its forearm with the palm facing in: four fingers of two bones and a tip, index toward the front, and a thumb. A hand
    /// bone's X runs along it and its Z is the palm's normal crossed with that, so a finger curls about -Z, inside the ranges as the game's are.
    /// </summary>
    static Doll Make(bool hands)
    {
        var bones = BodyBones.ToList();
        var frames = new Dictionary<string, (Vector3 Along, Vector3 Palm)>();
        // A leg bends forward and back about its bones' Z, as the game's does.
        foreach (string leg in new[] { "j_asi_a_l", "j_asi_b_l", "j_asi_c_l", "j_asi_a_r", "j_asi_b_r", "j_asi_c_r" })
            frames[leg] = (BodyBones.First(b => b.Parent == leg).At - BodyBones.First(b => b.Name == leg).At, Vector3.UnitZ);
        foreach (float sx in hands ? new[] { 1f, -1f } : [])
        {
            string side = sx > 0 ? "_l" : "_r";
            var wrist = new Vector3(.5f * sx, 1.08f, .02f);
            Vector3 d = Vector3.Normalize(wrist - new Vector3(.35f * sx, 1.25f, -.03f)), inward = new(-sx, 0, 0);
            var p = Vector3.Normalize(inward - Vector3.Dot(inward, d) * d);
            var a = Vector3.Normalize(Vector3.UnitZ - Vector3.Dot(Vector3.UnitZ, d) * d - Vector3.Dot(Vector3.UnitZ, p) * p);
            frames["j_te" + side] = (d, p);
            foreach (var (finger, across, length) in new[] { ("hito", .03f, .045f), ("naka", .01f, .05f), ("kusu", -.01f, .045f), ("ko", -.03f, .035f) })
            {
                var root = wrist + d * .085f + a * across;
                string[] names = [$"j_{finger}_a{side}", $"j_{finger}_b{side}", $"iv_{finger}_c{side}"];
                bones.AddRange([(names[0], "j_te" + side, root), (names[1], names[0], root + d * length), (names[2], names[1], root + d * (length + .025f))]);
                foreach (string name in names) frames[name] = (d, p);
            }
            Vector3 thumb = Vector3.Normalize(d + a * .8f), thumbRoot = wrist + d * .03f + a * .03f;
            bones.AddRange([("j_oya_a" + side, "j_te" + side, thumbRoot), ("j_oya_b" + side, "j_oya_a" + side, thumbRoot + thumb * .035f)]);
            frames["j_oya_a" + side] = frames["j_oya_b" + side] = (thumb, p);
        }
        int[] parents = [.. bones.Select(b => bones.FindIndex(o => o.Name == b.Parent))];
        var rest = new MotionTransform[bones.Count];
        for (int b = 0; b < rest.Length; b++)
        {
            int child = Array.IndexOf(parents, b);
            var turn = frames.TryGetValue(bones[b].Name, out var frame) ? Frame(frame.Along, frame.Palm)
                : child >= 0 && bones[child].At != bones[b].At ? PinSolver.Between(Vector3.UnitX, Vector3.Normalize(bones[child].At - bones[b].At))
                : parents[b] >= 0 ? rest[parents[b]].Rotation : Quaternion.Identity;
            rest[b] = At(bones[b].At, turn);
        }
        var rig = new PoseRig("made", [.. rest.Select((r, b) => new RigBone(bones[b].Name, (short)parents[b], parents[b] < 0 ? r : MotionMath.Relative(rest[parents[b]], r)))]);
        return new(rig, rig.RestModel());
    }

    static Quaternion Frame(Vector3 along, Vector3 palm)
    {
        Vector3 x = Vector3.Normalize(along), z = Vector3.Normalize(Vector3.Cross(palm, x)), y = Vector3.Cross(z, x);
        return Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(new(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, 0, 0, 0, 1)));
    }

    static void LimbsByBones()
    {
        var rig = Whole.Rig;
        string[] Limb(string bone) => [.. LimbBones.Names(rig, bone).Order(StringComparer.Ordinal)];
        Check("an arm is one from whichever of its bones", Limb("j_te_l").Length == 18 && Limb("j_te_l").SequenceEqual(Limb("j_ude_a_l")) && Limb("j_te_l").SequenceEqual(Limb("iv_ko_c_l")) &&
            Limb("j_te_l").All(b => b.EndsWith("_l")), string.Join(" ", Limb("j_te_l")));
        Check("a leg and the head with the neck too", Limb("j_asi_d_r").SequenceEqual(["j_asi_a_r", "j_asi_b_r", "j_asi_c_r", "j_asi_d_r"]) && Limb("j_kao").SequenceEqual(["j_kao", "j_kubi"]));
        var real = PosingTests.Read.Value.Idle;
        var names = LimbBones.Names(real.Rig, "j_asi_d_l");
        Check("on a real rig the skirt goes with the leg, and the shoulder pad with the arm", names.Contains("j_asi_e_l") && names.Contains("j_sk_b_a_l") && !names.Contains("j_asi_a_r") && !names.Contains("j_kosi") &&
            LimbBones.Names(real.Rig, "j_te_l") is var arm && arm.Contains("n_hkata_l") && arm.Contains("n_hte_l") && !arm.Contains("j_sako_l"));
    }

    // --- a body that follows its pose ---

    static string TorsoBone(Vector3 at) => at.Y < 1.05f ? "j_kosi" : at.Y < 1.2f ? "j_sebo_a" : at.Y < 1.35f ? "j_sebo_b" : "j_sebo_c";
    static readonly Vector3 HeadAt = new(0, 1.66f, .02f), PartnerAt = new(.6f, 1.3f, .6f);
    static readonly Shell OwnTorso = new(Torso, 0, TorsoBone);

    /// <summary>The torso on the back, the head on the head bone, and a partner's ball on a bone named as the posed actor's chest.</summary>
    static readonly Shell[] BodyShells = [OwnTorso, On(Ball(HeadAt, .1f), "j_kao"), On(Ball(PartnerAt, .15f), "j_sebo_c", 1)];

    static float Deepest(IArmObstacle body, Vector3 point, float radius, MotionTransform[] model) => Enumerable.Range(0, body.Parts).Max(part => body.Depth(part, point, radius, model));

    static MotionTransform[] Bent(Doll doll, string bone, Vector3 axis, float degrees)
    {
        var (local, model) = (MotionMath.LocalSpace(doll.Rig, doll.Pose), (MotionTransform[])doll.Pose.Clone());
        PinSolver.HoldTurn(doll.Rig, local, model, doll.At(bone), Quaternion.CreateFromAxisAngle(axis, degrees * MathF.PI / 180) * doll.Pose[doll.At(bone)].Rotation);
        return model;
    }

    static Vector3 Carried(Vector3 point, MotionTransform from, MotionTransform to) =>
        to.Position + Vector3.Transform(point - from.Position, Quaternion.Normalize(to.Rotation * Quaternion.Inverse(from.Rotation)));

    static PosedSurface Posed(ContactSurface surface, bool holdHead = true, Func<string, int>? boneOf = null, bool triangles = false) =>
        new(surface, Whole.Rig, Whole.Pose, ArmReachSolver.Chain(Whole.Rig, "j_te_l")!.Touched(holdHead), Own, boneOf, triangles);

    static void PartsRideTheirBones()
    {
        var posed = Posed(Here(BodyShells));
        string[] Rides(PosedSurface s) => [.. Enumerable.Range(1, s.Parts - 1).Select(p => Whole.Rig.Bones[s.Ride(p)].Name).Order(StringComparer.Ordinal)];
        Check("a body is a still part and one per bone the drag turns", posed.Ride(0) == -1 && Rides(posed).SequenceEqual(["j_kao", "j_sebo_a", "j_sebo_b", "j_sebo_c"]), string.Join(" ", Rides(posed)));
        Check("with the head let go it rides the chest", Rides(Posed(Here(BodyShells), false)).SequenceEqual(["j_sebo_a", "j_sebo_b", "j_sebo_c"]));
        var face = Here(OwnTorso, On(Ball(HeadAt, .1f), "j_f_face"));
        Check("a face's bone rides the head it hangs from, once told", Posed(face).Parts == 4 && Posed(face, boneOf: name => Whole.At(name == "j_f_face" ? "j_kao" : name)).Parts == 5);
    }

    static void SurfaceFollowsALean()
    {
        var posed = Posed(Here(BodyShells));
        int chest = Whole.At("j_sebo_c");
        var leaned = Bent(Whole, "j_sebo_b", Vector3.UnitX, 12);
        const float radius = .03f;
        // 1 cm inside the chest's front, 30 degrees up its top, away from the seam with the bone below.
        var onChest = new Vector3(0, 1.38f + .12f * .5f, .12f * .8660254f);
        var carried = Carried(onChest, Whole.Pose[chest], leaned[chest]);
        float before = Deepest(posed, onChest, radius, Whole.Pose), after = Deepest(posed, carried, radius, leaned), left = Deepest(posed, onChest, radius, leaned);
        Check("a ball 1 cm in the chest sinks its radius and that", MathF.Abs(before - radius - .01f) < .003f, Mm(before));
        Check("the chest's skin leans with the chest", MathF.Abs(after - before) < 1e-4f && MathF.Abs(left - before) > .005f, $"{Mm(before)}, {Mm(after)}, left where it was {Mm(left)}");
        foreach (var (point, what) in new[] { (new Vector3(0, 1, .12f), "the hips"), (PartnerAt - Vector3.UnitZ * .14f, "the partner") })
            Check($"{what} stay put", Deepest(posed, point, radius, Whole.Pose) is var still && still > radius && still == Deepest(posed, point, radius, leaned));
        var middle = new Vector3(0, 1.2f, 0);
        Check("the torso's middle is inside before and after", Deepest(posed, middle, radius, Whole.Pose) > radius && Deepest(posed, Carried(middle, Whole.Pose[chest], leaned[chest]), radius, leaned) > radius);
        Check("well in front is outside", Deepest(posed, new(0, 1.2f, .5f), radius, leaned) <= 0);
    }

    static void UnmovedPoseReadsAsTheStaticSurface()
    {
        var flat = Here(BodyShells);
        // How far a point lies outside the shapes themselves.
        static float Truth(Vector3 p) => MathF.Min(Vector3.Distance(p, new(0, Math.Clamp(p.Y, .98f, 1.38f), 0)) - .13f, MathF.Min(Vector3.Distance(p, HeadAt) - .1f, Vector3.Distance(p, PartnerAt) - .15f));
        const float radius = .03f, edge = PosedSurface.Margin;
        foreach (var (triangles, tolerance, what) in new[] { (true, 1e-4f, "its triangles"), (false, .005f, "its stand-in") })
        {
            var posed = Posed(flat, triangles: triangles);
            var random = new Random(11);
            int touching = 0, deep = 0, wrong = 0;
            float worst = 0;
            for (int i = 0; i < 600; i++)
            {
                var point = new Vector3(Between(random, -.25f, .25f), Between(random, .8f, 1.8f), Between(random, -.25f, .25f));
                float mine = Deepest(posed, point, radius, Whole.Pose), theirs = flat.Depth(0, point, radius, Whole.Pose), truth = Truth(point);
                // Under the surface a part's edge near a seam can read deeper than the closest spot, never shallower.
                if (theirs > radius && theirs < 2 * radius + edge - 1e-4f) wrong += mine >= theirs - tolerance ? 0 : 1;
                else if (theirs > -edge + 1e-4f && theirs <= radius) (touching, worst) = (touching + 1, MathF.Max(worst, MathF.Abs(mine - theirs)));
                // Past the searches' reach the shapes themselves tell.
                else if (truth < -(radius + edge) - .01f) (deep, wrong) = (deep + 1, wrong + (mine > radius ? 0 : 1));
                else if (truth > radius + edge + .002f) wrong += mine <= 0 ? 0 : 1;
            }
            Check($"where nothing moved, {what} read as the surface", touching > 30 && deep > 10 && wrong == 0 && worst < tolerance, $"{touching} touching, {Mm(worst)} off at worst; {deep} deep; {wrong} wrong");
        }
    }

    static Shell[] Limbs(MotionTransform[] pose, Doll doll, int actor = 0)
    {
        Shell Bone(string from, string to, float radius) => On(Capsule(pose[doll.At(from)].Position, pose[doll.At(to)].Position, radius), from, actor);
        return [.. new[] { "_l", "_r" }.SelectMany(s => new[] { Bone("j_ude_a" + s, "j_ude_b" + s, .04f), Bone("j_ude_b" + s, "j_te" + s, .03f), Bone("j_asi_a" + s, "j_asi_b" + s, .07f), Bone("j_asi_b" + s, "j_asi_d" + s, .045f) })];
    }

    static void LimbLeftOut()
    {
        var rig = Whole.Rig;
        // The partner has limbs of the same bones, which stay.
        var partner = Limbs(Whole.Pose, Whole, 1).Select(s => s with { Mesh = s.Mesh.Moved(Matrix4x4.CreateTranslation(0, 0, .5f)) });
        Shell[] all = [.. BodyShells, .. Limbs(Whole.Pose, Whole), .. partner];
        foreach (string bone in new[] { "j_te_l", "j_asi_d_r", "j_kao" })
        {
            var limb = LimbBones.Names(rig, bone);
            var turned = new[] { "j_sebo_b", "j_sebo_c" }.Select(Whole.At).ToArray();
            var asked = new PosedSurface(Here(all), rig, Whole.Pose, turned, Own, limb: LimbBones.Of(rig, bone));
            var without = new PosedSurface(Here([.. all.Where(s => s.Actor == 1 || !limb.Contains(s.Bone!(s.Mesh.Positions[0])))]), rig, Whole.Pose, turned, Own);
            var kept = new PosedSurface(Here(all), rig, Whole.Pose, turned, Own);
            var random = new Random(3);
            var leaned = Bent(Whole, "j_sebo_b", Vector3.UnitX, 8);
            var points = Enumerable.Range(0, 2000).Select(_ => new Vector3(Between(random, -.5f, .5f), Between(random, .1f, 1.75f), Between(random, -.15f, .65f))).ToArray();
            float apart = points.Max(p => MathF.Abs(Deepest(asked, p, .04f, leaned) - Deepest(without, p, .04f, leaned)));
            int told = points.Count(p => MathF.Abs(Deepest(asked, p, .04f, leaned) - Deepest(kept, p, .04f, leaned)) > .001f);
            Check($"asked about {bone}, a body is as if built without that limb, and the partner whole", apart < 1e-6f && told > 5, $"{Mm(apart)} apart, {told} points differ with it");
        }
    }

    static void CreaseReadsOutside()
    {
        // A wedge 20 degrees sharp whose sides share no corners. Past its edge one of them always faces away from the ball.
        var (sin, cos) = MathF.SinCos(MathF.PI / 18);
        var edge = new Vector3(-.2f, 1.2f, .2f);
        Mesh over = Sheet(edge, new Vector3(0, sin, -cos) * .02f, Vector3.UnitX * .02f, 10, 20, new(0, cos, sin)), under = Sheet(edge, Vector3.UnitX * .02f, new Vector3(0, -sin, -cos) * .02f, 20, 10, new(0, -cos, sin));
        var posed = Posed(Here(new Shell(over), new Shell(under)), triangles: true);
        float worst = 0;
        for (int tilt = -60; tilt <= 60; tilt += 5)
        {
            var (y, z) = MathF.SinCos(tilt * MathF.PI / 180);
            worst = MathF.Max(worst, MathF.Abs(Deepest(posed, edge + new Vector3(.21f, y * .04f, z * .04f), .05f, Whole.Pose) - .01f));
        }
        Check("a ball past a sharp edge is outside, whichever side is found", worst < 1e-4f, Mm(worst));
    }

    static void SidesOfThinAndTurnedShapes()
    {
        // As thick as a finger, its triangles as the made shapes have them and the other way round: the normals tell which way a body is wound.
        var (from, to) = (new Vector3(0, 1, 0), new Vector3(.03f, 1.06f, .01f));
        var finger = Capsule(from, to, .008f);
        var turned = finger with { Triangles = [.. finger.Triangles.Chunk(3).SelectMany(t => t.Reverse())] };
        foreach (var (mesh, what) in new[] { (finger, "a finger"), (turned, "a finger wound the other way") })
        {
            var surface = Here(new Shell(mesh));
            var random = new Random(6);
            int asked = 0, wrong = 0;
            for (int i = 0; i < 2000; i++)
            {
                var at = Vector3.Lerp(from, to, random.NextSingle()) + Any(random, .03f);
                float truth = ReachCapsules.Distance(at, from, to) - .008f;
                if (MathF.Abs(truth) < .0005f) continue;
                asked++;
                if (truth > 0 != surface.Signed(at, .1f) > 0) wrong++;
            }
            Check($"round {what} every point is on its side", asked > 1500 && wrong == 0, $"{wrong} of {asked} wrong");
        }
    }

    static void HolesReadSmoothly()
    {
        // The torso cut off at the waist: down through the hole out of its middle, and out of it beside the rim.
        var cut = Surface(new Shell(Torso, 0, at => at.Y < 1.1f ? "a" : "b")).Without(Own, [true, false]);
        var surface = new ContactSurface(cut, Matrix4x4.Identity);
        foreach (float x in new[] { 0, .06f, .11f })
        {
            float jump = 0, last = float.NaN, first = 0;
            for (int i = 0; i <= 400; i++)
            {
                float now = surface.Signed(new(x, 1.3f - i * .001f, 0), .3f);
                if (i == 0) first = now; else jump = MathF.Max(jump, MathF.Abs(now - last));
                last = now;
            }
            Check($"through the hole a limb left, {x * 100:F0} cm off its middle, inside goes over into outside without a jump", first < -.01f && last > .15f && jump < .02f, $"{Mm(first)} to {Mm(last)}, {Mm(jump)} at most in a millimetre");
        }
    }

    static void LinedClothKeepsTheBodyInside()
    {
        // A cloth 1 cm off the torso with its lining, the same triangles turned round, open at both ends.
        var cloth = Rings(Vector3.UnitY, [.. Enumerable.Range(0, 20).Select(i => (new Vector3(0, .95f + i * .02f, 0), 0f, 1f))], .14f);
        var lining = new Mesh(cloth.Positions, [.. cloth.Normals.Select(n => -n)], [.. cloth.Triangles.Chunk(3).SelectMany(t => t.Reverse())]);
        var surface = Here(new Shell(Torso), new Shell(cloth), new Shell(lining));
        Check("under a lined cloth the body is still inside, and in front of it is outside", surface.Signed(new(0, 1.2f, 0), .3f) < -.1f && surface.Signed(new(0, 1.2f, .11f), .1f) < -.01f &&
            MathF.Abs(surface.Signed(new(0, 1.2f, .16f), .1f) - .02f) < .001f, $"{Mm(surface.Signed(new(0, 1.2f, .11f), .1f))}, {Mm(surface.Signed(new(0, 1.2f, .16f), .1f))}");
    }

    static void BodyCarriedWhole()
    {
        // A hip drag takes the whole body along: everywhere it reads as it did where it began, deep inside and far from where it stood too.
        int root = Whole.At("n_hara");
        int[] turned = [.. Enumerable.Range(0, Whole.Rig.Bones.Length).Where(b => b == root || PinChains.IsBelow(Whole.Rig, b, root))];
        var posed = new PosedSurface(Here(BodyShells[..2]), Whole.Rig, Whole.Pose, turned, Own, triangles: true);
        var by = new Vector3(.25f, -.1f, -.1f);
        MotionTransform[] moved = [.. Whole.Pose.Select((bone, b) => turned.Contains(b) ? bone with { Position = bone.Position + by } : bone)];
        var random = new Random(12);
        float worst = 0;
        int inside = 0;
        for (int i = 0; i < 1000; i++)
        {
            var at = new Vector3(Between(random, -.25f, .25f), Between(random, .8f, 1.8f), Between(random, -.25f, .25f));
            float was = Deepest(posed, at, .03f, Whole.Pose);
            worst = MathF.Max(worst, MathF.Abs(was - Deepest(posed, at + by, .03f, moved)));
            if (was > .03f) inside++;
        }
        Check("a body carried away whole reads the same there", worst < 1e-4f && inside > 100, $"{Mm(worst)} apart, {inside} of 1000 inside");
    }

    static void OwnHipCountsLess()
    {
        var shells = new[] { OwnTorso, On(Capsule(Whole.Place("j_asi_a_l"), Whole.Place("j_asi_b_l"), .07f), "j_asi_a_l") };
        var posed = new PosedSurface(Here(shells), Whole.Rig, Whole.Pose, PinSolver.Limb(Whole.Rig, "j_asi_d_l").Chain.Bones, Own, triangles: true, limb: LimbBones.Of(Whole.Rig, "j_asi_d_l"));
        const float radius = .06f;
        Vector3 hip = new(0, .97f, .15f), belly = new(0, 1.12f, .15f), chest = new(0, 1.28f, .15f), deep = new(0, .97f, .06f);
        float At(Vector3 p, float root) => ((IArmObstacle)posed).Depth(0, p, radius, root, Whole.Pose);
        Check("a leg's thickness counts by the skin of its hips and belly as much as asked, by the chest's wholly", MathF.Abs(At(hip, radius) - .04f) < .001f && MathF.Abs(At(hip, radius / 2) - .01f) < .001f && At(hip, 0) < 0 &&
            MathF.Abs(At(belly, radius / 2) - .01f) < .001f && MathF.Abs(At(chest, 0) - .04f) < .001f && At(chest, 0) == At(chest, radius), $"{Mm(At(hip, radius))}, {Mm(At(hip, radius / 2))}, {Mm(At(hip, 0))}; {Mm(At(belly, radius / 2))}; {Mm(At(chest, 0))}");
        Check("its middle in the hips counts all the same", At(deep, 0) > .05f, Mm(At(deep, 0)));
    }

    // --- the whole arm against it ---

    /// <summary>How deep, at worst, the arm's balls sink in a pose, as the solve samples the arm.</summary>
    static float Sunk(IArmObstacle mesh, MotionTransform[] pose)
    {
        var arm = ArmReachSolver.Chain(Whole.Rig, "j_te_l")!;
        return new[] { (arm.Upper, arm.Forearm, .5f), (arm.Upper, arm.Forearm, 1), (arm.Forearm, arm.Hand, .25f), (arm.Forearm, arm.Hand, .5f) }
            .Max(s => Deepest(mesh, Vector3.Lerp(pose[s.Item1].Position, pose[s.Item2].Position, s.Item3), arm.Body!.Arm, pose));
    }

    static void CrossBodyArmStaysOut()
    {
        var mesh = Posed(Here(BodyShells));
        int hand = Whole.At("j_te_l");
        ContactArm limb = ContactArm.Limb(Whole.Rig, "j_te_l")!, capsules = ContactArm.Whole(Whole.Rig, "j_te_l")!, surface = ContactArm.Whole(Whole.Rig, "j_te_l")!;
        surface.Obstacle = mesh;
        // Aims across the chest, a centimetre clear of it, that the plain drag reaches with its forearm through it.
        var aims = new List<Vector3>();
        for (float x = .05f; x >= -.2f; x -= .05f)
            for (float z = .12f; z <= .24f; z += .03f)
                for (float y = 1.15f; y <= 1.4f; y += .05f)
                {
                    var aim = new Vector3(x, y, z);
                    var plain = limb.MoveTo(Whole.Pose, aim, 0);
                    if (Near(plain[hand].Position, aim, 1e-3f) && Sunk(mesh, plain) > .01f && Deepest(mesh, aim, .01f, Whole.Pose) <= 0) aims.Add(aim);
                }
        var solved = aims.Take(8).Select(aim => (Aim: aim, Capsules: capsules.MoveTo(Whole.Pose, aim, 0), Surface: surface.MoveTo(Whole.Pose, aim, 0))).ToArray();
        float start = Sunk(mesh, Whole.Pose), byCapsules = solved.Max(s => Sunk(mesh, s.Capsules)), bySurface = solved.Max(s => Sunk(mesh, s.Surface)), miss = solved.Max(s => Vector3.Distance(s.Surface[hand].Position, s.Aim));
        Check("an arm across the chest stays out of its skin", aims.Count > 0 && bySurface <= MathF.Max(start, 0) + .002f && bySurface <= byCapsules + 1e-3f && miss < 1e-3f,
            $"{aims.Count} aims, {Mm(bySurface)} in, {Mm(byCapsules)} against capsules, miss {Mm(miss)}");
        var near = surface.MoveTo(Whole.Pose, new(.45f, 1.15f, .2f), 0);
        Check("an aim the arm reaches leaves the back and the clavicle", surface.Stage == ArmStage.Limb && new[] { "j_sebo_a", "j_sebo_b", "j_sebo_c", "j_sako_l" }.All(b => near[Whole.At(b)] == Whole.Pose[Whole.At(b)]));
        var far = surface.MoveTo(Whole.Pose, new(.05f, 1.35f, .62f), 0);
        Check("past reach the back leans, its skin too, and the arm stays out", surface.Stage == ArmStage.Back && Sunk(mesh, far) <= MathF.Max(0, start) + .002f, Mm(Sunk(mesh, far)));
    }

    static void ExactIsTheTriangles()
    {
        IArmObstacle quick = Posed(Here(BodyShells)), triangles = Posed(Here(BodyShells), triangles: true);
        var leaned = Bent(Whole, "j_sebo_a", Vector3.UnitX, 12);
        var random = new Random(31);
        int inside = 0, differ = 0;
        for (int i = 0; i < 2000; i++)
        {
            var at = new Vector3(Between(random, -.25f, .8f), Between(random, .8f, 1.8f), Between(random, -.25f, .8f));
            for (int part = 0; part < triangles.Parts; part++)
            {
                float depth = triangles.Depth(part, at, .03f, leaned);
                if (depth > 0) inside++;
                if (quick.Exact.Depth(part, at, .03f, leaned) != depth) differ++;
            }
        }
        Check("a body with a stand-in asked exactly is its triangles", quick.Exact.Parts == triangles.Parts && ReferenceEquals(triangles.Exact, triangles) && differ == 0 && inside > 100, $"{differ} differ, {inside} inside");
    }

    static readonly string[] ArmJoints = ["j_sebo_a", "j_sebo_b", "j_sebo_c", "j_sako_l", "j_ude_a_l", "j_ude_b_l"];

    /// <summary>The most any of the arm's and the back's joints turns between two poses, in degrees.</summary>
    static float MostTurned(MotionTransform[] a, MotionTransform[] b)
    {
        var (from, to) = (MotionMath.LocalSpace(Whole.Rig, a), MotionMath.LocalSpace(Whole.Rig, b));
        return ArmJoints.Max(joint => Degrees(from[Whole.At(joint)].Rotation, to[Whole.At(joint)].Rotation));
    }

    static void ArmRoundABodyInSmallSteps()
    {
        var mesh = Posed(Here(BodyShells));
        var (rig, start) = (Whole.Rig, MotionMath.LocalSpace(Whole.Rig, Whole.Pose));
        int hand = Whole.At("j_te_l"), upper = Whole.At("j_ude_a_l");
        var range = JointLimits.For(rig, upper)!.Value;
        var rest = rig.Bones[upper].Reference.Rotation;
        float began = MathF.Max(0, Sunk(mesh.Exact, Whole.Pose));
        // Round the torso with the elbow pushed out of it, into it with the hand's aim inside, and down past it with the arm nearly straight. The solve before
        // ArmOut turned a joint by 14, 175, 16 and 137 degrees in one of these steps, and left the arm 6, 22, 6 and 70 mm in.
        foreach (var (name, from, to) in new (string, Vector3, Vector3)[]
        {
            ("across the chest", new(.25f, 1.25f, .2f), new(-.2f, 1.25f, .2f)), ("across the belly", new(.3f, 1.08f, .19f), new(-.15f, 1.1f, .19f)),
            ("into the side", new(.4f, 1.1f, .02f), new(.05f, 1.1f, .02f)), ("down the side, nearly straight", new(.3f, .975f, .02f), new(.02f, .99f, .06f)),
        })
        {
            const int steps = 3000;
            var drag = ContactArm.Whole(rig, "j_te_l")!;
            drag.Obstacle = mesh;
            float turn = 0, deepest = 0, plain = 0, past = 0, off = 0;
            int touched = 0;
            MotionTransform[]? last = null;
            var limb = ContactArm.Limb(rig, "j_te_l")!;
            for (int i = 0; i <= steps; i++)
            {
                var aim = Vector3.Lerp(from, to, i / (float)steps);
                var pose = drag.MoveTo(Whole.Pose, aim, 0);
                drag.Keep();
                if (last != null) turn = MathF.Max(turn, MostTurned(last, pose));
                last = pose;
                if (i % 20 != 0) continue;
                float without = Sunk(mesh.Exact, limb.MoveTo(Whole.Pose, aim, 0));
                if (without > began + .001f) touched++;
                (plain, deepest) = (MathF.Max(plain, without), MathF.Max(deepest, Sunk(mesh.Exact, pose)));
                past = MathF.Max(past, JointLimits.Excess(range, JointLimits.Angles(rest, MotionMath.LocalSpace(rig, pose)[upper].Rotation), JointLimits.Angles(rest, start[upper].Rotation)));
                off = MathF.Max(off, Vector3.Distance(pose[hand].Position, aim));
            }
            Check($"an arm {name} in {Mm(Vector3.Distance(from, to) / steps)} steps: no jump, not deep, in range", turn < 6 && touched > 20 && deepest <= began + .004f && past < .01f,
                $"{turn:F2} degrees a step, {touched} touching, {Mm(deepest)} in ({Mm(plain)} by its limb alone), {past:F3} past its range, {Mm(off)} off its aim");
        }
    }

    /// <summary>A ball in the way of an arm.</summary>
    sealed class Bump(Vector3 at, float size) : IArmObstacle
    {
        public Vector3 Centre => at;
        public int Parts => 1;
        public float Depth(int part, Vector3 point, float radius, ReadOnlySpan<MotionTransform> model) => size + radius - Vector3.Distance(point, at);
    }

    static void ArmKeepsItsWay()
    {
        // A ball where the elbow would be: the arm passes it on one side or the other, and the aim moving across is what tips it.
        int elbow = Whole.At("j_ude_b_l");
        Vector3 middle = new(.3f, 1.3f, .38f);
        var bump = new Bump(ContactArm.Limb(Whole.Rig, "j_te_l")!.MoveTo(Whole.Pose, middle, 0)[elbow].Position, .05f);
        ContactArm New() => ContactArm.Whole(Whole.Rig, "j_te_l")! is var arm && (arm.Obstacle = bump) != null ? arm : null!;
        // Where a solve that stands alone changes sides, along the line across.
        var across = Vector3.Normalize(Vector3.Cross(middle - Whole.Place("j_ude_a_l"), bump.Centre - Whole.Place("j_ude_a_l")));
        ContactArm alone = New(), drag = New();
        var (jump, at) = (0f, middle);
        MotionTransform[]? last = null;
        for (int i = -400; i <= 400; i++)
        {
            var aim = middle + across * i * .0001f;
            var pose = alone.MoveTo(Whole.Pose, aim, 0);
            if (last != null && MostTurned(last, pose) is var turned && turned > jump) (jump, at) = (turned, aim);
            last = pose;
        }
        // The aim shaking a millimetre about that place.
        int Changes(ContactArm arm, bool keep)
        {
            int changes = 0;
            MotionTransform[]? before = null;
            for (int i = 0; i < 100; i++)
            {
                var pose = arm.MoveTo(Whole.Pose, at + across * (i % 2 == 0 ? .001f : -.001f), 0);
                if (keep) arm.Keep();
                if (before != null && MostTurned(before, pose) > jump / 2) changes++;
                before = pose;
            }
            return changes;
        }
        int without = Changes(alone, false), with = Changes(drag, true);
        Check("an aim shaking where two ways round a body cost the same: the arm keeps to one", jump > 10 && without > 50 && with <= 1, $"{jump:F1} degrees apart, {without} changes alone, {with} kept");
        // Solves in between, thrown away, change nothing until one is kept.
        var first = drag.MoveTo(Whole.Pose, at, 0);
        for (int i = -5; i <= 5; i++) drag.MoveTo(Whole.Pose, middle + across * i * .02f, 0);
        Check("solves not kept leave the next answer as it was", drag.MoveTo(Whole.Pose, at, 0).SequenceEqual(first));
        // Far to the other side the other way costs clearly less: it goes over, once.
        int over = 0;
        last = first;
        for (int i = 0; i <= 2000; i++)
        {
            var pose = drag.MoveTo(Whole.Pose, middle + across * .00008f * i * (Side(first) > 0 ? -1 : 1), 0);
            drag.Keep();
            if (MathF.Sign(Side(pose)) != MathF.Sign(Side(last))) over++;
            last = pose;
        }
        Check("dragged on it goes over at most once", over <= 1, $"{over}");

        float Side(MotionTransform[] pose) => Vector3.Dot(pose[elbow].Position - bump.Centre, across);
    }

    /// <summary>No body at all.</summary>
    sealed class Nothing : IArmObstacle
    {
        public int Parts => 0;
        public float Depth(int part, Vector3 point, float radius, ReadOnlySpan<MotionTransform> model) => 0;
    }

    static void NothingNearChangesNoBit()
    {
        ContactArm alone = ContactArm.Whole(Whole.Rig, "j_te_l")!, beside = ContactArm.Whole(Whole.Rig, "j_te_l")!;
        (alone.Obstacle, beside.Obstacle) = (new Nothing(), Posed(Here(BodyShells)));
        int differ = 0, helped = 0;
        for (int i = 0; i <= 500; i++)
        {
            var aim = Vector3.Lerp(new(.5f, 1.1f, .02f), new(.85f, 1.5f, .05f), i / 500f);
            var pose = beside.MoveTo(Whole.Pose, aim, 0);
            beside.Keep();
            if (!pose.SequenceEqual(alone.MoveTo(Whole.Pose, aim, 0))) differ++;
            if (beside.Stage >= ArmStage.Clavicle) helped++;
        }
        Check("a drag that touches nothing is to the bit the one with no body", differ == 0 && helped > 50, $"{differ} differ, {helped} with the clavicle or the back");
    }

    static void HairLeftOut()
    {
        var hair = Capsule(new(0, .98f, 0), new(0, 1.38f, 0), .17f);
        foreach (bool triangles in new[] { false, true })
        {
            PosedSurface with = Posed(Here(OwnTorso, new Shell(hair, 0, TorsoBone, true)), triangles: triangles), without = Posed(Here(OwnTorso), triangles: triangles);
            float worst = new Vector3[] { new(0, 1.2f, .15f), new(0, 1.2f, .16f), new(.1f, 1.1f, .1f), new(0, 1.2f, .05f) }.Max(p => MathF.Abs(Deepest(with, p, .03f, Whole.Pose) - Deepest(without, p, .03f, Whole.Pose)));
            Check($"an arm passes through hair, the skin under it counts ({(triangles ? "triangles" : "stand-in")})", with.Parts == without.Parts && worst < 1e-5f, Mm(worst));
        }
        var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
        var centre = palm.CentreOf(Whole.Pose[palm.Hand]);
        var shell = On(Ball(centre, .06f), "j_kao", hair: true);
        Check("a palm deep in hair is in no body", HandDepth.Of(palm, Whole.Pose, Here(shell)) is { Depth: < 0, Actor: -1 });
        Check("under the hair the skin's depth counts", MathF.Abs(HandDepth.Of(palm, Whole.Pose, Here(shell, On(Ball(centre, .03f), "j_kao"))).Depth - .03f) < .001f);
        var at = centre + new Vector3(0, 0, .06f);
        Check("a hand may still land on hair", Surface(shell).Closest(at, .01f) != null && Surface(shell).ClosestSkin(at, .01f) == null);
        // A strand beside the picked skin has two sides. Passing behind it must not open the thumb.
        var chest = Here(OwnTorso);
        var settled = OnChestWith(chest).Pose;
        var tip = PalmRig.Points(palm.Fingers.Chains[0], settled)[^1];
        var over = chest.Closest(tip, .05f)!.Value.Normal;
        var strand = On(Ball(tip + over * .007f, .012f), "j_kao", hair: true);
        var covered = OnChestWith(Here(OwnTorso, strand));
        Check("a thumb resting on the chest stays there under a strand of hair",
            covered.Result.Touching.Contains("thumb") && Near(tip, PalmRig.Points(palm.Fingers.Chains[0], covered.Pose)[^1]));
        var overChest = Here(OwnTorso, new Shell(hair, 0, TorsoBone, true));
        var nearHair = new Vector3(0, 1.25f, .17f);
        Check("a drag reaches skin under hair while a direct pick still takes the hair",
            overChest.ClosestForDrag(nearHair, .06f) is { Hair: false } && overChest.At(nearHair) is { Hair: true });
    }

    static readonly Matrix4x4 FarOut = Matrix4x4.CreateScale(.85f) * Matrix4x4.CreateRotationY(.7f) * Matrix4x4.CreateTranslation(310, 12, -295);

    static ContactSurface Out(params Shell[] shells) => new(Surface([.. shells.Select(s => s with { Mesh = s.Mesh.Moved(FarOut), Bone = s.Bone == null ? null : Back(s.Bone) })]), FarOut);

    // A rule for places in the model, asked with places in the world.
    static Func<Vector3, string> Back(Func<Vector3, string> bone)
    {
        Matrix4x4.Invert(FarOut, out var back);
        return at => bone(Vector3.Transform(at, back));
    }

    static void ScaledTurnedFarWorld()
    {
        // The rule by height is told apart by a hair's breadth on the rings themselves, so it sits between them here.
        static string Between5(Vector3 at) => TorsoBone(at + new Vector3(0, .003f, 0));
        Shell[] shells = [new(Torso, 0, Between5), On(Ball(HeadAt, .1f), "j_kao")];
        var leaned = Bent(Whole, "j_sebo_b", Vector3.UnitX, 12);
        foreach (var (triangles, tolerance) in new[] { (true, 1e-3f), (false, .006f) })
        {
            PosedSurface home = Posed(Here(shells), triangles: triangles), away = Posed(Out(shells), triangles: triangles);
            var random = new Random(5);
            int count = 0;
            float worst = 0;
            for (int i = 0; i < 400; i++)
            {
                var point = new Vector3(Between(random, -.2f, .2f), Between(random, .9f, 1.5f), Between(random, -.2f, .2f));
                float x = Deepest(home, point, .03f, leaned), y = Deepest(away, point, .03f, leaned);
                // The margin is world metres, so what lies past it, outside or deep in, differs; where the ball touches nothing does.
                if (x <= 0 && y <= 0 || x > .064f || y > .064f) continue;
                (count, worst) = (count + 1, MathF.Max(worst, MathF.Abs(x - y)));
            }
            Check($"at 0.85, turned and 400 m out a leaned body reads as at home ({(triangles ? "triangles" : "stand-in")})", count > 40 && worst < tolerance, $"{count} points, {Mm(worst)}");
        }
        var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
        var centre = palm.CentreOf(Whole.Pose[palm.Hand]);
        var (depth, actor, at) = HandDepth.Of(palm, Whole.Pose, Out(On(Ball(centre, .03f), "j_sebo_c", 1)));
        Check("a hand's depth is in the world's metres, its palm in the world", actor == Partner && MathF.Abs(depth - .03f * .85f) < .001f && Near(at, Vector3.Transform(centre, FarOut), 1e-3f), Mm(depth));
    }

    /// <summary>
    /// The real rig's body made of capsules, sized as a Miqo'te's: the torso on the back bones by height, the hips and both thighs still. A hanging
    /// hand rests against its thigh.
    /// </summary>
    static PosedSurface Miqote(PosingTests.Figure body)
    {
        (string Bone, float Y)[] heights = [.. new[] { "j_sebo_a", "j_sebo_b", "j_sebo_c" }.Select(b => (b, body.Place(b).Y))];
        string Back(Vector3 at) => heights.LastOrDefault(h => at.Y >= h.Y).Bone ?? "j_kosi";
        Mesh Bone(string from, string to, float radius) => Capsule(body.Place(from), body.Place(to), radius);
        var surface = Here(new(Bone("j_kosi", "j_sebo_c", .1f), 0, Back), On(Bone("j_asi_a_l", "j_asi_a_r", .085f), "j_kosi"), On(Bone("j_asi_a_r", "j_asi_b_r", .075f), "j_kosi"),
            On(Bone("j_asi_a_l", "j_asi_b_l", .075f), "j_kosi"));
        return new(surface, body.Rig, body.Pose, body.Arm("j_te_r").Touched(true), Own);
    }

    static void HangingArmAgainstTheSurface()
    {
        var body = PosingTests.Hanging.Value;
        var skin = Miqote(body);
        foreach (var (name, direction) in new[] { ("forward", Vector3.UnitZ), ("sideways", -Vector3.UnitX), ("up", Vector3.UnitY) })
        {
            var coarse = PosingTests.Along(body, direction, .0295f, 16, obstacle: skin);
            float back = PosingTests.Held.Max(coarse.GaveBack);
            Check($"real rig, a hanging arm {name} past its hip in 2.95 cm steps: no spike, little given back", PosingTests.Held.All(j => coarse.Spikes(j) == 0) && back < 1.5f && coarse.WorstWithin <= .001f,
                $"at most {coarse.MostOf(PosingTests.Held):F2} a step, {back:F2} back, {Mm(coarse.WorstWithin)}");
            var fine = PosingTests.Along(body, direction, .0005f, 320, obstacle: skin);
            back = PosingTests.Held.Max(fine.GaveBack);
            Check($"real rig, a hanging arm {name} in 0.5 mm steps: under 1 degree a step", fine.MostOf(PosingTests.Held) < 1 && back < 1.5f && fine.WorstWithin <= .001f, $"{fine.MostOf(PosingTests.Held):F2}, {back:F2} back");
            // Where the swing lets go of the hip, about 10 cm forward, the upper arm still turns up to 1.2 degrees in one 0.05 mm step: not held there. 3.5 cm
            // forward the hip is grazed: the least swing that is out, by brute force, itself goes up to 0.74 degrees further a step.
            foreach (float from in name == "forward" ? new[] { 0, .09f } : [0])
            {
                var held = from > 0 ? PosingTests.Held : Enumerable.Range(0, PosingTests.Joints.Length).ToArray();
                var finer = PosingTests.Along(body, direction, .00005f, from > 0 ? 400 : 800, from, skin);
                Check($"real rig, a hanging arm {name} in 0.05 mm steps from {from * 100:F0} cm: no jitter", finer.MostOf(held) < (name == "forward" && from == 0 ? .9f : .5f) && finer.WorstWithin <= .001f, $"{finer.MostOf(held):F2}");
            }
        }
    }

    // --- a hand in a body ---

    static void DepthOfAHand()
    {
        var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
        var centre = palm.CentreOf(Whole.Pose[palm.Hand]);
        foreach (float radius in new[] { .01f, .03f, .05f })
            Check($"a palm in the middle of a ball of {radius * 100:F0} cm is that deep", HandDepth.Of(palm, Whole.Pose, Here(On(Ball(centre, radius), "j_sebo_c"))) is var (depth, actor, at) &&
                MathF.Abs(depth - radius) < .001f && actor == Own && Near(at, centre), $"{Mm(HandDepth.Of(palm, Whole.Pose, Here(On(Ball(centre, radius), "j_sebo_c"))).Depth)}");
        var tip = PalmRig.Points(palm.Fingers.Chains.First(c => c.Finger == HandFinger.Index), Whole.Pose)[^1];
        Check("a fingertip counts as the palm does", MathF.Abs(HandDepth.Of(palm, Whole.Pose, Here(On(Ball(tip, .025f), "j_sebo_c"))).Depth - .025f) < .002f);
        foreach (var (chain, part, what) in new[] { (0, 5, "a thumb's knuckle"), (0, 2, "a thumb between its joints"), (2, 5, "a finger's knuckle"), (2, 8, "a finger between its joints") })
        {
            var at = PalmRig.Parts(palm.Fingers.Chains[chain], Whole.Pose)[part];
            foreach (var surface in new[] { Here(On(Ball(at, .025f), "j_sebo_c", 1)), Out(On(Ball(at, .025f), "j_sebo_c", 1)) })
                Check($"{what} counts too, at {surface.Scale:F2}", HandDepth.Of(palm, Whole.Pose, surface) is { Actor: Partner } found && MathF.Abs(found.Depth - .025f * surface.Scale) < .002f, Mm(HandDepth.Of(palm, Whole.Pose, surface).Depth));
        }
        Check("deep in a partner, the ray names them", HandDepth.Of(palm, Whole.Pose, Here(On(Ball(centre, .14f), "j_sebo_c", 1))) is { Actor: Partner, Depth: > .04f });
    }

    static void PalmFromBones()
    {
        foreach (var (hand, sx) in new[] { ("j_te_l", 1), ("j_te_r", -1) })
        {
            var palm = PalmRig.For(Whole.Rig, hand)!;
            var at = Whole.Pose[palm.Hand];
            var mean = new[] { "hito", "naka", "kusu", "ko" }.Aggregate(Vector3.Zero, (sum, f) => sum + Whole.Place($"j_{f}_a{hand[^2..]}") / 4);
            Check($"{hand}'s palm faces the body, its middle between the wrist and the fingers", palm.NormalOf(at.Rotation).X * sx < -.5f && Near(palm.CentreOf(at), at.Position + PalmRig.CentreShare * (mean - at.Position)) &&
                palm.Forearm == Whole.At("j_ude_b" + hand[^2..]) && palm.Upper == Whole.At("j_ude_a" + hand[^2..]) && palm.Helper == Whole.At("n_hte" + hand[^2..]) && ReferenceEquals(palm, PalmRig.For(Whole.Rig, hand)));
        }
        Check("a hand without fingers and a foot have no palm", PalmRig.For(Bare.Rig, "j_te_l") == null && PalmRig.For(Whole.Rig, "j_asi_d_l") == null);
    }

    // --- a palm settling ---

    static readonly Vector3 OnChest = new(.06f, 1.25f, .145f);

    static (HandContactDrag Contact, ContactArm Drag) Contact(string hand, ContactSurface? surface, bool whole = false, Func<int, bool>? locked = null)
    {
        var limb = ContactArm.Limb(Whole.Rig, hand)!;
        var drag = whole ? ContactArm.Whole(Whole.Rig, hand)! : limb;
        var contact = HandContactDrag.For(Whole.Rig, hand, drag, whole ? limb : null, locked)!;
        // A busy machine's clock isn't part of these tests.
        (contact.Surface, contact.OwnActor, contact.FullBudget, contact.LiftBudget, contact.OtherBudget) = (surface, Own, 1e6, 1e6, 1e6);
        return (contact, drag);
    }

    static float Lean(MotionTransform[] pose)
    {
        var (start, now) = (MotionMath.LocalSpace(Whole.Rig, Whole.Pose), MotionMath.LocalSpace(Whole.Rig, pose));
        return new[] { "j_sebo_a", "j_sebo_b", "j_sebo_c" }.Max(b => Degrees(start[Whole.At(b)].Rotation, now[Whole.At(b)].Rotation));
    }

    /// <summary>The aim that puts the plain drag's palm at a place.</summary>
    static Vector3 AimFor(ContactArm drag, PalmRig palm, Vector3 centre)
    {
        var aim = centre;
        for (int i = 0; i < 6; i++) aim += centre - palm.CentreOf(drag.MoveTo(Whole.Pose, aim, 0)[palm.Hand]);
        return aim;
    }

    /// <summary>The same for the palm as it is drawn.</summary>
    static Vector3 AimFor(ContactArm drag, HandContactDrag contact, Vector3 centre)
    {
        var aim = AimFor(drag, contact.Palm, centre);
        for (int i = 0; i < 20; i++) aim += .7f * (centre - (drag.MoveTo(Whole.Pose, aim, 0) is var pose ? contact.Palm.CentreOf(pose[contact.Palm.Hand]) + contact.Shift(pose) : default));
        return aim;
    }

    static string Describe(HandContactResult? r) => r == null ? "no result" : $"snapped {r.Snapped}, out of reach {r.OutOfReach}, gap {r.Gap * 1000:F2} mm, turn {r.Turn}, tilt {r.Tilt}, slides {r.Slides}, " +
        $"touching {string.Join("/", r.Touching)}, wrist past {r.WristExcess:F1}, {r.Candidates} tried, {r.Milliseconds:F1} ms";

    /// <summary>A hand dragged so its plain palm is near a place, settled in full, and its gap, facing, wrist and fingers checked.</summary>
    static (HandContactResult Result, MotionTransform[] Pose) Settle(string hand, ContactSurface surface, Vector3 near, string where, ContactFit fit = ContactFit.Natural, bool whole = false,
        Func<int, bool>? locked = null, DrawnPose? drawn = null)
    {
        var (contact, drag) = Contact(hand, surface, whole, locked);
        contact.Fit = fit;
        if (drawn != null) contact.Draw(drawn);
        var palm = contact.Palm;
        var aim = drawn != null ? AimFor(drag, contact, near) : AimFor(drag, palm, near);
        var settled = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, true);
        var result = contact.Last!;
        var shift = contact.Shift(settled);
        var centre = palm.CentreOf(settled[palm.Hand]) + shift;
        float gap = surface.Signed(centre, .1f);
        Check($"{hand} on {where}, {fit}: at the gap within 2 mm, the wrist in its range", result is { Snapped: true, OutOfReach: false, Full: true, WristExcess: < .5f } && drag.ArmCap == ArmStage.Back &&
            MathF.Abs(gap - ContactFits.Gap(fit) / surface.Scale) <= .002f && MathF.Abs(result.Gap!.Value - gap * surface.Scale) < 1e-4f && Vector3.Distance(settled[palm.Hand].Position, result.Aim!.Value) <= HandContactDrag.ReachTolerance + 1e-4f,
            Describe(result));
        float facing = surface.Closest(centre, .1f) is { } spot ? Vector3.Dot(palm.NormalOf(settled[palm.Hand].Rotation), spot.Normal) : 1;
        if (result.Tilt == 0) Check($"{hand} on {where}, {fit}: the palm faces it", facing < -MathF.Cos(15 * MathF.PI / 180), $"{facing:F3}");
        if (locked == null)
        {
            var depths = palm.Fingers.Chains.Select(c => (c.Finger, Depth: PalmRig.Points(c, settled).Max(p => HandContactDrag.FingerRadius - surface.Signed(p + shift, .05f)) - ContactFits.Press(fit))).ToArray();
            var touching = depths.Where(d => d.Finger != HandFinger.Thumb && MathF.Abs(d.Depth) <= HandContactDrag.FingerTolerance + 1e-4f).ToArray();
            Check($"{hand} on {where}, {fit}: no finger sinks in and three touch within 2 mm", depths.All(d => d.Depth <= HandContactDrag.FingerTolerance + 5e-4f) && touching.Length >= 3 &&
                touching.All(d => result.Touching.Contains(d.Finger.ToString().ToLowerInvariant())), string.Join(", ", depths.Select(d => $"{d.Finger} {Mm(d.Depth)}")));
        }
        return (result, settled);
    }

    static void PadsFollowLastJoint()
    {
        var rig = PosingTests.Hanging.Value;
        var palm = PalmRig.For(rig.Rig, "j_te_r")!;
        foreach (var chain in palm.Fingers.Chains)
        {
            var pose = rig.Rig.RestModel();
            var last = chain.Bones[^1];
            var tip = PalmRig.Points(chain, pose)[^1];
            var joint = pose[last];
            var rotation = Quaternion.CreateFromAxisAngle(chain.BendAxes[^1], .6f);
            pose[last] = joint with { Rotation = joint.Rotation * rotation };
            var bent = PalmRig.Points(chain, pose)[^1];
            var expected = Vector3.Transform(tip - joint.Position, joint.Rotation * rotation * Quaternion.Inverse(joint.Rotation));
            Check($"{chain.Finger} pad follows its last joint on the recorded hand",
                Vector3.Distance(bent, tip) > .003f && Near(bent, joint.Position + expected));
        }
    }

    static void Settles()
    {
        var chest = Here(new Shell(Torso));
        Check("the spot is the posed actor's", Settle("j_te_l", chest, OnChest, "the chest").Result.Actor == Own);
        Settle("j_te_r", chest, OnChest with { X = -.06f }, "the chest");
        Settle("j_te_l", chest, OnChest, "the chest with the whole arm", whole: true);
        // Seated thighs, level and forward from the hips.
        var seated = Here(new Shell(Torso), new Shell(Capsule(new(.1f, .95f, 0), new(.1f, .95f, .43f), .07f)), new Shell(Capsule(new(-.1f, .95f, 0), new(-.1f, .95f, .43f), .07f)));
        Settle("j_te_l", seated, new(.12f, 1.05f, .17f), "the thigh");
        Settle("j_te_r", seated, new(-.12f, 1.05f, .17f), "the thigh");
        var partner = Settle("j_te_l", Here(new Shell(Torso), new Shell(Ball(new(.12f, 1.32f, .4f), .065f), 1)), new(.12f, 1.3f, .31f), "a partner's shoulder");
        Check("the spot is the partner's", partner.Result.Actor == Partner);
    }

    static void FitSetsTheGap()
    {
        var gaps = Enum.GetValues<ContactFit>().Select(fit => Settle("j_te_l", Here(new Shell(Torso)), OnChest, "the chest", fit).Result.Gap!.Value).ToArray();
        Check("Loose rests farthest, Pressed presses in", gaps.Zip(gaps.Skip(1)).All(p => p.First > p.Second) && gaps[^1] < 0);
        Check("a fit by its name", ContactFits.Parse("snug") == ContactFit.Snug && ContactFits.Parse("tight") == null);
    }

    static (HandContactResult? Result, MotionTransform[] Plain, MotionTransform[] Pose) Drop(ContactSurface? surface, Vector3 aim, bool whole = false)
    {
        var (contact, drag) = Contact("j_te_l", surface, whole);
        var plain = drag.MoveTo(Whole.Pose, aim, 0);
        var pose = contact.Apply(Whole.Pose, plain, aim, 0, true);
        return (contact.Last, plain, pose);
    }

    static void SlidesIntoReach()
    {
        // A wall whose nearest spot to the stretched hand lies just past reach.
        var result = Drop(Here(new Shell(Wall(.45f))), new(.42f, 1.2f, .5f)).Result;
        Check("a spot just past reach slides toward the shoulder", result is { Snapped: true, OutOfReach: false, Slides: >= 1 } && MathF.Abs(result.Gap!.Value - ContactFits.Gap(ContactFit.Natural)) <= .002f, Describe(result));
    }

    static void OutOfReachStaysAsDragged()
    {
        // A ball past full stretch, 4 cm beyond where the stretched palm stops: no slide brings it nearer.
        var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
        var aim = new Vector3(.3f, 1.35f, .8f);
        var stretched = palm.CentreOf(ContactArm.Limb(Whole.Rig, "j_te_l")!.MoveTo(Whole.Pose, aim, 0)[palm.Hand]);
        var ball = Here(new Shell(Ball(stretched + Vector3.Normalize(stretched - Whole.Place("j_ude_a_l")) * .07f, .03f)));
        var (result, plain, settled) = Drop(ball, aim);
        var fingers = palm.Fingers.Chains.SelectMany(c => c.Bones).ToHashSet();
        float deep = palm.Fingers.Chains.Max(c => PalmRig.Parts(c, settled).Max(p => -ball.Signed(p, .1f)));
        Check("out of reach the hand stays where the drag left it, to the bit but for fingers in the body", result is { Snapped: true, OutOfReach: true } && settled[palm.Hand] != Whole.Pose[palm.Hand] &&
            Enumerable.Range(0, plain.Length).All(b => fingers.Contains(b) || settled[b] == plain[b]) && deep <= HandContactDrag.TipInside, $"{Mm(deep)}; {Describe(result)}");
        var away = Vector3.Normalize(stretched - Whole.Place("j_ude_a_l"));
        var beside = Drop(Here(new Shell(Ball(stretched + away * .045f + Vector3.Normalize(Vector3.Cross(away, Vector3.UnitX)) * .05f, .01f))), aim);
        Check("with no finger deep in it the very pose", beside.Result is { Snapped: true, OutOfReach: true } && ReferenceEquals(beside.Pose, beside.Plain), Describe(beside.Result));
    }

    static void NothingNearLeavesTheDrag()
    {
        var aim = new Vector3(.4f, 1.15f, .2f);
        var far = Drop(Here(new Shell(Ball(new(2), .1f))), aim);
        var none = Drop(null, aim);
        Check("nothing near, or no surface yet, leaves the drag's own pose", ReferenceEquals(far.Pose, far.Plain) && far.Result is { Snapped: false } && ReferenceEquals(none.Pose, none.Plain) && none.Result == null);
    }

    static void LockedFingersKeepTheirPose()
    {
        int[] held = [Whole.At("j_hito_b_l"), Whole.At("j_oya_a_l"), Whole.At("n_hte_l")];
        var pose = Settle("j_te_l", Here(new Shell(Torso)), OnChest, "the chest with bones locked", locked: held.Contains).Pose;
        var (start, now) = (MotionMath.LocalSpace(Whole.Rig, Whole.Pose), MotionMath.LocalSpace(Whole.Rig, pose));
        Check("locked bones keep their turn, the others still curl", held.All(b => Degrees(start[b].Rotation, now[b].Rotation) < .01f) &&
            new[] { "j_naka_b_l", "j_kusu_b_l", "j_ko_b_l" }.Any(b => Degrees(start[Whole.At(b)].Rotation, now[Whole.At(b)].Rotation) > 1));
    }

    static void SettlesThroughAGaze()
    {
        // A gaze leans the chest 15 degrees: the own torso is drawn leaned with it, the solve's pose has no gaze.
        var built = Whole.Pose[Whole.At("j_sebo_c")];
        var gaze = HandContactDrag.Gazed(built, built with { Rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitX, 15 * MathF.PI / 180) * built.Rotation });
        Check("a gaze turns about the chest", Near(Vector3.Transform(built.Position, gaze), built.Position));
        var surface = Surface(new Shell(Torso.Moved(gaze)), new Shell(Ball(new(.12f, 1.32f, .45f), .065f), 1));
        var (own, pose) = Settle("j_te_l", new(surface, gaze), OnChest, "the chest under a gaze");
        var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
        float unturned = new ContactSurface(surface, Matrix4x4.Identity).Signed(palm.CentreOf(pose[palm.Hand]), .1f);
        Check("it is the own chest, and without the gaze's turn it would be off", own.Actor == Own && MathF.Abs(unturned - ContactFits.Gap(ContactFit.Natural)) > .004f, Mm(unturned));
        Matrix4x4.Invert(gaze, out var back);
        Check("a partner in front too", Settle("j_te_l", new(surface, gaze), Vector3.Transform(new(.12f, 1.3f, .36f), back), "a partner under a gaze").Result.Actor == Partner);
    }

    // Palms on the chest with an arm that is drawn far off its bones: the palm that is seen lies at the gap.
    static void DrawnHandSettles()
    {
        var chest = Here(new Shell(Torso));
        foreach (string name in new[] { "arms", "small", "shifted", "everything" })
        {
            var profile = Profile.All.First(p => p.Name == name);
            var drawn = DrawnPose.For(Whole.Rig, Whole.Pose, profile.On(Whole.Rig, Whole.Pose))!;
            var (_, pose) = Settle("j_te_l", chest, OnChest, $"the chest, the arm drawn as {name}", drawn: drawn);
            var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
            var shown = profile.On(Whole.Rig, pose)[palm.Hand];
            float gap = chest.Signed(shown.Position + Vector3.Transform(shown.Scale * palm.Centre, shown.Rotation), .1f), built = Vector3.Distance(shown.Position, pose[palm.Hand].Position);
            Check($"the palm that is seen lies at the gap, the arm drawn as {name}", MathF.Abs(gap - ContactFits.Gap(ContactFit.Natural)) < .002f && built > .01f, $"{Mm(gap)}, the hand drawn {Mm(built)} from its bones");
        }
    }

    static void WholeArmLeansOnlyForAPartner()
    {
        foreach (var (name, actor, bone, leans) in new[] { ("past the limb's reach the back leans to a partner", 1, "j_sebo_c", true), ("but not onto its own chest, which would lean with it", 0, "j_sebo_c", false),
            ("nor onto its other arm", 0, "j_ude_b_r", false), ("onto its own thigh, which stays, it does", 0, "j_asi_a_l", true), ("onto its hips too", 0, "j_kosi", true) })
        {
            var (result, _, settled) = Drop(Here(On(Wall(.5f), bone, actor)), new(.4f, 1.22f, .47f), true);
            float lean = Lean(settled);
            Check(name, result is { Snapped: true, OutOfReach: false } && (leans ? lean > .5f : lean < .01f), $"{lean:F2} degrees; {Describe(result)}");
        }
    }

    static void BudgetCutsTheSearch()
    {
        var (contact, drag) = Contact("j_te_l", Here(new Shell(Torso)));
        contact.FullBudget = 0;
        var aim = AimFor(drag, contact.Palm, OnChest);
        contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, true);
        Check("a spent budget leaves the tilts out and still settles", contact.Last is { CutShort: true, OutOfReach: false, Snapped: true, Candidates: 12 }, Describe(contact.Last));
    }

    static void DeepInsideReadsInside()
    {
        var surface = Here(new Shell(Torso));
        Check("deeper than a search reaches, inside is told from outside", surface.Signed(new(0, 1.2f, .09f), .03f) < 0 && surface.Signed(new(0, 1.2f, 0), .03f) < 0 && surface.Signed(new(0, 1.2f, .17f), .03f) == .03f &&
            surface.Depth(0, new(0, 1.2f, .09f), HandContactDrag.FingerRadius, default) > HandContactDrag.FingerRadius);
        Check("2 cm outside reads 2 cm", MathF.Abs(surface.Signed(new(0, 1.2f, .15f), .03f) - .02f) < .001f);
    }

    /// <summary>The left palm put on one spot of the chest with more in its way, and how deep each finger's deepest part ends, in the world's metres.</summary>
    static (HandContactResult Result, MotionTransform[] Pose, float[] Deep) OnChestWith(ContactSurface surface, Func<int, bool>? locked = null, bool whole = false, double liftBudget = 1e6)
    {
        var (contact, drag) = Contact("j_te_l", surface, whole, locked);
        // The spot alone: no other is looked for.
        (contact.LiftBudget, contact.OtherBudget) = (liftBudget, 0);
        contact.Placed = Vector3.Transform(Here(new Shell(Torso)).Closest(OnChest, .1f)!.Value.Point, surface.World);
        var aim = AimFor(drag, contact.Palm, OnChest);
        var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, true);
        return (contact.Last!, pose, [.. contact.Palm.Fingers.Chains.Select(c => PalmRig.Parts(c, pose).Max(p => -surface.Signed(p, .1f, out _, true)) * surface.Scale)]);
    }

    /// <summary>The thumb's knuckle when the palm lies on the bare chest, the way out of the chest there, and the way along it from the palm.</summary>
    static (Vector3 At, Vector3 Out, Vector3 Aside) Knuckle(Func<int, bool>? locked = null)
    {
        var chest = Here(new Shell(Torso));
        var (palm, pose) = (PalmRig.For(Whole.Rig, "j_te_l")!, OnChestWith(chest, locked).Pose);
        var at = PalmRig.Points(palm.Fingers.Chains[0], pose)[0];
        Vector3 up = chest.Closest(at, .1f)!.Value.Normal, aside = at - palm.CentreOf(pose[palm.Hand]);
        return (at, up, Vector3.Normalize(aside - Vector3.Dot(aside, up) * up));
    }

    /// <summary>The chest in small triangles with one hill raised out of it, its middle at a place, so high and about so wide: one skin, as a breast is.</summary>
    static Mesh Hilly(Vector3 at, float height, float wide)
    {
        const int rings = 90;
        var mesh = Rings(Vector3.UnitY, [.. Enumerable.Range(0, rings + 1).Select(i => (new Vector3(0, .98f + .4f * i / rings, 0), 0f, 1f))], .13f, 180);
        Vector3[] raised = [.. mesh.Positions.Zip(mesh.Normals, (p, n) => p + n * height * MathF.Exp(-Vector3.DistanceSquared(p, at) / (wide * wide)))], normals = new Vector3[raised.Length];
        for (int t = 0; t < mesh.Triangles.Length; t += 3)
        {
            int a = mesh.Triangles[t], b = mesh.Triangles[t + 1], c = mesh.Triangles[t + 2];
            var face = Vector3.Cross(raised[b] - raised[a], raised[c] - raised[a]);
            if (Vector3.Dot(face, mesh.Normals[a]) < 0) face = -face;
            foreach (int k in new[] { a, b, c }) normals[k] += face;
        }
        return new(raised, [.. normals.Select(Vector3.Normalize)], mesh.Triangles);
    }

    static void ThumbOutOfABump()
    {
        var (at, up, _) = Knuckle();
        foreach (float size in new[] { .02f, .025f, .03f })
            foreach (int actor in new[] { 0, 1 })
                foreach (bool scaled in new[] { false, true })
                    foreach (bool whole in new[] { false, true })
                    {
                        Shell[] body = [new Shell(Torso), new Shell(Ball(at - up * .002f, size), actor)];
                        var surface = scaled ? Out(body) : Here(body);
                        var (result, _, deep) = OnChestWith(surface, whole: whole);
                        Check($"a thumb with its knuckle in a bump of {size * 1000:F0} mm{(actor == 1 ? " of a partner" : "")}{(scaled ? " at 0.85" : "")}{(whole ? ", the whole arm" : "")} comes out, the palm at its gap",
                            result is { OutOfReach: false, InsideFinger: null } && deep.Max() <= HandContactDrag.TipInside && MathF.Abs(result.Gap!.Value - result.TargetGap - result.Lifted) <= .002f &&
                            result.Touching.Length >= 3, $"{Mm(deep.Max())} deep at most, lifted {Mm(result.Lifted)}, {Describe(result)}");
                    }
    }

    static void ThumbOutOfAHill()
    {
        var (at, up, aside) = Knuckle();
        // The free thumb can now clear the hill before lift-out. Hold it still for the obstructed control.
        var thumb = PalmRig.For(Whole.Rig, "j_te_l")!.Fingers.Chains[0].Bones;
        foreach (var (actor, scaled) in new[] { (0, false), (1, false), (1, true) })
        {
            int settled = 0, named = 0, deepBefore = 0, wrong = 0;
            float worst = 0;
            foreach (float along in new[] { .02f, .03f, .04f })
                foreach (float height in new[] { .03f, .05f, .08f })
                    foreach (float wide in new[] { .03f, .04f, .05f })
                    {
                        var hill = new Shell(Hilly(at + aside * along - up * .012f, height, wide), actor);
                        var surface = scaled ? Out(hill) : Here(hill);
                        if (OnChestWith(surface, thumb.Contains, liftBudget: 0).Result is { InsideFinger: not null } or { Lifted: > 0 }) deepBefore++;
                        var (result, _, deep) = OnChestWith(surface);
                        if (result.OutOfReach || !result.Snapped) continue;
                        settled++;
                        if (result.InsideFinger != null) named++;
                        else worst = MathF.Max(worst, deep.Max());
                        if (result.Lifted > HandContactDrag.MaxPalmLift || MathF.Abs(result.Gap!.Value - result.TargetGap - result.Lifted) > .002f || result.Touching.Length < 3) wrong++;
                    }
            Check($"a thumb beside a hill of {(actor == 0 ? "its own chest" : "a partner's")}{(scaled ? " at 0.85" : "")}: out of it, the palm at its gap or as far off as it says", settled > 20 && named == 0 && deepBefore > 0 && wrong == 0 &&
                worst <= HandContactDrag.TipInside, $"{settled} settled, {deepBefore} obstructed with the thumb locked, {named} still inside when free, {Mm(worst)} deep at most, {wrong} off their gap or the body");
        }
    }

    static void PalmLiftedForAThumb()
    {
        // The thumb locked, so that only the palm can bring it out.
        var thumb = PalmRig.For(Whole.Rig, "j_te_l")!.Fingers.Chains[0].Bones;
        var (at, up, aside) = Knuckle(thumb.Contains);
        foreach (var (along, height, wide) in new[] { (.02f, .08f, .03f), (.03f, .08f, .03f), (.04f, .08f, .04f) })
        {
            var (result, pose, deep) = OnChestWith(Here(new Shell(Hilly(at + aside * along - up * .012f, height, wide))), thumb.Contains);
            var (start, now) = (MotionMath.LocalSpace(Whole.Rig, Whole.Pose), MotionMath.LocalSpace(Whole.Rig, pose));
            Check($"a palm goes up from its gap for a thumb that can't turn, {along * 100:F0} cm from a hill, as little as brings it out", result is { InsideFinger: null, Lifted: > .001f and <= HandContactDrag.MaxPalmLift } &&
                deep[0] <= HandContactDrag.TipInside && deep[0] > HandContactDrag.TipInside - .002f && MathF.Abs(result.Gap!.Value - result.TargetGap - result.Lifted) <= .002f && result.Touching.Length >= 4 &&
                thumb.All(b => Degrees(start[b].Rotation, now[b].Rotation) < .01f), $"{Mm(deep[0])} deep, lifted {Mm(result.Lifted)}, {Describe(result)}");
        }
        // Off the body before the thumb is out: the last resort takes the palm off, and no farther than that needs.
        var (off, _, left) = OnChestWith(Here(new Shell(Hilly(at + aside * .03f - up * .012f, .12f, .03f))), thumb.Contains);
        Check("a thumb no lift brings out takes the palm off the body, as little as that needs", off is { InsideFinger: null, OutOfReach: false, Lifted: > .002f } && left.Max() <= HandContactDrag.TipInside + 1e-4f &&
            left[0] > HandContactDrag.TipInside - .003f && off.Touching.Length < 3, $"{Mm(left[0])}, lifted {Mm(off.Lifted)}, {Describe(off)}");
        // In a pit too narrow for a stiff hand: farther off than a palm is ever lifted it isn't on its spot any more, and the result says by how much.
        var spot = Here(new Shell(Torso)).Closest(OnChest, .1f)!.Value;
        var side = Vector3.Normalize(Vector3.Cross(spot.Normal, Vector3.UnitY));
        Shell[] pit = [new Shell(Torso), .. Enumerable.Range(0, 4).Select(k => new Shell(Ball(spot.Point + spot.Normal * .04f + Vector3.Transform(side, Quaternion.CreateFromAxisAngle(spot.Normal, k * MathF.PI / 2)) * .08f, .06f)))];
        int[] stiff = [.. PalmRig.For(Whole.Rig, "j_te_l")!.Fingers.Chains.SelectMany(c => c.Bones)];
        var away = OnChestWith(Here(pit), stiff.Contains).Result;
        Check("a palm taken off by more than it is ever lifted counts as short of its spot, by as much", away is { Snapped: true, InsideFinger: null, OutOfReach: true, Lifted: > HandContactDrag.MaxPalmLift, Miss: { } miss } &&
            MathF.Abs(miss - away.Lifted) <= .002f, $"lifted {Mm(away.Lifted)}, {Mm(away.Miss ?? 0)} short, {Describe(away)}");
    }

    /// <summary>A drag that remembers where its last solve left the hand, and those before it.</summary>
    sealed class Watched(IContactArm drag, int hand) : IContactArm
    {
        public readonly List<Vector3> Hands = [];
        public ArmStage ArmCap { get => drag.ArmCap; set => drag.ArmCap = value; }
        public ReachWay Way => drag.Way;

        public MotionTransform[] MoveTo(MotionTransform[] pose, Vector3 aim, float bend)
        {
            var solved = drag.MoveTo(pose, aim, bend);
            Hands.Add(solved[hand].Position);
            return solved;
        }
    }

    static void LastSolveIsThePoseKept()
    {
        // Hills by a locked thumb, some low enough to lift the palm over and some that take it off the body.
        var thumb = PalmRig.For(Whole.Rig, "j_te_l")!.Fingers.Chains[0].Bones;
        var (at, up, aside) = Knuckle(thumb.Contains);
        int hand = Whole.At("j_te_l"), lifted = 0, off = 0;
        float worst = 0;
        for (float height = .07f; height < .125f; height += .0025f)
        {
            var surface = Here(new Shell(Hilly(at + aside * .03f - up * .012f, height, .03f)));
            var drag = new Watched(ContactArm.Limb(Whole.Rig, "j_te_l")!, hand);
            var contact = HandContactDrag.For(Whole.Rig, "j_te_l", drag, null, thumb.Contains)!;
            (contact.Surface, contact.OwnActor, contact.FullBudget, contact.LiftBudget, contact.OtherBudget) = (surface, Own, 1e6, 1e6, 0);
            contact.Placed = Here(new Shell(Torso)).Closest(OnChest, .1f)!.Value.Point;
            var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, OnChest, 0), OnChest, 0, true);
            if (contact.Last is not { OutOfReach: false, Snapped: true } result) continue;
            if (result.Lifted > 0 && result.Touching.Length >= 3) lifted++;
            else if (result.Lifted > 0) off++;
            worst = MathF.Max(worst, Vector3.Distance(drag.Hands[^1], pose[hand].Position));
        }
        Check("the drag's last solve is the pose kept, lifted or taken off the body", lifted > 0 && off > 0 && worst < 1e-4f, $"{lifted} lifted, {off} taken off, {Mm(worst)} apart at most");
    }

    static void PalmElsewhereForAFinger()
    {
        // All fingers locked, and a hill too high to lift the palm over under one of them.
        var fingers = PalmRig.For(Whole.Rig, "j_te_l")!.Fingers.Chains.SelectMany(c => c.Bones).ToArray();
        var flat = OnChestWith(Here(new Shell(Torso)), fingers.Contains).Pose;
        var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
        int named = 0, moved = 0, still = 0;
        var hills = palm.Fingers.Chains.Skip(1).Select(chain => Here(new Shell(Hilly(Here(new Shell(Torso)).Closest(PalmRig.Points(chain, flat)[1], .1f)!.Value.Point, .1f, .03f))));
        // And in pits, where no turn or lean of the palm keeps every finger clear.
        var spot = Here(new Shell(Torso)).Closest(OnChest, .1f)!.Value;
        var side = Vector3.Normalize(Vector3.Cross(spot.Normal, Vector3.UnitY));
        var pits = new[] { .05f, .06f }.Select(radius => Here([new Shell(Torso), .. Enumerable.Range(0, 4).Select(k =>
            new Shell(Ball(spot.Point + spot.Normal * .04f + Vector3.Transform(side, Quaternion.CreateFromAxisAngle(spot.Normal, k * MathF.PI / 2)) * .08f, radius)))]));
        foreach (var hill in hills.Concat(pits))
        {
            HandContactResult Drop(double budget)
            {
                var (contact, drag) = Contact("j_te_l", hill, locked: fingers.Contains);
                contact.OtherBudget = budget;
                var aim = AimFor(drag, palm, OnChest);
                var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, true);
                if (contact.Last!.InsideFinger == null && palm.Fingers.Chains.Max(c => PalmRig.Parts(c, pose).Max(p => -hill.Signed(p, .1f))) > HandContactDrag.TipInside) still++;
                return contact.Last;
            }
            if (Drop(0) is { InsideFinger: null, Lifted: 0 }) continue;
            named++;
            if (Drop(1e6) is { InsideFinger: null, OutOfReach: false, WristExcess: < .5f, Lifted: <= HandContactDrag.MaxPalmLift }) moved++;
        }
        Check("a palm that leaves a finger inside goes where it doesn't", named > 0 && moved == named && still == 0, $"{named} not settled where the hand came down, {moved} of them elsewhere, {still} not told");
    }

    /// <summary>How deep the left hand lies in a surface in the world's metres: the palm's middle, and the deepest part of a finger.</summary>
    static (float Palm, float Finger) Deep(ContactSurface surface, MotionTransform[] pose)
    {
        var palm = PalmRig.For(Whole.Rig, "j_te_l")!;
        float At(Vector3 point) => -surface.Signed(point, .3f, out _, true) * surface.Scale;
        return (At(palm.CentreOf(pose[palm.Hand])), palm.Fingers.Chains.Max(c => PalmRig.Parts(c, pose).Max(At)));
    }

    static void PalmDraggedDeepComesOut()
    {
        // Down into a partner's front in half-millimetre steps, a little off its middle, to 13 cm under the skin.
        Vector3 middle = new(.12f, 1.2f, .5f), way = Vector3.Normalize(new(.1f, .05f, 1));
        var partner = Here(new Shell(Ball(middle, .16f, 96, 192), 1));
        foreach (bool whole in new[] { false, true })
        {
            var (contact, drag) = Contact("j_te_l", partner, whole);
            var (start, palm) = (middle + new Vector3(.02f, .01f, 0) - way * .2f, contact.Palm);
            int frames = 0, off = 0;
            float most = 0, deepest = 0;
            Vector3? was = null;
            var aim = Vector3.Zero;
            for (int i = 0; i <= 340; i++)
            {
                aim = start + way * i * .0005f - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
                var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, false);
                drag.Keep();
                deepest = MathF.Max(deepest, Deep(partner, drag.MoveTo(Whole.Pose, aim, 0)).Palm);
                if (contact.Last is not { Snapped: true, OutOfReach: false }) { off++; continue; }
                frames++;
                var at = palm.CentreOf(pose[palm.Hand]);
                if (was is { } before) most = MathF.Max(most, Vector3.Distance(before, at));
                was = at;
            }
            var settled = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, true);
            var (centre, finger) = Deep(partner, settled);
            Check($"a palm dragged deep into a partner{(whole ? " with the whole arm" : "")} stays on the skin nearest to it, steadily, and is let go there", deepest > .09f && frames > 200 && contact.Last is { Snapped: true, OutOfReach: false, PalmInside: 0, InsideFinger: null } &&
                MathF.Abs(centre + ContactFits.Gap(ContactFit.Natural) + contact.Last.Lifted) <= .002f && finger <= HandContactDrag.TipInside + 1e-4f && most < .008f,
                $"{Mm(deepest)} deep at most, {frames} frames on it and {off} not, {Mm(most)} a step at most; let go {Mm(centre)}, finger {Mm(finger)}, {Describe(contact.Last)}");
        }
    }

    static void HandOutOfReachIsBackedOut()
    {
        // Picked on the far side of a partner the hand is dragged into, where the arm can't get to.
        foreach (bool scaled in new[] { false, true })
            foreach (bool whole in new[] { false, true })
            {
                var middle = new Vector3(.3f, 1.25f, whole ? .65f : .5f);
                var body = new Shell(Ball(middle, .13f), 1);
                var partner = scaled ? Out(body) : Here(body);
                var (contact, drag) = Contact("j_te_l", partner, whole);
                contact.Placed = Vector3.Transform(middle + Vector3.UnitZ * .13f, partner.World);
                var aim = AimFor(drag, contact.Palm, middle + new Vector3(.01f, .02f, 0));
                var plain = drag.MoveTo(Whole.Pose, aim, 0);
                var pose = contact.Apply(Whole.Pose, plain, aim, 0, true);
                var (dragged, (centre, finger)) = (Deep(partner, plain), Deep(partner, pose));
                var hand = contact.Palm.Hand;
                float gap = ContactFits.Gap(ContactFit.Natural), scale = scaled ? partner.Scale : 1;
                var spot = middle + Vector3.UnitZ * (.13f + gap / scale);
                float missed = MathF.Abs(contact.Last!.Miss!.Value - Vector3.Distance(contact.Palm.CentreOf(pose[hand]), spot) * scale);
                Check($"how far a hand backed out stops short is told from where it ends{(scaled ? " at 0.85" : "")}{(whole ? ", the whole arm" : "")}", missed < .003f, $"{Mm(missed)} off");
                Check($"a hand out of reach isn't left inside a partner{(scaled ? " at 0.85" : "")}{(whole ? ", the whole arm" : "")}", contact.Last is { OutOfReach: true, InsideFinger: null, PalmInside: 0, Aim: not null } result && dragged.Palm > .05f &&
                    centre <= 1e-4f && finger <= HandContactDrag.TipInside + 1e-4f && MathF.Max(centre, finger - HandContactDrag.TipInside) > -.02f && result.Lifted > .05f && Vector3.Distance(result.Aim.Value, pose[hand].Position) < .003f,
                    $"{Mm(dragged.Palm)} and {Mm(dragged.Finger)} deep before, {Mm(centre)} and {Mm(finger)} after, {Mm(contact.Last!.Lifted)} back; {Describe(contact.Last)}");
            }
        // All of the arm in it, from the drag's start on: nothing leads out, and the result says how deep the hand is.
        var all = Here(new Shell(Ball(Whole.Place("j_ude_a_l"), 1.5f), 1));
        var (buried, _, stays) = Drop(all, new(.35f, 1.25f, .2f));
        var deep = Deep(all, stays);
        Check("a hand nothing brings out is named with its depth, the palm's too", buried is { InsideFinger: not null, InsideDepth: > .03f, PalmInside: > .03f } && deep.Palm > .1f, $"{buried!.InsideFinger} {Mm(buried.InsideDepth)}, palm {Mm(buried.PalmInside)}");
    }

    static void BackedOutTheNearestWay()
    {
        // A thin body with a thick one on the side its nearest skin is on: straight out of that skin is on through the thick one.
        foreach (bool whole in new[] { false, true })
        {
            var middle = new Vector3(.3f, 1.25f, whole ? .68f : .45f);
            var bodies = Here(new Shell(Capsule(middle - Vector3.UnitY * .5f, middle + Vector3.UnitY * .5f, .06f), 1), new Shell(Ball(middle - Vector3.UnitZ * .15f, .11f), 0));
            var (contact, drag) = Contact("j_te_l", bodies, whole);
            contact.Placed = middle + Vector3.UnitZ * .06f;
            var aim = AimFor(drag, contact.Palm, middle - Vector3.UnitZ * .035f);
            var plain = drag.MoveTo(Whole.Pose, aim, 0);
            var pose = contact.Apply(Whole.Pose, plain, aim, 0, true);
            var (dragged, (centre, finger), result) = (Deep(bodies, plain), Deep(bodies, pose), contact.Last!);
            Check($"a hand is backed out the nearest way, not out of the nearest skin{(whole ? ", the whole arm" : "")}", dragged.Palm > .01f && result is { OutOfReach: true, InsideFinger: null, PalmInside: 0 } && centre <= 1e-4f &&
                finger <= HandContactDrag.TipInside + 1e-4f && result.Lifted < .1f, $"{Mm(dragged.Palm)} and {Mm(dragged.Finger)} deep before, {Mm(centre)} and {Mm(finger)} after, {Mm(result.Lifted)} back; {Describe(result)}");
        }
    }

    static void FingersOpenSteadily()
    {
        // Along a partner's front, over a knob the fingers go into: from its one side they come out by lifting, from its middle lifting helps as little as not.
        Vector3 middle = new(.15f, 1.2f, .5f);
        float most = 0, lifted = 0, deepest = 0;
        int steps = 0, inside = 0;
        for (int side = 0; side < 4; side++)
        {
            var partner = Here(new Shell(Ball(middle, .16f, 96, 192), 1), new Shell(Ball(middle + new Vector3(-.01f, .06f, -.17f), .025f + .01f * side, 48, 96), 1));
            var (contact, drag) = Contact("j_te_l", partner);
            var palm = contact.Palm;
            int[] bones = [.. palm.Fingers.Chains.SelectMany(c => c.Bones)];
            MotionTransform[]? was = null;
            for (int i = 0; i <= 400; i++)
            {
                var aim = middle + new Vector3(.02f, -.12f + i * .0004f, -.175f) - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
                var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, false);
                drag.Keep();
                if (contact.Last is not { Snapped: true, OutOfReach: false }) { was = null; continue; }
                var now = MotionMath.LocalSpace(Whole.Rig, pose);
                float open = bones.Max(b => Degrees(Whole.Rig.Bones[b].Reference.Rotation, now[b].Rotation));
                lifted = MathF.Max(lifted, bones.Max(b => Degrees(MotionMath.LocalSpace(Whole.Rig, Whole.Pose)[b].Rotation, now[b].Rotation)));
                if (Deep(partner, pose).Finger > HandContactDrag.TipInside) inside++;
                deepest = MathF.Max(deepest, Deep(partner, pose).Finger);
                if (was != null && Vector3.Distance(palm.CentreOf(pose[palm.Hand]), palm.CentreOf(was[palm.Hand])) < .002f && Degrees(pose[palm.Hand].Rotation, was[palm.Hand].Rotation) < 2)
                {
                    steps++;
                    var before = MotionMath.LocalSpace(Whole.Rig, was);
                    most = MathF.Max(most, bones.Max(b => Degrees(before[b].Rotation, now[b].Rotation)));
                }
                was = pose;
            }
        }
        Check("a dragged hand's fingers open and close steadily", steps > 1000 && lifted > 5 && most < 5, $"{steps} steps of the palm under 2 mm, {most:F1} degrees a step at most, {lifted:F0} open at most, {inside} frames with one inside, {Mm(deepest)} at most");
    }

    /// <summary>The bends of the four fingers' joints in a pose, degrees past straight, a curl negative: finger by finger, from the base on.</summary>
    static float[][] Bends(PoseRig rig, PalmRig palm, MotionTransform[] pose)
    {
        var locals = MotionMath.LocalSpace(rig, pose);
        return [.. palm.Fingers.Chains.Where(c => c.Finger != HandFinger.Thumb).Select(c => c.Bones.Select(b => JointLimits.Angles(rig.Bones[b].Reference.Rotation, locals[b].Rotation).Z).ToArray())];
    }

    static string Told(float[][] bends) => string.Join(", ", bends.Select(f => string.Join("/", f.Select(b => $"{b:F0}"))));

    /// <summary>
    /// The real rig's right hand, its fingers bent so, dragged from hanging at the side to 1 to 5 cm off the front and the side of its hip and thigh and let go there: every hand shown and let go, what the
    /// solve says of it, and the pose the drag began on.
    /// </summary>
    static IEnumerable<(bool LetGo, HandContactResult Result, PalmRig Palm, MotionTransform[] Pose, MotionTransform[] Start)> OnTheHip(Vector3[] fingers)
    {
        var body = PosingTests.Hanging.Value;
        var locals = MotionMath.LocalSpace(body.Rig, body.Pose);
        foreach (var (name, bend) in new[] { "hito", "naka", "kusu", "ko" }.Zip(fingers))
            foreach (var (joint, by) in new[] { ($"j_{name}_a_r", bend.X), ($"j_{name}_b_r", bend.Y), ($"iv_{name}_c_r", bend.Z) })
                locals[body.At(joint)] = locals[body.At(joint)] with { Rotation = JointLimits.FromAngles(body.Rig.Bones[body.At(joint)].Reference.Rotation, new(0, 0, by)) };
        var start = MotionMath.ModelSpace(body.Rig, locals);
        Shell Bone(string from, string to, float radius) => On(Capsule(body.Place(from), body.Place(to), radius), "j_kosi");
        var surface = Here(Bone("j_kosi", "j_sebo_c", .1f), Bone("j_asi_a_l", "j_asi_a_r", .085f), Bone("j_asi_a_r", "j_asi_b_r", .08f), Bone("j_asi_a_l", "j_asi_b_l", .08f));
        foreach (float down in new[] { -.03f, .03f, .1f })
            foreach (var from in new Vector3[] { new(0, 0, 1), new(-.5f, 0, 1), new(-1, 0, .6f) })
                foreach (float off in new[] { .01f, .03f, .05f })
                {
                    var spot = surface.Closest(body.Place("j_asi_a_r") - Vector3.UnitY * down + Vector3.Normalize(from) * .12f, .1f)!.Value;
                    var drag = ContactArm.Limb(body.Rig, "j_te_r")!;
                    var contact = HandContactDrag.For(body.Rig, "j_te_r", drag)!;
                    (contact.Surface, contact.OwnActor, contact.FullBudget, contact.LiftBudget, contact.OtherBudget) = (surface, Own, 1e6, 1e6, 1e6);
                    var (palm, goal) = (contact.Palm, spot.Point + spot.Normal * off);
                    var last = goal;
                    for (int i = 0; i < 6; i++) last += goal - palm.CentreOf(drag.MoveTo(start, last, 0)[palm.Hand]);
                    for (int i = 1; i <= 21; i++)
                    {
                        var aim = Vector3.Lerp(start[palm.Hand].Position, last, MathF.Min(1, i / 20f));
                        var pose = contact.Apply(start, drag.MoveTo(start, aim, 0), aim, 0, i > 20);
                        drag.Keep();
                        if (contact.Last is { Snapped: true, OutOfReach: false } result) yield return (i > 20, result, palm, pose, start);
                    }
                }
    }

    static void CurledHandOnTheHip()
    {
        // The hand of a drag that ended with its fingertips bent back off the thigh: base and middle joints curled, end joints straight.
        int letGo = 0, broken = 0, folded = 0, few = 0;
        float worst = 0;
        foreach (var (last, result, palm, pose, _) in OnTheHip([new(-26, -26, 0), new(-39, -39, 0), new(-39, -39, 0), new(-47, -47, 0)]))
        {
            var bends = Bends(PosingTests.Hanging.Value.Rig, palm, pose);
            if (last) letGo++;
            if (bends.Any(f => f[0] > 30.5f || f[1] > 5.5f || f[2] > 10.5f)) broken++;
            // An end joint bent back on a finger whose other joints are still curled.
            if (bends.Any(f => f[2] > 2 && f[0] < -2)) folded++;
            worst = MathF.Max(worst, bends.Max(f => f[2]));
            if (last && result.Touching.Length < 3) few++;
        }
        Check("a curled hand let go on the hip's front opens as a hand does, no fingertip bent back", letGo >= 20 && broken == 0 && folded == 0 && few == 0, $"{letGo} let go, {broken} hands with a joint past its range, {folded} bent back while curled, " +
            $"an end joint up to {worst:F0} back, {few} let go touch with under three fingers");
    }

    static void FlatHandOnTheHip()
    {
        int letGo = 0, broken = 0;
        var worst = new float[3];
        foreach (var (last, _, palm, pose, _) in OnTheHip(new Vector3[4]))
        {
            if (last) letGo++;
            var bends = Bends(PosingTests.Hanging.Value.Rig, palm, pose);
            for (int j = 0; j < 3; j++) worst[j] = MathF.Max(worst[j], bends.Max(f => f[j]));
            if (bends.Any(f => f[0] > 30.5f || f[1] > 5.5f || f[2] > 10.5f)) broken++;
        }
        Check("a flat hand on the hip and thigh bends no joint back past what a hand does", letGo >= 20 && broken == 0, $"{letGo} let go, {broken} broken, back at most {worst[0]:F0}, {worst[1]:F0} and {worst[2]:F0}");
    }

    static void FingersPastStraightStay()
    {
        // Bent back further than contact would: left so, or curled, but bent back no further.
        int letGo = 0, further = 0;
        foreach (var (last, _, palm, pose, _) in OnTheHip([new(0, 20, 25), new(0, 20, 25), new(0, 20, 25), new(0, 20, 25)]))
        {
            if (last) letGo++;
            if (Bends(PosingTests.Hanging.Value.Rig, palm, pose).Any(f => f[1] > 20.5f || f[2] > 25.5f)) further++;
        }
        var held = HandContactDrag.For(Whole.Rig, "j_te_l", ContactArm.Limb(Whole.Rig, "j_te_l")!);
        Check("fingers that began further back than contact bends them go no further", letGo >= 20 && further == 0 && held != null, $"{letGo} let go, {further} further back");
    }

    static void PalmLeansForWhatIsAhead()
    {
        // A ball in the chest ahead of a flat palm, so that straight fingers would go into it.
        var chest = Here(new Shell(Torso));
        var (palm, hand) = (PalmRig.For(Whole.Rig, "j_te_l")!, OnChestWith(chest).Pose[PalmRig.For(Whole.Rig, "j_te_l")!.Hand]);
        var (centre, ahead) = (palm.CentreOf(hand), Vector3.Transform(palm.Forward, hand.Rotation));
        var normal = chest.Closest(centre, .1f)!.Value.Normal;
        int settled = 0, all = 0;
        float back = 0, turned = 0;
        foreach (float radius in new[] { .06f, .1f })
            foreach (float far in new[] { .12f, .14f, .16f })
                foreach (float high in new[] { .01f, .03f })
                {
                    var (result, pose, _) = OnChestWith(Here(new Shell(Torso), new Shell(Ball(centre + ahead * far + normal * (high - radius), radius))));
                    all++;
                    if (result is { Snapped: true, OutOfReach: false, InsideFinger: null } && result.Touching.Length >= 4) settled++;
                    back = MathF.Max(back, Bends(Whole.Rig, palm, pose).Max(f => f[0]));
                    turned = MathF.Max(turned, MathF.Abs(MathF.IEEERemainder(result.Turn ?? 0, 360)));
                }
        Check("a palm leans back for what lies ahead under its fingers, rather than bend them back or turn away", settled == all && back < 9 && turned <= 30, $"{settled} of {all} settled, fingers {back:F0} back at most, turned {turned:F0}");
    }

    static void WristKeepsAwayFromItsEnds()
    {
        // All round the torso and up it, wherever a palm settles.
        var torso = Here(new Shell(Torso));
        int settled = 0, strained = 0;
        var limit = JointLimits.For(Whole.Rig, Whole.At("j_te_l"))!.Value;
        for (int around = -40; around <= 160; around += 10)
            foreach (float up in new[] { 1.05f, 1.15f, 1.25f, 1.35f })
            {
                var way = new Vector3(MathF.Sin(around * MathF.PI / 180), 0, MathF.Cos(around * MathF.PI / 180));
                var (contact, drag) = Contact("j_te_l", torso);
                var aim = AimFor(drag, contact.Palm, new Vector3(0, up, 0) + way * .16f);
                var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, true);
                if (contact.Last is not { Snapped: true, OutOfReach: false }) continue;
                settled++;
                var wrist = JointLimits.Angles(Whole.Rig.Bones[contact.Palm.Hand].Reference.Rotation, MotionMath.LocalSpace(Whole.Rig, pose)[contact.Palm.Hand].Rotation);
                static float Spare(JointRange range, float value) => MathF.Min(value - range.Lo, range.Hi - value);
                if (MathF.Min(Spare(limit.Twist, wrist.X), MathF.Min(Spare(limit.SwingY, wrist.Y), Spare(limit.SwingZ, wrist.Z))) < 15) strained++;
            }
        Check("a palm turns so that the wrist isn't at the end of its range", settled > 40 && strained <= settled / 20, $"{strained} of {settled} within 15 degrees of it");
    }

    static void ContactLeavesTheDragsOwnWay()
    {
        // The arm drawn over a ball at its elbow, once with the palm settling on a partner and once without.
        Vector3 middle = new(.3f, 1.3f, .38f);
        var bump = new Bump(ContactArm.Limb(Whole.Rig, "j_te_l")!.MoveTo(Whole.Pose, middle, 0)[Whole.At("j_ude_b_l")].Position, .05f);
        var surface = Here(new Shell(Ball(middle + new Vector3(0, 0, .16f), .1f), 1));
        var (contact, drag) = Contact("j_te_l", surface, whole: true);
        var alone = ContactArm.Whole(Whole.Rig, "j_te_l")!;
        (drag.Obstacle, alone.Obstacle) = (bump, bump);
        int apart = 0, settled = 0, moved = 0;
        MotionTransform[]? last = null;
        for (int i = 0; i <= 400; i++)
        {
            // Held still for the second half.
            var aim = middle + new Vector3(1, -1, 0) * (.0004f * (MathF.Min(i, 200) - 100));
            MotionTransform[] plain = drag.MoveTo(Whole.Pose, aim, 0), other = alone.MoveTo(Whole.Pose, aim, 0);
            if (!plain.SequenceEqual(other)) apart++;
            var pose = contact.Apply(Whole.Pose, plain, aim, 0, false);
            if (contact.Last is { Snapped: true, OutOfReach: false }) settled++;
            drag.Keep();
            alone.Keep();
            if (i > 210 && MostTurned(last!, pose) > .1f) moved++;
            last = pose;
        }
        Check("a palm that settles leaves the drag's own solves as they are without it", settled > 100 && apart == 0, $"{settled} settled, {apart} apart");
        Check("and an aim held still holds the arm still", moved == 0, $"{moved} moves");
    }

    static void PalmKeepsItsTurn()
    {
        var surface = Here(new Shell(Torso));
        HandContactDrag New(out ContactArm arm) => Contact("j_te_l", surface) is var (contact, drag) && (arm = drag) != null ? contact : null!;
        MotionTransform[] Quick(HandContactDrag contact, ContactArm drag, Vector3 aim) => contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, false);
        // The turn is counted from the dragged hand, which turns a little itself.
        static bool Other(float? a, float? b) => MathF.Abs(MathF.IEEERemainder(a!.Value - b!.Value, 360)) > 10;
        var alone = New(out var free);
        // Where a palm that stands alone takes another turn, round the chest and up it.
        Vector3? at = null;
        var step = Vector3.Zero;
        foreach (var way in new Vector3[] { new(1, 0, 0), new(0, 1, 0), new(1, 1, 0), new(1, -1, 0) })
        {
            float? was = null;
            for (int i = -150; i <= 150 && at == null; i++)
            {
                var aim = OnChest + way * i * .001f;
                Quick(alone, free, aim);
                if (alone.Last is not { Snapped: true, OutOfReach: false }) { was = null; continue; }
                if (was is { } turn && Other(turn, alone.Last.Turn)) (at, step) = (aim - way * .0005f, way);
                was = alone.Last.Turn;
            }
        }
        int Changes(bool keep)
        {
            var contact = New(out var drag);
            float? was = null;
            int changes = 0;
            for (int i = 0; i < 60; i++)
            {
                Quick(contact, drag, at!.Value + step * (i % 2 == 0 ? .001f : -.001f));
                if (keep) drag.Keep();
                if (was != null && Other(was, contact.Last!.Turn)) changes++;
                was = contact.Last!.Turn;
            }
            return changes;
        }
        int without = at == null ? 0 : Changes(false), with = at == null ? 0 : Changes(true);
        Check("a palm dragged where two turns score the same keeps to one", without > 30 && with <= 1, $"{without} changes alone, {with} kept, at {at}");
    }

    // How far a millimetre of mouse may take any part of the hand and the elbow, metres.
    const float APace = .0081f;

    static void HandGoesWithTheMouse()
    {
        // Up to a partner's front, along it and away again: contact takes hold and ends, and neither may show in one step.
        var partner = Here(new Shell(Ball(new(.15f, 1.2f, .5f), .16f, 96, 192), 1));
        foreach (bool whole in new[] { false, true })
        {
            var (contact, drag) = Contact("j_te_l", partner, whole);
            var palm = contact.Palm;
            Vector3[] stops = [new(.15f, 1.2f, .2f), new(.15f, 1.2f, .345f), new(.2f, 1.27f, .37f), new(.2f, 1.27f, .2f)];
            int on = 0, takes = 0;
            float most = 0, plainly = 0;
            bool held = false;
            MotionTransform[]? was = null, before = null;
            for (int leg = 1; leg < stops.Length; leg++)
                for (int i = 1, n = (int)(Vector3.Distance(stops[leg - 1], stops[leg]) * 1000); i <= n; i++)
                {
                    var aim = Vector3.Lerp(stops[leg - 1], stops[leg], i / (float)n) - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
                    var plain = drag.MoveTo(Whole.Pose, aim, 0);
                    var pose = contact.Apply(Whole.Pose, plain, aim, 0, false);
                    drag.Keep();
                    bool holds = contact.Last is { Snapped: true, OutOfReach: false };
                    if (holds) on++;
                    if (holds != held) takes++;
                    if (was != null) (most, plainly) = (MathF.Max(most, Went(palm, was, pose)), MathF.Max(plainly, Went(palm, before!, plain)));
                    (was, before, held) = (pose, plain, holds);
                }
            Check($"contact takes hold and lets go only as fast as the mouse goes{(whole ? ", the whole arm's too" : "")}", on > 100 && takes > 1 && !held && plainly < APace && most < APace,
                $"{on} frames on it, {takes} times taken or left, {Mm(most)} a step at most, the plain drag {Mm(plainly)}");
        }
    }

    static void DeepPalmKeepsItsSide()
    {
        // Into a partner 18 cm thick and out at the back: from the middle on the back's skin is the nearest.
        Vector3 middle = new(.15f, 1.2f, .3f), flat = new(1, 1, .45f);
        var ball = Ball(Vector3.Zero, .2f, 96, 192);
        var partner = Here(new Shell(ball.Moved(Matrix4x4.CreateScale(flat) * Matrix4x4.CreateTranslation(middle)) with { Normals = ball.Moved(Matrix4x4.CreateScale(Vector3.One / flat)).Normals }, 1));
        var (contact, drag) = Contact("j_te_l", partner);
        var palm = contact.Palm;
        float most = 0, front = -1;
        int frames = 0;
        Vector3? was = null;
        for (int i = 0; i <= 160; i++)
        {
            var at = middle + new Vector3(.012f, .008f, -.1f + i * .001f);
            var aim = at - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
            var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, false);
            drag.Keep();
            if (contact.Last is not { Snapped: true, OutOfReach: false }) { was = null; continue; }
            frames++;
            var centre = palm.CentreOf(pose[palm.Hand]);
            if (was is { } before) most = MathF.Max(most, Vector3.Distance(before, centre));
            // How far behind the middle the palm is where the nearest skin already is the back's.
            if (at.Z > middle.Z && at.Z < middle.Z + .02f) front = MathF.Max(front, centre.Z - middle.Z);
            was = centre;
        }
        Check("a palm dragged through a body keeps to its side until the other is clearly nearer, and goes there steadily", frames > 140 && front > -1 && front < 0 && most < APace,
            $"{frames} frames on it, {Mm(front)} behind the middle just past it, {Mm(most)} a step at most");
    }

    // How far the palm, the fingertip or the elbow that went farthest did from one pose to another.
    static float Went(PalmRig palm, MotionTransform[] a, MotionTransform[] b) => palm.Fingers.Chains.Select(c => Vector3.Distance(PalmRig.Points(c, a)[^1], PalmRig.Points(c, b)[^1]))
        .Append(Vector3.Distance(palm.CentreOf(a[palm.Hand]), palm.CentreOf(b[palm.Hand]))).Append(Vector3.Distance(a[palm.Forearm].Position, b[palm.Forearm].Position)).Max();

    static void DeepPalmStaysCalm()
    {
        // Under a fold round a partner's middle, across it and along it: a whole step along the skin goes past the fold's bottom there, and from its other side back again.
        Vector3 middle = new(.15f, 1.2f, .5f), fold = middle - Vector3.UnitZ * .105f;
        static float Radius(float y) => .15f * MathF.Sqrt(1 - y * y / .04f) - .045f * MathF.Exp(-y * y / 9e-4f);
        var round = Rings(Vector3.UnitY, [.. Enumerable.Range(-99, 199).Select(i => (middle + Vector3.UnitY * i * .002f, 0f, 1f))], 1, 192);
        var (corners, normals) = ((Vector3[])round.Positions.Clone(), (Vector3[])round.Normals.Clone());
        for (int i = 0; i < corners.Length; i++)
        {
            float y = corners[i].Y - middle.Y;
            corners[i] += normals[i] * (Radius(y) - 1);
            normals[i] = Vector3.Normalize(normals[i] - Vector3.UnitY * (Radius(y + 1e-4f) - Radius(y - 1e-4f)) / 2e-4f);
        }
        var partner = Here(new Shell(round with { Positions = corners, Normals = normals }, 1));
        var (contact, drag) = Contact("j_te_l", partner);
        var palm = contact.Palm;
        Vector3[] stops = [fold - Vector3.UnitZ * .05f, fold + Vector3.UnitZ * .03f, fold + new Vector3(0, .012f, .03f), fold + new Vector3(.03f, .004f, .03f), fold + new Vector3(-.03f, -.01f, .03f)];
        int frames = 0, back = 0;
        float most = 0;
        Vector3? was = null, by = null, plainWas = null, plainBy = null;
        for (int leg = 1; leg < stops.Length; leg++)
            for (int i = 1, n = (int)(Vector3.Distance(stops[leg - 1], stops[leg]) * 500); i <= n; i++)
            {
                var aim = Vector3.Lerp(stops[leg - 1], stops[leg], i / (float)n) - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
                var plain = drag.MoveTo(Whole.Pose, aim, 0);
                Vector3 centre = palm.CentreOf(contact.Apply(Whole.Pose, plain, aim, 0, false)[palm.Hand]), dragged = palm.CentreOf(plain[palm.Hand]);
                drag.Keep();
                if (contact.Last is { Snapped: true, OutOfReach: false }) frames++;
                var (went, plainly) = (centre - was, dragged - plainWas);
                if (went is { } now && by is { } before && Vector3.Dot(now, before) < 0 && Vector3.Dot(plainly!.Value, plainBy!.Value) > 0 && MathF.Min(now.Length(), before.Length()) is var turn)
                    (back, most) = (back + (turn > .002f ? 1 : 0), MathF.Max(most, turn));
                (was, by, plainWas, plainBy) = (centre, went, dragged, plainly);
            }
        Check("a palm deep under a fold doesn't go to and fro while the mouse goes on", frames > 70 && back == 0, $"{frames} frames on it, {back} times back by over 2 mm, {Mm(most)} at most");
    }

    static void SpotOutOfReachIsLeft()
    {
        // A partner as far off as the arm goes: the skin in front is in reach, that at the back, where the palm was, isn't.
        Vector3 middle = new(.15f, 1.2f, .5f), flat = new(1, 1, .45f);
        var ball = Ball(Vector3.Zero, .2f, 96, 192);
        var partner = Here(new Shell(ball.Moved(Matrix4x4.CreateScale(flat) * Matrix4x4.CreateTranslation(middle)) with { Normals = ball.Moved(Matrix4x4.CreateScale(Vector3.One / flat)).Normals }, 1));
        foreach (bool full in new[] { false, true })
        {
            var (contact, drag) = Contact("j_te_l", partner);
            var palm = contact.Palm;
            var aim = AimFor(drag, palm, middle + new Vector3(0, 0, -.02f));
            var plain = drag.MoveTo(Whole.Pose, aim, 0);
            var back = partner.Closest(middle + Vector3.UnitZ * .1f, .1f)!.Value;
            contact.Apply(Whole.Pose, plain, aim, 0, false);
            drag.Keep();
            drag.Way.Palm = drag.Way.Palm! with { On = back, Turned = null };
            var pose = contact.Apply(Whole.Pose, plain, aim, 0, full);
            var on = drag.Way.PalmTried!.On;
            Check($"a spot the arm doesn't reach is left for the nearest skin{(full ? ", on release too" : "")}", back.Point.Z > middle.Z + .08f && contact.Last is { Snapped: true, OutOfReach: false, Lifted: < .02f } && on is { } at && at.Point.Z < middle.Z,
                $"on {on?.Point}, {Mm(contact.Last!.Lifted)} lifted; {Describe(contact.Last)}");
        }
        // The stretched arm's palm 4 cm off the skin: nothing in reach, nothing to go on from.
        var (far, stretched) = Contact("j_te_l", partner);
        var beyond = middle + Vector3.UnitZ;
        var reaching = stretched.MoveTo(Whole.Pose, beyond, 0);
        far.Surface = Here(new Shell(ball.Moved(Matrix4x4.CreateTranslation(far.Palm.CentreOf(reaching[far.Palm.Hand]) + Vector3.UnitZ * .24f)), 1));
        far.Apply(Whole.Pose, reaching, beyond, 0, false);
        Check("a spot out of reach isn't kept", far.Last is { Snapped: true, OutOfReach: true } && stretched.Way.PalmTried!.On == null, Describe(far.Last));
    }

    static void ContactComesInSteadily()
    {
        // The bodies are read, or contact is switched on again, with the hand already near the skin. A program then keeps every frame, but asks the contact for none before.
        Vector3 middle = new(.15f, 1.2f, .5f);
        var partner = Here(new Shell(Ball(middle, .16f, 96, 192), 1));
        foreach (bool again in new[] { false, true })
            foreach (bool asked in new[] { false, true })
            {
                var (contact, drag) = Contact("j_te_l", null);
                var palm = contact.Palm;
                float most = 0;
                int on = 0;
                MotionTransform[]? was = null;
                for (int i = 0; i <= 150; i++)
                {
                    var aim = middle + new Vector3(.02f, (MathF.Max(i, 90) - 90) * .001f, -.29f + MathF.Min(i, 90) * .001f) - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
                    bool with = i >= 95 || again && i < 80;
                    contact.Surface = with ? partner : null;
                    var plain = drag.MoveTo(Whole.Pose, aim, 0);
                    var pose = with || asked ? contact.Apply(Whole.Pose, plain, aim, 0, false) : plain;
                    drag.Keep();
                    if (i >= 95) most = MathF.Max(most, Went(palm, was!, pose));
                    if (i >= 95 && contact.Last is { Snapped: true, OutOfReach: false }) on++;
                    was = pose;
                }
                Check($"contact that comes in during a drag{(again ? " again" : "")} takes hold only as fast as the mouse goes{(asked ? ", asked without bodies before" : "")}", on > 50 && most < APace, $"{on} frames on it, {Mm(most)} a step at most");
            }
    }

    static void HandGetsThereAtRest()
    {
        // The mouse stops just after contact took hold.
        Vector3 middle = new(.15f, 1.2f, .5f);
        foreach (bool whole in new[] { false, true })
        {
            var (contact, drag) = Contact("j_te_l", Here(new Shell(Ball(middle, .16f, 96, 192), 1)), whole);
            var palm = contact.Palm;
            MotionTransform[] Shown(int i, bool full = false)
            {
                var aim = middle + new Vector3(.02f, 0, -.29f + i * .001f) - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
                var pose = contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, full);
                if (!full) drag.Keep();
                return pose;
            }
            int stop = 0, frames = 0;
            MotionTransform[] was = Shown(0);
            for (; !contact.Last!.Going && stop < 150;) was = Shown(++stop);
            for (int i = 0; i < 3; i++) was = Shown(++stop);
            bool going = contact.Last.Going, still = Went(palm, was, Shown(stop)) < 1e-5f;
            contact.LeastWay = .001f;
            float most = 0, away = Went(palm, was, Shown(stop, true));
            do
            {
                var next = Shown(stop);
                (most, was) = (MathF.Max(most, Went(palm, was, next)), next);
            } while (contact.Last.Going && ++frames < 300);
            float left = Vector3.Distance(palm.CentreOf(was[palm.Hand]), palm.CentreOf(Shown(stop, true)[palm.Hand]));
            Check($"a hand on its way gets there with the mouse at rest{(whole ? ", the whole arm's too" : "")}", going && still && away > .01f && frames is > 1 and < 100 && most < APace && left < .003f,
                $"{Mm(away)} to go, there after {frames} frames, {Mm(most)} a step at most, then let go {Mm(left)}");
        }
    }
    static void ContactKeepsScales()
    {
        // A bone scaled to 0 hides itself alone.
        foreach (string hidden in new[] { "j_hito_a_l", "j_te_l", "j_ude_b_l" })
        {
            var pose = (MotionTransform[])Whole.Pose.Clone();
            pose[Whole.At(hidden)] = pose[Whole.At(hidden)] with { Scale = Vector3.Zero };
            var (contact, drag) = Contact("j_te_l", Here(new Shell(Torso)));
            bool kept = true;
            for (int i = 0; i <= 20; i++)
            {
                var aim = OnChest + new Vector3(0, 0, .04f - i * .003f);
                var plain = drag.MoveTo(pose, aim, 0);
                var given = contact.Apply(pose, plain, aim, 0, i == 20);
                if (i < 20) drag.Keep();
                kept &= Enumerable.Range(0, pose.Length).All(b => given[b].Scale == pose[b].Scale);
            }
            Check($"contact with {hidden} scaled to 0 leaves every bone its scale", kept && contact.Last is { Snapped: true }, $"{contact.Last}");
        }
    }

    static void LettingGoCostsNoWholeArm()
    {
        // A whole arm's solve takes up to 10 ms on a heavy body: where the limb gets there from the drag's own pose, letting go asks for none but the drag's own once more.
        Vector3 middle = new(.15f, 1.2f, .5f);
        var partner = Here(new Shell(Ball(middle, .16f, 96, 192), 1));
        int hand = Whole.At("j_te_l"), most = 0, releases = 0, others = 0;
        for (int i = 0; i <= 8; i++)
        {
            var drag = new Watched(ContactArm.Whole(Whole.Rig, "j_te_l")!, hand);
            var contact = HandContactDrag.For(Whole.Rig, "j_te_l", drag, ContactArm.Limb(Whole.Rig, "j_te_l"))!;
            (contact.Surface, contact.OwnActor, contact.FullBudget, contact.LiftBudget, contact.OtherBudget) = (partner, Own, 1e6, 1e6, 1e6);
            var palm = contact.Palm;
            var aim = middle + new Vector3(.02f, -.06f + i * .015f, -.15f) - palm.CentreOf(Whole.Pose[palm.Hand]) + Whole.Pose[palm.Hand].Position;
            var plain = drag.MoveTo(Whole.Pose, aim, 0);
            int before = drag.Hands.Count;
            contact.Apply(Whole.Pose, plain, aim, 0, true);
            if (contact.Last is not { Snapped: true, OutOfReach: false }) continue;
            releases++;
            most = Math.Max(most, drag.Hands.Count - before);
            if (Vector3.Distance(drag.Hands[^1], plain[hand].Position) > 1e-5f) others++;
        }
        Check("letting go solves the whole arm no more than once, the drag's own", releases > 5 && most <= 1 && others == 0, $"{releases} let go, {most} solves at most, {others} ending on another one");
    }

    static void LettingGoKeepsTheTurn()
    {
        var surface = Here(new Shell(Torso));
        foreach (bool whole in new[] { false, true })
        {
            int releases = 0, turned = 0, inside = 0;
            float most = 0;
            foreach (var way in new Vector3[] { new(1, 0, 0), new(0, 1, 0), new(1, 1, 0), new(1, -1, 0) })
                foreach (int sign in new[] { 1, -1 })
                {
                    var (contact, drag) = Contact("j_te_l", surface, whole);
                    contact.FullBudget = contact.LiftBudget = contact.OtherBudget = 1e6;
                    for (int i = -150; i <= 150; i++)
                    {
                        var aim = OnChest + way * sign * i * .001f;
                        MotionTransform[] Solve(bool full) => contact.Apply(Whole.Pose, drag.MoveTo(Whole.Pose, aim, 0), aim, 0, full);
                        var shown = Solve(false);
                        // A hand still on its way to the turn it goes for ends that way when let go.
                        float going = drag.Way.PalmTried!.Turned is { } goes ? Degrees(shown[contact.Palm.Hand].Rotation, goes.Rotation) : 0;
                        if (i % 5 == 0 && contact.Last is { Snapped: true, OutOfReach: false })
                        {
                            var left = Solve(true);
                            if (contact.Last is { OutOfReach: false } result)
                            {
                                releases++;
                                float by = Degrees(shown[contact.Palm.Hand].Rotation, left[contact.Palm.Hand].Rotation) - going;
                                most = MathF.Max(most, by);
                                if (by > HandContactDrag.FineTurns[^1] + 5) turned++;
                                if (result.InsideFinger != null) inside++;
                            }
                            Solve(false);
                        }
                        drag.Keep();
                    }
                }
            Check($"a palm let go stays turned as it was shown{(whole ? ", a whole arm's too" : "")}", releases > 200 && turned == 0 && inside == 0, $"{turned} of {releases} turned away, {most:F0} degrees at most, {inside} with a finger inside");
        }
    }

    // --- limbs swung out of a body ---

    /// <summary>Seated: both thighs level and forward, the shins down.</summary>
    static readonly Doll Seated = Sit();

    static Doll Sit()
    {
        var (local, model) = (MotionMath.LocalSpace(Bare.Rig, Bare.Pose), (MotionTransform[])Bare.Pose.Clone());
        foreach (string side in new[] { "_l", "_r" })
        {
            var (chain, rest) = PinSolver.Limb(Bare.Rig, "j_asi_d" + side);
            PinSolver.Reach(Bare.Rig, local, model, chain, Bare.Place("j_asi_a" + side) + new Vector3(0, -.36f, .40f), rest);
        }
        return new(Bare.Rig, model);
    }

    /// <summary>A drag of one of the doll's limbs on a pose, and a body it keeps out of.</summary>
    sealed class Kick
    {
        readonly Doll doll;
        readonly PinChain chain;
        readonly LimbRest rest;
        readonly IArmObstacle body;
        public LimbClear Clear { get; private set; }
        public PinChain Chain => chain;

        /// <param name="seen">The doll's pose as drawn, the surface's; null for as it is.</param>
        public Kick(Doll doll, string end, ContactSurface surface, MotionTransform[]? seen = null)
        {
            this.doll = doll;
            (chain, rest) = PinSolver.Limb(doll.Rig, end);
            body = new PosedSurface(surface, doll.Rig, doll.Pose, chain.Bones, Own, triangles: true, limb: LimbBones.Of(doll.Rig, end), drawn: seen == null ? null : DrawnPose.For(doll.Rig, doll.Pose, seen));
            Clear = LimbClear.For(doll.Rig, end, doll.Pose, body)!;
        }

        /// <summary>Forgets the side, as a new drag does.</summary>
        public Kick Fresh()
        {
            Clear = LimbClear.For(doll.Rig, doll.Rig.Bones[chain.End].Name, doll.Pose, body)!;
            return this;
        }

        public MotionTransform[] Solve(Vector3 move, float bend)
        {
            var (local, model) = (MotionMath.LocalSpace(doll.Rig, doll.Pose), (MotionTransform[])doll.Pose.Clone());
            PinSolver.Reach(doll.Rig, local, model, chain, doll.Pose[chain.End].Position + move, rest, 1, bend);
            return model;
        }

        public (MotionTransform[] Plain, MotionTransform[] Pose, LimbClearing Did) Drag(Vector3 move, float bend)
        {
            var plain = Solve(move, bend);
            var pose = Clear.Apply(plain);
            return (plain, pose, Clear.Last);
        }

        /// <summary>The smallest swing either way, in steps of a tenth of a degree, that leaves the limb out of the body; NaN for none.</summary>
        public float Smallest(MotionTransform[] plain)
        {
            Vector3 root = plain[chain.Root].Position, axis = Vector3.Normalize(plain[chain.End].Position - root);
            for (float angle = 0; angle <= 90; angle += .1f)
                foreach (float a in new[] { angle, -angle })
                {
                    var (local, model) = (MotionMath.LocalSpace(doll.Rig, plain), (MotionTransform[])plain.Clone());
                    PinSolver.HoldTurn(doll.Rig, local, model, chain.Root, Quaternion.CreateFromAxisAngle(axis, a * MathF.PI / 180) * plain[chain.Root].Rotation);
                    if (Clear.Sinking(model) <= LimbClear.Sinks) return a;
                }
            return float.NaN;
        }

        /// <summary>What has to be as the plain solve had it: the end's place and turn and the middle joint's bend, every other bone, and the ranges.</summary>
        public string Broken(MotionTransform[] plain, MotionTransform[] pose)
        {
            var rig = doll.Rig;
            var (was, now, begun) = (MotionMath.LocalSpace(rig, plain), MotionMath.LocalSpace(rig, pose), MotionMath.LocalSpace(rig, doll.Pose));
            var wrong = new List<string>();
            float moved = Vector3.Distance(plain[chain.End].Position, pose[chain.End].Position), turned = Degrees(plain[chain.End].Rotation, pose[chain.End].Rotation);
            if (moved > 1e-5f || turned > .05f) wrong.Add($"the end moved {Mm(moved)} and turned {turned:F3}");
            if (Degrees(was[chain.Mid].Rotation, now[chain.Mid].Rotation) > .05f) wrong.Add("the middle joint bent");
            for (int b = 0; b < pose.Length; b++)
                if (b != chain.Root && !PinChains.IsBelow(rig, b, chain.Root) && pose[b] != plain[b]) wrong.Add($"{rig.Bones[b].Name} changed");
            foreach (int b in new[] { chain.Root, chain.End })
                if (JointLimits.For(rig, b) is { } limit && rig.Bones[b].Reference.Rotation is var rest && JointLimits.Angles(rest, now[b].Rotation) is var angles &&
                    MathF.Min(JointLimits.Excess(limit, angles, JointLimits.Angles(rest, begun[b].Rotation)), JointLimits.Excess(limit, angles, JointLimits.Angles(rest, was[b].Rotation))) is var past && past > .05f)
                    wrong.Add($"{rig.Bones[b].Name} {past:F2} past its range");
            return string.Join(", ", wrong);
        }
    }

    static Shell[] SeatedBody => [OwnTorso, .. Limbs(Seated.Pose, Seated)];

    // A partner's thigh, level, beside the left knee and across the way it is pushed.
    static Shell[] PartnersThigh => [On(Capsule(new(.26f, .55f, .5f), new(.26f, .95f, .15f), .07f), "j_asi_a_l", 1)];

    static void ScalesStay()
    {
        var kick = new Kick(Seated, "j_asi_d_l", Here(SeatedBody));
        MotionTransform[] plain = [.. kick.Solve(default, 40).Select((bone, b) => bone with { Scale = new(1 + .01f * b, 1, b % 3) })];
        var pose = kick.Clear.Apply(plain);
        Check("a swung limb's bones keep their scales, none at all included", kick.Clear.Last.Angle != 0 && pose.Zip(plain).All(b => b.First.Scale == b.Second.Scale), $"{kick.Clear.Last}");
    }

    static void KneeOutOfTheOtherThigh()
    {
        foreach (var (where, shells, bend) in new[] { ("the other thigh", SeatedBody, 1), ("a partner's thigh", [.. SeatedBody, .. PartnersThigh], -1) })
            foreach (bool scaled in new[] { false, true })
            {
                var kick = new Kick(Seated, "j_asi_d_l", scaled ? Out(shells) : Here(shells));
                float deepest = 0, left = 0, off = 0;
                int pushed = 0;
                var broken = new List<string>();
                for (int i = 1; i <= 12; i++)
                    foreach (var move in new Vector3[] { default, new(0, .05f, .02f), new(-.02f * bend, 0, 0) })
                    {
                        var (plain, pose, did) = kick.Fresh().Drag(move, bend * 5 * i);
                        if (did.Before <= LimbClear.Sinks) continue;
                        pushed++;
                        (deepest, left) = (MathF.Max(deepest, did.Before), MathF.Max(left, did.After));
                        if (kick.Broken(plain, pose) is { Length: > 0 } wrong) broken.Add(wrong);
                        off = MathF.Max(off, MathF.Abs(MathF.Abs(did.Angle) - MathF.Abs(kick.Smallest(plain))));
                    }
                string name = $"a knee pushed into {where}{(scaled ? ", both at 0.85, turned and far out" : "")}";
                Check(name + " comes out", pushed > 15 && deepest > .02f && left <= LimbClear.Sinks + .0003f, $"{pushed} pushed in, up to {Mm(deepest)}, left {Mm(left)}");
                Check(name + ": the foot, the knee's bend and the ranges kept", broken.Count == 0, string.Join("; ", broken.Take(3)));
                Check(name + ": by the smallest swing that does", off < .75f, $"{off:F2} degrees off brute force");
            }
    }

    static void SwingKeepsItsSide()
    {
        // A post the knee is pushed onto head on: past its middle the other side is the shorter way out.
        Vector3 hip = Seated.Place("j_asi_a_l"), knee = Seated.Place("j_asi_b_l"), foot = Seated.Place("j_asi_d_l");
        var line = Vector3.Normalize(foot - hip);
        var out_ = Vector3.Normalize(knee - hip - Vector3.Dot(knee - hip, line) * line);
        var post = Here(On(Capsule(knee + out_ * .06f - line * .3f, knee + out_ * .06f + line * .3f, .05f), "j_kosi", 1));
        var kick = new Kick(Seated with { Pose = kickedAside(40) }, "j_asi_d_l", post);
        MotionTransform[] kickedAside(float bend)
        {
            var (chain, rest) = PinSolver.Limb(Seated.Rig, "j_asi_d_l");
            var (local, model) = (MotionMath.LocalSpace(Seated.Rig, Seated.Pose), (MotionTransform[])Seated.Pose.Clone());
            PinSolver.Reach(Seated.Rig, local, model, chain, Seated.Place("j_asi_d_l"), rest, 1, bend);
            return model;
        }
        var angles = Enumerable.Range(0, 80).Select(i => kick.Drag(default, -i).Did.Angle).ToArray();
        int first = Array.FindIndex(angles, a => MathF.Abs(a) > 1), last = Array.FindLastIndex(angles, a => MathF.Abs(a) > 1);
        int side = first < 0 ? 0 : MathF.Sign(angles[first]);
        Check("a knee pushed on through stays on the side it was swung to", side != 0 && last > first + 10 && angles.All(a => MathF.Abs(a) <= 1 || MathF.Sign(a) == side), string.Join(" ", angles.Select(a => a.ToString("F0"))));
        var other = kick.Fresh().Drag(default, -last).Did.Angle;
        Check("a drag that comes there at once takes the shorter way", MathF.Sign(other) == -side && MathF.Abs(other) < MathF.Abs(angles[last]), $"{other:F1} against {angles[last]:F1}");
    }

    static void SwingAtTheEdgeAndKept()
    {
        var plain = new Kick(Seated, "j_asi_d_l", Here(SeatedBody)).Solve(default, 0);
        var chain = PinSolver.Limb(Seated.Rig, "j_asi_d_l").Chain;
        // The swing chosen, in degrees, where only up to so many degrees may be and a swing sinks as told.
        float Least(float edge, Func<float, float> sunk, float last)
        {
            var (local, model) = (MotionMath.LocalSpace(Seated.Rig, plain), (MotionTransform[])plain.Clone());
            var line = plain[chain.End].Position - plain[chain.Root].Position;
            float Turned() => Degrees(model[chain.Root].Rotation, plain[chain.Root].Rotation);
            return new SwingOut(Seated.Rig, local, model, chain.Root, line, local[chain.Root].Rotation).Least(() => Turned() <= edge, cost => cost + MathF.Pow(sunk(Turned()), 2), 0, last * MathF.PI / 180, MathF.PI / 2) * 180 / MathF.PI;
        }
        foreach (float edge in new[] { 6.1f, 11.3f, 14.9f })
            Check($"a swing goes to the edge of what may be, {edge} degrees", MathF.Abs(MathF.Abs(Least(edge, a => .05f - a * .001f, 0)) - edge) < .05f, $"{Least(edge, a => .05f - a * .001f, 0):F2}");
        // Two hollows, at 5 and at 12.5 degrees, one a little or a lot deeper than the other.
        Func<float, float> Hollows(float first, float second) => a => MathF.Min(first + MathF.Abs(a - 5) * .002f, second + MathF.Abs(a - 12.5f) * .002f);
        float free = MathF.Abs(Least(20, Hollows(.0020f, .0021f), 0)), sign = MathF.Sign(Least(20, Hollows(.0020f, .0021f), 0));
        Check("alone the better of two swings is taken", MathF.Abs(free - 5) < .2f && MathF.Abs(MathF.Abs(Least(20, Hollows(.0021f, .0020f), 0)) - 12.5f) < .2f, $"{free:F2}");
        Check("the one kept stays until the other is clearly better", MathF.Abs(Least(20, Hollows(.0020f, .0021f), sign * 13) - sign * 12.5f) < .2f && MathF.Abs(MathF.Abs(Least(20, Hollows(.0010f, .0021f), sign * 13)) - 5) < .2f,
            $"{Least(20, Hollows(.0020f, .0021f), sign * 13):F2}, {Least(20, Hollows(.0010f, .0021f), sign * 13):F2}");
        // What is kept is one number, which whoever tries a pose can put back.
        var kick = new Kick(Seated, "j_asi_d_l", Here(SeatedBody));
        kick.Drag(default, 30);
        float kept = kick.Clear.Kept;
        var once = kick.Drag(default, 40).Pose;
        kick.Drag(default, 5);
        kick.Clear.Kept = kept;
        Check("the swing kept put back, the same pose gives the same answer", MathF.Abs(kept) > 1 && kick.Drag(default, 40).Pose.SequenceEqual(once), $"{kept:F2}");
    }

    static void ClearInSmallSteps()
    {
        foreach (var (where, shells, bend, move) in new[]
        {
            ("the other thigh", SeatedBody, 60f, new Vector3(-.03f, .05f, .02f)),
            ("a partner's thigh", [.. SeatedBody, .. PartnersThigh], -60f, new Vector3(.03f, .05f, .02f)),
        })
            foreach (bool scaled in new[] { false, true })
            {
                var kick = new Kick(Seated, "j_asi_d_l", scaled ? Out(shells) : Here(shells));
                const int steps = 2000;
                MotionTransform[]? last = null, lastPlain = null;
                float jump = 0, plainJump = 0, left = 0, most = 0;
                int flips = 0, side = 0, pushed = 0;
                for (int i = 0; i <= steps; i++)
                {
                    // In and out again.
                    float t = (1 - MathF.Cos(MathF.Tau * i / steps)) / 2;
                    var (plain, pose, did) = kick.Drag(move * t, bend * t);
                    if (last != null)
                    {
                        jump = MathF.Max(jump, Vector3.Distance(last[kick.Chain.Mid].Position, pose[kick.Chain.Mid].Position));
                        plainJump = MathF.Max(plainJump, Vector3.Distance(lastPlain![kick.Chain.Mid].Position, plain[kick.Chain.Mid].Position));
                    }
                    if (did.Angle != 0) pushed++;
                    if (MathF.Abs(did.Angle) > 1)
                    {
                        if (side != 0 && MathF.Sign(did.Angle) != side) flips++;
                        side = MathF.Sign(did.Angle);
                    }
                    (left, most) = (MathF.Max(left, did.After), MathF.Max(most, MathF.Abs(did.Angle)));
                    (last, lastPlain) = (pose, plain);
                }
                Check($"a knee into {where} and back in 2,000 steps{(scaled ? " at 0.85" : "")}: no jump, no flip, never deep", pushed > 800 && jump < .001f && flips == 0 && left <= LimbClear.Sinks + .0003f,
                    $"{pushed} swung, up to {most:F1} degrees; the knee {Mm(jump)} a step at most, {Mm(plainJump)} without; left {Mm(left)}");
            }
    }

    static void ClearLimbStays()
    {
        var kick = new Kick(Seated, "j_asi_d_l", Here(SeatedBody));
        var (plain, pose, did) = kick.Drag(new(.05f, .05f, .05f), -10);
        Check("a leg clear of everything is left as solved, the very pose", ReferenceEquals(plain, pose) && did.Angle == 0 && did.Before <= LimbClear.Sinks, $"{did}");
        Check("only a hand or a foot ends a limb", LimbClear.For(Seated.Rig, "j_kao", Seated.Pose, new Still()) == null);
    }

    sealed class Still : IArmObstacle
    {
        public int Parts => 0;
        public float Depth(int part, Vector3 point, float radius, ReadOnlySpan<MotionTransform> model) => 0;
    }

    static void NoDeeperThanItBegan()
    {
        // The drag begins with the knee 2 cm in the other thigh: it isn't pushed out, and let no deeper.
        var kick = new Kick(Seated, "j_asi_d_l", Here(SeatedBody));
        var begun = Enumerable.Range(0, 61).Select(b => kick.Solve(default, b)).First(p => kick.Clear.Sinking(p) > .02f);
        var from = new Kick(Seated with { Pose = begun }, "j_asi_d_l", new(Surface([OwnTorso, .. Limbs(Seated.Pose, Seated)]), Matrix4x4.Identity));
        var (plain, pose, did) = from.Drag(new(0, .002f, 0), 0);
        Check("a leg already in the other isn't pushed out by the next drag", ReferenceEquals(plain, pose), $"{did}");
        var deeper = from.Drag(default, 25);
        Check("and is let no deeper than it began", deeper.Did.Before > .01f && deeper.Did.After <= LimbClear.Sinks + .0003f, $"{deeper.Did}");
    }

    static void LeastBadWhenNothingClears()
    {
        // A partner's bulk all round the knee: no way out, only less deep ones.
        var knee = Seated.Place("j_asi_b_l");
        var wide = new Kick(Seated with { Pose = Bare.Pose }, "j_asi_d_l", Here(On(Ball(knee + new Vector3(.05f, 0, 0), .28f), "j_kosi", 1)));
        var move = Seated.Place("j_asi_d_l") - Bare.Place("j_asi_d_l");
        var (plain, pose, did) = wide.Drag(move, 0);
        Check("where nothing clears it the limb sinks no deeper than unswung, the foot in its place", did.Before > .05f && did.After > LimbClear.Sinks && did.After <= did.Before + 1e-5f && wide.Broken(plain, pose) == "", $"{did} {wide.Broken(plain, pose)}");
    }

    static void ElbowOutOfTheTorso()
    {
        // The hand in front of the belly, the elbow turned in through the side.
        var kick = new Kick(Whole, "j_te_l", Here([.. BodyShells, .. Limbs(Whole.Pose, Whole)]));
        var move = new Vector3(.12f, 1.12f, .22f) - Whole.Place("j_te_l");
        int pushed = 0;
        float deepest = 0, left = 0;
        var broken = new List<string>();
        for (int bend = -80; bend <= 80; bend += 5)
        {
            var (plain, pose, did) = kick.Fresh().Drag(move, bend);
            // Turned right through the body no swing in its range brings it out.
            if (did.Before <= LimbClear.Sinks || float.IsNaN(kick.Smallest(plain))) continue;
            pushed++;
            (deepest, left) = (MathF.Max(deepest, did.Before), MathF.Max(left, did.After));
            if (kick.Broken(plain, pose) is { Length: > 0 } wrong) broken.Add($"{bend}: {wrong}");
        }
        Check("an elbow turned into the side comes out, the hand kept", pushed >= 3 && deepest > .01f && left <= LimbClear.Sinks + .0003f && broken.Count == 0, $"{pushed} pushed in, up to {Mm(deepest)}, left {Mm(left)}; {string.Join("; ", broken.Take(3))}");
    }

    static void DrawnPoseFollowsAProfile()
    {
        var (rig, start) = (Whole.Rig, Whole.Pose);
        Check("a pose drawn as it is built needs no drawn one", DrawnPose.For(rig, start, [.. start]) == null);
        var random = new Random(5);
        float worst = 0, apart = 0, turned = 0, off = 0, again = 0;
        string where = "";
        foreach (var profile in Profile.All)
        {
            var drawn = DrawnPose.For(rig, start, profile.On(rig, start))!;
            for (int i = 0; i < 40; i++)
            {
                // Every joint of the trunk and the limbs turned, the hips moved.
                var (local, model) = (MotionMath.LocalSpace(rig, start), (MotionTransform[])start.Clone());
                foreach (string bone in new[] { "j_kosi", "j_sebo_a", "j_sebo_b", "j_asi_a_l", "j_asi_b_l", "j_ude_a_l", "j_ude_b_l", "j_te_l" })
                {
                    var axis = Vector3.Normalize(new Vector3(random.NextSingle(), random.NextSingle(), random.NextSingle()) - new Vector3(.5f));
                    int b = Whole.At(bone);
                    if (bone == "j_kosi") local[b] = local[b] with { Position = local[b].Position + axis * .2f };
                    PinSolver.HoldTurn(rig, local, model, b, Quaternion.Normalize(Quaternion.CreateFromAxisAngle(axis, random.NextSingle() * 1.2f) * model[b].Rotation));
                }
                var (told, truth) = (drawn.Of(model), profile.On(rig, model));
                for (int b = 0; b < truth.Length; b++)
                {
                    if (Vector3.Distance(told[b].Position, truth[b].Position) is var miss && miss > worst) (worst, where) = (miss, $"{profile.Name}, {rig.Bones[b].Name}");
                    turned = MathF.Max(turned, Degrees(told[b].Rotation, truth[b].Rotation));
                    apart = MathF.Max(apart, Vector3.Distance(model[b].Position, truth[b].Position));
                }
                // One constant shift from each built bone, as a simpler way would have it.
                var seen = profile.On(rig, start);
                foreach (int b in new[] { Whole.At("j_asi_b_l"), Whole.At("j_ude_b_l") })
                    off = MathF.Max(off, Vector3.Distance(truth[b].Position, model[b].Position + Vector3.Transform(seen[b].Position - start[b].Position, Quaternion.Normalize(model[b].Rotation * Quaternion.Inverse(start[b].Rotation)))));
                int leg = Whole.At("j_asi_a_l");
                PinSolver.HoldTurn(rig, local, model, leg, Quaternion.Normalize(Quaternion.CreateFromAxisAngle(Vector3.UnitX, .3f) * model[leg].Rotation));
                drawn.Refresh(model, told, [.. Enumerable.Range(0, told.Length).Where(b => b == leg || PinChains.IsBelow(rig, b, leg))]);
                again = MathF.Max(again, told.Zip(drawn.Of(model)).Max(b => Vector3.Distance(b.First.Position, b.Second.Position)));
            }
        }
        Check("any pose is told where a Customize+ profile draws it", worst < .0005f && turned < .1f && apart > .1f, $"{Mm(worst)} and {turned:F3} degrees off at most ({where}), drawn up to {Mm(apart)} from the built bones; {Mm(off)} by one shift a bone");
        Check("a limb brought up to date is the whole pose anew", again < 1e-6f, Mm(again));
    }

    // Profiles made at random, one leg and arm of them: with nothing handed on, or all three alike, or any of them, each bone's change told apart from its parent's.
    static void DrawnPoseTellsWhatIsHandedOn()
    {
        var (rig, start) = (Whole.Rig, Whole.Pose);
        string[] bones = ["j_kosi", "j_asi_a_*", "j_asi_b_*", "j_sebo_a", "j_sebo_b", "j_sako_*", "j_ude_a_*", "j_ude_b_*", "j_te_*"];
        foreach (var (kind, most) in new[] { ("nothing", 0), ("a scale", 4), ("all or nothing", 4), ("anything", 12) })
        {
            int wrong = 0, made = 0;
            float worst = 0;
            string where = "";
            for (int n = 0; n < 300; n++)
            {
                var random = new Random(n);
                Vector3 Any(float by) => new Vector3(random.NextSingle() * 2 - 1, random.NextSingle() * 2 - 1, random.NextSingle() * 2 - 1) * by;
                bool Maybe(float share) => random.NextSingle() < share;
                var edits = new List<Profile.Edit>();
                foreach (string bone in bones)
                {
                    if (!Maybe(.4f)) continue;
                    var scale = Maybe(.5f) ? Vector3.One + Any(.25f) : new Vector3(1 + (random.NextSingle() * 2 - 1) * .3f);
                    var (shift, turn, on) = (Maybe(.4f) ? Any(.02f) : default, Maybe(.3f) ? Any(10) : default, Maybe(.5f));
                    edits.Add(kind switch
                    {
                        "nothing" => new(bone, scale, shift, turn),
                        "a scale" => new(bone, scale, HandsScale: on),
                        "all or nothing" => new(bone, scale, shift, turn, on, on, on),
                        _ => new(bone, scale, shift, turn, Maybe(.4f), Maybe(.4f), Maybe(.4f)),
                    });
                }
                if (edits.Count == 0) continue;
                made++;
                var profile = new Profile("made up", [.. edits]);
                var (local, model) = (MotionMath.LocalSpace(rig, start), (MotionTransform[])start.Clone());
                foreach (string bone in new[] { "j_asi_a_l", "j_asi_b_l", "j_ude_a_l", "j_ude_b_l" })
                    PinSolver.HoldTurn(rig, local, model, Whole.At(bone), Quaternion.Normalize(Quaternion.CreateFromAxisAngle(Vector3.Normalize(Any(1)), 1) * model[Whole.At(bone)].Rotation));
                var (told, truth) = (DrawnPose.For(rig, start, profile.On(rig, start))?.Of(model) ?? model, profile.On(rig, model));
                float off = new[] { "j_asi_a_l", "j_asi_b_l", "j_asi_d_l", "j_ude_a_l", "j_ude_b_l", "j_te_l" }.Max(b => Vector3.Distance(told[Whole.At(b)].Position, truth[Whole.At(b)].Position));
                if (off > .001f) wrong++;
                if (off > worst) (worst, where) = (off, string.Join("; ", edits));
            }
            Check($"a drawn pose tells what is handed on: {kind}", wrong <= most && worst < .03f, $"{wrong} of {made} over 1 mm off, {Mm(worst)} at worst {(worst > .001f ? where : "")}");
        }
    }

    static void DrawnPoseUnderAGaze()
    {
        // A gaze turns the chest and what hangs from it, the head once more, and Customize+ comes on top; the chest is then leaned on its own, as a whole arm does.
        var (rig, start) = (Whole.Rig, Whole.Pose);
        int chest = Whole.At("j_sebo_c"), head = Whole.At("j_kao");
        MotionTransform[] Gazed(MotionTransform[] pose)
        {
            var (local, model) = (MotionMath.LocalSpace(rig, pose), (MotionTransform[])pose.Clone());
            Quaternion more = Quaternion.CreateFromAxisAngle(Vector3.UnitY, .5f), by = Quaternion.CreateFromYawPitchRoll(.5f, .2f, 0);
            PinSolver.HoldTurn(rig, local, model, chest, Quaternion.Normalize(by * pose[chest].Rotation));
            PinSolver.HoldTurn(rig, local, model, head, Quaternion.Normalize(more * by * pose[head].Rotation));
            return model;
        }
        foreach (var profile in (Profile[])[new("none"), .. Profile.All])
        {
            var drawn = DrawnPose.For(rig, start, profile.On(rig, Gazed(start)), Gazed(start))!;
            var (local, model) = (MotionMath.LocalSpace(rig, start), (MotionTransform[])start.Clone());
            foreach (var (bone, axis) in new[] { (chest, Vector3.UnitX), (Whole.At("j_ude_a_l"), Vector3.UnitZ), (Whole.At("j_ude_b_l"), Vector3.UnitY) })
                PinSolver.HoldTurn(rig, local, model, bone, Quaternion.Normalize(Quaternion.CreateFromAxisAngle(axis, .35f) * model[bone].Rotation));
            var (told, truth) = (drawn.Of(model), profile.On(rig, Gazed(model)));
            float off = new[] { "j_sebo_c", "j_sako_l", "j_ude_a_l", "j_ude_b_l", "j_te_l", "j_kubi" }.Max(b => Vector3.Distance(told[Whole.At(b)].Position, truth[Whole.At(b)].Position));
            Check($"a pose under a body gaze is told where it is drawn: {profile.Name}", off < .0005f, Mm(off));
        }
    }

    // A whole arm brought in front of the body, a ball of a partner's where its elbow would then be drawn.
    static void ArmOutWhereItIsDrawn()
    {
        var arm = ArmReachSolver.Chain(Whole.Rig, "j_te_l")!;
        foreach (string name in new[] { "arms", "large", "small", "turned", "everything" })
        {
            var profile = Profile.All.First(p => p.Name == name);
            var seen = profile.On(Whole.Rig, Whole.Pose);
            var drawn = DrawnPose.For(Whole.Rig, Whole.Pose, seen)!;
            var move = new Vector3(.3f, 1.3f, .38f) - Whole.Pose[arm.Hand].Position;
            var free = ContactArm.Whole(Whole.Rig, "j_te_l")!;
            free.Obstacle = new Still();
            var there = profile.On(Whole.Rig, free.MoveTo(Whole.Pose, Whole.Pose[arm.Hand].Position + move, 0));
            var partner = On(Ball(there[arm.Forearm].Position + new Vector3(0, -.01f, .01f), .05f), "j_te_l", 1);
            var (surface, post) = (Here(partner), Here(partner));
            (float Deep, float Step) Drag(DrawnPose? told)
            {
                var drag = ContactArm.Whole(Whole.Rig, "j_te_l")!;
                drag.Obstacle = new PosedSurface(surface, Whole.Rig, Whole.Pose, arm.Touched(true), Own, limb: LimbBones.Of(Whole.Rig, "j_te_l"), drawn: told);
                var (near, step, last) = (1f, 0f, default(Vector3?));
                for (int i = 0; i <= 1000; i++)
                {
                    var pose = profile.On(Whole.Rig, drag.MoveTo(Whole.Pose, Whole.Pose[arm.Hand].Position + move * i / 1000, 0));
                    drag.Keep();
                    var now = pose[arm.Forearm].Position;
                    near = MathF.Min(near, post.Signed(now, .3f));
                    if (last is { } was) step = MathF.Max(step, Vector3.Distance(was, now));
                    last = now;
                }
                return (near, step);
            }
            var (with, without) = (Drag(drawn), Drag(null));
            float thick = arm.Body!.Arm * drawn.Thickness(arm.Upper, arm.Forearm);
            Check($"a whole arm is kept out where it is drawn: {name}", with.Deep > thick - .003f && without.Deep < with.Deep - .01f,
                $"its elbow {Mm(with.Deep)} from the skin at least, {Mm(without.Deep)} by the built bones, the arm {Mm(thick)} thick; a step {Mm(with.Step)} at most, {Mm(without.Step)} by the built bones");
        }
    }

    static void KneeOutWhereItIsDrawn()
    {
        foreach (var profile in Profile.All.Where(p => p.Name != "arms"))
        {
            var seen = profile.On(Seated.Rig, Seated.Pose);
            int knee = Seated.At("j_asi_b_l");
            // A partner's arm along the leg, where the drawn knee is pushed to.
            Vector3 there = profile.On(Seated.Rig, new Kick(Seated, "j_asi_d_l", Here(OwnTorso)).Solve(new(.03f, .05f, .02f), -60))[knee].Position;
            Vector3 along = Vector3.Normalize(seen[Seated.At("j_asi_d_l")].Position - seen[Seated.At("j_asi_a_l")].Position), to = there - seen[knee].Position;
            var middle = there + Vector3.Normalize(to - Vector3.Dot(to, along) * along) * .02f;
            var partner = On(Capsule(middle - along * .15f, middle + along * .15f, .05f), "j_ude_a_l", 1);
            var (surface, post) = (Here([OwnTorso, .. Limbs(seen, Seated), partner]), Here(partner));
            Kick kick = new(Seated, "j_asi_d_l", surface, seen), built = new(Seated, "j_asi_d_l", surface);
            float free = post.Signed(seen[knee].Position, .3f), deepest = free, near = free, nearBuilt = free, step = 0, plainStep = 0, foot = 0, turned = 0, slid = 0;
            Vector3? last = null, lastPlain = null;
            const int steps = 2000;
            for (int i = 0; i <= steps; i++)
            {
                float t = (1 - MathF.Cos(MathF.Tau * i / steps)) / 2;
                var (plain, pose, _) = kick.Drag(new Vector3(.03f, .05f, .02f) * t, -60 * t);
                var (whole, swung) = (profile.On(Seated.Rig, plain), profile.On(Seated.Rig, pose));
                Vector3 was = whole[knee].Position, now = swung[knee].Position;
                (deepest, near) = (MathF.Min(deepest, post.Signed(was, .3f)), MathF.Min(near, post.Signed(now, .3f)));
                nearBuilt = MathF.Min(nearBuilt, post.Signed(profile.On(Seated.Rig, built.Clear.Apply(plain))[knee].Position, .3f));
                // The foot stays where and as it is drawn; its bones may have to move for that.
                (foot, turned) = (MathF.Max(foot, Vector3.Distance(whole[kick.Chain.End].Position, swung[kick.Chain.End].Position)), MathF.Max(turned, Degrees(whole[kick.Chain.End].Rotation, swung[kick.Chain.End].Rotation)));
                slid = MathF.Max(slid, Vector3.Distance(plain[kick.Chain.End].Position, pose[kick.Chain.End].Position));
                if (last != null) (step, plainStep) = (MathF.Max(step, Vector3.Distance(now, last.Value)), MathF.Max(plainStep, Vector3.Distance(was, lastPlain!.Value)));
                (last, lastPlain) = (now, was);
            }
            Check($"a knee is kept out where it is drawn: {profile.Name}", deepest < .01f && near > .03f && step < .008f && foot < (profile.Name is "uneven thigh, turned" or "everything" ? .003f : 1e-4f) && turned < .5f,
                $"its middle {Mm(free)} from the partner's skin at first, {Mm(deepest)} without, {Mm(nearBuilt)} by the built bones, {Mm(near)} by the drawn ones; a step {Mm(step)} at most, {Mm(plainStep)} without; the drawn foot moved {Mm(foot)} and turned {turned:F2} degrees, the built one moved {Mm(slid)}");
        }
    }
}
