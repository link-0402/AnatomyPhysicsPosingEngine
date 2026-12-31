using Ape;
using System.Numerics;

static class RegionTests
{
    static readonly Part Trunk = new(1, 0, 0), Left = new(1, 0, 1), Right = new(1, 0, 2);

    public static void Run(Action<string, bool, string> check)
    {
        var body = Human.Build();
        check("one indexed skin has six regions and five capped cuts", body.Pieces.Length == 1 &&
            body.Regions(0).Length == 6 && body.Split(0).Pairs.Length == 5 && body.Split(0).Pairs.All(pair => pair.Valid),
            $"{body.Faces(0).Length} triangles, {body.Bones.Length} bones");

        foreach (bool across in new[] { false, true })
        {
            var model = Human.Pose(across);
            var scene = new BodySnapshot(new BodyPose(1, body, model, Vector3.One, Matrix4x4.Identity));
            var exact = new MeshReference(scene);
            var rigid = new RigidSurface(scene);
            string pose = across ? "across" : "raised";

            if (!across) CapAndSolid(check, scene.Bodies[0], exact, rigid);

            foreach (var provider in new IBodyClearance[] { exact, rigid })
            {
                string name = $"{provider.GetType().Name} {pose}";
                var deep = Sweep.Ball(new(0, 1.26f, 0));
                var a = provider.Query(deep, [Left]);
                var b = provider.Query(deep, [Right]);
                check($"{name} trunk stays solid without either arm", a.Part == Trunk && b.Part == Trunk &&
                    a.Gap < -.09f && b.Gap < -.09f && a.Quality == Quality.ProvenInside &&
                    b.Quality == Quality.ProvenInside, $"{a.Gap}, {b.Gap}");

                var other = provider.Query(Sweep.Ball(new(-.48f, 1.34f, 0)), [Left]);
                check($"{name} the other arm still blocks", other.Part == Right &&
                    other.Quality == Quality.ProvenInside && other.Gap < -.04f, other.ToString());

                // Every vertex of the cut ring carries the same 25% arm rotation.
                // Its planar cap passes through the pivot in both poses.
                var armX = Vector3.TransformNormal(Vector3.UnitX, model[8]);
                var normal = Vector3.Normalize(Vector3.Lerp(Vector3.UnitX, armX, .25f));
                var outside = Sweep.Ball(Human.Shoulder + .012f * normal);
                var cap = provider.Query(outside, [Left]);
                var inside = provider.Query(Sweep.Ball(Human.Shoulder - .012f * normal), [Left]);
                check($"{name} moving cap at shoulder gives 12 mm clearance", cap.Part == Trunk &&
                    cap.Quality == Quality.ProvenClear && MathF.Abs(cap.Gap - .012f) <= cap.Error + .00001f &&
                    inside.Part == Trunk && inside.Quality == Quality.ProvenInside &&
                    MathF.Abs(inside.Gap + .012f) <= inside.Error + .00001f, $"{cap.Gap}, {inside.Gap}");
            }

            // Isolate the trunk and two arms. The raised hand is closer to the head than the shoulder.
            Part[] omit = [new(1, 0, 3), new(1, 0, 4), new(1, 0, 5)];
            Part[] withoutArm = [.. omit, Left];
            foreach (float t in new[] { .18f, .22f, .43f, .55f, .63f })
            {
                int bone = t < .32f ? 8 : 11;
                var point = Vector3.Transform(Human.Shoulder + t * Vector3.UnitX, model[bone]);
                var axis = Sweep.Ball(point);
                var before = rigid.Query(axis, omit);
                var after = rigid.Query(axis, withoutArm);
                var answer = exact.Query(axis, withoutArm);
                check($"{pose} axis at {t:F2} m clears only after excluding its own arm",
                    before.Part == Left && before.Quality == Quality.ProvenInside &&
                    after.Quality == Quality.ProvenClear && answer.Quality == Quality.ProvenClear &&
                    after.Part == answer.Part && (after.Part == Trunk || after.Part == Right) &&
                    MathF.Abs(after.Gap - answer.Gap) <= after.Error + answer.Error + .00001f,
                    $"before {before.Gap}, masked {after.Gap}, reference {answer.Gap}");
            }
        }

        // Every other sector of this octahedron rides the same region. Its cut
        // branches at both poles, although the original skin is watertight.
        Vector3 x = Vector3.UnitX, y = Vector3.UnitY, z = Vector3.UnitZ;
        var bones = Enumerable.Range(0, 6).Select(i => new Bone($"bone{i}", -1, Matrix4x4.Identity)).ToArray();
        var weights = Enumerable.Range(0, 6).Select(i => new Influence[] { new(i, 1) }).ToArray();
        var fork = new BodyData(bones, [x, z, -x, -z, y, -y], weights, [new("fork")],
            [[new(0, 4, 1), new(1, 4, 2), new(2, 4, 3), new(3, 4, 0),
              new(0, 1, 5), new(1, 2, 5), new(2, 3, 5), new(3, 0, 5)]], [0, 1, 0, 1, 0, 0]);
        var invalid = new BodySnapshot(new BodyPose(1, fork, bones.Select(b => b.Reference).ToArray(),
            Vector3.One, Matrix4x4.Identity));
        var probe = Sweep.Ball(3 * y);
        check("branched cuts are unknown even far outside", fork.Reliable(0) &&
            new RigidSurface(invalid).Query(probe, [Left]).Quality == Quality.Unknown &&
            new MeshReference(invalid).Query(probe, [Left]).Quality == Quality.Unknown, "");

        // Three sectors meet at each pole. Every sector in isolation has a simple rim,
        // but independently capping them would leave the centre of the solid empty.
        // With nothing excluded the union is the original solid; excluding a sector needs
        // the branched cuts, which cannot be capped.
        var ring = new Vector3[8];
        ring[6] = y;
        ring[7] = -y;
        List<Triangle> sides = [];
        for (int i = 0; i < 6; i++)
        {
            var (sin, cos) = MathF.SinCos(i * MathF.Tau / 6);
            ring[i] = new(cos, 0, sin);
            int j = (i + 1) % 6;
            sides.Add(new(i, 6, j));
            sides.Add(new(i, j, 7));
        }
        var joints = Enumerable.Range(0, 8).Select(i => new Bone($"bone{i}", -1, Matrix4x4.Identity)).ToArray();
        var junction = new BodyData(joints, ring,
            Enumerable.Range(0, 8).Select(i => new Influence[] { new(i, 1) }).ToArray(),
            [new("junction")], [sides.ToArray()], [0, 0, 1, 1, 2, 2, 0, 0]);
        var scene3 = new BodySnapshot(new BodyPose(1, junction, joints.Select(b => b.Reference).ToArray(),
            Vector3.One, Matrix4x4.Identity));
        var centre = Sweep.Ball(default);
        var results = new IBodyClearance[] { new RigidSurface(scene3), new MeshReference(scene3) }
            .Select(p => (whole: p.Query(centre).Quality, masked: p.Query(centre, [Left]).Quality)).ToArray();
        check("three-way cut cannot clear the centre", junction.Reliable(0) &&
            results.All(r => r.whole == Quality.ProvenInside && r.masked == Quality.Unknown),
            string.Join(", ", results));
    }

    // The artificial shoulder cap is 12 mm away, the solid 30 mm. Only the latter proves penetration.
    static void CapAndSolid(Action<string, bool, string> check, BodyPose human, MeshReference exact, RigidSurface rigid)
    {
        var armX = Vector3.TransformNormal(Vector3.UnitX, human.Model[8]);
        var at = Human.Shoulder + .012f * Vector3.Normalize(Vector3.Lerp(Vector3.UnitX, armX, .25f));
        var body = Synthetic.Globes((at + .13f * Vector3.UnitX, new Vector3(.1f)));
        var solid = new BodyPose(2, body, [Matrix4x4.Identity], Vector3.One, Matrix4x4.Identity);
        var ball = Sweep.Ball(at, .06f);
        check("a cap alone cannot prove penetration", exact.Query(ball, [Left]).Quality == Quality.Unknown &&
            rigid.Query(ball, [Left]).Quality == Quality.Unknown, "");
        foreach (var scene in new[] { new BodySnapshot(human, solid), new BodySnapshot(solid, human) })
        foreach (var provider in new IBodyClearance[] { new MeshReference(scene), new RigidSurface(scene) })
        {
            var hit = provider.Query(ball, [Left]);
            var pressed = provider.Query(ball, [Left], .04f);
            check($"{provider.GetType().Name} a closer cap preserves independent proof, actor {scene.Bodies[0].Actor} first",
                hit.Quality == Quality.ProvenInside && pressed.Quality == Quality.Unknown, $"{hit} / {pressed}");
        }
    }
}
