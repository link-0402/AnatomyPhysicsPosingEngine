using LinkIk;
using System.Numerics;

// More edge cases: a scaled bone between a capsule's ends, lower bounds next to a
// cap that were classified as exact, more than 64 regions, and the inside test far from the origin.
static class RoundFour
{
    static readonly Matrix4x4 I = Matrix4x4.Identity;

    public static void Run(Action<string, bool, string> check)
    {
        MiddleBoneScale(check);
        ManyRegions(check);
        var split = Human.Build();
        NearCaps(check, split);
        FarFromOrigin(check, split);
    }

    // A capsule follows its two end bones. Scale on a bone between them moves the skin without it.
    static void MiddleBoneScale(Action<string, bool, string> check)
    {
        const int rings = 61, columns = 40;
        var bone = new int[rings, columns];
        for (int i = 0; i < rings; i++)
            for (int j = 0; j < columns; j++) bone[i, j] = i < 20 ? 0 : i < 40 ? 1 : 2;
        var tube = Tube.Build(rings, columns, (i, j) => Tube.Ring(.03f, .005f * i, j, columns), bone, 3);
        // One region, so that one capsule covers the piece.
        var body = new BodyData(tube.Bones.ToArray(), tube.Positions.ToArray(),
            Enumerable.Range(0, tube.Positions.Length).Select(v => tube.Weights(v).ToArray()).ToArray(),
            tube.Pieces.ToArray(), [tube.Faces(0).ToArray()]);
        Capsule[] fit = [new(new(1, 0, 0), 0, default, .03f, 2, new(0, .3f, 0), .03f, .00012f)];
        var grown = Matrix4x4.CreateScale(1.3f, new Vector3(0, .1f, 0));
        var wide = Matrix4x4.CreateScale(new Vector3(1.3f, 1, 1.3f), new Vector3(0, .15f, 0));
        foreach (var (label, model) in new (string, Matrix4x4[])[] {
            ("passed down from the middle bone", [I, grown, grown]), ("on the middle bone only", [I, wide, I]) })
        {
            var scene = new BodySnapshot(new BodyPose(1, body, model, Vector3.One, I));
            var caps = new CapsuleBody(scene, fit);
            var refined = new RefinedClearance(caps, new RigidSurface(scene));
            var ball = Sweep.Ball(new(.036f, .15f, 0), .001f);
            var truth = new MeshReference(scene).Query(ball);
            var cheap = caps.Query(ball);
            var both = refined.Query(ball);
            check($"capsules: scale {label} cannot clear through the grown skin",
                truth.Quality == Quality.ProvenInside && cheap.Quality != Quality.ProvenClear &&
                both.Quality == Quality.ProvenInside, $"{cheap}, {both} vs {truth}");
        }
    }

    // Region bits past 64 must not alias onto the first ones, nor drop the piece.
    static void ManyRegions(Action<string, bool, string> check)
    {
        const int rings = 70, columns = 12;
        var bone = new int[rings, columns];
        for (int i = 0; i < rings; i++)
            for (int j = 0; j < columns; j++) bone[i, j] = i;
        var body = Tube.Build(rings, columns, (i, j) => Tube.Ring(.05f, -.35f + .01f * i, j, columns), bone, rings);
        var sphere = Synthetic.Sphere().Snapshot.Bodies[0].Body;
        var scene = new BodySnapshot(new BodyPose(1, body, Enumerable.Repeat(I, rings).ToArray(), Vector3.One, I),
            new BodyPose(2, sphere, [I], Vector3.One, Matrix4x4.CreateTranslation(1, 0, 0)));
        var high = Sweep.Ball(new(0, -.35f + .01f * 66, 0), .002f);
        var low = Sweep.Ball(new(0, -.345f, 0), .002f);
        var firstOut = Enumerable.Range(0, 64).Select(i => new Part(1, 0, i)).ToArray();
        var shifted = Enumerable.Range(1, 64).Select(i => new Part(1, 0, i)).ToArray();
        foreach (var (name, provider) in new (string, IBodyClearance)[] { ("RigidSurface", new RigidSurface(scene)),
            ("Rigid + grid", new RigidSurface(scene, useGrid: true)), ("MeshReference", new MeshReference(scene)) })
        {
            var a = provider.Query(high, firstOut);
            var b = provider.Query(low, shifted);
            check($"{name}: more than 64 regions cannot clear a point inside one still in play",
                a.Quality != Quality.ProvenClear && b.Quality != Quality.ProvenClear, $"{a.Quality}, {b.Quality}");
        }
    }

    static Matrix4x4 About(Matrix4x4 m, Vector3 pivot) =>
        Matrix4x4.CreateTranslation(-pivot) * m * Matrix4x4.CreateTranslation(pivot);

    static Vector3 Direction(Random r)
    {
        while (true)
        {
            var v = new Vector3((float)r.NextDouble() * 2 - 1, (float)r.NextDouble() * 2 - 1, (float)r.NextDouble() * 2 - 1);
            float l = v.Length();
            if (l > .1f && l <= 1) return v / l;
        }
    }

    static Matrix4x4 Turn(Random r, float degrees) => Matrix4x4.CreateFromAxisAngle(Direction(r),
        (-degrees + (float)r.NextDouble() * 2 * degrees) * MathF.PI / 180);

    // Random joint turns down the Human's chains: spine, both arms, both legs, the neck.
    static Matrix4x4[] RandomPose(Random r, float amount)
    {
        var m = Enumerable.Repeat(I, 150).ToArray();
        for (int i = 0; i <= 7; i++)
            m[i] = About(Turn(r, 8 * amount), new(0, .86f + .62f * Math.Min(i, 6) / 6f, 0)) * (i == 0 ? I : m[i - 1]);
        float[] along = [0, .19f, .23f, .41f, .497f, .584f, .671f];
        float[] arm = [110, 40, 15, 130, 20, 20, 20], leg = [45, 10, 10, 90, 10, 20, 10];
        foreach (int side in new[] { 1, -1 })
        {
            int a = side > 0 ? 8 : 15, l = side > 0 ? 22 : 29;
            for (int k = 0; k < 7; k++)
                m[a + k] = About(Turn(r, arm[k] * amount), new(side * (.19f + along[k]), 1.34f, 0)) * (k == 0 ? m[6] : m[a + k - 1]);
            for (int k = 0; k < 7; k++)
                m[l + k] = About(Turn(r, leg[k] * amount), new(side * .09f, .78f - .128f * k, 0)) * (k == 0 ? m[0] : m[l + k - 1]);
        }
        for (int k = 0; k < 4; k++)
            m[36 + k] = About(Turn(r, 25 * amount), new(0, 1.48f + .0933f * k, 0)) * (k == 0 ? m[6] : m[36 + k - 1]);
        return m;
    }

    static Matrix4x4[] Pose(int index)
    {
        var random = new Random(2);
        Matrix4x4[] model = [];
        for (int i = 0; i <= index; i++) model = RandomPose(random, i == 0 ? .3f : 1);
        return model;
    }

    // Is any point of the body in play within reach of the centre? Only the sign of the slow
    // reference is used, on a grid, so this truth does not depend on any distance rule.
    static bool Reaches(MeshReference reference, Part[] exclude, Vector3 centre, float reach, float step)
    {
        int n = (int)MathF.Ceiling(reach / step);
        for (int i = -n; i <= n; i++)
            for (int j = -n; j <= n; j++)
                for (int k = -n; k <= n; k++)
                {
                    var offset = new Vector3(i, j, k) * step;
                    if (offset.Length() <= reach && reference.Query(Sweep.Ball(centre + offset), exclude).Gap < 0)
                        return true;
                }
        return false;
    }

    // Next to a cap that has left the skin, with its region excluded, a distance is only a lower
    // bound. A ball that reaches no point of the body in play must not be called inside.
    static void NearCaps(Action<string, bool, string> check, BodyData split)
    {
        var whole = Human.Build(split: false);
        (string Name, int Pose, int Leg, Vector3 At, float Radius, float Press)[] cases = [
            ("past a cap, inside the skin", 7, 4, new(-.06254f, .78430f, .02619f), .004f, .001f),
            ("outside the cap and the skin", 6, 3, new(.05992f, .79419f, -.07087f), .002f, .001f)];
        foreach (var c in cases)
        {
            var model = Pose(c.Pose);
            var scene = new BodySnapshot(new BodyPose(1, split, model, Vector3.One, I));
            var reference = new MeshReference(scene);
            Part[] exclude = [new(1, 0, c.Leg)];
            bool reached = Reaches(reference, exclude, c.At, c.Radius - c.Press, (c.Radius - c.Press) / 4);
            var ball = Sweep.Ball(c.At, c.Radius);
            foreach (var (name, provider) in new (string, IBodyClearance)[] { ("RigidSurface", new RigidSurface(scene)),
                ("Rigid + grid", new RigidSurface(scene, useGrid: true)), ("MeshReference", reference) })
            {
                var hit = provider.Query(ball, exclude, c.Press);
                check($"{name} {c.Name}: a ball that reaches no body in play is not inside",
                    !reached && hit.Quality != Quality.ProvenInside, $"reached {reached}, {hit}");
                // A sweep through the same point must not turn the lower bound into "inside" either.
                var sweep = new Sweep(c.At, c.At + new Vector3(0, .0004f, 0), c.Radius, c.Radius * .9f);
                var swept = provider.Query(sweep, exclude, c.Press);
                check($"{name} {c.Name}: nor is a short sweep from it",
                    !reached && swept.Quality != Quality.ProvenInside, swept.ToString());
            }
        }

        // Inside both the region in play and the original skin, the depth is to the nearer of the two.
        {
            var model = Pose(5);
            var scene = new BodySnapshot(new BodyPose(1, split, model, Vector3.One, I));
            var skin = new MeshReference(new BodySnapshot(new BodyPose(1, whole, model, Vector3.One, I)));
            Part[] exclude = [new(1, 0, 3)];
            var ball = Sweep.Ball(new(.16568f, .81919f, -.00055f));
            var depth = skin.Query(ball);
            foreach (var (name, provider) in new (string, IBodyClearance)[] { ("RigidSurface", new RigidSurface(scene)),
                ("MeshReference", new MeshReference(scene)) })
            {
                var hit = provider.Query(ball, exclude, .0025f);
                check($"{name}: inside the body in play, no deeper than the skin is near",
                    depth.Gap < 0 && depth.Gap > -.0025f && hit.Quality == Quality.ProvenClear &&
                    hit.Gap >= depth.Gap - 1e-5f, $"{hit} vs skin {depth}");
            }
        }
    }

    // The inside test culls with boxes. Their slack must grow with the size of the coordinates.
    static void FarFromOrigin(Action<string, bool, string> check, BodyData split)
    {
        var whole = Human.Build(split: false);
        var model = Human.Pose(false);
        foreach (var (scale, shift) in new (float, Vector3)[] { (1, new(300, 0, 300)), (.01f, new(3, 0, 3)) })
        {
            var root = Matrix4x4.CreateRotationY(.3f) * Matrix4x4.CreateTranslation(shift);
            var scene = new BodySnapshot(new BodyPose(1, split, model, new(scale), root));
            var truth = new MeshReference(new BodySnapshot(new BodyPose(1, whole, model, new(scale), root)));
            var rigid = new RigidSurface(scene);
            var pose = scene.Bodies[0];
            int tried = 0, wrong = 0;
            string first = "";
            // Straight below each vertex, so that the ray of the inside test runs through it.
            for (int v = 0; v < split.Positions.Length; v += 7)
            {
                var ball = Sweep.Ball(pose.Blend(v) - new Vector3(0, 0, .0012f * scale));
                var expected = truth.Query(ball);
                if (!(MathF.Abs(expected.Gap) > .0003f * scale)) continue;
                tried++;
                var hit = rigid.Query(ball);
                if (hit.Gap < 0 == expected.Gap < 0) continue;
                wrong++;
                if (first.Length == 0) first = $"{ball.A}: {hit} vs {expected}";
            }
            check($"inside test at root scale {scale}, {shift.X} m from the origin", tried > 1000 && wrong == 0,
                $"{wrong} of {tried} with the wrong sign. {first}");
        }
    }
}
