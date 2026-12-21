using System.Numerics;
using LinkIk;

static class Synthetic
{
    static readonly Matrix4x4 Identity = Matrix4x4.Identity;
    internal static readonly Matrix4x4 Bend = Matrix4x4.CreateRotationZ(MathF.PI / 3);

    public static (BodySnapshot Snapshot, Capsule[] Capsules) Sphere() => RoundBody();
    public static (BodySnapshot Snapshot, Capsule[] Capsules) Scaled() => RoundBody(scale: new(2, 1, .5f));
    public static (BodySnapshot Snapshot, Capsule[] Capsules) Pair() => RoundBody(pair: true);
    public static (BodySnapshot Snapshot, Capsule[] Capsules) Sheet(PieceMode mode) => RoundBody(sheet: mode);
    public static (BodySnapshot Snapshot, Capsule[] Capsules) Pill() => RoundBody(half: .15f);
    public static (BodySnapshot Snapshot, Capsule[] Capsules) Bent() => RoundBody(half: .15f, bent: true);

    /// <summary>Closed globes, one piece each, wound outward, each riding its own bone.</summary>
    public static BodyData Globes(params (Vector3 At, Vector3 Size)[] globes)
    {
        const int rings = 23, sides = 48;
        var vertices = new List<Vector3>();
        var weights = new List<Influence[]>();
        var groups = new List<Triangle[]>();
        for (int g = 0; g < globes.Length; g++)
        {
            var (at, size) = globes[g];
            int low = vertices.Count, first = low + 1, top = first + rings * sides;
            vertices.Add(at - size * Vector3.UnitY);
            for (int i = 1; i <= rings; i++)
                for (int j = 0; j < sides; j++)
                {
                    var (sin, cos) = MathF.SinCos(j * MathF.Tau / sides);
                    var (up, out_) = MathF.SinCos(i * MathF.PI / (rings + 1) - MathF.PI / 2);
                    vertices.Add(at + size * new Vector3(out_ * cos, up, out_ * sin));
                }
            vertices.Add(at + size * Vector3.UnitY);
            var faces = new List<Triangle>();
            for (int j = 0; j < sides; j++)
            {
                int n = (j + 1) % sides;
                faces.Add(new(low, first + j, first + n));
                faces.Add(new(top - sides + j, top, top - sides + n));
                for (int a = first; a < top - sides; a += sides)
                {
                    faces.Add(new(a + j, a + sides + j, a + n));
                    faces.Add(new(a + sides + j, a + sides + n, a + n));
                }
            }
            groups.Add(faces.ToArray());
            while (weights.Count < vertices.Count) weights.Add([new(g, 1)]);
        }
        return new BodyData([.. globes.Select((_, g) => new Bone($"globe{g}", -1, Identity))], vertices.ToArray(), weights.ToArray(),
            [.. globes.Select((_, g) => new Piece($"globe{g}"))], groups.ToArray());
    }

    static (BodySnapshot, Capsule[]) RoundBody(float half = 0, bool bent = false, Vector3? scale = null,
        bool pair = false, PieceMode? sheet = null)
    {
        float radius = bent ? .06f : .1f;
        var end = Vector3.UnitY * half;
        var vertices = new List<Vector3>();
        var faces = new List<Triangle>();
        const int sides = 20;

        // Share every seam and both poles. A face's indices run up the meridian, then around Y.
        vertices.Add(-end - Vector3.UnitY * radius);
        void Ring(float y, float r)
        {
            int row = vertices.Count;
            for (int j = 0; j < sides; j++)
            {
                var (sin, cos) = MathF.SinCos(j * MathF.Tau / sides);
                vertices.Add(new(r * cos, y, r * sin));
                int a = row + j, b = row + (j + 1) % sides;
                if (row == 1) faces.Add(new(0, a, b));
                else
                {
                    faces.Add(new(a - sides, a, b - sides));
                    faces.Add(new(a, b, b - sides));
                }
            }
        }

        for (int i = -5; i <= 5; i++)
        {
            var (sin, cos) = MathF.SinCos(i * MathF.PI / 12);
            if (i == 0 && half > 0)
            {
                Ring(-half, radius);
                if (bent)
                    for (int k = -1; k <= 1; k++) Ring(k * half / 2, radius);
            }
            Ring((i < 0 ? -half : half) + radius * sin, radius * cos);
        }
        int top = vertices.Count;
        vertices.Add(end + Vector3.UnitY * radius);
        for (int j = 0; j < sides; j++)
            faces.Add(new(top - sides + j, top, top - sides + (j + 1) % sides));

        var parts = new List<Piece> { new("skin") };
        var groups = new List<Triangle[]> { faces.ToArray() };
        if (sheet is PieceMode mode)
        {
            int a = vertices.Count;
            vertices.AddRange([new(.12f, -.05f, -.05f), new(.12f, .05f, -.05f),
                new(.12f, .05f, .05f), new(.12f, -.05f, .05f), Vector3.Zero]);
            parts.Add(new("patch", mode, Layer.Clothing, Region.Body, a + 4));
            groups.Add([new(a, a + 1, a + 2), new(a, a + 2, a + 3)]);
        }

        Influence[] Weights(Vector3 v)
        {
            if (!bent || v.Y <= -half) return [new(0, 1)];
            if (v.Y >= half) return [new(1, 1)];
            float t = .5f + v.Y / (2 * half);
            return [new(0, 1 - t), new(1, t)];
        }
        Bone root = new("root", -1, Identity);
        var body = new BodyData(bent ? [root, new("tip", 0, Identity)] : [root],
            vertices.ToArray(), vertices.Select(Weights).ToArray(), parts.ToArray(), groups.ToArray());
        var first = new BodyPose(1, body, bent ? [Identity, Bend] : [Identity], scale ?? Vector3.One, Identity);
        var snapshot = pair
            ? new BodySnapshot(first, new BodyPose(2, body, [Identity], Vector3.One, Matrix4x4.CreateTranslation(.3f, 0, 0)))
            : new BodySnapshot(first);

        // The inscribed sphere loses at most r * (1 - cos(9°) * cos(7.5°)).
        var main = new Capsule(new(1, 0), 0, -end, radius, 0, end, radius, .003f * (scale?.X ?? 1));
        if (pair) return (snapshot, [main, main with { Part = new(2, 0) }]);
        if (bent)
        {
            // Deliberately loose. The blend shifts the axis by up to 19 mm, and the two
            // capsule depths can differ from the tube by as much as its full diameter.
            return (snapshot, [new(new(1, 0), 0, -end, radius, 0, Vector3.Zero, radius, .14f),
                new(new(1, 0), 1, Vector3.Zero, radius, 1, end, radius, .14f)]);
        }
        if (sheet is PieceMode.Barrier or PieceMode.BodySurface)
        {
            var center = new Vector3(.12f, 0, 0);
            float error = sheet == PieceMode.Barrier ? .071f : .2f;
            return (snapshot, [main, new(new(1, 1), 0, center, 0, 0, center, 0, error)]);
        }
        return (snapshot, [main]);
    }
}
