using LinkIk;
using System.Numerics;

// A single indexed skin, including both shoulders and the crotch. Y is up, +Z is forward.
static class Human
{
    const int Bones = 150, Sides = 80, Limb = 52;
    public static readonly Vector3 Shoulder = new(.19f, 1.34f, 0);
    public static readonly Part[] Mask = [new(1, 0, 1)];

    public static Matrix4x4[] Pose(bool across)
    {
        var model = Enumerable.Repeat(Matrix4x4.Identity, Bones).ToArray();
        var upper = across ? Matrix4x4.CreateRotationY(-83 * MathF.PI / 180, Shoulder)
                           : Matrix4x4.CreateRotationZ(55 * MathF.PI / 180, Shoulder);
        var elbow = Shoulder + Vector3.UnitX * .32f;
        var lower = across ? Matrix4x4.CreateRotationY(-100 * MathF.PI / 180, elbow) * upper : upper;
        for (int i = 8; i < 15; i++) model[i] = i < 11 ? upper : lower;
        return model;
    }

    static float Waist(float y) => MathF.Exp(-MathF.Pow((y - 1.08f) / .115f, 2));
    public static float Width(float y) => .17f - .031f * Waist(y);
    public static float Depth(float y) => .107f - .022f * Waist(y);
    static float ArmRadius(float t) => .056f - .024f * t / .69f;
    static float LegRadius(float y) => .044f + .038f * y / .78f;

    // Without the split the same skin is one region, the truth that does not depend on caps.
    public static BodyData Build(bool split = true)
    {
        List<Vector3> pos = [];
        List<Influence[]> weights = [];
        List<Triangle> triangles = [];
        Bone[] rig = new Bone[Bones];
        int[] regions = new int[Bones];
        for (int b = 0; b < Bones; b++)
        {
            regions[b] = b switch { < 8 => 0, < 15 => 1, < 22 => 2, < 29 => 3, < 36 => 4, < 40 => 5, _ => 0 };
            int parent = b switch { 0 => -1, 8 or 15 or 36 => 6, 22 or 29 or >= 40 => 0, _ => b - 1 };
            rig[b] = new($"joint{b}", parent, Matrix4x4.Identity);
        }

        int Vertex(Vector3 p, Influence[] w)
        {
            weights.Add(w);
            pos.Add(p);
            return pos.Count - 1;
        }

        // Two different trunk helpers on neighbouring seam vertices put the three-way
        // tie on the limb side. The first corner then decides each boundary face.
        Influence[] Seam(int k, int bone) =>
            [new(6 + k % 2, .5f), new(7 - k % 2, .25f), new(bone, .25f)];

        void Face(int a, int b, int c, bool reverse)
            => triangles.Add(reverse ? new(a, c, b) : new(a, b, c));

        void Join(int[] from, int[] to, bool reverse = false)
        {
            for (int i = 0; i < from.Length; i++)
            {
                int j = (i + 1) % from.Length;
                if (from[i] < 0 || from[j] < 0 || to[i] < 0 || to[j] < 0) continue;
                Face(to[i], from[j], from[i], reverse);
                Face(to[i], to[j], from[j], reverse);
            }
        }

        void End(int[] last, Vector3 apex, int bone, bool reverse = false)
        {
            int tip = Vertex(apex, [new(bone, 1)]);
            for (int k = 0; k < last.Length; k++)
                Face(tip, last[(k + 1) % last.Length], last[k], reverse);
        }

        // Leave the two rectangular holes in the trunk grid for the arm tubes.
        var rows = new int[63][];
        for (int r = 0; r <= 62; r++)
        {
            float y = .86f + .01f * r;
            float neck = Math.Clamp((r - 54) / 8f, 0, 1);
            float width = float.Lerp(Width(y), .06f, neck);
            float depth = float.Lerp(Depth(y), .055f, neck);
            var row = rows[r] = new int[Sides];
            for (int k = 0; k < Sides; k++)
            {
                if (r > 42 && r < 54 && (k + 7) % 40 is > 0 and < 14)
                {
                    row[k] = -1;
                    continue;
                }
                var (s, c) = MathF.SinCos(k * MathF.Tau / Sides);
                row[k] = Vertex(new(width * c, y, depth * s), r == 62 ? Seam(k, 36) : Chain(0, 6, r / 62f));
            }
            if (r > 0) Join(rows[r - 1], row);
        }

        var head = rows[62];
        for (int r = 1; r <= 28; r++)
        {
            float y = 1.48f + r * .01f;
            float radius = MathF.Max(r < 11 ? .055f : 0, .093f * MathF.Sqrt(MathF.Max(0, 1 - MathF.Pow((y - 1.648f) / .122f, 2))));
            int[] ring = new int[Sides];
            for (int k = 0; k < Sides; k++)
            {
                var (s, c) = MathF.SinCos(k * MathF.Tau / Sides);
                ring[k] = Vertex(new(radius * c, y, radius * 1.08f * s), Chain(36, 3, r / 28f));
            }
            Join(head, ring);
            head = ring;
        }
        End(head, new(0, 1.77f, 0), 39);

        // A shared bridge along Z divides the bottom of the torso into two thigh openings.
        var bridge = new int[11];
        for (int k = 0; k < bridge.Length; k++)
            bridge[k] = Vertex(new(0, .86f, Depth(.86f) * (1 - (k + 1) / 6f)), [new(0, 1)]);

        foreach (int side in new[] { 1, -1 })
        {
            int bone = side > 0 ? 22 : 29;
            var leg = new int[Limb];
            for (int k = 0; k <= 40; k++) leg[k] = rows[0][((side > 0 ? 60 : 20) + k) % Sides];
            for (int k = 0; k < 11; k++) leg[41 + k] = bridge[side > 0 ? k : 10 - k];
            for (int r = -5; r <= 64; r++)
            {
                float y = .78f - r * .012f;
                float foot = Math.Clamp((.09f - y) / .06f, 0, 1);
                int[] ring = new int[Limb];
                for (int k = 0; k < Limb; k++)
                {
                    var (s, c) = MathF.SinCos((k - 20) * MathF.Tau / Limb);
                    float radius = LegRadius(MathF.Min(y, .78f));
                    Vector3 p = new(side * (.09f + radius * c), y, side * radius * s + foot * (.06f + .055f * side * s));
                    if (r < 0) p = Vector3.Lerp(pos[leg[k]], p, 1f / (1 - r));
                    ring[k] = Vertex(p, r < 0 ? [new(0, 1)] : r == 0 ? Seam(k, bone) : Chain(bone, 6, r / 64f));
                }
                Join(leg, ring, true);
                leg = ring;
            }
            End(leg, new(.09f * side, 0, .06f), bone + 6, true);

            bone = side > 0 ? 8 : 15;
            int column = side > 0 ? 0 : 40;
            int Rim(int row, int offset) => rows[row][(column + offset + Sides) % Sides];
            int[] arm = new int[Limb];
            for (int k = 0; k < 14; k++) arm[k] = Rim(42, k - 7);
            for (int k = 0; k < 12; k++) arm[14 + k] = Rim(42 + k, 7);
            for (int k = 0; k < 14; k++) arm[26 + k] = Rim(54, 7 - k);
            for (int k = 0; k < 12; k++) arm[40 + k] = Rim(54 - k, -7);
            for (int r = 0; r <= 56; r++)
            {
                float t = .012f * r;
                float radius = ArmRadius(t);
                int[] ring = new int[Limb];
                for (int k = 0; k < Limb; k++)
                {
                    var (s, c) = MathF.SinCos((k - 7) * MathF.Tau / Limb);
                    Vector3 p = new(side * (.19f + t), 1.34f - radius * c, side * radius * s);
                    ring[k] = Vertex(p, r == 0 ? Seam(k, bone) : ArmWeights(bone, t));
                }
                Join(arm, ring);
                arm = ring;
            }
            End(arm, new(.88f * side, 1.34f, 0), bone + 6);
        }
        return new BodyData(rig, pos.ToArray(), weights.ToArray(), [new("skin")], [triangles.ToArray()],
            split ? regions : null);
    }

    static Influence[] Chain(int start, int count, float t)
    {
        float x = Math.Clamp(t, 0, 1) * count;
        int n = (int)x;
        if (x == n) return [new(start + n, 1)];
        return [new(start + n, 1 - (x - n)), new(start + n + 1, x - n)];
    }

    static Influence[] ArmWeights(int bone, float t)
    {
        if (t < .15f)
        {
            float w = .34f + .66f * t / .15f;
            return [new(bone, w), new(6, (1 - w) * .5f), new(7, (1 - w) * .3f), new(5, (1 - w) * .2f)];
        }
        if (t < .23f) return Chain(bone, 2, (t - .15f) / .08f);
        if (t < .41f) return Chain(bone + 2, 1, (t - .23f) / .18f);
        return Chain(bone + 3, 3, (t - .41f) / .262f);
    }

    public static Capsule[] Capsules()
    {
        // Allow for elliptical sections, flat shoulder and hip cuts and the shoulder blend.
        List<Capsule> links = [
            new(new(1, 0, 0), 0, new(0, .93f, 0), .14f, 6, new(0, 1.34f, 0), .139f, .14f),
            new(new(1, 0, 5), 36, new(0, 1.53f, 0), .061f, 39, new(0, 1.676f, 0), .095f, .08f)
        ];
        foreach (int side in new[] { 1, -1 })
        {
            int arm = side > 0 ? 8 : 15;
            int leg = side > 0 ? 22 : 29;
            links.Add(new(new(1, 0, side > 0 ? 1 : 2), arm, new(.19f * side, 1.34f, 0), .056f,
                arm + 6, new(.85f * side, 1.34f, 0), .033f, .12f));
            links.Add(new(new(1, 0, side > 0 ? 3 : 4), leg, new(.09f * side, .70f, 0), .081f,
                leg + 6, new(.09f * side, .04f, .03f), .047f, .14f));
        }
        return links.ToArray();
    }

    public static Sweep[] Balls()
    {
        Sweep[] balls = new Sweep[96];
        for (int i = 0; i < balls.Length; i++)
        {
            var (s, c) = MathF.SinCos(i * 2.399963f);
            float d = .012f + ((i * 13) % 31 - 15) * .0015f;
            float y = .89f + .008f * i;
            float h = .13f + (i % 16) * .04f;
            float t = .12f + (i % 12) * .044f;
            float z = 1.575f + (i % 8) * .019f;
            float skull = .093f * MathF.Sqrt(1 - MathF.Pow((z - 1.648f) / .122f, 2));
            Vector3 p = i switch
            {
                < 60 => new((Width(y) + d) * c, y, (Depth(y) + d) * s),
                < 76 => new((i % 2 == 0 ? .09f : -.09f) + (LegRadius(h) + d) * c, h, (LegRadius(h) + d) * s),
                < 88 => new(-.19f - t, 1.34f + (ArmRadius(t) + d) * s, (ArmRadius(t) + d) * c),
                _ => new((skull + d) * c, z, (skull * 1.08f + d) * s)
            };
            balls[i] = Sweep.Ball(p, .012f);
        }
        return balls;
    }

    public static Sweep[] Sweeps()
    {
        Sweep[] probes = new Sweep[12];
        for (int i = 0; i < probes.Length; i++)
        {
            int side = i % 2 == 0 ? 1 : -1;
            float y = .93f + i * .035f;
            float slope = i < 3 ? .08f : .45f + .08f * (i % 5);
            Vector3 end = new(.015f * (i % 5 - 2), y, side * (Depth(y) + .022f + (i % 4 - 1) * .006f));
            var direction = Vector3.Normalize(new Vector3(side, .3f, side * slope));
            probes[i] = new(end + .30f * direction, end, .041f, .022f);
        }
        return probes;
    }
}
