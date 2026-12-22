using LinkIk;
using System.Numerics;

// Measuring hands of known sizes. HandCases runs it on real ones.
static class HandTests
{
    const float Knuckles = .08f, Heel = .022f, Front = .015f;
    static readonly string[] Names = ["hito", "naka", "kusu", "ko", "oya"];
    /// <summary>Per finger: first bone, from there to the tip, and the radius at the knuckle, the second joint and the tip.</summary>
    static readonly (float Bone, float Tip, float A, float B, float C)[] Sizes =
        [(.036f, .040f, .009f, .008f, .006f), (.040f, .044f, .0095f, .008f, .0065f), (.037f, .041f, .009f, .0075f, .006f), (.030f, .032f, .008f, .0065f, .005f), (.050f, .028f, .012f, .010f, .008f)];

    // Fingers straight along X, the palm facing down, six vertices around a finger and one ring at either end.
    sealed class Hand
    {
        readonly List<Bone> bones = [new("j_te_l", -1, At(default))];
        readonly List<Vector3> positions = [];
        readonly List<Influence[]> weights = [];
        readonly List<Piece> pieces = [];
        readonly List<Triangle[]> faces = [];

        static readonly Vector3 Wrist = new(.3f, 1, .1f);
        static Matrix4x4 At(Vector3 at) => Matrix4x4.CreateTranslation(Wrist + at);
        public static Vector3 Root(int f) => new(f == 4 ? .03f : Knuckles, 0, f == 4 ? -.05f : -.03f + f * .02f);

        public Hand(bool oneJoint = false, bool moreBones = false)
        {
            for (int f = 0; f < 5; f++)
            {
                bones.Add(new($"j_{Names[f]}_a_l", 0, At(Root(f))));
                int first = bones.Count - 1;
                if (moreBones) bones.Add(new($"j_ex_{Names[f]}_l", first, At(Root(f))));
                bones.Add(new($"j_{Names[f]}_b_l", first, At(Root(f) + new Vector3(oneJoint && f == 1 ? 0 : Sizes[f].Bone, 0, 0))));
            }
            bones.Add(new("j_ude_b_l", -1, At(new(-.2f, 0, 0))));
        }

        int BoneOf(int f, bool tip = false) => bones.FindIndex(b => b.Name == $"j_{Names[f]}_{(tip ? "b" : "a")}_l");

        public Hand Palm(Layer layer)
        {
            int first = positions.Count;
            foreach (var (x, low) in new[] { (0f, Heel + (Heel - Front) * .4f / .45f), (Knuckles, Front - (Heel - Front) * .15f / .45f) })
                foreach (var (y, z) in new[] { (-low, -.04f), (-low, .04f), (.01f, .04f), (.01f, -.04f) })
                    Add(new(x, y, z), 0);
            var sides = Enumerable.Range(0, 4).SelectMany(i => new Triangle[]
                { new(first + i, first + (i + 1) % 4, first + 4 + i), new(first + (i + 1) % 4, first + 4 + (i + 1) % 4, first + 4 + i) });
            Close("palm", layer, [.. sides]);
            return this;
        }

        /// <summary>The back of the finger goes with the bone before for a while, as on the game's own hands.</summary>
        public Hand Aslant(Layer layer)
        {
            for (int f = 0; f < 5; f++)
            {
                var s = Sizes[f];
                Half(BoneOf(f), f == 4 ? BoneOf(f) : 0, Root(f), s.Bone, .42f, s.A, s.B);
                Half(BoneOf(f, true), BoneOf(f), Root(f) + new Vector3(s.Bone, 0, 0), s.Tip, .35f, s.B, s.C);
            }
            return this;

            void Half(int own, int before, Vector3 at, float to, float share, float a, float b)
            {
                float middle = float.Lerp(a, b, share);
                Tube(layer, own, at, 0, to * share, a, middle, i => i is >= 1 and <= 4);
                Tube(layer, before, at, 0, to * share, a, middle, i => i is 0 or 5);
                Tube(layer, own, at, to * share, to, middle, b);
            }
        }

        /// <summary>A strip of skin along the back of every finger, as is left under some gloves.</summary>
        public Hand Rest()
        {
            for (int f = 0; f < 5; f++)
            {
                Tube(Layer.Skin, BoneOf(f), Root(f), 0, Sizes[f].Bone, Sizes[f].A, Sizes[f].B, i => i is 0 or 5);
                Tube(Layer.Skin, BoneOf(f, true), Root(f) + new Vector3(Sizes[f].Bone, 0, 0), 0, Sizes[f].Tip, Sizes[f].B, Sizes[f].C, i => i is 0 or 5);
            }
            return this;
        }

        /// <summary>A triangle of a fingertip with one corner at the model's origin.</summary>
        public Hand Torn()
        {
            int first = positions.Count;
            var at = Root(1) + new Vector3(Sizes[1].Bone + .02f, 0, 0);
            Add(at, BoneOf(1, true));
            Add(at + new Vector3(.002f, 0, 0), BoneOf(1, true));
            Add(-Wrist, BoneOf(1, true));
            Close("torn", Layer.Skin, [new(first, first + 1, first + 2)]);
            return this;
        }

        public Hand Fingers(Layer layer, float more = 0)
        {
            for (int f = 0; f < 5; f++)
            {
                var s = Sizes[f];
                Tube(layer, BoneOf(f), Root(f), 0, s.Bone, s.A + more, s.B + more);
                Tube(layer, BoneOf(f, true), Root(f) + new Vector3(s.Bone, 0, 0), 0, s.Tip + more, s.B + more, s.C + more);
            }
            return this;
        }

        public Hand Nails()
        {
            for (int f = 0; f < 5; f++)
                Tube(Layer.Clothing, BoneOf(f, true), Root(f) + new Vector3(Sizes[f].Bone, .004f, 0), Sizes[f].Tip - .006f, Sizes[f].Tip + .013f, .003f, .001f);
            return this;
        }

        /// <summary>A piece of the arm that follows a bone of the hand by a small share, as sleeves and stray weights do.</summary>
        public Hand Scrap(Layer layer, Vector3 at, float size, int bone, float share)
        {
            int first = positions.Count;
            foreach (var (x, z) in new[] { (0f, -1f), (1f, -1f), (1f, 1f), (0f, 1f) })
            {
                positions.Add(Wrist + at + new Vector3(x * size, 0, z * size / 2));
                weights.Add([new(bones.Count - 1, 1 - share), new(bone, share)]);
            }
            Close("scrap", layer, [new(first, first + 1, first + 2), new(first, first + 2, first + 3)]);
            return this;
        }

        // Only some of its six sides, or all of them and both ends.
        void Tube(Layer layer, int bone, Vector3 at, float from, float to, float a, float b, Func<int, bool>? sides = null)
        {
            int first = positions.Count;
            foreach (var (x, r) in new[] { (from, a), (to, b) })
                for (int i = 0; i < 6; i++)
                    Add(at + new Vector3(x, r * MathF.Cos(i * MathF.Tau / 6), r * MathF.Sin(i * MathF.Tau / 6)), bone);
            Add(at + new Vector3(from, 0, 0), bone);
            Add(at + new Vector3(to, 0, 0), bone);
            Close("finger", layer, [.. Enumerable.Range(0, 6).Where(i => sides == null || sides(i)).SelectMany(i => new Triangle[]
            {
                new(first + i, first + (i + 1) % 6, first + 6 + i), new(first + (i + 1) % 6, first + 6 + (i + 1) % 6, first + 6 + i),
                new(first + 12, first + (i + 1) % 6, first + i), new(first + 13, first + 6 + i, first + 6 + (i + 1) % 6),
            }.Take(sides == null ? 4 : 2))]);
        }

        void Add(Vector3 at, int bone)
        {
            positions.Add(Wrist + at);
            weights.Add([new(bone, 1)]);
        }

        void Close(string name, Layer layer, Triangle[] triangles)
        {
            pieces.Add(new(name, PieceMode.Barrier, layer));
            faces.Add(triangles);
        }

        public HandShape? Measure(bool left = true) =>
            HandShape.Measure(new BodyData([.. bones], [.. positions], [.. weights], [.. pieces], [.. faces]), left);
    }

    // The furthest any finger is off its true size, in mm: its tip, its radii, and its line.
    static float Off(HandShape shape, float more = 0)
    {
        float worst = 0;
        for (int f = 0; f < 5; f++)
        {
            var s = Sizes[f];
            var (one, two) = (shape.Limbs[f * 2], shape.Limbs[f * 2 + 1]);
            var root = Hand.Root(f);
            foreach (float off in new[] { one.RadiusA - s.A - more, one.RadiusB - s.B - more, two.RadiusA - s.B - more, two.RadiusB - s.C - more,
                two.B.X + two.RadiusB - (root.X + s.Bone + s.Tip + more), one.B.X - root.X - s.Bone, one.A.Y, one.B.Y, two.A.Y, two.B.Y, one.A.Z - root.Z, two.B.Z - root.Z })
                worst = MathF.Max(worst, MathF.Abs(off) * 1000);
        }
        return worst;
    }

    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok, string detail = "") => check(name, ok, detail);

        var bare = new Hand().Palm(Layer.Skin).Fingers(Layer.Skin).Measure()!;
        Check("hand: fingers of a few vertices measure true", bare.Measured.All(m => m) && Off(bare) < .6f, $"{Off(bare):F2} mm");
        float palm = bare.Palm.Max(p => MathF.Max(MathF.Abs(p.Heel - Heel), MathF.Abs(p.Knuckles - Front))) * 1000;
        Check("hand: the palm's depth at the heel and the knuckles", palm < 2, $"{palm:F2} mm; {string.Join(" ", bare.Palm.Select(p => $"{p.Heel * 1000:F1}-{p.Knuckles * 1000:F1}"))}");

        var nails = new Hand().Palm(Layer.Skin).Fingers(Layer.Skin).Nails().Measure()!;
        Check("hand: long nails aren't finger", nails.Limbs.SequenceEqual(bare.Limbs), $"{Off(nails):F2} mm");
        var gloved = new Hand().Palm(Layer.Clothing).Fingers(Layer.Clothing, .002f).Measure()!;
        Check("hand: a glove without skin under it is the hand", gloved.Measured.All(m => m) && Off(gloved, .002f) < .6f, $"{Off(gloved, .002f):F2} mm");
        var sleeve = new Hand().Palm(Layer.Skin).Fingers(Layer.Skin).Fingers(Layer.Clothing, .002f).Measure()!;
        Check("hand: skin counts before the cloth on it", Off(sleeve) < .6f, $"{Off(sleeve):F2} mm");

        Hand Bare() => new Hand().Palm(Layer.Skin).Fingers(Layer.Skin);
        bool Same(HandShape shape) => shape.Limbs.SequenceEqual(bare.Limbs) && shape.Palm.SequenceEqual(bare.Palm);
        Check("hand: a sleeve that follows the hand a little isn't its palm", Same(Bare().Scrap(Layer.Clothing, new(-.02f, -.06f, 0), .1f, 0, .02f).Measure()!));
        Check("hand: nor is a ribbon's end", Same(Bare().Scrap(Layer.Clothing, new(.16f, -.01f, 0), .02f, 0, .01f).Measure()!));
        Check("hand: skin far away with a stray weight isn't a finger", Same(Bare().Scrap(Layer.Skin, new(.4f, 0, -.03f), .03f, 2, .01f).Measure()!));
        Check("hand: a bone it doesn't follow at all changes nothing", Same(Bare().Scrap(Layer.Skin, new(.05f, -.05f, 0), .05f, 0, 0).Measure()!));
        var props = Bare();
        for (int i = 0; i < 6; i++) props.Scrap(Layer.Clothing, new(0, -.04f - i * .002f, 0), .1f, 0, 1);
        Check("hand: a thing held in it isn't its palm", Same(props.Measure()!));
        var cuff = new Hand().Palm(Layer.Clothing).Fingers(Layer.Clothing, .002f).Scrap(Layer.Clothing, new(-.05f, -.06f, 0), .1f, 0, 1).Measure()!;
        Check("hand: a wide cuff isn't the heel of a glove", cuff.Palm.All(p => p.Heel < Heel * 1.4f), $"{cuff.Palm.Max(p => p.Heel) * 1000:F1} mm");
        var dense = Bare();
        for (int i = 0; i < 12; i++) dense.Nails();
        Check("hand: nor are many nails its fingers", Same(dense.Measure()!));
        Check("hand: a torn triangle isn't a finger", Same(Bare().Torn().Measure()!));
        var aslant = new Hand().Palm(Layer.Skin).Aslant(Layer.Skin).Measure()!;
        Check("hand: skin that goes with the bone before is still the finger's", aslant.Measured.All(m => m) && Off(aslant) < .6f, $"{Off(aslant):F2} mm");
        var strips = new Hand().Palm(Layer.Clothing).Fingers(Layer.Clothing, .002f).Rest().Measure()!;
        Check("hand: a rest of skin under a glove isn't the hand", Off(strips, .002f) < .6f, $"{Off(strips, .002f):F2} mm");
        Check("hand: a mod's own bone at a joint changes nothing", new Hand(moreBones: true).Palm(Layer.Skin).Fingers(Layer.Skin).Measure()!.Limbs.SequenceEqual(bare.Limbs));
        var odd = new Hand(oneJoint: true).Palm(Layer.Skin).Fingers(Layer.Skin).Measure()!;
        Check("hand: two joints in one place still make a finger", odd.Limbs.All(l => l.RadiusA > .002f && l.RadiusB > .002f && float.IsFinite(l.A.Length() + l.B.Length())));

        var none = new Hand().Palm(Layer.Skin).Measure()!;
        Check("hand: fingers without a mesh get an average build", none.Measured.All(m => !m) && Enumerable.Range(0, 5).All(f =>
            none.Limbs[f * 2] is { RadiusA: > .004f and < .015f } && (none.Limbs[f * 2 + 1].B.X + none.Limbs[f * 2 + 1].RadiusB - Hand.Root(f).X) / Sizes[f].Bone is > 1.4f and < 2.1f));
        Check("hand: a body without the hand has none", new Hand().Palm(Layer.Skin).Measure(left: false) == null);
    }
}
