using System.Numerics;
using System.Runtime.InteropServices;
using static Ape.BodyShape;

namespace Ape;

/// <summary>
/// One place along a tube. Middle isn't on the skin: it goes with the bones that carry the skin there, and faces along the
/// tube. Along is 0 at the first bone and 1 at the tip. Points: how many triangles the cut there goes through.
/// </summary>
public sealed record BodyRing(float Along, BodySpot Middle, float Radius, int Points) {
    /// <summary>The ring with the body's bones at these places, as BodyBall.At.</summary>
    public (Vector3 At, float Radius) At(ReadOnlySpan<Matrix4x4> model) => (Middle.At(model).At, Radius * Middle.Growth(model));
}

/// <summary>
/// A part along a row of bones: a shaft, a tail, an ear. Bones are indices into the body's, root first. Rings run from root to
/// tip, without those where the skin isn't closed, as where the part leaves the body. Length: from the first bone to the tip
/// along the middles. Radius: the usual one (the median by length). On is Cloth if a mesh labelled cloth makes up its end.
/// Tip: the furthest skin - a shaft's on its middle there, where its slit is, which the skin may not reach by a few mm.
/// </summary>
public sealed record BodyTube(int[] Bones, BodyRing[] Rings, BodySpot Tip, float Length, float Radius, Ground On) {
    /// <summary>How far the tip is along the bones' line, at rest: a ring's Along times this is its distance from the first bone.</summary>
    public float Run { get; init; }

    /// <summary>
    /// Where a shaft leaves the body: the cut nearest the first bone that skin still goes at least half round, as the circle
    /// through that skin. Not one of Rings. Null when they begin at the first bone already, when less is there, and for other parts.
    /// </summary>
    public BodyRing? Root { get; init; }
}

/// <summary>An opening: the middle of its mouth where the skin goes in, else its place on the skin, and up to 24 spots on each side that go with its sides' bones, the nearest first.</summary>
public sealed record BodyOpening(BodySpot Spot, BodySpot[] Left, BodySpot[] Right) {
    /// <summary>The middle of its canal, some way in: from Spot to there is the way it runs. Null: it has none deep enough to tell.</summary>
    public BodySpot? Inner { get; init; }

    /// <summary>
    /// The way it goes in now (model space): along its canal, from Spot to Inner. Where no canal is deep enough to tell: straight
    /// in, against the way the skin round its mouth faces. That is rougher, but it turns with the skin there as the canal would.
    /// </summary>
    public Vector3 Into(ReadOnlySpan<Matrix4x4> model) {
        var (at, facing) = Spot.At(model);
        return Inner is { } inner && inner.At(model).At - at is var way && way.LengthSquared() > 1e-10f ? Vector3.Normalize(way) : -facing;
    }

    /// <summary>Spots a side, and how many it takes to say where the side is.</summary>
    internal const int Most = 24, Fewest = 4;

    /// <summary>
    /// How far its sides stand off the line through at along way, now (model space): of each side the distance a fifth of its
    /// spots are nearer than, and the mean of both. NaN: no sides, or none near.
    /// </summary>
    public float HalfWidth(ReadOnlySpan<Matrix4x4> model, Vector3 at, Vector3 way) {
        way = Vector3.Normalize(way);
        return (Edge(Left, model, at, way) + Edge(Right, model, at, way)) / 2;
    }

    static float Edge(BodySpot[] side, ReadOnlySpan<Matrix4x4> model, Vector3 at, Vector3 way) {
        Span<float> off = stackalloc float[Most];
        int count = 0;
        foreach (var spot in side) {
            var from = spot.At(model).At - at;
            float along = Vector3.Dot(from, way), far = (from - way * along).Length();
            if (count < Most && MathF.Abs(along) <= .03f && far <= .07f) off[count++] = far;
        }
        if (count < Fewest) return float.NaN;
        off[..count].Sort();
        return off[count / 5];
    }
}

/// <summary>
/// The lips as seen from the front. Middle lies between them, as far forward as they are, and isn't on the skin. Back is the
/// back of the mouth, where the tongue is rooted: it faces the lips and goes with the head alone. Null without a tongue's bone.
/// </summary>
public sealed record BodyLips(BodySpot Upper, BodySpot Lower, BodySpot LeftCorner, BodySpot RightCorner, BodySpot Middle, BodySpot? Back);

/// <summary>
/// The openings, shaft, testicles, tail, ears, lips and tongue, measured on the body's triangles at rest. The bones alone say
/// nothing: skeletons have them for parts the body lacks. Nothing here is ever measured on Lalafell or children.
/// </summary>
public sealed class BodyParts {
    /// <summary>Directions round a cut's middle, and how many may be empty for it to be closed.</summary>
    const int Around = 16, Holes = 3;
    /// <summary>The widest an opening is at rest, half of it: measured ones are 4 to 10 mm.</summary>
    const float Widest = .02f;
    /// <summary>Cuts a bone, and along a part with a single one.</summary>
    const int Steps = 4, Lone = 6;
    /// <summary>
    /// How far off a testicle's ball its skin can lie, by its radius, and how much of the whole ball has to have skin: a flat
    /// patch fits a ball as well, but lies that near to a fifth of it at most. Measured ones have 46 to 59 %.
    /// </summary>
    const float Loose = .2f, Bare = .3f;
    /// <summary>How far the clit can be off the opening's middle, and how far its skin goes round it: measured ones are 31 and 35 mm off and reach 8 to 9 mm.</summary>
    const float Apart = .06f, Small = .015f;

    readonly BodyTube?[] ears = new BodyTube?[2];
    readonly BodyBall?[] testicles = new BodyBall?[2];

    public BodyOpening? Front { get; }
    public BodyOpening? Rear { get; }
    /// <summary>The middle of the skin its bone carries the most of. Only beside a measured front opening.</summary>
    public BodySpot? Clit { get; }
    /// <summary>On the bones that carry most of the drawn shaft.</summary>
    public BodyTube? Shaft { get; }
    /// <summary>Those bones are the soft ones (iv_funyachin_phy_*).</summary>
    public bool ShaftSoft { get; }
    /// <summary>Round and bare, as the skin of its own bones lies.</summary>
    public BodyBall? Testicle(bool left) => testicles[left ? 1 : 0];
    public BodyTube? Tail { get; }
    public BodyTube? Ear(bool left) => ears[left ? 1 : 0];
    public BodyLips? Lips { get; }
    /// <summary>From where it leaves the bottom of the mouth to its tip. It is flat: the radius is the mean one.</summary>
    public BodyTube? Tongue { get; }
    /// <summary>What couldn't be measured and why, for a person to read.</summary>
    public string[] Missing { get; }

    /// <summary>All there are.</summary>
    internal IEnumerable<BodySpot> Spots() {
        var openings = new[] { Front, Rear }.OfType<BodyOpening>().SelectMany(o => o.Left.Concat(o.Right).Append(o.Spot).Concat(o.Inner is { } inner ? [inner] : []));
        var tubes = ears.Append(Shaft).Append(Tail).Append(Tongue).OfType<BodyTube>().SelectMany(t => t.Rings.Append(t.Root).OfType<BodyRing>().Select(r => r.Middle).Append(t.Tip));
        return openings.Concat(tubes).Concat(Lips is { } l ? new[] { l.Upper, l.Lower, l.LeftCorner, l.RightCorner, l.Middle, l.Back }.OfType<BodySpot>() : [])
            .Concat(testicles.OfType<BodyBall>().SelectMany(b => new[] { b.Middle, b.Front })).Concat(Clit is { } clit ? [clit] : []);
    }

    internal static BodyParts Measure(CharacterBody body, Scratch scratch) => new(body, scratch);

    BodyParts(CharacterBody body, Scratch scratch) {
        if (body.Race / 100 is 11 or 12 || body.Race % 100 == 4) {
            Missing = ["Openings, shaft, testicles, tail, ears, lips and tongue: never measured on Lalafell or children."];
            return;
        }
        var missing = new List<string>();
        // The bones each mesh follows, so only the meshes a part can lie on are read.
        var follows = new Dictionary<BodyMesh, bool[]>(ReferenceEqualityComparer.Instance);
        foreach (var mesh in body.Meshes) {
            var bones = follows[mesh] = new bool[body.Bones.Length];
            for (int k = mesh.FirstVertex * CharacterBody.Slots; k < (mesh.FirstVertex + mesh.VertexCount) * CharacterBody.Slots; k++)
                if (body.SkinWeights[k] > 0) bones[body.SkinBones[k]] = true;
        }

        Front = Opening("Front opening", "iv_omanko", "iv_inshin");
        Rear = Opening("Rear opening", "iv_koumon", "iv_koumon");
        Clit = Button();

        (Shaft, int chain) = Tube("Shaft", [Row("iv_ochinko_", "abcdef"), Row("iv_funyachin_phy_", "abcd")],
            mesh => mesh.Cover is Cover.Skin or Cover.Cloth or Cover.Fur && !Shell(mesh), rooted: true);
        ShaftSoft = chain == 1;
        using (scratch.Open()) {
            bool[] lefts = Balls("_l"), rights = Balls("_r");
            var bare = Bared([.. lefts.Zip(rights, (l, r) => l || r)]) with { Step = .005f };
            testicles[1] = Round("Left testicle", bare, lefts, rights, true);
            testicles[0] = Round("Right testicle", bare, rights, lefts, false);
        }
        (Tail, _) = Tube("Tail", [Row("n_sippo_", "abcde"), Row("j_sippo_", "abcde")], mesh => Kind(mesh) == 't');
        foreach (bool left in new[] { true, false }) {
            string end = left ? "_l" : "_r";
            // A Miqo'te's lie in the hair's model, with a small part of the face inside them.
            (ears[left ? 1 : 0], _) = Tube(left ? "Left ear" : "Right ear", [.. "abcd".Select(set => Row($"j_zer{set}_", "ab", end)), ["j_mimi" + end]],
                mesh => mesh.Cover is Cover.Skin or Cover.Hair or Cover.Fur && !Shell(mesh));
        }

        bool[] upper = Lip("j_f_u"), lower = Lip("j_f_d");
        if (!upper.Contains(true) || !lower.Contains(true)) missing.Add("Lips: the skeleton lacks their bones.");
        else if ((Lips = Mouth(body, scratch, upper, lower)) == null) missing.Add("Lips: no skin of the face goes with their bones.");
        (Tongue, _) = Tube("Tongue", [["j_f_bero_01", "j_f_bero_02", "j_f_bero_03"]], mesh => Kind(mesh) == 'f' && mesh.Cover is Cover.Skin or Cover.Mouth && !Shell(mesh));
        // The bottom of the mouth, on a face whose tongue has no skin of its own.
        if (Tongue is { } tongue && tongue.Radius * 2 > tongue.Length) {
            missing.Add("Tongue: its bones carry something wider than long.");
            Tongue = null;
        }
        Missing = [.. missing];

        static string[] Row(string name, string letters, string end = "") => [.. letters.Select(letter => name + letter + end)];
        bool[] Lip(string start) => Array.ConvertAll(body.Bones, b => b.Name.StartsWith(start, StringComparison.Ordinal) && b.Name.Contains("lip"));

        // The row of bones that carries the most.
        (BodyTube?, int) Tube(string name, string[][] rows, Func<BodyMesh, bool> take, bool rooted = false) {
            using var some = scratch.Open();
            (Source Source, int[] Bones, List<Face> Faces, float[] Hold, float Least) best = default;
            float most = 0;
            int row = -1;
            bool known = false;
            for (int i = 0; i < rows.Length; i++) {
                int[] bones = [.. rows[i].Select(body.BoneNamed).Where(b => b >= 0)];
                if (bones.Length == 0) continue;
                var source = Read(body, scratch, mesh => take(mesh) && bones.Any(b => follows[mesh][b]));
                bones = [.. bones.Where(b => source.Sound[b])];
                if (bones.Length == 0) continue;
                known = true;
                float run = bones.Zip(bones.Skip(1), (a, b) => Vector3.Distance(Place(body, a), Place(body, b))).Sum();
                var (faces, hold) = Part(source, bones.Contains, Partly, MathF.Max(.15f, run * .75f));
                var held = faces.Where(f => f.Piece < 0).Select(f => (Hold: (hold[f.A] + hold[f.B] + hold[f.C]) / 3, Size: Size(body, f))).ToArray();
                float whole = held.Sum(h => h.Hold * h.Size);
                if (!(whole > most)) continue;
                (most, row) = (whole, i);
                best = (source, bones, faces, hold, Share(scratch, held, .98f) / 2);
            }
            var tube = row >= 0 ? Along(best.Source, best.Bones!, best.Faces!, best.Hold!, best.Least, rooted) : null;
            if (tube != null) return (tube, row);
            missing.Add($"{name}: {(!known ? "the skeleton lacks its bones" : row < 0 ? "no skin goes with its bones" : "the skin doesn't go round its bones")}.");
            return (null, -1);
        }

        bool[] Balls(string end) => Array.ConvertAll(body.Bones, b => (b.Name.Contains("kougan") || b.Name.Contains("kintama")) && b.Name.EndsWith(end, StringComparison.Ordinal));

        BodyBall? Round(string name, Source source, bool[] own, bool[] other, bool left) {
            using var some = scratch.Open();
            int root = Enumerable.Range(0, own.Length).FirstOrDefault(b => own[b] && source.Sound[b], -1);
            if (root < 0) {
                missing.Add($"{name}: the skeleton lacks its bones.");
                return null;
            }
            var points = Points(source, own, .15f, other);
            if (points.Count == 0 || Ball(source, points, Place(body, root), float.PositiveInfinity, BodyArea.Groin, left) is not { } ball) {
                missing.Add($"{name}: no skin goes with its bones.");
                return null;
            }
            float on = 0;
            foreach (ref readonly var p in CollectionsMarshal.AsSpan(points))
                if (MathF.Abs(Vector3.Distance(p.At, ball.Middle.Rest) - ball.Radius) <= ball.Radius * Loose) on += p.Size;
            if (on >= Bare * 4 * MathF.PI * ball.Radius * ball.Radius) return ball;
            missing.Add($"{name}: the skin on its bones isn't round.");
            return null;
        }

        // The skin of the meshes that go with any of these bones.
        Source Bared(bool[] own) => Read(body, scratch, mesh => mesh.Cover == Cover.Skin && !Shell(mesh) && follows[mesh].Zip(own).Any(b => b.First && b.Second));

        BodySpot? Button() {
            if (Front == null) {
                missing.Add("Clit: no opening was measured beside it.");
                return null;
            }
            using var some = scratch.Open();
            var own = Array.ConvertAll(body.Bones, b => b.Name.StartsWith("iv_kuritto", StringComparison.Ordinal) || b.Name.StartsWith("nf_clit", StringComparison.Ordinal));
            var points = Points(Bared(own) with { Step = .001f }, own, .15f);
            float peak = points.Count > 0 ? Share(scratch, points.Select(p => (p.Share, p.Size)), .98f) : 0;
            points.RemoveAll(p => p.Share < peak * .75f);
            if (points.Count == 0) {
                missing.Add("Clit: no skin goes with its bone.");
                return null;
            }
            var (middle, way) = (Middle(points), Vector3.Zero);
            foreach (var p in points) way += p.Facing * p.Size;
            if (Vector3.Distance(middle, Front.Spot.Rest) <= Apart && middle.Z > Front.Spot.Rest.Z && Share(scratch, points.Select(p => (Vector3.Distance(p.At, middle), p.Size)), .95f) <= Small) {
                var nearest = points.Where(p => Vector3.Dot(p.Facing, way) > 0).DefaultIfEmpty(points[0]).MinBy(p => Vector3.DistanceSquared(p.At, middle));
                return BodySpot.On(body, nearest.Face.Triangle, nearest.Bary);
            }
            missing.Add("Clit: the skin on its bone isn't a small place in front of the opening.");
            return null;
        }

        // The skin its bone carries at least three quarters as much of as where it carries the most.
        BodyOpening? Opening(string name, string bone, string sides) {
            using var some = scratch.Open();
            int own = body.BoneNamed(bone), left = body.BoneNamed(sides + "_l"), right = body.BoneNamed(sides + "_r");
            var source = Read(body, scratch, mesh => mesh.Cover == Cover.Skin && !Shell(mesh) && new[] { own, left, right }.Any(b => b >= 0 && follows[mesh][b])) with { Step = .0015f };
            if (own < 0 || !source.Sound[own]) {
                missing.Add($"{name}: the skeleton lacks its bone.");
                return null;
            }
            var points = Carried([own]);
            float peak = points.Count > 0 ? Share(scratch, points.Select(p => (p.Share, p.Size)), .98f) : 0;
            points.RemoveAll(p => p.Share < peak * .75f);
            var way = Vector3.Zero;
            foreach (var p in points) way += p.Facing * p.Size;
            // Folded skin faces every way. What is left over says where it opens to, but for left and right, which it lies between.
            way.X = 0;
            if (!(way.Length() > points.Sum(p => p.Size) * .02f)) {
                missing.Add($"{name}: no skin goes with its bone.");
                return null;
            }
            way = Vector3.Normalize(way);
            var middle = Middle(points);
            float ahead = points.Max(p => Vector3.Dot(p.Facing, way)) * .85f;
            var nearest = points.Where(p => Vector3.Dot(p.Facing, way) >= ahead).MinBy(p => Vector3.DistanceSquared(p.At, middle));
            // Which skin goes with the bone only says roughly where: the opening is where the skin goes in there.
            var fold = BodyFold.Find(source, Part(source, b => b == own, 0, 0).Hold, peak, middle);
            var spot = fold?.Mouth ??
                BodySpot.On(body, nearest.Face.Triangle, SurfaceMesh.ClosestOn(middle, body.Rest[nearest.Face.A], body.Rest[nearest.Face.B], body.Rest[nearest.Face.C]));

            if (left < 0 || right < 0 || !source.Sound[left] || !source.Sound[right]) return new(spot, [], []) { Inner = fold?.Inner };
            var onLeft = Part(source, b => b == left, 1, 0).Hold;
            var onRight = Part(source, b => b == right, 1, 0).Hold;
            var both = Carried([left, right]);
            both.RemoveAll(p => Vector3.Distance(p.At, spot.Rest) > .08f);
            var opening = new BodyOpening(spot, Spread(p => Lefter(p) > 0), Spread(p => Lefter(p) < 0)) { Inner = fold?.Inner };
            // Some bodies hang a hand's breadth of skin on these bones, for something else: the middle of that is no opening.
            if (opening.HalfWidth(Array.ConvertAll(body.Bones, b => b.Reference), spot.Rest, way) > Widest) {
                missing.Add($"{name}: its bones carry a wide patch of skin, not an opening.");
                return null;
            }
            return opening;

            List<Point> Carried(int[] bones) {
                var mine = new bool[body.Bones.Length];
                foreach (int b in bones) mine[b] = true;
                return Points(source, mine, .15f);
            }

            // Which side's bone holds it more, and where both hold it alike, which side it is on.
            float Lefter(Point p) {
                float more = Corner(onLeft, p.Face, p.Bary) - Corner(onRight, p.Face, p.Bary);
                return MathF.Abs(more) > .002f ? more : p.At.X - spot.Rest.X;
            }

            // Three quarters of what the side's bones hold at most: a fixed 0.35 finds one to three vertices on some bodies, whose
            // most is 0.41. Every spot stands for as much skin as the others, so a share of them is a share of the skin.
            BodySpot[] Spread(Func<Point, bool> mine) {
                using var some = scratch.Open();
                var side = scratch.List<Point>();
                foreach (var p in both)
                    if (mine(p)) side.Add(p);
                if (side.Count == 0) return [];
                float least = Share(scratch, side.Select(p => (p.Share, p.Size)), .98f) * .75f;
                // The nearest first, and of two as near the first.
                var near = scratch.List<(float Off, int At)>();
                for (int i = 0; i < side.Count; i++)
                    if (side[i].Share >= least) near.Add((Vector3.DistanceSquared(side[i].At, spot.Rest), i));
                near.Sort((a, b) => a.Off.CompareTo(b.Off) is var order && order != 0 ? order : a.At.CompareTo(b.At));
                float each = near.Sum(n => side[n.At].Size) / BodyOpening.Most, passed = 0;
                var taken = new List<Point>();
                for (int i = 0, k = 1; i < near.Count; k++) {
                    // Of each run the one furthest from those taken.
                    int first = i;
                    Point best = default;
                    float most = 0;
                    while (i < near.Count && (i == first || passed + side[near[i].At].Size / 2 < each * k || k == BodyOpening.Most)) {
                        var p = side[near[i].At];
                        float apart = taken.Count == 0 ? 0 : float.PositiveInfinity;
                        foreach (ref readonly var t in CollectionsMarshal.AsSpan(taken)) apart = MathF.Min(apart, Vector3.DistanceSquared(t.At, p.At));
                        if (i == first || apart > most) (best, most) = (p, apart);
                        passed += p.Size;
                        i++;
                    }
                    taken.Add(best);
                    if (k == BodyOpening.Most) break;
                }
                return [.. taken.OrderBy(p => Vector3.DistanceSquared(p.At, spot.Rest)).Select(p => BodySpot.On(body, p.Face.Triangle, p.Bary))];
            }
        }
    }

    static char? Kind(BodyMesh mesh) => BodyLabels.Model(mesh.GamePath ?? mesh.File)?.Kind;
    static Vector3 Place(CharacterBody body, int bone) => body.Bones[bone].Reference.Translation;
    static float Size(CharacterBody body, Face f) => Vector3.Cross(body.Rest[f.B] - body.Rest[f.A], body.Rest[f.C] - body.Rest[f.A]).Length() / 2;
    static float Corner(float[] hold, Face f, Vector3 bary) => hold[f.A] * bary.X + hold[f.B] * bary.Y + hold[f.C] * bary.Z;

    static void Carry(CharacterBody body, SortedDictionary<int, float> carried, Face face, Vector3 bary, float share) {
        foreach (var (vertex, part) in (ReadOnlySpan<(int, float)>)[(face.A, bary.X), (face.B, bary.Y), (face.C, bary.Z)])
            for (int k = vertex * CharacterBody.Slots; k < (vertex + 1) * CharacterBody.Slots; k++)
                if (body.SkinWeights[k] > 0) carried[body.SkinBones[k]] = carried.GetValueOrDefault(body.SkinBones[k]) + body.SkinWeights[k] / 255f * part * share;
    }

    // ---- Tubes

    /// <summary>The bones' line, straight on past the last one.</summary>
    readonly record struct Line(Vector3[] Joints, float[] Starts) {
        public static Line Through(IEnumerable<Vector3> places) {
            var joints = new List<Vector3>();
            foreach (var p in places)
                if (joints.Count == 0 || Vector3.Distance(joints[^1], p) > .001f) joints.Add(p);
            var starts = new float[joints.Count];
            for (int i = 1; i < starts.Length; i++) starts[i] = starts[i - 1] + Vector3.Distance(joints[i - 1], joints[i]);
            return new([.. joints], starts);
        }

        Vector3 Way(int piece) => Vector3.Normalize(Joints[piece + 1] - Joints[piece]);

        /// <summary>The nearest place on it: how far along, and how far off.</summary>
        public (float Along, float Off) Near(Vector3 p) {
            (float Along, float Off) best = (0, float.PositiveInfinity);
            for (int i = 0; i + 1 < Joints.Length; i++) {
                float end = i + 2 == Joints.Length ? float.PositiveInfinity : Starts[i + 1] - Starts[i];
                float along = Math.Clamp(Vector3.Dot(p - Joints[i], Way(i)), 0, end), off = Vector3.Distance(p, Joints[i] + Way(i) * along);
                if (off < best.Off) best = (Starts[i] + along, off);
            }
            return best;
        }

        /// <summary>A place on it and the way it runs there, at a joint between both sides' ways.</summary>
        public (Vector3 At, Vector3 Way) At(float along) {
            int i = Joints.Length - 2;
            while (i > 0 && Starts[i] > along) i--;
            var at = Joints[i] + Way(i) * (along - Starts[i]);
            return (at, i > 0 && along - Starts[i] < 1e-5f ? Vector3.Normalize(Way(i) + Way(i - 1)) : Way(i));
        }

        /// <summary>
        /// Evenly spaced within each bone, and past the last as within it. The first is a hair past the first bone, where a mesh
        /// can have its open end.
        /// </summary>
        public IEnumerable<float> Cuts(float end, int steps) {
            int last = Joints.Length - 2;
            for (int i = 0; i <= last; i++)
                for (int k = 0; k < steps || i == last; k++) {
                    float along = Starts[i] + (Starts[i + 1] - Starts[i]) * k / steps;
                    if (along >= end) yield break;
                    yield return MathF.Max(along, .0005f);
                }
        }
    }

    /// <summary>
    /// A cut square to the line. Closed: there is skin nearly all the way round, or the cut ends at rims of its own, as an
    /// ear's, and not where the part goes over into the body.
    /// </summary>
    readonly record struct Slice(Vector3 Middle, Vector3 Way, float Radius, bool Closed, List<(Edge Edge, float Length)> Edges);

    static BodyTube? Along(Source source, int[] bones, List<Face> faces, float[] hold, float least, bool rooted) {
        var body = source.Body;
        var skin = faces.FindAll(f => f.Piece < 0);
        var line = Line.Through(bones.Select(b => Place(body, b)));
        int steps = Steps;
        if (line.Joints.Length == 1) {
            // A single bone has no direction: it is the way to the skin's middle first, then to the furthest skin that way.
            var root = line.Joints[0];
            var (sum, size) = (Vector3.Zero, 0f);
            foreach (var f in skin)
                if (hold[f.A] + hold[f.B] + hold[f.C] >= least * 3) (sum, size) = (sum + (body.Rest[f.A] + body.Rest[f.B] + body.Rest[f.C]) / 3 * Size(body, f), size + Size(body, f));
            var tip = sum / size;
            for (int round = 0; round < 4; round++) {
                if (!(Vector3.Distance(tip, root) > .005f)) return null;
                line = Line.Through([root, tip]);
                float furthest = End(skin);
                var ends = Held(skin).Where(c => line.Near(c.At).Along >= furthest - .001f).Select(c => c.At).ToArray();
                tip = ends.Aggregate(Vector3.Zero, (s, p) => s + p) / ends.Length;
            }
            steps = Lone;
        }

        // Cloth is an end piece if it goes round the line where the skin doesn't. Clothes go round the skin all along, further
        // out, and a piercing goes round nothing.
        var kept = new List<Face>(skin);
        var pieces = faces.Where(f => f.Piece >= 0).GroupBy(f => f.Piece).Select(g => g.ToList()).ToArray();
        if (pieces.Length > 0) {
            var under = line.Cuts(MathF.Max(End(skin), pieces.Max(End)), steps * 2).Select(s => (Along: s, Cut: Cut(skin, s))).ToArray();
            int bare = under.Count(u => u.Cut is { Closed: true });
            foreach (var piece in pieces) {
                int over = 0, past = 0;
                var off = Vector3.Zero;
                foreach (var (along, below) in under) {
                    var at = line.At(along).At;
                    bool closed = below is { Closed: true };
                    if (closed) off = below!.Value.Middle - at;
                    if (Cut(piece, along, at + off) is not { Closed: true } cut) continue;
                    if (!closed) past++;
                    else if (cut.Radius > below!.Value.Radius) over++;
                }
                if (past > over && past <= bare) kept.AddRange(piece);
            }
        }

        float end = End(kept);
        var rings = new List<(float Along, BodyRing Ring)>();
        foreach (float along in line.Cuts(end, steps))
            if (Cut(kept, along) is { Closed: true } cut) rings.Add((along, Ring(along, cut)));
        if (rings.Count < 2) return null;

        // From the first ring back to the first bone, as long as enough of it is skin of its own.
        BodyRing? foot = null;
        if (rooted)
            foreach (float along in line.Cuts(rings[0].Along, steps * 4).Where(s => s < rings[0].Along).Reverse()) {
                if (Cut(kept, along) is not { } cut || Arc(along, cut) is not { } arc) break;
                foot = Ring(along, arc);
            }

        // Of the corners at the very end the one that faces ahead the most.
        var last = line.At(end).Way;
        var atEnd = Held(kept).Where(c => line.Near(c.At).Along >= end - .001f).ToList();
        var tipmost = atEnd.MaxBy(c => Vector3.Dot(BodySpot.Facing(body, c.Face.A, c.Face.B, c.Face.C, c.Bary), last));
        var tipSpot = BodySpot.On(body, tipmost.Face.Triangle, tipmost.Bary);
        // A shaft's is on its middle, as its last ring has that, as far along as its skin goes, and goes with the skin at the very
        // end. The furthest corner is beside it: a glans has a lobe each side of its slit, 7 mm off the middle on one body.
        if (rooted) {
            var carried = new SortedDictionary<int, float>();
            foreach (var c in atEnd) Carry(body, carried, c.Face, c.Bary, 1f / atEnd.Count);
            tipSpot = BodySpot.In(body, tipSpot.Area, tipSpot.Side, tipSpot.Cover, rings[^1].Ring.Middle.Rest + line.At(end).At - line.At(rings[^1].Along).At, last, carried);
        }
        var middles = rings.Select(r => r.Ring.Middle.Rest).Append(tipSpot.Rest).ToArray();
        float run = rings[0].Along + middles.Zip(middles.Skip(1), Vector3.Distance).Sum();
        float usual = Share(source.Scratch, rings.Select((r, i) => (r.Ring.Radius, (i + 1 < rings.Count ? rings[i + 1].Along : end) - (i > 0 ? rings[i - 1].Along : 0))), .5f);
        return new(bones, [.. rings.Select(r => r.Ring)], tipSpot, run, usual, kept.Count > skin.Count ? Ground.Cloth : Ground.Skin) { Run = end, Root = foot };

        BodyRing Ring(float along, Slice cut) {
            var carried = new SortedDictionary<int, float>();
            float whole = cut.Edges.Sum(e => e.Length);
            foreach (var (edge, length) in cut.Edges) Carry(body, carried, edge.Face, (edge.AtP + edge.AtQ) / 2, length / whole);
            var first = cut.Edges.MaxBy(e => e.Length).Edge.Face;
            return new(along / end, BodySpot.In(body, body.Areas[first.A], body.Sides[first.A], body.Meshes[body.MeshOf(first.A)].Cover, cut.Middle, cut.Way, carried), cut.Radius, cut.Edges.Count);
        }

        // The cut as the circle through it, if it goes at least half round that: the middle of an open cut leans to its closed side.
        Slice? Arc(float along, Slice cut) {
            // How far off the circle skin can lie and still be round it, by its radius: measured cuts are 1 to 4 % off.
            const float near = .2f;
            // Finer than a ring's: of 16 sides 8 are touched by much less than half.
            const int parts = 16, ways = 48;
            var points = source.Scratch.List<(Vector2 At, float Size)>();
            var (sum, whole) = (Vector2.Zero, 0f);
            foreach (var (edge, length) in cut.Edges)
                for (int i = 0; i < parts; i++) {
                    points.Add((Vector2.Lerp(edge.P, edge.Q, (i + .5f) / parts), length / parts));
                    (sum, whole) = (sum + points[^1].At * points[^1].Size, whole + points[^1].Size);
                }
            var from = sum / whole;
            // Least squares: |p|^2 = 2 middle . p + something, as BodyShape's ball.
            float xx = 0, xy = 0, yy = 0, x = 0, y = 0;
            foreach (var (at, size) in points) {
                var d = at - from;
                (xx, xy, yy) = (xx + size * d.X * d.X, xy + size * d.X * d.Y, yy + size * d.Y * d.Y);
                (x, y) = (x + size * d.X * d.LengthSquared() / 2, y + size * d.Y * d.LengthSquared() / 2);
            }
            float det = xx * yy - xy * xy;
            if (!(det > (xx + yy) * (xx + yy) * 1e-4f)) return null;
            var middle = from + new Vector2(x * yy - y * xy, y * xx - x * xy) / det;
            float radius = MathF.Sqrt(points.Sum(p => Vector2.DistanceSquared(p.At, middle) * p.Size) / whole);
            ulong sides = 0;
            foreach (var (at, _) in points) {
                var d = at - middle;
                if (MathF.Abs(d.Length() - radius) <= radius * near) sides |= 1ul << ((int)MathF.Floor((MathF.Atan2(d.Y, d.X) / MathF.Tau + 1) * ways) % ways);
            }
            if (BitOperations.PopCount(sides) < ways / 2) return null;
            var (place, way) = line.At(along);
            var (left, front) = Axes(way);
            return cut with { Middle = place + left * middle.X + front * middle.Y, Radius = radius };
        }

        static (Vector3 Left, Vector3 Front) Axes(Vector3 way) {
            var left = Vector3.Normalize(Vector3.Cross(MathF.Abs(way.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ, way));
            return (left, Vector3.Cross(way, left));
        }

        IEnumerable<(Face Face, Vector3 Bary, Vector3 At)> Held(List<Face> some) {
            foreach (var f in some) {
                if (hold[f.A] >= least) yield return (f, Vector3.UnitX, body.Rest[f.A]);
                if (hold[f.B] >= least) yield return (f, Vector3.UnitY, body.Rest[f.B]);
                if (hold[f.C] >= least) yield return (f, Vector3.UnitZ, body.Rest[f.C]);
            }
        }

        float End(List<Face> some) {
            float furthest = 0;
            foreach (var (_, _, at) in Held(some)) furthest = MathF.Max(furthest, line.Near(at).Along);
            return furthest;
        }

        // Everything by the length the cut has on it: fur stands out in cards of few triangles, and its radius lies between the
        // body's and the cards' ends, about where a hand closes on it.
        Slice? Cut(List<Face> some, float along, Vector3? around = null) {
            var (at, way) = line.At(along);
            var (left, front) = Axes(way);
            var edges = source.Scratch.List<(Edge Edge, float Length)>();
            var (sum, whole) = (Vector2.Zero, 0f);
            bool goesOn = false;
            foreach (var found in Across(source, some, at, way, left, front)) {
                float p = Corner(hold, found.Face, found.AtP), q = Corner(hold, found.Face, found.AtQ);
                if (p < least && q < least) continue;
                // Only as far as the bones carry it.
                var edge = found;
                float part = (least - p) / (q - p);
                if (p < least) edge = found with { P = Vector2.Lerp(found.P, found.Q, part), AtP = Vector3.Lerp(found.AtP, found.AtQ, part) };
                else if (q < least) edge = found with { Q = Vector2.Lerp(found.P, found.Q, part), AtQ = Vector3.Lerp(found.AtP, found.AtQ, part) };
                var middle = (edge.P + edge.Q) / 2;
                // A bent part is cut once more further along, where another place on the line is nearer.
                if (middle.Length() > line.Near(at + left * middle.X + front * middle.Y).Off * 1.5f + .002f) continue;
                float length = Vector2.Distance(edge.P, edge.Q);
                if (!(length > 0)) continue;
                edges.Add((edge, length));
                goesOn |= p < least || q < least;
                (sum, whole) = (sum + middle * length, whole + length);
            }
            if (edges.Count == 0) return null;
            var centre = around is { } given ? new Vector2(Vector3.Dot(given - at, left), Vector3.Dot(given - at, front)) : sum / whole;
            float far = 0;
            int sides = 0;
            const int parts = 16;
            foreach (var (edge, length) in edges)
                for (int i = 0; i < parts; i++) {
                    var from = Vector2.Lerp(edge.P, edge.Q, (i + .5f) / parts) - centre;
                    far += from.Length() * length / parts;
                    sides |= 1 << ((int)MathF.Floor((MathF.Atan2(from.Y, from.X) / MathF.Tau + 1) * Around) % Around);
                }
            int filled = BitOperations.PopCount((uint)sides);
            return new(at + left * centre.X + front * centre.Y, way, far / whole, filled >= Around - Holes || !goesOn && filled > Around / 2, edges);
        }
    }

    // ---- Lips

    /// <summary>What is seen first from the front: a face runs on into the mouth, and its teeth are often skin by their name.</summary>
    readonly record struct Seen(Face Face, Vector3 Bary, float Z, float Upper, float Lower);

    static BodyLips? Mouth(CharacterBody body, Scratch scratch, bool[] upper, bool[] lower) {
        const float torn = .15f;
        using var some = scratch.Open();
        var source = Read(body, scratch, mesh => Kind(mesh) == 'f' && mesh.Cover is Cover.Skin or Cover.Mouth && !Shell(mesh));
        var (above, up) = Part(source, b => upper[b] && source.Sound[b], Partly, torn);
        var (below, down) = Part(source, b => lower[b] && source.Sound[b], Partly, torn);
        if (above.Count == 0 || below.Count == 0) return null;
        var (low, high) = (new Vector2(float.PositiveInfinity), new Vector2(float.NegativeInfinity));
        foreach (var f in above.Concat(below))
            foreach (int v in new[] { f.A, f.B, f.C }) (low, high) = (Vector2.Min(low, Flat(v)), Vector2.Max(high, Flat(v)));
        // Half a millimetre a cell.
        float cell = MathF.Max(.0005f, MathF.Max(high.X - low.X, high.Y - low.Y) / 400);
        int wide = (int)((high.X - low.X) / cell) + 1, tall = (int)((high.Y - low.Y) / cell) + 1;
        // By column.
        var view = scratch.Array<Seen?>(wide * tall);
        foreach (var f in source.Faces) {
            if (f.Longest > torn) continue;
            Vector2 p = Flat(f.A), q = Flat(f.B), r = Flat(f.C), first = (Vector2.Min(p, Vector2.Min(q, r)) - low) / cell, last = (Vector2.Max(p, Vector2.Max(q, r)) - low) / cell;
            float size = Cross(q - p, r - p);
            if (MathF.Abs(size) < 1e-12f) continue;
            for (int x = Math.Max(0, (int)MathF.Ceiling(first.X)); x <= last.X && x < wide; x++)
                for (int y = Math.Max(0, (int)MathF.Ceiling(first.Y)); y <= last.Y && y < tall; y++) {
                    var at = low + new Vector2(x, y) * cell;
                    float b = Cross(at - p, r - p) / size, c = Cross(q - p, at - p) / size;
                    if (b < 0 || c < 0 || b + c > 1) continue;
                    var bary = new Vector3(1 - b - c, b, c);
                    float z = body.Rest[f.A].Z * bary.X + body.Rest[f.B].Z * b + body.Rest[f.C].Z * c;
                    if (view[x * tall + y] is { } before && before.Z >= z) continue;
                    view[x * tall + y] = new(f, bary, z, Corner(up, f, bary), Corner(down, f, bary));
                }
        }

        var seen = scratch.List<(int X, int Y, Seen At)>();
        for (int x = 0; x < wide; x++)
            for (int y = 0; y < tall; y++)
                if (view[x * tall + y] is { } s && s.Upper + s.Lower >= Partly && BodySpot.Facing(body, s.Face.A, s.Face.B, s.Face.C, s.Bary).Z > 0) seen.Add((x, y, s));
        if (seen.Count == 0) return null;
        float most = Peak(seen.Select(s => s.At.Upper)), least = Peak(seen.Select(s => s.At.Lower));
        if (MathF.Min(most, least) < Mostly / 2) return null;
        seen.RemoveAll(s => s.At.Upper < most / 2 && s.At.Lower < least / 2 && Both(s.At) < Partly);
        double across = seen.Average(s => s.X);

        // At a corner both lips' bones hold the skin alike. Between them the lips are apart, and none is both's.
        if (Beside(s => s.X > across) is not { } left || Beside(s => s.X < across) is not { } right) return null;
        float centre = (left.X + right.X) / 2f, reach = (left.X - right.X) / 6f;
        var strip = seen.Where(s => MathF.Abs(s.X - centre) <= reach).ToArray();
        var top = strip.Where(s => s.At.Upper >= most / 2 && s.At.Upper > s.At.Lower).ToArray();
        var bottom = strip.Where(s => s.At.Lower >= least / 2 && s.At.Lower > s.At.Upper).ToArray();
        if (top.Length == 0 || bottom.Length == 0) return null;
        var between = top.GroupBy(s => s.X).Join(bottom.GroupBy(s => s.X), g => g.Key, g => g.Key, (a, b) => (a.Min(s => s.Y) + b.Max(s => s.Y)) / 2f).ToArray();
        if (between.Length == 0) return null;
        var (over, under) = (Among(top), Among(bottom));
        var (one, other) = (On(over), On(under));

        var carried = new SortedDictionary<int, float>();
        Carry(body, carried, over.At.Face, over.At.Bary, .5f);
        Carry(body, carried, under.At.Face, under.At.Bary, .5f);
        var facing = one.RestFacing + other.RestFacing;
        var place = new Vector3(low.X + centre * cell, low.Y + between.Average() * cell, (one.Rest.Z + other.Rest.Z) / 2);
        return new(one, other, On(left), On(right), BodySpot.In(body, BodyArea.Head, BodySide.Middle, Cover.Skin, place, facing.Length() > .1f ? Vector3.Normalize(facing) : Vector3.UnitZ, carried), Back());

        BodySpot? Back() {
            int tongue = body.BoneNamed("j_f_bero_01"), head = body.BoneNamed("j_kao");
            if (tongue < 0 || head < 0) return null;
            var root = body.Bones[tongue].Reference.Translation;
            var outward = place - root;
            return outward.Length() < .01f ? null : BodySpot.In(body, BodyArea.Head, BodySide.Middle, Cover.Mouth, root, Vector3.Normalize(outward), new() { [head] = 1 });
        }

        Vector2 Flat(int v) => new(body.Rest[v].X, body.Rest[v].Y);
        static float Cross(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;
        static float Both(Seen s) => MathF.Min(s.Upper, s.Lower);
        float Peak(IEnumerable<float> values) => Share(scratch, values.Select(v => (v, 1f)), .98f);
        BodySpot On((int, int, Seen At) s) => BodySpot.On(body, s.At.Face.Triangle, s.At.Bary);

        // The one nearest to the middle of them all.
        static (int X, int Y, Seen At) Among(IReadOnlyCollection<(int X, int Y, Seen At)> some) {
            double x = some.Average(s => s.X), y = some.Average(s => s.Y);
            return some.MinBy(s => (s.X - x) * (s.X - x) + (s.Y - y) * (s.Y - y));
        }

        (int X, int Y, Seen At)? Beside(Func<(int X, int Y, Seen At), bool> side) {
            var some = seen.Where(s => side(s) && Both(s.At) >= Partly).ToArray();
            if (some.Length == 0) return null;
            float peak = Peak(some.Select(s => Both(s.At)));
            return Among(Array.FindAll(some, s => Both(s.At) >= peak * .75f));
        }
    }
}
