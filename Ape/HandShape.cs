using System.Numerics;

namespace Ape;

/// <summary>
/// One hand as its skin has it: the palm's depth, and each finger as two limbs. Measured on the triangles, so a finger
/// of a dozen vertices measures as well as one of a thousand. In the hand bone's frame at rest, metres.
/// </summary>
public sealed class HandShape {
    public const int Fingers = 5, Strips = 3;
    static readonly string[] FingerNames = ["j_hito_a", "j_naka_a", "j_kusu_a", "j_ko_a", "j_oya_a"];
    /// <summary>A hand's parts: two a finger, then the palm.</summary>
    const int PalmPart = Fingers * 2, Ball = PalmPart + 1, Thumb = (Fingers - 1) * 2;
    /// <summary>Metres between two samples on a triangle.</summary>
    const float Step = .0015f;

    /// <summary>Each finger, index first and thumb last, up to its second joint and from there to its tip.</summary>
    internal readonly Limb[] Limbs = new Limb[Fingers * 2];
    /// <summary>Per limb, whether it had a mesh to measure. One without gets an average build.</summary>
    internal readonly bool[] Measured = new bool[Fingers * 2];
    readonly int[] carrier = new int[Fingers * 2];
    readonly Sweep[] rest = new Sweep[Fingers * 2];
    readonly (Vector3 Heel, Vector3 Knuckles)[] palmRest = new (Vector3, Vector3)[Strips];
    /// <summary>
    /// How far the palm's skin lies in front of the hand's bones, at its heel and at the knuckles: a palm is deeper at
    /// the heel. Three strips along it: behind the index finger, the middle, and behind the little finger.
    /// </summary>
    internal readonly (float Heel, float Knuckles)[] Palm = new (float, float)[Strips];

    /// <summary>Two a finger, index first and thumb last: up to its second joint, then to the tip. In the body's rest pose.</summary>
    public ReadOnlySpan<Sweep> AtRest => rest;
    /// <summary>Per limb the bone it goes with.</summary>
    public ReadOnlySpan<int> Bones => carrier;
    /// <summary>The palm's skin at rest along each strip, from the heel to the knuckles. It goes with the hand's bone.</summary>
    public ReadOnlySpan<(Vector3 Heel, Vector3 Knuckles)> PalmAtRest => palmRest;
    public int HandBone { get; }

    delegate ReadOnlySpan<Influence> Holds(int vertex);
    readonly record struct Source(Bone[] Bones, int Vertices, Func<int, Vector3> At, Holds Weights, IEnumerable<(Triangle Face, bool Skin)> Faces);

    /// <summary>Null for a body without this hand's bones.</summary>
    internal static HandShape? Measure(BodyData body, bool left, bool skinOnly = false, bool[]? ownSkin = null) {
        return From(new Source(body.Bones.ToArray(), body.Positions.Length, v => body.Positions[v], body.Weights, Faces()), left);

        IEnumerable<(Triangle, bool)> Faces() {
            for (int p = 0; p < body.Pieces.Length; p++) {
                var piece = body.Pieces[p];
                if (skinOnly && (piece.Layer != Layer.Skin || piece.Mode == PieceMode.Ignore)) continue;
                for (int t = 0; t < body.Faces(p).Length; t++) {
                    var face = body.Faces(p)[t];
                    if (ownSkin == null || ownSkin[face.A] && ownSkin[face.B] && ownSkin[face.C])
                        yield return (face, ownSkin != null || piece.Layer == Layer.Skin);
                }
            }
        }
    }

    /// <summary>Rings and the like are left out, and long nails where the finger has skin.</summary>
    internal static HandShape? Measure(CharacterBody body, bool left, bool skinOnly = false) {
        var faces = body.Meshes.Where(m => m.Cover == Cover.Skin || !skinOnly && m.Cover is Cover.Cloth or Cover.Fur).SelectMany(m =>
            Enumerable.Range(m.FirstCorner / 3, m.CornerCount / 3).Select(t =>
                (new Triangle(body.Corners[t * 3], body.Corners[t * 3 + 1], body.Corners[t * 3 + 2]), m.Cover == Cover.Skin)));
        var one = new Influence[CharacterBody.Slots];
        return From(new Source(body.Bones, body.Rest.Length, v => body.Rest[v], Weights, faces), left);

        ReadOnlySpan<Influence> Weights(int v) {
            int count = 0;
            for (int k = v * CharacterBody.Slots; k < (v + 1) * CharacterBody.Slots; k++)
                if (body.SkinWeights[k] > 0) one[count++] = new(body.SkinBones[k], body.SkinWeights[k] / 255f);
            return one.AsSpan(0, count);
        }
    }

    static HandShape? From(Source source, bool left) {
        var bones = source.Bones;
        string side = left ? "_l" : "_r";
        int hand = Array.FindIndex(bones, b => b.Name == "j_te" + side);
        var first = Array.ConvertAll(FingerNames, n => Array.FindIndex(bones, b => b.Name == n + side));
        if (hand < 0 || first.Any(f => f < 0)) return null;
        // By name first: a mod's skeleton can have more bones there. Two joints in one place are one.
        bool Apart(Bone b, int f) => Vector3.Distance(b.Reference.Translation, bones[f].Reference.Translation) > .001f;
        var second = first.Select((f, i) => Array.FindIndex(bones, b => b.Name == FingerNames[i][..^1] + "b" + side && Apart(b, f)) is var named and >= 0
            ? named : Array.FindIndex(bones, b => b.Parent == f && Apart(b, f))).ToArray();

        // Per bone the part it moves, -1 off the hand.
        var part = new int[bones.Length];
        for (int b = 0; b < part.Length; b++) {
            part[b] = -1;
            for (int a = b; a >= 0 && part[b] < 0; a = bones[a].Parent)
                part[b] = a == hand ? PalmPart : Array.IndexOf(second, a) is var s and >= 0 ? s * 2 + 1 : Array.IndexOf(first, a) is var f and >= 0 ? f * 2 : -1;
        }
        return new(source, part, hand, first, second);
    }

    HandShape(Source source, int[] part, int hand, int[] first, int[] second) {
        HandBone = hand;
        var bones = source.Bones;
        var back = Quaternion.Inverse(ArmRig.Turn(bones[hand].Reference));
        var wrist = bones[hand].Reference.Translation;

        // The same frame the arm goes by: from the wrist to the four knuckles, and the side the fingers curl to.
        Vector3 knuckles = default, palmSide = default;
        for (int f = 0; f < 4; f++) {
            var (at, turn) = Local(first[f]);
            knuckles += at / 4;
            palmSide -= Vector3.Transform(Vector3.UnitY, turn) / 4;
        }
        float length = knuckles.Length();
        var (skin, cloth) = Samples(source, part, p => Vector3.Transform(p - wrist, back), length * 2);
        var way = knuckles / length;
        palmSide = Vector3.Normalize(palmSide - way * Vector3.Dot(palmSide, way));
        var across = Vector3.Cross(way, palmSide);

        float index = Vector3.Dot(Local(first[0]).At, across), little = Vector3.Dot(Local(first[3]).At, across);
        for (int s = 0; s < Strips; s++) {
            float front = Depth(s, .75f, .95f, .2f);
            // The deepest heel of the game's bare hands is 1.75 times the knuckles. More is a sleeve's cuff, and cloth gives.
            Palm[s] = (Math.Clamp(Depth(s, .3f, .5f, .3f), front, front * 1.8f), front);
        }
        // Behind the index finger there is only the ball of the thumb, which is not counted.
        Palm[0].Heel = MathF.Max(Palm[1].Heel, Palm[0].Knuckles);
        for (int s = 0; s < Strips; s++)
            palmRest[s] = (Rest(way * length * .4f + across * Middle(s) + palmSide * Palm[s].Heel), Rest(way * length * .85f + across * Middle(s) + palmSide * Palm[s].Knuckles));

        for (int f = 0; f < Fingers; f++) {
            var (at, turn) = Local(first[f]);
            float bone = second[f] < 0 ? length * .5f : Vector3.Distance(Local(second[f]).At, at);
            var (middle, bent) = second[f] < 0 ? (at + Vector3.Transform(Vector3.UnitX, turn) * bone, turn) : Local(second[f]);
            (Limbs[f * 2], Measured[f * 2]) = Finger(f * 2, at, turn, bone);
            (Limbs[f * 2 + 1], Measured[f * 2 + 1]) = Finger(f * 2 + 1, middle, bent, bone);
            (carrier[f * 2], carrier[f * 2 + 1]) = (first[f], second[f] < 0 ? first[f] : second[f]);
        }
        for (int i = 0; i < rest.Length; i++) rest[i] = new(Rest(Limbs[i].A), Rest(Limbs[i].B), Limbs[i].RadiusA, Limbs[i].RadiusB);
        foreach (var points in skin.Concat(cloth)) points.Dispose();

        Vector3 Rest(Vector3 p) => wrist + Vector3.Transform(p, ArmRig.Turn(bones[hand].Reference));

        (Vector3 At, Quaternion Turn) Local(int bone) =>
            (Vector3.Transform(bones[bone].Reference.Translation - wrist, back), back * ArmRig.Turn(bones[bone].Reference));

        float Middle(int strip) => float.Lerp(index, little, strip / (Strips - 1f));

        // How deep the palm is there: its skin, or all there is where the skin doesn't cover the place, as with gloves.
        float Depth(int strip, float from, float to, float usual) {
            float half = MathF.Abs(little - index) / 3;
            using PooledList<float> depths = new(), aside = new();
            // Which quarters of the place have skin.
            int quarters = Front(skin[PalmPart], depths) | Front(skin[Ball], aside);
            if (quarters != 15) Front(cloth[PalmPart], depths);
            return depths.Count < 12 ? usual * length : Share(depths.Span, .96f);

            int Front(PooledList<Vector3> points, PooledList<float> into) {
                int seen = 0;
                foreach (var at in points.Span) {
                    var p = new Vector3(Vector3.Dot(at, way) / length, Vector3.Dot(at, across) - Middle(strip), Vector3.Dot(at, palmSide));
                    if (!(p.X > from && p.X < to && MathF.Abs(p.Y) < half && p.Z > 0)) continue;
                    into.Add(p.Z);
                    seen |= 1 << (p.X > (from + to) / 2 ? 2 : 0) + (p.Y > 0 ? 1 : 0);
                }
                return seen;
            }
        }

        // One part of a finger. Its bone points along X and the finger's front is -Y. The second part goes to the tip.
        (Limb, bool) Finger(int p, Vector3 at, Quaternion turn, float bone) {
            bool tip = p % 2 == 1;
            var to = Quaternion.Inverse(turn);
            // Its own points in front of the joint, with those of the finger's other part, and the palm's behind the knuckle.
            // The border between two bones' skin runs aslant through a joint: one part's own points are only one side of the finger there.
            using PooledList<Vector3> bare = new(), bareFinger = new(), barePalm = new(), clad = new(), cladFinger = new(), cladPalm = new();
            Near(skin, bare, bareFinger, barePalm);
            Near(cloth, clad, cladFinger, cladPalm);
            if (bare.Count + clad.Count < 24) return Usual();
            using PooledList<Vector3> all = new(), sound = new();
            using PooledList<float> ys = new(), zs = new();
            // To the tip of the skin, or of the glove where the skin ends inside it. Nails go further than the skin does.
            float reach = bone;
            if (tip) {
                float own = Far(bare), over = Far(clad);
                reach = own > .6f * over && Slice(own * .8f, Step).Bare ? own : MathF.Max(own, over);
            }

            // Thin slices, as a finger curls at rest: its middle in Y and Z, and half its thickness from front to back.
            // Neither the web between two fingers nor the round of the tip says how thick a finger is.
            var slices = new List<(float At, Vector3 Is)>();
            for (float share = tip ? .1f : .35f; share < (tip ? .8f : .95f); share += .1f) {
                var (slice, _) = Slice(reach * share, MathF.Max(Step, reach * .03f));
                if (slice.Count >= 8) slices.Add((share, Across(slice)));
            }
            if (slices.Count < 3) return Usual();
            // Cut square to the bone, a finger that runs aslant there looks thicker than it is.
            var straight = slices.Select((s, i) => {
                var (one, other) = (slices[Math.Max(i - 1, 0)], slices[Math.Min(i + 1, slices.Count - 1)]);
                float aslant = (other.Is.X - one.Is.X) / ((other.At - one.At) * reach);
                return (s.At, Is: s.Is with { Z = s.Is.Z / MathF.Sqrt(1 + aslant * aslant) });
            }).ToArray();
            // The line through them, carried on to both ends.
            float centre = straight.Average(s => s.At), spread = straight.Sum(s => (s.At - centre) * (s.At - centre));
            Vector3 mean = default, rise = default;
            foreach (var s in straight) mean += s.Is / straight.Length;
            foreach (var s in straight) rise += (s.Is - mean) * (s.At - centre) / spread;
            var (start, end) = (mean - rise * centre, mean + rise * (1 - centre));
            float radiusA = Math.Clamp(start.Z, mean.Z * .6f, mean.Z * 1.5f), radiusB = Math.Clamp(end.Z, mean.Z * .6f, mean.Z * 1.5f);
            return (new(In(new(0, start.X, start.Y)), In(new(tip ? reach - radiusB : reach, end.X, end.Y)), radiusA, radiusB), true);

            Vector3 In(Vector3 q) => at + Vector3.Transform(q, turn);

            float Far(PooledList<Vector3> points) {
                if (points.Count == 0) return 0;
                ys.Clear();
                foreach (var q in points.Span) ys.Add(q.X);
                return Share(ys.Span, .995f);
            }

            void Near(PooledList<Vector3>[] layer, PooledList<Vector3> own, PooledList<Vector3> finger, PooledList<Vector3> palm) {
                foreach (var q in layer[p].Span) if (Vector3.Transform(q - at, to) is { X: > 0 } its) own.Add(its);
                finger.AddRange(own.Span);
                foreach (var q in layer[p ^ 1].Span) finger.Add(Vector3.Transform(q - at, to));
                if (!tip && p != Thumb) foreach (var q in layer[PalmPart].Span) palm.Add(Vector3.Transform(q - at, to));
            }

            // The skin where it goes all the way round the finger, and all there is where it doesn't. Good until the next.
            (PooledList<Vector3> Points, bool Bare) Slice(float x, float half) {
                all.Clear();
                sound.Clear();
                Cut(bareFinger, barePalm);
                sound.AddRange(all.Span);
                Cut(cladFinger, cladPalm);
                if (all.Count == 0) return (all, false);
                var middle = Across(all);
                int sides = 0;
                foreach (var q in sound.Span) sides |= 1 << (q.Y > middle.X ? 2 : 0) + (q.Z > middle.Y ? 1 : 0);
                return (sides == 15 ? sound : all, sides == 15);

                void Cut(PooledList<Vector3> finger, PooledList<Vector3> palm) {
                    float low = float.PositiveInfinity, high = float.NegativeInfinity;
                    foreach (var q in finger.Span) {
                        if (!(MathF.Abs(q.X - x) < half)) continue;
                        all.Add(q);
                        (low, high) = (MathF.Min(low, q.Z), MathF.Max(high, q.Z));
                    }
                    // Behind the knuckle the back of a finger can go with the hand.
                    foreach (var q in palm.Span) if (MathF.Abs(q.X - x) < half && q.Z >= low && q.Z <= high) all.Add(q);
                }
            }

            // Middle in Y and Z, and half the thickness.
            Vector3 Across(PooledList<Vector3> slice) {
                ys.Clear();
                zs.Clear();
                foreach (var q in slice.Span) {
                    ys.Add(q.Y);
                    zs.Add(q.Z);
                }
                float low = Share(ys.Span, .02f), high = Share(ys.Span, .98f);
                return new((low + high) / 2, (Share(zs.Span, .02f) + Share(zs.Span, .98f)) / 2, (high - low) / 2);
            }

            // Shares of the first bone's length, as the game's own hands have them. The thumb's is long.
            (Limb, bool) Usual() {
                var (full, a, b) = p switch {
                    Thumb => (1f, .27f, .11f),
                    Thumb + 1 => (.47f, .13f, .1f),
                    _ => tip ? (1.06f, .16f, .15f) : (1f, .22f, .18f),
                };
                return (new(at, In(new(bone * (tip ? full - b : full), 0, 0)), bone * a, bone * b), false);
            }
        }
    }

    // The skin of each part and the cloth of each, as points spread evenly over the triangles.
    // A triangle longer than that is torn: a broken file's vertices lie at the model's origin.
    static (PooledList<Vector3>[] Skin, PooledList<Vector3>[] Cloth) Samples(Source source, int[] part, Func<Vector3, Vector3> toHand, float torn) {
        var skin = new PooledList<Vector3>[Ball + 1];
        var cloth = new PooledList<Vector3>[Ball + 1];
        for (int i = 0; i <= Ball; i++) (skin[i], cloth[i]) = (new(), new());
        // Per vertex, 0 for one not looked at, -1 for one off the hand, else where its share of each part begins, and one more.
        const int row = PalmPart + 1;
        using var known = new Rented<int>(source.Vertices);
        using var holds = new PooledList<float>();
        foreach (var (face, own) in source.Faces) {
            int rowA = Corner(face.A), rowB = Corner(face.B), rowC = Corner(face.C);
            if (rowA < 0 || rowB < 0 || rowC < 0) continue;
            var (a, b, c) = (toHand(source.At(face.A)), toHand(source.At(face.B)), toHand(source.At(face.C)));
            ReadOnlySpan<float> holdA = holds.Span.Slice(rowA - 1, row), holdB = holds.Span.Slice(rowB - 1, row), holdC = holds.Span.Slice(rowC - 1, row);
            float longest = MathF.Max(Vector3.Distance(a, b), MathF.Max(Vector3.Distance(b, c), Vector3.Distance(c, a)));
            if (!(longest < torn)) continue;
            int steps = Math.Clamp((int)MathF.Ceiling(longest / Step), 1, 60);
            for (int i = 0; i <= steps; i++)
                for (int j = 0; j <= steps - i; j++) {
                    float v = i / (float)steps, w = j / (float)steps, u = 1 - v - w;
                    int best = 0;
                    float most = 0, all = 0;
                    for (int p = 0; p <= PalmPart; p++) {
                        float held = holdA[p] * u + holdB[p] * v + holdC[p] * w;
                        all += held;
                        if (held > most) (best, most) = (p, held);
                    }
                    // What follows the arm more than the hand is a sleeve, or a stray weight.
                    if (all < .5f) continue;
                    // The ball of the thumb is soft and gives way: no palm.
                    if (best == PalmPart && holdA[Thumb] * u + holdB[Thumb] * v + holdC[Thumb] * w > .02f) best = Ball;
                    (own ? skin : cloth)[best].Add(a * u + b * v + c * w);
                }
        }
        return (skin, cloth);

        int Corner(int v) {
            if (known[v] != 0) return known[v];
            int from = -1;
            foreach (var w in source.Weights(v)) {
                if (part[w.Bone] < 0) continue;
                if (from < 0) {
                    from = holds.Count;
                    for (int p = 0; p < row; p++) holds.Add(0);
                }
                holds.Span[from + part[w.Bone]] += w.Weight;
            }
            return known[v] = from < 0 ? -1 : from + 1;
        }
    }

    static float Share(Span<float> values, float share) {
        values.Sort();
        return values[(int)((values.Length - 1) * share)];
    }
}
