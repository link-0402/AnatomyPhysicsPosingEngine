using System.Numerics;

namespace LinkIk;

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

    readonly record struct Source(Bone[] Bones, Func<int, Vector3> At, Func<int, IEnumerable<Influence>> Weights, IEnumerable<(Triangle Face, bool Skin)> Faces);

    /// <summary>Null for a body without this hand's bones.</summary>
    internal static HandShape? Measure(BodyData body, bool left) {
        var faces = Enumerable.Range(0, body.Pieces.Length).SelectMany(p => {
            bool skin = body.Pieces[p].Layer == Layer.Skin;
            return body.Faces(p).ToArray().Select(t => (t, skin));
        });
        return From(new Source(body.Bones.ToArray(), v => body.Positions[v], v => body.Weights(v).ToArray(), faces), left);
    }

    /// <summary>Rings and the like are left out, and long nails where the finger has skin.</summary>
    internal static HandShape? Measure(CharacterBody body, bool left) {
        var faces = body.Meshes.Where(m => m.Cover is Cover.Skin or Cover.Cloth or Cover.Fur).SelectMany(m =>
            Enumerable.Range(m.FirstCorner / 3, m.CornerCount / 3).Select(t =>
                (new Triangle(body.Corners[t * 3], body.Corners[t * 3 + 1], body.Corners[t * 3 + 2]), m.Cover == Cover.Skin)));
        return From(new Source(body.Bones, v => body.Rest[v], Weights, faces), left);

        IEnumerable<Influence> Weights(int v) => Enumerable.Range(v * CharacterBody.Slots, CharacterBody.Slots)
            .Where(k => body.SkinWeights[k] > 0).Select(k => new Influence(body.SkinBones[k], body.SkinWeights[k] / 255f));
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

        Vector3 Rest(Vector3 p) => wrist + Vector3.Transform(p, ArmRig.Turn(bones[hand].Reference));

        (Vector3 At, Quaternion Turn) Local(int bone) =>
            (Vector3.Transform(bones[bone].Reference.Translation - wrist, back), back * ArmRig.Turn(bones[bone].Reference));

        float Middle(int strip) => float.Lerp(index, little, strip / (Strips - 1f));

        // How deep the palm is there: its skin, or all there is where the skin doesn't cover the place, as with gloves.
        float Depth(int strip, float from, float to, float usual) {
            float half = MathF.Abs(little - index) / 3;
            var bare = Front(skin[PalmPart]);
            bool covered = bare.Concat(Front(skin[Ball])).Select(p => (p.X > (from + to) / 2, p.Y > 0)).Distinct().Count() == 4;
            float[] depths = [.. (covered ? bare : bare.Concat(Front(cloth[PalmPart]))).Select(p => p.Z)];
            return depths.Length < 12 ? usual * length : Share(depths, .96f);

            List<Vector3> Front(List<Vector3> points) => [.. points
                .Select(p => new Vector3(Vector3.Dot(p, way) / length, Vector3.Dot(p, across) - Middle(strip), Vector3.Dot(p, palmSide)))
                .Where(p => p.X > from && p.X < to && MathF.Abs(p.Y) < half && p.Z > 0)];
        }

        // One part of a finger. Its bone points along X and the finger's front is -Y. The second part goes to the tip.
        (Limb, bool) Finger(int p, Vector3 at, Quaternion turn, float bone) {
            bool tip = p % 2 == 1;
            var to = Quaternion.Inverse(turn);
            var (bare, clad) = (Near(skin), Near(cloth));
            if (bare.Own.Length + clad.Own.Length < 24) return Usual();
            // To the tip of the skin, or of the glove where the skin ends inside it. Nails go further than the skin does.
            float reach = bone;
            if (tip) {
                float own = Far(bare.Own), over = Far(clad.Own);
                reach = own > .6f * over && Slice(own * .8f, Step).Bare ? own : MathF.Max(own, over);
            }

            // Thin slices, as a finger curls at rest: its middle in Y and Z, and half its thickness from front to back.
            // Neither the web between two fingers nor the round of the tip says how thick a finger is.
            var slices = new List<(float At, Vector3 Is)>();
            for (float share = tip ? .1f : .35f; share < (tip ? .8f : .95f); share += .1f) {
                var (slice, _) = Slice(reach * share, MathF.Max(Step, reach * .03f));
                if (slice.Length >= 8) slices.Add((share, Across(slice)));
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

            static float Far(Vector3[] points) => points.Length == 0 ? 0 : Share([.. points.Select(q => q.X)], .995f);

            // The border between two bones' skin runs aslant through a joint: one part's own points are only one side of the finger there.
            (Vector3[] Own, Vector3[] Finger, Vector3[] Palm) Near(List<Vector3>[] layer) {
                Vector3[] own = [.. Of(p).Where(q => q.X > 0)];
                return (own, [.. own, .. Of(p ^ 1)], tip || p == Thumb ? [] : [.. Of(PalmPart)]);
                IEnumerable<Vector3> Of(int part) => layer[part].Select(q => Vector3.Transform(q - at, to));
            }

            // The skin where it goes all the way round the finger, and all there is where it doesn't.
            (Vector3[] Points, bool Bare) Slice(float x, float half) {
                Vector3[] own = Cut(bare), all = [.. own, .. Cut(clad)];
                if (all.Length == 0) return (all, false);
                var middle = Across(all);
                bool round = own.Select(q => (q.Y > middle.X, q.Z > middle.Y)).Distinct().Count() == 4;
                return (round ? own : all, round);

                Vector3[] Cut((Vector3[] Own, Vector3[] Finger, Vector3[] Palm) from) {
                    Vector3[] cut = [.. from.Finger.Where(q => MathF.Abs(q.X - x) < half)];
                    if (cut.Length == 0 || from.Palm.Length == 0) return cut;
                    // Behind the knuckle the back of a finger can go with the hand.
                    float low = cut.Min(q => q.Z), high = cut.Max(q => q.Z);
                    return [.. cut, .. from.Palm.Where(q => MathF.Abs(q.X - x) < half && q.Z >= low && q.Z <= high)];
                }
            }

            // Middle in Y and Z, and half the thickness.
            static Vector3 Across(Vector3[] slice) {
                float[] y = [.. slice.Select(q => q.Y)], z = [.. slice.Select(q => q.Z)];
                float low = Share(y, .02f), high = Share(y, .98f);
                return new((low + high) / 2, (Share(z, .02f) + Share(z, .98f)) / 2, (high - low) / 2);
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
    static (List<Vector3>[] Skin, List<Vector3>[] Cloth) Samples(Source source, int[] part, Func<Vector3, Vector3> toHand, float torn) {
        var skin = new List<Vector3>[Ball + 1];
        var cloth = new List<Vector3>[Ball + 1];
        for (int i = 0; i <= Ball; i++) (skin[i], cloth[i]) = ([], []);
        var known = new Dictionary<int, (Vector3 At, float[]? Hold)>();
        foreach (var (face, own) in source.Faces) {
            var (a, holdA) = Corner(face.A);
            var (b, holdB) = Corner(face.B);
            var (c, holdC) = Corner(face.C);
            if (holdA == null || holdB == null || holdC == null) continue;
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

        (Vector3 At, float[]? Hold) Corner(int v) {
            if (known.TryGetValue(v, out var corner)) return corner;
            float[]? hold = null;
            foreach (var w in source.Weights(v)) {
                if (part[w.Bone] < 0) continue;
                hold ??= new float[PalmPart + 1];
                hold[part[w.Bone]] += w.Weight;
            }
            return known[v] = (toHand(source.At(v)), hold);
        }
    }

    static float Share(float[] values, float share) {
        Array.Sort(values);
        return values[(int)((values.Length - 1) * share)];
    }
}
