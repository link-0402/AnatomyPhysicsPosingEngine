using System.Numerics;
using System.Runtime.CompilerServices;

namespace LinkIk;

/// <summary>
/// What <see cref="PointSurface"/> builds once per body, in the rest pose: samples of the skin with
/// their outward normals, and guard balls that lie inside the body. Both follow the skin's weights.
/// Which side of a sample is outside comes from the winding number (<see cref="RigidSurface"/>).
/// </summary>
sealed class PointLayout {
    /// <summary>How far off a sample its two sides are tested.</summary>
    const float Aside = .002f;
    /// <summary>What a guard ball leaves between itself and the skin at rest.</summary>
    const float Margin = .003f;
    /// <summary>Guard balls hold what lies this many spacings under the skin, or deeper.</summary>
    const float Deep = 1.5f;
    /// <summary>Skin this many spacings over a sample is another layer.</summary>
    const float Layer = .2f;

    static readonly ConditionalWeakTable<BodyData, List<PointLayout>> Built = [];

    /// <summary>One region of one piece, with its ranges in <see cref="Samples"/> and <see cref="Guards"/>.</summary>
    public readonly record struct Patch(int Piece, int Region, bool Solid, bool Reliable,
        int Sample, int SampleEnd, int Guard, int GuardEnd);

    /// <summary>Points that follow the skin. Item i sums over influences First[i] to First[i + 1].</summary>
    public sealed class Rigged(int[] first, int[] bone, Vector4[] at, Vector4[] way) {
        public readonly int[] First = first, Bone = bone;
        /// <summary>Weight times rest position, and the weight. Exact for a point inside a face too.</summary>
        public readonly Vector4[] At = at;
        /// <summary>Weight times rest normal.</summary>
        public readonly Vector4[] Way = way;
        public int Count => First.Length - 1;
    }

    public readonly float Spacing;
    public readonly Patch[] Patches;
    public readonly Rigged Samples, Guards;
    /// <summary>Per guard ball, its centre and radius at rest.</summary>
    public readonly Vector4[] Ball;
    /// <summary>Per sample, how far the body reaches behind it at rest, model metres; nothing for a sheet,
    /// negative for an inner one.</summary>
    public readonly float[] Depth;
    /// <summary>The bones that move samples.</summary>
    public readonly int[] Bones;
    /// <summary>Samples with the body on both sides at rest. They are skin, but tell no side.</summary>
    public readonly int Inner;

    /// <summary>The layout of a body at a spacing, built on first use. Any thread.</summary>
    public static PointLayout For(BodyData body, float spacing) {
        var list = Built.GetOrCreateValue(body);
        lock (list) {
            var found = list.Find(l => l.Spacing == spacing);
            if (found == null) list.Add(found = new(body, spacing));
            return found;
        }
    }

    /// <summary>A spot of skin that may become a sample. Rim: on a border or a sharp crease. Inner: with
    /// the body on both sides at rest.</summary>
    readonly record struct Candidate(Triangle Face, Vector3 Share, Vector3 At, Vector3 Way, bool Rim, bool Inner = false);

    PointLayout(BodyData body, float spacing) {
        Spacing = spacing;
        var bones = body.Bones.ToArray();
        var rest = new RigidSurface(new BodySnapshot(
            new BodyPose(0, body, Array.ConvertAll(bones, b => b.Reference), Vector3.One, Matrix4x4.Identity)));
        var pieces = body.Pieces.ToArray();
        var boxes = new (Vector3 Low, Vector3 High)[pieces.Length];
        for (int p = 0; p < pieces.Length; p++) boxes[p] = Box(body, p);
        bool Solid(int p) => pieces[p].Mode is PieceMode.Closed or PieceMode.BodySurface && body.Reliable(p);

        List<Patch> patches = [];
        Builder samples = new(body), guards = new(body);
        List<float> depths = [];
        List<Vector4> balls = [];
        for (int p = 0; p < pieces.Length; p++) {
            if (pieces[p].Mode == PieceMode.Ignore) continue;
            var regions = body.Split(p).Regions;
            bool solid = pieces[p].Mode != PieceMode.Barrier, signed = Solid(p);
            var normals = Normals(body, p);
            // Other solids of the same layer that may hide a part of this one's skin.
            int[] near = [.. Enumerable.Range(0, pieces.Length).Where(o => o != p && signed && Solid(o) &&
                pieces[o].Layer == pieces[p].Layer && Meet(boxes[o], boxes[p]))];
            var kept = new List<Candidate>[regions.Length];
            for (int r = 0; r < regions.Length; r++) {
                var all = Candidates(body, regions[r].Faces, normals, spacing);
                kept[r] = Thin(signed ? Outward(all, rest, p, near, boxes) : all, spacing);
                Inner += kept[r].Count(c => c.Inner);
            }
            var held = (signed ? Balls(rest, p, boxes[p], kept, spacing) : []).ToLookup(b => b.Region);
            for (int r = 0; r < regions.Length; r++) {
                int sample = samples.Count, guard = guards.Count;
                foreach (var c in kept[r]) samples.Add(c.Face, c.Share, c.Way);
                depths.AddRange(Behind(signed ? rest : null, p, kept[r], spacing));
                foreach (var (at, radius, _) in held[r]) {
                    guards.Add(at, kept[r], radius + Margin + 1.5f * spacing);
                    balls.Add(new(at, radius));
                }
                patches.Add(new(p, regions[r].Id, solid, body.Reliable(p) && regions.Length <= 64, sample, samples.Count, guard, guards.Count));
            }
        }
        Patches = [.. patches];
        Samples = samples.Done();
        Bones = [.. Samples.Bone.Distinct()];
        Guards = guards.Done();
        Ball = [.. balls];
        Depth = [.. depths];
    }

    static (Vector3, Vector3) Box(BodyData body, int piece) {
        Vector3 low = new(float.PositiveInfinity), high = new(float.NegativeInfinity);
        foreach (var t in body.Faces(piece))
            foreach (int v in (ReadOnlySpan<int>)[t.A, t.B, t.C])
                (low, high) = (Vector3.Min(low, body.Positions[v]), Vector3.Max(high, body.Positions[v]));
        return (low, high);
    }

    static bool Meet((Vector3 Low, Vector3 High) a, (Vector3 Low, Vector3 High) b) =>
        Vector3.Max(a.Low, b.Low) is var low && Vector3.Min(a.High, b.High) is var high &&
        low.X <= high.X && low.Y <= high.Y && low.Z <= high.Z;

    static bool Holds((Vector3 Low, Vector3 High) box, Vector3 p) => Vector3.Clamp(p, box.Low, box.High) == p;

    // Area-weighted, summed over vertices at one rest position, so a rendering seam has one normal.
    static Dictionary<Vector3, Vector3> Normals(BodyData body, int piece) {
        Dictionary<Vector3, Vector3> sums = [];
        foreach (var t in body.Faces(piece)) {
            var (a, b, c) = (body.Positions[t.A], body.Positions[t.B], body.Positions[t.C]);
            var n = Vector3.Cross(b - a, c - a);
            foreach (var at in (ReadOnlySpan<Vector3>)[a, b, c]) sums[at] = sums.GetValueOrDefault(at) + n;
        }
        return sums;
    }

    // The edges of these faces that end the skin or fold it by more than 45 degrees, by rest position.
    static HashSet<(Vector3, Vector3)> Rims(BodyData body, Triangle[] faces) {
        Dictionary<(Vector3, Vector3), (Vector3 Way, int Count, bool Sharp)> edges = [];
        foreach (var t in faces) {
            var (a, b, c) = (body.Positions[t.A], body.Positions[t.B], body.Positions[t.C]);
            var n = Vector3.Cross(b - a, c - a);
            if (!(n.LengthSquared() > 0)) continue;
            n = Vector3.Normalize(n);
            foreach (var key in (ReadOnlySpan<(Vector3, Vector3)>)[Edge(a, b), Edge(b, c), Edge(c, a)])
                edges[key] = edges.TryGetValue(key, out var e) ? (n, e.Count + 1, e.Sharp || Vector3.Dot(e.Way, n) < .7f) : (n, 1, false);
        }
        return [.. edges.Where(e => e.Value.Count != 2 || e.Value.Sharp).Select(e => e.Key)];
    }

    static (Vector3, Vector3) Edge(Vector3 a, Vector3 b) => (a.X, a.Y, a.Z).CompareTo((b.X, b.Y, b.Z)) < 0 ? (a, b) : (b, a);

    // Every vertex of the faces, then a grid inside each face with an edge longer than the spacing.
    static List<Candidate> Candidates(BodyData body, Triangle[] faces, Dictionary<Vector3, Vector3> normals, float spacing) {
        var rims = Rims(body, faces);
        HashSet<Vector3> ends = [.. rims.SelectMany(e => new[] { e.Item1, e.Item2 })];
        List<Candidate> corners = [], inside = [];
        HashSet<int> seen = [];
        foreach (var t in faces) {
            Vector3 a = body.Positions[t.A], b = body.Positions[t.B], c = body.Positions[t.C];
            var flat = Vector3.Cross(b - a, c - a);
            if (!(flat.LengthSquared() > 0)) continue;
            flat = Vector3.Normalize(flat);
            Vector3 Way(Vector3 at) => normals[at] is var n && n.LengthSquared() > 1e-16f ? Vector3.Normalize(n) : flat;
            Vector3 na = Way(a), nb = Way(b), nc = Way(c);
            if (seen.Add(t.A)) corners.Add(new(t, new(1, 0, 0), a, na, ends.Contains(a)));
            if (seen.Add(t.B)) corners.Add(new(t, new(0, 1, 0), b, nb, ends.Contains(b)));
            if (seen.Add(t.C)) corners.Add(new(t, new(0, 0, 1), c, nc, ends.Contains(c)));
            float edge = MathF.Sqrt(MathF.Max(Vector3.DistanceSquared(a, b),
                MathF.Max(Vector3.DistanceSquared(b, c), Vector3.DistanceSquared(c, a))));
            bool ab = rims.Contains(Edge(a, b)), bc = rims.Contains(Edge(b, c)), ca = rims.Contains(Edge(c, a));
            int n = (int)Math.Min(MathF.Ceiling(edge / spacing), 256);
            for (int i = 0; n > 1 && i <= n; i++)
                for (int j = 0; j <= n - i; j++) {
                    if (i == n || j == n || i + j == 0) continue;
                    var share = new Vector3(i, j, n - i - j) / n;
                    var way = na * share.X + nb * share.Y + nc * share.Z;
                    inside.Add(new(t, share, a * share.X + b * share.Y + c * share.Z,
                        way.LengthSquared() > 1e-8f ? Vector3.Normalize(way) : flat, i == 0 && bc || j == 0 && ca || i + j == n && ab));
                }
        }
        corners.AddRange(inside);
        return corners;
    }

    // Turn every normal to the side with less winding, and mark the candidates with the body on both. Those
    // stay: another pose, or a mask that takes the solid over them away, can lay them bare.
    static List<Candidate> Outward(List<Candidate> all, RigidSurface rest, int piece, int[] near,
        (Vector3 Low, Vector3 High)[] boxes) {
        var turned = new Candidate[all.Count];
        // Where both sides are empty (a shell thinner than the test) the faces' order decides.
        int along = 0, against = 0;
        var unsure = new bool[all.Count];
        Parallel.For(0, all.Count, i => {
            var c = turned[i] = all[i];
            float above = Wound(piece, c.At + c.Way * Aside), below = Wound(piece, c.At - c.Way * Aside);
            if (above >= .75f && below >= .75f || near.Any(o => Holds(boxes[o], c.At) &&
                    Wound(o, c.At + c.Way * Aside) >= .75f && Wound(o, c.At - c.Way * Aside) >= .75f)) {
                turned[i] = c with { Inner = true };
                return;
            }
            if (above > below + .25f) {
                Interlocked.Increment(ref against);
                c = c with { Way = -c.Way };
            } else if (below > above + .25f) Interlocked.Increment(ref along);
            else unsure[i] = true;
            turned[i] = c;
        });
        for (int i = 0; i < turned.Length; i++)
            if (unsure[i] && against > along) turned[i] = turned[i] with { Way = -turned[i].Way };
        return [.. turned];

        float Wound(int p, Vector3 at) => MathF.Abs(rest.WindingAt(0, p, at, default, true, out _));
    }

    // Walk in from each sample until the winding number says the body has ended, half a spacing at a
    // time for ten. An open patch of skin has no body behind it, however long its normal line is.
    static float[] Behind(RigidSurface? rest, int piece, List<Candidate> kept, float spacing) {
        const int most = 20;
        var depth = new float[kept.Count];
        if (rest == null) return depth;
        Parallel.For(0, kept.Count, i => {
            if (kept[i].Inner) {
                depth[i] = -1;
                return;
            }
            float step = spacing * .5f;
            int n = 0;
            while (n < most && MathF.Abs(rest.WindingAt(0, piece, kept[i].At - kept[i].Way * (Aside + n * step), default, true, out _)) >= .5f) n++;
            depth[i] = n == most ? float.PositiveInfinity : n * step;
        });
        return depth;
    }

    // Greedy: a candidate is dropped only next to a kept one of the same layer that faces its way. Rims go first and
    // count only each other, twice as close: beside a rim the nearest skin is the rim itself, and a
    // sample further in would tell too large a distance.
    static List<Candidate> Thin(List<Candidate> all, float spacing) {
        List<Candidate> kept = [];
        Dictionary<(int, int, int), List<Candidate>> cells = [];
        foreach (bool rim in (ReadOnlySpan<bool>)[true, false]) {
            float room = rim ? spacing * .5f : spacing;
            foreach (var c in all) {
                if (c.Rim != rim) continue;
                var (x, y, z) = Cell(c.At, spacing);
                bool near = false;
                for (int i = 0; i < 27 && !near; i++)
                    if (cells.TryGetValue((x + i % 3 - 1, y + i / 3 % 3 - 1, z + i / 9 - 1), out var list))
                        foreach (var k in list)
                            near |= k.Inner == c.Inner && Vector3.DistanceSquared(k.At, c.At) <= room * room &&
                                Vector3.Dot(k.Way, c.Way) > .5f && MathF.Abs(Vector3.Dot(k.Way, c.At - k.At)) <= Layer * spacing;
                if (near) continue;
                kept.Add(c);
                (cells.TryGetValue((x, y, z), out var own) ? own : cells[(x, y, z)] = []).Add(c);
            }
        }
        return kept;
    }

    static (int, int, int) Cell(Vector3 p, float size) =>
        ((int)MathF.Floor(p.X / size), (int)MathF.Floor(p.Y / size), (int)MathF.Floor(p.Z / size));

    // Balls inside one piece's skin that together hold every point deeper than Deep: every grid
    // point below that depth, with half a grid cell's diagonal to spare. Shallow points first, each held by the
    // largest ball that can, so few balls are needed. A spot belongs to the region of its nearest
    // skin, and a ball reaches at most Deep past its own region: an excluded arm leaves no ball
    // where it was.
    static List<(Vector3 At, float Radius, int Region)> Balls(RigidSurface rest, int piece, (Vector3 Low, Vector3 High) box,
        List<Candidate>[] skin, float spacing) {
        var (low, size) = (box.Low, box.High - box.Low);
        float deep = Deep * spacing;
        if (!(MathF.Min(size.X, MathF.Min(size.Y, size.Z)) > 2 * deep) || skin.All(s => s.Count == 0)) return [];
        // At most 512 steps along an axis, for a body in odd units.
        float step = MathF.Max(spacing * .75f, MathF.Max(size.X, MathF.Max(size.Y, size.Z)) / 512);
        int nx = (int)(size.X / step) + 1, ny = (int)(size.Y / step) + 1, nz = (int)(size.Z / step) + 1;
        var rows = new List<(Vector3 At, float Radius, int Region)>[ny];
        Parallel.For(0, ny, y => {
            var row = rows[y] = [];
            for (int z = 0; z < nz; z++)
                for (int x = 0; x < nx; x++) {
                    var p = low + new Vector3(x, y, z) * step;
                    float depth = -rest.SignedAt(0, piece, p, default);
                    if (!(depth >= deep)) continue;
                    float own = float.PositiveInfinity, other = own;
                    int region = 0;
                    for (int r = 0; r < skin.Length; r++) {
                        float least = float.PositiveInfinity;
                        foreach (var c in skin[r]) least = MathF.Min(least, Vector3.DistanceSquared(c.At, p));
                        if (least < own) (own, other, region) = (least, own, r);
                        else other = MathF.Min(other, least);
                    }
                    // Whatever lies within half the difference of the two distances is nearer to the own skin.
                    float room = (MathF.Sqrt(other) - MathF.Sqrt(own)) * .5f + deep;
                    row.Add((p, MathF.Min(depth - Margin, room), region));
                }
        });
        var points = rows.SelectMany(r => r).OrderByDescending(p => p.Radius).ToArray();
        var reach = Array.ConvertAll(points, p => p.Radius - step * .87f is > 0 and var r ? r * r : -1);
        var held = new bool[points.Length];
        List<(Vector3, float, int)> balls = [];
        for (int i = points.Length - 1; i >= 0; i--) {
            if (held[i]) continue;
            int k = 0;
            while (k < i && !Holds(k, i)) k++;
            balls.Add(points[k]);
            for (int j = 0; j <= i; j++) held[j] = held[j] || Holds(k, j);
        }
        return balls;

        bool Holds(int ball, int point) => points[ball].Region == points[point].Region &&
            Vector3.DistanceSquared(points[ball].At, points[point].At) <= reach[ball];
    }

    // Collects points with their summed influences per bone.
    sealed class Builder(BodyData body) {
        readonly List<int> first = [0], bones = [];
        readonly List<Vector4> at = [], way = [];
        readonly SortedDictionary<int, (Vector4 At, Vector4 Way)> sum = [];
        public int Count => first.Count - 1;

        public void Add(Triangle face, Vector3 share, Vector3 normal) {
            sum.Clear();
            Corner(face.A, share.X);
            Corner(face.B, share.Y);
            Corner(face.C, share.Z);
            Close();

            void Corner(int vertex, float part) {
                if (part == 0) return;
                foreach (var w in body.Weights(vertex)) Sum(w.Bone, w.Weight * part, body.Positions[vertex], normal);
            }
        }

        // A guard ball moves like the skin around it: the mean of the samples it nearly touches.
        public void Add(Vector3 center, List<Candidate> skin, float reach) {
            sum.Clear();
            Candidate? nearest = null;
            float best = float.PositiveInfinity;
            int count = 0;
            foreach (var c in skin) {
                float d = Vector3.Distance(c.At, center);
                if (d < best) (best, nearest) = (d, c);
                if (d <= reach) count++;
            }
            foreach (var c in skin)
                if (count > 0 ? Vector3.Distance(c.At, center) <= reach : c == nearest)
                    foreach (var (vertex, part) in (ReadOnlySpan<(int, float)>)[(c.Face.A, c.Share.X), (c.Face.B, c.Share.Y), (c.Face.C, c.Share.Z)])
                        if (part > 0)
                            foreach (var w in body.Weights(vertex)) Sum(w.Bone, w.Weight * part / Math.Max(count, 1), center, default);
            Close();
        }

        void Sum(int bone, float weight, Vector3 rest, Vector3 normal) {
            if (weight == 0) return;
            var (a, n) = sum.GetValueOrDefault(bone);
            sum[bone] = (a + new Vector4(rest * weight, weight), n + new Vector4(normal * weight, 0));
        }

        void Close() {
            foreach (var (bone, (a, n)) in sum) {
                bones.Add(bone);
                at.Add(a);
                way.Add(n);
            }
            first.Add(bones.Count);
        }

        public Rigged Done() => new([.. first], [.. bones], [.. at], [.. way]);
    }
}
