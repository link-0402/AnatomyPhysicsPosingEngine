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
    // It is built while a game runs: half the machine at most.
    static readonly ParallelOptions Half = new() { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount / 2) };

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
        var winding = new RestWinding[pieces.Length];
        for (int p = 0; p < pieces.Length; p++) if (Solid(p)) winding[p] = new(body, p);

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
                kept[r] = Thin(signed ? Outward(all, rest, winding, p, near, boxes) : all, spacing);
                Inner += kept[r].Count(c => c.Inner);
            }
            var held = (signed ? Balls(rest, winding[p], p, boxes[p], kept, spacing) : []).ToLookup(b => b.Region);
            for (int r = 0; r < regions.Length; r++) {
                int sample = samples.Count, guard = guards.Count;
                foreach (var c in kept[r]) samples.Add(c.Face, c.Share, c.Way);
                depths.AddRange(Behind(signed ? rest : null, winding[p], p, kept[r], spacing));
                var own = held[r].ToArray();
                var each = new Builder[own.Length];
                var skin = kept[r];
                Parallel.For(0, own.Length, Half, i => (each[i] = new(body)).Add(own[i].At, skin, own[i].Radius + Margin + 1.5f * spacing));
                foreach (var one in each) guards.Add(one);
                foreach (var (at, radius, _) in own) balls.Add(new(at, radius));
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
    static List<Candidate> Outward(List<Candidate> all, RigidSurface rest, RestWinding[] winding, int piece, int[] near,
        (Vector3 Low, Vector3 High)[] boxes) {
        var turned = new Candidate[all.Count];
        // Where both sides are empty (a shell thinner than the test) the faces' order decides.
        int along = 0, against = 0;
        var unsure = new bool[all.Count];
        Parallel.For(0, all.Count, Half, i => {
            var c = turned[i] = all[i];
            var (above, below) = Sides(piece, c);
            if (above >= .75f && below >= .75f || near.Any(o => Holds(boxes[o], c.At) && Sides(o, c) is (>= .75f, >= .75f))) {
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

        (float, float) Sides(int p, in Candidate c) {
            Vector3 over = c.At + c.Way * Aside, under = c.At - c.Way * Aside;
            float above = winding[p].At(over), below = winding[p].At(under);
            return Close(above, .75f) || Close(below, .75f) || Close(MathF.Abs(above - below), .25f)
                ? (Wound(rest, p, over), Wound(rest, p, under)) : (above, below);
        }
    }

    static bool Close(float winding, float threshold) => MathF.Abs(winding - threshold) < RestWinding.Slack;

    static float Wound(RigidSurface rest, int piece, Vector3 at) => MathF.Abs(rest.WindingAt(0, piece, at, default, true, out _));

    // Walk in from each sample until the winding number says the body has ended, half a spacing at a
    // time for ten. An open patch of skin has no body behind it, however long its normal line is.
    static float[] Behind(RigidSurface? rest, RestWinding winding, int piece, List<Candidate> kept, float spacing) {
        const int most = 20;
        var depth = new float[kept.Count];
        if (rest == null) return depth;
        Parallel.For(0, kept.Count, Half, i => {
            if (kept[i].Inner) {
                depth[i] = -1;
                return;
            }
            float step = spacing * .5f;
            int n = 0;
            while (n < most && Within(kept[i].At - kept[i].Way * (Aside + n * step))) n++;
            depth[i] = n == most ? float.PositiveInfinity : n * step;
        });
        return depth;

        bool Within(Vector3 at) => winding.At(at) is var w && Close(w, .5f) ? Wound(rest, piece, at) >= .5f : w >= .5f;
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
    static List<(Vector3 At, float Radius, int Region)> Balls(RigidSurface rest, RestWinding winding, int piece,
        (Vector3 Low, Vector3 High) box, List<Candidate>[] skin, float spacing) {
        var (low, size) = (box.Low, box.High - box.Low);
        float deep = Deep * spacing;
        if (!(MathF.Min(size.X, MathF.Min(size.Y, size.Z)) > 2 * deep) || skin.All(s => s.Count == 0)) return [];
        // At most 512 steps along an axis, for a body in odd units.
        float step = MathF.Max(spacing * .75f, MathF.Max(size.X, MathF.Max(size.Y, size.Z)) / 512);
        int nx = (int)(size.X / step) + 1, ny = (int)(size.Y / step) + 1, nz = (int)(size.Z / step) + 1;
        var near = Array.ConvertAll(skin, s => new Cloud([.. s.Select(c => c.At)]));
        // In blocks: one with no skin near and its middle outside lies outside as a whole.
        const int block = 4;
        float half = step * (block - 1) * .5f, corner = half * MathF.Sqrt(3);
        int across = (nx + block - 1) / block, blocks = across * ((nz + block - 1) / block);
        var found = new List<(int Order, Vector3 At, float Radius, int Region)>[(ny + block - 1) / block * blocks];
        Parallel.For(0, found.Length, Half, b => {
            var list = found[b] = [];
            int x0 = b % blocks % across * block, z0 = b % blocks / across * block, y0 = b / blocks * block;
            var middle = low + new Vector3(x0, y0, z0) * step + new Vector3(half);
            if (rest.SkinAt(0, piece, middle) > 2 * corner && winding.At(middle) < RestWinding.Slack) return;
            for (int y = y0; y < Math.Min(y0 + block, ny); y++)
                for (int z = z0; z < Math.Min(z0 + block, nz); z++)
                    for (int x = x0; x < Math.Min(x0 + block, nx); x++) {
                        var p = low + new Vector3(x, y, z) * step;
                        float w = winding.At(p);
                        if (w < .75f - RestWinding.Slack) continue;
                        float depth = Close(w, .75f) ? -rest.SignedAt(0, piece, p, default) : rest.SkinAt(0, piece, p);
                        if (!(depth >= deep)) continue;
                        float own = float.PositiveInfinity, other = own;
                        int region = 0;
                        for (int r = 0; r < near.Length; r++) {
                            float least = near[r].Nearest(p);
                            if (least < own) (own, other, region) = (least, own, r);
                            else other = MathF.Min(other, least);
                        }
                        // Whatever lies within half the difference of the two distances is nearer to the own skin.
                        float room = (MathF.Sqrt(other) - MathF.Sqrt(own)) * .5f + deep;
                        list.Add(((y * nz + z) * nx + x, p, MathF.Min(depth - Margin, room), region));
                    }
        });
        var balls = new List<(Vector3, float, int)>[skin.Length];
        Parallel.For(0, skin.Length, Half, r => {
            var points = found.SelectMany(f => f).Where(f => f.Region == r).OrderByDescending(f => f.Radius).ThenBy(f => f.Order).ToArray();
            var cloud = new Cloud(Array.ConvertAll(points, f => f.At));
            var reach = cloud.Row(Array.ConvertAll(points, f => f.Radius - step * .87f is > 0 and var room ? room * room : -1), -1);
            var held = new bool[points.Length];
            var own = balls[r] = [];
            for (int i = points.Length - 1; i >= 0; i--) {
                if (held[i]) continue;
                int k = cloud.Holder(i, reach);
                own.Add((points[k].At, points[k].Radius, r));
                cloud.Hold(points[k].At, reach[k], held);
            }
        });
        return [.. balls.SelectMany(b => b)];
    }

    // Points in rows, to measure from one to all of them at once.
    sealed class Cloud(Vector3[] points) {
        readonly float[] x = Row(points, 0), y = Row(points, 1), z = Row(points, 2);

        static float[] Row(Vector3[] points, int axis) => Fill(Array.ConvertAll(points, p => p[axis]), float.PositiveInfinity);

        // To a whole number of vectors, with entries that are never near.
        static float[] Fill(float[] row, float rest) {
            int count = row.Length;
            Array.Resize(ref row, (count + Vector<float>.Count - 1) / Vector<float>.Count * Vector<float>.Count);
            Array.Fill(row, rest, count, row.Length - count);
            return row;
        }

        public float[] Row(float[] row, float rest) => Fill(row, rest);

        Vector<float> Squared(Vector3 p, int i) {
            var (dx, dy, dz) = (new Vector<float>(x, i) - new Vector<float>(p.X), new Vector<float>(y, i) - new Vector<float>(p.Y),
                new Vector<float>(z, i) - new Vector<float>(p.Z));
            return dx * dx + dy * dy + dz * dz;
        }

        /// <summary>The squared distance to the nearest point.</summary>
        public float Nearest(Vector3 p) {
            var least = new Vector<float>(float.PositiveInfinity);
            for (int i = 0; i < x.Length; i += Vector<float>.Count) least = Vector.Min(least, Squared(p, i));
            float result = float.PositiveInfinity;
            for (int i = 0; i < Vector<float>.Count; i++) result = MathF.Min(result, least[i]);
            return result;
        }

        /// <summary>The first point whose reach (squared) holds the given one, at most that one itself.</summary>
        public int Holder(int point, float[] reach) {
            for (int i = 0; i <= point; i += Vector<float>.Count) {
                var holds = Vector.LessThanOrEqual(Squared(points[point], i), new Vector<float>(reach, i));
                if (holds == Vector<int>.Zero) continue;
                for (int k = 0; k < Vector<float>.Count; k++) if (holds[k] != 0) return Math.Min(i + k, point);
            }
            return point;
        }

        /// <summary>Mark every point within the reach (squared) of a spot.</summary>
        public void Hold(Vector3 at, float reach, bool[] held) {
            for (int i = 0; i < x.Length; i += Vector<float>.Count) {
                var holds = Vector.LessThanOrEqual(Squared(at, i), new Vector<float>(reach));
                if (holds == Vector<int>.Zero) continue;
                for (int k = 0; k < Vector<float>.Count; k++) if (holds[k] != 0) held[i + k] = true;
            }
        }
    }

    // Collects points with their summed influences per bone.
    sealed class Builder(BodyData body) {
        readonly List<int> first = [0], bones = [];
        readonly List<Vector4> at = [], way = [];
        // The point being added: its sums, by bone.
        readonly Vector4[] sumAt = new Vector4[body.Bones.Length], sumWay = new Vector4[body.Bones.Length];
        readonly bool[] moves = new bool[body.Bones.Length];
        public int Count => first.Count - 1;

        public void Add(Triangle face, Vector3 share, Vector3 normal) {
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
            int nearest = 0;
            float best = float.PositiveInfinity;
            List<int> around = [];
            for (int i = 0; i < skin.Count; i++) {
                float d = Vector3.Distance(skin[i].At, center);
                if (d < best) (best, nearest) = (d, i);
                if (d <= reach) around.Add(i);
            }
            if (around.Count == 0) around.Add(nearest);
            foreach (int i in around) {
                var c = skin[i];
                foreach (var (vertex, part) in (ReadOnlySpan<(int, float)>)[(c.Face.A, c.Share.X), (c.Face.B, c.Share.Y), (c.Face.C, c.Share.Z)])
                    if (part > 0)
                        foreach (var w in body.Weights(vertex)) Sum(w.Bone, w.Weight * part / around.Count, center, default);
            }
            Close();
        }

        public void Add(Builder other) {
            first.AddRange(other.first.Skip(1).Select(f => f + bones.Count));
            bones.AddRange(other.bones);
            at.AddRange(other.at);
            way.AddRange(other.way);
        }

        void Sum(int bone, float weight, Vector3 rest, Vector3 normal) {
            if (weight == 0) return;
            moves[bone] = true;
            sumAt[bone] += new Vector4(rest * weight, weight);
            sumWay[bone] += new Vector4(normal * weight, 0);
        }

        void Close() {
            for (int bone = 0; bone < moves.Length; bone++) {
                if (!moves[bone]) continue;
                bones.Add(bone);
                at.Add(sumAt[bone]);
                way.Add(sumWay[bone]);
                moves[bone] = false;
                sumAt[bone] = sumWay[bone] = default;
            }
            first.Add(bones.Count);
        }

        public Rigged Done() => new([.. first], [.. bones], [.. at], [.. way]);
    }
}
