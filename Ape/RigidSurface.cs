using System.Numerics;
using System.Runtime.CompilerServices;

namespace Ape;

/// <summary>
/// Signed distance to the union of the regions in play, one obstacle per piece. Faces are grouped by
/// main bone and influence set, each group in its main bone's rest frame. A rebind sets one transform
/// per group and bounds how far blending can move its vertices. Queries skin only the faces they reach.
/// </summary>
public sealed partial class RigidSurface : SampledClearance {
    const float Roundoff = .000002f;
    static readonly ConditionalWeakTable<PieceSplit, Layout> Layouts = new();
    readonly Obstacle[] obstacles;

    /// <summary>Enable the optional signed-distance grid to accelerate balls on dense solids.
    /// Missing, uncertain or displaced samples fall through to triangle tests.</summary>
    public RigidSurface(BodySnapshot snapshot, bool useGrid = false) : base(snapshot) {
        List<Obstacle> built = [];
        foreach (var pose in snapshot.Bodies)
            for (int i = 0; i < pose.Body.Pieces.Length; i++) {
                var split = pose.Body.Split(i);
                if (split.Regions.Length == 0) continue;
                var body = pose.Body;
                int piece = i;
                built.Add(new(pose, piece, Layouts.GetValue(split, s => new Layout(body, piece, s)), useGrid));
            }
        obstacles = built.ToArray();
        open = obstacles.Any(o => o.Open);
        Rebind();
    }

    // Some piece in play has an open skin, whose sign must be carried along sweeps.
    readonly bool open;

    /// <summary>The winding number of one piece's boundary in play, or of its whole skin, at p and
    /// its error bound. NaN for a piece this provider holds no surface of.</summary>
    internal float WindingAt(int actor, int piece, Vector3 p, ReadOnlySpan<Part> exclude, bool skin, out float bound) {
        bound = float.NaN;
        foreach (var obstacle in obstacles)
            if (obstacle.Is(actor, piece)) return obstacle.WindingAt(p, obstacle.Excluded(exclude), skin, out bound);
        return float.NaN;
    }

    /// <summary>The signed distance to one piece alone, its regions in play as one solid. NaN when
    /// the piece is not held, not reliable, or the sign at p is ambiguous.</summary>
    internal float SignedAt(int actor, int piece, Vector3 p, ReadOnlySpan<Part> exclude) {
        foreach (var obstacle in obstacles) {
            if (!obstacle.Is(actor, piece)) continue;
            if (obstacle.Prepare(exclude, out ulong mask) != Readiness.Ready) return float.NaN;
            float distance = obstacle.Distance(p, mask, 0, false, out float error, out _, out _);
            return error > .0001f ? float.NaN : distance;
        }
        return float.NaN;
    }

    /// <summary>How far p is from the nearest skin of one piece, on either side of it.</summary>
    internal float SkinAt(int actor, int piece, Vector3 p, float most = float.PositiveInfinity) {
        foreach (var obstacle in obstacles)
            if (obstacle.Is(actor, piece)) return obstacle.SkinAt(p, most);
        return float.PositiveInfinity;
    }

    /// <summary>Test aid: the uncancelled edges of a piece's crossing chain, and its winding number
    /// counted without pruning.</summary>
    internal int OpenEdges(int actor, int piece, ReadOnlySpan<Part> exclude, bool skin) {
        foreach (var obstacle in obstacles)
            if (obstacle.Is(actor, piece)) return obstacle.OpenEdges(obstacle.Excluded(exclude), skin);
        return -1;
    }

    internal float WindBrute(int actor, int piece, Vector3 p, ReadOnlySpan<Part> exclude, bool skin, bool angles = false) {
        foreach (var obstacle in obstacles)
            if (obstacle.Is(actor, piece)) return obstacle.WindBrute(p, obstacle.Excluded(exclude), skin, angles);
        return float.NaN;
    }

    /// <summary>Refresh the transforms after all readers finish. Every query must also exclude
    /// all parts skipped here, or it receives Unavailable until the next complete rebind.</summary>
    public void Rebind(ReadOnlySpan<Part> exclude = default) {
        BoundRevision = Snapshot.Revision;
        if (!Snapshot.IsComplete) return;
        foreach (var obstacle in obstacles) obstacle.Bind(obstacle.Excluded(exclude));
    }

    /// <summary>Groups the last bind had to skin vertex by vertex, off the fast path.</summary>
    internal int ExplicitGroups => obstacles.Sum(o => o.ExplicitGroups);
    /// <summary>All groups, and the rim points every bind skins.</summary>
    internal (int Groups, int RimPoints) Size =>
        (obstacles.Sum(o => o.Groups), obstacles.Sum(o => o.RimPoints));

    protected override Clearance Ball(Vector3 center, float radius, ReadOnlySpan<Part> exclude, float compression) =>
        Measure(center, radius, exclude, compression, false, out _);

    // Clipped reports that some piece gave only a lower bound: the centre is outside its body in
    // play and nearest to a cap, which may lie outside the skin. Such a bound can prove a ball
    // clear but never inside.
    Clearance Measure(Vector3 center, float radius, ReadOnlySpan<Part> exclude, float compression, bool useGrid,
        out bool clipped) {
        clipped = false;
        // Start with the nearest piece box. For an exterior point this often leaves
        // only one piece to visit, even when it comes last in the array.
        float bound = float.PositiveInfinity;
        Obstacle? first = null;
        foreach (var obstacle in obstacles) {
            var ready = obstacle.Prepare(exclude, out _);
            if (ready == Readiness.Ineligible) continue;
            if (ready == Readiness.Unavailable) return Clearance.Unavailable;
            if (ready == Readiness.Unknown) return Clearance.Unknown;
            float lower = obstacle.Lower(center);
            if (lower < bound) (first, bound) = (obstacle, lower);
        }
        if (first == null) return Clearance.Unavailable;
        float threshold = radius - compression;
        first.Prepare(exclude, out ulong mask);
        float best = first.Distance(center, mask, threshold, useGrid, out float error, out Part nearest, out clipped);
        if (!float.IsFinite(best)) return Clearance.Unknown;
        // The least interval over pieces: an ambiguous sign widens it, a piece proven inside still decides.
        float low = best - error, high = best + error;
        float sure = clipped ? float.PositiveInfinity : high;
        foreach (var obstacle in obstacles) {
            if (obstacle == first || obstacle.Prepare(exclude, out mask) == Readiness.Ineligible) continue;
            // A centre outside a piece's box is outside every region of it, if the piece is closed or
            // its rims are too far to wind the centre in.
            float lower = obstacle.Lower(center);
            if (lower > 0 && (high <= 0 || lower >= high * high) && obstacle.Outside(center, mask)) continue;
            float distance = obstacle.Distance(center, mask, threshold, useGrid, out float otherError,
                out Part part, out bool otherClipped);
            if (!float.IsFinite(distance)) return Clearance.Unknown;
            low = MathF.Min(low, distance - otherError);
            high = MathF.Min(high, distance + otherError);
            clipped |= otherClipped;
            if (!otherClipped) sure = MathF.Min(sure, distance + otherError);
            if (distance < best) (best, error, nearest) = (distance, otherError, part);
        }
        // When the nearest estimate also bounds the interval on both sides it is kept as it is.
        if (low != best - error || high != best + error) (best, error) = ((low + high) * .5f, (high - low) * .5f);
        var result = Clearance.From(best - radius, error, nearest, compression);
        return result.Quality == Quality.ProvenInside && clipped && !(sure - radius < -compression)
            ? result with { Quality = Quality.Unknown } : result;
    }

    enum Readiness { Ready, Ineligible, Unavailable, Unknown }

    /// <summary>Faces run the edge From to To Weight more times than back. Region indexes the piece's regions.</summary>
    readonly record struct RimEdge(int From, int To, int Weight, int Region);
    /// <summary>One connected rim: RimEdges[Start..Start+Count] and the regions they belong to.</summary>
    readonly record struct Rim(int Start, int Count, ulong Regions);

    struct Node {
        public Vector3 Low, High;
        public int Start, Count; // Count zero means two children at Start and Start+1.

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly float Distance2(Vector3 p) => Vector3.DistanceSquared(p, Vector3.Clamp(p, Low, High));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly float Distance2(Vector3 p, float grow) =>
            Vector3.DistanceSquared(p, Vector3.Clamp(p, Low - new Vector3(grow), High + new Vector3(grow)));

        public void Enclose(in Node l, in Node r) {
            Low = Vector3.Min(l.Low, r.Low);
            High = Vector3.Max(l.High, r.High);
        }
    }

    /// <summary>Faces of one region, or one cap, sharing a main bone and an influence set.</summary>
    sealed class Segment {
        public readonly int Region, Pair, Main, MainIndex;
        /// <summary>Per other bone: its link index, bone and largest weight on any vertex here.</summary>
        public readonly int[] Slots, SlotBones;
        public readonly float[] Most;
        /// <summary>The largest total weight of the other bones on any vertex here.</summary>
        public readonly float Off;
        public readonly int[] Vertices;
        public readonly Vector3[] Rest;
        public readonly float[] Weights; // [vertex * Slots.Length + slot]
        public readonly Triangle[] Faces;
        public readonly Node[] Nodes;
        public readonly Vector3 Center, Half;
        int used = 1;

        public Segment(BodyData body, int region, int pair, List<Triangle> source, int main, int mainIndex,
            Func<int, int> link) {
            Region = region;
            Pair = pair;
            Main = main;
            MainIndex = mainIndex;
            Dictionary<int, int> local = [];
            int Index(int vertex) {
                if (!local.TryGetValue(vertex, out int index)) local[vertex] = index = local.Count;
                return index;
            }
            Faces = new Triangle[source.Count];
            for (int i = 0; i < Faces.Length; i++) {
                var t = source[i];
                Faces[i] = new(Index(t.A), Index(t.B), Index(t.C));
            }
            Vertices = new int[local.Count];
            foreach (var (index, v) in local) Vertices[v] = index;
            Rest = Vertices.Select(v => body.Positions[v]).ToArray();
            SlotBones = Vertices.SelectMany(v => body.Weights(v).ToArray()).Where(w => w.Weight > 0 && w.Bone != main)
                .Select(w => w.Bone).Distinct().Order().ToArray();
            Slots = SlotBones.Select(link).ToArray();
            Weights = new float[Vertices.Length * SlotBones.Length];
            Most = new float[SlotBones.Length];
            for (int v = 0; v < Vertices.Length; v++) {
                float off = 0;
                foreach (var w in body.Weights(Vertices[v])) {
                    int k = Array.IndexOf(SlotBones, w.Bone);
                    if (k < 0) continue;
                    Weights[v * SlotBones.Length + k] += w.Weight;
                    Most[k] = MathF.Max(Most[k], Weights[v * SlotBones.Length + k]);
                    off += w.Weight;
                }
                Off = MathF.Max(Off, off);
            }
            Nodes = new Node[Faces.Length * 2];
            Build(0, 0, Faces.Length, 0);
            Array.Resize(ref Nodes, used);
            Center = (Nodes[0].Low + Nodes[0].High) * .5f;
            Half = (Nodes[0].High - Nodes[0].Low) * .5f;
        }

        void Build(int id, int start, int count, int depth) {
            ref var node = ref Nodes[id];
            node.Start = start;
            node.Count = count;
            node.Low = new(float.PositiveInfinity);
            node.High = new(float.NegativeInfinity);
            for (int i = start; i < start + count; i++) {
                var t = Faces[i];
                node.Low = Vector3.Min(node.Low, Vector3.Min(Rest[t.A], Vector3.Min(Rest[t.B], Rest[t.C])));
                node.High = Vector3.Max(node.High, Vector3.Max(Rest[t.A], Vector3.Max(Rest[t.B], Rest[t.C])));
            }
            if (count <= 4) return;
            Vector3 size = node.High - node.Low;
            int axis = size.X >= size.Y && size.X >= size.Z ? 0 : size.Y >= size.Z ? 1 : 2;
            float split = (node.Low[axis] + node.High[axis]) * 1.5f;
            int mid = start;
            for (int i = start; i < start + count; i++) {
                var t = Faces[i];
                if (Rest[t.A][axis] + Rest[t.B][axis] + Rest[t.C][axis] >= split) continue;
                Faces[i] = Faces[mid];
                Faces[mid++] = t;
            }
            if (mid == start || mid == start + count || depth >= 24) mid = start + count / 2;
            int l = used;
            used += 2;
            node.Start = l;
            node.Count = 0;
            Build(l, start, mid - start, depth + 1);
            Build(l + 1, mid, start + count - mid, depth + 1);
        }
    }

    /// <summary>The static part of one piece, shared by every provider on the same body.</summary>
    sealed class Layout {
        public readonly int[] Ids;
        public readonly ulong All;
        public readonly CutPair[] Pairs;
        public readonly Segment[] Segments;
        public readonly int[] Mains;                 // bones whose inverse a bind needs
        public readonly (int Main, int Bone)[] Links; // Main indexes Mains
        public readonly int[] Principal;             // per region, an index into Mains
        public readonly (int Segment, int Sign)[][] Solids; // per region: its skin, then its caps
        public readonly Node[] Top;                  // leaves hold one segment
        public readonly bool Solid, Reliable;
        /// <summary>
        /// The skin's boundary chain, one connected rim after another: the edges its faces leave
        /// uncancelled, per region. Vertices every pose puts at one point (same rest position and
        /// weights) are merged first, so a rendering seam cancels. Cut edges are left to the caps.
        /// Empty for a closed skin, whose winding number is an integer everywhere.
        /// </summary>
        public readonly int[] RimVertices = [];
        public readonly RimEdge[] RimEdges = [];
        public readonly Rim[] Rims = [];
        public bool Open => Rims.Length > 0;
        readonly DistanceGrid?[] grids;
        readonly bool[] built;

        public Layout(BodyData body, int piece, PieceSplit split) {
            Solid = body.Pieces[piece].Mode != PieceMode.Barrier;
            var regions = split.Regions;
            Ids = regions.Select(r => r.Id).ToArray();
            All = regions.Length >= 64 ? ulong.MaxValue : (1UL << regions.Length) - 1;
            // Masks hold one bit per region.
            Reliable = body.Reliable(piece) && regions.Length <= 64;
            Pairs = split.Pairs;
            Dictionary<int, int> mains = [];
            Dictionary<(int, int), int> links = [];
            int MainOf(int bone) {
                if (!mains.TryGetValue(bone, out int index)) mains[bone] = index = mains.Count;
                return index;
            }
            List<Segment> segments = [];
            Segment Make(int region, int pair, List<Triangle> faces, int main) {
                int index = MainOf(main);
                return new(body, region, pair, faces, main, index, bone => {
                    if (!links.TryGetValue((index, bone), out int l)) links[(index, bone)] = l = links.Count;
                    return l;
                });
            }

            Principal = new int[regions.Length];
            for (int r = 0; r < regions.Length; r++) {
                // Group by ride bone and the bones of all three corners.
                Dictionary<string, (int Main, List<Triangle> Faces)> groups = [];
                var totals = new Dictionary<int, float>();
                foreach (var face in regions[r].Faces) {
                    int a = Dominant(body, face.A), b = Dominant(body, face.B), c = Dominant(body, face.C);
                    int ride = b == c ? b : a;
                    var bones = new SortedSet<int>();
                    foreach (int v in (ReadOnlySpan<int>)[face.A, face.B, face.C])
                        foreach (var w in body.Weights(v))
                            if (w.Weight > 0) {
                                bones.Add(w.Bone);
                                totals[w.Bone] = totals.GetValueOrDefault(w.Bone) + w.Weight;
                            }
                    string key = $"{ride}:{string.Join(',', bones)}";
                    if (!groups.TryGetValue(key, out var group)) groups.Add(key, group = (ride, []));
                    group.Faces.Add(face);
                }
                // Smaller groups keep the largest weight of each other bone, and so the growth of
                // their bounds, local: a shoulder's trunk weights must not spread over the arm.
                foreach (var (_, (main, faces)) in groups)
                    foreach (var chunk in Chunks(body, faces)) segments.Add(Make(r, -1, chunk, main));
                Principal[r] = MainOf(totals.MaxBy(t => t.Value).Key);
            }
            for (int p = 0; p < Pairs.Length; p++) {
                if (Pairs[p].Cap.Length == 0) continue;
                var totals = new Dictionary<int, float>();
                foreach (var t in Pairs[p].Cap)
                    foreach (int v in (ReadOnlySpan<int>)[t.A, t.B, t.C])
                        foreach (var w in body.Weights(v)) totals[w.Bone] = totals.GetValueOrDefault(w.Bone) + w.Weight;
                segments.Add(Make(-1, p, [.. Pairs[p].Cap], totals.MaxBy(t => t.Value).Key));
            }
            Segments = segments.ToArray();
            Mains = new int[mains.Count];
            foreach (var (bone, index) in mains) Mains[index] = bone;
            Links = new (int, int)[links.Count];
            foreach (var (key, index) in links) Links[index] = key;
            Solids = new (int, int)[regions.Length][];
            for (int r = 0; r < regions.Length; r++) {
                List<(int, int)> parts = [];
                for (int g = 0; g < Segments.Length; g++) {
                    var s = Segments[g];
                    if (s.Region == r) parts.Add((g, 1));
                    else if (s.Pair >= 0 && Pairs[s.Pair].Owner == r) parts.Add((g, 1));
                    else if (s.Pair >= 0 && Pairs[s.Pair].Neighbour == r) parts.Add((g, -1));
                }
                Solids[r] = parts.ToArray();
            }

            var order = Enumerable.Range(0, Segments.Length).ToArray();
            Top = new Node[Math.Max(1, 2 * Segments.Length - 1)];
            int used = 1;
            BuildTop(0, 0, order.Length);
            grids = new DistanceGrid?[regions.Length];
            built = new bool[regions.Length];
            if (Solid && Reliable) (RimVertices, RimEdges, Rims) = Boundary(body, regions);

            void BuildTop(int id, int start, int count) {
                ref var node = ref Top[id];
                node.Low = new(float.PositiveInfinity);
                node.High = new(float.NegativeInfinity);
                for (int i = start; i < start + count; i++) {
                    node.Low = Vector3.Min(node.Low, Segments[order[i]].Nodes[0].Low);
                    node.High = Vector3.Max(node.High, Segments[order[i]].Nodes[0].High);
                }
                if (count == 1) {
                    node.Start = order[start];
                    node.Count = 1;
                    return;
                }
                Vector3 size = node.High - node.Low;
                int axis = size.X >= size.Y && size.X >= size.Z ? 0 : size.Y >= size.Z ? 1 : 2;
                Array.Sort(order, start, count, Comparer<int>.Create((a, b) =>
                    Segments[a].Center[axis].CompareTo(Segments[b].Center[axis])));
                int l = used;
                used += 2;
                node.Start = l;
                node.Count = 0;
                BuildTop(l, start, count / 2);
                BuildTop(l + 1, start + count / 2, count - count / 2);
            }
        }

        static (int[], RimEdge[], Rim[]) Boundary(BodyData body, RegionMesh[] regions) {
            var count = BodyData.Edges(regions.SelectMany(r => r.Faces).ToArray());
            Dictionary<(int, int), int> first = [];
            HashSet<(int, int)> cut = [];
            for (int r = 0; r < regions.Length; r++)
                foreach (var t in regions[r].Faces)
                    foreach (var (a, b) in (ReadOnlySpan<(int, int)>)[(t.A, t.B), (t.B, t.C), (t.C, t.A)]) {
                        var key = a < b ? (a, b) : (b, a);
                        if (count[key].Count == 2 && !first.TryAdd(key, r) && first[key] != r) cut.Add(key);
                    }
            Dictionary<int, int> canon = [];
            Dictionary<Vector3, List<int>> at = [];
            Dictionary<(int, int, int), int> balance = [];
            for (int r = 0; r < regions.Length; r++)
                foreach (var t in regions[r].Faces)
                    foreach (var (a, b) in (ReadOnlySpan<(int, int)>)[(t.A, t.B), (t.B, t.C), (t.C, t.A)]) {
                        if (cut.Contains(a < b ? (a, b) : (b, a))) continue;
                        int u = Canon(a), v = Canon(b);
                        if (u == v) continue;
                        var key = (Math.Min(u, v), Math.Max(u, v), r);
                        balance[key] = balance.GetValueOrDefault(key) + (u < v ? 1 : -1);
                    }
            Dictionary<int, int> point = [];
            List<int> vertices = [];
            List<(int From, int To, int Weight, int Region)> chain = [];
            foreach (var ((u, v, r), w) in balance) {
                if (w == 0) continue;
                int pu = Point(u), pv = Point(v);
                chain.Add(w > 0 ? (pu, pv, w, r) : (pv, pu, -w, r));
            }
            // Connected rims, by union-find over the rim points.
            var parent = Enumerable.Range(0, vertices.Count).ToArray();
            int Find(int x) {
                while (parent[x] != x) x = parent[x] = parent[parent[x]];
                return x;
            }
            foreach (var e in chain) parent[Find(e.From)] = Find(e.To);
            var edges = chain.OrderBy(e => Find(e.From)).ThenBy(e => e.From).ThenBy(e => e.To).ToArray();
            List<Rim> rims = [];
            for (int i = 0; i < edges.Length;) {
                int root = Find(edges[i].From), start = i;
                ulong regionsOf = 0;
                for (; i < edges.Length && Find(edges[i].From) == root; i++)
                    regionsOf |= edges[i].Region < 64 ? 1UL << edges[i].Region : ulong.MaxValue;
                rims.Add(new(start, i - start, regionsOf));
            }
            return (vertices.ToArray(), edges.Select(e => new RimEdge(e.From, e.To, e.Weight, e.Region)).ToArray(),
                rims.ToArray());

            int Point(int vertex) {
                if (!point.TryGetValue(vertex, out int index)) {
                    point[vertex] = index = vertices.Count;
                    vertices.Add(vertex);
                }
                return index;
            }

            int Canon(int vertex) {
                if (canon.TryGetValue(vertex, out int c)) return c;
                if (!at.TryGetValue(body.Positions[vertex], out var list)) at.Add(body.Positions[vertex], list = []);
                foreach (int other in list)
                    if (body.Weights(other).SequenceEqual(body.Weights(vertex))) return canon[vertex] = other;
                list.Add(vertex);
                return canon[vertex] = vertex;
            }
        }

        const int ChunkFaces = 256;

        // Halve at the median along the longest side until each part is small enough.
        static List<List<Triangle>> Chunks(BodyData body, List<Triangle> faces) {
            List<List<Triangle>> chunks = [];
            Split(faces);
            return chunks;

            void Split(List<Triangle> part) {
                if (part.Count <= ChunkFaces) {
                    chunks.Add(part);
                    return;
                }
                Vector3 Centre(Triangle t) => body.Positions[t.A] + body.Positions[t.B] + body.Positions[t.C];
                var low = new Vector3(float.PositiveInfinity);
                var high = new Vector3(float.NegativeInfinity);
                foreach (var t in part) {
                    low = Vector3.Min(low, Centre(t));
                    high = Vector3.Max(high, Centre(t));
                }
                var size = high - low;
                int axis = size.X >= size.Y && size.X >= size.Z ? 0 : size.Y >= size.Z ? 1 : 2;
                var sorted = part.OrderBy(t => Centre(t)[axis]).ToList();
                Split(sorted.GetRange(0, sorted.Count / 2));
                Split(sorted.GetRange(sorted.Count / 2, sorted.Count - sorted.Count / 2));
            }
        }

        static int Dominant(BodyData body, int vertex) {
            var list = body.Weights(vertex);
            var best = list[0];
            foreach (var w in list)
                if (w.Weight > best.Weight) best = w;
            return best.Bone;
        }

        /// <summary>The cached grid of one region, built on first use. Null if the region is small,
        /// open or has a cut that cannot be capped.</summary>
        public DistanceGrid? Grid(int region) {
            lock (built) {
                if (built[region]) return grids[region];
                built[region] = true;
                // An open skin's winding number is not constant off the surface, so an empty sample
                // ball no longer keeps its side, and a closed region solid says nothing of the union.
                if (!Solid || !Reliable || Open) return null;
                int faces = 0;
                foreach (var (g, _) in Solids[region]) {
                    var s = Segments[g];
                    if (s.Pair >= 0 && !Pairs[s.Pair].Valid) return null;
                    faces += s.Faces.Length;
                }
                foreach (var pair in Pairs)
                    if ((pair.Owner == region || pair.Neighbour == region) && !pair.Valid) return null;
                return faces < 1000 ? null : grids[region] = new DistanceGrid(this, region);
            }
        }

        /// <summary>Signed distance to one region's closed rest solid, its caps included.</summary>
        public float RestSigned(int region, Vector3 p) {
            float best = float.PositiveInfinity;
            var low = new Vector3(float.PositiveInfinity);
            var high = new Vector3(float.NegativeInfinity);
            foreach (var (g, _) in Solids[region]) {
                var s = Segments[g];
                low = Vector3.Min(low, s.Nodes[0].Low);
                high = Vector3.Max(high, s.Nodes[0].High);
                RestNearest(s, 0, p, ref best);
            }
            float distance = MathF.Sqrt(best);
            if (p != Vector3.Clamp(p, low, high)) return distance;
            int winding = 0;
            foreach (var (g, sign) in Solids[region]) winding += sign * RestCrossings(Segments[g], 0, p);
            return winding != 0 ? -distance : distance;
        }

        public (Vector3 Low, Vector3 High) RestBox(int region) {
            var low = new Vector3(float.PositiveInfinity);
            var high = new Vector3(float.NegativeInfinity);
            foreach (var (g, _) in Solids[region]) {
                low = Vector3.Min(low, Segments[g].Nodes[0].Low);
                high = Vector3.Max(high, Segments[g].Nodes[0].High);
            }
            return (low, high);
        }

        static void RestNearest(Segment s, int id, Vector3 p, ref float best) {
            ref readonly var n = ref s.Nodes[id];
            if (n.Count == 0) {
                int left = n.Start, right = left + 1;
                float dl = s.Nodes[left].Distance2(p), dr = s.Nodes[right].Distance2(p);
                if (dr < dl) (left, right, dl, dr) = (right, left, dr, dl);
                if (dl < best) RestNearest(s, left, p, ref best);
                if (dr < best) RestNearest(s, right, p, ref best);
                return;
            }
            for (int i = n.Start; i < n.Start + n.Count; i++) {
                var t = s.Faces[i];
                best = MathF.Min(best, DistanceSquared(p, s.Rest[t.A], s.Rest[t.B], s.Rest[t.C]));
            }
        }

        static int RestCrossings(Segment s, int id, Vector3 p) {
            ref readonly var n = ref s.Nodes[id];
            if (n.High.Z < p.Z || p.Y < n.Low.Y || p.Y > n.High.Y || p.X < n.Low.X || p.X > n.High.X) return 0;
            if (n.Count == 0) return RestCrossings(s, n.Start, p) + RestCrossings(s, n.Start + 1, p);
            int count = 0;
            for (int i = n.Start; i < n.Start + n.Count; i++) {
                var t = s.Faces[i];
                count += Crossing(p, s.Rest[t.A], s.Rest[t.B], s.Rest[t.C]);
            }
            return count;
        }
    }

    // A +Z ray through a closed oriented mesh has nonzero signed count inside.
    // Make projected faces counterclockwise, retaining their original sign.
    // A half-open edge rule counts a ray on a shared edge once, while two
    // faces reversing direction at a silhouette cancel. Mirrors flip all signs.
    private static int Crossing(Vector3 p, Vector3 a, Vector3 b, Vector3 c)
    {
        double ax = (double)a.X - p.X, ay = (double)a.Y - p.Y;
        double bx = (double)b.X - p.X, by = (double)b.Y - p.Y;
        double cx = (double)c.X - p.X, cy = (double)c.Y - p.Y;
        double ab = ax * by - ay * bx, bc = bx * cy - by * cx, ca = cx * ay - cy * ax;
        double area = ab + bc + ca;
        if (area == 0) return 0;
        int sign = area > 0 ? 1 : -1;
        if (!Accept(sign * ab, sign * (bx - ax), sign * (by - ay))
            || !Accept(sign * bc, sign * (cx - bx), sign * (cy - by))
            || !Accept(sign * ca, sign * (ax - cx), sign * (ay - cy))) return 0;
        double along = bc * ((double)a.Z - p.Z) + ca * ((double)b.Z - p.Z) + ab * ((double)c.Z - p.Z);
        return sign * along > 0 ? sign : 0;

        static bool Accept(double edge, double dx, double dy) =>
            edge > 0 || (edge == 0 && (dx > 0 || (dx == 0 && dy < 0)));
    }

    private static float DistanceSquared(Vector3 p, Vector3 a, Vector3 b, Vector3 c)
    {
        var ab = b - a;
        var bc = c - b;
        var ca = a - c;
        var normal = Vector3.Cross(ab, c - a);
        if (normal.LengthSquared() > 0
            && Vector3.Dot(Vector3.Cross(ab, p - a), normal) >= 0
            && Vector3.Dot(Vector3.Cross(bc, p - b), normal) >= 0
            && Vector3.Dot(Vector3.Cross(ca, p - c), normal) >= 0)
        {
            float height = Vector3.Dot(p - a, normal);
            return height * height / normal.LengthSquared();
        }
        return MathF.Min(Edge(p - a, ab), MathF.Min(Edge(p - b, bc), Edge(p - c, ca)));

        static float Edge(Vector3 offset, Vector3 direction)
        {
            float squared = direction.LengthSquared();
            float t = squared > 0 ? Math.Clamp(Vector3.Dot(offset, direction) / squared, 0, 1) : 0;
            return (offset - t * direction).LengthSquared();
        }
    }
}
