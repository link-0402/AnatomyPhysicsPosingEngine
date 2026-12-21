using System.Numerics;
using System.Runtime.CompilerServices;

namespace LinkIk;

/// <summary>
/// A hierarchy per independently maskable region. Keep the tree in the space of the
/// principal bone and refit only nodes whose skin moves relative to that bone.
/// </summary>
public sealed partial class RigidSurface : SampledClearance {
    const float Roundoff = .000002f;
    static readonly ConditionalWeakTable<RegionMesh, Tree> Trees = new();
    readonly Obstacle[] obstacles;

    /// <summary>Enable the optional signed-distance grid to accelerate balls on dense solids.
    /// Missing, uncertain or displaced samples fall through to triangle tests.</summary>
    public RigidSurface(BodySnapshot snapshot, bool useGrid = false) : base(snapshot) {
        List<Obstacle> built = [];
        foreach (var pose in snapshot.Bodies)
            for (int i = 0; i < pose.Body.Pieces.Length; i++)
                foreach (var region in pose.Body.Regions(i))
                    built.Add(new(pose, i, region, useGrid));
        obstacles = built.ToArray();
        Rebind();
    }

    /// <summary>Refresh the hierarchy after all readers finish. Every query must also exclude
    /// all parts skipped here, or it receives Unavailable until the next complete rebind.</summary>
    public void Rebind(ReadOnlySpan<Part> exclude = default) {
        BoundRevision = Snapshot.Revision;
        if (!Snapshot.IsComplete) return;
        foreach (var obstacle in obstacles) {
            obstacle.Skipped = exclude.Contains(obstacle.Part);
            if (!obstacle.Skipped) obstacle.Bind();
        }
    }

    protected override Clearance Ball(Vector3 center, float radius, ReadOnlySpan<Part> exclude, float compression) =>
        Measure(center, radius, exclude, compression, false);

    Clearance Measure(Vector3 center, float radius, ReadOnlySpan<Part> exclude, float compression, bool useGrid) {
        // Start with the nearest region box. For an exterior point this often leaves
        // only one tree to visit, even when the feet or head are last in the array.
        float bound = float.PositiveInfinity;
        Obstacle? first = null;
        Vector3 point = default;
        foreach (var obstacle in obstacles) {
            if (exclude.Contains(obstacle.Part)) continue;
            if (obstacle.Skipped) return Clearance.Unavailable;
            if (!obstacle.Reliable) return Clearance.Unknown;
            var p = Vector3.Transform(center, obstacle.Inverse);
            float lower = obstacle.Nodes[0].Distance2(p);
            if (lower < bound) (first, point, bound) = (obstacle, p, lower);
        }
        if (first == null) return Clearance.Unavailable;
        float error = Roundoff;
        float best = useGrid ? first.Estimate(point, radius - compression, out error) : first.Signed(point);
        Part nearest = first.Part;
        foreach (var obstacle in obstacles) {
            if (obstacle == first || exclude.Contains(obstacle.Part)) continue;
            var p = Vector3.Transform(center, obstacle.Inverse);
            float lower = obstacle.Nodes[0].Distance2(p);
            if (lower > 0 && (best <= 0 || lower >= best * best)) continue;
            float otherError = Roundoff;
            float distance = useGrid ? obstacle.Estimate(p, radius - compression, out otherError) : obstacle.Signed(p);
            error = MathF.Max(error, otherError);
            if (!float.IsFinite(distance)) return Clearance.Unknown;
            if (distance < best) (best, nearest) = (distance, obstacle.Part);
        }
        return float.IsPositiveInfinity(best) ? Clearance.Unavailable
            : Clearance.From(best - radius, error, nearest, compression);
    }

    struct Node {
        public Vector3 Low, High;
        public int Start, Count; // Count zero means two children at Start and Start+1.

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly float Distance2(Vector3 p) => Vector3.DistanceSquared(p, Vector3.Clamp(p, Low, High));

        public void Enclose(in Node l, in Node r) {
            Low = Vector3.Min(l.Low, r.Low);
            High = Vector3.Max(l.High, r.High);
        }

        public void Bounds(Triangle[] faces, Vector3[] points) {
            Low = new(float.PositiveInfinity);
            High = new(float.NegativeInfinity);
            for (int i = Start; i < Start + Count; i++) {
                var t = faces[i];
                var a = points[t.A];
                var b = points[t.B];
                var c = points[t.C];
                Low = Vector3.Min(Low, Vector3.Min(a, Vector3.Min(b, c)));
                High = Vector3.Max(High, Vector3.Max(a, Vector3.Max(b, c)));
            }
        }
    }

    // Bone bits are only a rejection test. Two bones sharing a bit cost extra work,
    // but no vertex influenced by either one can be skipped.
    sealed partial class Tree {
        public readonly Triangle[] Faces;
        public readonly Node[] Nodes;
        public readonly ulong[] Masks;
        public readonly int[] Bones, Vertices;
        public readonly Vector3[] Rest;
        public readonly (ulong Mask, int[] Indices)[] Batches;
        int used = 1;

        public Tree(BodyData body, RegionMesh region) {
            Dictionary<int, int> local = [];
            int Index(int vertex) {
                if (!local.TryGetValue(vertex, out int index)) local[vertex] = index = local.Count;
                return index;
            }
            Faces = new Triangle[region.Faces.Length];
            for (int i = 0; i < Faces.Length; i++) {
                var t = region.Faces[i];
                Faces[i] = new(Index(t.A), Index(t.B), Index(t.C));
            }
            Vertices = new int[local.Count];
            foreach (var (index, v) in local) Vertices[v] = index;
            Rest = new Vector3[Vertices.Length];
            var weights = new float[body.Bones.Length];
            var influences = new ulong[Vertices.Length];
            for (int v = 0; v < Vertices.Length; v++) {
                Rest[v] = body.Positions[Vertices[v]];
                foreach (var w in body.Weights(Vertices[v])) {
                    weights[w.Bone] += w.Weight;
                    if (w.Weight > 0) influences[v] |= 1UL << w.Bone;
                }
            }
            Bones = Enumerable.Range(0, weights.Length).Where(i => weights[i] > 0)
                .OrderByDescending(i => weights[i]).ToArray();
            Batches = Enumerable.Range(0, Vertices.Length).GroupBy(i => influences[i])
                .Select(g => (g.Key, g.ToArray())).ToArray();
            Nodes = new Node[Faces.Length * 2];
            Masks = new ulong[Nodes.Length];
            Build(0, 0, Faces.Length, influences, 0);
            Array.Resize(ref Nodes, used);
            Array.Resize(ref Masks, used);
            BuildBinding(body);
        }

        void Build(int id, int start, int count, ulong[] influences, int depth) {
            ref var node = ref Nodes[id];
            node.Start = start;
            node.Count = count;
            node.Bounds(Faces, Rest);
            if (count <= 4) {
                for (int i = start; i < start + count; i++) {
                    var t = Faces[i];
                    Masks[id] |= influences[t.A] | influences[t.B] | influences[t.C];
                }
                return;
            }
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
            Build(l, start, mid - start, influences, depth + 1);
            Build(l + 1, mid, start + count - mid, influences, depth + 1);
            Masks[id] = Masks[l] | Masks[l + 1];
        }
    }

    sealed partial class Obstacle {
        public bool Skipped;
        readonly BodyPose pose;
        readonly RegionMesh region;
        readonly Tree? tree;
        readonly bool solid;
        readonly Vector3[] points = [];
        public readonly Node[] Nodes = [];
        public readonly Part Part;
        public Matrix4x4 Inverse;
        public bool Reliable;
        ulong previous;

        public Obstacle(BodyPose pose, int piece, RegionMesh region, bool useGrid) {
            this.pose = pose;
            this.region = region;
            Part = new(pose.Actor, piece, region.Id);
            solid = pose.Body.Pieces[piece].Mode != PieceMode.Barrier;
            if (!region.Reliable) return;
            tree = Trees.GetValue(region, r => new Tree(pose.Body, r));
            Nodes = (Node[])tree.Nodes.Clone();
            points = (Vector3[])tree.Rest.Clone();
            if (useGrid && solid && tree.Faces.Length >= 1000)
                grid = Grids.GetValue(tree, t => new DistanceGrid(this, t));
        }

        public float Signed(Vector3 p) {
            float best = float.PositiveInfinity;
            Nearest(0, p, ref best);
            float distance = MathF.Sqrt(best);
            return solid && Nodes[0].Distance2(p) == 0 && Crossings(0, p) != 0 ? -distance : distance;
        }

        void Nearest(int id, Vector3 p, ref float best) {
            ref readonly var n = ref Nodes[id];
            if (n.Count == 0) {
                int left = n.Start, right = left + 1;
                float dl = Nodes[left].Distance2(p), dr = Nodes[right].Distance2(p);
                if (dr < dl) {
                    (dl, dr) = (dr, dl);
                    (left, right) = (right, left);
                }
                if (dl < best) Nearest(left, p, ref best);
                if (dr < best) Nearest(right, p, ref best);
                return;
            }
            for (int i = n.Start; i < n.Start + n.Count; i++) {
                var t = tree!.Faces[i];
                best = MathF.Min(best, DistanceSquared(p, points[t.A], points[t.B], points[t.C]));
            }
        }

        int Crossings(int id, Vector3 p) {
            ref readonly var n = ref Nodes[id];
            if (n.High.Z < p.Z || p.Y < n.Low.Y || p.Y > n.High.Y || p.X < n.Low.X || p.X > n.High.X) return 0;
            if (n.Count == 0) return Crossings(n.Start, p) + Crossings(n.Start + 1, p);
            int count = 0;
            for (int i = n.Start; i < n.Start + n.Count; i++) {
                var t = tree!.Faces[i];
                count += Crossing(p, points[t.A], points[t.B], points[t.C]);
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
