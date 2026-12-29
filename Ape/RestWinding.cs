using System.Numerics;

namespace Ape;

/// <summary>
/// An estimate of how often a skin winds round a point, for many points: one piece's in the rest pose for
/// <see cref="PointLayout"/>, a posed body's for <see cref="Posing.BodySurface"/>. A group of faces seen from
/// far enough counts as one flat patch. Usually good to a few hundredths; the layout looks closer at its close
/// calls. The same groups find the nearest face.
/// </summary>
sealed class RestWinding {
    /// <summary>A result this close to a threshold is a close call.</summary>
    public const float Slack = .1f;
    /// <summary>A group counts as one patch from this many of its radii away. From 2 it is off by a tenth at most, in two thirds of the time.</summary>
    const float Far = 2.5f;
    const int Leaf = 6;

    /// <summary>Faces Start to End, in order of a walk down the tree. Next is the node after everything below this one.</summary>
    struct Node {
        public Vector3 Center, Area;
        public float Reach; // squared
        public int Start, End, Next;
        public bool Last;
    }

    readonly Vector3[] corners;
    /// <summary>What the maker calls each face, in the tree's order; null when nobody asks for the nearest.</summary>
    readonly int[]? names;
    readonly float far;
    readonly List<Node> nodes = [];
    /// <summary>Each node's box, for the nearest face: the ball of a flat group reaches much nearer than its faces.</summary>
    readonly (Vector3 Low, Vector3 High)[]? boxes;

    public RestWinding(BodyData body, int piece) : this(Corners(body, piece), [.. Enumerable.Range(0, body.Faces(piece).Length)]) { }

    /// <summary>Of faces by their corners, three a face, counterclockwise from outside, and their names. The arrays are this one's from now on.</summary>
    public RestWinding(Vector3[] corners, int[]? names = null, float far = Far) {
        (this.corners, this.names, this.far) = (corners, names, far);
        if (corners.Length > 0) Build(0, corners.Length / 3);
        if (names == null) return;
        // Children come after their parent.
        boxes = new (Vector3, Vector3)[nodes.Count];
        for (int n = nodes.Count - 1; n >= 0; n--) {
            var (low, high) = (new Vector3(float.PositiveInfinity), new Vector3(float.NegativeInfinity));
            if (nodes[n].Last)
                for (int i = 3 * nodes[n].Start; i < 3 * nodes[n].End; i++) (low, high) = (Vector3.Min(low, corners[i]), Vector3.Max(high, corners[i]));
            else
                foreach (int child in (ReadOnlySpan<int>)[n + 1, nodes[n + 1].Next]) (low, high) = (Vector3.Min(low, boxes[child].Low), Vector3.Max(high, boxes[child].High));
            boxes[n] = (low, high);
        }
    }

    static Vector3[] Corners(BodyData body, int piece) {
        var faces = body.Faces(piece).ToArray();
        var corners = new Vector3[faces.Length * 3];
        for (int i = 0; i < faces.Length; i++)
            (corners[3 * i], corners[3 * i + 1], corners[3 * i + 2]) =
                (body.Positions[faces[i].A], body.Positions[faces[i].B], body.Positions[faces[i].C]);
        return corners;
    }

    void Build(int start, int end) {
        Node node = new() { Start = start, End = end, Last = end - start <= Leaf };
        Vector3 low = new(float.PositiveInfinity), high = -low, middle = default;
        float total = 0;
        for (int i = start; i < end; i++) {
            Vector3 a = corners[3 * i], b = corners[3 * i + 1], c = corners[3 * i + 2];
            var area = Vector3.Cross(b - a, c - a) * .5f;
            float size = area.Length();
            node.Area += area;
            middle += (a + b + c) * (size / 3);
            total += size;
            low = Vector3.Min(low, a + b + c);
            high = Vector3.Max(high, a + b + c);
        }
        node.Center = total > 0 ? middle / total : corners[3 * start];
        for (int i = 3 * start; i < 3 * end; i++) node.Reach = MathF.Max(node.Reach, Vector3.DistanceSquared(corners[i], node.Center));
        node.Reach *= far * far;
        int id = nodes.Count;
        nodes.Add(node);
        if (!node.Last) {
            var size = high - low;
            int axis = size.X >= size.Y && size.X >= size.Z ? 0 : size.Y >= size.Z ? 1 : 2;
            float split = (low[axis] + high[axis]) * .5f;
            int mid = start;
            for (int i = start; i < end; i++) {
                if (corners[3 * i][axis] + corners[3 * i + 1][axis] + corners[3 * i + 2][axis] >= split) continue;
                for (int k = 0; k < 3; k++) (corners[3 * i + k], corners[3 * mid + k]) = (corners[3 * mid + k], corners[3 * i + k]);
                if (names != null) (names[i], names[mid]) = (names[mid], names[i]);
                mid++;
            }
            if (mid == start || mid == end) mid = (start + end) / 2;
            Build(start, mid);
            Build(mid, end);
        }
        node.Next = nodes.Count;
        nodes[id] = node;
    }

    /// <summary>The winding number's size at p.</summary>
    /// <param name="closer">How much further off than usual a group has to be to count as one patch: 1 as made, more for a close call.</param>
    public float At(Vector3 p, float closer = 1) => MathF.Abs(Turns(p, closer));

    /// <summary>The winding number at p: 1 inside a skin wound outward, 0 outside, a part of it where the skin is open.</summary>
    public float Turns(Vector3 p, float closer = 1) {
        closer *= closer;
        var all = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(nodes);
        float sum = 0;
        // The near faces' half angles, added up as the turn of (x, y) and whole turns, for one arc tangent in all.
        float x = 1, y = 0;
        int turns = 0;
        for (int i = 0; i < all.Length;) {
            ref readonly var n = ref all[i];
            var offset = n.Center - p;
            float squared = offset.LengthSquared();
            if (squared > n.Reach * closer) sum += Vector3.Dot(offset, n.Area) / (squared * MathF.Sqrt(squared));
            else if (n.Last)
                for (int k = 3 * n.Start; k < 3 * n.End; k += 3) {
                    var (cos, sin) = Half(corners[k] - p, corners[k + 1] - p, corners[k + 2] - p);
                    float nextX = x * cos - y * sin, nextY = x * sin + y * cos, size = MathF.Abs(nextX) + MathF.Abs(nextY);
                    if (!(size > 0)) continue;
                    if (y >= 0 && sin >= 0 && nextY < 0) turns++;
                    else if (y < 0 && sin < 0 && nextY >= 0 && !(x > 0 && cos > 0)) turns--;
                    (x, y) = (nextX / size, nextY / size);
                }
            else {
                i++;
                continue;
            }
            i = n.Next;
        }
        return (sum + 2 * MathF.Atan2(y, x)) / (4 * MathF.PI) + turns;
    }

    /// <summary>How far p is from the nearest face whose name counts; most when none is nearer.</summary>
    public float Nearest(Vector3 p, float most, Func<int, bool> counts) {
        int face = -1;
        return Nearest(p, most, ref face, 0, counts);
    }

    /// <summary>The same with a face to begin at, by its place in here (-1: none), which becomes the one found: for one point after another beside it.</summary>
    /// <param name="over">By how much of itself the answer may be too far.</param>
    public float Nearest(Vector3 p, float most, ref int face, float over, Func<int, bool>? counts = null) {
        var all = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(nodes);
        float best = most * most, enough = 1 / ((1 + over) * (1 + over));
        if (face >= 0) best = MathF.Min(best, Squared(face, p));
        // The nearer half first; what waits is looked at again with the best found by then.
        Span<(int Node, float Bound)> wait = stackalloc (int, float)[128];
        int left = 0;
        if (all.Length > 0) wait[left++] = (0, Bound(0, p));
        while (left > 0) {
            var (i, bound) = wait[--left];
            if (bound >= best * enough) continue;
            ref readonly var n = ref all[i];
            if (!n.Last && left + 2 <= wait.Length) {
                var (a, b) = ((i + 1, Bound(i + 1, p)), (all[i + 1].Next, Bound(all[i + 1].Next, p)));
                (wait[left], wait[left + 1]) = a.Item2 < b.Item2 ? (b, a) : (a, b);
                left += 2;
                continue;
            }
            for (int f = n.Start; f < n.End; f++) {
                float squared = Squared(f, p);
                if (squared < best && (counts == null || counts(names![f]))) (best, face) = (squared, f);
            }
        }
        return best < most * most ? MathF.Sqrt(best) : most;
    }

    /// <summary>How far p is from one face, squared, by its place in here.</summary>
    public float Squared(int face, Vector3 p) =>
        Vector3.DistanceSquared(p, Posing.SkinMath.Closest(p, corners[3 * face], corners[3 * face + 1], corners[3 * face + 2], out _));

    /// <summary>No face of the group is nearer to p than the root of this: how far its box is, a hair less for rounding.</summary>
    float Bound(int node, Vector3 p) {
        var (low, high) = boxes![node];
        return Vector3.Max(Vector3.Zero, Vector3.Max(low - p, p - high)).LengthSquared() * .99999f;
    }

    /// <summary>Cosine and sine of half the solid angle of a face's corners as seen from 0, both times the same.</summary>
    static (float Cos, float Sin) Half(Vector3 a, Vector3 b, Vector3 c) {
        float x = a.Length(), y = b.Length(), z = c.Length();
        return (x * y * z + Vector3.Dot(a, b) * z + Vector3.Dot(b, c) * x + Vector3.Dot(c, a) * y, Vector3.Dot(a, Vector3.Cross(b, c)));
    }
}
