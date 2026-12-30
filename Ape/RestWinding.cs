using System.Numerics;
using System.Runtime.Intrinsics;

namespace Ape;

/// <summary>
/// An estimate of how often a skin winds round a point, for many points: one piece's in the rest pose for
/// <see cref="PointLayout"/>, a posed body's for <see cref="Posing.BodySurface"/>. A group of faces seen from
/// far enough counts as one flat patch. Usually good to a few hundredths. The layout's also knows how each patch
/// is bent, and settles its close calls by looking closer (<see cref="Sizes"/>). The posed one finds the nearest face too.
/// </summary>
sealed class RestWinding {
    /// <summary>A result this close to a threshold is a close call.</summary>
    public const float Slack = .1f;
    /// <summary>A group counts as one patch from this many of its radii away. From 2 it is off by a tenth at most, in two thirds of the time.</summary>
    const float Far = 2.5f;
    /// <summary>...and one whose bend is known too: nearer the truth, in half the time.</summary>
    const float FarBent = 1.75f;
    /// <summary>So many times as far a close call is settled: off by a hundredth at most, one and a half in outfits worn over each other.</summary>
    public const float Sure = 2.3f;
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

    /// <summary>Of one piece in the rest pose, for <see cref="Sizes"/>.</summary>
    public RestWinding(BodyData body, int piece) {
        (corners, far) = (Corners(body, piece), FarBent);
        if (corners.Length == 0) return;
        Build(0, corners.Length / 3);
        slopes = new Slope[nodes.Count];
        for (int n = 0; n < slopes.Length; n++) {
            var node = nodes[n];
            slopes[n] = SlopeOf(node, out float size);
            // Skin over skin, as clothes are worn, is off by as much for each layer: further away then, by how much more skin
            // there is than one layer has, about half a disc as wide as the group.
            float layer = MathF.PI * .5f * node.Reach / (far * far);
            if (size > layer && layer > 0) node.Reach *= MathF.Sqrt(size / layer);
            nodes[n] = node;
        }
    }

    /// <summary>How a group's patch is bent and spread: the next term of what it winds, from its middle. Diagonal, the others, their trace.</summary>
    readonly record struct Slope(Vector3 Own, Vector3 Mixed, float Sum);
    readonly Slope[]? slopes;

    Slope SlopeOf(in Node node, out float size) {
        Vector3 own = default, mixed = default;
        size = 0;
        for (int i = 3 * node.Start; i < 3 * node.End; i += 3) {
            Vector3 a = corners[i], b = corners[i + 1], c = corners[i + 2];
            var area = Vector3.Cross(b - a, c - a) * .5f;
            var off = (a + b + c) / 3 - node.Center;
            size += area.Length();
            own += off * area;
            mixed += new Vector3(off.Y * area.Z + off.Z * area.Y, off.Z * area.X + off.X * area.Z, off.X * area.Y + off.Y * area.X);
        }
        return new(own, mixed, own.X + own.Y + own.Z);
    }

    /// <summary>
    /// The winding number's size at each spot, by the groups' slopes too. Eight at a time go down the tree together, so
    /// neighbours should follow each other. Groups count as one from further times as far away: slower, and nearer the truth.
    /// </summary>
    public void Sizes(ReadOnlySpan<Vector3> at, float further, Span<float> sizes) {
        Span<float> x = stackalloc float[8], y = stackalloc float[8], z = stackalloc float[8];
        for (int from = 0; from < at.Length; from += 8) {
            int count = Math.Min(8, at.Length - from);
            for (int i = 0; i < 8; i++) (x[i], y[i], z[i]) = at[from + Math.Min(i, count - 1)] is var p ? (p.X, p.Y, p.Z) : default;
            Eight(Vector256.Create<float>(x), Vector256.Create<float>(y), Vector256.Create<float>(z), further * further, x);
            x[..count].CopyTo(sizes[from..]);
        }
    }

    void Eight(Vector256<float> px, Vector256<float> py, Vector256<float> pz, float further, Span<float> sizes) {
        var all = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(nodes);
        Vector256<float> sum = default, x = Vector256<float>.One, y = default, turns = default;
        for (int i = 0; i < all.Length;) {
            ref readonly var n = ref all[i];
            var (ox, oy, oz) = (Vector256.Create(n.Center.X) - px, Vector256.Create(n.Center.Y) - py, Vector256.Create(n.Center.Z) - pz);
            var squared = ox * ox + oy * oy + oz * oz;
            if (Vector256.GreaterThanAll(squared, Vector256.Create(n.Reach * further))) {
                ref readonly var s = ref slopes![i];
                var bent = ox * ox * s.Own.X + oy * oy * s.Own.Y + oz * oz * s.Own.Z + oy * oz * s.Mixed.X + oz * ox * s.Mixed.Y + ox * oy * s.Mixed.Z;
                sum += (ox * n.Area.X + oy * n.Area.Y + oz * n.Area.Z + Vector256.Create(s.Sum) - 3 * bent / squared) / (squared * Vector256.Sqrt(squared));
            } else if (n.Last)
                for (int k = 3 * n.Start; k < 3 * n.End; k += 3) {
                    Vector3 a = corners[k], b = corners[k + 1], c = corners[k + 2];
                    var (ax, ay, az) = (Vector256.Create(a.X) - px, Vector256.Create(a.Y) - py, Vector256.Create(a.Z) - pz);
                    var (bx, by, bz) = (Vector256.Create(b.X) - px, Vector256.Create(b.Y) - py, Vector256.Create(b.Z) - pz);
                    var (cx, cy, cz) = (Vector256.Create(c.X) - px, Vector256.Create(c.Y) - py, Vector256.Create(c.Z) - pz);
                    var (la, lb, lc) = (Vector256.Sqrt(ax * ax + ay * ay + az * az), Vector256.Sqrt(bx * bx + by * by + bz * bz), Vector256.Sqrt(cx * cx + cy * cy + cz * cz));
                    // (as Half has it)
                    var cos = la * lb * lc + (ax * bx + ay * by + az * bz) * lc + (bx * cx + by * cy + bz * cz) * la + (cx * ax + cy * ay + cz * az) * lb;
                    var sin = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
                    var (nextX, nextY) = (x * cos - y * sin, x * sin + y * cos);
                    var size = Vector256.Abs(nextX) + Vector256.Abs(nextY);
                    var some = Vector256.GreaterThan(size, Vector256<float>.Zero);
                    var (up, down) = (Vector256.GreaterThanOrEqual(y, Vector256<float>.Zero), Vector256.LessThan(y, Vector256<float>.Zero));
                    var over = up & Vector256.GreaterThanOrEqual(sin, Vector256<float>.Zero) & Vector256.LessThan(nextY, Vector256<float>.Zero);
                    var under = Vector256.AndNot(down & Vector256.LessThan(sin, Vector256<float>.Zero) & Vector256.GreaterThanOrEqual(nextY, Vector256<float>.Zero),
                        Vector256.GreaterThan(x, Vector256<float>.Zero) & Vector256.GreaterThan(cos, Vector256<float>.Zero));
                    turns += (over & some & Vector256<float>.One) - (under & some & Vector256<float>.One);
                    (x, y) = (Vector256.ConditionalSelect(some, nextX / size, x), Vector256.ConditionalSelect(some, nextY / size, y));
                }
            else {
                i++;
                continue;
            }
            i = n.Next;
        }
        for (int i = 0; i < 8; i++) sizes[i] = MathF.Abs((sum[i] + 2 * MathF.Atan2(y[i], x[i])) / (4 * MathF.PI) + turns[i]);
    }

    /// <summary>...at one spot.</summary>
    public float Fine(Vector3 p, float further) {
        Span<float> size = stackalloc float[1];
        Sizes([p], further, size);
        return size[0];
    }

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

    /// <summary>The winding number at p: 1 inside a skin wound outward, 0 outside, a part of it where the skin is open.</summary>
    public float Turns(Vector3 p) {
        var all = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(nodes);
        float sum = 0;
        // The near faces' half angles, added up as the turn of (x, y) and whole turns, for one arc tangent in all.
        float x = 1, y = 0;
        int turns = 0;
        for (int i = 0; i < all.Length;) {
            ref readonly var n = ref all[i];
            var offset = n.Center - p;
            float squared = offset.LengthSquared();
            if (squared > n.Reach) sum += Vector3.Dot(offset, n.Area) / (squared * MathF.Sqrt(squared));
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
        var all = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(nodes);
        float best = most * most;
        // The nearer half first; what waits is looked at again with the best found by then.
        Span<(int Node, float Bound)> wait = stackalloc (int, float)[128];
        int left = 0;
        if (all.Length > 0) wait[left++] = (0, Bound(0, p));
        while (left > 0) {
            var (i, bound) = wait[--left];
            if (bound >= best) continue;
            ref readonly var n = ref all[i];
            if (!n.Last && left + 2 <= wait.Length) {
                var (a, b) = ((i + 1, Bound(i + 1, p)), (all[i + 1].Next, Bound(all[i + 1].Next, p)));
                (wait[left], wait[left + 1]) = a.Item2 < b.Item2 ? (b, a) : (a, b);
                left += 2;
                continue;
            }
            for (int f = n.Start; f < n.End; f++) {
                float squared = Vector3.DistanceSquared(p, Posing.SkinMath.Closest(p, corners[3 * f], corners[3 * f + 1], corners[3 * f + 2], out _));
                if (squared < best && counts(names![f])) best = squared;
            }
        }
        return best < most * most ? MathF.Sqrt(best) : most;
    }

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
