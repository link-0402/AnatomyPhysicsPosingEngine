using System.Numerics;

namespace LinkIk;

/// <summary>
/// An estimate of how often one piece's skin winds round a point in the rest pose, for the many points
/// <see cref="PointLayout"/> asks about. A group of faces seen from far enough counts as one flat patch.
/// Usually good to a few hundredths; <see cref="RigidSurface.WindingAt"/> settles the close calls.
/// </summary>
sealed class RestWinding {
    /// <summary>A result this close to a threshold is a close call.</summary>
    public const float Slack = .1f;
    /// <summary>A group counts as one patch from this many of its radii away.</summary>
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
    readonly List<Node> nodes = [];

    public RestWinding(BodyData body, int piece) {
        var faces = body.Faces(piece).ToArray();
        corners = new Vector3[faces.Length * 3];
        for (int i = 0; i < faces.Length; i++)
            (corners[3 * i], corners[3 * i + 1], corners[3 * i + 2]) =
                (body.Positions[faces[i].A], body.Positions[faces[i].B], body.Positions[faces[i].C]);
        if (faces.Length > 0) Build(0, faces.Length);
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
        node.Reach *= Far * Far;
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
    public float At(Vector3 p) {
        var all = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(nodes);
        float sum = 0;
        for (int i = 0; i < all.Length;) {
            ref readonly var n = ref all[i];
            var offset = n.Center - p;
            float squared = offset.LengthSquared();
            if (squared > n.Reach) sum += Vector3.Dot(offset, n.Area) / (squared * MathF.Sqrt(squared));
            else if (n.Last)
                for (int k = 3 * n.Start; k < 3 * n.End; k += 3) sum += Angle(corners[k] - p, corners[k + 1] - p, corners[k + 2] - p);
            else {
                i++;
                continue;
            }
            i = n.Next;
        }
        return MathF.Abs(sum) / (4 * MathF.PI);
    }

    static float Angle(Vector3 a, Vector3 b, Vector3 c) {
        float x = a.Length(), y = b.Length(), z = c.Length();
        return 2 * MathF.Atan2(Vector3.Dot(a, Vector3.Cross(b, c)),
            x * y * z + Vector3.Dot(a, b) * z + Vector3.Dot(b, c) * x + Vector3.Dot(c, a) * y);
    }
}
