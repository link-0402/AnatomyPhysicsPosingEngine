namespace LinkIk;

// Reconstruct each region and every cut's cap directly from the input faces, written apart
// from the live split. Any discrepancy should show when comparing the two measurements.
internal static class ReferenceSplit {
    internal sealed record Cut(int Owner, int Neighbour, List<Triangle> Cap, bool Valid);
    internal sealed record Split(int[] Ids, List<Triangle>[] Faces, List<Cut> Cuts);

    public static Split Build(BodyData body, int piece) {
        int Bone(int vertex) {
            var weights = body.Weights(vertex);
            int best = 0;
            for (int i = 1; i < weights.Length; i++)
                if (weights[i].Weight > weights[best].Weight) best = i;
            return weights[best].Bone;
        }

        int Region(Triangle t) {
            int b = Bone(t.B);
            return body.BoneRegions[b == Bone(t.C) ? b : Bone(t.A)];
        }

        var groups = body.Faces(piece).ToArray().GroupBy(Region).OrderBy(g => g.Key).ToArray();
        var split = new Split(groups.Select(g => g.Key).ToArray(), groups.Select(g => g.ToList()).ToArray(), []);
        if (groups.Length < 2 || body.Pieces[piece].Mode == PieceMode.Barrier || !body.Reliable(piece)) return split;

        // Which region owns each directed edge. A cut edge has its twin in another region.
        Dictionary<(int From, int To), int> side = [];
        for (int r = 0; r < groups.Length; r++)
            foreach (var t in split.Faces[r]) {
                side[(t.A, t.B)] = r;
                side[(t.B, t.C)] = r;
                side[(t.C, t.A)] = r;
            }
        Dictionary<int, int> degree = [];
        SortedDictionary<(int, int), Dictionary<int, int>> next = [];
        foreach (var ((from, to), r) in side) {
            int other = side[(to, from)];
            if (other <= r) continue;
            degree[from] = degree.GetValueOrDefault(from) + 1;
            degree[to] = degree.GetValueOrDefault(to) + 1;
            if (!next.TryGetValue((r, other), out var successor)) next.Add((r, other), successor = []);
            // The owner's rim runs against its own boundary edges.
            successor[to] = from;
        }
        foreach (var ((owner, neighbour), successor) in next) {
            var cap = new List<Triangle>();
            bool valid = successor.Keys.All(v => degree[v] == 2) && Loops(body, successor, cap);
            split.Cuts.Add(new(owner, neighbour, cap, valid));
        }
        return split;
    }

    static bool Loops(BodyData body, Dictionary<int, int> successor, List<Triangle> cap) {
        successor = new(successor);
        while (successor.Count != 0) {
            var loop = new List<int>();
            int first = successor.Keys.First(), current = first;
            do {
                loop.Add(current);
                if (!successor.Remove(current, out int next)) return false;
                current = next;
            } while (current != first);
            if (loop.Count < 3 || !Triangulate(body, loop, cap)) return false;
        }
        return true;
    }

    readonly record struct Corner(int Index, double U, double V) {
        public double Distance2(Corner b) => (U - b.U) * (U - b.U) + (V - b.V) * (V - b.V);
    }

    // Orientation from the corners in index order, negated for an odd permutation. Reordering
    // the same corners can then never change the sign through rounding.
    static double Side(Corner a, Corner b, Corner p) {
        Span<Corner> c = [a, b, p];
        int swaps = 0;
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 2 - i; j++)
                if (c[j].Index > c[j + 1].Index) {
                    (c[j], c[j + 1]) = (c[j + 1], c[j]);
                    swaps++;
                }
        double side = (c[1].U - c[0].U) * (c[2].V - c[0].V) - (c[1].V - c[0].V) * (c[2].U - c[0].U);
        return swaps % 2 == 0 ? side : -side;
    }

    static bool Intersect(Corner a, Corner b, Corner c, Corner d) {
        static bool Overlap(double a, double b, double c, double d) =>
            Math.Max(a, b) >= Math.Min(c, d) && Math.Max(c, d) >= Math.Min(a, b);
        return Overlap(a.U, b.U, c.U, d.U) && Overlap(a.V, b.V, c.V, d.V)
            && Side(a, b, c) * Side(a, b, d) <= 0 && Side(c, d, a) * Side(c, d, b) <= 0;
    }

    static bool Triangulate(BodyData body, List<int> loop, List<Triangle> triangles) {
        // Pick the projection with the largest signed area magnitude in rest space.
        Span<double> twiceArea = stackalloc double[3];
        for (int axis = 0; axis < 3; axis++) {
            int u = (axis + 1) % 3, v = (axis + 2) % 3;
            var prev = body.Positions[loop[^1]];
            double sum = 0;
            foreach (int i in loop) {
                var p = body.Positions[i];
                sum += (double)prev[u] * p[v] - (double)prev[v] * p[u];
                prev = p;
            }
            twiceArea[axis] = sum;
        }
        int drop = 0;
        for (int j = 1; j < 3; j++)
            if (Math.Abs(twiceArea[j]) > Math.Abs(twiceArea[drop])) drop = j;
        int sign = Math.Sign(twiceArea[drop]);
        if (sign == 0) return false;
        var polygon = new List<Corner>();
        foreach (int i in loop) {
            var p = body.Positions[i];
            polygon.Add(new(i, p[(drop + 1) % 3], sign * p[(drop + 2) % 3]));
        }

        for (int i = 0; i < polygon.Count; i++) {
            int next = (i + 1) % polygon.Count;
            if (polygon[i].Distance2(polygon[next]) == 0) return false;
            for (int j = i + 2; j < polygon.Count; j++) {
                int last = (j + 1) % polygon.Count;
                if (last != i && Intersect(polygon[i], polygon[next], polygon[j], polygon[last])) return false;
            }
        }

        // Choose by projected diagonal length and vertex index, so the cap depends
        // only on the loop. Reusing the rim indices makes the cap follow the skinned rim.
        while (polygon.Count >= 3) {
            int tip = -1;
            double best = double.PositiveInfinity;
            int count = polygon.Count;
            for (int i = 0; i < count; i++) {
                var a = polygon[(i + count - 1) % count];
                var b = polygon[i];
                var c = polygon[(i + 1) % count];
                double cost = a.Distance2(c);
                if (Side(a, b, c) <= 0 || cost > best || (cost == best && b.Index >= polygon[tip].Index)) continue;
                if (polygon.Exists(p => p.Index != a.Index && p.Index != b.Index && p.Index != c.Index &&
                    Side(a, b, p) >= 0 && Side(b, c, p) >= 0 && Side(c, a, p) >= 0)) continue;
                best = cost;
                tip = i;
            }
            if (tip < 0) return false;
            triangles.Add(new(polygon[(tip + count - 1) % count].Index, polygon[tip].Index,
                polygon[(tip + 1) % count].Index));
            polygon.RemoveAt(tip);
        }
        return true;
    }
}
