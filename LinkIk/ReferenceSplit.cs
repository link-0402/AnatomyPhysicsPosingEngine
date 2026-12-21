namespace LinkIk;

// Reconstruct each region directly from the input faces. Any discrepancy with the
// live provider's cuts should be visible when comparing the two measurements.
internal static class ReferenceSplit {
    internal readonly record struct Patch(int Region, List<Triangle> Faces, bool Reliable);

    public static IEnumerable<Patch> Build(BodyData body, int piece) {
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

        var groups = body.Faces(piece).ToArray().GroupBy(Region).ToArray();
        if (groups.Length == 0) return [new Patch(0, [], false)];
        bool split = groups.Length > 1 && body.Pieces[piece].Mode != PieceMode.Barrier;
        bool reliable = body.Reliable(piece) && (!split || SimpleCuts(groups));
        var patches = new List<Patch>();
        foreach (var group in groups) {
            var triangles = group.ToList();
            bool valid = reliable && (!split || Close(body, triangles));
            patches.Add(new Patch(group.Key, triangles, valid));
        }
        return patches;
    }

    static bool SimpleCuts(IGrouping<int, Triangle>[] groups) {
        Dictionary<(int, int), int> owner = [];
        Dictionary<int, int> degree = [];
        foreach (var group in groups)
            foreach (var t in group) {
                Pair(t.A, t.B, group.Key);
                Pair(t.B, t.C, group.Key);
                Pair(t.C, t.A, group.Key);
            }
        return owner.Count == 0 && degree.Values.All(d => d == 2);

        void Pair(int from, int to, int region) {
            if (!owner.Remove((to, from), out int other)) owner.Add((from, to), region);
            else if (other != region) {
                degree[from] = degree.GetValueOrDefault(from) + 1;
                degree[to] = degree.GetValueOrDefault(to) + 1;
            }
        }
    }

    static bool Close(BodyData body, List<Triangle> triangles) {
        // Opposite half-edges cancel. A remaining half-edge belongs to the cut.
        HashSet<(int From, int To)> edges = [];
        bool Add(int from, int to) => edges.Remove((to, from)) || edges.Add((from, to));
        foreach (var t in triangles)
            if (!Add(t.A, t.B) || !Add(t.B, t.C) || !Add(t.C, t.A)) return false;

        Dictionary<int, int> successor = [];
        HashSet<int> incoming = [];
        foreach (var edge in edges)
            if (!successor.TryAdd(edge.To, edge.From) || !incoming.Add(edge.From)) return false;

        while (successor.Count != 0) {
            var loop = new List<int>();
            int first = successor.Keys.First(), current = first;
            do {
                loop.Add(current);
                if (!successor.Remove(current, out int next)) return false;
                current = next;
            } while (current != first);
            if (loop.Count < 3 || !Triangulate(body, loop, triangles)) return false;
        }
        // A cap diagonal cannot reuse an interior skin edge. Verify half-edge
        // uniqueness after filling all loops, including the new triangles.
        edges.Clear();
        foreach (var t in triangles)
            if (!edges.Add((t.A, t.B)) || !edges.Add((t.B, t.C)) || !edges.Add((t.C, t.A))) return false;
        return true;
    }

    readonly record struct Corner(int Index, double U, double V) {
        public double Side(Corner b, Corner p) => (b.U - U) * (p.V - V) - (b.V - V) * (p.U - U);
        public double Distance2(Corner b) => (U - b.U) * (U - b.U) + (V - b.V) * (V - b.V);
    }

    static bool Intersect(Corner a, Corner b, Corner c, Corner d) {
        static bool Overlap(double a, double b, double c, double d) =>
            Math.Max(a, b) >= Math.Min(c, d) && Math.Max(c, d) >= Math.Min(a, b);
        return Overlap(a.U, b.U, c.U, d.U) && Overlap(a.V, b.V, c.V, d.V)
            && a.Side(b, c) * a.Side(b, d) <= 0 && c.Side(d, a) * c.Side(d, b) <= 0;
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

        // Choose by projected diagonal length and vertex index on both sides
        // of a cut. Reusing the rim indices makes the cap follow the skinned rim.
        while (polygon.Count >= 3) {
            int tip = -1;
            double best = double.PositiveInfinity;
            int count = polygon.Count;
            for (int i = 0; i < count; i++) {
                var a = polygon[(i + count - 1) % count];
                var b = polygon[i];
                var c = polygon[(i + 1) % count];
                double cost = a.Distance2(c);
                if (a.Side(b, c) <= 0 || cost > best || (cost == best && b.Index >= polygon[tip].Index)) continue;
                if (polygon.Exists(p => p.Index != a.Index && p.Index != b.Index && p.Index != c.Index &&
                    a.Side(b, p) >= 0 && b.Side(c, p) >= 0 && c.Side(a, p) >= 0)) continue;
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
