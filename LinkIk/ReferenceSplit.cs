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

        // Every use of each undirected edge: the region of the face and the direction it runs. Two uses
        // in two regions make a cut edge; one use is a hole in the skin; three or more uses across
        // regions leave no well-defined cut, so every pair of those regions is invalid.
        Dictionary<(int, int), List<(int Region, int From, int To)>> uses = [];
        for (int r = 0; r < groups.Length; r++)
            foreach (var t in split.Faces[r]) {
                Use(r, t.A, t.B);
                Use(r, t.B, t.C);
                Use(r, t.C, t.A);
            }
        Dictionary<int, int> degree = [];
        SortedDictionary<(int, int), Dictionary<int, int>> next = [];
        SortedSet<(int, int)> invalid = [];
        foreach (var list in uses.Values) {
            if (list.Count > 2) {
                foreach (var a in list)
                    foreach (var b in list)
                        if (a.Region < b.Region) invalid.Add((a.Region, b.Region));
                continue;
            }
            if (list.Count != 2 || list[0].Region == list[1].Region) continue;
            var (own, other) = list[0].Region < list[1].Region ? (list[0], list[1]) : (list[1], list[0]);
            degree[own.From] = degree.GetValueOrDefault(own.From) + 1;
            degree[own.To] = degree.GetValueOrDefault(own.To) + 1;
            if (!next.TryGetValue((own.Region, other.Region), out var successor))
                next.Add((own.Region, other.Region), successor = []);
            // The owner's rim runs against its own boundary edges.
            successor[own.To] = own.From;
        }
        foreach (var (owner, neighbour) in next.Keys.Union(invalid).Order()) {
            var cap = new List<Triangle>();
            bool valid = !invalid.Contains((owner, neighbour)) && next.TryGetValue((owner, neighbour), out var successor) &&
                successor.Keys.All(v => degree[v] == 2) && Loops(body, successor, cap);
            split.Cuts.Add(new(owner, neighbour, cap, valid));
        }
        return split;

        void Use(int region, int from, int to) {
            var key = (Math.Min(from, to), Math.Max(from, to));
            if (!uses.TryGetValue(key, out var list)) uses.Add(key, list = []);
            list.Add((region, from, to));
        }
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
        // First the plane normal to the area vector: in it the loop's projected area is largest.
        // Then the coordinate plane that drops the largest component.
        double size = Math.Sqrt(twiceArea[0] * twiceArea[0] + twiceArea[1] * twiceArea[1] + twiceArea[2] * twiceArea[2]);
        if (!(size > 0) || double.IsInfinity(size)) return false;
        Span<double> n = [twiceArea[0] / size, twiceArea[1] / size, twiceArea[2] / size];
        int weakest = 0;
        for (int j = 1; j < 3; j++)
            if (Math.Abs(n[j]) < Math.Abs(n[weakest])) weakest = j;
        // e = n x unit(weakest), g = n x e; then e x g = n, so the loop runs counterclockwise in (e, g).
        Span<double> e = [0, 0, 0];
        int k1 = (weakest + 1) % 3, k2 = (weakest + 2) % 3;
        e[k1] = n[k2];
        e[k2] = -n[k1];
        double el = Math.Sqrt(e[k1] * e[k1] + e[k2] * e[k2]);
        e[k1] /= el;
        e[k2] /= el;
        Span<double> g = [n[1] * e[2] - n[2] * e[1], n[2] * e[0] - n[0] * e[2], n[0] * e[1] - n[1] * e[0]];
        var plane = new List<Corner>();
        foreach (int i in loop) {
            var p = body.Positions[i];
            plane.Add(new(i, p.X * e[0] + p.Y * e[1] + (double)p.Z * e[2], p.X * g[0] + p.Y * g[1] + (double)p.Z * g[2]));
        }
        var made = new List<Triangle>();
        if (Clip(plane, made)) {
            triangles.AddRange(made);
            return true;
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
        made.Clear();
        if (!Clip(polygon, made)) return false;
        triangles.AddRange(made);
        return true;
    }

    // Ear clipping of a counterclockwise projected loop, refused unless the projection is simple.
    static bool Clip(List<Corner> polygon, List<Triangle> triangles) {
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
