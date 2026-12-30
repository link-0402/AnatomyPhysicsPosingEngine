using System.Numerics;

namespace Ape;

public sealed partial class RigidSurface {
    sealed partial class Obstacle {
        /// <summary>
        /// Signed distance to the union of the regions in play. Its boundary is their skin plus the
        /// caps of loops with exactly one side excluded. A point counts as inside only when the
        /// original unsplit solid agrees, so a cap that leaves the skin claims no air.
        /// Clipped reports that the value is only a lower bound: the centre is outside the body in
        /// play and the nearest part of its boundary is a cap, which may itself lie outside the skin.
        /// Near a hole of an open skin the side is ambiguous: the estimate then carries the whole
        /// interval [-d, d] for the distance d, which can still lose to a piece proven inside.
        /// </summary>
        public float Distance(Vector3 p, ulong mask, float threshold, bool useGrid, out float error, out Part part,
            out bool clipped) {
            clipped = false;
            if (useGrid && grids != null && TryGrids(p, mask, threshold, out float estimate, out error, out int region)) {
                part = Part(region);
                return estimate;
            }
            float result = Signed(p, mask, out int nearest, out clipped, out float spread);
            error = Roundoff + spread;
            part = Part(nearest);
            return result;
        }

        float Signed(Vector3 p, ulong mask, out int region, out bool clipped, out float spread) {
            clipped = false;
            spread = 0;
            float best = float.PositiveInfinity;
            int nearest = -1;
            Nearest(0, p, mask, Faces.InPlay, ref best, ref nearest);
            region = nearest < 0 ? -1 : RegionOf(layout.Segments[nearest], mask);
            if (nearest < 0) return float.PositiveInfinity;
            float distance = MathF.Sqrt(best);
            if (!layout.Solid) return distance;
            // A closed boundary winds nowhere outside its box; an open one can, near its rims.
            bool reach = layout.Open || top[0].Distance2(p) == 0;
            var play = reach ? Classify(p, mask, Faces.InPlay) : Side.Outside;
            if (play == Side.Inside) {
                if (mask == 0) return -distance;
                // Inside the regions in play and inside the original solid, the body in play ends
                // at whichever of the two surfaces is nearer. That depth is exact.
                // The boundary in play already holds the skin in play, so only the excluded skin
                // can be nearer.
                var whole = Classify(p, mask, Faces.Skin);
                if (whole == Side.Inside) return -MathF.Sqrt(SkinNearest(p, mask, best, Faces.Excluded));
                // Inside a region in play but outside the original solid: the cap has left the skin.
                // The distance to the original surface bounds the distance to the clipped union.
                clipped = true;
                float outer = MathF.Sqrt(SkinNearest(p, mask));
                if (whole == Side.Outside) return outer;
                return Span(-MathF.Sqrt(SkinNearest(p, mask, best, Faces.Excluded)), outer, out spread);
            }
            if (play == Side.Ambiguous) {
                // A hole is near. Inside, the depth is at most the distance; outside, the gap is at
                // least the distance, and with a region excluded only that lower end is sure.
                clipped = mask != 0;
                spread = distance;
                return 0;
            }
            // Outside the regions in play. Skin in play belongs to the clipped union, so when it is
            // the nearest surface the distance is exact.
            if (mask == 0 || layout.Segments[nearest].Pair < 0) return distance;
            // The nearest surface is a cap. Where it lies outside the skin it is no part of the body,
            // and the body is farther by an unknown amount. Neither surface can be nearer than this.
            clipped = true;
            var skin = reach ? Classify(p, mask, Faces.Skin) : Side.Outside;
            if (skin == Side.Inside) return distance;
            float far = MathF.Max(distance, MathF.Sqrt(SkinNearest(p, mask)));
            return skin == Side.Outside ? far : Span(distance, far, out spread);
        }

        static float Span(float low, float high, out float spread) {
            spread = (high - low) * .5f;
            return (low + high) * .5f;
        }

        enum Side { Outside, Inside, Ambiguous }

        // Rounding allowance on an open piece's winding number, and the largest far-field remainder
        // accepted for one rim's cone.
        const float WindingRoundoff = 1e-5f, FarError = 1e-3f;

        /// <summary>
        /// Inside when the winding number is at least 0.75 in magnitude, outside when at most 0.25,
        /// and ambiguous in between or when its bound reaches across a band edge.
        /// </summary>
        Side Classify(Vector3 p, ulong mask, Faces faces) {
            float w = MathF.Abs(Wind(p, mask, faces, out float bound));
            return w + bound <= .25f ? Side.Outside : w - bound >= .75f ? Side.Inside : Side.Ambiguous;
        }

        /// <summary>True when the centre, outside the piece's box, is provably outside the boundary in play.</summary>
        public bool Outside(Vector3 p, ulong mask) =>
            !layout.Open || Far(p, p) <= .2f || Classify(p, mask, Faces.InPlay) == Side.Outside;

        // Outside the box only the cones wind, and each cone triangle subtends at most its area over the
        // squared distance: a bound on |w|, for the boundary in play and the whole skin alike, at every
        // point of the segment from a to b if it misses the box.
        float Far(Vector3 a, Vector3 b) {
            var low = Vector3.Min(a, b);
            var high = Vector3.Max(a, b);
            if (!(Vector3.LessThanAny(top[0].High, low) || Vector3.GreaterThanAny(top[0].Low, high)))
                return float.PositiveInfinity;
            float sum = 0;
            for (int k = 0; k < cones.Length; k++) {
                ref readonly var cone = ref cones[k];
                float gap = Apart(cone.Apex, a, b) - cone.Radius;
                if (!(gap > 0)) return float.PositiveInfinity;
                sum += cone.Unsigned / (gap * gap);
            }
            return sum * 1.001f / (4 * MathF.PI);
        }

        /// <summary>
        /// The generalized winding number at p of the boundary in play, or of the original skin, within
        /// the returned bound. The cones from each rim's apex over its edges close the faces into a
        /// chain, whose +Z ray crossings count its winding number exactly. Subtracting the cones'
        /// own solid angle leaves the faces'. A closed skin has no rims, so this is its crossing count.
        /// </summary>
        float Wind(Vector3 p, ulong mask, Faces faces, out float bound) {
            bound = 0;
            // Outside the box no ray meets the closed chain an uncancelled number of times.
            bool inBox = top[0].Distance2(p) == 0;
            int count = inBox ? Winding(0, p, mask, faces) : 0;
            if (!layout.Open) return count;
            bound = WindingRoundoff;
            double angle = 0;
            var edges = layout.RimEdges;
            float margin = 1e-5f * MathF.Max(1, Reach(p));
            for (int k = 0; k < cones.Length; k++) {
                var rim = layout.Rims[k];
                bool all = faces == Faces.Skin || (rim.Regions & mask) == 0;
                if (!all && (rim.Regions & ~mask) == 0) continue;
                ref readonly var cone = ref cones[k];
                var offset = cone.Apex - p;
                float distance = offset.Length();
                if (all && distance > cone.Radius) {
                    // The dipole term. Over the cone the kernel (x - p) / |x - p|^3 changes by at most
                    // 2 r / (R - r)^3 per unit area, so the remainder is at most 2 a r / (4 pi (R - r)^3).
                    float gap = distance - cone.Radius;
                    float far = cone.Unsigned * cone.Radius / (2 * MathF.PI * gap * gap * gap);
                    if (far <= FarError) {
                        if (inBox && p.Z <= cone.High.Z + margin && p.X >= cone.Low.X - margin &&
                            p.X <= cone.High.X + margin && p.Y >= cone.Low.Y - margin && p.Y <= cone.High.Y + margin)
                            count += Cone(rim, p, cone.Apex, mask, all, false, ref angle);
                        angle += Vector3.Dot(offset, cone.Area) / (distance * distance * distance);
                        bound += far;
                        continue;
                    }
                }
                // Near the rim, every cone triangle exactly. Any apex closes the chain, so when the
                // centre lies on the cone (a flat rim seen edge on), lift the apex off it, inside the box.
                int crossings = Cone(rim, p, cone.Apex, mask, all, true, ref angle);
                if (crossings == int.MinValue && inBox) {
                    var lift = cone.Area.LengthSquared() > 0 ? Vector3.Normalize(cone.Area) : new(.36f, .48f, .8f);
                    var apex = Vector3.Clamp(cone.Apex + .5f * cone.Radius * lift, top[0].Low, top[0].High);
                    crossings = Cone(rim, p, apex, mask, all, true, ref angle);
                }
                if (crossings == int.MinValue) bound += 1;
                else if (inBox) count += crossings;
            }
            return (float)(count - angle / (4 * Math.PI));
        }

        /// <summary>
        /// Test aid: the directed edges of the chain the crossings count, faces and cones, in the posed
        /// points the crossings use, that do not cancel. Zero when the chain is closed.
        /// </summary>
        internal int OpenEdges(ulong mask, bool skin) {
            var faces = skin ? Faces.Skin : Faces.InPlay;
            Dictionary<(Vector3, Vector3), int> net = [];
            void Add(Vector3 a, Vector3 b, int n) {
                if (a == b) return;
                bool forward = a.X != b.X ? a.X < b.X : a.Y != b.Y ? a.Y < b.Y : a.Z < b.Z;
                var key = forward ? (a, b) : (b, a);
                net[key] = net.GetValueOrDefault(key) + (forward ? n : -n);
            }
            for (int g = 0; g < layout.Segments.Length; g++) {
                var s = layout.Segments[g];
                if (!Member(s, mask, faces)) continue;
                int sign = Sign(s, mask);
                foreach (var t in s.Faces) {
                    Vector3 a = World(g, t.A), b = World(g, t.B), c = World(g, t.C);
                    Add(a, b, sign);
                    Add(b, c, sign);
                    Add(c, a, sign);
                }
            }
            for (int k = 0; k < cones.Length; k++) {
                var rim = layout.Rims[k];
                bool all = faces == Faces.Skin || (rim.Regions & mask) == 0;
                if (!all && (rim.Regions & ~mask) == 0) continue;
                var apex = cones[k].Apex;
                for (int i = rim.Start; i < rim.Start + rim.Count; i++) {
                    var e = layout.RimEdges[i];
                    if (!all && (mask >> e.Region & 1) != 0) continue;
                    Vector3 to = rimWorld[e.To], from = rimWorld[e.From];
                    Add(apex, to, e.Weight);
                    Add(to, from, e.Weight);
                    Add(from, apex, e.Weight);
                }
            }
            return net.Count(e => e.Value != 0);
        }

        /// <summary>Test aid: Wind without any pruning, every face and every cone triangle counted; or,
        /// with angles set, the faces' own solid angles summed instead.</summary>
        internal float WindBrute(Vector3 p, ulong mask, bool skin, bool angles = false) {
            var faces = skin ? Faces.Skin : Faces.InPlay;
            if (angles) {
                double sum = 0;
                float flag = 0;
                for (int g = 0; g < layout.Segments.Length; g++) {
                    var s = layout.Segments[g];
                    if (!Member(s, mask, faces)) continue;
                    foreach (var t in s.Faces) sum += Sign(s, mask) * SolidAngle(p, World(g, t.A), World(g, t.B), World(g, t.C), ref flag);
                }
                return (float)(sum / (4 * Math.PI));
            }
            int count = 0;
            for (int g = 0; g < layout.Segments.Length; g++) {
                var s = layout.Segments[g];
                if (!Member(s, mask, faces)) continue;
                int sign = Sign(s, mask);
                foreach (var t in s.Faces) count += sign * Crossing(p, World(g, t.A), World(g, t.B), World(g, t.C));
            }
            double angle = 0;
            for (int k = 0; k < cones.Length; k++) {
                var rim = layout.Rims[k];
                bool all = faces == Faces.Skin || (rim.Regions & mask) == 0;
                if (!all && (rim.Regions & ~mask) == 0) continue;
                int crossings = Cone(rim, p, cones[k].Apex, mask, all, true, ref angle);
                if (crossings == int.MinValue) return float.NaN;
                count += crossings;
            }
            return (float)(count - angle / (4 * Math.PI));
        }

        // The +Z crossings of one rim's cone from apex, and with exact set its solid angle added to angle.
        // int.MinValue, adding nothing, when the centre lies within rounding of a cone triangle.
        int Cone(in Rim rim, Vector3 p, Vector3 apex, ulong mask, bool all, bool exact, ref double angle) {
            var edges = layout.RimEdges;
            int count = 0;
            double sum = 0;
            for (int i = rim.Start; i < rim.Start + rim.Count; i++) {
                var e = edges[i];
                if (!all && (mask >> e.Region & 1) != 0) continue;
                Vector3 to = rimWorld[e.To], from = rimWorld[e.From];
                count += e.Weight * Crossing(p, apex, to, from);
                if (!exact) continue;
                float flag = 0;
                sum += e.Weight * SolidAngle(p, apex, to, from, ref flag);
                if (flag != 0) return int.MinValue;
            }
            angle += sum;
            return count;
        }

        // The oriented solid angle of a triangle in double. On or within rounding of its plane
        // inside it, the angle and the ray crossing can disagree by a whole turn: say so.
        static double SolidAngle(Vector3 p, Vector3 a, Vector3 b, Vector3 c, ref float bound) {
            double ux = (double)a.X - p.X, uy = (double)a.Y - p.Y, uz = (double)a.Z - p.Z;
            double vx = (double)b.X - p.X, vy = (double)b.Y - p.Y, vz = (double)b.Z - p.Z;
            double wx = (double)c.X - p.X, wy = (double)c.Y - p.Y, wz = (double)c.Z - p.Z;
            double x = Math.Sqrt(ux * ux + uy * uy + uz * uz), y = Math.Sqrt(vx * vx + vy * vy + vz * vz),
                z = Math.Sqrt(wx * wx + wy * wy + wz * wz);
            double det = ux * (vy * wz - vz * wy) + uy * (vz * wx - vx * wz) + uz * (vx * wy - vy * wx);
            double den = x * y * z + (ux * vx + uy * vy + uz * vz) * z + (vx * wx + vy * wy + vz * wz) * x +
                (wx * ux + wy * uy + wz * uz) * y;
            if (Math.Abs(det) <= 1e-9 * x * y * z && den <= 0) bound += 1;
            return 2 * Math.Atan2(det, den);
        }

        /// <summary>
        /// Whether the side of every centre on the segment from a to b is the side at a: the winding
        /// number there stays within a quarter of an integer. Off the faces it changes by at most the
        /// segment length times the Biot-Savart bound of the rims, sum of weight * length / (4 pi d^2);
        /// across a face it jumps by an integer, where the distance is zero.
        /// </summary>
        public bool Steady(Vector3 a, Vector3 b, ulong mask) {
            if (!layout.Open || Far(a, b) <= .2f) return true;
            if (!Holds(Faces.InPlay)) return false;
            return mask == 0 || Holds(Faces.Skin);

            bool Holds(Faces faces) {
                float drift = Drift(a, b, mask, faces);
                return Margin(a, mask, faces) > drift || Margin(b, mask, faces) > drift;
            }
        }

        float Margin(Vector3 p, ulong mask, Faces faces) {
            float w = Wind(p, mask, faces, out float bound);
            return .25f - MathF.Abs(w - MathF.Round(w)) - bound;
        }

        float Drift(Vector3 a, Vector3 b, ulong mask, Faces faces) {
            float sum = 0, length = Vector3.Distance(a, b);
            var edges = layout.RimEdges;
            for (int k = 0; k < cones.Length; k++) {
                var rim = layout.Rims[k];
                bool all = faces == Faces.Skin || (rim.Regions & mask) == 0;
                if (!all && (rim.Regions & ~mask) == 0) continue;
                ref readonly var cone = ref cones[k];
                // The whole rim at its nearest possible distance, or edge by edge when that is coarse.
                // Outside the cone's ball w changes as minus the cone's own solid angle, whose kernel's
                // gradient is at most 2 / d^3 per unit area: often far tighter than the rim's length.
                float gap = Apart(cone.Apex, a, b) - cone.Radius;
                float whole = all && gap > 0 ? MathF.Min(cone.Length, 2 * cone.Unsigned / gap) / (gap * gap)
                    : float.PositiveInfinity;
                if (whole * length <= .1f) {
                    sum += whole;
                    continue;
                }
                float each = 0;
                for (int i = rim.Start; i < rim.Start + rim.Count && each < whole; i++) {
                    var e = edges[i];
                    if (!all && (mask >> e.Region & 1) != 0) continue;
                    Vector3 from = rimWorld[e.From], to = rimWorld[e.To];
                    float half = Vector3.Distance(from, to) * .5f;
                    float d = Apart((from + to) * .5f, a, b) - half;
                    each = d > 0 ? each + e.Weight * 2 * half / (d * d) : float.PositiveInfinity;
                }
                sum += MathF.Min(whole, each);
            }
            // Slack for rounding in the distances.
            return length * sum * 1.001f / (4 * MathF.PI);
        }

        // The distance from p to the segment from a to b.
        static float Apart(Vector3 p, Vector3 a, Vector3 b) {
            var ab = b - a;
            float squared = ab.LengthSquared();
            float t = squared > 0 ? Math.Clamp(Vector3.Dot(p - a, ab) / squared, 0, 1) : 0;
            return Vector3.Distance(p, a + t * ab);
        }

        public float SkinAt(Vector3 p, float most) => MathF.Sqrt(SkinNearest(p, 0, most * most));

        float SkinNearest(Vector3 p, ulong mask, float best = float.PositiveInfinity, Faces faces = Faces.Skin) {
            int unused = -1;
            Nearest(0, p, mask, faces, ref best, ref unused);
            return best;
        }

        // Which faces a search sees: the boundary in play, the whole original skin, or the skin of
        // the excluded regions alone.
        enum Faces { InPlay, Skin, Excluded }

        bool Member(Segment s, ulong mask, Faces faces) {
            if (s.Region >= 0)
                return faces == Faces.Skin || (mask >> s.Region & 1) == (faces == Faces.Excluded ? 1UL : 0UL);
            if (faces != Faces.InPlay) return false;
            var pair = layout.Pairs[s.Pair];
            return (((mask >> pair.Owner) ^ (mask >> pair.Neighbour)) & 1) != 0;
        }

        // A cap faces its owner's outside, which is the inside of an excluded owner's neighbour.
        int Sign(Segment s, ulong mask) => s.Region >= 0 || (mask >> layout.Pairs[s.Pair].Owner & 1) == 0 ? 1 : -1;

        int RegionOf(Segment s, ulong mask) => s.Region >= 0 ? s.Region :
            (mask >> layout.Pairs[s.Pair].Owner & 1) == 0 ? layout.Pairs[s.Pair].Owner : layout.Pairs[s.Pair].Neighbour;

        void Nearest(int id, Vector3 p, ulong mask, Faces faces, ref float best, ref int nearest) {
            ref readonly var n = ref top[id];
            if (n.Count == 0) {
                int left = n.Start, right = left + 1;
                float dl = top[left].Distance2(p), dr = top[right].Distance2(p);
                if (dr < dl) (left, right, dl, dr) = (right, left, dr, dl);
                if (dl < best) Nearest(left, p, mask, faces, ref best, ref nearest);
                if (dr < best) Nearest(right, p, mask, faces, ref best, ref nearest);
                return;
            }
            int g = n.Start;
            if (!Member(layout.Segments[g], mask, faces)) return;
            ref readonly var st = ref states[g];
            float s2 = st.Scale * st.Scale;
            float local = best / s2, before = local;
            Search(g, 0, Vector3.Transform(p, st.Inverse), st.Delta, ref local);
            if (local < before) (best, nearest) = (local * s2, g);
        }

        void Search(int g, int id, Vector3 q, float grow, ref float best) {
            var nodes = states[g].Mode == Mode.Explicit ? posed[g] : layout.Segments[g].Nodes;
            ref readonly var n = ref nodes[id];
            if (n.Count == 0) {
                int left = n.Start, right = left + 1;
                float dl = nodes[left].Distance2(q, grow), dr = nodes[right].Distance2(q, grow);
                if (dr < dl) (left, right, dl, dr) = (right, left, dr, dl);
                if (dl < best) Search(g, left, q, grow, ref best);
                if (dr < best) Search(g, right, q, grow, ref best);
                return;
            }
            var faces = layout.Segments[g].Faces;
            for (int i = n.Start; i < n.Start + n.Count; i++) {
                var t = faces[i];
                best = MathF.Min(best, DistanceSquared(q, Vertex(g, t.A), Vertex(g, t.B), Vertex(g, t.C)));
            }
        }

        /// <summary>A vertex in its group's frame, blended on demand.</summary>
        Vector3 Vertex(int g, int v) {
            var mode = states[g].Mode;
            if (mode == Mode.Explicit) return points[g][v];
            var s = layout.Segments[g];
            var rest = s.Rest[v];
            if (mode == Mode.Rigid) return rest;
            var p = rest;
            int count = s.Slots.Length;
            for (int k = 0; k < count; k++) {
                float w = s.Weights[v * count + k];
                int j = s.Slots[k];
                if (w == 0 || same[j]) continue;
                p += w * (Vector3.Transform(rest, relative[j]) - rest);
            }
            return p;
        }

        /// <summary>The skinned world position every group computes identically, so that a +Z ray
        /// sees one watertight surface across groups.</summary>
        Vector3 World(int g, int v) =>
            states[g].Mode == Mode.Explicit ? points[g][v] : pose.Blend(layout.Segments[g].Vertices[v]);

        int Winding(int id, Vector3 p, ulong mask, Faces faces) {
            ref readonly var n = ref top[id];
            // A ray along a group boundary must reach both groups, whose boxes and the point carry
            // rounding in proportion to the size of the coordinates.
            float margin = 1e-5f * MathF.Max(1, MathF.Max(Reach(n.Low), MathF.Max(Reach(n.High), Reach(p))));
            if (n.High.Z + margin < p.Z || p.Y < n.Low.Y - margin || p.Y > n.High.Y + margin ||
                p.X < n.Low.X - margin || p.X > n.High.X + margin) return 0;
            if (n.Count == 0) return Winding(n.Start, p, mask, faces) + Winding(n.Start + 1, p, mask, faces);
            int g = n.Start;
            var s = layout.Segments[g];
            if (!Member(s, mask, faces)) return 0;
            ref readonly var st = ref states[g];
            var q = Vector3.Transform(p, st.Inverse);
            var direction = Vector3.TransformNormal(Vector3.UnitZ, st.Inverse);
            // The same slack in the group's own frame, whose lengths are world lengths over its scale.
            return Sign(s, mask) * Crossings(g, 0, p, q, direction, st.Delta + MathF.Max(1e-5f, margin / st.Scale));
        }

        static float Reach(Vector3 v) => MathF.Max(MathF.Abs(v.X), MathF.Max(MathF.Abs(v.Y), MathF.Abs(v.Z)));

        int Crossings(int g, int id, Vector3 p, Vector3 q, Vector3 direction, float grow) {
            var nodes = states[g].Mode == Mode.Explicit ? posed[g] : layout.Segments[g].Nodes;
            ref readonly var n = ref nodes[id];
            if (!Hits(n, q, direction, grow)) return 0;
            if (n.Count == 0)
                return Crossings(g, n.Start, p, q, direction, grow) + Crossings(g, n.Start + 1, p, q, direction, grow);
            var faces = layout.Segments[g].Faces;
            int count = 0;
            for (int i = n.Start; i < n.Start + n.Count; i++) {
                var t = faces[i];
                count += Crossing(p, World(g, t.A), World(g, t.B), World(g, t.C));
            }
            return count;
        }

        // Does the ray q + t d, t >= 0, meet the grown box?
        static bool Hits(in Node n, Vector3 q, Vector3 d, float grow) {
            var low = n.Low - new Vector3(grow);
            var high = n.High + new Vector3(grow);
            float near = 0, far = float.PositiveInfinity;
            for (int axis = 0; axis < 3; axis++) {
                float o = q[axis], step = d[axis];
                if (MathF.Abs(step) < 1e-12f) {
                    if (o < low[axis] || o > high[axis]) return false;
                    continue;
                }
                float a = (low[axis] - o) / step, b = (high[axis] - o) / step;
                if (a > b) (a, b) = (b, a);
                near = MathF.Max(near, a);
                far = MathF.Min(far, b);
                if (near > far) return false;
            }
            return true;
        }

        // Outside every region in play, the distance to their union is the least region distance.
        // Each region's grid holds its closed solid with all its caps, so it can only prove outside.
        bool TryGrids(Vector3 p, ulong mask, float threshold, out float estimate, out float error, out int region) {
            float low = float.PositiveInfinity, high = float.PositiveInfinity, middle = float.PositiveInfinity;
            estimate = error = 0;
            region = -1;
            int found = -1;
            // Regions whose box holds the point first, then the others from the nearest box out. A
            // region whose box is no nearer than the best upper bound cannot change the answer.
            ulong done = mask;
            for (int r = 0; r < fields.Length; r++)
                if ((done >> r & 1) == 0 && regionBoxes[r].Distance2(p) == 0) {
                    done |= 1UL << r;
                    if (!Bound(r)) return false;
                }
            while (true) {
                int next = -1;
                float nearest = float.PositiveInfinity;
                for (int r = 0; r < fields.Length; r++) {
                    if ((done >> r & 1) != 0) continue;
                    float box = regionBoxes[r].Distance2(p);
                    if (box < nearest) (nearest, next) = (box, r);
                }
                if (next < 0 || nearest >= high * high) break;
                done |= 1UL << next;
                if (!Bound(next)) return false;
            }
            region = found;
            if (found < 0) return false;
            estimate = (low + high) * .5f;
            error = (high - low) * .5f + Roundoff;
            // With a region excluded a grid's cap may lie outside the skin, so only the lower bound
            // holds for the body in play: accept the clear side alone.
            return mask == 0 ? MathF.Abs(estimate - threshold) > error : estimate - threshold > error;

            bool Bound(int r) {
                ref readonly var f = ref fields[r];
                var grid = grids![r];
                if (grid == null || !f.Valid ||
                    !grid.TryGet(Vector3.Transform(p, f.Inverse), f.Scale, moved[r], f.Moved, f.Union, out float a, out float b))
                    return false;
                a *= f.Scale;
                b *= f.Scale;
                if (!(a > 0)) return false;
                low = MathF.Min(low, a);
                high = MathF.Min(high, b);
                if ((a + b) * .5f < middle) (middle, found) = ((a + b) * .5f, r);
                return true;
            }
        }
    }
}

