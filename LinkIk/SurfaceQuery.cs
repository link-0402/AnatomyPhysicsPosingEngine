using System.Numerics;

namespace LinkIk;

public sealed partial class RigidSurface {
    sealed partial class Obstacle {
        /// <summary>
        /// Signed distance to the union of the regions in play. Its boundary is their skin plus the
        /// caps of loops with exactly one side excluded. A point counts as inside only when the
        /// original unsplit solid agrees, so a cap that leaves the skin claims no air.
        /// Clipped reports that the value is only a lower bound: the centre is outside the body in
        /// play and the nearest part of its boundary is a cap, which may itself lie outside the skin.
        /// </summary>
        public float Distance(Vector3 p, ulong mask, float threshold, bool useGrid, out float error, out Part part,
            out bool clipped) {
            clipped = false;
            if (useGrid && grids != null && TryGrids(p, mask, threshold, out float estimate, out error, out int region)) {
                part = Part(region);
                return estimate;
            }
            error = Roundoff;
            float result = Signed(p, mask, out int nearest, out clipped);
            part = Part(nearest);
            return result;
        }

        float Signed(Vector3 p, ulong mask, out int region, out bool clipped) {
            clipped = false;
            float best = float.PositiveInfinity;
            int nearest = -1;
            Nearest(0, p, mask, Faces.InPlay, ref best, ref nearest);
            region = nearest < 0 ? -1 : RegionOf(layout.Segments[nearest], mask);
            if (nearest < 0) return float.PositiveInfinity;
            float distance = MathF.Sqrt(best);
            if (layout.Solid && top[0].Distance2(p) == 0 && Winding(0, p, mask, Faces.InPlay) != 0) {
                if (mask == 0) return -distance;
                // Inside the regions in play and inside the original solid, the body in play ends
                // at whichever of the two surfaces is nearer. That depth is exact.
                // The boundary in play already holds the skin in play, so only the excluded skin
                // can be nearer.
                if (Winding(0, p, mask, Faces.Skin) != 0)
                    return -MathF.Sqrt(SkinNearest(p, mask, best, Faces.Excluded));
                // Inside a region in play but outside the original solid: the cap has left the skin.
                // The distance to the original surface bounds the distance to the clipped union.
                clipped = true;
                return MathF.Sqrt(SkinNearest(p, mask));
            }
            // Outside the regions in play. Skin in play belongs to the clipped union, so when it is
            // the nearest surface the distance is exact.
            if (mask == 0 || layout.Segments[nearest].Pair < 0 || !layout.Solid) return distance;
            // The nearest surface is a cap. Where it lies outside the skin it is no part of the body,
            // and the body is farther by an unknown amount. Neither surface can be nearer than this.
            clipped = true;
            if (top[0].Distance2(p) == 0 && Winding(0, p, mask, Faces.Skin) != 0) return distance;
            return MathF.Max(distance, MathF.Sqrt(SkinNearest(p, mask)));
        }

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

