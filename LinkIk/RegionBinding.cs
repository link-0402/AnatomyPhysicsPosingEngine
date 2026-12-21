using System.Numerics;

namespace LinkIk;

public sealed partial class RigidSurface {
    // Rigid: every bone of the group has the main bone's transform, so rest positions are exact.
    // Lazy: vertices are blended when a query reaches them, and boxes grow by Delta.
    // Explicit: posed in world metres at bind, for a distorting main bone or a blend that could fold.
    enum Mode : byte { Rigid, Lazy, Explicit }

    struct State {
        public Matrix4x4 Inverse; // world to the group's frame
        public float Scale, Delta; // world metres per frame unit; largest blend drift in frame units
        public Mode Mode;
    }

    // The cone from one rim's apex over its edges, in world metres. With the faces it forms a closed
    // chain. Area is its area vector, Unsigned its area, Length the weighted length of the rim.
    struct Cone {
        public Vector3 Apex, Area, Low, High;
        public float Radius, Unsigned, Length;
    }

    // A region's grid frame and the swept boxes of its groups that moved relative to it.
    struct Field {
        public bool Valid;
        public Matrix4x4 Inverse;
        public float Scale;
        public int Moved;
        public Node Union;
    }

    sealed partial class Obstacle {
        readonly BodyPose pose;
        readonly Layout layout;
        readonly int actor, piece;
        readonly Matrix4x4[] inverse, relative;
        readonly float[] scale, stretch;
        readonly bool[] similar, same, capBroken;
        readonly State[] states;
        readonly Vector3[][] points;
        readonly Node[][] posed;
        readonly Node[] top, boxes, regionBoxes;
        readonly DistanceGrid?[]? grids;
        readonly Field[] fields = [];
        readonly Node[][] moved = [];
        // Per main bone, its map into the principal bone's frame of the region being bound.
        readonly Matrix4x4[] toPrincipal = [];
        readonly int[] mapped = [];
        // Rim points in world metres, skinned exactly like the faces, and one cone per rim.
        readonly Vector3[] rimWorld;
        readonly Cone[] cones;
        ulong skipped, broken;
        bool reliable;

        public Obstacle(BodyPose pose, int piece, Layout layout, bool useGrid) {
            this.pose = pose;
            this.layout = layout;
            this.piece = piece;
            actor = pose.Actor;
            inverse = new Matrix4x4[layout.Mains.Length];
            scale = new float[layout.Mains.Length];
            similar = new bool[layout.Mains.Length];
            relative = new Matrix4x4[layout.Links.Length];
            stretch = new float[layout.Links.Length];
            same = new bool[layout.Links.Length];
            capBroken = new bool[layout.Pairs.Length];
            var segments = layout.Segments;
            states = new State[segments.Length];
            points = segments.Select(s => new Vector3[s.Rest.Length]).ToArray();
            posed = segments.Select(s => (Node[])s.Nodes.Clone()).ToArray();
            top = (Node[])layout.Top.Clone();
            boxes = new Node[segments.Length];
            regionBoxes = new Node[layout.Ids.Length];
            rimWorld = new Vector3[layout.RimVertices.Length];
            cones = new Cone[layout.Rims.Length];
            if (!useGrid) return;
            grids = Enumerable.Range(0, layout.Ids.Length).Select(layout.Grid).ToArray();
            fields = new Field[layout.Ids.Length];
            moved = layout.Solids.Select(s => new Node[s.Length]).ToArray();
            toPrincipal = new Matrix4x4[layout.Mains.Length];
            mapped = new int[layout.Mains.Length];
        }

        public ulong Excluded(ReadOnlySpan<Part> exclude) {
            ulong mask = 0;
            if (exclude.IsEmpty) return 0;
            for (int r = 0; r < layout.Ids.Length && r < 64; r++)
                if (exclude.Contains(new Part(actor, piece, layout.Ids[r]))) mask |= 1UL << r;
            return mask;
        }

        public Readiness Prepare(ReadOnlySpan<Part> exclude, out ulong mask) {
            mask = Excluded(exclude);
            // The mask holds 64 regions. Past that a piece is in play unless every region is named.
            if (layout.Ids.Length > 64) {
                foreach (int id in layout.Ids)
                    if (!exclude.Contains(new Part(actor, piece, id))) return Readiness.Unknown;
                return Readiness.Ineligible;
            }
            if ((mask & layout.All) == layout.All) return Readiness.Ineligible;
            if ((skipped & ~mask) != 0) return Readiness.Unavailable;
            if (!reliable || (broken & ~mask) != 0) return Readiness.Unknown;
            // A cap counts only between a region in play and an excluded one.
            for (int p = 0; p < layout.Pairs.Length; p++) {
                var pair = layout.Pairs[p];
                if ((((mask >> pair.Owner) ^ (mask >> pair.Neighbour)) & 1) != 0 && (!pair.Valid || capBroken[p]))
                    return Readiness.Unknown;
            }
            return Readiness.Ready;
        }

        public float Lower(Vector3 p) => top[0].Distance2(p);

        public int ExplicitGroups => states.Count(s => s.Mode == Mode.Explicit);
        public bool Open => layout.Open;
        public int Groups => states.Length;
        public int RimPoints => rimWorld.Length;
        public bool Is(int actor, int piece) => this.actor == actor && this.piece == piece;
        public float WindingAt(Vector3 p, ulong mask, bool skin, out float bound) =>
            Wind(p, mask, skin ? Faces.Skin : Faces.InPlay, out bound);

        Part Part(int region) => new(actor, piece, region < 0 ? 0 : layout.Ids[region]);

        public void Bind(ulong skip) {
            skipped = skip;
            reliable = layout.Reliable;
            broken = 0;
            Array.Clear(capBroken);
            var skin = pose.Skin;
            for (int i = 0; i < layout.Mains.Length; i++) {
                var m = skin[layout.Mains[i]];
                similar[i] = Similar(m, out scale[i]) && Invert(m, out inverse[i]);
            }
            for (int j = 0; j < relative.Length; j++) {
                var (main, bone) = layout.Links[j];
                same[j] = skin[bone] == skin[layout.Mains[main]];
                if (same[j] || !similar[main]) continue;
                relative[j] = skin[bone] * inverse[main];
                stretch[j] = Stretch(relative[j]);
            }

            var segments = layout.Segments;
            for (int g = 0; g < segments.Length; g++) {
                var s = segments[g];
                ref var st = ref states[g];
                bool skipping = s.Region >= 0 ? (skip >> s.Region & 1) != 0 :
                    (skip >> layout.Pairs[s.Pair].Owner & 1) != 0 && (skip >> layout.Pairs[s.Pair].Neighbour & 1) != 0;
                st.Mode = Mode.Explicit;
                if (similar[s.MainIndex]) {
                    float delta = 0, risk = 0, worst = 0;
                    bool rigid = true;
                    for (int k = 0; k < s.Slots.Length; k++) {
                        int j = s.Slots[k];
                        if (same[j]) continue;
                        rigid = false;
                        risk += s.Most[k] * stretch[j];
                        worst = MathF.Max(worst, stretch[j]);
                        delta += s.Most[k] * Drift(relative[j], s.Center, s.Half);
                    }
                    // A blend of maps all within distance one of the identity cannot fold.
                    // Beyond that, pose explicitly so that collapsed faces are caught. Per vertex the
                    // blend is also within the other bones' total weight times the largest stretch.
                    risk = MathF.Min(risk, s.Off * worst);
                    if (rigid || risk < 1 || skipping) {
                        st.Mode = rigid ? Mode.Rigid : Mode.Lazy;
                        st.Inverse = inverse[s.MainIndex];
                        st.Scale = scale[s.MainIndex];
                        st.Delta = rigid ? 0 : delta;
                        boxes[g] = Box(s.Center, s.Half + new Vector3(st.Delta), skin[s.Main]);
                    }
                }
                if (st.Mode != Mode.Explicit) continue;
                st.Inverse = Matrix4x4.Identity;
                st.Scale = 1;
                st.Delta = 0;
                if (!Pose(g)) {
                    if (s.Region >= 0) broken |= 1UL << s.Region;
                    else capBroken[s.Pair] = true;
                }
                boxes[g] = posed[g][0];
            }
            if (layout.Open) BindRims();

            for (int id = top.Length - 1; id >= 0; id--) {
                ref var n = ref top[id];
                if (n.Count != 0) (n.Low, n.High) = (boxes[n.Start].Low, boxes[n.Start].High);
                else n.Enclose(top[n.Start], top[n.Start + 1]);
            }
            for (int r = 0; r < regionBoxes.Length; r++) {
                ref var box = ref regionBoxes[r];
                box.Low = new(float.PositiveInfinity);
                box.High = new(float.NegativeInfinity);
                foreach (var (g, _) in layout.Solids[r]) box.Enclose(box, boxes[g]);
            }
            if (grids != null) BindFields(skin);
        }

        void BindFields(ReadOnlySpan<Matrix4x4> skin) {
            Array.Clear(mapped);
            for (int r = 0; r < fields.Length; r++) {
                ref var f = ref fields[r];
                int main = layout.Principal[r];
                f.Valid = grids![r] != null && similar[main];
                if (!f.Valid) continue;
                f.Inverse = inverse[main];
                f.Scale = scale[main];
                f.Moved = 0;
                f.Union.Low = new(float.PositiveInfinity);
                f.Union.High = new(float.NegativeInfinity);
                var principal = skin[layout.Mains[main]];
                foreach (var (g, _) in layout.Solids[r]) {
                    var s = layout.Segments[g];
                    bool still = states[g].Mode != Mode.Explicit && skin[s.Main] == principal;
                    for (int k = 0; still && k < s.SlotBones.Length; k++) still = skin[s.SlotBones[k]] == principal;
                    if (still) continue;
                    // A face moving linearly from rest stays within its rest and posed boxes.
                    Node box;
                    if (states[g].Mode == Mode.Explicit)
                        box = Box((boxes[g].Low + boxes[g].High) * .5f, (boxes[g].High - boxes[g].Low) * .5f, f.Inverse);
                    else {
                        // Once per main bone and region.
                        int m = s.MainIndex;
                        if (mapped[m] != r + 1) {
                            toPrincipal[m] = skin[s.Main] * f.Inverse;
                            mapped[m] = r + 1;
                        }
                        box = Box(s.Center, s.Half + new Vector3(states[g].Delta), toPrincipal[m]);
                    }
                    box.Low = Vector3.Min(box.Low, s.Nodes[0].Low);
                    box.High = Vector3.Max(box.High, s.Nodes[0].High);
                    moved[r][f.Moved++] = box;
                    f.Union.Enclose(f.Union, box);
                }
            }
        }

        // Skin the rim points as every group skins its crossing vertices, so that the faces and the
        // cones over the rims form one closed chain, and size each cone for its far field.
        void BindRims() {
            var vertices = layout.RimVertices;
            for (int i = 0; i < vertices.Length; i++) rimWorld[i] = pose.Blend(vertices[i]);
            var edges = layout.RimEdges;
            for (int k = 0; k < cones.Length; k++) {
                var rim = layout.Rims[k];
                ref var cone = ref cones[k];
                var apex = Vector3.Zero;
                for (int i = rim.Start; i < rim.Start + rim.Count; i++) apex += rimWorld[edges[i].From];
                apex /= rim.Count;
                cone.Apex = cone.Low = cone.High = apex;
                cone.Area = Vector3.Zero;
                cone.Radius = cone.Unsigned = cone.Length = 0;
                for (int i = rim.Start; i < rim.Start + rim.Count; i++) {
                    var e = edges[i];
                    Vector3 from = rimWorld[e.From], to = rimWorld[e.To];
                    cone.Low = Vector3.Min(cone.Low, Vector3.Min(from, to));
                    cone.High = Vector3.Max(cone.High, Vector3.Max(from, to));
                    cone.Radius = MathF.Max(cone.Radius, MathF.Max(Vector3.Distance(from, apex), Vector3.Distance(to, apex)));
                    var normal = .5f * Vector3.Cross(to - apex, from - apex);
                    cone.Area += e.Weight * normal;
                    cone.Unsigned += e.Weight * normal.Length();
                    cone.Length += e.Weight * Vector3.Distance(from, to);
                }
                // Room for rounding in the sums above.
                cone.Radius *= 1.0001f;
                cone.Unsigned *= 1.0001f;
                cone.Length *= 1.0001f;
            }
        }

        // Blend every vertex in world metres and refit the copy of the rest tree.
        bool Pose(int g) {
            var s = layout.Segments[g];
            var p = points[g];
            for (int v = 0; v < p.Length; v++) p[v] = pose.Blend(s.Vertices[v]);
            var nodes = posed[g];
            bool ok = true;
            for (int id = nodes.Length - 1; id >= 0; id--) {
                ref var n = ref nodes[id];
                if (n.Count == 0) {
                    n.Enclose(nodes[n.Start], nodes[n.Start + 1]);
                    continue;
                }
                var low = new Vector3(float.PositiveInfinity);
                var high = new Vector3(float.NegativeInfinity);
                for (int i = n.Start; i < n.Start + n.Count; i++) {
                    var t = s.Faces[i];
                    Vector3 a = p[t.A], b = p[t.B], c = p[t.C];
                    low = Vector3.Min(low, Vector3.Min(a, Vector3.Min(b, c)));
                    high = Vector3.Max(high, Vector3.Max(a, Vector3.Max(b, c)));
                    float area = Vector3.Cross(b - a, c - a).LengthSquared();
                    ok &= area > 0 && float.IsFinite(area);
                }
                n.Low = low;
                n.High = high;
            }
            return ok;
        }

        // An affine inverse from the cofactors of the linear part. The general 4x4 inverse costs
        // about 200 ns, most of a bind that every weighted bone moves in.
        static bool Invert(in Matrix4x4 m, out Matrix4x4 inverse) {
            if (m.M14 != 0 || m.M24 != 0 || m.M34 != 0 || m.M44 != 1) return Matrix4x4.Invert(m, out inverse);
            float c11 = m.M22 * m.M33 - m.M23 * m.M32, c12 = m.M23 * m.M31 - m.M21 * m.M33, c13 = m.M21 * m.M32 - m.M22 * m.M31;
            float det = m.M11 * c11 + m.M12 * c12 + m.M13 * c13;
            inverse = default;
            if (!(MathF.Abs(det) > 0) || !float.IsFinite(det)) return false;
            float d = 1 / det;
            inverse.M11 = c11 * d;
            inverse.M21 = c12 * d;
            inverse.M31 = c13 * d;
            inverse.M12 = (m.M13 * m.M32 - m.M12 * m.M33) * d;
            inverse.M22 = (m.M11 * m.M33 - m.M13 * m.M31) * d;
            inverse.M32 = (m.M12 * m.M31 - m.M11 * m.M32) * d;
            inverse.M13 = (m.M12 * m.M23 - m.M13 * m.M22) * d;
            inverse.M23 = (m.M13 * m.M21 - m.M11 * m.M23) * d;
            inverse.M33 = (m.M11 * m.M22 - m.M12 * m.M21) * d;
            inverse.M41 = -(m.M41 * inverse.M11 + m.M42 * inverse.M21 + m.M43 * inverse.M31);
            inverse.M42 = -(m.M41 * inverse.M12 + m.M42 * inverse.M22 + m.M43 * inverse.M32);
            inverse.M43 = -(m.M41 * inverse.M13 + m.M42 * inverse.M23 + m.M43 * inverse.M33);
            inverse.M44 = 1;
            return true;
        }

        // Distances in a similarity's frame times its scale are world metres.
        static bool Similar(in Matrix4x4 m, out float scale) {
            var gram = m * Matrix4x4.Transpose(m);
            float s2 = (gram.M11 + gram.M22 + gram.M33) / 3;
            scale = MathF.Sqrt(s2);
            return s2 > 0 && float.IsFinite(s2) &&
                MathF.Abs(gram.M11 - s2) + MathF.Abs(gram.M22 - s2) + MathF.Abs(gram.M33 - s2) +
                MathF.Abs(gram.M12) + MathF.Abs(gram.M13) + MathF.Abs(gram.M23) < 1e-6f * s2;
        }

        // An upper bound on the spectral norm of the linear part minus the identity. For a rotation
        // times a scale s by an angle t it is exactly sqrt(s^2 - 2 s cos t + 1), with 2 s cos t the
        // trace minus s. Within the similarity tolerance the linear part is s U, U a rotation, to
        // 1e-6 s, so its trace is off by at most 3e-6 s: that slack goes under the root, the
        // distance to s U outside it. Otherwise the Frobenius norm bounds it.
        static float Stretch(in Matrix4x4 r) {
            float det = r.M11 * (r.M22 * r.M33 - r.M23 * r.M32) - r.M12 * (r.M21 * r.M33 - r.M23 * r.M31) +
                r.M13 * (r.M21 * r.M32 - r.M22 * r.M31);
            if (det > 0 && Similar(r, out float s)) {
                float trace = r.M11 + r.M22 + r.M33;
                return MathF.Sqrt(MathF.Max(0, s * s - (trace - s) + 1) + 4e-6f * (1 + s)) + 2e-6f * (1 + s);
            }
            float a = r.M11 - 1, b = r.M22 - 1, c = r.M33 - 1;
            return MathF.Sqrt(a * a + b * b + c * c + r.M12 * r.M12 + r.M13 * r.M13 + r.M21 * r.M21 +
                r.M23 * r.M23 + r.M31 * r.M31 + r.M32 * r.M32);
        }

        // The largest |(R - I) v| over the box around c with half extents h.
        static float Drift(in Matrix4x4 r, Vector3 c, Vector3 h) {
            var spread = new Vector3(
                MathF.Abs(r.M11 - 1) * h.X + MathF.Abs(r.M21) * h.Y + MathF.Abs(r.M31) * h.Z,
                MathF.Abs(r.M12) * h.X + MathF.Abs(r.M22 - 1) * h.Y + MathF.Abs(r.M32) * h.Z,
                MathF.Abs(r.M13) * h.X + MathF.Abs(r.M23) * h.Y + MathF.Abs(r.M33 - 1) * h.Z);
            return Vector3.Distance(Vector3.Transform(c, r), c) + spread.Length();
        }

        // The box around c with half extents h, mapped by an affine transform.
        static Node Box(Vector3 c, Vector3 h, in Matrix4x4 m) {
            var center = Vector3.Transform(c, m);
            var extent = new Vector3(
                MathF.Abs(m.M11) * h.X + MathF.Abs(m.M21) * h.Y + MathF.Abs(m.M31) * h.Z,
                MathF.Abs(m.M12) * h.X + MathF.Abs(m.M22) * h.Y + MathF.Abs(m.M32) * h.Z,
                MathF.Abs(m.M13) * h.X + MathF.Abs(m.M23) * h.Y + MathF.Abs(m.M33) * h.Z);
            return new() { Low = center - extent, High = center + extent };
        }
    }
}
