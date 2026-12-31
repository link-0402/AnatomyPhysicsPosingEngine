using System.Numerics;

namespace Ape;

/// <summary>
/// Offline measure against every posed triangle. Skins once per snapshot, then uses Euclidean
/// point-to-triangle distance and the absolute generalized winding number, by brute force. Within a
/// piece it measures the union of the regions in play, clipped to the original solid. A barrier has
/// unsigned distance on both sides. Overlapping pieces take the least signed gap. Near a hole of an
/// open skin the sign is ambiguous and the answer carries the interval [-d, d].
/// </summary>
public sealed class MeshReference : IBodyClearance {
    // Tags: a region index for skin, or -1 - cut for a cap face. Rims: the skin's boundary chain.
    sealed record Surface(int Actor, int Piece, bool Solid, bool Reliable, int[] Ids, ReferenceSplit.Cut[] Cuts,
        bool[] Posed, Face[] Faces, int[] Tags, Point Low, Point High, Rim[] Rims, double Area) {
        public bool Open => Rims.Length > 0;

        // A disjoint box gives a lower bound on exterior distance. Overlap says
        // nothing about containment, so the signed test must still run there.
        public double Separation(Point low, Point high) {
            var delta = Point.Max(default, Point.Max(Low - high, low - High));
            return Math.Sqrt(delta.Squared);
        }
    }

    // Faces run From to To Weight more times than back, in region Region (an index into Ids).
    readonly record struct Rim(Point From, Point To, int Weight, int Region);

    // One point's signed distance lies in [Low, High]; Bounded means High is only a lower bound too.
    // Play and Whole: how far the winding numbers of the boundary in play and of the skin stay from
    // the band edges (0.25 minus the distance to the nearest integer).
    readonly record struct Sample(double Low, double High, double Distance, bool Bounded, int Region, double Play,
        double Whole);

    readonly Surface[] surfaces = [];
    readonly float tolerance;
    readonly int revision;

    public BodySnapshot Snapshot { get; }

    /// <param name="snapshot">The complete pose in the common metric frame.</param>
    /// <param name="tolerance">Maximum missed depth between samples in metres, before rounding.</param>
    public MeshReference(BodySnapshot snapshot, float tolerance = 0.00001f) {
        if (!(tolerance > 0) || !float.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        Snapshot = snapshot;
        revision = snapshot.Revision;
        this.tolerance = tolerance;
        if (!snapshot.IsComplete) return;

        List<Surface> built = [];
        foreach (var pose in snapshot.Bodies) {
            var body = pose.Body;
            var skin = new Matrix4x4[body.Bones.Length];
            for (int i = 0; i < skin.Length; i++) {
                if (!Matrix4x4.Invert(body.Bones[i].Reference, out var inverse)) return;
                inverse.M44 = 1;
                skin[i] = inverse * pose.Model[i];
            }

            var points = new Point[body.Positions.Length];
            for (int i = 0; i < points.Length; i++) {
                var vertex = Vector3.Zero;
                foreach (var influence in body.Weights(i))
                    vertex += Vector3.Transform(body.Positions[i], skin[influence.Bone]) * influence.Weight;
                points[i] = new Point(Vector3.Transform(vertex, pose.ModelToWorld));
            }

            for (int i = 0; i < body.Pieces.Length; i++) {
                var mode = body.Pieces[i].Mode;
                if (mode == PieceMode.Ignore) continue;
                bool solid = mode != PieceMode.Barrier;
                var split = ReferenceSplit.Build(body, i);
                List<Face> faces = [];
                List<int> tags = [];
                for (int r = 0; r < split.Ids.Length; r++)
                    foreach (var t in split.Faces[r]) {
                        faces.Add(new(points[t.A], points[t.B], points[t.C]));
                        tags.Add(r);
                    }
                int skinCount = faces.Count;
                var posed = new bool[split.Cuts.Count];
                for (int c = 0; c < split.Cuts.Count; c++) {
                    posed[c] = true;
                    foreach (var t in split.Cuts[c].Cap) {
                        var face = new Face(points[t.A], points[t.B], points[t.C]);
                        posed[c] &= face.Normal.Squared > 0 && double.IsFinite(face.Normal.Squared);
                        faces.Add(face);
                        tags.Add(-1 - c);
                    }
                }
                bool reliable = body.Reliable(i) && skinCount > 0;
                double area = 0;
                Point origin = skinCount == 0 ? default : faces[0].A;
                Point low = origin, high = origin;
                for (int j = 0; j < skinCount; j++) {
                    var f = faces[j];
                    low = Point.Min(low, Point.Min(f.A, Point.Min(f.B, f.C)));
                    high = Point.Max(high, Point.Max(f.A, Point.Max(f.B, f.C)));
                    reliable &= f.Normal.Squared > 0 && double.IsFinite(f.Normal.Squared);
                    area += Math.Sqrt(f.Normal.Squared) / 2;
                }
                var rims = solid && reliable ? Boundary(split, points) : [];
                built.Add(new(pose.Actor, i, solid, reliable, split.Ids, split.Cuts.ToArray(), posed,
                    faces.ToArray(), tags.ToArray(), low, high, rims, area));
            }
        }
        surfaces = built.ToArray();
    }

    // The edges each region's skin leaves uncancelled, after merging posed points that coincide.
    // An edge of two faces in two regions is a cut, which the caps close.
    static Rim[] Boundary(ReferenceSplit.Split split, Point[] points) {
        Dictionary<(int, int), List<int>> regions = [];
        for (int r = 0; r < split.Ids.Length; r++)
            foreach (var t in split.Faces[r])
                foreach (var (a, b) in (ReadOnlySpan<(int, int)>)[(t.A, t.B), (t.B, t.C), (t.C, t.A)]) {
                    var key = (Math.Min(a, b), Math.Max(a, b));
                    if (!regions.TryGetValue(key, out var list)) regions.Add(key, list = []);
                    list.Add(r);
                }
        Dictionary<(Point, Point, int), int> net = [];
        for (int r = 0; r < split.Ids.Length; r++)
            foreach (var t in split.Faces[r])
                foreach (var (a, b) in (ReadOnlySpan<(int, int)>)[(t.A, t.B), (t.B, t.C), (t.C, t.A)]) {
                    var uses = regions[(Math.Min(a, b), Math.Max(a, b))];
                    if (uses.Count == 2 && uses[0] != uses[1]) continue;
                    Point pa = points[a], pb = points[b];
                    if (pa == pb) continue;
                    bool forward = Before(pa, pb);
                    var key = forward ? (pa, pb, r) : (pb, pa, r);
                    net[key] = net.GetValueOrDefault(key) + (forward ? 1 : -1);
                }
        return net.Where(e => e.Value != 0).Select(e => e.Value > 0
            ? new Rim(e.Key.Item1, e.Key.Item2, e.Value, e.Key.Item3)
            : new Rim(e.Key.Item2, e.Key.Item1, -e.Value, e.Key.Item3)).ToArray();

        static bool Before(Point a, Point b) => a.X != b.X ? a.X < b.X : a.Y != b.Y ? a.Y < b.Y : a.Z < b.Z;
    }

    /// <summary>
    /// Returns the least sampled signed distance minus radius. For segments, subdivides until
    /// no unsampled point could improve that value by more than the tolerance. Reports unknown
    /// if a required surface, cap or the search bound cannot be trusted; an ambiguous sign widens
    /// the interval instead.
    /// </summary>
    public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        if (Snapshot.Revision != revision || !sweep.IsValid || !float.IsFinite(compression) || compression < 0)
            return Clearance.Unavailable;

        Point a = new(sweep.A), b = new(sweep.B);
        Point low = Point.Min(a, b), high = Point.Max(a, b);
        double length = Math.Sqrt((b - a).Squared);
        double least = double.PositiveInfinity, most = double.PositiveInfinity, middle = double.PositiveInfinity;
        // The least upper end among samples whose distance is exact and not a lower bound next to a cap.
        double sure = double.PositiveInfinity;
        Part nearest = default;
        bool any = false;
        bool subdivide = length > Math.Abs((double)sweep.RadiusA - sweep.RadiusB);
        double reach = Math.Max(sweep.RadiusA, sweep.RadiusB);
        foreach (var surface in surfaces) {
            ulong excluded = 0;
            int count = 0;
            for (int r = 0; r < surface.Ids.Length; r++)
                if (exclude.Contains(new Part(surface.Actor, surface.Piece, surface.Ids[r]))) {
                    excluded |= 1UL << r;
                    count++;
                }
            if (count == surface.Ids.Length) continue;
            if (!surface.Reliable || surface.Ids.Length > 64) return Clearance.Unknown;
            // A cap is surface only between a region in play and an excluded one.
            for (int c = 0; c < surface.Cuts.Length; c++) {
                var cut = surface.Cuts[c];
                if (Out(excluded, cut.Owner) != Out(excluded, cut.Neighbour) && !(cut.Valid && surface.Posed[c]))
                    return Clearance.Unknown;
            }
            any = true;
            // A surface that far cannot lower the least upper end, unless an open one winds the query in:
            // every triangle subtends at most its area over the squared distance.
            // Until an exact sample proves penetration, a farther piece can still supply proof
            // even when a cap has already given a smaller lower bound.
            double separation = surface.Separation(low, high);
            if (separation > 0 && separation - reach >= most &&
                (sure < -compression || separation - reach >= -compression) &&
                (!surface.Open || surface.Area / (4 * Math.PI * separation * separation) <= .2)) continue;
            double gapLow, gapHigh;
            int region;
            if (!subdivide) {
                var (centre, radius) = sweep.RadiusA >= sweep.RadiusB ? (a, (double)sweep.RadiusA) : (b, sweep.RadiusB);
                var s = Measure(surface, excluded, centre);
                (gapLow, gapHigh, region) = (s.Low - radius, s.High - radius, s.Region);
                if (!s.Bounded) sure = Math.Min(sure, gapHigh);
            } else {
                var sa = Measure(surface, excluded, a);
                var sb = Measure(surface, excluded, b);
                gapLow = gapHigh = double.PositiveInfinity;
                region = sa.Region;
                Note(sa, sweep.RadiusA, ref gapLow, ref gapHigh, ref region, ref sure);
                Note(sb, sweep.RadiusB, ref gapLow, ref gapHigh, ref region, ref sure);
                int remaining = 1_000_000;
                if (!Refine(surface, excluded, a, b, sweep.RadiusA, sweep.RadiusB, sa, sb, length, ref gapLow,
                    ref gapHigh, ref region, ref remaining, ref sure))
                    return Clearance.Unknown;
            }
            if (!double.IsFinite(gapLow) || !double.IsFinite(gapHigh)) return Clearance.Unknown;
            least = Math.Min(least, gapLow);
            most = Math.Min(most, gapHigh);
            if ((gapLow + gapHigh) / 2 < middle)
                (middle, nearest) = ((gapLow + gapHigh) / 2, new Part(surface.Actor, surface.Piece, surface.Ids[region]));
        }
        if (!any || double.IsPositiveInfinity(most)) return Clearance.Unavailable;
        double best = (least + most) / 2;
        float result = (float)best;
        if (!float.IsFinite(result)) return Clearance.Unknown;
        double error = Math.Abs(best - result) + (most - least) / 2 + (subdivide ? tolerance : 0);
        float bound = (float)error;
        if (bound < error) bound = MathF.BitIncrement(bound);
        var answer = Clearance.From(result, bound, nearest, compression);
        // A lower bound next to a cap cannot prove a ball inside. An exact sample still can.
        return answer.Quality == Quality.ProvenInside && !(sure < -compression)
            ? answer with { Quality = Quality.Unknown } : answer;
    }

    static void Note(in Sample s, double radius, ref double low, ref double high, ref int region, ref double sure) {
        if (s.Low - radius < low) (low, region) = (s.Low - radius, s.Region);
        high = Math.Min(high, s.High - radius);
        if (!s.Bounded) sure = Math.Min(sure, s.High - radius);
    }

    bool Refine(Surface surface, ulong excluded, Point a, Point b, double ra, double rb, Sample sa, Sample sb,
        double length, ref double low, ref double high, ref int region, ref int remaining, ref double sure) {
        // At fraction t, distance can have fallen by at most t * length from the start.
        // Radius adds t * dr to that loss. From the other end the loss is (1-t)*(length-dr).
        // The two lower bounds cross at the minimum of their upper envelope. That holds for the
        // signed distance only where its side holds between the samples; elsewhere only the
        // unsigned distance is 1-Lipschitz, and the signed one is at least its negative.
        double dr = rb - ra;
        bool steady = Steady(surface, excluded, a, b, sa, sb, length);
        double ga = (steady ? sa.Low : -sa.Distance) - ra, gb = (steady ? sb.Low : -sb.Distance) - rb;
        double t = (ga - gb + length - dr) / (2 * length);
        if (ga - t * (length + dr) >= low - tolerance) return true;
        if (--remaining < 0 || !double.IsFinite(low) || length <= tolerance) return false;
        var mid = (a + b) * 0.5;
        double radius = (ra + rb) / 2;
        var sm = Measure(surface, excluded, mid);
        Note(sm, radius, ref low, ref high, ref region, ref sure);
        return Refine(surface, excluded, a, mid, ra, radius, sa, sm, length / 2, ref low, ref high, ref region,
                ref remaining, ref sure)
            && Refine(surface, excluded, mid, b, radius, rb, sm, sb, length / 2, ref low, ref high, ref region,
                ref remaining, ref sure);
    }

    // The winding number changes off the faces by at most the length times the Biot-Savart bound of
    // the rims, sum of weight * length / (4 pi d^2), and across a face by a whole number, where the
    // distance is zero. So the side holds if one end's margin exceeds that change.
    static bool Steady(Surface surface, ulong excluded, Point a, Point b, in Sample sa, in Sample sb, double length) {
        if (!surface.Solid || !surface.Open) return true;
        if (!(Math.Max(sa.Play, sb.Play) > length * Field(surface, excluded, a, b, true))) return false;
        return excluded == 0 || Math.Max(sa.Whole, sb.Whole) > length * Field(surface, excluded, a, b, false);
    }

    static double Field(Surface surface, ulong excluded, Point a, Point b, bool play) {
        double sum = 0;
        foreach (var rim in surface.Rims) {
            if (play && Out(excluded, rim.Region)) continue;
            double d = SegmentDistance(a, b, rim.From, rim.To);
            if (!(d > 0)) return double.PositiveInfinity;
            sum += rim.Weight * Math.Sqrt((rim.To - rim.From).Squared) / (d * d);
        }
        return sum / (4 * Math.PI);
    }

    // The distance between segments pq and rs (closest points by clamped parameters).
    static double SegmentDistance(Point p, Point q, Point r, Point s) {
        Point d1 = q - p, d2 = s - r, w = p - r;
        double a = d1.Squared, e = d2.Squared, f = d2.Dot(w);
        double u, v;
        if (a <= 0 && e <= 0) return Math.Sqrt(w.Squared);
        if (a <= 0) {
            u = 0;
            v = Math.Clamp(f / e, 0, 1);
        } else {
            double c = d1.Dot(w);
            if (e <= 0) {
                v = 0;
                u = Math.Clamp(-c / a, 0, 1);
            } else {
                double bb = d1.Dot(d2), denom = a * e - bb * bb;
                u = denom > 0 ? Math.Clamp((bb * f - c * e) / denom, 0, 1) : 0;
                v = (bb * u + f) / e;
                if (v < 0) {
                    v = 0;
                    u = Math.Clamp(-c / a, 0, 1);
                } else if (v > 1) {
                    v = 1;
                    u = Math.Clamp((bb - c) / a, 0, 1);
                }
            }
        }
        return Math.Sqrt((p + d1 * u - (r + d2 * v)).Squared);
    }

    // The boundary in play is the skin of the regions in play and the caps between them and the
    // excluded ones. Inside means inside that boundary and inside the original skin, and the depth
    // there is to the nearer of the two surfaces. Outside, skin in play is part of the body, so a
    // distance to it is exact. A cap may lie outside the skin, where it is no part of the body:
    // when a cap is the nearest surface the distance is a lower bound only.
    static bool Out(ulong excluded, int region) => (excluded >> region & 1) != 0;

    enum Side { Outside, Inside, Ambiguous }

    // Inside at a winding number of at least 0.75 in magnitude, outside at most 0.25.
    static Side Classify(double turns) =>
        Math.Abs(turns) >= .75 ? Side.Inside : Math.Abs(turns) <= .25 ? Side.Outside : Side.Ambiguous;

    static Sample Measure(Surface surface, ulong excluded, Point p) {
        double inPlay = double.PositiveInfinity, skin = double.PositiveInfinity, angle = 0, original = 0;
        int region = 0;
        bool cap = false;
        bool needWinding = surface.Solid && (surface.Open || surface.Separation(p, p) == 0);
        bool masked = excluded != 0;
        for (int i = 0; i < surface.Faces.Length; i++) {
            int tag = surface.Tags[i];
            int sign = 1;
            bool counts, isSkin = tag >= 0;
            int owner = tag;
            if (isSkin) counts = !Out(excluded, tag);
            else {
                var cut = surface.Cuts[-1 - tag];
                counts = Out(excluded, cut.Owner) != Out(excluded, cut.Neighbour);
                if (Out(excluded, cut.Owner)) sign = -1;
                owner = Out(excluded, cut.Owner) ? cut.Neighbour : cut.Owner;
            }
            if (!counts && !isSkin) continue;
            ref readonly var face = ref surface.Faces[i];
            double squared = face.DistanceSquared(p);
            if (isSkin) skin = Math.Min(skin, squared);
            if (counts && squared < inPlay) (inPlay, region, cap) = (squared, owner, !isSkin);
            if (!needWinding) continue;
            double solid = face.SolidAngle(p);
            if (counts) angle += sign * solid;
            if (isSkin) original += solid;
        }
        double distance = Math.Sqrt(inPlay);
        // Every turn of either winding number is an integer for a closed boundary, even after reflection.
        double turns = angle / (4 * Math.PI), whole = original / (4 * Math.PI);
        double play = .25 - Math.Abs(turns - Math.Round(turns)), all = .25 - Math.Abs(whole - Math.Round(whole));
        Sample Of(double low, double high, bool bounded = false) => new(low, high, distance, bounded, region, play, all);
        if (inPlay == 0) return new(0, 0, 0, false, region, -1, -1);
        if (!surface.Solid) return Of(distance, distance);
        var inside = needWinding ? Classify(turns) : Side.Outside;
        var wound = needWinding ? Classify(whole) : Side.Outside;
        if (inside == Side.Inside) {
            if (!masked) return Of(-distance, -distance);
            if (skin == 0) return Of(0, 0);
            double outer = Math.Sqrt(skin), deep = -Math.Min(distance, outer);
            return wound switch {
                Side.Inside => Of(deep, deep),
                Side.Outside => Of(outer, outer, true),
                _ => Of(deep, outer, true),
            };
        }
        // A hole is near: inside the depth is at most the distance, outside the gap at least it.
        if (inside == Side.Ambiguous) return Of(-distance, distance, masked);
        if (!masked) return Of(distance, distance);
        // Inside the original solid, past a cap: the boundary in play is the nearest surface.
        double far = Math.Max(distance, Math.Sqrt(skin));
        return wound switch {
            Side.Inside => Of(distance, distance, cap),
            Side.Outside => Of(far, far, cap),
            _ => Of(distance, far, cap),
        };
    }

    /// <summary>The brute-force winding number of one piece's boundary in play, or of its whole skin, at p.</summary>
    internal double Turns(int actor, int piece, Vector3 at, ReadOnlySpan<Part> exclude, bool skin) {
        foreach (var surface in surfaces) {
            if (surface.Actor != actor || surface.Piece != piece) continue;
            ulong excluded = 0;
            for (int r = 0; r < surface.Ids.Length && r < 64; r++)
                if (exclude.Contains(new Part(actor, piece, surface.Ids[r]))) excluded |= 1UL << r;
            var p = new Point(at);
            double angle = 0;
            for (int i = 0; i < surface.Faces.Length; i++) {
                int tag = surface.Tags[i];
                if (tag >= 0) {
                    if (skin || !Out(excluded, tag)) angle += surface.Faces[i].SolidAngle(p);
                    continue;
                }
                var cut = surface.Cuts[-1 - tag];
                if (!skin && Out(excluded, cut.Owner) != Out(excluded, cut.Neighbour))
                    angle += (Out(excluded, cut.Owner) ? -1 : 1) * surface.Faces[i].SolidAngle(p);
            }
            return angle / (4 * Math.PI);
        }
        return double.NaN;
    }

    // Keep the triple products and angle sums in double, especially near edges and vertices.
    readonly record struct Point(double X, double Y, double Z) {
        public Point(Vector3 p) : this(p.X, p.Y, p.Z) { }
        public static Point Min(Point a, Point b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
        public static Point Max(Point a, Point b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
        public static Point operator +(Point a, Point b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Point operator -(Point a, Point b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Point operator *(Point a, double s) => new(a.X * s, a.Y * s, a.Z * s);
        public double Dot(Point b) => X * b.X + Y * b.Y + Z * b.Z;
        public Point Cross(Point b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
        public double Squared => Dot(this);
    }

    readonly struct Face(Point a, Point b, Point c) {
        public readonly Point A = a, B = b, C = c;
        public readonly Point Normal = (b - a).Cross(c - a);

        public double DistanceSquared(Point p) {
            // Use the vertex and edge Voronoi regions of the triangle.
            Point ab = B - A, ac = C - A, ap = p - A;
            double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
            if (d1 <= 0 && d2 <= 0) return ap.Squared;
            Point bp = p - B;
            double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
            if (d3 >= 0 && d4 <= d3) return bp.Squared;
            if (d1 * d4 <= d3 * d2 && d1 >= 0 && d3 <= 0)
                return (ap - ab * (d1 / (d1 - d3))).Squared;
            Point cp = p - C;
            double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
            if (d6 >= 0 && d5 <= d6) return cp.Squared;
            if (d5 * d2 <= d1 * d6 && d2 >= 0 && d6 <= 0)
                return (ap - ac * (d2 / (d2 - d6))).Squared;
            if (d3 * d6 <= d5 * d4 && d4 >= d3 && d5 >= d6)
                return (bp - (C - B) * ((d4 - d3) / (d4 - d3 + (d5 - d6)))).Squared;
            double height = ap.Dot(Normal);
            return height * height / Normal.Squared;
        }

        public double SolidAngle(Point p) {
            Point u = A - p, v = B - p, w = C - p;
            double x = Math.Sqrt(u.Squared), y = Math.Sqrt(v.Squared), z = Math.Sqrt(w.Squared);
            return 2 * Math.Atan2(u.Dot(v.Cross(w)), x * y * z + u.Dot(v) * z + v.Dot(w) * x + w.Dot(u) * y);
        }
    }
}
