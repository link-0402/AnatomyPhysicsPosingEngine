using System.Numerics;

namespace LinkIk;

/// <summary>
/// Offline measure against every posed triangle. Skins once per snapshot, then uses Euclidean
/// point-to-triangle distance and the absolute winding number, by brute force. Within a piece it
/// measures the union of the regions in play, clipped to the original solid. A barrier has
/// unsigned distance on both sides. Overlapping pieces take the least signed gap.
/// </summary>
public sealed class MeshReference : IBodyClearance {
    // Tags: a region index for skin, or -1 - cut for a cap face.
    sealed record Surface(int Actor, int Piece, bool Solid, bool Reliable, int[] Ids, ReferenceSplit.Cut[] Cuts,
        bool[] Posed, Face[] Faces, int[] Tags, Point Low, Point High) {
        // A disjoint box gives a lower bound on exterior distance. Overlap says
        // nothing about containment, so the signed test must still run there.
        public double Separation(Point low, Point high) {
            var delta = Point.Max(default, Point.Max(Low - high, low - High));
            return Math.Sqrt(delta.Squared);
        }
    }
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
                double volume6 = 0;
                Point origin = skinCount == 0 ? default : faces[0].A;
                Point low = origin, high = origin;
                for (int j = 0; j < skinCount; j++) {
                    var f = faces[j];
                    low = Point.Min(low, Point.Min(f.A, Point.Min(f.B, f.C)));
                    high = Point.Max(high, Point.Max(f.A, Point.Max(f.B, f.C)));
                    reliable &= f.Normal.Squared > 0 && double.IsFinite(f.Normal.Squared);
                    volume6 += (f.A - origin).Dot(f.Normal);
                }
                if (solid && volume6 == 0) reliable = false;
                built.Add(new(pose.Actor, i, solid, reliable, split.Ids, split.Cuts.ToArray(), posed,
                    faces.ToArray(), tags.ToArray(), low, high));
            }
        }
        surfaces = built.ToArray();
    }

    /// <summary>
    /// Returns the least sampled signed distance minus radius. For segments, subdivides until
    /// no unsampled point could improve that value by more than the tolerance. Reports unknown
    /// if a required surface, cap, sign or the search bound cannot be trusted.
    /// </summary>
    public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        if (Snapshot.Revision != revision || !sweep.IsValid || !float.IsFinite(compression) || compression < 0)
            return Clearance.Unavailable;

        Point a = new(sweep.A), b = new(sweep.B);
        Point low = Point.Min(a, b), high = Point.Max(a, b);
        double length = Math.Sqrt((b - a).Squared);
        double best = double.PositiveInfinity;
        // The least gap among samples whose distance is exact and not a lower bound next to a cap.
        double sure = double.PositiveInfinity;
        Part nearest = default;
        bool subdivide = length > Math.Abs((double)sweep.RadiusA - sweep.RadiusB);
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
            double separation = surface.Separation(low, high);
            if (separation > 0 && separation - Math.Max(sweep.RadiusA, sweep.RadiusB) >= best) continue;
            // If one end ball contains the other, it contains the whole sweep.
            double gap;
            int region;
            if (!subdivide)
                gap = sweep.RadiusA >= sweep.RadiusB
                    ? Signed(surface, excluded, a, out region, ref sure, sweep.RadiusA)
                    : Signed(surface, excluded, b, out region, ref sure, sweep.RadiusB);
            else {
                double ga = Signed(surface, excluded, a, out region, ref sure, sweep.RadiusA);
                double gb = Signed(surface, excluded, b, out int other, ref sure, sweep.RadiusB);
                if (gb < ga) region = other;
                gap = Math.Min(ga, gb);
                int remaining = 1_000_000;
                if (!Refine(surface, excluded, a, b, sweep.RadiusA, sweep.RadiusB, ga, gb, length, ref gap,
                    ref region, ref remaining, ref sure))
                    return Clearance.Unknown;
            }
            if (!double.IsFinite(gap)) return Clearance.Unknown;
            if (gap < best) (best, nearest) = (gap, new Part(surface.Actor, surface.Piece, surface.Ids[region]));
        }
        if (double.IsPositiveInfinity(best)) return Clearance.Unavailable;
        float result = (float)best;
        if (!float.IsFinite(result)) return Clearance.Unknown;
        double error = Math.Abs(best - result) + (subdivide ? tolerance : 0);
        float bound = (float)error;
        if (bound < error) bound = MathF.BitIncrement(bound);
        var answer = Clearance.From(result, bound, nearest, compression);
        // A lower bound next to a cap cannot prove a ball inside. An exact sample still can.
        return answer.Quality == Quality.ProvenInside && !(sure + bound < -compression)
            ? answer with { Quality = Quality.Unknown } : answer;
    }

    bool Refine(Surface surface, ulong excluded, Point a, Point b, double ra, double rb, double ga, double gb,
        double length, ref double best, ref int region, ref int remaining, ref double sure) {
        // At fraction t, distance can have fallen by at most t * length from the start.
        // Radius adds t * dr to that loss. From the other end the loss is (1-t)*(length-dr).
        // The two lower bounds cross at the minimum of their upper envelope.
        double dr = rb - ra;
        double t = (ga - gb + length - dr) / (2 * length);
        if (ga - t * (length + dr) >= best - tolerance) return true;
        if (--remaining < 0 || !double.IsFinite(best) || length <= tolerance) return false;
        var mid = (a + b) * 0.5;
        double radius = (ra + rb) / 2;
        double gap = Signed(surface, excluded, mid, out int at, ref sure, radius);
        if (gap < best) (best, region) = (gap, at);
        return Refine(surface, excluded, a, mid, ra, radius, ga, gap, length / 2, ref best, ref region, ref remaining, ref sure)
            && Refine(surface, excluded, mid, b, radius, rb, gap, gb, length / 2, ref best, ref region, ref remaining, ref sure);
    }

    // The boundary in play is the skin of the regions in play and the caps between them and the
    // excluded ones. Inside means inside that boundary and inside the original skin, and the depth
    // there is to the nearer of the two surfaces. Outside, skin in play is part of the body, so a
    // distance to it is exact. A cap may lie outside the skin, where it is no part of the body:
    // when a cap is the nearest surface the distance is a lower bound only.
    static bool Out(ulong excluded, int region) => (excluded >> region & 1) != 0;

    // The gap of a ball at p, and the least exact gap seen so far.
    static double Signed(Surface surface, ulong excluded, Point p, out int region, ref double sure, double radius) {
        double gap = Signed(surface, excluded, p, out region, out bool bounded) - radius;
        if (!bounded && gap < sure) sure = gap;
        return gap;
    }

    static double Signed(Surface surface, ulong excluded, Point p, out int region, out bool bounded) {
        double inPlay = double.PositiveInfinity, skin = double.PositiveInfinity, angle = 0, original = 0;
        region = 0;
        bounded = false;
        bool cap = false;
        bool needWinding = surface.Solid && surface.Separation(p, p) == 0;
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
        if (inPlay == 0) return 0;
        if (needWinding) {
            // A closed oriented boundary winds an integer number of times, even after reflection.
            double turns = Math.Abs(angle) / (4 * Math.PI);
            if (turns > 0.25 && turns < 0.75) return double.NaN;
            if (turns >= 0.75) {
                if (!masked) return -distance;
                if (skin == 0) return 0;
                double whole = Math.Abs(original) / (4 * Math.PI);
                if (whole > 0.25 && whole < 0.75) return double.NaN;
                if (whole >= 0.75) return -Math.Min(distance, Math.Sqrt(skin));
                bounded = true;
                return Math.Sqrt(skin);
            }
        }
        if (!masked || !surface.Solid) return distance;
        bounded = cap;
        if (needWinding) {
            // Inside the original solid, past a cap: the boundary in play is the nearest surface.
            double whole = Math.Abs(original) / (4 * Math.PI);
            if (whole > 0.25 && whole < 0.75) return double.NaN;
            if (whole >= 0.75) return distance;
        }
        return Math.Max(distance, Math.Sqrt(skin));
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
