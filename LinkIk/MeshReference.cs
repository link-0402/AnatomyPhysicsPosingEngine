using System.Numerics;

namespace LinkIk;

/// <summary>
/// Offline measure against every posed triangle. Skins once per snapshot, then uses Euclidean
/// point-to-triangle distance and the absolute winding number of each solid independently.
/// A barrier has unsigned distance on both sides. Overlapping parts take the least signed gap.
/// </summary>
public sealed class MeshReference : IBodyClearance {
    readonly record struct Surface(Part Part, bool Solid, bool Reliable, Face[] Faces, Point Low, Point High) {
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
                foreach (var patch in ReferenceSplit.Build(body, i)) {
                    var faces = new Face[patch.Faces.Count];
                    bool reliable = patch.Reliable && faces.Length > 0;
                    double volume6 = 0;
                    Point origin = faces.Length == 0 ? default : points[patch.Faces[0].A];
                    Point low = origin, high = origin;
                    for (int j = 0; j < faces.Length; j++) {
                        var t = patch.Faces[j];
                        Point a = points[t.A], b = points[t.B], c = points[t.C];
                        low = Point.Min(low, Point.Min(a, Point.Min(b, c)));
                        high = Point.Max(high, Point.Max(a, Point.Max(b, c)));
                        faces[j] = new Face(a, b, c);
                        reliable &= faces[j].Normal.Squared > 0 && double.IsFinite(faces[j].Normal.Squared);
                        volume6 += (a - origin).Dot(faces[j].Normal);
                    }
                    if (solid && volume6 == 0) reliable = false;
                    built.Add(new(new(pose.Actor, i, patch.Region), solid, reliable, faces, low, high));
                }
            }
        }
        surfaces = built.ToArray();
    }

    /// <summary>
    /// Returns the least sampled signed distance minus radius. For segments, subdivides until
    /// no unsampled point could improve that value by more than the tolerance. Reports unknown
    /// if a required surface, its sign or the search bound cannot be trusted.
    /// </summary>
    public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        if (Snapshot.Revision != revision || !sweep.IsValid || !float.IsFinite(compression) || compression < 0)
            return Clearance.Unavailable;

        Point a = new(sweep.A), b = new(sweep.B);
        Point low = Point.Min(a, b), high = Point.Max(a, b);
        double length = Math.Sqrt((b - a).Squared);
        double best = double.PositiveInfinity;
        Part nearest = default;
        bool subdivide = length > Math.Abs((double)sweep.RadiusA - sweep.RadiusB);
        foreach (var surface in surfaces) {
            if (exclude.Contains(surface.Part)) continue;
            if (!surface.Reliable) return Clearance.Unknown;
            double separation = surface.Separation(low, high);
            if (separation > 0 && separation - Math.Max(sweep.RadiusA, sweep.RadiusB) >= best) continue;
            // If one end ball contains the other, it contains the whole sweep.
            double gap;
            if (!subdivide)
                gap = sweep.RadiusA >= sweep.RadiusB
                    ? Signed(surface, a) - sweep.RadiusA
                    : Signed(surface, b) - sweep.RadiusB;
            else {
                double ga = Signed(surface, a) - sweep.RadiusA;
                double gb = Signed(surface, b) - sweep.RadiusB;
                gap = Math.Min(ga, gb);
                int remaining = 1_000_000;
                if (!Refine(surface, a, b, sweep.RadiusA, sweep.RadiusB, ga, gb, length, ref gap, ref remaining))
                    return Clearance.Unknown;
            }
            if (!double.IsFinite(gap)) return Clearance.Unknown;
            if (gap < best) (best, nearest) = (gap, surface.Part);
        }
        if (double.IsPositiveInfinity(best)) return Clearance.Unavailable;
        float result = (float)best;
        if (!float.IsFinite(result)) return Clearance.Unknown;
        double error = Math.Abs(best - result) + (subdivide ? tolerance : 0);
        float bound = (float)error;
        if (bound < error) bound = MathF.BitIncrement(bound);
        return Clearance.From(result, bound, nearest, compression);
    }

    bool Refine(in Surface surface, Point a, Point b, double ra, double rb, double ga, double gb,
        double length, ref double best, ref int remaining) {
        // At fraction t, distance can have fallen by at most t * length from the start.
        // Radius adds t * dr to that loss. From the other end the loss is (1-t)*(length-dr).
        // The two lower bounds cross at the minimum of their upper envelope.
        double dr = rb - ra;
        double t = (ga - gb + length - dr) / (2 * length);
        if (ga - t * (length + dr) >= best - tolerance) return true;
        if (--remaining < 0 || !double.IsFinite(best) || length <= tolerance) return false;
        var mid = (a + b) * 0.5;
        double radius = (ra + rb) / 2;
        double gap = Signed(surface, mid) - radius;
        best = Math.Min(best, gap);
        return Refine(surface, a, mid, ra, radius, ga, gap, length / 2, ref best, ref remaining)
            && Refine(surface, mid, b, radius, rb, gap, gb, length / 2, ref best, ref remaining);
    }

    static double Signed(in Surface surface, Point p) {
        double squared = double.PositiveInfinity, angle = 0;
        bool needWinding = surface.Solid && surface.Separation(p, p) == 0;
        foreach (ref readonly var face in surface.Faces.AsSpan()) {
            squared = Math.Min(squared, face.DistanceSquared(p));
            if (squared == 0) return 0;
            if (needWinding) angle += face.SolidAngle(p);
        }
        double distance = Math.Sqrt(squared);
        // A closed oriented boundary winds an integer number of times, even after reflection.
        double turns = Math.Abs(angle) / (4 * Math.PI);
        if (turns < 0.25) return distance;
        if (turns > 0.75) return -distance;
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
        public readonly Point Normal = (b - a).Cross(c - a);

        public double DistanceSquared(Point p) {
            // Use the vertex and edge Voronoi regions of the triangle.
            Point ab = b - a, ac = c - a, ap = p - a;
            double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
            if (d1 <= 0 && d2 <= 0) return ap.Squared;
            Point bp = p - b;
            double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
            if (d3 >= 0 && d4 <= d3) return bp.Squared;
            if (d1 * d4 <= d3 * d2 && d1 >= 0 && d3 <= 0)
                return (ap - ab * (d1 / (d1 - d3))).Squared;
            Point cp = p - c;
            double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
            if (d6 >= 0 && d5 <= d6) return cp.Squared;
            if (d5 * d2 <= d1 * d6 && d2 >= 0 && d6 <= 0)
                return (ap - ac * (d2 / (d2 - d6))).Squared;
            if (d3 * d6 <= d5 * d4 && d4 >= d3 && d5 >= d6)
                return (bp - (c - b) * ((d4 - d3) / (d4 - d3 + (d5 - d6)))).Squared;
            double height = ap.Dot(Normal);
            return height * height / Normal.Squared;
        }

        public double SolidAngle(Point p) {
            Point u = a - p, v = b - p, w = c - p;
            double x = Math.Sqrt(u.Squared), y = Math.Sqrt(v.Squared), z = Math.Sqrt(w.Squared);
            return 2 * Math.Atan2(u.Dot(v.Cross(w)), x * y * z + u.Dot(v) * z + v.Dot(w) * x + w.Dot(u) * y);
        }
    }
}
