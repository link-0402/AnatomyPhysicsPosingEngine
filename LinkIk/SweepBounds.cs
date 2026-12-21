using System.Numerics;

namespace LinkIk;

public sealed partial class RigidSurface {
    /// <summary>
    /// Try to certify the smaller endpoint's gap against all triangles in one traversal.
    /// If this fails, use the bounded signed subdivision, including for buried segments.
    /// </summary>
    public override Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        if (!Snapshot.IsComplete || BoundRevision != Snapshot.Revision ||
            !sweep.IsValid || !(compression >= 0 && float.IsFinite(compression)))
            return Clearance.Unavailable;
        if (sweep.A == sweep.B)
            return Measure(sweep.A, Math.Max(sweep.RadiusA, sweep.RadiusB), exclude, compression, true);
        var (a, b) = sweep.RadiusA < sweep.RadiusB ? (sweep.A, sweep.B) : (sweep.B, sweep.A);
        float small = Math.Min(sweep.RadiusA, sweep.RadiusB);
        float growth = Math.Abs(sweep.RadiusB - sweep.RadiusA);
        float length = Vector3.Distance(a, b);
        const float allowance = .0039f;
        if (length > growth) {
            var end = Ball(a, small, exclude, compression);
            if (!float.IsFinite(end.Gap)) return end;
            float radius = small + end.Gap - allowance;
            if (radius > Roundoff) {
                bool separated = true;
                foreach (var obstacle in obstacles) {
                    if (exclude.Contains(obstacle.Part)) continue;
                    var path = new Path(Vector3.Transform(a, obstacle.Inverse), Vector3.Transform(b, obstacle.Inverse),
                        radius, growth, length);
                    if (!obstacle.Separated(0, path)) {
                        separated = false;
                        break;
                    }
                }
                // The path starts outside and has positive distance everywhere.
                // Its signed minimum lies between the reduced and original endpoint gaps.
                if (separated) return Clearance.From(end.Gap - allowance * .5f,
                    allowance * .5f + Roundoff, end.Part, compression);
            }
        }
        return base.Query(sweep, exclude, compression);
    }

    readonly struct Path {
        public readonly Vector3 A, B, Unit, Low, High;
        public readonly float Radius, EndRadius, Sin, Cos;

        public Path(Vector3 a, Vector3 b, float radius, float growth, float length) {
            A = a;
            B = b;
            Unit = (b - a) / length;
            Radius = radius;
            EndRadius = radius + growth;
            Sin = growth / length;
            Cos = MathF.Sqrt(1 - Sin * Sin);
            Low = Vector3.Min(a - new Vector3(Radius), b - new Vector3(EndRadius));
            High = Vector3.Max(a + new Vector3(Radius), b + new Vector3(EndRadius));
        }

        public bool Outside(in Node box) {
            if (Vector3.LessThanAny(High, box.Low) || Vector3.GreaterThanAny(Low, box.High)) return true;
            // Seek a separating plane through the nearest corner or tangent to the cone.
            // Test the actual support of both end balls, so any axis is safe.
            Vector3 n = A - Vector3.Clamp(A, box.Low, box.High);
            float d = n.Length();
            if (d <= Radius) return false;
            float axial = Vector3.Dot(n, Unit);
            if (axial >= d * Sin) return true;
            n -= axial * Unit;
            n = Cos * n + (Sin * n.Length()) * Unit;
            var corner = Vector3.ConditionalSelect(Vector3.GreaterThan(n, Vector3.Zero), box.High, box.Low);
            float norm = n.Length();
            return Vector3.Dot(n, A - corner) > Radius * norm && Vector3.Dot(n, B - corner) > EndRadius * norm;
        }
    }

    sealed partial class Obstacle {
        public bool Separated(int id, in Path path) {
            ref readonly var node = ref Nodes[id];
            if (path.Outside(node)) return true;
            if (node.Count == 0) return Separated(node.Start, path) && Separated(node.Start + 1, path);
            for (int i = node.Start; i < node.Start + node.Count; i++) {
                var t = tree!.Faces[i];
                var a = points[t.A];
                var n = Vector3.Cross(points[t.B] - a, points[t.C] - a);
                float da = Vector3.Dot(path.A - a, n);
                float db = Vector3.Dot(path.B - a, n);
                float norm = n.Length();
                if (MathF.Abs(da) > path.Radius * norm && MathF.Abs(db) > path.EndRadius * norm && da * db > 0)
                    continue;
                // A grazing segment may cross the plane beyond the triangle. Try
                // separating axes from the triangle corners to the tapered side.
                var b = points[t.B];
                var c = points[t.C];
                if (!CornerAxis(path, a, b, c) && !CornerAxis(path, b, c, a) && !CornerAxis(path, c, a, b))
                    return false;
            }
            return true;
        }

        static bool CornerAxis(in Path path, Vector3 a, Vector3 b, Vector3 c) {
            var n = path.A - a;
            float axial = Vector3.Dot(n, path.Unit);
            if (axial < n.Length() * path.Sin) {
                n -= axial * path.Unit;
                n = path.Cos * n + (path.Sin * n.Length()) * path.Unit;
            }
            float length = n.Length();
            float support = MathF.Max(0, MathF.Max(Vector3.Dot(n, b - a), Vector3.Dot(n, c - a)));
            return Vector3.Dot(n, path.A - a) > support + path.Radius * length &&
                   Vector3.Dot(n, path.B - a) > support + path.EndRadius * length;
        }
    }
}
