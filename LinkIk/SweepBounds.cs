using System.Numerics;

namespace LinkIk;

public sealed partial class RigidSurface {
    /// <summary>
    /// Try to certify the smaller endpoint's gap against all faces in play in one traversal.
    /// If that does not decide, use the bounded signed subdivision, and if that does not decide
    /// either, try to separate the path thinned by the allowed press-in.
    /// </summary>
    public override Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        if (!Snapshot.IsComplete || BoundRevision != Snapshot.Revision ||
            !sweep.IsValid || !(compression >= 0 && float.IsFinite(compression)))
            return Clearance.Unavailable;
        if (sweep.A == sweep.B)
            return Measure(sweep.A, Math.Max(sweep.RadiusA, sweep.RadiusB), exclude, compression, true, out _);
        var (a, b) = sweep.RadiusA < sweep.RadiusB ? (sweep.A, sweep.B) : (sweep.B, sweep.A);
        float small = Math.Min(sweep.RadiusA, sweep.RadiusB);
        float growth = Math.Abs(sweep.RadiusB - sweep.RadiusA);
        float length = Vector3.Distance(a, b);
        const float allowance = .0039f;
        if (!(length > growth)) return base.Query(sweep, exclude, compression);

        var end = Measure(a, small, exclude, compression, false, out bool clipped);
        if (!float.IsFinite(end.Gap)) return end;
        // A path that starts outside every region in play and touches none of their faces stays
        // outside their union, if no open rim can wind its centres in on the way. A start inside a
        // cap's excursion has no such guarantee.
        if (!clipped && small + end.Gap - allowance > Roundoff &&
            Separated(a, b, small + end.Gap - allowance, growth, length, exclude) && Steady(a, b, exclude)) {
            // Its signed minimum lies between the reduced and original endpoint gaps.
            var fast = Clearance.From(end.Gap - allowance * .5f, allowance * .5f + Roundoff, end.Part, compression);
            if (fast.Quality != Quality.Unknown) return fast;
        }
        var sampled = base.Query(sweep, exclude, compression);
        if (sampled.Quality != Quality.Unknown || clipped || !float.IsFinite(sampled.Gap)) return sampled;
        // Certify the threshold itself. The thinned path proves every gap at least minus the
        // press-in, and the best sample bounds the minimum from above.
        float thin = small - compression + 3 * Roundoff;
        float high = sampled.Gap + sampled.Error, low = Roundoff - compression;
        if (small + end.Gap > thin && thin > Roundoff && high > low && Separated(a, b, thin, growth, length, exclude) &&
            Steady(a, b, exclude))
            return Clearance.From((high + low) * .5f, (high - low) * .5f, sampled.Part, compression);
        return sampled;
    }

    protected override bool Steady(Vector3 a, Vector3 b, ReadOnlySpan<Part> exclude) {
        if (!open) return true;
        foreach (var obstacle in obstacles)
            if (obstacle.Prepare(exclude, out ulong mask) == Readiness.Ready && !obstacle.Steady(a, b, mask)) return false;
        return true;
    }

    bool Separated(Vector3 a, Vector3 b, float radius, float growth, float length, ReadOnlySpan<Part> exclude) {
        var world = new Path(a, b, radius, growth, length);
        foreach (var obstacle in obstacles)
            if (obstacle.Prepare(exclude, out ulong mask) == Readiness.Ready &&
                !obstacle.Separated(0, world, a, b, radius, growth, mask)) return false;
        return true;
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

        public bool Outside(Vector3 low, Vector3 high) {
            if (Vector3.LessThanAny(High, low) || Vector3.GreaterThanAny(Low, high)) return true;
            // Seek a separating plane through the nearest corner or tangent to the cone.
            // Test the actual support of both end balls, so any axis is safe.
            Vector3 n = A - Vector3.Clamp(A, low, high);
            float d = n.Length();
            if (d <= Radius) return false;
            float axial = Vector3.Dot(n, Unit);
            if (axial >= d * Sin) return true;
            n -= axial * Unit;
            n = Cos * n + (Sin * n.Length()) * Unit;
            var corner = Vector3.ConditionalSelect(Vector3.GreaterThan(n, Vector3.Zero), high, low);
            float norm = n.Length();
            return Vector3.Dot(n, A - corner) > Radius * norm && Vector3.Dot(n, B - corner) > EndRadius * norm;
        }
    }

    sealed partial class Obstacle {
        public bool Separated(int id, in Path world, Vector3 a, Vector3 b, float radius, float growth, ulong mask) {
            ref readonly var n = ref top[id];
            if (world.Outside(n.Low, n.High)) return true;
            if (n.Count == 0)
                return Separated(n.Start, world, a, b, radius, growth, mask) &&
                    Separated(n.Start + 1, world, a, b, radius, growth, mask);
            int g = n.Start;
            if (!Member(layout.Segments[g], mask, Faces.InPlay)) return true;
            // The same path in the group's frame, where lengths shrink by its scale.
            ref readonly var st = ref states[g];
            var la = Vector3.Transform(a, st.Inverse);
            var lb = Vector3.Transform(b, st.Inverse);
            var path = new Path(la, lb, radius / st.Scale, growth / st.Scale, Vector3.Distance(la, lb));
            return Clear(g, 0, path, st.Delta);
        }

        bool Clear(int g, int id, in Path path, float grow) {
            var nodes = states[g].Mode == Mode.Explicit ? posed[g] : layout.Segments[g].Nodes;
            ref readonly var node = ref nodes[id];
            if (path.Outside(node.Low - new Vector3(grow), node.High + new Vector3(grow))) return true;
            if (node.Count == 0) return Clear(g, node.Start, path, grow) && Clear(g, node.Start + 1, path, grow);
            var faces = layout.Segments[g].Faces;
            for (int i = node.Start; i < node.Start + node.Count; i++) {
                var t = faces[i];
                var a = Vertex(g, t.A);
                var b = Vertex(g, t.B);
                var c = Vertex(g, t.C);
                var normal = Vector3.Cross(b - a, c - a);
                float da = Vector3.Dot(path.A - a, normal);
                float db = Vector3.Dot(path.B - a, normal);
                float norm = normal.Length();
                if (MathF.Abs(da) > path.Radius * norm && MathF.Abs(db) > path.EndRadius * norm && da * db > 0)
                    continue;
                // A grazing segment may cross the plane beyond the triangle. Try
                // separating axes from the triangle corners to the tapered side.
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
