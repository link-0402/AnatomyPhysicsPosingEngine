using System.Numerics;

namespace LinkIk;

/// <summary>
/// Bone-local centres and radii in model metres at unit bone scale, before root scaling. FitError
/// bounds the difference in signed gap between this part's capsule set and posed mesh in world
/// metres at unit bone scale, before the extra uncertainty from approximating scaled balls.
/// Leave infinite for an uncalibrated fit.
/// </summary>
public readonly record struct Capsule(Part Part, int BoneA, Vector3 A, float RadiusA,
    int BoneB, Vector3 B, float RadiusB, float FitError = float.PositiveInfinity);

/// <summary>Caller-fitted convex hulls of pairs of balls. Every eligible piece needs coverage.</summary>
public sealed class CapsuleBody : SampledClearance {
    readonly record struct Link(Part Part, Vector3 A, Vector3 B, float RadiusA, float RadiusB, float Error);
    readonly Link[] links;
    readonly Part[] missing;
    readonly Capsule[] source;
    // Regions on both sides of a cut whose cap cannot be built.
    readonly (Part Owner, Part Neighbour)[] uncapped;
    // Per region, in the order Rebind walks them: every bone with weight on its skin. Per body:
    // each bone's scale at rest, or NaN when its reference is not a turn times one scale.
    readonly int[][] regionBones;
    readonly float[][] restScale;
    int linkCount, missingCount;

    public CapsuleBody(BodySnapshot snapshot, ReadOnlySpan<Capsule> capsules) : base(snapshot) {
        source = capsules.ToArray();
        links = new Link[source.Length];
        List<(Part, Part)> cuts = [];
        List<int[]> bones = [];
        restScale = new float[snapshot.Bodies.Length][];
        for (int p = 0; p < snapshot.Bodies.Length; p++) {
            var pose = snapshot.Bodies[p];
            var body = pose.Body;
            var rest = restScale[p] = new float[body.Bones.Length];
            for (int b = 0; b < rest.Length; b++)
                rest[b] = Similar(body.Bones[b].Reference, out float scale) ? scale : float.NaN;
            for (int i = 0; i < body.Pieces.Length; i++) {
                var split = body.Split(i);
                foreach (var region in split.Regions) {
                    HashSet<int> used = [];
                    foreach (var t in region.Faces)
                        foreach (int v in (ReadOnlySpan<int>)[t.A, t.B, t.C])
                            foreach (var w in body.Weights(v))
                                if (w.Weight > 0) used.Add(w.Bone);
                    bones.Add([.. used]);
                }
                foreach (var pair in split.Pairs)
                    if (!pair.Valid)
                        cuts.Add((new(pose.Actor, i, split.Regions[pair.Owner].Id),
                            new(pose.Actor, i, split.Regions[pair.Neighbour].Id)));
            }
        }
        regionBones = bones.ToArray();
        missing = new Part[regionBones.Length];
        uncapped = cuts.ToArray();
        Rebind();
    }

    /// <summary>Refresh endpoints and scale bounds after a frame bind, without allocating.</summary>
    public void Rebind() {
        BoundRevision = Snapshot.Revision;
        linkCount = missingCount = 0;
        if (!Snapshot.IsComplete) return;
        int slot = 0;
        for (int p = 0; p < Snapshot.Bodies.Length; p++) {
            var pose = Snapshot.Bodies[p];
            for (int i = 0; i < pose.Body.Pieces.Length; i++)
            foreach (var region in pose.Body.Regions(i)) {
                var used = regionBones[slot++];
                if (pose.Body.Pieces[i].Mode == PieceMode.Ignore) continue;
                var part = new Part(pose.Actor, i, region.Id);
                // A capsule follows its two end bones only. Its fit holds while every bone that
                // moves this region's skin carries the same single scale; a bone scaled on its
                // own moves the skin without the capsule, by an amount the fit cannot bound.
                bool reliable = pose.Body.Reliable(i) && Uniform(pose.Model, restScale[p], used);
                int start = linkCount;
                foreach (var c in source) {
                    if (c.Part != part) continue;
                    if ((uint)c.BoneA >= pose.Model.Length || (uint)c.BoneB >= pose.Model.Length ||
                        !(c.FitError >= 0 && c.RadiusA >= 0 && c.RadiusB >= 0)) {
                        linkCount = start;
                        break;
                    }
                    var ma = pose.Model[c.BoneA] * pose.ModelToWorld;
                    var mb = pose.Model[c.BoneB] * pose.ModelToWorld;
                    var a = Vector3.Transform(c.A, ma);
                    var b = Vector3.Transform(c.B, mb);
                    // Each end ball becomes an ellipsoid between balls scaled by the least and
                    // largest singular values of its bone's full linear map, bone scale included.
                    var (lowA, highA) = Stretch(ma);
                    var (lowB, highB) = Stretch(mb);
                    float bone = MathF.Max(1, MathF.Max(Stretch(pose.Model[c.BoneA]).High, Stretch(pose.Model[c.BoneB]).High));
                    if (!float.IsFinite(a.LengthSquared() + b.LengthSquared() + c.RadiusA * highA + c.RadiusB * highB + bone)) {
                        linkCount = start;
                        break;
                    }
                    float dilation = MathF.Max((highA - lowA) * c.RadiusA, (highB - lowB) * c.RadiusB) * .5f;
                    // The last term covers bone scales that differ within Uniform's tolerance.
                    float error = reliable ? c.FitError * bone + dilation + 1e-5f : float.PositiveInfinity;
                    links[linkCount++] = new(part, a, b, (lowA + highA) * .5f * c.RadiusA,
                        (lowB + highB) * .5f * c.RadiusB, error);
                }
                if (linkCount == start) missing[missingCount++] = part;
            }
        }
    }

    protected override Clearance Ball(Vector3 center, float radius, ReadOnlySpan<Part> exclude, float compression) {
        foreach (var part in missing.AsSpan(0, missingCount))
            if (!exclude.Contains(part)) return Clearance.Unavailable;
        foreach (var (owner, neighbour) in uncapped)
            if (exclude.Contains(owner) != exclude.Contains(neighbour)) return Clearance.Unknown;

        float best = float.PositiveInfinity, error = 0;
        Part nearest = default;
        var span = links.AsSpan(0, linkCount);
        foreach (ref readonly var link in span) {
            if (exclude.Contains(link.Part)) continue;
            float gap = Signed(center, link) - radius;
            if (!float.IsFinite(gap)) return Clearance.Unknown;
            if (gap < best) (best, nearest) = (gap, link.Part);
            error = MathF.Max(error, link.Error);
        }
        if (float.IsPositiveInfinity(best)) return Clearance.Unavailable;

        // Regions of one piece are measured as their union. Where the centre may lie inside one
        // region and another region of the same piece comes nearer than that depth, the union
        // can be deeper than either capsule set says, so no lower bound is known.
        foreach (ref readonly var inner in span) {
            if (exclude.Contains(inner.Part)) continue;
            float depth = inner.Error - Signed(center, inner);
            if (!(depth > 0)) continue;
            foreach (ref readonly var other in span)
                if (other.Part.Actor == inner.Part.Actor && other.Part.Piece == inner.Part.Piece &&
                    other.Part.Region != inner.Part.Region && !exclude.Contains(other.Part) &&
                    Signed(center, other) - other.Error < depth)
                    return new(best, float.PositiveInfinity, nearest, Quality.Unknown);
        }
        return Clearance.From(best, error, nearest, compression);
    }

    // Do all these bones carry one scale, relative to their rest?
    static bool Uniform(ReadOnlySpan<Matrix4x4> model, float[] rest, int[] bones) {
        float low = float.PositiveInfinity, high = 0;
        foreach (int b in bones) {
            if (!Similar(model[b], out float scale)) return false;
            scale /= rest[b];
            if (!(scale > 0)) return false;
            low = MathF.Min(low, scale);
            high = MathF.Max(high, scale);
        }
        return high - low <= 2e-5f * high;
    }

    // Is the linear part a turn or a mirror times one scale? Its rows are then equally long and square.
    static bool Similar(in Matrix4x4 m, out float scale) {
        float a = m.M11 * m.M11 + m.M12 * m.M12 + m.M13 * m.M13;
        float d = m.M21 * m.M21 + m.M22 * m.M22 + m.M23 * m.M23;
        float f = m.M31 * m.M31 + m.M32 * m.M32 + m.M33 * m.M33;
        float b = m.M11 * m.M21 + m.M12 * m.M22 + m.M13 * m.M23;
        float c = m.M11 * m.M31 + m.M12 * m.M32 + m.M13 * m.M33;
        float e = m.M21 * m.M31 + m.M22 * m.M32 + m.M23 * m.M33;
        float mean = (a + d + f) / 3, slack = 2e-5f * mean;
        scale = MathF.Sqrt(mean);
        return mean > 0 && MathF.Abs(a - mean) <= slack && MathF.Abs(d - mean) <= slack && MathF.Abs(f - mean) <= slack &&
            MathF.Abs(b) <= slack && MathF.Abs(c) <= slack && MathF.Abs(e) <= slack;
    }

    // Least and largest singular values of the linear part, from the eigenvalues of its Gram matrix.
    internal static (float Low, float High) Stretch(in Matrix4x4 m) {
        double a = (double)m.M11 * m.M11 + (double)m.M12 * m.M12 + (double)m.M13 * m.M13;
        double d = (double)m.M21 * m.M21 + (double)m.M22 * m.M22 + (double)m.M23 * m.M23;
        double f = (double)m.M31 * m.M31 + (double)m.M32 * m.M32 + (double)m.M33 * m.M33;
        double b = (double)m.M11 * m.M21 + (double)m.M12 * m.M22 + (double)m.M13 * m.M23;
        double c = (double)m.M11 * m.M31 + (double)m.M12 * m.M32 + (double)m.M13 * m.M33;
        double e = (double)m.M21 * m.M31 + (double)m.M22 * m.M32 + (double)m.M23 * m.M33;
        double mean = (a + d + f) / 3;
        double off = b * b + c * c + e * e;
        double spread = ((a - mean) * (a - mean) + (d - mean) * (d - mean) + (f - mean) * (f - mean) + 2 * off) / 6;
        if (!(spread > 1e-24 * mean * mean)) {
            float s = (float)Math.Sqrt(Math.Max(0, mean));
            return (s, s);
        }
        double root = Math.Sqrt(spread);
        // Symmetric 3x3 eigenvalues by the trigonometric method.
        double ia = (a - mean) / root, id = (d - mean) / root, iff = (f - mean) / root;
        double ib = b / root, ic = c / root, ie = e / root;
        double det = ia * (id * iff - ie * ie) - ib * (ib * iff - ie * ic) + ic * (ib * ie - id * ic);
        double phi = Math.Acos(Math.Clamp(det / 2, -1, 1)) / 3;
        double largest = mean + 2 * root * Math.Cos(phi);
        double least = mean + 2 * root * Math.Cos(phi + 2 * Math.PI / 3);
        // Widen by a little rounding so the ellipsoid stays between the two balls.
        return ((float)Math.Sqrt(Math.Max(0, least)) * (1 - 1e-6f), (float)Math.Sqrt(largest) * (1 + 1e-6f));
    }

    // Minimize distance to the moving centre minus its linearly changing radius.
    // The stationarity condition shifts the projection toward the larger end.
    static float Signed(Vector3 point, in Link link) {
        var axis = link.B - link.A;
        var offset = point - link.A;
        float length2 = axis.LengthSquared();
        float delta = link.RadiusB - link.RadiusA;
        if (length2 <= delta * delta)
            return delta >= 0 ? Vector3.Distance(point, link.B) - link.RadiusB : offset.Length() - link.RadiusA;
        float t = Vector3.Dot(axis, offset) / length2;
        if (delta != 0) {
            float height = (offset - t * axis).Length();
            t += height * delta / MathF.Sqrt(length2 * (length2 - delta * delta));
        }
        t = Math.Clamp(t, 0, 1);
        return (offset - t * axis).Length() - float.Lerp(link.RadiusA, link.RadiusB, t);
    }
}
