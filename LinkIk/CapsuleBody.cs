using System.Numerics;

namespace LinkIk;

/// <summary>
/// Bone-local centres and model-space radii before root scaling. FitError bounds the difference
/// in signed gap between this part's capsule set and posed mesh in world metres, before the extra
/// uncertainty from approximating scaled balls. Leave infinite for an uncalibrated fit.
/// </summary>
public readonly record struct Capsule(Part Part, int BoneA, Vector3 A, float RadiusA,
    int BoneB, Vector3 B, float RadiusB, float FitError = float.PositiveInfinity);

/// <summary>Caller-fitted convex hulls of pairs of balls. Every eligible piece needs coverage.</summary>
public sealed class CapsuleBody : SampledClearance {
    readonly record struct Link(Part Part, Vector3 A, Vector3 B, float RadiusA, float RadiusB, float Error);
    readonly Link[] links;
    readonly Part[] missing;
    readonly Capsule[] source;
    int linkCount, missingCount;

    public CapsuleBody(BodySnapshot snapshot, ReadOnlySpan<Capsule> capsules) : base(snapshot) {
        source = capsules.ToArray();
        links = new Link[source.Length];
        int count = 0;
        foreach (var pose in snapshot.Bodies)
            for (int i = 0; i < pose.Body.Pieces.Length; i++) count += pose.Body.Regions(i).Length;
        missing = new Part[count];
        Rebind();
    }

    /// <summary>Refresh endpoints and scale bounds after a frame bind, without allocating.</summary>
    public void Rebind() {
        BoundRevision = Snapshot.Revision;
        linkCount = missingCount = 0;
        if (!Snapshot.IsComplete) return;
        foreach (var pose in Snapshot.Bodies) {
            var scale = Vector3.Abs(pose.RootScale);
            float low = MathF.Min(scale.X, MathF.Min(scale.Y, scale.Z));
            float high = MathF.Max(scale.X, MathF.Max(scale.Y, scale.Z));
            float mean = (low + high) / 2;
            for (int i = 0; i < pose.Body.Pieces.Length; i++)
            foreach (var region in pose.Body.Regions(i)) {
                if (pose.Body.Pieces[i].Mode == PieceMode.Ignore) continue;
                var part = new Part(pose.Actor, i, region.Id);
                int start = linkCount;
                foreach (var c in source) {
                    if (c.Part != part) continue;
                    if ((uint)c.BoneA >= pose.Model.Length || (uint)c.BoneB >= pose.Model.Length ||
                        !(c.FitError >= 0 && c.RadiusA >= 0 && c.RadiusB >= 0)) {
                        linkCount = start;
                        break;
                    }
                    var a = Vector3.Transform(c.A, pose.Model[c.BoneA] * pose.ModelToWorld);
                    var b = Vector3.Transform(c.B, pose.Model[c.BoneB] * pose.ModelToWorld);
                    if (!float.IsFinite(a.LengthSquared() + b.LengthSquared() + (c.RadiusA + c.RadiusB) * high)) {
                        linkCount = start;
                        break;
                    }
                    // Every ellipsoid lies between balls scaled by the smallest and largest axes.
                    float dilation = (high - low) * .5f * MathF.Max(c.RadiusA, c.RadiusB);
                    float error = region.Reliable ? c.FitError + dilation + 2e-6f : float.PositiveInfinity;
                    links[linkCount++] = new(part, a, b, mean * c.RadiusA, mean * c.RadiusB, error);
                }
                if (linkCount == start) missing[missingCount++] = part;
            }
        }
    }

    protected override Clearance Ball(Vector3 center, float radius, ReadOnlySpan<Part> exclude, float compression) {
        foreach (var part in missing.AsSpan(0, missingCount))
            if (!exclude.Contains(part)) return Clearance.Unavailable;

        float best = float.PositiveInfinity, error = 0;
        Part nearest = default;
        foreach (ref readonly var link in links.AsSpan(0, linkCount)) {
            if (exclude.Contains(link.Part)) continue;
            float gap = Signed(center, link) - radius;
            if (!float.IsFinite(gap)) return Clearance.Unknown;
            if (gap < best) (best, nearest) = (gap, link.Part);
            error = MathF.Max(error, link.Error);
        }
        return float.IsPositiveInfinity(best) ? Clearance.Unavailable :
            Clearance.From(best, error, nearest, compression);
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
