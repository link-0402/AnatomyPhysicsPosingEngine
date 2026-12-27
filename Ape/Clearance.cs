using System.Numerics;

namespace Ape;

/// <summary>Actor ID, piece index and caller-assigned bone region. Zero is the default region.</summary>
public readonly record struct Part(int Actor, int Piece, int Region = 0);

/// <summary>Centres and radii interpolate linearly. All coordinates and lengths are common-space metres.</summary>
public readonly record struct Sweep(Vector3 A, Vector3 B, float RadiusA, float RadiusB) {
    public static Sweep Ball(Vector3 center, float radius = 0) => new(center, center, radius, radius);
    public bool IsValid => RadiusA >= 0 && RadiusB >= 0 &&
        float.IsFinite(A.LengthSquared() + B.LengthSquared() + RadiusA + RadiusB);
}

public enum Quality {
    /// <summary>No usable scene, query or coverage.</summary>
    Unavailable,
    /// <summary>Ambiguous geometry or error interval straddling the allowed limit.</summary>
    Unknown,
    /// <summary>The whole interval is at or above the allowed limit.</summary>
    ProvenClear,
    /// <summary>The whole interval is below the allowed limit.</summary>
    ProvenInside
}

/// <summary>
/// Minimum signed gap over eligible parts and the sweep, positive outside.
/// Gap ± Error includes approximation and sampling. Part minimizes the estimate, not necessarily
/// the true gap in a tie or within error. Ignore Part when Gap is not finite.
/// With a region excluded, outside the body in play and nearest to a cap, Gap is a lower bound
/// only: the true gap can be larger than Gap + Error. Such an answer is never ProvenInside.
/// </summary>
public readonly record struct Clearance(float Gap, float Error, Part Part, Quality Quality) {
    public static Clearance Unavailable => new(float.NaN, float.PositiveInfinity, default, Quality.Unavailable);
    public static Clearance Unknown => new(float.NaN, float.PositiveInfinity, default, Quality.Unknown);

    /// <summary>
    /// Shift b away from a where their finite centrelines come nearest, capped at <paramref name="most"/> metres.
    /// Interpolate each radius there. Within <paramref name="ambiguous"/> metres use the supplied direction.
    /// </summary>
    public static Vector3 Separate(in Sweep a, in Sweep b, Vector3 fallback, float most, float ambiguous = .01f) {
        if (!a.IsValid || !b.IsValid || !(most > 0) || !(ambiguous >= 0)) return default;
        var (s, t) = GraspTube.Nearest(a.A, a.B, b.A, b.B);
        var apart = (b.A + (b.B - b.A) * t) - (a.A + (a.B - a.A) * s);
        float distance = apart.Length();
        float depth = float.Lerp(a.RadiusA, a.RadiusB, s) + float.Lerp(b.RadiusA, b.RadiusB, t) - distance;
        if (!(depth > 0)) return default;
        var away = distance > ambiguous ? apart / distance :
            fallback.LengthSquared() is > 0 and < float.PositiveInfinity ? Vector3.Normalize(fallback) : Vector3.UnitZ;
        return away * MathF.Min(depth, most);
    }

    /// <summary>Compare the whole interval to minus the allowed press-in, including equality on the clear side.</summary>
    public static Clearance From(float gap, float error, Part part, float compression) {
        if (!float.IsFinite(gap) || !(error >= 0) || !(compression >= 0 && float.IsFinite(compression)))
            return Unknown;
        var quality = (double)gap - error >= -compression ? Quality.ProvenClear :
            (double)gap + error < -compression ? Quality.ProvenInside : Quality.Unknown;
        return new(gap, error, part, quality);
    }
}

/// <summary>Read-only, allocation-free queries against one frozen scene. Never accept unknown or unavailable.</summary>
public interface IBodyClearance {
    BodySnapshot Snapshot { get; }

    /// <summary>
    /// Exclude exact actor/piece/region triples before minimization. Compression is nonnegative and changes only
    /// classification. Missing coverage or no eligible obstacle yields Unavailable. Error is per answer.
    /// </summary>
    Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0);
}

/// <summary>Bound the continuous sweep using at most 65 balls. Longer sweeps widen Error.</summary>
public abstract class SampledClearance(BodySnapshot snapshot) : IBodyClearance {
    public BodySnapshot Snapshot { get; } = snapshot;
    protected int BoundRevision { get; set; } = snapshot.Revision;
    protected abstract Clearance Ball(Vector3 center, float radius, ReadOnlySpan<Part> exclude, float compression);

    /// <summary>
    /// Whether every centre between a and b keeps the side the samples see, so that the signed
    /// distance is 1-Lipschitz there. Always true for closed solids; an open skin's sign can drift.
    /// </summary>
    protected virtual bool Steady(Vector3 a, Vector3 b, ReadOnlySpan<Part> exclude) => true;

    /// <inheritdoc/>
    public virtual Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        if (!Snapshot.IsComplete || BoundRevision != Snapshot.Revision || !sweep.IsValid ||
            !(compression >= 0 && float.IsFinite(compression)))
            return Clearance.Unavailable;
        float length = Vector3.Distance(sweep.A, sweep.B);
        float change = MathF.Abs(sweep.RadiusA - sweep.RadiusB);
        // When one end ball contains the other, it contains every intermediate ball as well.
        if (length <= change)
            return sweep.RadiusA >= sweep.RadiusB ? Ball(sweep.A, sweep.RadiusA, exclude, compression)
                                                  : Ball(sweep.B, sweep.RadiusB, exclude, compression);

        float travel = length + change;
        int steps = (int)Math.Clamp(MathF.Ceiling(travel / .002f), 1, 64);
        var a = Ball(sweep.A, sweep.RadiusA, exclude, compression);
        if (!float.IsFinite(a.Gap)) return a;
        var b = Ball(sweep.B, sweep.RadiusB, exclude, compression);
        if (!float.IsFinite(b.Gap)) return b;
        var best = a.Gap < b.Gap ? a : b;
        float error = MathF.Max(a.Error, b.Error);
        // A sample's gap can be a lower bound that its own answer did not call inside. The sweep
        // is inside only when some sample is.
        bool inside = a.Quality == Quality.ProvenInside || b.Quality == Quality.ProvenInside;
        float step = travel / steps;
        bool steady = true;

        // Bisect at most six times. The lower bounds from both ends hold everywhere
        // in an interval, so their average also holds, less the largest sample error.
        // That needs the side to hold between the samples; where it may not, bisect further.
        Span<(int Left, int Right, float A, float B)> stack = stackalloc (int, int, float, float)[7];
        stack[0] = (0, steps, a.Gap, b.Gap);
        int count = 1;
        while (count != 0) {
            var (left, right, ga, gb) = stack[--count];
            float lower = (ga + gb - (right - left) * step) * .5f;
            if (right - left == 1 || lower >= best.Gap - step * .5f) {
                if (Steady(Vector3.Lerp(sweep.A, sweep.B, (float)left / steps),
                    Vector3.Lerp(sweep.A, sweep.B, (float)right / steps), exclude)) continue;
                if (right - left == 1) {
                    steady = false;
                    continue;
                }
            }
            int mid = (left + right) / 2;
            float t = (float)mid / steps;
            var hit = Ball(Vector3.Lerp(sweep.A, sweep.B, t), float.Lerp(sweep.RadiusA, sweep.RadiusB, t),
                exclude, compression);
            if (!float.IsFinite(hit.Gap)) return hit;
            if (hit.Gap < best.Gap) best = hit;
            inside |= hit.Quality == Quality.ProvenInside;
            error = MathF.Max(error, hit.Error);
            stack[count++] = (mid, right, hit.Gap, gb);
            stack[count++] = (left, mid, ga, hit.Gap);
        }
        // A step whose side may change between its samples bounds nothing below.
        if (!steady) return new(best.Gap, float.PositiveInfinity, best.Part, Quality.Unknown);
        // On each remaining step the nearest endpoint is at most half a step away.
        var result = Clearance.From(best.Gap, error + step * .5f, best.Part, compression);
        return result.Quality == Quality.ProvenInside && !inside ? result with { Quality = Quality.Unknown } : result;
    }
}

/// <summary>Accept a certified cheap clearance only within the requested gap accuracy. Otherwise ask the finer provider.</summary>
public sealed class RefinedClearance : IBodyClearance {
    readonly IBodyClearance cheap, fine;
    readonly float maxCullError;
    public BodySnapshot Snapshot => cheap.Snapshot;

    /// <param name="cheap">First test. A collision here never decides the result.</param>
    /// <param name="fine">Deciding test for the same scene.</param>
    /// <param name="maxCullError">Largest cheap error worth keeping, in metres. Use infinity for classification alone.</param>
    public RefinedClearance(IBodyClearance cheap, IBodyClearance fine, float maxCullError = .005f) {
        if (!ReferenceEquals(cheap.Snapshot, fine.Snapshot))
            throw new ArgumentException("Both providers must use the same snapshot.");
        if (!(maxCullError >= 0)) throw new ArgumentOutOfRangeException(nameof(maxCullError));
        this.maxCullError = maxCullError;
        this.cheap = cheap;
        this.fine = fine;
    }

    /// <inheritdoc/>
    public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        var result = cheap.Query(sweep, exclude, compression);
        return result.Quality == Quality.ProvenClear && result.Error <= maxCullError
            ? result : fine.Query(sweep, exclude, compression);
    }
}
