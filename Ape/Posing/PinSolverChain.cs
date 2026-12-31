using System.Numerics;

namespace Ape.Posing;

public static partial class PinSolver
{
    /// <summary>
    /// Fit a positive rotation about a model unit axis, capped in radians. Radius vectors from the pivot,
    /// requested displacements and damping in metres. Weights scale each pull without changing its leverage.
    /// </summary>
    public static float FitAxis(Vector3 axis, ReadOnlySpan<Vector3> radii, ReadOnlySpan<Vector3> errors,
        ReadOnlySpan<float> weights, float damping, float gain, float most)
    {
        if (errors.Length != radii.Length || weights.Length != radii.Length || !(most > 0)) return 0;
        float torque = 0, leverage = 0;
        for (int i = 0; i < radii.Length; i++)
        {
            var tangent = Vector3.Cross(axis, radii[i]);
            torque += Vector3.Dot(tangent, errors[i]) * weights[i];
            leverage += tangent.LengthSquared();
        }
        float angle = gain * torque / (leverage + damping * damping);
        return float.IsFinite(angle) ? Math.Clamp(angle, 0, most) : 0;
    }

    // Leave nearly parallel links alone. Tiny corrections at the root accumulate at the tip.
    internal static Quaternion AimTurn(Vector3 from, Vector3 to) =>
        from.LengthSquared() < 1e-10f || to.LengthSquared() < 1e-10f ||
        Vector3.Dot(Vector3.Normalize(from), Vector3.Normalize(to)) > .99999f
            ? Quaternion.Identity : TwoBone.Between(from, to);

    /// <summary>
    /// Bend toward a point held at a fraction of the line's length, including the tip. A positive reach
    /// first brings the model goal within that many metres of the shoulder. One limit in radians and one
    /// parent-first model delta per link. A zero limit pins a joint. The caller retains the original goal.
    /// </summary>
    public static bool BendAt(ReadOnlySpan<Vector3> chain, float along, Vector3 goal, Vector3 shoulder, float reach,
        ReadOnlySpan<float> limits, Span<Quaternion> turns)
    {
        int links = chain.Length - 1;
        if (turns.Length < links || limits.Length != links || !Finite(goal) || !Finite(shoulder) ||
            !float.IsFinite(along + reach) || reach < 0 || !HeldPoint(chain, along, out int last, out var end)) return false;
        foreach (float limit in limits)
            if (limit is not (>= 0 and < float.PositiveInfinity)) return false;
        if (reach > 0) goal = BodyReach.Within(goal, shoulder, reach);
        var held = end;
        var bend = Vector3.Zero;
        for (int pass = 0; pass < CcdPasses; pass++)
        {
            float miss = Vector3.DistanceSquared(held, goal);
            if (miss <= CcdTolerance * CcdTolerance) break;
            var change = MissingTurn(held - chain[0], goal - chain[0]);
            if (change == default) break;
            var candidate = bend + change / links;
            var at = BentPoint(chain, last, end, candidate, limits);
            if (!(Vector3.DistanceSquared(at, goal) < miss)) break;
            bend = candidate;
            held = at;
        }
        for (int i = 0; i < links; i++) turns[i] = Limited(bend, limits[i]);
        return true;
    }

    /// <summary>
    /// For a driven chain, take one correction toward the goal. Supply the whole current bend and keep
    /// the resulting pull, both axis times radians in model space. Offset is from the bent line to the
    /// held surface. The caller sets the fraction per step and the maximum pull in radians.
    /// </summary>
    public static bool BendAt(ReadOnlySpan<Vector3> chain, float along, Vector3 goal, Vector3 shoulder, float reach,
        Vector3 bend, Vector3 offset, float step, float pullMost, ref Vector3 pull)
    {
        if (!Finite(goal) || !Finite(shoulder) || !float.IsFinite(along + reach + bend.LengthSquared() +
            offset.LengthSquared() + pull.LengthSquared() + pullMost) || reach < 0 || pullMost < 0 ||
            step is not (>= 0 and <= 1) || !HeldPoint(chain, along, out int last, out var end)) return false;
        if (reach > 0) goal = BodyReach.Within(goal, shoulder, reach);
        var held = BentPoint(chain, last, end, bend / (chain.Length - 1), []) + offset;
        var change = MissingTurn(held - chain[0], goal - chain[0]);
        if (change != default) pull = BodyReach.Within(pull + change * step, default, pullMost);
        return true;
    }

    private static bool HeldPoint(ReadOnlySpan<Vector3> chain, float along, out int last, out Vector3 end)
    {
        last = 0;
        end = default;
        int links = chain.Length - 1;
        float length = 0;
        for (int i = 0; i < links; i++)
            length += Vector3.Distance(chain[i], chain[i + 1]);
        if (length is not (>= 1e-5f and < float.PositiveInfinity)) return false;
        float left = Math.Clamp(along, 0, 1) * length;
        while (last < links - 1)
        {
            float piece = Vector3.Distance(chain[last], chain[last + 1]);
            if (left <= piece) break;
            left -= piece;
            last++;
        }
        var link = chain[last + 1] - chain[last];
        end = chain[last] + (link.LengthSquared() > 1e-10f ? Vector3.Normalize(link) * MathF.Min(left, link.Length()) : default);
        return true;
    }

    // Work back up from the held point. The part beyond it has no leverage.
    private static Vector3 BentPoint(ReadOnlySpan<Vector3> chain, int last, Vector3 at, Vector3 by, ReadOnlySpan<float> limits)
    {
        for (int i = last; i >= 0; i--)
            at = chain[i] + Vector3.Transform(at - chain[i], Limited(by, limits.IsEmpty ? float.PositiveInfinity : limits[i]));
        return at;
    }

    private static Quaternion Limited(Vector3 by, float limit)
    {
        float angle = by.Length();
        return angle < 1e-6f || limit == 0 ? Quaternion.Identity :
            Quaternion.CreateFromAxisAngle(by / angle, MathF.Min(angle, limit));
    }

    private static Vector3 MissingTurn(Vector3 from, Vector3 to)
    {
        var missing = AimTurn(from, to);
        var axis = new Vector3(missing.X, missing.Y, missing.Z);
        if (axis.LengthSquared() < 1e-12f) return default;
        float angle = 2 * MathF.Acos(Math.Clamp(missing.W, -1, 1));
        if (angle > MathF.PI) angle -= MathF.Tau;
        return Vector3.Normalize(axis) * angle;
    }

    /// <summary>A polyline's length along its straight pieces.</summary>
    public static float PathLength(ReadOnlySpan<Vector3> path)
    {
        float length = 0;
        for (int i = 1; i < path.Length; i++) length += Vector3.Distance(path[i - 1], path[i]);
        return length;
    }

    /// <summary>
    /// Sample a model polyline by distance in metres along its straight pieces. Round either side of each
    /// corner by at most round metres and continue straight beyond either end.
    /// </summary>
    public static Vector3 PathPoint(ReadOnlySpan<Vector3> path, float round, float distance) => PathPoint(path, round, distance, out _);

    /// <summary>The same with the unit way the path goes on there, Z for a path without length.</summary>
    public static Vector3 PathPoint(ReadOnlySpan<Vector3> path, float round, float distance, out Vector3 way)
    {
        way = Vector3.UnitZ;
        if (path.Length < 2) return path.IsEmpty ? default : path[0];
        float at = 0;
        for (int i = 0; i < path.Length - 1; i++)
        {
            var delta = path[i + 1] - path[i];
            float length = delta.Length();
            if (length > 1e-6f) way = delta / length;
            float end = at + length;
            if (i + 2 < path.Length)
            {
                var next = path[i + 2] - path[i + 1];
                float after = next.Length();
                float r = MathF.Min(round, MathF.Min(length, after) * .45f);
                if (r >= 1e-4f && MathF.Abs(distance - end) < r)
                {
                    float t = (distance - (end - r)) / (2 * r);
                    var b = path[i + 1];
                    var (into, out_) = (way, next / after);
                    way = TwoBone.Unit(Vector3.Lerp(into, out_, t), out_);
                    return Vector3.Lerp(Vector3.Lerp(b - into * r, b, t), Vector3.Lerp(b, b + out_ * r, t), t);
                }
            }
            if (distance < end) return path[i] + way * (distance - at);
            at = end;
        }
        return path[^1] + way * (distance - at);
    }

    /// <summary>
    /// Follow a rounded path, turning the remaining chain at each joint before shortening the link.
    /// Joints, original and mapped distances include the tip. Turns are absolute model rotations in and out,
    /// one per link. Retained receives the fraction of length left on each link. Use separate buffers.
    /// </summary>
    public static bool FollowPath(ReadOnlySpan<Vector3> path, float round, ReadOnlySpan<float> along,
        ReadOnlySpan<float> mapped, float weight, Span<Vector3> joints, Span<Quaternion> turns, Span<float> retained)
    {
        int count = joints.Length;
        if (path.Length < 2 || count < 2 || along.Length != count || mapped.Length != count || turns.Length < count - 1 ||
            retained.Length < count - 1 || round is not (>= 0 and < float.PositiveInfinity) || weight is not (>= 0 and <= 1) ||
            path.Overlaps(joints) || along.Overlaps(retained) || mapped.Overlaps(retained)) return false;
        foreach (var p in path)
            if (!float.IsFinite(p.LengthSquared())) return false;
        for (int i = 0; i < count; i++)
            if (!float.IsFinite(joints[i].LengthSquared()) || !float.IsFinite(along[i] + mapped[i]) ||
                i > 0 && (along[i] < along[i - 1] || !ReachMath.Valid(turns[i - 1]))) return false;

        for (int i = 0; i + 1 < count; i++)
        {
            retained[i] = 1;
            var here = joints[i];
            var now = joints[i + 1] - here;
            var want = PathPoint(path, round, mapped[i + 1]) - here;
            if (now.LengthSquared() < 1e-10f) continue;
            // A target on the pivot gives no turn, but still shortens the link.
            if (want.LengthSquared() >= 1e-10f)
            {
                var by = Quaternion.Slerp(Quaternion.Identity, AimTurn(now, want), weight);
                for (int j = i + 1; j < count; j++)
                {
                    joints[j] = here + Vector3.Transform(joints[j] - here, by);
                    turns[j - 1] = Quaternion.Normalize(by * turns[j - 1]);
                }
            }
            float length = along[i + 1] - along[i], placed = mapped[i + 1] - mapped[i];
            if (length < 1e-5f || MathF.Abs(placed - length) < 1e-6f) continue;
            float keep = Math.Clamp(placed / length, .02f, 1);
            retained[i] = keep;
            var shift = (joints[i + 1] - here) * (keep - 1);
            for (int j = i + 1; j < count; j++) joints[j] += shift;
        }
        return true;
    }
}
