using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// A limb swung whole about the line from its root to its end, the way a drag's Bend turns it, as little as brings it out of a body: the end
/// stays exactly where it is and the middle joint keeps its bend, so the swing follows the body's surface smoothly as the aim moves. What sinks
/// how much is the caller's (<see cref="LimbClear"/>); the turning, the root's range and the search are here.
/// </summary>
internal sealed class SwingOut
{
    /// <summary>The least a radian costs, in metres sunk, so that the smallest swing that brings the limb out is taken.</summary>
    public const float Turning = 5e-4f;

    // The scan's step in degrees.
    private const float Scan = 2.5f;

    // The swing kept is left for no less than this, in metres.
    private const float Noise = 2e-4f;

    // Float noise in degrees.
    private const float Inside = 1e-3f;
    private const float Rad = MathF.PI / 180;

    private readonly PoseRig skeleton;
    private readonly MotionTransform[] local, model;
    private readonly int root;
    private readonly Vector3 axis;
    private readonly Quaternion above, turn, rest;
    private readonly MotionTransform kept;
    private readonly Vector3 from, now;
    private readonly JointLimit? range;

    /// <param name="local">The pose's local transforms, changed in place and kept in step with <paramref name="model"/>.</param>
    /// <param name="line">From the limb's root to its end, model space, not zero.</param>
    /// <param name="start">The root's local turn where the drag began: its range takes that in, and where it stands now.</param>
    public SwingOut(PoseRig skeleton, MotionTransform[] local, MotionTransform[] model, int root, Vector3 line, Quaternion start)
    {
        (this.skeleton, this.local, this.model, this.root) = (skeleton, local, model, root);
        axis = Vector3.Normalize(line);
        var parent = skeleton.Bones[root].Parent;
        above = parent >= 0 ? Quaternion.Normalize(model[parent].Rotation) : Quaternion.Identity;
        (turn, kept) = (Quaternion.Normalize(model[root].Rotation), local[root]);
        rest = skeleton.Bones[root].Reference.Rotation;
        (from, now) = (JointLimits.Angles(rest, start), JointLimits.Angles(rest, kept.Rotation));
        range = JointLimits.For(skeleton, root);
    }

    /// <summary>
    /// The swing (radians) that costs least, left in the pose; 0 with the pose as it was when none costs less. A swing costs the depth it leaves and
    /// <paramref name="price"/>, both in metres, the latter for each radian: the depth it has to win to be worth that turn. <paramref name="sunk"/> adds
    /// to the number it is given the squares of the depths the pose as it stands sinks, in metres, and may stop once a number under zero has come up to
    /// it; <paramref name="may"/> says whether that pose may be. The swing <paramref name="last"/> kept (0 for none) is followed to the best near it, and any other costs the way from there too,
    /// <paramref name="stay"/> for each radian. Those are tried every <see cref="Scan"/>° outward to <paramref name="most"/> (radians) either way, and at
    /// the edges of what may be, then narrowed about the best; the best of all it tried is taken.
    /// </summary>
    public float Least(Func<bool> may, Func<float, float> sunk, float stay, float last, float most, float price = Turning)
    {
        bool May(float angle)
        {
            var rotation = Quaternion.Normalize(Quaternion.Inverse(above) * Quaternion.CreateFromAxisAngle(axis, angle) * turn);
            if (range is { } limit && JointLimits.Angles(rest, rotation) is var angles &&
                JointLimits.Excess(limit, angles, from) > Inside && JointLimits.Excess(limit, angles, now) > Inside)
                return false;
            local[root] = kept with { Rotation = rotation };
            PinSolver.Refresh(skeleton, local, model, root);
            return may();
        }
        // The swing followed, once there is one: what any other costs the way from.
        float? followed = null;
        // A swing that costs more than the limit is given up as soon as that shows, and is told as the limit or more.
        float Cost(float angle, float limit = float.PositiveInfinity)
        {
            if (!May(angle))
                return float.PositiveInfinity;
            var way = price * MathF.Abs(angle) + (followed is { } near ? stay * MathF.Abs(angle - near) + Noise : 0);
            if (!float.IsFinite(limit))
                return way + MathF.Sqrt(sunk(0));
            var room = MathF.Max(0, limit - way);
            return sunk(-room * room) is var over && over < 0 ? way + MathF.Sqrt(over + room * room) : MathF.Max(limit, way);
        }
        // Golden section about a swing, a scan step either way.
        (float Swing, float Cost) Narrow(float best, float lowest)
        {
            var (a, b) = (MathF.Max(best - Scan * Rad, -most), MathF.Min(best + Scan * Rad, most));
            var (c, d) = (b - .618034f * (b - a), a + .618034f * (b - a));
            var (costC, costD) = (Cost(c), Cost(d));
            for (var i = 0; ; i++)
            {
                if (costC < lowest)
                    (best, lowest) = (c, costC);
                if (costD < lowest)
                    (best, lowest) = (d, costD);
                if (i == 11)
                    break;
                // Of the two places inside, one is one of the next two.
                if (costC < costD)
                {
                    (b, d, costD) = (d, c, costC);
                    c = b - .618034f * (b - a);
                    costC = Cost(c);
                }
                else
                {
                    (a, c, costC) = (c, d, costD);
                    d = a + .618034f * (b - a);
                    costD = Cost(d);
                }
            }
            var middle = (a + b) / 2;
            return Cost(middle) is var found && found < lowest ? (middle, found) : (best, lowest);
        }
        var (best, lowest, cost) = (0f, float.PositiveInfinity, 0f);
        if (last != 0)
        {
            best = Math.Clamp(last, -most, most);
            lowest = Cost(best);
            for (var moved = Scan * Rad; moved >= .98f * Scan * Rad;)
            {
                var from = best;
                (best, lowest) = Narrow(from, lowest);
                moved = MathF.Abs(best - from);
            }
            if (float.IsFinite(lowest))
                followed = best;
        }
        void Take(float angle)
        {
            cost = Cost(angle, lowest);
            if (cost < lowest)
                (best, lowest) = (angle, cost);
        }
        Take(0);
        // Outward from none, both ways at each step, as long as a wider swing isn't dearer by its price alone.
        var before = (On: float.IsFinite(cost), Back: float.IsFinite(cost));
        for (var step = Scan * Rad; step <= most + 1e-6f && price * step < lowest; step += Scan * Rad)
            for (var side = 1; side >= -1; side -= 2)
            {
                var angle = side * step;
                Take(angle);
                ref var was = ref side > 0 ? ref before.On : ref before.Back;
                if (float.IsFinite(cost) == was)
                    continue;
                // The best that may be often lies right at the range's edge, between two steps.
                var (inside, outside) = was ? (angle - side * Scan * Rad, angle) : (angle, angle - side * Scan * Rad);
                was = !was;
                for (var i = 0; i < 12; i++)
                    if ((inside + outside) / 2 is var middle && May(middle))
                        inside = middle;
                    else
                        outside = middle;
                Take(inside);
            }
        if (best != followed)
            (best, _) = Narrow(best, lowest);
        if (best != 0)
            Cost(best);
        else
        {
            local[root] = kept;
            PinSolver.Refresh(skeleton, local, model, root);
        }
        return best;
    }
}
