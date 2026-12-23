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

    // The swing kept is left for one that costs under this share of it, and by no less than a tenth of a millimetre (metres).
    private const float Better = .8f, Noise = 1e-4f;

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
    /// to the number it is given the squares of the depths the pose as it stands sinks, in metres; <paramref name="may"/> says whether that pose may
    /// be. Tried every <see cref="Scan"/>° outward to <paramref name="most"/> (radians) either way, or only to the <paramref name="side"/> (1 or -1)
    /// asked for, and at the edges of what may be, then narrowed about the best; the best of all it tried is taken. The swing
    /// <paramref name="last"/> kept (0 for none), followed to the best near it, stays until another costs less than <see cref="Better"/> of it.
    /// </summary>
    public float Least(Func<bool> may, Func<float, float> sunk, int side, float last, float most, float price = Turning)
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
        float Cost(float angle) => May(angle) ? MathF.Sqrt(sunk(0)) + price * MathF.Abs(angle) : float.PositiveInfinity;
        // Golden section about a swing, a scan step either way.
        (float Swing, float Cost) Narrow(float best, float lowest)
        {
            var (a, b) = (MathF.Max(best - Scan * Rad, side > 0 ? 0 : -most), MathF.Min(best + Scan * Rad, side < 0 ? 0 : most));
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
        var (best, lowest, cost) = (0f, Cost(0), 0f);
        void Take(float angle)
        {
            cost = Cost(angle);
            if (cost < lowest)
                (best, lowest) = (angle, cost);
        }
        // Outward from none, both ways at each step, as long as a wider swing isn't dearer by its price alone.
        var before = (On: float.IsFinite(lowest), Back: float.IsFinite(lowest));
        for (var step = Scan * Rad; step <= most + 1e-6f && price * step < lowest; step += Scan * Rad)
            foreach (var angle in side == 0 ? [step, -step] : new[] { side * step })
            {
                Take(angle);
                ref var was = ref angle > 0 ? ref before.On : ref before.Back;
                if (float.IsFinite(cost) == was)
                    continue;
                // The best that may be often lies right at the range's edge, between two steps.
                var (inside, outside) = was ? (angle - MathF.Sign(angle) * Scan * Rad, angle) : (angle, angle - MathF.Sign(angle) * Scan * Rad);
                was = !was;
                for (var i = 0; i < 12; i++)
                    if ((inside + outside) / 2 is var middle && May(middle))
                        inside = middle;
                    else
                        outside = middle;
                Take(inside);
            }
        (best, lowest) = Narrow(best, lowest);
        if (last != 0)
        {
            var near = (Swing: Math.Clamp(last, -most, most), Cost: float.PositiveInfinity);
            near.Cost = Cost(near.Swing);
            for (var moved = Scan * Rad; moved >= .98f * Scan * Rad;)
            {
                var from = near.Swing;
                near = Narrow(from, near.Cost);
                moved = MathF.Abs(near.Swing - from);
            }
            if (lowest > Better * near.Cost - Noise && float.IsFinite(near.Cost))
                best = near.Swing;
        }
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
