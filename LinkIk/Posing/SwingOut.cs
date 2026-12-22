using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// A limb swung whole about the line from its root to its end, the way a drag's Bend turns it, as little as brings it out of a body: the end
/// stays exactly where it is and the middle joint keeps its bend, so the swing follows the body's surface smoothly as the aim moves. What sinks
/// how much is the caller's (<see cref="LimbClear"/>); the turning, the root's range and the search are here.
/// </summary>
internal sealed class SwingOut
{
    // A swing's cost per radian against the depth sunk, in metres (so the least swing that brings the limb out wins, and one that only grazes a body
    // over many degrees isn't turned through them for a hundredth of a millimetre), and the scan's step in degrees.
    private const float Weight = 1e-3f, Scan = 2.5f;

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
    /// The swing (radians) that costs least, left in the pose; 0 with the pose as it was when none costs less. <paramref name="sunk"/> adds to the
    /// cost it is given what the pose as it stands sinks: the squares of the depths, in metres, or infinity for a pose that may not be. Tried every
    /// <see cref="Scan"/>° outward to <paramref name="most"/> (radians) either way, or only to the <paramref name="side"/> (1 or -1) asked for, then
    /// narrowed about the best; the best of all it tried is taken.
    /// </summary>
    public float Least(Func<float, float> sunk, int side, float most)
    {
        float Cost(float angle)
        {
            var rotation = Quaternion.Normalize(Quaternion.Inverse(above) * Quaternion.CreateFromAxisAngle(axis, angle) * turn);
            if (range is { } limit && JointLimits.Angles(rest, rotation) is var angles &&
                JointLimits.Excess(limit, angles, from) > Inside && JointLimits.Excess(limit, angles, now) > Inside)
                return float.PositiveInfinity;
            local[root] = kept with { Rotation = rotation };
            PinSolver.Refresh(skeleton, local, model, root);
            return sunk(Weight * angle * Weight * angle);
        }
        // What a swing that brings the limb out costs: its own weight alone.
        float Out(float angle) => Weight * angle * Weight * angle * 1.0001f;
        var (best, lowest) = (0f, Cost(0));
        // Outward from none, both ways at each step: once a swing brings the limb out, a wider one only costs more.
        for (var step = Scan * Rad; step <= most + 1e-6f && !(lowest <= Out(best)); step += Scan * Rad)
            foreach (var angle in side == 0 ? [step, -step] : new[] { side * step })
                if (Cost(angle) is var cost && cost < lowest)
                    (best, lowest) = (angle, cost);
        // Golden section about the best, a scan step either way.
        var (a, b) = (best - Scan * Rad, best + Scan * Rad);
        if (side > 0)
            a = MathF.Max(a, 0);
        else if (side < 0)
            b = MathF.Min(b, 0);
        (a, b) = (MathF.Max(a, -most), MathF.Min(b, most));
        for (var i = 0; i < 12; i++)
        {
            var (c, d) = (b - .618034f * (b - a), a + .618034f * (b - a));
            var (costC, costD) = (Cost(c), Cost(d));
            if (costC < lowest)
                (best, lowest) = (c, costC);
            if (costD < lowest)
                (best, lowest) = (d, costD);
            if (costC < costD)
                b = d;
            else
                a = c;
        }
        var middle = (a + b) / 2;
        if (Cost(middle) is var found && found < lowest)
            (best, lowest) = (middle, found);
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
