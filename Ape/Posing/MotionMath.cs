using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Pose maths on <see cref="MotionTransform"/>s: interpolation, turns, and moving a pose between local and model
/// space. A child's position is turned by the parent's rotation and added, rotations and scales are multiplied: a parent's
/// scale doesn't stretch the child's offset, unlike in a product of matrices. Pure.
/// </summary>
public static partial class MotionMath
{
    /// <summary>Bone indices by name.</summary>
    public static Dictionary<string, int> Index(PoseRig skeleton)
    {
        var index = new Dictionary<string, int>(skeleton.Bones.Length, StringComparer.Ordinal);
        for (var i = 0; i < skeleton.Bones.Length; i++)
            index[skeleton.Bones[i].Name] = i;
        return index;
    }

    /// <summary>Uniform interpolation: positions and scales on a line, rotations the short way round.</summary>
    public static MotionTransform Lerp(MotionTransform from, MotionTransform to, float t) =>
        new(Vector3.Lerp(from.Position, to.Position, t), Slerp(from.Rotation, to.Rotation, t), Vector3.Lerp(from.Scale, to.Scale, t));

    public static Quaternion Slerp(Quaternion from, Quaternion to, float t)
    {
        from = Quaternion.Normalize(from);
        return Quaternion.Normalize(Quaternion.Slerp(from, Align(Quaternion.Normalize(to), from), t));
    }

    /// <summary><paramref name="q"/>, or its negation when that is closer to <paramref name="reference"/>: the same orientation.</summary>
    public static Quaternion Align(Quaternion q, Quaternion reference) => Quaternion.Dot(q, reference) < 0 ? -q : q;

    /// <summary>The rotation turned <paramref name="k"/> times as far, the short way: 0 is none, 1 itself, 2 twice as far.</summary>
    public static Quaternion Pow(Quaternion q, float k)
    {
        q = Quaternion.Normalize(q);
        if (q.W < 0)
            q = -q;
        var sin = MathF.Sqrt(q.X * q.X + q.Y * q.Y + q.Z * q.Z);
        if (sin < 1e-6f)
            return Quaternion.Normalize(new Quaternion(q.X * k, q.Y * k, q.Z * k, 1));
        var angle = MathF.Atan2(sin, q.W) * k;
        var scale = MathF.Sin(angle) / sin;
        return new Quaternion(q.X * scale, q.Y * scale, q.Z * scale, MathF.Cos(angle));
    }

    /// <summary>Every bone's model-space transform from its local one.</summary>
    public static MotionTransform[] ModelSpace(PoseRig skeleton, ReadOnlySpan<MotionTransform> local)
    {
        var model = new MotionTransform[local.Length];
        ModelSpace(skeleton, local, model);
        return model;
    }

    /// <summary>
    /// Every bone's model-space transform from its local one, written into <paramref name="model"/>: a buffer the caller keeps to
    /// itself and refills.
    /// </summary>
    public static void ModelSpace(PoseRig skeleton, ReadOnlySpan<MotionTransform> local, Span<MotionTransform> model)
    {
        var bones = skeleton.Bones;
        if (local.Length != bones.Length || model.Length != bones.Length)
            throw new InvalidDataException("The pose does not match the skeleton.");
        for (var b = 0; b < local.Length; b++)
        {
            var parent = bones[b].Parent;
            model[b] = parent < 0 ? local[b] : Compose(model[parent], local[b]);
        }
    }

    /// <summary>Every bone's local transform from its model-space one: the inverse of <see cref="ModelSpace(PoseRig, ReadOnlySpan{MotionTransform})"/>.</summary>
    public static MotionTransform[] LocalSpace(PoseRig skeleton, ReadOnlySpan<MotionTransform> model)
    {
        if (model.Length != skeleton.Bones.Length)
            throw new InvalidDataException("The pose does not match the skeleton.");
        var local = new MotionTransform[model.Length];
        for (var b = 0; b < model.Length; b++)
        {
            var parent = skeleton.Bones[b].Parent;
            local[b] = parent < 0 ? model[b] : Relative(model[parent], model[b]);
        }
        return local;
    }

    /// <summary>A child's model transform from its parent's and its own local one.</summary>
    public static MotionTransform Compose(MotionTransform parent, MotionTransform local) =>
        new(parent.Position + Vector3.Transform(local.Position, parent.Rotation),
            Quaternion.Normalize(parent.Rotation * local.Rotation), parent.Scale * local.Scale);

    /// <summary>A child's local transform from its parent's and its own model one.</summary>
    public static MotionTransform Relative(MotionTransform parent, MotionTransform model)
    {
        var inverse = Quaternion.Inverse(Quaternion.Normalize(parent.Rotation));
        return new(Vector3.Transform(model.Position - parent.Position, inverse),
            Quaternion.Normalize(inverse * model.Rotation), Divide(model.Scale, parent.Scale));
    }

    /// <summary>The smooth ease from 0 to 1 over <paramref name="t"/> in [0, 1]: the solvers' fades.</summary>
    public static float SmoothStep(float t) => t * t * (3 - 2 * t);

    /// <summary>
    /// One critically damped step toward a goal. Keep value and velocity (per second) between calls.
    /// Stiffness is in inverse seconds. A step takes at most a tenth of a second.
    /// </summary>
    public static void Spring(ref Vector3 value, ref Vector3 velocity, Vector3 goal, float stiffness, float seconds)
    {
        float tick = Math.Clamp(seconds, 0, .1f), left = MathF.Exp(-stiffness * tick);
        var gap = value - goal;
        var push = (velocity + gap * stiffness) * tick;
        value = goal + (gap + push) * left;
        velocity = (velocity - push * stiffness) * left;
    }

    /// <summary>
    /// One step of a direction toward another, straight between them: <paramref name="rate"/> is the share made up per second as it
    /// sets out. A step takes at most a tenth of a second. No direction to come from (zero): there at once.
    /// </summary>
    public static Vector3 EaseWay(Vector3 from, Vector3 to, float rate, float seconds)
    {
        if (!(from.LengthSquared() > 1e-12f) || !float.IsFinite(from.LengthSquared())) return to;
        var way = Vector3.Lerp(from, to, 1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * rate));
        return way.LengthSquared() > 1e-8f ? Vector3.Normalize(way) : to;
    }

    /// <summary>
    /// The wrist helper's local turn <paramref name="helper"/> rolled by half the hand's roll about the forearm as the hand
    /// <paramref name="hand"/> turns from <paramref name="from"/> to <paramref name="to"/> (both local, under the forearm). The forearm's
    /// axis is the hand's rest offset from it.
    /// </summary>
    public static Quaternion HelperTurn(PoseRig skeleton, int hand, Quaternion from, Quaternion to, Quaternion helper) =>
        HelperTurn(skeleton.Bones[hand].Reference.Position, from, to, helper);

    /// <summary>
    /// <see cref="HelperTurn(PoseRig, int, Quaternion, Quaternion, Quaternion)"/> with the forearm's axis given: the hand's
    /// rest offset from the forearm, in the forearm's frame (any length).
    /// </summary>
    public static Quaternion HelperTurn(Vector3 axis, Quaternion from, Quaternion to, Quaternion helper)
    {
        if (axis.Length() < 1e-6f)
            return helper;
        axis = Vector3.Normalize(axis);
        var change = Quaternion.Normalize(Quaternion.Normalize(to) * Quaternion.Inverse(Quaternion.Normalize(from)));
        if (change.W < 0)
            change = -change;
        // The change's twist about the forearm: its part along the axis.
        var along = Vector3.Dot(new Vector3(change.X, change.Y, change.Z), axis);
        var length = MathF.Sqrt(along * along + change.W * change.W);
        if (length < 1e-6f)
            return helper;
        var roll = new Quaternion(axis * (along / length), change.W / length);
        return Quaternion.Normalize(Pow(roll, .5f) * Quaternion.Normalize(helper));
    }

    /// <summary>What a solver throws for a bone the skeleton lacks (<see cref="PosingText.MissingBone"/>).</summary>
    public static InvalidDataException Missing(string bone) => new(PosingText.MissingBone(bone));

    private static Vector3 Divide(Vector3 value, Vector3 by) => new(
        Math.Abs(by.X) < 1e-12f ? value.X : value.X / by.X,
        Math.Abs(by.Y) < 1e-12f ? value.Y : value.Y / by.Y,
        Math.Abs(by.Z) < 1e-12f ? value.Z : value.Z / by.Z);
}
