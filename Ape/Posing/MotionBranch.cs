using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

public static partial class MotionMath
{
    /// <summary>Blend a parent-first branch of model transforms. All buffers except order use bone indices.
    /// Riders (owned zero) follow the goal's local offset and turn. Use a separate result buffer.</summary>
    public static void BlendBranch(ReadOnlySpan<int> parents, ReadOnlySpan<int> order, ReadOnlySpan<MotionTransform> start,
        ReadOnlySpan<MotionTransform> goal, ReadOnlySpan<byte> owned, ReadOnlySpan<float> weights, Span<MotionTransform> result)
    {
        static bool Valid(in MotionTransform t) => t.Rotation.LengthSquared() > 1e-10f &&
            float.IsFinite(t.Position.LengthSquared() + t.Rotation.LengthSquared() + t.Scale.LengthSquared());
        if (start.Overlaps(result) || goal.Overlaps(result)) return;
        foreach (int i in order)
            if ((uint)i >= parents.Length || i >= start.Length || i >= goal.Length || i >= result.Length ||
                i >= owned.Length || i >= weights.Length || !float.IsFinite(weights[i]) || !Valid(start[i]) || !Valid(goal[i])) return;
        for (int k = 0; k < order.Length; k++)
        {
            int i = order[k], parent = parents[i];
            var w = weights[i];
            if (parent < 0 || !order[..k].Contains(parent))
            {
                result[i] = owned[i] != 0 ? Lerp(start[i], goal[i], w) : goal[i];
                continue;
            }
            var b = Relative(goal[parent], goal[i]);
            var a = owned[i] != 0 ? Relative(start[parent], start[i]) : b;
            var up = result[parent];
            up = up with { Rotation = Quaternion.Normalize(up.Rotation) };
            // Both the offset and the scale are already sized in model space.
            result[i] = Compose(up, Lerp(a, b, w)) with { Scale = Vector3.Lerp(start[i].Scale, goal[i].Scale, w) };
        }
    }

    /// <summary>Move a clock toward zero or one in seconds. Keep speed across a reversal.</summary>
    public static float Rise(float at, ref float speed, float target, float duration, float seconds)
    {
        if (!(duration > 0 && seconds >= 0) || !float.IsFinite(target + duration + seconds + at + speed)) return at;
        speed += ((target > 0 ? 1 : -1) / duration - speed) * (1 - MathF.Exp(-seconds * 11));
        at += speed * seconds;
        if (at is <= 0 or >= 1) (at, speed) = (Math.Clamp(at, 0, 1), 0);
        return at;
    }

    /// <summary>Ease from rest to rest over the unit interval.</summary>
    public static float Quintic(float x)
    {
        x = Math.Clamp(x, 0, 1);
        return x * x * x * (10 - 15 * x + 6 * x * x);
    }

    /// <summary>Upper arm, forearm, wrist and digit weights for one rise clock.</summary>
    public static Vector4 RiseWeights(float at) => new(Quintic(at / .94f), Quintic((at - .03f) / .94f),
        Quintic((at - .12f) / .88f), Quintic((at - .08f) / .90f));

    /// <summary>Turn one pair of axes onto another, preserving the normal and taking the along direction in its plane.</summary>
    public static Quaternion FrameTurn(Vector3 fromAlong, Vector3 fromNormal, Vector3 toAlong, Vector3 toNormal)
    {
        static Matrix4x4 Basis(Vector3 f, Vector3 n)
        {
            n = Unit(n, Vector3.UnitY);
            f = Unit(f - n * Vector3.Dot(f, n), Unit(Vector3.Cross(n, Vector3.UnitX), Vector3.UnitY));
            var s = Vector3.Cross(f, n);
            return new(f.X, f.Y, f.Z, 0, n.X, n.Y, n.Z, 0, s.X, s.Y, s.Z, 0, 0, 0, 0, 1);
        }
        var turn = Matrix4x4.Transpose(Basis(fromAlong, fromNormal)) * Basis(toAlong, toNormal);
        return Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(turn));
    }

    /// <summary>Turn a direction along the arc by a share from zero to one. The supplied axis selects the side at half a turn.</summary>
    public static Vector3 TurnToward(Vector3 from, Vector3 to, float share, Vector3 oppositeAxis)
    {
        if (from.LengthSquared() < 1e-8f || to.LengthSquared() < 1e-8f) return to;
        from = Vector3.Normalize(from);
        to = Vector3.Normalize(to);
        var angle = MathF.Acos(Math.Clamp(Vector3.Dot(from, to), -1, 1));
        if (angle < 1e-3f || share >= 1) return to;
        var axis = Vector3.Cross(from, to);
        if (axis.LengthSquared() < 1e-5f) axis = oppositeAxis - from * Vector3.Dot(oppositeAxis, from);
        if (axis.LengthSquared() < 1e-8f) axis = Vector3.Cross(from, MathF.Abs(from.X) < .9f ? Vector3.UnitX : Vector3.UnitY);
        return Vector3.Normalize(Vector3.Transform(from, Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), angle * Math.Clamp(share, 0, 1))));
    }

    /// <summary>One step of a unit direction along the arc to another: <paramref name="rate"/> is the share made up per second as it sets out
    /// (infinite for all of it), <paramref name="fastest"/> the most radians per second. A step takes at most a tenth of a second.</summary>
    public static Vector3 EaseWay(Vector3 from, Vector3 to, float rate, float fastest, Vector3 oppositeAxis, float seconds)
    {
        seconds = Math.Clamp(seconds, 0, .1f);
        var angle = MathF.Acos(Math.Clamp(Vector3.Dot(from, to), -1, 1));
        if (!(angle > 1e-4f)) return to;
        var share = seconds > 0 ? MathF.Min(1 - MathF.Exp(-seconds * rate), fastest * seconds / angle) : 0;
        return share >= 1 ? to : TurnToward(from, to, share, oppositeAxis);
    }

    /// <summary>A length left alone up to <paramref name="easy"/>, then slowing down on its way to <paramref name="most"/>, which it never
    /// passes. It keeps closer to what was asked than <see cref="PinSolver.SoftDistance(float, float, float)"/> does.</summary>
    public static float SoftLimit(float length, float easy, float most) =>
        length > easy && most > easy ? easy + (most - easy) * MathF.Tanh((length - easy) / (most - easy)) : MathF.Min(length, most);

    /// <summary>A turn's axis times its angle in radians, the short way round.</summary>
    public static Vector3 RotationVector(Quaternion turn) => JointLimits.RotationVector(turn);

    /// <summary>The turn a rotation vector stands for, its axis times the angle in radians.</summary>
    public static Quaternion FromRotationVector(Vector3 vector)
    {
        var angle = vector.Length();
        return angle < 1e-9f ? Quaternion.Identity : Quaternion.CreateFromAxisAngle(vector / angle, angle);
    }

    /// <summary>Interpolate turns while keeping the previous rotation vector (radians) for a moving endpoint near a half turn.</summary>
    public static Quaternion ContinuousTurn(Quaternion from, Quaternion to, float share, ref Vector3 previous)
    {
        var by = JointLimits.RotationVector(Quaternion.Inverse(from) * to);
        var angle = by.Length();
        if (angle > 1.5f && Vector3.Dot(by, previous) < 0) by *= 1 - MathF.Tau / angle;
        previous = by;
        by *= share;
        var length = by.Length();
        return length < 1e-7f ? from : Quaternion.Normalize(from * Quaternion.CreateFromAxisAngle(by / length, length));
    }
}
