using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

/// <summary>An arm in a common frame without a rig. Forearm and hand point along local Z, palm along Y. Bend is relative to the forearm.</summary>
public readonly record struct ArmSample(Vector3 Upper, Quaternion Forearm, Quaternion Bend)
{
    public Vector3 Fore => Vector3.Transform(Vector3.UnitZ, Forearm);
    public Quaternion Hand => Quaternion.Normalize(Forearm * Bend);
    public Vector3 Fingers => Vector3.Transform(Vector3.UnitZ, Hand);
    public Vector3 Palm => Vector3.Transform(Vector3.UnitY, Hand);

    internal static Quaternion Frame(Vector3 along, Vector3 up)
    {
        var z = Unit(along, Vector3.UnitY);
        var y = up - z * Vector3.Dot(up, z);
        if (y.LengthSquared() < 1e-8f) y = Vector3.Cross(z, MathF.Abs(z.X) < .999f ? Vector3.UnitX : Vector3.UnitY);
        y = Vector3.Normalize(y);
        return ArmRig.Axes(Vector3.Cross(y, z), y, z);
    }

    /// <summary>From the directions of both bones, the fingers and the palm normal, all in one space.</summary>
    public static ArmSample Of(Vector3 upper, Vector3 fore, Vector3 fingers, Vector3 palm)
    {
        var low = Frame(fore, palm);
        return new(Unit(upper, Vector3.UnitY), low, Quaternion.Normalize(Quaternion.Inverse(low) * Frame(fingers, palm)));
    }

    /// <summary>Wrist offset from the shoulder in the given lengths' units.</summary>
    public Vector3 Wrist(float upper, float fore) => Upper * upper + Fore * fore;

    /// <summary>Soften a bend past the given angle toward a further allowance, both in radians. Keep the roll.</summary>
    public ArmSample Eased(float fromRadians, float extraRadians)
    {
        var way = Vector3.Transform(Vector3.UnitZ, Bend);
        var angle = MathF.Acos(Math.Clamp(way.Z, -1, 1));
        if (angle <= fromRadians || !(fromRadians >= 0 && extraRadians >= 0) || !float.IsFinite(fromRadians + extraRadians)) return this;
        var axis = Vector3.Cross(way, Vector3.UnitZ);
        if (axis.LengthSquared() < 1e-8f) return this;
        var kept = PinSolver.SoftDistance(angle, fromRadians + extraRadians, extraRadians);
        var back = Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), angle - kept);
        return this with { Bend = Quaternion.Normalize(back * Bend) };
    }

    // Near a half turn a tiny change of direction can send the arm round the other side.
    private static Quaternion Onto(Vector3 from, Vector3 to)
    {
        from = Unit(from, Vector3.UnitY);
        to = Unit(to, Vector3.UnitY);
        if (Vector3.Dot(from, to) >= -.9999f) return ArmPose.Shortest(from, to);
        var axis = Vector3.Cross(from, MathF.Abs(from.X) < .9f ? Vector3.UnitX : Vector3.UnitY);
        return Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), MathF.PI);
    }

    /// <summary>Reach a new shoulder-relative wrist, keeping the bend side and hand orientation.</summary>
    public ArmSample To(Vector3 wrist, float upper, float fore)
    {
        var d = wrist.Length();
        if (d < 1e-4f || !(upper > 0 && fore > 0) || !float.IsFinite(d + upper + fore)) return this;
        var way = wrist / d;
        var length = upper + fore;
        float far = .992f * length;
        d = Math.Clamp(d, MathF.Min(far, MathF.Abs(upper - fore) + .02f * length), far);
        var cos = Cosine(upper, fore, d);
        var pole = Upper - way * Vector3.Dot(Upper, way);
        if (pole.LengthSquared() < 1e-6f)
        {
            pole = new(.3f, -1, -.2f);
            pole -= way * Vector3.Dot(pole, way);
            if (pole.LengthSquared() < 1e-8f) pole = Vector3.Cross(way, Vector3.UnitX);
        }
        var up = way * cos + Vector3.Normalize(pole) * MathF.Sqrt(1 - cos * cos);
        var low = Quaternion.Normalize(Onto(Fore, way * d - up * upper) * Forearm);
        return new(up, low, Quaternion.Normalize(Quaternion.Inverse(low) * Hand));
    }

    /// <summary>The whole arm turned about its shoulder.</summary>
    public ArmSample AboutShoulder(Quaternion by) => this with { Upper = Vector3.Transform(Upper, by), Forearm = Quaternion.Normalize(by * Forearm) };

    /// <summary>The hand turned at the wrist, in the arm's own frame. The arm stays.</summary>
    public ArmSample TurnHand(Quaternion by) => this with { Bend = Quaternion.Normalize(Quaternion.Inverse(Forearm) * by * Hand) };

    /// <summary>How far the forearm turns from one to the other, roll included, in radians.</summary>
    public static float ForearmTurn(in ArmSample a, in ArmSample b) => 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(a.Forearm, b.Forearm)), 0, 1));

    /// <summary>From one to another by way of a third, which it bends toward without quite passing through. For two so far apart that the short way
    /// round is not the one an arm takes, such as hanging down and straight up.</summary>
    public static ArmSample Through(in ArmSample a, in ArmSample via, in ArmSample b, float progress)
    {
        var t = new Vector3(progress);
        return progress <= 0 ? a : progress >= 1 ? b : Between(Between(a, via, t), Between(via, b, t), t);
    }

    /// <summary>Independent progress from zero to one for upper direction, forearm and hand bend.</summary>
    public static ArmSample Between(in ArmSample a, in ArmSample b, Vector3 progress)
    {
        var t = Vector3.Clamp(progress, Vector3.Zero, Vector3.One);
        if (t == Vector3.Zero) return a;
        if (t == Vector3.One) return b;
        var turn = Onto(a.Upper, b.Upper);
        return new(Vector3.Transform(a.Upper, Quaternion.Slerp(Quaternion.Identity, turn, t.X)),
            Quaternion.Normalize(Quaternion.Slerp(a.Forearm, b.Forearm, t.Y)), Quaternion.Normalize(Quaternion.Slerp(a.Bend, b.Bend, t.Z)));
    }
}
