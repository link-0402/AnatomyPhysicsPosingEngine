using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

/// <summary>
/// A palm in model space. The wrist is the origin and Length (wrist to middle knuckle, metres) the unit.
/// X runs to that knuckle, Y out of the palm and Z toward the index side on either hand, so one of the
/// two hands is a reflection of the other. All three are unit axes. A default frame has no length.
/// </summary>
public readonly record struct PalmFrame(Vector3 Wrist, Vector3 X, Vector3 Y, Vector3 Z, float Length)
{
    /// <summary>Measure from joints in model metres. Joints that give no palm return default.</summary>
    public static PalmFrame From(MotionSide side, Vector3 wrist, Vector3 middle, Vector3 index, Vector3 little)
    {
        var line = middle - wrist;
        var across = index - little;
        float length = line.Length();
        if (!(length is >= 1e-4f and < float.PositiveInfinity)) return default;
        var x = line / length;
        var y = Vector3.Cross(x, across);
        if (!(y.LengthSquared() is >= 1e-12f and < float.PositiveInfinity)) return default;
        y = Vector3.Normalize(y) * (side == MotionSide.Left ? 1 : -1);
        return new(wrist, x, y, Unit(across - x * Vector3.Dot(across, x) - y * Vector3.Dot(across, y), Vector3.Cross(x, y)), length);
    }

    /// <summary>
    /// A hand turned as asked, its wrist at the model's origin until <see cref="Reaching"/> places it.
    /// Fingers are squared to the palm. Length is in metres. Two parallel directions return default.
    /// </summary>
    public static PalmFrame Facing(MotionSide side, Vector3 fingers, Vector3 palm, float length)
    {
        if (!(palm.LengthSquared() is > 1e-10f and < float.PositiveInfinity) || !(length > 0)) return default;
        var y = Vector3.Normalize(palm);
        var x = fingers - y * Vector3.Dot(fingers, y);
        if (!(x.LengthSquared() is > 1e-10f and < float.PositiveInfinity)) return default;
        x = Vector3.Normalize(x);
        return new(default, x, y, side == MotionSide.Left ? Vector3.Cross(y, x) : Vector3.Cross(x, y), length);
    }

    /// <summary>
    /// A hand laid across an axis pointing out on the index side, the fingers slanted toward that side.
    /// The palm is squared to the axis. Otherwise as <see cref="Facing"/>.
    /// </summary>
    public static PalmFrame Across(MotionSide side, Vector3 axis, Vector3 palm, float slantDegrees, float length)
    {
        if (!(axis.LengthSquared() is > 1e-10f and < float.PositiveInfinity)) return default;
        axis = Vector3.Normalize(axis);
        palm -= axis * Vector3.Dot(palm, axis);
        var straight = side == MotionSide.Left ? Vector3.Cross(axis, palm) : Vector3.Cross(palm, axis);
        var (s, c) = MathF.SinCos(slantDegrees * MathF.PI / 180);
        return Facing(side, Unit(straight, default) * c + axis * s, palm, length);
    }

    /// <summary>Model point in palm lengths from the wrist.</summary>
    public Vector3 Point(Vector3 model) => Direction(model - Wrist) / Length;

    /// <summary>Model direction in palm axes, its length kept.</summary>
    public Vector3 Direction(Vector3 model) => new(Vector3.Dot(model, X), Vector3.Dot(model, Y), Vector3.Dot(model, Z));

    /// <summary>Point in palm lengths from the wrist, in model metres.</summary>
    public Vector3 ModelPoint(Vector3 palm) => Wrist + ModelDirection(palm) * Length;

    /// <summary>Direction in palm axes, in model axes with its length kept.</summary>
    public Vector3 ModelDirection(Vector3 palm) => X * palm.X + Y * palm.Y + Z * palm.Z;

    /// <summary>The same hand moved so a point of it, in palm lengths, lies on a model target.</summary>
    public PalmFrame Reaching(Vector3 inHand, Vector3 target) => this with { Wrist = target - ModelDirection(inHand) * Length };
}
