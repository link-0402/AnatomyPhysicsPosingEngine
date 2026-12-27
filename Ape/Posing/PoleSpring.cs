using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

/// <summary>
/// An elbow or knee direction that swings after the one asked for on a critically damped spring, about the line from the root to the
/// end. It turns along with that line, so a hand moving past the direction asked for doesn't throw the elbow to the other side.
/// Keep one per limb, in a space that moves with the body it's on.
/// </summary>
public struct PoleSpring
{
    private Vector3 pole, line;
    private float speed;

    /// <summary>Start at the next direction asked for.</summary>
    public void Reset() => this = default;

    /// <summary>One step. Line runs from the root to the end. Stiffness is in inverse seconds, and a step takes at most a tenth of a
    /// second. The result is a unit direction square to the line. A pole along the line keeps the last side.</summary>
    public Vector3 Step(Vector3 line, Vector3 pole, float stiffness, float seconds)
    {
        var way = Unit(line, -Vector3.UnitY);
        pole -= way * Vector3.Dot(pole, way);
        if (this.pole == default) (pole, speed) = (Unit(pole, Vector3.UnitX), 0);
        else
        {
            var was = Vector3.Transform(this.pole, Between(this.line, way));
            was = Unit(was - way * Vector3.Dot(was, way), Vector3.UnitX);
            pole = pole.LengthSquared() < 1e-6f ? was : Vector3.Normalize(pole);
            var tick = Math.Clamp(seconds, 0, .1f);
            var off = MathF.Atan2(Vector3.Dot(way, Vector3.Cross(pole, was)), Vector3.Dot(pole, was));
            // Near half a turn off it carries on the way it's going.
            if (MathF.Abs(off) > 2.7f && off * speed > 0) off -= MathF.CopySign(MathF.Tau, off);
            var fade = MathF.Exp(-stiffness * tick);
            var push = (speed + stiffness * off) * tick;
            (off, speed) = ((off + push) * fade, (speed - stiffness * push) * fade);
            pole = Vector3.Transform(pole, Quaternion.CreateFromAxisAngle(way, off));
        }
        (this.pole, this.line) = (pole, way);
        return pole;
    }
}
