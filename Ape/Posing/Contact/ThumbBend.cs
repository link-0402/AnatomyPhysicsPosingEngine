using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

public static partial class HandShapes
{
    /// <summary>
    /// A turn of the thumb's first joint in model space. Spread swings its line about the palm's normal, lift
    /// about the axis across both and twist about itself, all in degrees and mirrored between the hands.
    /// Thumb is the first link's direction, palm the way out of the palm.
    /// </summary>
    public static Quaternion ThumbTurn(MotionSide side, Vector3 thumb, Vector3 palm, float spreadDegrees, float liftDegrees, float twistDegrees)
    {
        float hand = side == MotionSide.Left ? -1 : 1;
        thumb = Unit(thumb, Vector3.UnitX);
        palm = Unit(palm, Vector3.UnitY);
        return Quaternion.Normalize(Turned(palm, spreadDegrees * hand) * Turned(Unit(Vector3.Cross(thumb, palm), Vector3.UnitZ), liftDegrees) *
            Turned(thumb, twistDegrees * hand));
    }

    /// <summary>The thumb laid level with the palm, that far out from the fingers' way on the side it is on. Unit model directions.</summary>
    public static Vector3 ThumbLevel(Vector3 thumb, Vector3 palm, Vector3 fingers, float spreadDegrees)
    {
        var level = thumb - palm * Vector3.Dot(thumb, palm);
        var (s, c) = MathF.SinCos(spreadDegrees * MathF.PI / 180);
        return Unit(fingers * c + Unit(level - fingers * Vector3.Dot(level, fingers), Vector3.Cross(fingers, palm)) * s, thumb);
    }

    /// <summary>
    /// A posed thumb's two hinges for <see cref="CurlMoves"/>, in model axes. The first takes its line toward the palm,
    /// turned about that line by <paramref name="turnDegrees"/> (mirrored). The second is given against the line and
    /// the palm: X along the palm's facing, Y across the thumb. It is signed so the tip bends toward the palm.
    /// Thumb and tip are the directions of the two links.
    /// </summary>
    public static (Vector3 First, Vector3 Second) ThumbHinges(MotionSide side, Vector3 thumb, Vector3 tip, Vector3 palm, Vector2 second, float turnDegrees = 0)
    {
        float hand = side == MotionSide.Left ? -1 : 1;
        thumb = Unit(thumb, Vector3.UnitX);
        var over = Unit(Vector3.Cross(thumb, palm), Vector3.UnitZ);
        var first = turnDegrees == 0 ? over : Vector3.Transform(over, Turned(thumb, turnDegrees * hand));
        var facing = Unit(palm - thumb * Vector3.Dot(palm, thumb), over);
        var hinge = Unit(Vector3.Cross(thumb, facing) * (second.Y * hand) - facing * second.X, first);
        return (first, CurlAxis(hinge, Unit(tip, thumb), palm));
    }

    /// <summary>
    /// The hinge at a model root that closes a finger straight onto an axis, by the shortest way for the point
    /// <paramref name="beyond"/> first links past the next joint. The axis is a unit direction through a model point. Zero when that point is on the axis or straight below it.
    /// </summary>
    public static Vector3 HingeOnto(Vector3 root, Vector3 joint, Vector3 at, Vector3 axis, float beyond)
    {
        var off = joint + (joint - root) * beyond - at;
        return Unit(Vector3.Cross(Unit(joint - root, default), axis * Vector3.Dot(off, axis) - off), default);
    }

    private static Quaternion Turned(Vector3 axis, float degrees) => Quaternion.CreateFromAxisAngle(axis, degrees * MathF.PI / 180);
}
