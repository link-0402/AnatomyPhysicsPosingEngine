using System.Numerics;

namespace Ape;

/// <summary>
/// The arm's joints in degrees, the same numbers for both sides. Height and Around say where the upper arm
/// points: up from the horizontal, and from straight out toward the front. Roll turns it about its own length,
/// from the turn the shortest way from rest gives it, positive inward. Bend folds the elbow, 0 is straight.
/// Aside is what the elbow turns besides bending: none, in a real one. HandRoll turns the hand about the
/// forearm, 0 has the palm facing along the elbow's hinge. Flex (positive: back of the hand toward the forearm)
/// and Side (positive: toward the little finger) are taken in the turned hand's own frame.
/// </summary>
public readonly record struct ArmAngles(float Height, float Around, float Roll, float Bend, float Aside,
    float HandRoll, float Flex, float Side);

/// <summary>Each joint as a share of its limit: 1 is at the limit, more is past it.</summary>
public readonly record struct ArmStrain(float Shoulder, float Elbow, float Wrist) {
    public float Most => MathF.Max(Shoulder, MathF.Max(Elbow, Wrist));
}

/// <summary>
/// What an arm can do. Measured on 484 of the game's own clips (five races, both arms) and checked against
/// published ranges of the wrist. Take is where a hand may be put, keep the wider range it may stay in.
/// </summary>
public static class ArmLimits {
    // Per 15 degrees of height from straight down: the upper arm's way furthest back and furthest across, then
    // its roll furthest outward and inward.
    static readonly Vector4[] shoulder = [
        new(-180, 180, -90, 45), new(-135, 145, -75, 65), new(-110, 145, -85, 78), new(-92, 145, -88, 90),
        new(-82, 140, -90, 90), new(-68, 138, -95, 70), new(-55, 132, -102, 55), new(-45, 125, -115, 30),
        new(-32, 122, -128, 8), new(-30, 120, -135, -10), new(-35, 110, -135, -20), new(-90, 130, -160, -20),
        new(-180, 180, -180, 180)
    ];

    public static ArmStrain Take(in ArmAngles a) => Judge(a, 5, 7, new(5, 150), new(-72, 72), new(-29, 35), 88);
    // Where an arm for a hand on the skin may begin: four fifths of the way from Take to Keep, so a step still has somewhere to go.
    internal static ArmStrain Enter(in ArmAngles a) => Judge(a, 10.6f, 13.4f, new(3.4f, 154.8f), new(-78.4f, 78.4f), new(-33.8f, 40.6f), 96);
    public static ArmStrain Keep(in ArmAngles a) => Judge(a, 12, 15, new(3, 156), new(-80, 80), new(-35, 42), 98);

    /// <summary>How far the wrist is from straight, each way it turns as a share of what it may, squared and summed: 0 is a hand in line with the forearm.</summary>
    internal static float WristOff(in ArmAngles a) {
        float flex = a.Flex / 72, side = a.Side / (a.Side < 0 ? 29 : 35), roll = a.HandRoll / 88;
        return flex * flex + side * side + roll * roll;
    }

    static ArmStrain Judge(in ArmAngles a, float around, float roll, Vector2 bend, Vector2 flex, Vector2 side, float handRoll) {
        float row = Math.Clamp((a.Height + 90) / 15, 0, 12);
        int i = Math.Min((int)row, 11);
        var s = Vector4.Lerp(shoulder[i], shoulder[i + 1], row - i);
        float shoulderShare = MathF.Max(Round(a.Around, s.X - around, s.Y + around), Round(a.Roll, s.Z - roll, s.W + roll));
        float elbow = MathF.Max(Share(a.Bend, bend.X, bend.Y), a.Aside);
        float f = a.Flex / (a.Flex < 0 ? flex.X : flex.Y), w = a.Side / (a.Side < 0 ? side.X : side.Y);
        float wrist = MathF.Max(MathF.Sqrt(f * f + w * w), MathF.Abs(a.HandRoll) / handRoll);
        return new(Number(shoulderShare), Number(elbow), Number(wrist));
    }

    static float Share(float v, float low, float high) => MathF.Abs(v - (low + high) / 2) / ((high - low) / 2);

    // The same for an angle that goes all the way round: -180 and 180 are one place.
    static float Round(float v, float low, float high) => MathF.Abs(MathF.IEEERemainder(v - (low + high) / 2, 360)) / ((high - low) / 2);

    // An angle nobody can name is no angle to accept.
    static float Number(float share) => float.IsNaN(share) ? float.PositiveInfinity : share;
}
