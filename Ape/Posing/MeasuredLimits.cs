using System.Numerics;

namespace Ape.Posing;

public static partial class JointLimits
{
    /// <summary>Side-specific collar and upper arm measurements in degrees, without any extra room.</summary>
    public static JointLimit? Measured(string bone) => bone switch
    {
        "j_sako_l" => L(-4.7f, 8.3f, -32.3f, 26, -10.8f, 47.2f),
        "j_sako_r" => L(-9.8f, 10.3f, -35.4f, 28.8f, -21.2f, 44.4f),
        "j_ude_a_l" => L(-123.1f, 96.7f, -85.1f, 55.4f, -116.9f, 67.2f),
        "j_ude_a_r" => L(-107.8f, 135.2f, -70.1f, 85.8f, -104.6f, 68.9f),
        _ => null
    };

    /// <summary>Clamp twist and swing from the rest turn, allowing extra degrees on each axis. True for a changed local turn.</summary>
    public static bool ClampLocal(Quaternion rest, Quaternion local, in JointLimit limit, float roomDegrees, out Quaternion result)
    {
        result = local;
        if (!(roomDegrees >= 0)) return false;
        var angles = Angles(rest, local);
        float Inside(float angle, JointRange r) => Math.Clamp(angle, r.Lo - roomDegrees, r.Hi + roomDegrees);
        var kept = new Vector3(Inside(angles.X, limit.Twist), Inside(angles.Y, limit.SwingY), Inside(angles.Z, limit.SwingZ));
        if (!float.IsFinite(kept.LengthSquared()) || Vector3.DistanceSquared(angles, kept) < .01f) return false;
        result = FromAngles(rest, kept);
        return true;
    }

    /// <summary>Allowed wrist distance in metres. Reject implausible lengths and leave at least a millimetre at full fold.</summary>
    public static bool ArmRange(float upper, float fore, float fraction, float foldDegrees, out float near, out float far)
    {
        near = far = 0;
        if (!(upper is >= .02f and <= 2 && fore is >= .02f and <= 2 && fraction > 0) ||
            !float.IsFinite((upper + fore) * fraction + foldDegrees)) return false;
        far = (upper + fore) * fraction;
        var inside = MathF.PI - foldDegrees * MathF.PI / 180;
        var folded = MathF.Sqrt(MathF.Max(upper * upper + fore * fore - 2 * upper * fore * MathF.Cos(inside), 0));
        near = MathF.Min(far, MathF.Max(folded, MathF.Abs(upper - fore) + .001f));
        return true;
    }

    /// <summary>Clamp a local rotation vector about the rest axes in degrees. Axes measured within half a degree of zero stay locked.</summary>
    public static bool ClampRotationVector(Quaternion rest, Quaternion local, Vector3 low, Vector3 high, float roomDegrees, out Quaternion result)
    {
        result = local;
        var off = Quaternion.Normalize(Quaternion.Inverse(rest) * local);
        if (off.W < 0) off = -off;
        if (!(roomDegrees >= 0) || !float.IsFinite(off.LengthSquared() + low.LengthSquared() + high.LengthSquared())) return false;
        var angle = 2 * MathF.Acos(Math.Clamp(off.W, -1, 1));
        var sin = MathF.Sqrt(MathF.Max(1 - off.W * off.W, 0));
        var vec = sin > 1e-6f ? new Vector3(off.X, off.Y, off.Z) / sin * angle * (180 / MathF.PI) : Vector3.Zero;
        for (int i = 0; i < 3; i++)
        {
            if (MathF.Abs(low[i]) < .5f && MathF.Abs(high[i]) < .5f) low[i] = high[i] = 0;
            else { low[i] -= roomDegrees; high[i] += roomDegrees; }
        }
        var kept = Vector3.Clamp(vec, low, high);
        if (Vector3.DistanceSquared(kept, vec) < .01f) return false;
        var radians = kept.Length() * MathF.PI / 180;
        result = Quaternion.Normalize(rest * (radians > 1e-6f ? Quaternion.CreateFromAxisAngle(Vector3.Normalize(kept), radians) : Quaternion.Identity));
        return true;
    }

    /// <summary>Keep the proposed shin length and constrain its direction to the animated bend plane. All three are model-space offsets.</summary>
    public static bool KneeDirection(Vector3 thigh, Vector3 originalShin, Vector3 proposedShin, out Vector3 result)
    {
        result = default;
        if (thigh.LengthSquared() < 1e-8f || proposedShin.LengthSquared() < 1e-10f ||
            !float.IsFinite(thigh.LengthSquared() + originalShin.LengthSquared() + proposedShin.LengthSquared())) return false;
        thigh = Vector3.Normalize(thigh);
        var back = originalShin - thigh * Vector3.Dot(originalShin, thigh);
        if (originalShin.LengthSquared() <= 1e-10f || back.Length() <= originalShin.Length() * .05f)
        {
            back = new(0, -.3f, -1);
            back -= thigh * Vector3.Dot(back, thigh);
            if (back.LengthSquared() < 1e-6f) return false;
        }
        back = Vector3.Normalize(back);
        var side = Vector3.Normalize(Vector3.Cross(thigh, back));
        var dir = Vector3.Normalize(proposedShin);
        var bend = Math.Clamp(MathF.Atan2(Vector3.Dot(dir, back), Vector3.Dot(dir, thigh)), -3 * MathF.PI / 180, 150 * MathF.PI / 180);
        var sideways = Math.Clamp(Vector3.Dot(dir, side), -.12f, .12f);
        var inPlane = thigh * MathF.Cos(bend) + back * MathF.Sin(bend);
        result = Vector3.Normalize(inPlane * MathF.Sqrt(1 - sideways * sideways) + side * sideways) * proposedShin.Length();
        return true;
    }
}
