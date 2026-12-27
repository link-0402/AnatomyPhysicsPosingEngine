using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// A limb of two bones bent so its end reaches a goal, for a program that turns the bones of a live pose itself and has no <see cref="PoseRig"/> for them.
/// Points and turns are in one space, whichever it is. A goal out of reach is come as near to as the limb goes. For an arm whose hand is given a turn as
/// well use <see cref="ArmPlacer"/>. Pure.
/// </summary>
public static class TwoBone
{
    private const float Tiny = 1e-4f;
    // How near fully stretched or folded a limb goes, metres: at the very end the bend's own plane is lost.
    private const float Room = 1e-3f;
    // A limb bent less than this (the sine) has hardly a plane of its own: the hint has its say.
    private const float Straight = .0523f;

    /// <summary>
    /// Bends the limb toward <paramref name="pole"/>: turn everything from <paramref name="root"/> on by <paramref name="upper"/> about it, then everything
    /// from the middle joint on by <paramref name="lower"/> about where that is now, <paramref name="at"/>. False for a limb without length.
    /// </summary>
    public static bool Toward(Vector3 root, Vector3 mid, Vector3 end, Vector3 goal, Vector3 pole, out Quaternion upper, out Vector3 at, out Quaternion lower)
    {
        (upper, at, lower) = (Quaternion.Identity, mid, Quaternion.Identity);
        float a = Vector3.Distance(root, mid), b = Vector3.Distance(mid, end);
        if (!(a > Tiny) || !(b > Tiny) || !float.IsFinite(goal.LengthSquared()))
            return false;
        var way = Unit(goal - root, Vector3.UnitZ);
        var most = MathF.Max(a + b - Room, Tiny);
        var far = Math.Clamp(Vector3.Distance(goal, root), MathF.Min(MathF.Abs(a - b) + Room, most), most);
        var cos = Cosine(a, b, far);
        var side = Unit(pole - way * Vector3.Dot(pole, way), Unit(Vector3.Cross(way, Vector3.UnitX), -Vector3.UnitY));
        at = root + (way * cos + side * MathF.Sqrt(1 - cos * cos)) * a;
        upper = Between(mid - root, at - root);
        lower = Between(Vector3.Transform(end - mid, upper), root + way * far - at);
        return true;
    }

    /// <summary>
    /// Bends the limb in the plane it already bends in: turn everything from <paramref name="mid"/> on by <paramref name="lower"/> about it, then the
    /// whole limb by <paramref name="whole"/> about <paramref name="root"/>. A straight limb bends toward <paramref name="hint"/>, and not at all without
    /// one; bent up to 3 degrees it goes over from the hint's plane to its own. The goal's distance is held between <paramref name="near"/> and
    /// <paramref name="far"/>. False for a limb without length.
    /// </summary>
    public static bool InPlane(Vector3 root, Vector3 mid, Vector3 end, Vector3 goal, out Quaternion lower, out Quaternion whole, Vector3 hint = default,
        float near = 0, float far = float.PositiveInfinity)
    {
        (lower, whole) = (Quaternion.Identity, Quaternion.Identity);
        float a = Vector3.Distance(root, mid), b = Vector3.Distance(mid, end);
        if (!(a > Tiny) || !(b > Tiny) || !float.IsFinite(goal.LengthSquared()))
            return false;
        var (least, most) = (MathF.Max(near, MathF.Abs(a - b) + Room), MathF.Max(MathF.Min(far, a + b - Room), Tiny));
        var want = Math.Clamp(Vector3.Distance(root, goal), MathF.Min(least, most), most);
        Vector3 back = root - mid, on = end - mid;
        var hinge = Vector3.Cross(back, on);
        var open = MathF.Acos(Math.Clamp((a * a + b * b - want * want) / (2 * a * b), -1, 1));
        var bend = hinge.Length() / (a * b);
        if (hint != default && bend < Straight && Vector3.Dot(back, on) < 0)
        {
            // Straightened first, then bent: about the hint's hinge, its own, or between them.
            var asked = Vector3.Cross(hint, back);
            asked = Unit(asked, Unit(Vector3.Cross(Vector3.UnitY, back), Unit(Vector3.Cross(Vector3.UnitX, back), Vector3.UnitZ)));
            hinge = Unit(Vector3.Lerp(asked, Unit(hinge, asked), MotionMath.SmoothStep(bend / Straight)), asked);
            lower = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(hinge, open - MathF.PI) * Between(on, -back));
        }
        else if (hinge.LengthSquared() > 1e-10f)
            lower = Quaternion.CreateFromAxisAngle(Vector3.Normalize(hinge), open - MathF.Atan2(hinge.Length(), Vector3.Dot(back, on)));
        whole = Between(mid + Vector3.Transform(on, lower) - root, goal - root);
        return true;
    }

    /// <summary>The shortest turn from one way to another, of any length; none where either has no length.</summary>
    public static Quaternion Between(Vector3 from, Vector3 to)
    {
        if (!(from.LengthSquared() > 1e-10f) || !(to.LengthSquared() > 1e-10f))
            return Quaternion.Identity;
        (from, to) = (Vector3.Normalize(from), Vector3.Normalize(to));
        var dot = Vector3.Dot(from, to);
        if (dot > -.99999f)
            return Quaternion.Normalize(new Quaternion(Vector3.Cross(from, to), 1 + dot));
        var axis = Vector3.Cross(from, Vector3.UnitX);
        return Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis.LengthSquared() < 1e-6f ? Vector3.Cross(from, Vector3.UnitY) : axis), MathF.PI);
    }

    internal static float Cosine(float a, float b, float far) =>
        Math.Clamp((a * a + far * far - b * b) / (2 * a * far), -1, 1);

    internal static Vector3 Unit(Vector3 v, Vector3 otherwise) => v.LengthSquared() > 1e-10f ? Vector3.Normalize(v) : otherwise;
}
