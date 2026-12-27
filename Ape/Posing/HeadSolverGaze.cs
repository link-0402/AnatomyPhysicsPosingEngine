using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Model pivots in metres and model rotations. Chest is the chest's turn from rest, EyeOffset the neutral
/// midpoint from the head in chest axes. Leave both neck rotations zero when only the head can turn.
/// </summary>
public readonly record struct GazeFrame(Vector3 Neck, Vector3 Head, Vector3 EyeOffset, Quaternion Chest,
    Quaternion NeckNow, Quaternion HeadNow, Quaternion NeckRest, Quaternion HeadRest)
{
    internal bool HasNeck => NeckNow != default;
    internal bool Valid => ReachMath.Valid(Chest) && ReachMath.Valid(HeadNow) && ReachMath.Valid(HeadRest) &&
        float.IsFinite(Head.LengthSquared() + EyeOffset.LengthSquared()) &&
        (!HasNeck && NeckRest == default || ReachMath.Valid(NeckNow) && ReachMath.Valid(NeckRest) && float.IsFinite(Neck.LengthSquared()));
}

/// <summary>
/// Model turns, neck first and then head about its moved pivot. Look also reports the eased chest-relative
/// yaw and pitch in radians and how well the target defines yaw. A failed solve returns default.
/// </summary>
public readonly record struct GazeResult(Quaternion NeckDelta, Quaternion HeadDelta, float Yaw, float Pitch, float Confidence)
{
    public bool Found => ReachMath.Valid(NeckDelta) && ReachMath.Valid(HeadDelta);
}

/// <summary>One gaze's history. Start with default and copy for a preview. Look and Track each advance their own state.</summary>
public record struct GazeHistory
{
    private Vector2? angles;
    private float amount, speed;
    private Vector3? point;
    private Vector3 velocity;

    internal Vector2 Ease(Vector2 want, float seconds)
    {
        if (angles is { } last)
            want = last + (want - last) * (1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * 14));
        angles = want;
        return want;
    }

    /// <summary>
    /// Dampen attention and a moving model point together before Follow. While releasing, keep supplying
    /// the last goal with zero weight. Null loses the point. Stiffness is in inverse seconds.
    /// </summary>
    public (Vector3? Target, float Weight) Track(Vector3? target, float weight, float seconds, float stiffness = 7.5f)
    {
        if (!float.IsFinite(weight + seconds + stiffness) || stiffness <= 0 ||
            target is { } at && !float.IsFinite(at.LengthSquared()))
            return (point, amount);
        float tick = Math.Clamp(seconds, 0, .1f), left = MathF.Exp(-stiffness * tick);
        weight = Math.Clamp(weight, 0, 1);
        float gap = amount - weight, push = (speed + gap * stiffness) * tick;
        amount = Math.Clamp(weight + (gap + push) * left, 0, 1);
        speed = (speed - push * stiffness) * left;
        if (weight == 0 && amount < .004f)
        {
            amount = speed = 0;
            target = null;
        }
        if (target is { } goal && point is { } last && amount >= .02f)
        {
            var lag = last - goal;
            var step = (velocity + lag * stiffness) * tick;
            point = goal + (lag + step) * left;
            velocity = (velocity - step * stiffness) * left;
        }
        else
        {
            point = target;
            velocity = default;
        }
        return (point, amount);
    }
}

public static partial class HeadSolver
{
    private const float Degree = MathF.PI / 180;

    /// <summary>Split the yaw beyond the free range between hips and back. Angles in radians, positive to the left.</summary>
    public static (float Hips, float Back) ShareYaw(float yaw, bool hipsFree, float free = 25 * Degree,
        float gain = .7f, float hipsShare = .42f, float hipsMost = 45 * Degree, float backMost = 55 * Degree)
    {
        if (!float.IsFinite(yaw)) return default;
        float past = MathF.Max(MathF.Abs(yaw) - free, 0) * gain;
        float hips = hipsFree ? MathF.Min(past * hipsShare, hipsMost) : 0;
        return (MathF.Sign(yaw) * hips, MathF.Sign(yaw) * MathF.Min(past - hips, backMost));
    }

    private static float Fade(float start, float end, float x) =>
        MotionMath.SmoothStep(Math.Clamp((x - start) / (end - start), 0, 1));

    private static float Soft(float value, float easy, float most)
    {
        float a = MathF.Abs(value);
        return a <= easy ? value : MathF.CopySign(easy + (most - easy) * (1 - MathF.Exp(-(a - easy) / (most - easy))), value);
    }

    private static Quaternion Face(Vector2 angles) => Quaternion.CreateFromYawPitchRoll(angles.X, -angles.Y, 0);

    private static Quaternion NeckTurn(Vector2 angles) =>
        Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathF.Sin(angles.X) * 6 * Degree) * Face(angles * new Vector2(.45f, .42f));

    private static Vector2 Facing(Vector3 goal, Vector3 eyes, out float confidence)
    {
        var angles = Vector2.Zero;
        var to = goal;
        float flat = 0;
        for (int i = 0; i < 4; i++)
        {
            to = goal - Vector3.Transform(eyes, Face(angles));
            flat = MathF.Sqrt(to.X * to.X + to.Z * to.Z);
            angles = new(MathF.Atan2(to.X, to.Z), MathF.Atan2(to.Y, flat));
        }
        float far = MathF.Max(to.Length(), 1e-4f);
        confidence = Fade(.12f, .45f, flat / far) * Fade(0, .3f, (MathF.Abs(to.X) + MathF.Max(to.Z, 0)) / far);
        return new(Soft(angles.X * confidence, 52 * Degree, 74 * Degree), angles.Y > 0
            ? Soft(angles.Y, 52 * Degree, 72 * Degree) : Soft(angles.Y, 34 * Degree, 52 * Degree));
    }

    /// <summary>
    /// Look squarely at a model point from the moving eyes. Ease once per frame, even at zero weight.
    /// The head takes the remainder after the weighted neck turn. Pitch is positive upward.
    /// </summary>
    public static GazeResult Look(in GazeFrame frame, Vector3 target, float weight, float seconds, ref GazeHistory history)
    {
        if (!frame.Valid || !float.IsFinite(target.LengthSquared()) || !float.IsFinite(weight + seconds)) return default;
        var inverse = Quaternion.Inverse(frame.Chest);
        var want = Facing(Vector3.Transform(target - frame.Head, inverse), frame.EyeOffset, out float confidence);
        if (frame.HasNeck)
        {
            var goes = Quaternion.Normalize(frame.Chest * NeckTurn(want) * frame.NeckRest);
            var moved = frame.Neck + Vector3.Transform(frame.Head - frame.Neck, goes * Quaternion.Inverse(frame.NeckNow));
            want = Facing(Vector3.Transform(target - moved, inverse), frame.EyeOffset, out confidence);
        }
        if (!float.IsFinite(want.LengthSquared() + confidence)) return default;
        var next = history;
        want = next.Ease(want, seconds);
        Quaternion Some(Quaternion turn) => weight <= .001f ? Quaternion.Identity :
            weight >= .999f ? turn : Quaternion.Slerp(Quaternion.Identity, turn, weight);
        var neck = frame.HasNeck ? Some(Quaternion.Normalize(frame.Chest * NeckTurn(want) * frame.NeckRest *
            Quaternion.Inverse(frame.NeckNow))) : Quaternion.Identity;
        var now = Quaternion.Normalize(neck * frame.HeadNow);
        var head = Some(Quaternion.Normalize(frame.Chest * Face(want) * frame.HeadRest * Quaternion.Inverse(now)));
        if (!ReachMath.Valid(neck) || !ReachMath.Valid(head)) return default;
        history = next;
        return new(neck, head, want.X, want.Y, confidence);
    }

    /// <summary>Eye turn in face axes from the neutral gaze. Horizontal limit in radians. Looking up leaves the iris visible.</summary>
    public static Quaternion Eyes(Vector3 direction, float most)
    {
        if (!(most > 0) || direction.LengthSquared() is not (>= 1e-8f and < float.PositiveInfinity)) return Quaternion.Identity;
        float flat = MathF.Sqrt(direction.X * direction.X + direction.Z * direction.Z);
        float yaw = MathF.Atan2(direction.X, direction.Z) * Fade(.12f, .45f, flat / MathF.Max(direction.Length(), 1e-4f));
        float high = MathF.Min(most, direction.Y > 0 ? 16 * Degree : 32 * Degree);
        return Face(new(Soft(yaw, most * .85f, most), Soft(MathF.Atan2(direction.Y, flat), high * .6f, high)));
    }

    /// <summary>
    /// Absolute model rotations for the one or two eyes present on a face. Give the latest head, the face
    /// skeleton's rest head and rest eyes, and the weight left by the expression. Both eyes use one direction.
    /// </summary>
    public static bool Eyes(in GazeFrame frame, Vector3 target, float weight, float most, Quaternion faceRest,
        ReadOnlySpan<MotionTransform> eyes, ReadOnlySpan<Quaternion> rest, Span<Quaternion> result)
    {
        if (eyes.Length is < 1 or > 2 || rest.Length != eyes.Length || result.Length < eyes.Length ||
            !ReachMath.Valid(frame.HeadNow) || !ReachMath.Valid(frame.HeadRest) || !ReachMath.Valid(faceRest) ||
            !float.IsFinite(target.LengthSquared()) || !float.IsFinite(weight + most) || most < 0) return false;
        Vector3 middle = default;
        for (int i = 0; i < eyes.Length; i++)
        {
            if (!ReachMath.Valid(eyes[i]) || !ReachMath.Valid(rest[i])) return false;
            middle += eyes[i].Position;
        }
        var face = Quaternion.Normalize(frame.HeadNow * Quaternion.Inverse(frame.HeadRest));
        var neutral = Quaternion.Normalize(frame.HeadNow * Quaternion.Inverse(faceRest));
        var inverse = Quaternion.Inverse(face);
        var turn = face * Eyes(Vector3.Transform(target - middle / eyes.Length, inverse), most) * inverse;
        Span<Quaternion> next = stackalloc Quaternion[2];
        for (int i = 0; i < eyes.Length; i++)
        {
            var desired = Quaternion.Normalize(turn * Quaternion.Normalize(neutral * rest[i]));
            next[i] = weight <= .001f ? eyes[i].Rotation : Quaternion.Slerp(eyes[i].Rotation, desired, MathF.Min(weight, 1));
            if (!ReachMath.Valid(next[i])) return false;
        }
        next[..eyes.Length].CopyTo(result);
        return true;
    }

    /// <summary>
    /// Tip back by the supplied neck and head angles about chest X, then turn partway to a model point.
    /// Fade between the two off-axis angles. All angles in radians. Pass the current face as Chest to tip in face axes.
    /// </summary>
    public static GazeResult Follow(in GazeFrame frame, Vector3 target, float weight, float share, float most, Vector2 fade,
        Vector2 tip = default, float neckShare = .42f)
    {
        if (!frame.Valid || !float.IsFinite(target.LengthSquared() + tip.LengthSquared() + fade.LengthSquared()) ||
            !float.IsFinite(weight + share + most + neckShare) || fade.Y <= fade.X || share < 0 || most < 0) return default;
        var left = Vector3.Transform(Vector3.UnitX, Quaternion.Normalize(frame.Chest));
        var neck = frame.HasNeck ? Quaternion.CreateFromAxisAngle(left, -tip.X) : Quaternion.Identity;
        var head = Quaternion.CreateFromAxisAngle(left, -tip.Y);
        var at = frame.HasNeck ? frame.Neck + Vector3.Transform(frame.Head - frame.Neck, neck) : frame.Head;
        var forward = Vector3.Transform(Vector3.UnitZ, Quaternion.Normalize(head * neck * frame.HeadNow * Quaternion.Inverse(frame.HeadRest)));
        float angle = Toward(forward, target - at, out var axis);
        float confidence = 1 - Fade(fade.X, fade.Y, angle);
        if (angle > .01f && axis != default)
        {
            float by = MathF.Min(angle * share, most) * MotionMath.SmoothStep(Math.Clamp(weight * confidence, 0, 1));
            float part = frame.HasNeck ? neckShare : 0;
            var follow = Quaternion.CreateFromAxisAngle(axis, by * part);
            // Return the two turns in parent order even though the head tipped before the neck followed.
            neck = follow * neck;
            head = Quaternion.CreateFromAxisAngle(axis, by * (1 - part)) * follow * head * Quaternion.Conjugate(follow);
        }
        return new(neck, head, 0, 0, confidence);
    }

    private static float Toward(Vector3 forward, Vector3 to, out Vector3 axis)
    {
        var way = to.LengthSquared() > 1e-10f ? Vector3.Normalize(to) : forward;
        var cross = Vector3.Cross(forward, way);
        axis = cross.LengthSquared() > 1e-6f ? Vector3.Normalize(cross) : default;
        return MathF.Acos(Math.Clamp(Vector3.Dot(forward, way), -1, 1));
    }

    /// <summary>Keep a model head orientation after a body turn. Give back share of the shortest turn, capped in radians first.</summary>
    public static GazeResult Keep(in GazeFrame frame, Quaternion wanted, float share, float most)
    {
        if (!frame.Valid || !ReachMath.Valid(wanted) || !float.IsFinite(share + most) || most < 0) return default;
        var back = MotionMath.Align(Quaternion.Normalize(wanted * Quaternion.Inverse(frame.HeadNow)), Quaternion.Identity);
        float angle = 2 * MathF.Acos(Math.Clamp(back.W, -1, 1));
        if (angle < .003f) return new(Quaternion.Identity, Quaternion.Identity, 0, 0, 1);
        if (angle > most) back = Quaternion.Slerp(Quaternion.Identity, back, most / angle);
        back = Quaternion.Slerp(Quaternion.Identity, back, Math.Clamp(share, 0, 1));
        var neck = frame.HasNeck ? Quaternion.Slerp(Quaternion.Identity, back, .5f) : Quaternion.Identity;
        var desired = Quaternion.Normalize(back * frame.HeadNow);
        var head = Quaternion.Normalize(desired * Quaternion.Inverse(Quaternion.Normalize(neck * frame.HeadNow)));
        return new(neck, head, 0, 0, 1);
    }

    /// <summary>Predict a model point and its orientation when its forward (+Z) turns about a pivot. Cap in radians before weighting.</summary>
    public static MotionTransform Predict(in MotionTransform point, Vector3 pivot, Vector3 target, float share, float most, float weight)
    {
        if (!ReachMath.Valid(point) || !float.IsFinite(pivot.LengthSquared() + target.LengthSquared()) ||
            !float.IsFinite(share + most + weight) || most < 0 || share < 0) return default;
        float angle = Toward(Vector3.Transform(Vector3.UnitZ, point.Rotation), target - point.Position, out var axis);
        if (axis == default) return point;
        var by = Quaternion.CreateFromAxisAngle(axis, MathF.Min(angle * share, most) * Math.Clamp(weight, 0, 1));
        return new(pivot + Vector3.Transform(point.Position - pivot, by), Quaternion.Normalize(by * point.Rotation), point.Scale);
    }

    /// <summary>Upward pitch in radians still needed after removing the previous lean from the unit forward direction.</summary>
    public static float PitchNeeded(float requested, Vector3 forward, float previous, float most) =>
        Math.Clamp(requested - (MathF.Asin(Math.Clamp(forward.Y, -.9f, .9f)) - previous), 0, MathF.Max(0, most));
}
