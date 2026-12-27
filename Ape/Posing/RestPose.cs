using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// A whole pose kept as each bone's turn from its rest against its parent's, put on a body that stands in another pose. Such turns fit
/// every body with the same joints: each bone keeps the distance from its parent it has in <paramref name="start"/>, and its scale.
/// Every bone goes from <see cref="Leave"/> or one of the Put methods into <paramref name="posed"/>, parents first. Pure.
/// </summary>
/// <param name="rest">Each bone's model-space turn at rest.</param>
/// <param name="start">Model space, as animated.</param>
/// <param name="posed">The result, model space. A buffer of its own: it is read again for each child.</param>
public readonly ref struct RestPose(ReadOnlySpan<short> parents, ReadOnlySpan<Quaternion> rest, ReadOnlySpan<MotionTransform> start, Span<MotionTransform> posed)
{
    private readonly ReadOnlySpan<short> parents = parents;
    private readonly ReadOnlySpan<Quaternion> rest = rest;
    private readonly ReadOnlySpan<MotionTransform> start = start;
    private readonly Span<MotionTransform> posed = posed;

    /// <summary>False for a root, and for a bone the animation has no turn for: only <see cref="Leave"/> will do.</summary>
    public bool Hangs(int bone) => parents[bone] >= 0 && parents[bone] < bone && float.IsFinite(start[bone].Rotation.LengthSquared());

    /// <summary>The bone's model-space turn from rest, as animated.</summary>
    public Quaternion StartTurned(int bone) => Turned(start, bone);

    /// <summary>The bone's model-space turn from rest, as posed so far.</summary>
    public Quaternion Turned(int bone) => Turned(posed, bone);

    /// <summary>What such a pose holds: the bone's turn from rest against its parent's, as animated.</summary>
    public Quaternion Change(int bone) => Quaternion.Normalize(Quaternion.Inverse(StartTurned(parents[bone])) * StartTurned(bone));

    /// <summary>Where the posed parent carries the bone.</summary>
    public Vector3 At(int bone)
    {
        int parent = parents[bone];
        var off = Vector3.Transform(start[bone].Position - start[parent].Position, Quaternion.Inverse(Quaternion.Normalize(start[parent].Rotation)));
        return posed[parent].Position + Vector3.Transform(off, posed[parent].Rotation);
    }

    /// <summary>The bone as animated.</summary>
    public void Leave(int bone) => posed[bone] = start[bone] with { Rotation = Quaternion.Normalize(start[bone].Rotation) };

    /// <summary>Turned <paramref name="change"/> from rest against its parent. False, and as animated, when that is no number.</summary>
    public bool Put(int bone, Quaternion change) => Put(bone, Turned(parents[bone]) * change, At(bone));

    /// <summary>Turned <paramref name="turned"/> from rest and put at <paramref name="at"/>, both in model space.</summary>
    public bool Put(int bone, Quaternion turned, Vector3 at)
    {
        var turn = Quaternion.Normalize(turned * rest[bone]);
        if (!float.IsFinite(turn.LengthSquared() + at.LengthSquared()))
        {
            Leave(bone);
            return false;
        }
        posed[bone] = new(at, turn, start[bone].Scale);
        return true;
    }

    private Quaternion Turned(ReadOnlySpan<MotionTransform> pose, int bone) => Quaternion.Normalize(pose[bone].Rotation * Quaternion.Inverse(rest[bone]));
}
