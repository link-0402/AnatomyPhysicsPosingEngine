using System.Numerics;

namespace Ape.Posing;

/// <summary>What is to reach a target. A hand reaches from its own shoulder.</summary>
public enum ReachPoint { Hips, HeadPoint, LeftHand, RightHand }

/// <summary>
/// Where to hold the ankle and how to turn the foot, both in world space. Pole is a world direction for the knee
/// (zero lets it bend naturally). Swing turns it about the leg in radians, mirrored on the right.
/// </summary>
public readonly record struct FootTarget(Vector3 At, Quaternion Turn, Vector3 Pole = default, float Swing = 0);

/// <summary>
/// A live pose borrowed for one solve. Model positions already include all bone scales. The root alone takes them to
/// world metres. Unit sizes prescribed distances in model space, independently of the root.
/// </summary>
public readonly ref struct ReachFrame(ReachRig rig, ReadOnlySpan<MotionTransform> model, MotionTransform root, float unit = 1)
{
    public ReachRig Rig { get; } = rig;
    public ReadOnlySpan<MotionTransform> Model { get; } = model;
    public MotionTransform Root { get; } = root;
    public float Unit { get; } = unit;
    /// <summary>Null keeps the foot where the pose has it, turn included.</summary>
    public FootTarget? Left { get; init; }
    /// <inheritdoc cref="Left"/>
    public FootTarget? Right { get; init; }

    /// <summary>Check both legs before moving either. Other bones, such as hidden equipment, may have zero scale.</summary>
    public bool Valid => Posed && Rig.MissingBone == null && Bone(Rig.Body) && Bone(Rig.Hips) &&
        Leg(Rig.Left) && Leg(Rig.Right);

    // Enough to read any joint. Turning the back alone asks nothing of the legs.
    internal bool Posed => Rig != null && Model.Length == Rig.Rest.Length &&
        Unit is > 0 and < float.PositiveInfinity && ReachMath.Valid(Root);

    /// <summary>Whether the frame also has the joints needed for this target.</summary>
    public bool ValidFor(ReachPoint point)
    {
        if (!Valid)
            return false;
        if (point == ReachPoint.Hips)
            return true;
        var back = Rig.Back;
        if (!Bone(back[0]) || !Bone(back[1]) || !Bone(back[2]))
            return false;
        return point switch
        {
            ReachPoint.HeadPoint => Bone(back[3]) && Bone(back[4]),
            ReachPoint.LeftHand => Bone(Rig.LeftShoulder),
            ReachPoint.RightHand => Bone(Rig.RightShoulder),
            _ => false,
        };
    }

    private bool Leg(ReachRig.Leg leg) => Bone(leg.Thigh) && Bone(leg.Knee) && (leg.Calf < 0 || Bone(leg.Calf)) &&
        Bone(leg.Ankle) && (leg.Toe < 0 || Bone(leg.Toe));

    internal bool Bone(int bone) => bone >= 0 && ReachMath.Valid(Model[bone]);

    internal Vector3 ToWorld(Vector3 point) => ReachMath.Transform(Root, point);
    internal Vector3 ToModel(Vector3 point) => ReachMath.Untransform(Root, point);

    // A plane's normal goes by the inverse transpose, even when the actor is taller than it is wide.
    internal Vector3 NormalToWorld(Vector3 normal) =>
        Vector3.Normalize(Vector3.Transform(normal / Root.Scale, Quaternion.Normalize(Root.Rotation)));
}

// Live poses stretch a child's offset along the parent's axes. Editor poses use MotionMath.
internal static class ReachMath
{
    internal static bool Valid(Quaternion turn) => turn.LengthSquared() is > 0 and < float.PositiveInfinity;

    internal static bool Valid(in MotionTransform t) =>
        float.IsFinite(t.Position.LengthSquared()) && Valid(t.Rotation) &&
        float.IsFinite(t.Scale.LengthSquared()) && MathF.Abs(t.Scale.X) > 1e-12f &&
        MathF.Abs(t.Scale.Y) > 1e-12f && MathF.Abs(t.Scale.Z) > 1e-12f;

    internal static Vector3 Transform(in MotionTransform parent, Vector3 point) =>
        parent.Position + Vector3.Transform(parent.Scale * point, Quaternion.Normalize(parent.Rotation));

    internal static Vector3 Untransform(in MotionTransform parent, Vector3 point) =>
        Vector3.Transform(point - parent.Position, Quaternion.Conjugate(Quaternion.Normalize(parent.Rotation))) / parent.Scale;

    internal static MotionTransform Compose(in MotionTransform parent, in MotionTransform local) =>
        new(Transform(parent, local.Position), Quaternion.Normalize(parent.Rotation * local.Rotation), parent.Scale * local.Scale);

    internal static MotionTransform Relative(in MotionTransform parent, in MotionTransform model) =>
        new(Untransform(parent, model.Position), Quaternion.Normalize(Quaternion.Conjugate(parent.Rotation) * model.Rotation),
            model.Scale / parent.Scale);
}
