using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// What brings a hand to an aim for <see cref="HandContactDrag"/>: a program's own drag, with its settings and its report, or <see cref="ContactArm"/>.
/// The same pose, aim and bend must give the same answer every time.
/// </summary>
public interface IContactArm
{
    /// <summary>
    /// What the drag keeps from one frame to the next: one object for the whole drag, given to every whole-arm solve of it, and
    /// <see cref="ReachWay.Keep"/> called once a frame, for the pose shown. The contact tells in it which solves are its own.
    /// </summary>
    ReachWay Way { get; }

    /// <summary>The last stage a whole arm may run (<see cref="ArmReachSolver.Solve"/>); without a meaning for a limb alone.</summary>
    ArmStage ArmCap { get; set; }

    /// <summary>
    /// <paramref name="pose"/> (model space, never written to) with the hand brought to <paramref name="aim"/>, the elbow turned by <paramref name="bend"/> degrees. The drag's own solver is given the
    /// drag's start, the limb beside a whole arm any pose of it, to go on from there.
    /// </summary>
    MotionTransform[] MoveTo(MotionTransform[] pose, Vector3 aim, float bend);
}

/// <summary>A hand's drag by the library's own solvers: its limb alone, or its whole arm. One object per drag, for the way round a body it keeps (<see cref="Keep"/>).</summary>
public sealed class ContactArm : IContactArm
{
    // A bone turned less than this (its turn's squared vector part) kept its pose: float noise.
    private const float TurnNoise = 2e-8f;

    private readonly PoseRig skeleton;
    private readonly PinChain limb;
    private readonly LimbRest rest;
    private readonly ArmChain? arm;
    private readonly bool holdHead;

    private ContactArm(PoseRig skeleton, PinChain limb, LimbRest rest, ArmChain? arm, bool holdHead) =>
        (this.skeleton, this.limb, this.rest, this.arm, this.holdHead) = (skeleton, limb, rest, arm, holdHead);

    /// <summary>The limb of <paramref name="hand"/> alone (<see cref="PinSolver.Reach"/>); null for a bone that ends no limb.</summary>
    public static ContactArm? Limb(PoseRig skeleton, string hand) =>
        PinSolver.Limb(skeleton, hand) is { Chain.Shape: PinChainShape.Limb } found ? new ContactArm(skeleton, found.Chain, found.LimbRest, null, false) : null;

    /// <summary>The whole arm of <paramref name="hand"/> (<see cref="ArmReachSolver"/>), the head kept facing as it does with <paramref name="holdHead"/>; null where <see cref="ArmReachSolver.Chain"/> finds none.</summary>
    public static ContactArm? Whole(PoseRig skeleton, string hand, bool holdHead = true) =>
        ArmReachSolver.Chain(skeleton, hand) is { } arm ? new ContactArm(skeleton, arm.Limb, arm.Rest, arm, holdHead) : null;

    public ArmStage ArmCap { get; set; } = ArmStage.Back;

    /// <summary>What a whole arm keeps out of; null for the rig's capsules (<see cref="ArmChain.Body"/>).</summary>
    public IArmObstacle? Obstacle { get; set; }

    /// <summary>Where the last whole-arm solve settled its aim.</summary>
    public ArmStage Stage { get; private set; }

    /// <summary>
    /// The last <see cref="MoveTo"/> is the pose shown, or what <see cref="HandContactDrag"/> made of it: a whole arm stays on its way round a body from
    /// there, and so does a settled palm (<see cref="ReachWay"/>). Once a frame, after both.
    /// </summary>
    public void Keep() => Way.Keep();

    public ReachWay Way { get; } = new();

    public MotionTransform[] MoveTo(MotionTransform[] pose, Vector3 aim, float bend)
    {
        var start = MotionMath.LocalSpace(skeleton, pose);
        var (local, model) = ((MotionTransform[])start.Clone(), (MotionTransform[])pose.Clone());
        if (arm == null)
            PinSolver.Reach(skeleton, local, model, limb, aim, rest, 1, bend);
        else
            (Stage, _) = ArmReachSolver.Solve(skeleton, local, model, arm, aim, bend, holdHead, start, Obstacle ?? arm.Body, most: ArmCap, way: Way);
        // Every bone the solve left alone keeps the pose's own value.
        var target = (MotionTransform[])pose.Clone();
        var replaced = new bool[pose.Length];
        for (var b = 0; b < pose.Length; b++)
        {
            var parent = skeleton.Bones[b].Parent;
            var moved = Quaternion.Inverse(Quaternion.Normalize(start[b].Rotation)) * Quaternion.Normalize(local[b].Rotation);
            if (parent >= 0 && replaced[parent] || new Vector3(moved.X, moved.Y, moved.Z).LengthSquared() >= TurnNoise || start[b].Position != local[b].Position)
            {
                replaced[b] = true;
                target[b] = model[b] with { Scale = pose[b].Scale };
            }
        }
        return target;
    }
}
