using System.Numerics;

namespace LinkIk;

/// <summary>
/// A solved arm in the few numbers another machine needs to make it again without a search and without a mesh: where the wrist is
/// and how the hand's bone is turned, in the common space, and what is left to choose then. The collarbone and the elbow are in
/// degrees from the natural ones, as in <see cref="ArmSetting"/>. Told against the skin the hand is on, it stays there on a body
/// that breathes out of step.
/// </summary>
public readonly record struct ArmTold(Vector3 Wrist, Quaternion Hand, float Swing, float Raise, float Forward, Grip Grip) {
    /// <summary>The way out of the skin the palm lies on.</summary>
    public Vector3 Outward(ArmRig rig) => -Vector3.Transform(rig.PalmSide, Hand);
}

public readonly partial struct ArmPose {
    /// <summary>For a held arm, not one on its way.</summary>
    public ArmTold Tell(in ArmFrame frame) =>
        new(frame.ToWorld(WristAt), Quaternion.Normalize(frame.Turn * Hand), Setting.Swing, Setting.Raise, Setting.Forward, Grip);
}

public sealed partial class ArmRig {
    /// <summary>
    /// The arm that was told, on this body. It needs only the bones: a rig on a <see cref="BodyData"/> without a mesh will do. A
    /// wrist out of reach is pulled in along the line from the shoulder; <paramref name="shortBy"/> says how far, metres.
    /// </summary>
    /// <returns>Does not reach when there is no arm for it at all.</returns>
    public ArmPose Build(in ArmFrame frame, in ArmTold told, out float shortBy) {
        shortBy = 0;
        float turn = told.Hand.LengthSquared();
        if (!frame.IsValid || !(turn > .01f) || !float.IsFinite(turn + told.Wrist.LengthSquared() + told.Swing + told.Raise + told.Forward)) return default;
        for (int i = 0; i < Fingers; i++) if (!float.IsFinite(told.Grip[i].LengthSquared())) return default;
        var wrist = frame.ToBody(told.Wrist);
        var pose = ArmPose.Build(this, frame, wrist, Quaternion.Normalize(Quaternion.Conjugate(frame.Turn) * told.Hand), new(0, told.Swing, told.Raise, told.Forward), true);
        if (pose.Reaches) shortBy = Vector3.Distance(wrist, pose.WristAt);
        return pose.With(told.Grip);
    }
}

/// <summary>Nothing anywhere: for a way that has no body to go round.</summary>
sealed class Nobody : IBodyClearance {
    public static readonly Nobody There = new();
    public BodySnapshot Snapshot => throw new NotSupportedException();
    public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) => new(1, 0, default, Quality.ProvenClear);
}
