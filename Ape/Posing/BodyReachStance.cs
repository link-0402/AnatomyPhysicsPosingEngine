using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// The turns that levelled the hips on a kneel and kept the back above them, read from its moves. Keep them to put the hips
/// somewhere while the kneel itself can't be solved. Default for hips that weren't levelled.
/// </summary>
public readonly record struct HipsLevel(Quaternion Hips, ReachMove Waist, ReachMove Back, ReachMove Chest)
{
    /// <summary>Read a successful solve's moves. Any other number of moves than legs and three back joints gives the default.</summary>
    public static HipsLevel Of(ReadOnlySpan<ReachMove> moves) => moves.Length == BodyReach.LegMoves + 3
        ? new(moves[0].Rotation, moves[^3], moves[^2], moves[^1]) : default;
}

/// <summary>What a body stood or knelt on, read before something else moves it in the pose: both feet and knees in the world, and how
/// far each ankle was from its hip in model space.</summary>
public readonly record struct Stood(FootTarget Left, FootTarget Right, Vector3 LeftKnee, Vector3 RightKnee, float LeftReach, float RightReach)
{
    /// <summary>Read the pose as it is. Default for a body without both legs.</summary>
    public static Stood Of(in ReachFrame frame)
    {
        if (!frame.Valid)
            return default;
        var (left, right) = (frame.Rig.Left, frame.Rig.Right);
        return new(Foot(frame, left), Foot(frame, right), frame.ToWorld(frame.Model[left.Knee].Position), frame.ToWorld(frame.Model[right.Knee].Position),
            Reach(frame, left), Reach(frame, right));
    }

    private static FootTarget Foot(in ReachFrame frame, ReachRig.Leg leg) => new(frame.ToWorld(frame.Model[leg.Ankle].Position),
        Quaternion.Normalize(Quaternion.Normalize(frame.Root.Rotation) * frame.Model[leg.Ankle].Rotation));
    private static float Reach(in ReachFrame frame, ReachRig.Leg leg) => Vector3.Distance(frame.Model[leg.Thigh].Position, frame.Model[leg.Ankle].Position);
}

public static partial class BodyReach
{
    /// <summary>
    /// Give both feet pins a pole that goes over from the bend in the pose to straight ahead of the body during the first
    /// twelve centimetres of drop at size one, however the toes point. A foot without a pin or no drop is left as it is.
    /// </summary>
    public static ReachFrame KneesAhead(scoped in ReachFrame frame, float drop)
    {
        if (!(drop > 0) || !frame.Valid)
            return frame;
        float share = MotionMath.SmoothStep(MathF.Min(drop / .12f, 1));
        return frame with { Left = Ahead(frame, frame.Rig.Left, frame.Left, share), Right = Ahead(frame, frame.Rig.Right, frame.Right, share) };
    }

    private static FootTarget? Ahead(in ReachFrame frame, ReachRig.Leg leg, FootTarget? foot, float share)
    {
        if (foot is not { } pin)
            return null;
        var hip = frame.Model[leg.Thigh].Position;
        var axis = Unit(frame.Model[leg.Ankle].Position - hip, -Vector3.UnitY);
        var bend = frame.Model[leg.Knee].Position - hip;
        bend -= axis * Vector3.Dot(bend, axis);
        // A nearly straight leg has hardly a bend to read. Lean it forward.
        var was = Unit(bend + Vector3.UnitZ * (.012f * frame.Unit), Vector3.UnitZ);
        var pole = Vector3.Lerp(was, Vector3.UnitZ, share);
        return pin with { Pole = Vector3.Transform(pole * frame.Root.Scale, Quaternion.Normalize(frame.Root.Rotation)) };
    }

    /// <summary>
    /// Ease from the feet last shown to the feet pinned in the frame. Share is the part of the shown ones left, from one down
    /// to zero. Position, turn and pole go together. As a foot turns on the way its toe stays above the world ground height,
    /// or as low as the pinned foot has it. A default target or a foot without a pin leaves the frame's own.
    /// </summary>
    public static ReachFrame Follow(scoped in ReachFrame frame, in FootTarget left, in FootTarget right, float share, float groundY)
    {
        if (!frame.Valid || !float.IsFinite(share + groundY))
            return frame;
        share = Math.Clamp(share, 0, 1);
        return frame with { Left = Follow(frame, frame.Rig.Left, frame.Left, left, share, groundY), Right = Follow(frame, frame.Rig.Right, frame.Right, right, share, groundY) };
    }

    private static FootTarget? Follow(in ReachFrame frame, ReachRig.Leg leg, FootTarget? foot, in FootTarget shown, float share, float groundY)
    {
        if (foot is not { } live || shown.Turn == default || !ReachMath.Valid(live.Turn))
            return foot;
        var at = Vector3.Lerp(live.At, shown.At, share);
        var turn = Quaternion.Slerp(live.Turn, shown.Turn, share);
        if (leg.Toe >= 0)
        {
            var ankle = frame.Model[leg.Ankle];
            // The toe in the foot's own axes, sized as in the world.
            var toe = Vector3.Transform((frame.Model[leg.Toe].Position - ankle.Position) * frame.Root.Scale, Quaternion.Conjugate(Quaternion.Normalize(ankle.Rotation)));
            float down = live.At.Y + Vector3.Transform(toe, live.Turn).Y;
            at.Y = MathF.Max(at.Y, MathF.Min(groundY, down) - Vector3.Transform(toe, turn).Y);
        }
        return new(at, turn, Vector3.Lerp(live.Pole, shown.Pole, share), live.Swing + (shown.Swing - live.Swing) * share);
    }

    /// <summary>
    /// Put the hips near a world target with a share of an earlier kneel's levelling still in them, from one down to zero.
    /// Allow three more moves than LegMoves for the back.
    /// </summary>
    public static ReachResult PlaceHips(in ReachFrame frame, Vector3 target, in HipsLevel level, float share,
        Span<ReachMove> moves, in ReachState previous = default)
    {
        if (level.Hips == default || !(share > 0))
            return PlaceHips(frame, target, moves, previous);
        if (moves.Length < LegMoves + 3)
            return default;
        var roll = Quaternion.Slerp(Quaternion.Identity, level.Hips, MathF.Min(share, 1));
        var result = Stand(frame, target, 0, false, moves, previous, roll);
        if (!result.Found)
            return result;
        int next = result.MoveCount;
        foreach (var turn in (ReadOnlySpan<ReachMove>)[level.Waist, level.Back, level.Chest])
            moves[next++] = turn with { Rotation = Quaternion.Slerp(Quaternion.Identity, turn.Rotation, MathF.Min(share, 1)) };
        return result with { MoveCount = next };
    }

    /// <summary>
    /// A pose between two placements of the same frame, both feet on their pins. The hips go in a line and each knee's
    /// direction from one to the other. Level is what the first one had in it, left behind on the way.
    /// </summary>
    public static ReachResult Between(in ReachFrame frame, in ReachResult from, in ReachResult to, float share,
        in HipsLevel level, Span<ReachMove> moves, in ReachState previous = default)
    {
        if (!from.Found || !to.Found || !float.IsFinite(share))
            return default;
        share = Math.Clamp(share, 0, 1);
        var root = frame.Root;
        FootTarget? Pin(FootTarget? foot, Vector3 a, Vector3 b) => foot is { } pin
            ? pin with { Pole = Vector3.Transform(Vector3.Lerp(a, b, share) * root.Scale, Quaternion.Normalize(root.Rotation)) } : null;
        var pinned = frame with
        {
            Left = Pin(frame.Left, from.Next.LeftPole, to.Next.LeftPole),
            Right = Pin(frame.Right, from.Next.RightPole, to.Next.RightPole)
        };
        return PlaceHips(pinned, Vector3.Lerp(from.Hips, to.Hips, share), level, 1 - share, moves, previous);
    }

    /// <summary>
    /// PlaceHips for a body that something has moved or turned in the pose since it stood as told. Both feet go back where they
    /// were, and by a share of the way the knees of a kneeling body too. The hips give way as little as the legs allow, before
    /// a leg locks straight or as far as it was out already. Knees the thighs can't bring back stay free.
    /// </summary>
    public static ReachResult KeepStance(in ReachFrame frame, Vector3 target, in Stood stood, float knees, Span<ReachMove> moves, in ReachState previous = default)
    {
        if (!frame.Valid || stood.Left.Turn == default || !float.IsFinite(knees))
            return default;
        var pinned = frame with { Left = stood.Left with { Pole = Knee(frame, frame.Rig.Left) }, Right = stood.Right with { Pole = Knee(frame, frame.Rig.Right) } };
        var body = frame.Model[frame.Rig.Body].Position;
        var wanted = frame.ToModel(target) - body;
        var (left, right) = (frame.Rig.Left, frame.Rig.Right);
        var shift = Fit(Short(frame, left, stood.Left, stood.LeftReach), Short(frame, right, stood.Right, stood.RightReach), wanted, out var near) ? near : wanted;
        var free = PlaceHips(pinned, frame.ToWorld(body + shift), moves, previous) is { Found: true } placed ? placed with { Remaining = target - placed.Hips } : default;
        if (!free.Found || !(knees > 0) || !Fit(Thigh(frame, left, stood.LeftKnee), Thigh(frame, right, stood.RightKnee), wanted, out shift))
            return free;
        var held = free with
        {
            Hips = frame.ToWorld(body + shift),
            Next = new(Way(frame, left, stood.Left, stood.LeftKnee, shift), Way(frame, right, stood.Right, stood.RightKnee, shift))
        };
        var kept = Between(pinned, free, held, knees, default, moves, previous);
        return kept.Found ? kept with { Remaining = target - kept.Hips } : free;
    }

    // The way the knee is bent. With hardly a bend to read, the thigh's own front, so that it's right lying down too.
    private static Vector3 Knee(in ReachFrame frame, ReachRig.Leg leg)
    {
        var (hip, thigh) = (frame.Model[leg.Thigh].Position, frame.Model[leg.Knee].Position - frame.Model[leg.Thigh].Position);
        var axis = Unit(frame.Model[leg.Ankle].Position - hip, -Vector3.UnitY);
        var front = Vector3.Transform(Vector3.UnitZ, frame.Model[leg.Thigh].Rotation * Quaternion.Conjugate(frame.Rig.Rest[leg.Thigh].Rotation));
        var bend = Across(thigh, axis);
        float trust = MotionMath.SmoothStep(Math.Clamp((bend.Length() / thigh.Length() - .02618f) / (.07846f - .02618f), 0, 1));
        var way = Vector3.Lerp(Unit(Across(front, axis), default), Unit(bend, default), trust);
        return Vector3.Transform(way * frame.Root.Scale, Quaternion.Normalize(frame.Root.Rotation));
    }

    // A whole leg, not to be locked straight.
    private static Leg Short(in ReachFrame frame, ReachRig.Leg leg, in FootTarget foot, float was)
    {
        var (hip, knee, ankle) = (frame.Model[leg.Thigh].Position, frame.Model[leg.Knee].Position, frame.Model[leg.Ankle].Position);
        float thigh = Vector3.Distance(hip, knee), shin = Vector3.Distance(knee, ankle), least = MathF.Abs(thigh - shin);
        return new(hip, frame.ToModel(foot.At), least, MathF.Max(least, MathF.Min(thigh + shin, MathF.Max(thigh + shin - .001f * frame.Unit, was))));
    }

    // Just the thigh, on a knee that stays put.
    private static Leg Thigh(in ReachFrame frame, ReachRig.Leg leg, Vector3 knee)
    {
        var hip = frame.Model[leg.Thigh].Position;
        float length = Vector3.Distance(hip, frame.Model[leg.Knee].Position);
        return new(hip, frame.ToModel(knee), length, length);
    }

    private static Vector3 Way(in ReachFrame frame, ReachRig.Leg leg, in FootTarget foot, Vector3 knee, Vector3 shift)
    {
        var hip = frame.Model[leg.Thigh].Position + shift;
        return Unit(Across(frame.ToModel(knee) - hip, Unit(frame.ToModel(foot.At) - hip, -Vector3.UnitY)), default);
    }

    /// <summary>
    /// Where a shoulder goes with the body moved and turned in model axes, then up to three back joints turned from the waist up,
    /// each about its moved place. Nothing's replayed. Turn is what they add up to there. False for a missing joint.
    /// </summary>
    public static bool ShoulderAfter(in ReachFrame frame, Vector3 translation, Quaternion body, ReadOnlySpan<Quaternion> back, MotionSide side,
        out Vector3 at, out Quaternion turn)
    {
        (at, turn) = (default, body);
        if (back.Length > 3 || !frame.ValidFor(side == MotionSide.Left ? ReachPoint.LeftHand : ReachPoint.RightHand) || !ReachMath.Valid(body))
            return false;
        var from = frame.Model[frame.Rig.Body].Position;
        at = from + translation;
        for (int i = 0; i < back.Length; i++)
        {
            var joint = frame.Model[frame.Rig.Back[i]].Position;
            at += Vector3.Transform(joint - from, turn);
            (from, turn) = (joint, Quaternion.Normalize(back[i] * turn));
        }
        at += Vector3.Transform(frame.Model[side == MotionSide.Left ? frame.Rig.LeftShoulder : frame.Rig.RightShoulder].Position - from, turn);
        return float.IsFinite(at.LengthSquared()) && ReachMath.Valid(turn);
    }

    // The body's own left, from hip to hip.
    private static Vector3 AcrossHips(in ReachFrame frame) =>
        Unit(frame.Model[frame.Rig.Left.Thigh].Position - frame.Model[frame.Rig.Right.Thigh].Position, Vector3.UnitX);

    /// <summary>
    /// Pitch the back's joints about the line from hip to hip, each by its own angle in radians, forward above zero. Give
    /// one to five from the waist up.
    /// </summary>
    public static int Pitch(in ReachFrame frame, ReadOnlySpan<float> angles, Span<ReachMove> moves)
    {
        if (angles.Length is < 1 or > BackMoves || moves.Length < angles.Length || !HasBack(frame, angles.Length))
            return 0;
        foreach (float angle in angles)
            if (!float.IsFinite(angle))
                return 0;
        var left = AcrossHips(frame);
        for (int i = 0; i < angles.Length; i++)
            moves[i] = new(frame.Rig.Back[i], default, Quaternion.CreateFromAxisAngle(left, angles[i]));
        return angles.Length;
    }

    /// <summary>
    /// Set each joint's Bias to pitch it to an angle against its rest on the joint below, about the line from hip to hip.
    /// Whatever the pose has it pitched is undone, its roll and yaw stay. Give five angles in radians, forward above zero,
    /// and the share of the way there. Tipped is a forward turn of the whole body already in the pose. It counts toward the
    /// waist's forward bend. Limits are left alone. False for a missing joint or nonfinite angle, with nothing written.
    /// </summary>
    public static bool ShapeBack(in ReachFrame frame, ReadOnlySpan<float> angles, float weight, Span<BackJoint> joints, float tipped = 0)
    {
        if (angles.Length != BackMoves || joints.Length != BackMoves || !frame.ValidFor(ReachPoint.HeadPoint) || !float.IsFinite(weight + tipped))
            return false;
        foreach (float angle in angles)
            if (!float.IsFinite(angle))
                return false;
        var left = AcrossHips(frame);
        var rest = frame.Rig.Rest;
        for (int i = 0; i < BackMoves; i++)
        {
            int bone = frame.Rig.Back[i], below = i == 0 ? frame.Rig.Body : frame.Rig.Back[i - 1];
            var own = Quaternion.Normalize(Quaternion.Conjugate(rest[below].Rotation) * rest[bone].Rotation);
            var off = Quaternion.Normalize(frame.Model[bone].Rotation * Quaternion.Conjugate(own) * Quaternion.Conjugate(Quaternion.Normalize(frame.Model[below].Rotation)));
            if (off.W < 0)
                off = -off;
            float now = 2 * MathF.Atan2(Vector3.Dot(new(off.X, off.Y, off.Z), left), off.W);
            float by = (angles[i] - (float.IsFinite(now) ? now : 0)) * weight;
            if (i == 0 && by > 0)
                by = MathF.Max(by - tipped, 0);
            joints[i] = joints[i] with { Bias = Quaternion.CreateFromAxisAngle(left, by) };
        }
        return true;
    }

    /// <summary>
    /// Turn the head back toward a model orientation it had before the body moved: by a share of the way and at most so many
    /// radians, then as much of that as weight says. Under 0.02 radians it stays. One move.
    /// </summary>
    public static int RestoreHead(in ReachFrame frame, Quaternion was, float share, float most, float weight, Span<ReachMove> moves)
    {
        if (moves.Length < 1 || !frame.ValidFor(ReachPoint.HeadPoint) || !ReachMath.Valid(was) || !float.IsFinite(share + weight) || !(most >= 0))
            return 0;
        int head = frame.Rig.Back[4];
        var back = MotionMath.Align(Quaternion.Normalize(was * Quaternion.Inverse(frame.Model[head].Rotation)), Quaternion.Identity);
        float angle = 2 * MathF.Acos(MathF.Min(back.W, 1));
        if (!(angle > .02f))
            return 0;
        moves[0] = new(head, default, Quaternion.Slerp(Quaternion.Identity, back, MathF.Min(share, most / angle) * Math.Clamp(weight, 0, 1)));
        return 1;
    }

    /// <summary>
    /// Put the neck, and the head on it, back toward the model place and orientation it had before the back moved, by weight from 0 to 1.
    /// The neck gives by what the chest moved, so keep to small moves. Zero or one move.
    /// </summary>
    public static int RestoreNeck(in ReachFrame frame, in MotionTransform was, float weight, Span<ReachMove> moves)
    {
        if (moves.Length < 1 || !frame.ValidFor(ReachPoint.HeadPoint) || !ReachMath.Valid(was) || !(weight > 0))
            return 0;
        var neck = frame.Model[frame.Rig.Back[3]];
        weight = MathF.Min(weight, 1);
        moves[0] = new(frame.Rig.Back[3], (was.Position - neck.Position) * weight,
            Quaternion.Slerp(Quaternion.Identity, Quaternion.Normalize(was.Rotation * Quaternion.Inverse(neck.Rotation)), weight));
        return 1;
    }

    /// <summary>
    /// Turn the upper arms back to the model orientations they had before the body moved, by a share of the way, so they hang as
    /// they did. Null leaves that arm with the body. Up to two moves.
    /// </summary>
    public static int RestoreArms(in ReachFrame frame, Quaternion? left, Quaternion? right, float share, Span<ReachMove> moves)
    {
        if (moves.Length < 2 || !frame.Valid || !(share > 0))
            return 0;
        int count = 0;
        for (int side = 0; side < 2; side++)
        {
            int arm = side == 0 ? frame.Rig.LeftShoulder : frame.Rig.RightShoulder;
            if ((side == 0 ? left : right) is not { } was || arm < 0 || !ReachMath.Valid(was) || !ReachMath.Valid(frame.Model[arm]))
                continue;
            var back = MotionMath.Align(Quaternion.Normalize(was * Quaternion.Inverse(frame.Model[arm].Rotation)), Quaternion.Identity);
            if (back.W < .999999f)
                moves[count++] = new(arm, default, Quaternion.Slerp(Quaternion.Identity, back, MathF.Min(share, 1)));
        }
        return count;
    }
}
