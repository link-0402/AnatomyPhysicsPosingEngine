using System.Numerics;

namespace Ape.Posing;

public static partial class HandShapes
{
    /// <summary>
    /// Interpolates a flat table of grip shapes, one row of <paramref name="stride"/> numbers per increasing width.
    /// Widths have the caller's units, positive for log interpolation. Outside the table use the nearest row.
    /// Writes only the first row of <paramref name="result"/>. The caller keeps any easing between frames.
    /// </summary>
    public static void Sample(ReadOnlySpan<float> widths, ReadOnlySpan<float> rows, int stride, float width,
        bool logarithmic, Span<float> result)
    {
        if (widths.IsEmpty || stride <= 0 || rows.Length / stride < widths.Length || result.Length < stride || !float.IsFinite(width))
            return;
        int i = 0;
        while (i + 1 < widths.Length && widths[i + 1] <= width) i++;
        var a = rows.Slice(i * stride, stride);
        if (width <= widths[i] || i + 1 == widths.Length)
        {
            a.CopyTo(result);
            return;
        }
        float low = widths[i], high = widths[i + 1];
        if (logarithmic)
            (low, high, width) = (MathF.Log(low), MathF.Log(high), MathF.Log(width));
        if (!(high > low) || !float.IsFinite(high - low)) return;
        var t = Math.Clamp((width - low) / (high - low), 0, 1);
        var b = rows.Slice((i + 1) * stride, stride);
        for (int k = 0; k < stride; k++) result[k] = a[k] + (b[k] - a[k]) * t;
    }

    /// <summary>
    /// Aims and rolls the fingers of a hand prepared by <see cref="HandRig.For"/>. All three inputs use model
    /// axes and skeleton indices. A zero direction leaves a joint alone. An empty across span keeps its roll.
    /// Replay the returned moves in order, turning each branch at the joint. Zero on invalid input or short
    /// output, without writing any moves. No state is kept.
    /// </summary>
    public static int Apply(HandRig rig, ReadOnlySpan<MotionTransform> start, ReadOnlySpan<Vector3> directions,
        ReadOnlySpan<Vector3> across, Span<ReachMove> moves) => Aim(rig, start, directions, across, false, moves);

    /// <summary>
    /// As <see cref="Apply"/>, but the roll is given by the way each joint's pad faces. At rest a finger's
    /// pad faces out of the palm and the thumb's across it, away from the index side and a quarter out.
    /// </summary>
    public static int ApplyPads(HandRig rig, ReadOnlySpan<MotionTransform> start, ReadOnlySpan<Vector3> directions,
        ReadOnlySpan<Vector3> pads, Span<ReachMove> moves) => Aim(rig, start, directions, pads, true, moves);

    private static int Aim(HandRig rig, ReadOnlySpan<MotionTransform> start, ReadOnlySpan<Vector3> directions,
        ReadOnlySpan<Vector3> across, bool pads, Span<ReachMove> moves)
    {
        Span<ReachMove> placed = stackalloc ReachMove[15];
        int count = 0;
        foreach (var chain in rig.Chains)
        {
            var carried = Quaternion.Identity;
            var bones = chain.Bones;
            if (chain.Frames.IsDefault || chain.Frames.Length != bones.Length) return 0;
            for (int i = 0; i < bones.Length; i++)
            {
                int bone = bones[i];
                if ((uint)bone >= directions.Length || (uint)bone >= start.Length || !ReachMath.Valid(start[bone])) return 0;
                var want = directions[bone];
                if (want == default) continue;
                if (count == placed.Length || !float.IsFinite(want.LengthSquared()) || !across.IsEmpty && bone >= across.Length) return 0;
                var side = across.IsEmpty ? default : across[bone];
                if (!float.IsFinite(side.LengthSquared())) return 0;

                var turn = Quaternion.Normalize(carried * start[bone].Rotation);
                var frame = chain.Frames[i];
                var way = Vector3.Transform(frame.Along, turn);
                if (i + 1 < bones.Length)
                {
                    int next = bones[i + 1];
                    if ((uint)next >= start.Length) return 0;
                    way = Vector3.Transform(start[next].Position - start[bone].Position, carried);
                }
                if (!(way.LengthSquared() >= 1e-12f)) return 0;
                var delta = side == default ? TwoBone.Between(way, want)
                    : Quaternion.Normalize(Basis(side, want) * Quaternion.Inverse(Basis(Vector3.Transform(pads ? frame.Pad : frame.Across, turn), way)));
                if (!ReachMath.Valid(delta)) return 0;
                placed[count++] = new(bone, default, delta);
                carried = Quaternion.Normalize(delta * carried);
            }
        }
        if (moves.Length < count) return 0;
        placed[..count].CopyTo(moves);
        return count;

        static Quaternion Basis(Vector3 across, Vector3 way)
        {
            var n = Vector3.Normalize(way);
            var side = across - n * Vector3.Dot(across, n);
            if (side.LengthSquared() <= 1e-10f)
            {
                side = Vector3.Cross(n, Vector3.UnitX);
                if (side.LengthSquared() <= 1e-10f) side = Vector3.UnitY;
            }
            return ArmRig.Basis(Vector3.Normalize(side), n);
        }
    }

    /// <summary>
    /// Sets joints to turns from rest, relative to the wrist and in the body's rest axes, the form a saved shape
    /// has. Rest and start are model poses, turns this hand's own, all indexed by bone. A default turn leaves a
    /// joint alone. Moves and failure as for <see cref="Apply"/>.
    /// </summary>
    public static int ApplyTurns(HandRig rig, ReadOnlySpan<MotionTransform> rest, ReadOnlySpan<MotionTransform> start,
        ReadOnlySpan<Quaternion> turns, Span<ReachMove> moves)
    {
        if ((uint)rig.Wrist >= start.Length || (uint)rig.Wrist >= rest.Length || !ReachMath.Valid(start[rig.Wrist]) || !ReachMath.Valid(rest[rig.Wrist]))
            return 0;
        var hand = Quaternion.Normalize(start[rig.Wrist].Rotation) * Quaternion.Inverse(Quaternion.Normalize(rest[rig.Wrist].Rotation));
        return Set(rig, start, turns, rest, hand, moves);
    }

    /// <summary>
    /// Sets joints to absolute local rotations by bone, as <see cref="Fit"/> and <see cref="Targets"/> give them, on a
    /// model pose. A default rotation leaves a joint alone. Moves and failure as for <see cref="Apply"/>.
    /// </summary>
    public static int ApplyLocal(HandRig rig, ReadOnlySpan<MotionTransform> start, ReadOnlySpan<Quaternion> local, Span<ReachMove> moves) =>
        Set(rig, start, local, default, default, moves);

    // With a rest pose the turns count from it and the hand, without one from the joint before.
    private static int Set(HandRig rig, ReadOnlySpan<MotionTransform> start, ReadOnlySpan<Quaternion> turns,
        ReadOnlySpan<MotionTransform> rest, Quaternion hand, Span<ReachMove> moves)
    {
        Span<ReachMove> placed = stackalloc ReachMove[15];
        int count = 0;
        foreach (var chain in rig.Chains)
        {
            var carried = Quaternion.Identity;
            var above = Quaternion.Identity;
            if (rest.IsEmpty && chain.Parent >= 0)
            {
                if (chain.Parent >= start.Length || !ReachMath.Valid(start[chain.Parent])) return 0;
                above = Quaternion.Normalize(start[chain.Parent].Rotation);
            }
            foreach (int bone in chain.Bones)
            {
                if ((uint)bone >= turns.Length || (uint)bone >= start.Length || !ReachMath.Valid(start[bone])) return 0;
                var now = Quaternion.Normalize(carried * start[bone].Rotation);
                var turn = turns[bone];
                if (turn != default)
                {
                    if (count == placed.Length || !rest.IsEmpty && (bone >= rest.Length || !ReachMath.Valid(rest[bone]))) return 0;
                    var want = Quaternion.Normalize(rest.IsEmpty ? above * turn : hand * turn * rest[bone].Rotation);
                    var delta = Quaternion.Normalize(want * Quaternion.Inverse(now));
                    if (!ReachMath.Valid(delta)) return 0;
                    placed[count++] = new(bone, default, delta);
                    carried = Quaternion.Normalize(delta * carried);
                    now = want;
                }
                above = now;
            }
        }
        if (moves.Length < count) return 0;
        placed[..count].CopyTo(moves);
        return count;
    }

    /// <summary>
    /// Opens a shape for <see cref="Apply"/> in place. Every joint of the four fingers keeps the share of its bend
    /// from the joint before it, the knuckles' from the fingers' own way, so the whole finger straightens.
    /// The thumb is left alone. Directions are model axes by bone, a share of 1 changes nothing.
    /// </summary>
    public static void Loosen(HandRig rig, Span<Vector3> directions, Vector3 fingers, float share)
    {
        foreach (var chain in rig.Chains)
        {
            if (chain.Finger == HandFinger.Thumb) continue;
            var before = fingers;
            var turned = Quaternion.Identity;
            foreach (int bone in chain.Bones)
            {
                if ((uint)bone >= directions.Length || directions[bone] == default) continue;
                var carried = Vector3.Transform(directions[bone], turned);
                var opened = Vector3.Transform(before, Quaternion.Slerp(Quaternion.Identity, TwoBone.Between(before, carried), share));
                turned = Quaternion.Normalize(TwoBone.Between(carried, opened) * turned);
                before = directions[bone] = opened;
            }
        }
    }

    /// <summary>
    /// Aims one finger's joints at model points in turn, each from where the joints before have taken it: the
    /// next joint toward the first point, and past the last joint the tip toward the last. Keeps the rolls. Give
    /// one point per joint. Zero without a finger of that many joints, else as <see cref="Apply"/>.
    /// </summary>
    public static int AimAt(HandRig rig, ReadOnlySpan<MotionTransform> start, HandFinger finger, ReadOnlySpan<Vector3> points, Span<ReachMove> moves)
    {
        foreach (var chain in rig.Chains)
        {
            if (chain.Finger != finger) continue;
            var bones = chain.Bones;
            if (bones.Length != points.Length || bones.Length > moves.Length || chain.Frames.IsDefault || chain.Frames.Length != bones.Length) return 0;
            Span<ReachMove> placed = stackalloc ReachMove[bones.Length];
            var carried = Quaternion.Identity;
            for (int i = 0; i < bones.Length; i++)
                if ((uint)bones[i] >= start.Length || !ReachMath.Valid(start[bones[i]])) return 0;
            var at = start[bones[0]].Position;
            for (int i = 0; i < bones.Length; i++)
            {
                var bone = start[bones[i]];
                bool last = i + 1 == bones.Length;
                var link = last ? Vector3.Transform(chain.Frames[i].Along, Quaternion.Normalize(bone.Rotation)) : start[bones[i + 1]].Position - bone.Position;
                var delta = TwoBone.Between(Vector3.Transform(link, carried), points[i] - at);
                if (!ReachMath.Valid(delta)) return 0;
                placed[i] = new(bones[i], default, delta);
                carried = Quaternion.Normalize(delta * carried);
                if (!last) at += Vector3.Transform(link, carried);
            }
            placed.CopyTo(moves);
            return bones.Length;
        }
        return 0;
    }
}
