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
        ReadOnlySpan<Vector3> across, Span<ReachMove> moves)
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
                    : Quaternion.Normalize(Basis(side, want) * Quaternion.Inverse(Basis(Vector3.Transform(frame.Across, turn), way)));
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
}
