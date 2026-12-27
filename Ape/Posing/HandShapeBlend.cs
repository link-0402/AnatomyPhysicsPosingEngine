using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

public static partial class HandShapes
{
    // Two thumb links, then three for each finger. The first of each counts from the palm.
    private const int ShapeLinks = 14, LinkColumns = 6;
    private static bool Root(int link) => link == 0 || link >= 2 && (link - 2) % 3 == 0;

    /// <summary>
    /// A shape's links as turns, each against the link before it and the first ones against the palm. A shape has fourteen rows of six
    /// numbers in palm axes: the link's direction, then the direction across it. Two links for the thumb come first, then three for
    /// each finger from the index. Needs 84 numbers and 14 turns.
    /// </summary>
    public static void JointTurns(ReadOnlySpan<float> shape, Span<Quaternion> links)
    {
        var before = Quaternion.Identity;
        for (int i = 0; i < ShapeLinks; i++)
        {
            var row = shape.Slice(i * LinkColumns, LinkColumns);
            var x = Unit(new(row[0], row[1], row[2]), Vector3.UnitX);
            var z = new Vector3(row[3], row[4], row[5]);
            z = Vector3.Normalize(Unit(z - x * Vector3.Dot(z, x), MathF.Abs(x.Z) < .9f ? Vector3.UnitZ - x * x.Z : Vector3.UnitY));
            var turn = ArmRig.Axes(x, Vector3.Cross(z, x), z);
            links[i] = Root(i) ? turn : Quaternion.Normalize(Quaternion.Inverse(before) * turn);
            before = turn;
        }
    }

    /// <summary>The shape again from the turns of its links.</summary>
    public static void FromJointTurns(ReadOnlySpan<Quaternion> links, Span<float> shape)
    {
        var turn = Quaternion.Identity;
        for (int i = 0; i < ShapeLinks; i++)
        {
            turn = Root(i) ? links[i] : Quaternion.Normalize(turn * links[i]);
            var row = shape.Slice(i * LinkColumns, LinkColumns);
            Vector3.Transform(Vector3.UnitX, turn).CopyTo(row);
            Vector3.Transform(Vector3.UnitZ, turn).CopyTo(row[3..]);
        }
    }

    /// <summary>
    /// A shape on its way to another, joint by joint, so a finger that's open in one and closed in the other curls instead of passing
    /// through its own root. The thumb has its own share. The result may be either input.
    /// </summary>
    public static void Between(ReadOnlySpan<float> from, ReadOnlySpan<float> to, float share, float thumb, Span<float> result)
    {
        Span<Quaternion> a = stackalloc Quaternion[ShapeLinks], b = stackalloc Quaternion[ShapeLinks];
        JointTurns(from, a);
        JointTurns(to, b);
        for (int i = 0; i < ShapeLinks; i++) a[i] = Quaternion.Slerp(a[i], b[i], i < 2 ? thumb : share);
        FromJointTurns(a, result);
    }
}

/// <summary>A hand's shape told anew every frame, each joint eased over a jump by its own <see cref="TurnEase"/>. One per hand.</summary>
public sealed class HandShapeEase
{
    private readonly TurnEase[] joints = new TurnEase[14];
    private readonly float[] shown = new float[84];

    public HandShapeEase()
    {
        for (int i = 0; i < joints.Length; i++) joints[i] = new();
    }

    /// <summary>Take the next shape as it is.</summary>
    public void Reset()
    {
        foreach (var joint in joints) joint.Reset();
    }

    /// <summary>The shape to show, in the layout <see cref="HandShapes.JointTurns"/> reads. Null when it's the one told. The array is refilled
    /// by the next step.</summary>
    public float[]? Step(ReadOnlySpan<float> shape, float seconds, in JumpRule rule)
    {
        Span<Quaternion> links = stackalloc Quaternion[14];
        HandShapes.JointTurns(shape, links);
        var easing = false;
        for (int i = 0; i < links.Length; i++)
        {
            links[i] = joints[i].Step(links[i], seconds, rule);
            easing |= joints[i].Easing;
        }
        if (!easing) return null;
        HandShapes.FromJointTurns(links, shown);
        return shown;
    }
}
