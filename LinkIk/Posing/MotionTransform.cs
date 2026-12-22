using System.Numerics;

namespace LinkIk.Posing;

/// <summary>A bone's transform as a value, local or model space as the context says, so the solvers' loops never allocate.</summary>
public readonly record struct MotionTransform(Vector3 Position, Quaternion Rotation, Vector3 Scale)
{
    public static readonly MotionTransform Identity = new(Vector3.Zero, Quaternion.Identity, Vector3.One);
}
