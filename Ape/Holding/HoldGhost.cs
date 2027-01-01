using System.Numerics;

namespace Ape.Holding;

/// <summary>The hands as they would lie on the neck, before anybody is taken.</summary>
public sealed class HoldGhost(Skeleton holder, Skeleton held, ushort heldRace)
{
    private readonly ThroatHold pair = new(holder, held, heldRace);

    public bool Whole => pair.Whole;

    /// <summary>Poses the two rigs, which are nobody's then.</summary>
    /// <returns>From the holder's own space to the world, so that their hands lie on the neck where it is now.</returns>
    public Matrix4x4 Hands(Rig a, Rig b, bool two, bool left, double time, bool behind = false, float up = 0)
    {
        var bone = held[pair.Bone];
        var neck = b.Now[bone];
        pair.Pose(a, b, new Moment(1, 0.4f, 1, 0, two, left, time, behind, up));
        var there = b.Now[bone];
        // The hold brings the two together. Here they still stand apart, so it is told from the neck.
        Vector3 At(Vector3 at) => b.World(neck.Put(new Bone(b.Local(a.World(at)), Quaternion.Identity, Vector3.One).From(there)).At);
        var zero = At(Vector3.Zero);
        var (x, y, z) = (At(Vector3.UnitX) - zero, At(Vector3.UnitY) - zero, At(Vector3.UnitZ) - zero);
        return new(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, zero.X, zero.Y, zero.Z, 1);
    }
}
