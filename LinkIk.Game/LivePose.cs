using System.Numerics;

namespace LinkIk.Game;

/// <summary>What a partial skeleton is known by from one frame to the next. The address is compared, never followed.</summary>
readonly record struct PartialIdentity(nint Skeleton, int Bones, uint Resource);

/// <summary>A character's bones at one moment. CharacterCapture.Pose fills it, the arrays are used again each frame.</summary>
public sealed class LivePose {
    /// <summary>
    /// Model space, in the order of the body's Bones. Where only some were asked for, the others hold anything.
    /// </summary>
    public Matrix4x4[] Bones { get; private set; } = [];
    /// <summary>Model space to world: scale, turn, place.</summary>
    public Matrix4x4 World { get; internal set; } = Matrix4x4.Identity;

    /// <summary>The draw object of the last call, 0 when it wasn't drawn. Compared, never followed.</summary>
    internal nint Drawn { get; set; }
    /// <summary>The bones of the body it was last asked for, the body's own array.</summary>
    internal Bone[]? Body { get; private set; }
    internal List<PartialIdentity> Partials { get; } = [];
    /// <summary>Where the game has each of the body's bones, null when these skeletons aren't the body's.</summary>
    internal (int Partial, int Bone)[]? Map { get; private set; }

    /// <summary>The body was tried on the skeletons the character has now, and they aren't its own.</summary>
    internal bool Misfit(Bone[] body) => Body == body && Map == null;

    internal void Fit(Bone[] body, (int Partial, int Bone)[]? map) {
        (Body, Map) = (body, map);
        if (map != null && Bones.Length != map.Length) Bones = new Matrix4x4[map.Length];
    }
}
