using System.Numerics;

namespace LinkIk;

/// <summary>A bone's place relative to its parent, as the game's skeletons store it.</summary>
public readonly record struct BoneTransform(Vector3 At, Quaternion Turn, Vector3 Scale) {
    public Matrix4x4 Matrix => Matrix4x4.CreateScale(Scale) * Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(Turn)) *
        Matrix4x4.CreateTranslation(At);
}

/// <summary>
/// One of a character's partial skeletons (body, face, hair...) in its reference pose. A parent comes before its
/// bones and is an index into the same skeleton, or -1.
/// </summary>
public sealed record SkeletonInput(string[] Bones, int[] Parents, BoneTransform[] Reference);

/// <summary>
/// One model a character has loaded. File is what the game loaded: a mod's file on disk or a path in the game's
/// own files. GamePath is what it was asked for as, which says the race it's made for: null reads that from File.
/// Bit n of a mask is the model's attribute or shape n. Hidden is gear another piece hides.
/// </summary>
public sealed record ModelInput(string File, string? GamePath, uint Attributes = uint.MaxValue, uint Shapes = 0, bool Hidden = false);

/// <summary>
/// A character as copied from the game: plain data, so the reading can run on any thread. Race is the skeleton's
/// (801 for a Miqo'te woman). The body's skeleton comes first. RaceFile is the human.pbd the character's collection
/// serves, null for the game's own.
/// </summary>
public sealed record CharacterInput(ushort Race, SkeletonInput[] Skeletons, ModelInput[] Models, string? RaceFile = null);
