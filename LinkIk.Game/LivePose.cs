using System.Numerics;

namespace LinkIk.Game;

/// <summary>What a partial skeleton is known by from one frame to the next. The address is compared, never followed.</summary>
readonly record struct PartialIdentity(nint Skeleton, int Bones, uint Resource);

/// <summary>A character's bones at one moment. CharacterCapture.Pose fills it, the arrays are used again each frame.</summary>
public sealed class LivePose {
    /// <summary>Metres a bone may rest from the body's: more, and it's another race's skeleton with the same names.</summary>
    const float SameRest = 1e-4f;

    /// <summary>Model space, in the order of the body's Bones.</summary>
    public Matrix4x4[] Bones { get; private set; } = [];
    /// <summary>Model space to world: scale, turn, place.</summary>
    public Matrix4x4 World { get; internal set; } = Matrix4x4.Identity;

    /// <summary>The draw object of the last call, 0 when it wasn't drawn. Compared, never followed.</summary>
    internal nint Drawn { get; set; }
    internal CharacterBody? Body { get; private set; }
    internal List<PartialIdentity> Partials { get; } = [];
    /// <summary>Where the game has each of the body's bones, null when these skeletons aren't the body's.</summary>
    internal (int Partial, int Bone)[]? Map { get; private set; }

    /// <summary>The body was tried on the skeletons the character has now, and they aren't its own.</summary>
    internal bool Misfit(CharacterBody body) => Body == body && Map == null;

    /// <summary>
    /// Finds the body's bones in the skeletons it is posed with now. BodyReader takes a bone several skeletons have from
    /// the first, so its pose comes from there too, and the skeletons are the body's if that gives the same list.
    /// </summary>
    internal void Fit(CharacterBody body, SkeletonInput?[] skeletons) {
        (Body, Map) = (body, null);
        var map = new (int, int)[body.Bones.Length];
        var seen = new HashSet<string>(StringComparer.Ordinal);
        for (int p = 0; p < skeletons.Length; p++) {
            if (skeletons[p] is not { } skeleton) continue;
            var at = new Matrix4x4[skeleton.Bones.Length];
            for (int b = 0; b < at.Length; b++) {
                int parent = skeleton.Parents[b];
                if (parent >= b) return;
                at[b] = parent >= 0 ? skeleton.Reference[b].Matrix * at[parent] : skeleton.Reference[b].Matrix;
                if (!seen.Add(skeleton.Bones[b])) continue;
                int bone = seen.Count - 1;
                if (bone >= map.Length || body.Bones[bone].Name != skeleton.Bones[b] ||
                    Vector3.Distance(body.Bones[bone].Reference.Translation, at[b].Translation) > SameRest) return;
                map[bone] = (p, b);
            }
        }
        if (seen.Count != map.Length) return;
        Map = map;
        if (Bones.Length != map.Length) Bones = new Matrix4x4[map.Length];
    }
}
