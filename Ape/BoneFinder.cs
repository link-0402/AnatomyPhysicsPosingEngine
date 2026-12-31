using System.Numerics;
using System.Text;

namespace Ape;

/// <summary>
/// Finds a body's bones in the skeletons it is posed with now. BodyReader takes a bone several skeletons have from the first,
/// so its pose comes from there too, and the skeletons are the body's if going through them gives the same list. It takes the
/// names as the game has them, so that nothing is made but the map: the first pose of somebody is on the game's thread.
/// </summary>
sealed class BoneFinder {
    /// <summary>Allowed difference in the rest origin (metres) and each of the three scaled axes.</summary>
    const float SameRest = 1e-4f;

    Bone[] bones = [];
    (int Partial, int Bone)[] map = [];
    Matrix4x4[] places = [];
    int found;

    public void Start(Bone[] body) => (bones, map, found) = (body, new (int, int)[body.Length], 0);

    /// <summary>The skeletons one after the other, bone by bone. False: they aren't the body's.</summary>
    public bool Add(int partial, int bone, ReadOnlySpan<byte> name, int parent, in BoneTransform rest) {
        if (parent >= bone) return false;
        if (places.Length <= bone) Array.Resize(ref places, Math.Max(bone + 1, places.Length * 2));
        places[bone] = parent >= 0 ? rest.Matrix * places[parent] : rest.Matrix;
        if (found < bones.Length && Same(name, bones[found].Name)) {
            if (!Fits(bones[found].Reference, places[bone])) return false;
            map[found++] = (partial, bone);
            return true;
        }
        // One of an earlier skeleton's, repeated.
        for (int i = 0; i < found; i++)
            if (Same(name, bones[i].Name)) return true;
        return false;
    }

    /// <summary>Where each of the body's bones is, null if some weren't there.</summary>
    public (int Partial, int Bone)[]? Finish() => found == bones.Length ? map : null;

    static bool Fits(in Matrix4x4 a, in Matrix4x4 b) =>
        Vector3.DistanceSquared(a.Translation, b.Translation) <= SameRest * SameRest &&
        Vector3.DistanceSquared(new(a.M11, a.M12, a.M13), new(b.M11, b.M12, b.M13)) <= SameRest * SameRest &&
        Vector3.DistanceSquared(new(a.M21, a.M22, a.M23), new(b.M21, b.M22, b.M23)) <= SameRest * SameRest &&
        Vector3.DistanceSquared(new(a.M31, a.M32, a.M33), new(b.M31, b.M32, b.M33)) <= SameRest * SameRest;

    static bool Same(ReadOnlySpan<byte> name, string text) {
        if (Ascii.IsValid(name)) return Ascii.Equals(name, text);
        return Encoding.UTF8.GetString(name) == text;
    }
}
