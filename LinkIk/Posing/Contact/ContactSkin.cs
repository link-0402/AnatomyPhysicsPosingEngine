using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// One body's mesh for contact, at rest, with what its vertices follow: from a character's body (<see cref="From"/>), or filled by the caller
/// for whatever else is in reach (a monster). Race, size and the hidden parts are already in it. Never changed once made, so it serves any
/// number of builds on any thread; the arrays are the caller's, not copies.
/// </summary>
public sealed class ContactSkin
{
    /// <summary>The bones' names, which <see cref="SkinBones"/> and <see cref="Main"/> index.</summary>
    public string[] Bones { get; }

    /// <summary>Each vertex at rest, model space.</summary>
    public Vector3[] Positions { get; }

    /// <summary>Each vertex's normal at rest, zero where it has none.</summary>
    public Vector3[] Normals { get; }

    /// <summary>How many entries of <see cref="SkinBones"/> and <see cref="SkinWeights"/> each vertex has.</summary>
    public int Slots { get; }

    public ushort[] SkinBones { get; }

    /// <summary>Out of 255 together. A vertex without any goes with the body as a whole.</summary>
    public byte[] SkinWeights { get; }

    /// <summary>Three vertices per triangle.</summary>
    public int[] Triangles { get; }

    /// <summary>Whether each triangle is hair, which covers nothing and which a limb may pass through.</summary>
    public bool[] Hair { get; }

    /// <summary>Each vertex's bone with the most weight, -1 for none.</summary>
    public int[] Main { get; }

    /// <summary>From the body at rest into each bone's own frame.</summary>
    internal Matrix4x4[] Back { get; }

    /// <param name="bones">The bones' names.</param>
    /// <param name="rest">Each bone's place at rest, model space (row vectors).</param>
    public ContactSkin(string[] bones, Matrix4x4[] rest, Vector3[] positions, Vector3[] normals, int slots, ushort[] skinBones, byte[] skinWeights,
        int[] triangles, bool[] hair)
    {
        if (rest.Length != bones.Length || normals.Length != positions.Length || skinBones.Length != positions.Length * slots ||
            skinWeights.Length != skinBones.Length || triangles.Length != hair.Length * 3)
            throw new ArgumentException("The skin's arrays don't go together.");
        (Bones, Positions, Normals, Slots, SkinBones, SkinWeights, Triangles, Hair) = (bones, positions, normals, slots, skinBones, skinWeights, triangles, hair);
        // A bone without a way back leaves its vertices where the pose has it.
        Back = Array.ConvertAll(rest, place => Matrix4x4.Invert(place, out var back) ? back : Matrix4x4.Identity);
        Main = new int[positions.Length];
        for (var v = 0; v < Main.Length; v++)
        {
            var (main, most) = (-1, 0);
            for (var k = v * slots; k < (v + 1) * slots; k++)
                if (skinWeights[k] > most)
                    (main, most) = (skinBones[k], skinWeights[k]);
            Main[v] = main;
        }
    }

    /// <summary>
    /// The whole of <paramref name="body"/>, every triangle, not its thinned surface. A hair model counts as hair with everything on it, and so
    /// does what is hair on another model.
    /// </summary>
    public static ContactSkin From(CharacterBody body)
    {
        var hair = new bool[body.Corners.Length / 3];
        foreach (var mesh in body.Meshes)
            if (mesh.Cover == Cover.Hair || BodyLabels.Model(mesh.GamePath ?? mesh.File) is { Kind: 'h' })
                hair.AsSpan(mesh.FirstCorner / 3, mesh.CornerCount / 3).Fill(true);
        return new ContactSkin(Array.ConvertAll(body.Bones, bone => bone.Name), Array.ConvertAll(body.Bones, bone => bone.Reference), body.Rest, body.Normals,
            CharacterBody.Slots, body.SkinBones, body.SkinWeights, body.Corners, hair);
    }

    /// <summary>
    /// A pose for <see cref="ContactBody"/> from bones by name (model space). The first to name a bone gives it, so the body's skeleton comes before
    /// the face's and the hair's. A bone nobody names is left out (all zero), and with it the triangles mostly on it.
    /// </summary>
    public Matrix4x4[] Pose(IEnumerable<(string Name, MotionTransform Model)> bones)
    {
        var named = new Dictionary<string, MotionTransform>(StringComparer.Ordinal);
        foreach (var (name, model) in bones)
            named.TryAdd(name, model);
        return Array.ConvertAll(Bones, name => named.TryGetValue(name, out var model) ? SkinMath.Matrix(model) : default);
    }

    /// <summary><see cref="Pose(IEnumerable{ValueTuple{string, MotionTransform}})"/> from a pose of <paramref name="rig"/>, model space.</summary>
    public Matrix4x4[] Pose(PoseRig rig, MotionTransform[] model) => Pose(rig.Bones.Select((bone, b) => (bone.Name, model[b])));
}
