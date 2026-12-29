using System.Numerics;

namespace Ape;

/// <summary>
/// One mesh of a model file. Vertex v has Slots bones from v * Slots on, indices into the model's bones or -1,
/// with weights out of 255. Slots is 0 for a mesh no bone moves. Triangles are the drawn ones only.
/// </summary>
sealed record DrawnMesh(DecodedMesh Source, MeshView View, ArraySegment<int> Bones, int Names) {
    /// <summary>One of Bones, also where they aren't laid out: an outfit's model with 190,000 vertices would need 6 MB for them, only until it is bound.</summary>
    public int Bone(int entry) {
        var palette = Source.Palette.Span;
        int name = Source.Indices.Span[entry];
        return Source.WeightData[entry] != 0 && name < palette.Length && palette[name] < Names ? palette[name] : -1;
    }

    public string Material => Source.Material;
    public ArraySegment<Vector3> Positions => Source.Places;
    public ArraySegment<Vector3> Normals => Source.Facing;
    public int Slots => Source.Slots;
    public ArraySegment<byte> Weights => Source.WeightData;

    // The file projection uses the file's vertex numbers. Binding works in view order throughout.
    public ArraySegment<int> Triangles {
        get {
            var triangles = View.Triangles.ToArray();
            for (int i = 0; i < triangles.Length; i++) triangles[i] = View.OriginalVertices.Span[triangles[i]];
            return triangles;
        }
    }
}

/// <summary>The selected parts of a file and the palette entries for its vertices.</summary>
sealed class DrawnModel {
    readonly DecodedModel source;
    public string[] Bones => source.Bones;
    public DrawnMesh[] Meshes { get; }
    public string? Problem { get; }

    public static DrawnModel Read(byte[] file, uint attributes, uint shapes) =>
        new(DecodedModel.Read(file), new(attributes, shapes), null);

    internal DrawnModel(DecodedModel model, ModelMask mask, Scratch? scratch, bool outfit = false) {
        if (!outfit && model.Version == DecodedModel.V5) throw new NotSupportedException("The model has the format from before Dawntrail.");
        source = model;
        var drawn = new List<DrawnMesh>();
        foreach (var mesh in model.Meshes.Span) {
            var view = new MeshView(mesh, mask, scratch);
            if (!mesh.DeclaredEmpty) Problem ??= view.Problem;
            if (!outfit && (mesh.DeclaredEmpty || view.Triangles.IsEmpty)) continue;

            int slots = outfit ? 0 : mesh.Indices.Length;
            var bones = scratch?.Piece<int>(slots) ?? new int[slots];
            var made = new DrawnMesh(mesh, view, bones, Bones.Length);
            for (int i = 0; i < slots; i++) bones[i] = made.Bone(i);
            drawn.Add(made);
        }
        if (drawn.Count == 0 && Problem != null) throw new InvalidDataException(Problem);
        Meshes = [.. drawn];
    }
}
