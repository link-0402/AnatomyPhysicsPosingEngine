using System.Numerics;

namespace Ape;

/// <summary>
/// One mesh of a model file. Vertex v has Slots bones from v * Slots on, indices into the model's bones or -1,
/// with weights out of 255. Slots is 0 for a mesh no bone moves. Triangles are the drawn ones only.
/// </summary>
sealed record DrawnMesh(string Material, ArraySegment<Vector3> Positions, ArraySegment<Vector3> Normals, int Slots, ArraySegment<int> Bones, ArraySegment<byte> Weights, ArraySegment<int> Triangles) {
    public long Bytes => 24L * Positions.Count + 5L * Bones.Count + 4L * Triangles.Count;
}

/// <summary>The V6 meshes used to read a body. They keep all vertices and only whole, drawn triangles.</summary>
sealed class DrawnModel : IKept {
    public string[] Bones { get; }
    public DrawnMesh[] Meshes { get; }
    public string? Problem { get; }
    public long Bytes => Meshes.Sum(m => m.Bytes) + 64L * Bones.Length;

    public static DrawnModel Read(byte[] file, uint attributes, uint shapes, int size = -1, Scratch? scratch = null) {
        var model = DecodedModel.Read(file.AsSpan(0, size < 0 ? file.Length : size), scratch);
        return new(model, new(attributes, shapes), scratch);
    }

    internal DrawnModel(DecodedModel model, ModelMask mask, Scratch? scratch) {
        if (model.Version == DecodedModel.V5) throw new NotSupportedException("The model has the format from before Dawntrail.");
        Bones = model.Bones;
        var drawn = new List<DrawnMesh>();
        foreach (var mesh in model.Meshes.Span) {
            var triangles = ArraySegment<int>.Empty;
            int count = 0;
            foreach (var (_, run) in mesh.Shown(mask, scratch)) {
                Problem ??= mesh.Problem;
                if (run.Count < 3) continue;
                if (triangles.Count == 0) triangles = Take(mesh.PartCorners);
                for (int i = 0; i + 2 < run.Count; i += 3) {
                    if (run[i] >= mesh.Places.Count || run[i + 1] >= mesh.Places.Count || run[i + 2] >= mesh.Places.Count) {
                        Problem ??= "A triangle names a vertex the mesh lacks.";
                        continue;
                    }
                    triangles[count++] = run[i];
                    triangles[count++] = run[i + 1];
                    triangles[count++] = run[i + 2];
                }
            }
            if (count == 0) continue;

            var palette = mesh.Palette.Span;
            var indices = mesh.Indices.Span;
            var bones = Take(indices.Length);
            for (int i = 0; i < indices.Length; i++) {
                int entry = indices[i];
                bones[i] = mesh.WeightData[i] != 0 && entry < palette.Length && palette[entry] < Bones.Length ? palette[entry] : -1;
            }
            drawn.Add(new(mesh.Material, mesh.Places, mesh.Facing, mesh.Slots, bones, mesh.WeightData, triangles[..count]));
        }
        if (drawn.Count == 0 && Problem != null) throw new InvalidDataException(Problem);
        Meshes = [.. drawn];

        ArraySegment<int> Take(int length) => scratch != null ? scratch.Piece<int>(length) : new int[length];
    }
}
