using System.Numerics;

namespace Ape;

/// <summary>Bone indexes Outfit.Bones. Slot is the original weight's place on the file vertex.</summary>
public readonly record struct BoundInfluence(ushort Bone, byte Slot, float Weight);

/// <summary>Model space after race reshaping. Count is zero on a rigid mesh or where no bone was found.</summary>
public readonly record struct BoundVertex(Vector3 Rest, Vector3 Normal, int FirstInfluence, byte Count);

/// <summary>One mesh in the order of its drawn view, with the surviving weights of each vertex adding up to one.</summary>
public sealed class BoundMesh {
    public DecodedMesh Source { get; }
    public MeshView Drawn { get; }
    public ReadOnlyMemory<BoundVertex> Vertices { get; }
    public ReadOnlyMemory<BoundInfluence> Influences { get; }

    internal BoundMesh(DrawnMesh mesh, int[] bones, Matrix4x4[]? reshape, Scratch? scratch) {
        (Source, Drawn) = (mesh.Source, mesh.View);
        var original = Drawn.OriginalVertices.Span;
        int slots = mesh.Slots, count = 0;
        foreach (int v in original)
            for (int k = v * slots; k < (v + 1) * slots; k++)
                if (mesh.Bone(k) is >= 0 and var name && bones[name] >= 0) count++;

        var vertices = scratch?.Piece<BoundVertex>(original.Length) ?? new BoundVertex[original.Length];
        var influences = scratch?.Piece<BoundInfluence>(count) ?? new BoundInfluence[count];
        int next = 0;
        Span<int> names = stackalloc int[slots];
        for (int i = 0; i < original.Length; i++) {
            int v = original[i], first = next;
            for (int k = 0; k < slots; k++) names[k] = mesh.Bone(v * slots + k);
            var weights = mesh.Weights.AsSpan(v * slots, slots);
            int total = 0;
            for (int k = 0; k < slots; k++)
                if (names[k] >= 0 && bones[names[k]] >= 0) total += weights[k];

            Matrix4x4 shape = default;
            for (int k = 0; k < slots; k++) {
                int name = names[k];
                if (name < 0 || bones[name] < 0) continue;
                float weight = (float)weights[k] / total;
                influences[next++] = new((ushort)bones[name], (byte)k, weight);
                if (reshape != null) shape += reshape[name] * weight;
            }
            var rest = mesh.Positions[v];
            var normal = mesh.Normals[v];
            if (reshape != null) {
                if (next == first) shape = Matrix4x4.Identity;
                rest = Vector3.Transform(rest, shape);
                normal = Vector3.TransformNormal(normal, shape);
                normal = normal.LengthSquared() > 1e-12f ? Vector3.Normalize(normal) : default;
            }
            vertices[i] = new(rest, normal, first, (byte)(next - first));
        }
        Vertices = vertices.AsMemory();
        Influences = influences.AsMemory();
    }
}
