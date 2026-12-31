using System.Numerics;

namespace Ape;

/// <summary>Bit n enables attribute or shape n in the file.</summary>
public readonly record struct ModelMask(uint Attributes, uint Shapes);

/// <summary>A submesh's run in the mesh's index buffer and the attributes it needs.</summary>
public readonly record struct ModelPart(int FirstCorner, int Count, uint Attributes);

/// <summary>One mesh, including its hidden parts and the extra vertices its shapes use.</summary>
public sealed class DecodedMesh {
    readonly ArraySegment<ushort> corners;
    readonly List<ShapeSwap>? swaps;
    readonly bool whole;

    public string Material { get; internal set; } = "";
    /// <summary>Indices into the model's AllBones. A broken entry can be outside that list.</summary>
    public ReadOnlyMemory<ushort> Palette { get; }
    public ReadOnlyMemory<ModelPart> Parts { get; }
    public ReadOnlyMemory<Vector3> Positions => Places.AsMemory();
    public ReadOnlyMemory<Vector3> Normals { get; internal set; }
    /// <summary>Indices into Palette and weights out of 255, Slots per vertex. A rigid mesh has no slots.</summary>
    public ReadOnlyMemory<byte> Indices { get; internal set; }
    public ReadOnlyMemory<byte> Weights => WeightData.AsMemory();
    public int Slots { get; internal set; }

    internal ArraySegment<Vector3> Places { get; set; } = ArraySegment<Vector3>.Empty;
    internal ArraySegment<Vector3> Facing { get; set; } = ArraySegment<Vector3>.Empty;
    internal ArraySegment<byte> WeightData { get; set; } = ArraySegment<byte>.Empty;
    internal string? Problem { get; set; }
    internal bool DeclaredEmpty { get; init; }
    internal int PartCorners { get; }
    internal long Bytes => 512 + 2L * Material.Length + 12L * (Positions.Length + Normals.Length)
        + (Normals.Equals(Facing.AsMemory()) ? 0 : 12L * Facing.Count) + Indices.Length + Weights.Length
        + 2L * (corners.Count + Palette.Length) + 12L * Parts.Length + 8L * (swaps?.Capacity ?? 0);

    internal DecodedMesh(ArraySegment<ushort> corners, ModelPart[]? parts, ushort[] palette, List<ShapeSwap>? swaps) {
        this.corners = corners;
        this.swaps = swaps;
        // A mesh made without parts is drawn whole. One whose parts are missing can't say what to show.
        whole = parts == null;
        Parts = parts;
        Palette = palette;
        PartCorners = parts?.Sum(p => p.Count) ?? corners.Count;
    }

    /// <summary>Without a mask, all vertices and the original index buffer, even where nothing is drawn.</summary>
    public MeshView View(ModelMask? mask = null) => new(this, mask);

    // Keep original vertex numbers until the caller chooses its order. A shape replaces one corner, not every
    // use of the vertex there. Later enabled shapes win.
    internal IEnumerable<(int Part, ArraySegment<ushort> Corners)> Shown(ModelMask? mask, Scratch? scratch) {
        var selected = corners;
        if (mask is { Shapes: not 0 } on && swaps != null) {
            foreach (var swap in swaps) {
                if ((swap.Mask & on.Shapes) == 0 || swap.Corner >= corners.Count || swap.Vertex >= Places.Count) continue;
                if (selected == corners) {
                    selected = scratch?.Piece<ushort>(corners.Count) ?? new ushort[corners.Count];
                    corners.CopyTo(selected);
                }
                selected[swap.Corner] = swap.Vertex;
            }
        }
        if (mask == null || whole) {
            yield return (-1, selected);
            yield break;
        }
        for (int i = 0; i < Parts.Length; i++) {
            var part = Parts.Span[i];
            if ((part.Attributes & ~mask.Value.Attributes) == 0)
                yield return (i, selected.Slice(part.FirstCorner, part.Count));
        }
    }

    internal int CornerCount => corners.Count;
}

/// <summary>Vertices in file order. Corners index this view, with -1 for a vertex the file lacks.</summary>
public sealed class MeshView {
    public bool Hidden { get; }
    public ReadOnlyMemory<int> OriginalVertices { get; }
    public ReadOnlyMemory<int> Corners { get; }
    /// <summary>Per vertex, the first shown part using it, or -1 without a part.</summary>
    public ReadOnlyMemory<int> FirstPart { get; }

    // A cut part can end in one or two corners. They count for points but can't start a triangle in the next part.
    internal ReadOnlyMemory<int> Triangles { get; }
    internal string? Problem { get; }

    internal MeshView(DecodedMesh mesh, ModelMask? mask, Scratch? scratch = null) {
        int count = mesh.Positions.Length;
        var corners = Take(mask == null ? mesh.CornerCount : mesh.PartCorners);
        var first = Take(count);
        first.AsSpan().Fill(-1);
        using var lent = scratch == null ? new Rented<int>(count) : default;
        var map = scratch == null ? lent.Span : Take(count);
        int used = 0, end = 0;
        List<int>? skipped = null;
        foreach (var (part, run) in mesh.Shown(mask, scratch)) {
            Problem ??= mesh.Problem;
            int start = end;
            foreach (int vertex in run.AsSpan()) {
                corners[end++] = vertex < count ? vertex : -1;
                if (vertex >= count || map[vertex] != 0) continue;
                map[vertex] = 1;
                first[vertex] = part;
                used++;
            }
            for (int i = start; i < end; i += 3) {
                int n = Math.Min(3, end - i);
                if (n == 3 && (corners[i] | corners[i + 1] | corners[i + 2]) >= 0) continue;
                if (n == 3) Problem ??= "A triangle names a vertex the mesh lacks.";
                for (int j = 0; j < n; j++) (skipped ??= []).Add(i + j);
            }
        }
        Hidden = mask != null && end == 0;
        // A cut file can still give the caller positions even without its index buffer.
        if (Hidden && (mesh.CornerCount != 0 || mesh.DeclaredEmpty)) return;
        bool all = mask == null || mesh.CornerCount == 0;
        var originals = Take(all ? count : used);
        int next = 0;
        for (int v = 0; v < count; v++) {
            if (!all && map[v] == 0) continue;
            originals[next] = v;
            first[next] = first[v];
            map[v] = next++;
        }
        for (int i = 0; i < end; i++)
            if (corners[i] >= 0) corners[i] = map[corners[i]];
        OriginalVertices = originals.AsMemory();
        Corners = corners.AsMemory(0, end);
        FirstPart = first.AsMemory(0, next);
        Triangles = Corners;
        if (skipped != null) {
            var good = Take(end - skipped.Count);
            for (int i = 0, skip = 0; i < end; i++)
                if (skip < skipped.Count && skipped[skip] == i) skip++;
                else good[i - skip] = corners[i];
            Triangles = good.AsMemory();
        }

        ArraySegment<int> Take(int length) => scratch?.Piece<int>(length) ?? new int[length];
    }
}
