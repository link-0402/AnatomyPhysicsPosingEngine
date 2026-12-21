using System.Numerics;

namespace LinkIk;

public sealed partial class RigidSurface {
    // Each entry holds two signed-distance samples on opposite sides of the surface.
    // The signed field is 1-Lipschitz. Subtract travel from the positive sample for
    // a lower bound and add travel to the negative one for an upper bound.
    readonly record struct Pair(Vector3 Outside, float Positive, Vector3 Inside, float Negative);

    /// <summary>Samples of one region's closed rest solid, its caps included, in rest model space.</summary>
    sealed class DistanceGrid {
        const float Cell = .012f;
        readonly Vector3 origin;
        readonly int nx, ny, nz;
        readonly Pair[] cells = [];

        public DistanceGrid(Layout layout, int region) {
            var (low, high) = layout.RestBox(region);
            origin = low - new Vector3(.048f);
            var extent = (high - origin + new Vector3(.048f)) / Cell;
            if (extent.X * extent.Y * extent.Z > 500000) return;
            nx = (int)extent.X;
            ny = (int)extent.Y;
            nz = (int)extent.Z;
            cells = new Pair[nx * ny * nz];
            var visited = new bool[cells.Length];
            var widths = new float[cells.Length];
            Array.Fill(widths, float.PositiveInfinity);
            foreach (var (g, _) in layout.Solids[region]) {
                var s = layout.Segments[g];
                foreach (var t in s.Faces) {
                    var a = s.Rest[t.A];
                    var b = s.Rest[t.B];
                    var c = s.Rest[t.C];
                    var center = (a + b + c) / 3;
                    int index = Index(center);
                    if (index < 0 || visited[index]) continue;
                    visited[index] = true;
                    var normal = Vector3.Normalize(Vector3.Cross(b - a, c - a));
                    var p = center + .055f * normal;
                    var q = center - .028f * normal;
                    float dp = layout.RestSigned(region, p), dq = layout.RestSigned(region, q);
                    if (dp < dq) {
                        (p, q) = (q, p);
                        (dp, dq) = (dq, dp);
                    }
                    if (!(dp > 0 && dq < 0)) continue;
                    var pair = new Pair(p, dp, q, dq);
                    // Keep the tightest pair at each cell centre. Recheck the interval
                    // at the actual query point, including near seams and folds.
                    for (int k = -3; k <= 3; k += 2) {
                        int id = Index(center + k * Cell * normal);
                        if (id < 0) continue;
                        for (int dz = -1; dz <= 1; dz++)
                        for (int dy = -1; dy <= 1; dy++)
                        for (int dx = -1; dx <= 1; dx++) {
                            int j = id + dx + nx * (dy + ny * dz);
                            if ((uint)j >= cells.Length) continue;
                            var v = origin + Cell * (new Vector3(j % nx, j / nx % ny, j / (nx * ny)) + new Vector3(.5f));
                            float width = Vector3.Distance(v, q) + dq - dp + Vector3.Distance(v, p);
                            if (width >= widths[j]) continue;
                            cells[j] = pair;
                            widths[j] = width;
                        }
                    }
                }
            }
        }

        int Index(Vector3 p) {
            var at = (p - origin) / Cell;
            int x = (int)at.X, y = (int)at.Y, z = (int)at.Z;
            return (uint)x < nx && (uint)y < ny && (uint)z < nz ? x + nx * (y + ny * z) : -1;
        }

        /// <summary>Bounds in rest units. Moved boxes hold faces that left their rest place this frame.</summary>
        public bool TryGet(Vector3 p, float scale, Node[] moved, int count, in Node union, out float low, out float high) {
            low = high = 0;
            int index = Index(p);
            if (index < 0) return false;
            if (TryPair(index, p, scale, moved, count, union, out low, out high)) return true;
            // Near a cell edge the adjacent pair may bound this point more tightly.
            foreach (int stride in (ReadOnlySpan<int>)[1, nx, nx * ny]) {
                if (TryPair(index - stride, p, scale, moved, count, union, out low, out high) ||
                    TryPair(index + stride, p, scale, moved, count, union, out low, out high)) return true;
            }
            return false;
        }

        bool TryPair(int index, Vector3 p, float scale, Node[] moved, int count, in Node union, out float low,
            out float high) {
            low = high = 0;
            if ((uint)index >= cells.Length) return false;
            ref readonly var pair = ref cells[index];
            if (pair.Positive == 0) return false;
            low = pair.Positive - Vector3.Distance(p, pair.Outside);
            high = pair.Negative + Vector3.Distance(p, pair.Inside);
            if ((high - low) * scale > .00398f || low > high) return false;
            // A changing triangle must stay out of both empty balls, throughout
            // the linear move from the rest mesh to the current one.
            float outside = pair.Positive * pair.Positive, inside = pair.Negative * pair.Negative;
            if (count == 0 || (union.Distance2(pair.Outside) > outside && union.Distance2(pair.Inside) > inside))
                return true;
            for (int i = 0; i < count; i++)
                if (moved[i].Distance2(pair.Outside) <= outside || moved[i].Distance2(pair.Inside) <= inside)
                    return false;
            return true;
        }
    }
}
