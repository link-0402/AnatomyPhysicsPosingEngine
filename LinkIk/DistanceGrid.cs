using System.Numerics;
using System.Runtime.CompilerServices;

namespace LinkIk;

public sealed partial class RigidSurface {
    static readonly ConditionalWeakTable<Tree, DistanceGrid> Grids = new();

    // Each entry holds two signed-distance samples on opposite sides of the surface.
    // The signed field is 1-Lipschitz. Subtract travel from the positive sample for
    // a lower bound and add travel to the negative one for an upper bound.
    readonly record struct Pair(Vector3 Outside, float Positive, Vector3 Inside, float Negative);

    sealed class DistanceGrid {
        const float Cell = .012f;
        readonly Vector3 origin;
        readonly int nx, ny, nz;
        readonly Pair[] cells = [];

        public DistanceGrid(Obstacle rest, Tree tree) {
            var box = rest.Nodes[0];
            origin = box.Low - new Vector3(.048f);
            var extent = (box.High - origin + new Vector3(.048f)) / Cell;
            if (extent.X * extent.Y * extent.Z > 500000) return;
            nx = (int)extent.X;
            ny = (int)extent.Y;
            nz = (int)extent.Z;
            cells = new Pair[nx * ny * nz];
            var visited = new bool[cells.Length];
            var widths = new float[cells.Length];
            Array.Fill(widths, float.PositiveInfinity);
            foreach (var t in tree.Faces) {
                var a = tree.Rest[t.A];
                var b = tree.Rest[t.B];
                var c = tree.Rest[t.C];
                var center = (a + b + c) / 3;
                int index = Index(center);
                if (index < 0 || visited[index]) continue;
                visited[index] = true;
                var normal = (tree.Volume < 0 ? -1 : 1) * Vector3.Normalize(Vector3.Cross(b - a, c - a));
                var p = center + .055f * normal;
                var q = center - .028f * normal;
                float dp = rest.Signed(p), dq = rest.Signed(q);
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

        int Index(Vector3 p) {
            var at = (p - origin) / Cell;
            int x = (int)at.X, y = (int)at.Y, z = (int)at.Z;
            return (uint)x < nx && (uint)y < ny && (uint)z < nz ? x + nx * (y + ny * z) : -1;
        }

        public bool TryGet(Vector3 p, in Node motion, bool moved, out float distance, out float error) {
            distance = error = 0;
            int index = Index(p);
            if (index < 0) return false;
            if (TryPair(index, p, motion, moved, out distance, out error)) return true;
            // Near a cell edge the adjacent pair may bound this point more tightly.
            foreach (int stride in (ReadOnlySpan<int>)[1, nx, nx * ny]) {
                if (TryPair(index - stride, p, motion, moved, out distance, out error) ||
                    TryPair(index + stride, p, motion, moved, out distance, out error)) return true;
            }
            return false;
        }

        bool TryPair(int index, Vector3 p, in Node motion, bool moved, out float distance, out float error) {
            distance = error = 0;
            if ((uint)index >= cells.Length) return false;
            ref readonly var pair = ref cells[index];
            if (pair.Positive == 0) return false;
            float lo = pair.Positive - Vector3.Distance(p, pair.Outside);
            float hi = pair.Negative + Vector3.Distance(p, pair.Inside);
            if (hi - lo > .00398f || lo > hi) return false;
            // A changing triangle must stay out of both empty balls, throughout
            // the linear move from the rest mesh to the current one.
            if (moved && (motion.Distance2(pair.Outside) <= pair.Positive * pair.Positive ||
                          motion.Distance2(pair.Inside) <= pair.Negative * pair.Negative)) return false;
            distance = (hi + lo) * .5f;
            error = (hi - lo) * .5f + Roundoff;
            return true;
        }
    }

    sealed partial class Obstacle {
        readonly DistanceGrid? grid;
        Node motion;

        public float Estimate(Vector3 p, float threshold, out float error) {
            if (grid != null && grid.TryGet(p, motion, previous != 0, out float d, out error) &&
                MathF.Abs(d - threshold) > error) return d;
            error = Roundoff;
            return Signed(p);
        }
    }
}
