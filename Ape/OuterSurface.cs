using System.Numerics;
using System.Runtime.Intrinsics;

namespace Ape;

/// <summary>
/// The outside of a dressed body as one surface: skin and cloth together, walked from one onto the other over a hem, never
/// into a lining nor in under the cloth. A <see cref="SurfaceMesh"/> alone knows pieces: a walk on bare skin went on under
/// the shorts it ends in, and a walk on lined shorts round the hem onto their inside. Made once a surface, on a background
/// thread (every vertex looks for what lies over and under it); after that any thread may walk it.
/// </summary>
public sealed class OuterSurface {
    private const float Layer = 0.02f;      // (m: another layer this near over a spot covers it; a hem this near the skin goes on into it)
    private const int BridgesMost = 4;      // (to each vertex's nearest on other pieces)

    public readonly SurfaceMesh Mesh;
    private readonly Func<int, bool> covers;
    private readonly Cells cells;           // (the triangles that cover, by the cells their boxes reach into, with a ball round each: middle and radius)
    // per welded vertex: the nearest layer along its normal and against it (a triangle, -1 none), and the ways onto other pieces
    private readonly int[] over, under, bridgeStart, bridges;

    private readonly object walkLock = new();
    private readonly PriorityQueue<int, float> queue = new();
    private readonly float[] distance;
    private readonly int[] seen;
    private readonly sbyte[] seenSign;
    private int round;

    /// <param name="mesh">The built surface.</param>
    /// <param name="covers">Whether what a vertex belongs to hides what's under it (hair doesn't). Null: all of it.</param>
    public OuterSurface(SurfaceMesh mesh, Func<int, bool>? covers = null) {
        Mesh = mesh;
        this.covers = covers ?? (_ => true);
        var count = mesh.Rest.Length;
        var inCells = new Cells.Maker();
        for(var t = 0; t < mesh.TriCount; t++) {
            if(!this.covers(mesh.Tri[t * 3])) continue;
            var (a, b, c) = mesh.Corners(t);
            var (least, most) = (Vector3.Min(a, Vector3.Min(b, c)), Vector3.Max(a, Vector3.Max(b, c)));
            var ball = new Vector4((least + most) / 2, Vector3.Distance(least, most) / 2 + 1e-4f);   // (a hair larger, for rounding)
            var (low, high) = (CellOf(least), CellOf(most));
            for(var x = low.X; x <= high.X; x++)
                for(var y = low.Y; y <= high.Y; y++)
                    for(var z = low.Z; z <= high.Z; z++) inCells.Add(x, y, z, t, ball);
        }
        cells = inCells.Make();
        (over, under, bridgeStart) = (new int[count], new int[count], new int[count + 1]);
        (distance, seen, seenSign) = (new float[count], new int[count], new sbyte[count]);
        inCells = new();
        for(var v = 0; v < count; v++) {
            if(mesh.Weld[v] != v || mesh.Piece[v] < 0 || !this.covers(v)) continue;
            var (x, y, z) = CellOf(mesh.Rest[v]);
            inCells.Add(x, y, z, v, new(mesh.Rest[v], mesh.Piece[v]));
        }
        var corners = inCells.Make();
        using var ways = new PooledList<int>();
        Span<(float Distance, int Vertex)> near = stackalloc (float, int)[BridgesMost];   // (the nearest so far, nearest first)
        for(var v = 0; v < count; v++) {
            bridgeStart[v] = ways.Count;
            over[v] = under[v] = -1;
            if(mesh.Weld[v] != v || mesh.Piece[v] < 0 || mesh.Normal[v] == Vector3.Zero) continue;
            var (at, normal) = (mesh.Rest[v], mesh.Normal[v]);
            over[v] = LayerAt(at, normal, v, Layer, out _, out under[v]);
            if(!this.covers(v)) continue;
            var some = 0;
            var middle = CellOf(at);
            var piece = Vector256.Create((float)mesh.Piece[v]);
            for(var n = 0; n < 27; n++) {
                var (from, to) = corners.At(middle.X + n / 9 - 1, middle.Y + n / 3 % 3 - 1, middle.Z + n % 3 - 1);
                for(var k = from; k < to; k += Cells.Wide) {
                    var (x, y, z, its) = corners.From(k, at);
                    var most = some < BridgesMost ? Layer : near[some - 1].Distance;
                    var maybe = Vector256.LessThanOrEqual(x * x + y * y + z * z, Vector256.Create(most * most * 1.0001f)) & ~Vector256.Equals(its, piece);
                    for(var lanes = Cells.Lanes(maybe, to - k); lanes != 0; lanes &= lanes - 1) {
                        var w = corners.All[k + BitOperations.TrailingZeroCount(lanes)];
                        var one = (Distance: Vector3.Distance(at, mesh.Rest[w]), Vertex: w);
                        if(!(one.Distance <= Layer) || some == BridgesMost && one.CompareTo(near[some - 1]) >= 0) continue;
                        var i = some < BridgesMost ? some++ : some - 1;
                        for(; i > 0 && one.CompareTo(near[i - 1]) < 0; i--) near[i] = near[i - 1];
                        near[i] = one;
                    }
                }
            }
            for(var i = 0; i < some; i++) ways.Add(near[i].Vertex);
        }
        bridgeStart[count] = ways.Count;
        bridges = ways.ToArray();
    }

    private static (int X, int Y, int Z) CellOf(Vector3 p) =>
        ((int)MathF.Floor(p.X / Layer), (int)MathF.Floor(p.Y / Layer), (int)MathF.Floor(p.Z / Layer));

    // (the nearest triangle within a layer's distance that way, lying about square to it, and the nearest behind, no further than
    // back. vertex: its own triangles left out)
    private int LayerAt(Vector3 at, Vector3 way, int vertex, float back, out float nearest, out int behind) {
        var found = behind = -1;
        nearest = Layer;
        var (start, end) = (at - way * back, at + way * Layer);
        var (low, high) = (CellOf(Vector3.Min(start, end)), CellOf(Vector3.Max(start, end)));
        for(var x = low.X; x <= high.X; x++) for(var y = low.Y; y <= high.Y; y++) for(var z = low.Z; z <= high.Z; z++) {
            var (from, to) = cells.At(x, y, z);
            for(var k = from; k < to; k += Cells.Wide) {
                // (most in a cell are nowhere near the line: only those whose ball it comes through are looked at)
                var (offX, offY, offZ, radius) = cells.From(k, at);
                var ahead = offX * way.X + offY * way.Y + offZ * way.Z;
                var maybe = Vector256.LessThanOrEqual(offX * offX + offY * offY + offZ * offZ - ahead * ahead, radius * radius) &
                            Vector256.GreaterThanOrEqual(ahead + radius, Vector256.Create(-back)) & Vector256.LessThanOrEqual(ahead - radius, Vector256.Create(nearest));
                for(var lanes = Cells.Lanes(maybe, to - k); lanes != 0; lanes &= lanes - 1) {
                    var t = cells.All[k + BitOperations.TrailingZeroCount(lanes)];
                    if(!Mesh.Crosses(at, way, t, out var along) || !(MathF.Abs(along) > 2e-4f && along > -back && along < nearest)) continue;
                    if(vertex >= 0 && (Mesh.Weld[Mesh.Tri[t * 3]] == vertex || Mesh.Weld[Mesh.Tri[t * 3 + 1]] == vertex || Mesh.Weld[Mesh.Tri[t * 3 + 2]] == vertex)) continue;
                    if(MathF.Abs(Vector3.Dot(Mesh.FaceNormal(t), way)) < 0.2f) continue;
                    if(along > 0) (found, nearest) = (t, along);
                    else (behind, back) = (t, -along);
                }
            }
        }
        return found;
    }

    /// <summary>Numbers by the cell of space they're in: a cell's are a stretch of All, in the order they came, each with a spot
    /// and one value more. Those lie side by side, to look at eight at once.</summary>
    private sealed class Cells {
        public const int Wide = 8;
        public readonly int[] All;
        private readonly Dictionary<long, int> which;
        private readonly int[] start;
        private readonly float[] x, y, z, more;

        private Cells(Dictionary<long, int> which, int[] start, ReadOnlySpan<(int Cell, int Number, Vector4 With)> put) {
            (this.which, this.start, All) = (which, start, new int[put.Length]);
            var length = put.Length + Wide - 1;   // (eight can be read from the last one on)
            (x, y, z, more) = (new float[length], new float[length], new float[length], new float[length]);
            var next = start.AsSpan(0, which.Count).ToArray();
            foreach(var (c, number, with) in put) {
                var k = next[c]++;
                (All[k], x[k], y[k], z[k], more[k]) = (number, with.X, with.Y, with.Z, with.W);
            }
        }

        /// <summary>Eight from the k-th on: how far their spots are from one, and their value.</summary>
        public (Vector256<float> X, Vector256<float> Y, Vector256<float> Z, Vector256<float> More) From(int k, Vector3 at) =>
            (Vector256.Create(x, k) - Vector256.Create(at.X), Vector256.Create(y, k) - Vector256.Create(at.Y), Vector256.Create(z, k) - Vector256.Create(at.Z), Vector256.Create(more, k));

        /// <summary>A bit for each of the eight that is one, and among the first so many.</summary>
        public static uint Lanes(Vector256<float> ones, int count) => ones.ExtractMostSignificantBits() & (count < Wide ? (1u << count) - 1 : 0xff);

        private static long Key(int x, int y, int z) => (x & 0x1fffffL) << 42 | (y & 0x1fffffL) << 21 | z & 0x1fffffL;

        public (int From, int To) At(int x, int y, int z) => which.TryGetValue(Key(x, y, z), out var c) ? (start[c], start[c + 1]) : default;

        public sealed class Maker {
            private readonly Dictionary<long, int> which = new();
            private readonly PooledList<(int Cell, int Number, Vector4 With)> put = new();

            public void Add(int x, int y, int z, int number, Vector4 with) {
                var key = Key(x, y, z);
                if(!which.TryGetValue(key, out var c)) which[key] = c = which.Count;
                put.Add((c, number, with));
            }

            public Cells Make() {
                var start = new int[which.Count + 1];
                foreach(var one in put.Span) start[one.Cell + 1]++;
                for(var c = 0; c < which.Count; c++) start[c + 1] += start[c];
                var made = new Cells(which, start, put.Span);
                put.Dispose();
                return made;
            }
        }
    }

    private bool IsSheet(int vertex) => Mesh.Piece[vertex] is var p && p >= 0 && Mesh.Sheet[p];

    // (a layer covers what's under it, unless it's a closed piece facing it: the other side of a fold)
    private bool Covers(int layer, Vector3 outward) => layer >= 0 && (Mesh.TriSheet[layer] || Vector3.Dot(Mesh.FaceNormal(layer), outward) > 0);

    /// <summary>The outermost spot over one, along the way it faces (<paramref name="sign"/>, as LandingSign gives it): out
    /// from under the cloth, or off a lining. False: nothing covers it, all as it was.</summary>
    public bool ToOutside(ref int tri, ref Vector3 bary, ref int sign) {
        var moved = false;
        if((uint)tri >= (uint)Mesh.TriCount || !covers(Mesh.Tri[tri * 3])) return false;
        for(var k = 0; k < 4; k++) {
            var at = Mesh.RestAt(tri, bary);
            var outward = Mesh.FaceNormal(tri) * sign;
            var layer = LayerAt(at, outward, -1, 0, out var along, out _);
            if(!Covers(layer, outward)) break;
            var (a, b, c) = Mesh.Corners(layer);
            (tri, bary) = (layer, SurfaceMesh.ClosestOn(at + outward * along, a, b, c));
            sign = Mesh.TriSheet[layer] && Vector3.Dot(Mesh.FaceNormal(layer), outward) < 0 ? -1 : 1;
            moved = true;
        }
        return moved;
    }

    /// <summary>
    /// <see cref="SurfaceMesh.Flood"/> over the outside: the vertices reached from a spot facing <paramref name="sign"/>,
    /// nearest first, over hems onto the skin or cloth next to them. <paramref name="signs"/> (a surface's vertices long)
    /// gets each one's own sign: which way along its normal is out. False: the spot is itself under something, or on what
    /// doesn't count (hair) - nothing walked.
    /// </summary>
    public bool Flood(int tri, Vector3 bary, int sign, float reach, Func<int, bool>? takeVertex, List<int> vertices, sbyte[] signs) {
        vertices.Clear();
        if((uint)tri >= (uint)Mesh.TriCount || !(reach >= 0) || !covers(Mesh.Tri[tri * 3])) return false;
        var outward = Mesh.FaceNormal(tri) * sign;
        if(Covers(LayerAt(Mesh.RestAt(tri, bary), outward, -1, 0, out _, out _), outward)) return false;
        lock(walkLock) {
            if(++round == int.MaxValue) { Array.Clear(seen); round = 1; }
            queue.Clear();
            void Step(int v, float d, int s, bool start) {
                if(d > reach || seen[v] == round && distance[v] <= d) return;
                if(takeVertex != null && !takeVertex(v)) return;
                if(seen[v] != round) {
                    (seen[v], seenSign[v]) = (round, (sbyte)s);
                    distance[v] = -1;   // (not walked onto, unless it's outside)
                    var facing = Mesh.Normal[v] * s;
                    if(!start && (Covers(s > 0 ? over[v] : under[v], facing) || Inside(s > 0 ? under[v] : over[v], facing))) return;
                }
                distance[v] = d;
                queue.Enqueue(v, d);
            }
            // (the layer right behind it was walked first and faces the other way: this is its lining. The way there goes round
            // the hem, so it's always the longer one)
            bool Inside(int behind, Vector3 facing) {
                if(behind < 0) return false;
                for(var k = 0; k < 3; k++) {
                    var w = Mesh.Weld[Mesh.Tri[behind * 3 + k]];
                    if(seen[w] == round && Vector3.Dot(Mesh.Normal[w] * seenSign[w], facing) < -0.2f) return true;
                }
                return false;
            }
            var from = Mesh.RestAt(tri, bary);
            for(var k = 0; k < 3; k++) { var v = Mesh.Weld[Mesh.Tri[tri * 3 + k]]; Step(v, Vector3.Distance(from, Mesh.Rest[v]), sign, true); }
            while(queue.TryDequeue(out var v, out var d)) {
                if(d > distance[v]) continue;   // (reached by a shorter way since, or already taken)
                distance[v] = -1;
                vertices.Add(v);
                signs[v] = seenSign[v];
                foreach(var w in Mesh.LinksOf(v)) Step(w, d + Vector3.Distance(Mesh.Rest[v], Mesh.Rest[w]), seenSign[v], false);
                var facing = Mesh.Normal[v] * seenSign[v];
                for(var b = bridgeStart[v]; b < bridgeStart[v + 1]; b++) {
                    var w = bridges[b];
                    var alike = Vector3.Dot(Mesh.Normal[w], facing);
                    if(!((IsSheet(w) ? MathF.Abs(alike) : alike) > 0.3f)) continue;
                    Step(w, d + Vector3.Distance(Mesh.Rest[v], Mesh.Rest[w]), alike < 0 ? -1 : 1, false);
                }
            }
        }
        return true;
    }
}
