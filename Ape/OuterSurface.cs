using System.Numerics;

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
    private readonly Dictionary<(int, int, int), List<int>> cells = new();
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
        for(var t = 0; t < mesh.TriCount; t++) {
            if(!this.covers(mesh.Tri[t * 3])) continue;
            var (a, b, c) = mesh.Corners(t);
            var (low, high) = (CellOf(Vector3.Min(a, Vector3.Min(b, c))), CellOf(Vector3.Max(a, Vector3.Max(b, c))));
            for(var x = low.X; x <= high.X; x++)
                for(var y = low.Y; y <= high.Y; y++)
                    for(var z = low.Z; z <= high.Z; z++) {
                        if(!cells.TryGetValue((x, y, z), out var list)) cells[(x, y, z)] = list = new();
                        list.Add(t);
                    }
        }
        (over, under, bridgeStart) = (new int[count], new int[count], new int[count + 1]);
        (distance, seen, seenSign) = (new float[count], new int[count], new sbyte[count]);
        var corners = new Dictionary<(int, int, int), List<int>>();
        for(var v = 0; v < count; v++) {
            if(mesh.Weld[v] != v || mesh.Piece[v] < 0 || !this.covers(v)) continue;
            var cell = CellOf(mesh.Rest[v]);
            if(!corners.TryGetValue(cell, out var list)) corners[cell] = list = new();
            list.Add(v);
        }
        var ways = new List<int>();
        var near = new List<(float Distance, int Vertex)>();
        for(var v = 0; v < count; v++) {
            bridgeStart[v] = ways.Count;
            over[v] = under[v] = -1;
            if(mesh.Weld[v] != v || mesh.Piece[v] < 0 || mesh.Normal[v] == Vector3.Zero) continue;
            var (at, normal) = (mesh.Rest[v], mesh.Normal[v]);
            over[v] = LayerAt(at, normal, v, out _);
            under[v] = LayerAt(at, -normal, v, out _);
            if(!this.covers(v)) continue;
            near.Clear();
            var middle = CellOf(at);
            for(var n = 0; n < 27; n++) {
                if(!corners.TryGetValue((middle.X + n / 9 - 1, middle.Y + n / 3 % 3 - 1, middle.Z + n % 3 - 1), out var list)) continue;
                foreach(var w in list)
                    if(mesh.Piece[w] != mesh.Piece[v] && Vector3.Distance(at, mesh.Rest[w]) is var d && d <= Layer) near.Add((d, w));
            }
            near.Sort();
            for(var i = 0; i < Math.Min(near.Count, BridgesMost); i++) ways.Add(near[i].Vertex);
        }
        bridgeStart[count] = ways.Count;
        bridges = ways.ToArray();
    }

    private static (int X, int Y, int Z) CellOf(Vector3 p) =>
        ((int)MathF.Floor(p.X / Layer), (int)MathF.Floor(p.Y / Layer), (int)MathF.Floor(p.Z / Layer));

    // (the nearest triangle within a layer's distance that way, lying about square to it. vertex: its own triangles left out)
    private int LayerAt(Vector3 at, Vector3 way, int vertex, out float nearest) {
        var found = -1;
        nearest = Layer;
        var end = at + way * Layer;
        var (low, high) = (CellOf(Vector3.Min(at, end)), CellOf(Vector3.Max(at, end)));
        for(var x = low.X; x <= high.X; x++) for(var y = low.Y; y <= high.Y; y++) for(var z = low.Z; z <= high.Z; z++) {
            if(!cells.TryGetValue((x, y, z), out var list)) continue;
            foreach(var t in list) {
                if(vertex >= 0 && (Mesh.Weld[Mesh.Tri[t * 3]] == vertex || Mesh.Weld[Mesh.Tri[t * 3 + 1]] == vertex || Mesh.Weld[Mesh.Tri[t * 3 + 2]] == vertex)) continue;
                if(!Mesh.Crosses(at, way, t, out var along) || !(along > 2e-4f && along < nearest)) continue;
                if(MathF.Abs(Vector3.Dot(Mesh.FaceNormal(t), way)) < 0.2f) continue;
                (found, nearest) = (t, along);
            }
        }
        return found;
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
            var layer = LayerAt(at, outward, -1, out var along);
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
        if(Covers(LayerAt(Mesh.RestAt(tri, bary), outward, -1, out _), outward)) return false;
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
