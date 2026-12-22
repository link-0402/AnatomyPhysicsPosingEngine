using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// The bodies a dragged limb keeps out of as their mesh surface, following the bones the drag's solve turns: a
/// <see cref="ContactSurface"/> read where the drag began, cut into pieces that each move rigidly with one bone of the solve.
/// <list type="bullet">
/// <item>Each of the posed actor's triangles rides one bone: the bone with the most weight at two of its corners (at its first corner when all
/// three differ), or its nearest parent the solve may turn. Bones below it that the solve doesn't turn keep their local turns, so the triangle
/// moves as that ride bone does. A face's or hair's bone counts as the body bone its partial hangs from. Triangles with no ride bone (the hips,
/// the legs) stay, and so does every actor but the posed one.</item>
/// <item>Which side of a body a point is on tells its winding number as the body is posed now: each piece's share for the point taken back into
/// the pose the surface was read in by its ride bone's turn since the drag began, summed over the actor's pieces. A limb left out leaves a hole,
/// through whose mouth the side goes from outside to inside smoothly (<see cref="BodySurface.Side(int, Vector3)"/>).</item>
/// <item>With <c>triangles</c>, for a limb swung out of the bodies (<see cref="LimbClear"/>), each actor is one part, as deep as the nearest of
/// its triangles says. The skin the limb grows out of (a leg's hips, buttocks and belly, an arm's shoulder) counts against the thickness the limb
/// is given there (<see cref="IArmObstacle.Depth(int, Vector3, float, float, ReadOnlySpan{MotionTransform})"/>).</item>
/// <item>Without, for a whole arm, part 0 is what stays and each ride bone present is one more part, its own residual in the solve. A part's
/// depth is measured against its stand-in: its outer-layer vertices thinned to one point per <see cref="ProxyCell"/> voxel (and way they face),
/// each with its mean normal, in a small grid of their own; the depth is the distance along the nearest point's normal. Within a few millimetres
/// of the triangles (the offline tests measure it) at a fraction of their cost: the solve asks a thousand depths a drag frame. Read only while
/// the ball touches or sinks in, <see cref="Margin"/> outside beyond; a point farther than that from every surface may still lie deep inside a
/// body (the middle of the torso), and part 0 then tells by the winding number. That depth goes in steps, so <see cref="ArmReachSolver"/> asks the
/// triangles all the same (<see cref="Exact"/>).</item>
/// <item>The limb it is asked about (an arm, a leg, the head with the neck: <see cref="LimbBones"/>) isn't part of the posed actor's body.</item>
/// <item>A surface is always read as drawn. Where that isn't as built (<see cref="Drawn"/>), it is asked with the points and the pose as drawn.</item>
/// </list>
/// Built once per drag, off the framework thread (tens of milliseconds on a full body). Pure in what it reads; one solve at a time.
/// </summary>
public sealed class PosedSurface : IArmObstacle
{
    /// <summary>How far past the ball's radius a part looks for its surface, world metres.</summary>
    public const float Margin = .005f;

    /// <summary>The stand-in's voxel, world metres: one point per voxel and facing.</summary>
    public const float ProxyCell = .01f;

    private readonly ContactSurface surface;
    // The posed actor's place among the surface's, -1 when it isn't there.
    private readonly int own;
    // The posed actor's pieces: each one's ride bone (skeleton index; -1 for piece 0, which stays) and where that stood when the drag began, its
    // triangles as a solid, and whether the limb grows out of it.
    private readonly int[] rides;
    private readonly MotionTransform[] starts;
    private readonly RestWinding[] solids;
    private readonly bool[] roots;
    // Each piece's stand-in, unless the triangles are searched.
    private readonly ProxyPoints?[]? proxies;
    // Each piece's triangles' bounds in the world, one box per actor, so a point far from a piece costs no search.
    private readonly (Vector3 Low, Vector3 High)[][] boxes;
    // Each piece's bounding sphere, world metres: about its ride bone (where the bone is now), for piece 0 about its bounds' middle (model space).
    private readonly float[] extents;
    private readonly Vector3 middle;
    // The last turn each piece's bone took a point back by and the rotation it was for: a residual's samples share them.
    private readonly Quaternion[] turnFor, turnBack;

    /// <param name="surface">The bodies as read where the drag began, seen from the posed actor's model space.</param>
    /// <param name="skeleton">The solve's skeleton (the body partial's).</param>
    /// <param name="start">The model pose the drag began from, as built, which the surface was read in.</param>
    /// <param name="turned">Every bone the solve may turn (for a whole arm <see cref="ArmChain.Touched"/>, for a leg its chain).</param>
    /// <param name="ownActor">The posed actor's object index.</param>
    /// <param name="boneOf">A surface bone's name to its skeleton index, or the body bone its partial hangs from; -1 for none. By name in
    /// <paramref name="skeleton"/> when null.</param>
    /// <param name="triangles">Search the triangles instead of a stand-in, one part for each actor.</param>
    /// <param name="limb">The limb the drag moves (<see cref="LimbBones.Of"/>), left out of the posed actor's body; null when the surface was built without it.</param>
    /// <param name="drawn">Where the bones are drawn; null when that is where <paramref name="start"/> has them.</param>
    public PosedSurface(ContactSurface surface, PoseRig skeleton, ReadOnlySpan<MotionTransform> start, IEnumerable<int> turned, int ownActor,
        Func<string, int>? boneOf = null, bool triangles = false, IReadOnlySet<int>? limb = null, DrawnPose? drawn = null)
    {
        Drawn = drawn;
        if (drawn != null)
            start = drawn.Of(start);
        var index = MotionMath.Index(skeleton);
        boneOf ??= name => index.TryGetValue(name, out var found) ? found : -1;
        var bones = Enumerable.Range(0, surface.Surface.BoneCount).Select(n => boneOf(surface.Surface.BoneName(n))).ToArray();
        if (limb is { Count: > 0 })
        {
            var whole = surface.Surface;
            if (whole.Without(ownActor, bones.Select(limb.Contains).ToArray()) is var rest && !ReferenceEquals(rest, whole))
                surface = new ContactSurface(rest, surface.World);
        }
        this.surface = surface;
        var body = surface.Surface;
        own = body.Actors.ToList().IndexOf(ownActor);
        var free = new bool[skeleton.Bones.Length];
        foreach (var bone in turned)
            if (bone >= 0 && bone < free.Length && bone < start.Length)
                free[bone] = true;
        // Each surface bone's ride bone: itself or its nearest parent the solve turns.
        var rideOf = new int[body.BoneCount];
        for (var n = 0; n < rideOf.Length; n++)
        {
            var bone = bones[n];
            while (bone >= 0 && bone < free.Length && !free[bone])
                bone = skeleton.Bones[bone].Parent;
            rideOf[n] = bone >= 0 && bone < free.Length ? bone : -1;
        }
        var growsFrom = triangles && limb is { Count: > 0 } ? GrowsFrom(skeleton, limb) : [];
        var partOf = new Dictionary<(int Ride, bool Root), int> { [(-1, false)] = 0 };
        List<(int Ride, bool Root)> pieces = [(-1, false)];
        var group = new int[body.TriangleCount];
        List<List<int>> members = [[]];
        var boxed = new List<Dictionary<int, (Vector3 Low, Vector3 High)>> { new() };
        for (var t = 0; t < group.Length; t++)
        {
            // Hair is left out of every part: it is soft and often sits off the skin, so an arm may pass through it. With the triangles the other
            // actors are searched whole.
            var owned = body.ActorOf(t) == ownActor;
            if (body.IsHair(t) || body.IsLeftOut(t) || triangles && !owned)
            {
                group[t] = -1;
                continue;
            }
            var part = 0;
            if (owned && Majority(body.CornerBone(t, 0), body.CornerBone(t, 1), body.CornerBone(t, 2)) is var named and >= 0 &&
                (rideOf[named], growsFrom.Contains(bones[named])) is var piece && !partOf.TryGetValue(piece, out part))
            {
                partOf[piece] = part = pieces.Count;
                pieces.Add(piece);
                boxed.Add([]);
                members.Add([]);
            }
            group[t] = part;
            if (owned)
                members[part].Add(t);
            var (a, b, c) = (body.Corner(t, 0), body.Corner(t, 1), body.Corner(t, 2));
            var (low, high) = (Vector3.Min(a, Vector3.Min(b, c)), Vector3.Max(a, Vector3.Max(b, c)));
            var actor = body.ActorOf(t);
            boxed[part][actor] = boxed[part].TryGetValue(actor, out var box) ? (Vector3.Min(box.Low, low), Vector3.Max(box.High, high)) : (low, high);
        }
        rides = [.. pieces.Select(piece => piece.Ride)];
        roots = [.. pieces.Select(piece => piece.Root)];
        if (!triangles)
            proxies = Proxies(body, group, rides.Length);
        starts = new MotionTransform[rides.Length];
        for (var p = 0; p < rides.Length; p++)
            starts[p] = rides[p] >= 0 ? start[rides[p]] : MotionTransform.Identity;
        boxes = [.. boxed.Select(part => part.Values.ToArray())];
        (turnFor, turnBack) = (new Quaternion[rides.Length], new Quaternion[rides.Length]);
        Array.Fill(turnFor, new Quaternion(float.NaN, 0, 0, 0));
        var (low0, high0) = boxes[0].Length > 0 ? (boxes[0].Aggregate(new Vector3(float.MaxValue), (m, b) => Vector3.Min(m, b.Low)), boxes[0].Aggregate(new Vector3(float.MinValue), (m, b) => Vector3.Max(m, b.High))) : (Vector3.Zero, Vector3.Zero);
        var centre = (low0 + high0) / 2;
        middle = Matrix4x4.Invert(surface.World, out var toModel) ? Vector3.Transform(centre, toModel) : Vector3.Zero;
        var pivots = new Vector3[rides.Length];
        for (var p = 0; p < rides.Length; p++)
            pivots[p] = rides[p] >= 0 ? Vector3.Transform(starts[p].Position, surface.World) : centre;
        extents = new float[rides.Length];
        for (var t = 0; t < group.Length; t++)
            for (var c = 0; c < 3 && group[t] >= 0; c++)
                extents[group[t]] = MathF.Max(extents[group[t]], Vector3.Distance(body.Corner(t, c), pivots[group[t]]));
        solids = new RestWinding[rides.Length];
        Parallel.Invoke(() => Parallel.For(0, solids.Length, p => solids[p] = body.Solid(members[p])), body.ComputeSolids);
    }

    /// <summary>
    /// The bones whose skin a limb grows out of: the one it hangs from (the hips, a clavicle) and what hangs from that, other limbs and the back
    /// aside. With the hips goes the belly, the other side of the fold a raised thigh makes; it hangs beside them.
    /// </summary>
    private static HashSet<int> GrowsFrom(PoseRig skeleton, IReadOnlySet<int> limb)
    {
        var bones = skeleton.Bones;
        var found = limb.Select(b => (int)bones[b].Parent).Where(b => b >= 0 && !limb.Contains(b)).ToHashSet();
        if (HipSolver.Carried(skeleton) is var belly and >= 0 && found.Any(b => bones[b].Name == PinChains.Hips))
            found.Add(belly);
        // Parents come before their children.
        for (var b = 0; b < bones.Length; b++)
            if (found.Contains(bones[b].Parent) && !limb.Contains(b) && LimbStarts.All(start => !bones[b].Name.StartsWith(start, StringComparison.Ordinal)))
                found.Add(b);
        return found;
    }

    private static readonly string[] LimbStarts = ["j_asi_", "j_ude_", "j_sebo_", "j_sako_", "j_kubi", "n_sippo_"];

    public DrawnPose? Drawn { get; }

    /// <summary>With the triangles the actors (<see cref="BodySurface.Actors"/>), otherwise what stays and one per ride bone.</summary>
    public int Parts => proxies == null ? surface.Surface.Actors.Count : rides.Length;

    /// <summary>A part's ride bone (skeleton index); -1 for part 0, which stays, and for an actor.</summary>
    public int Ride(int part) => proxies == null ? -1 : rides[part];

    public float Depth(int part, Vector3 point, float radius, ReadOnlySpan<MotionTransform> model) => Depth(part, point, radius, radius, model);

    public float Depth(int part, Vector3 point, float radius, float root, ReadOnlySpan<MotionTransform> model) => Depth(part, point, radius, root, model, proxies == null);

    /// <summary>The same bodies by their triangles, each actor one part.</summary>
    public IArmObstacle Exact => proxies == null ? this : new Triangles(this);

    private sealed class Triangles(PosedSurface body) : IArmObstacle
    {
        public int Parts => body.surface.Surface.Actors.Count;

        public DrawnPose? Drawn => body.Drawn;

        public float Depth(int part, Vector3 point, float radius, ReadOnlySpan<MotionTransform> model) => body.Depth(part, point, radius, radius, model, true);
    }

    private float Depth(int part, Vector3 point, float radius, float root, ReadOnlySpan<MotionTransform> model, bool exact)
    {
        var reach = radius + surface.Model(Margin);
        var far = reach * surface.Scale;
        if (exact)
        {
            var world = Vector3.Transform(point, surface.World);
            var (nearest, rooted) = (far, far);
            if (part != own)
                nearest = surface.Surface.Distance(part, world, far);
            else
                for (var p = 0; p < rides.Length; p++)
                {
                    ref var least = ref roots[p] ? ref rooted : ref nearest;
                    if (Within(p, point, world, least, model) is { } at)
                        least = surface.Surface.Distance(solids[p], at, least);
                }
            // From outside the thicker or nearer of the two tells; on the way in the depth goes on growing from what it is at the skin.
            var depth = MathF.Max(MathF.Max(radius - nearest / surface.Scale, root - rooted / surface.Scale), radius - reach);
            return depth + (1 - Side(part, point, world, model)) * MathF.Min(nearest, rooted) / surface.Scale;
        }
        if (Signed(part, point, far, model) is { } signed)
            return radius - signed / surface.Scale;
        return radius - (part == 0 ? Deep(point, far, model) : 1) * reach;
    }

    /// <summary>Which side of an actor's body, as <paramref name="model"/> poses it, a point is on: <see cref="BodySurface.Side(int, Vector3)"/>.</summary>
    private float Side(int actor, Vector3 point, Vector3 world, ReadOnlySpan<MotionTransform> model)
    {
        if (actor != own)
            return surface.Surface.Side(actor, world);
        // Inside the body it is inside some piece's bounds.
        var within = false;
        for (var p = 0; p < rides.Length && !within; p++)
            within = Within(p, point, world, 0, model) != null;
        if (!within)
            return 1;
        var turns = 0f;
        for (var p = 0; p < rides.Length; p++)
            turns += solids[p].Turns(rides[p] >= 0 ? Vector3.Transform(Back(p, point, starts[p], model[rides[p]]), surface.World) : world);
        return BodySurface.Side(turns);
    }

    /// <summary><paramref name="point"/> (model space) in the world where the surface was read, taken back by a piece's ride; null when the piece has nothing within <paramref name="far"/> world metres of it.</summary>
    private Vector3? Within(int piece, Vector3 point, Vector3 world, float far, ReadOnlySpan<MotionTransform> model)
    {
        // Past the piece's bounding sphere nothing to search: a distance, before any turn or transform.
        if (!InSphere(piece, point, far, model))
            return null;
        var at = rides[piece] >= 0 ? Vector3.Transform(Back(piece, point, starts[piece], model[rides[piece]]), surface.World) : world;
        return Near(boxes[piece], at, far) ? at : null;
    }

    private bool InSphere(int piece, Vector3 point, float far, ReadOnlySpan<MotionTransform> model)
    {
        var pivot = rides[piece] >= 0 ? model[rides[piece]].Position : middle;
        var bound = extents[piece] + far;
        return Vector3.DistanceSquared(point, pivot) * surface.Scale * surface.Scale <= bound * bound;
    }

    /// <summary>How far <paramref name="point"/> (model space) lies outside the part's stand-in, world metres (negative inside); null with none within <paramref name="far"/>.</summary>
    private float? Signed(int part, Vector3 point, float far, ReadOnlySpan<MotionTransform> model) =>
        // The nearest point may lie up to a voxel aside of the spot under the ball.
        Within(part, point, Vector3.Transform(point, surface.World), far, model) is { } world && proxies![part] is { } stand && stand.Nearest(world, far + ProxyCell) is var nearest and >= 0
            ? Vector3.Dot(world - stand.At(nearest), stand.Normal(nearest))
            : null;

    /// <summary>
    /// The side of a point (model space, the solve's pose) far from what stays: inside a body's (-1) only when no moving part has its surface
    /// within <paramref name="far"/> world metres (nearer, that part reads it).
    /// </summary>
    private float Deep(Vector3 point, float far, ReadOnlySpan<MotionTransform> model)
    {
        for (var p = 1; p < rides.Length; p++)
            if (Signed(p, point, far, model) != null)
                return 1;
        var (world, side) = (Vector3.Transform(point, surface.World), 1f);
        for (var actor = 0; actor < surface.Surface.Actors.Count; actor++)
            side = MathF.Min(side, Side(actor, point, world, model));
        return side;
    }

    /// <summary>Whether <paramref name="world"/> lies within <paramref name="far"/> of any of the boxes.</summary>
    private static bool Near((Vector3 Low, Vector3 High)[] boxes, Vector3 world, float far)
    {
        foreach (var (low, high) in boxes)
            if (Vector3.Max(Vector3.Zero, Vector3.Max(low - world, world - high)).LengthSquared() <= far * far)
                return true;
        return false;
    }

    /// <summary><paramref name="point"/> carried by a bone from where it is now (<paramref name="now"/>) back to where it stood (<paramref name="start"/>).</summary>
    private Vector3 Back(int slot, Vector3 point, MotionTransform start, MotionTransform now)
    {
        if (turnFor[slot] != now.Rotation)
            (turnFor[slot], turnBack[slot]) = (now.Rotation,
                Quaternion.Normalize(Quaternion.Normalize(start.Rotation) * Quaternion.Inverse(Quaternion.Normalize(now.Rotation))));
        return start.Position + Vector3.Transform(point - now.Position, turnBack[slot]);
    }

    /// <summary>The bone two of three corners share, else the first's.</summary>
    private static int Majority(int a, int b, int c) => a == b || a == c ? a : b == c ? b : a;

    /// <summary>
    /// Each part's stand-in: its outer-layer triangles' vertices, each once, summed per <see cref="ProxyCell"/> voxel and the axis their normal
    /// leans most along (so a thin shell's two sides stay apart), each sum's mean position and normal one point. Null for a part with none.
    /// </summary>
    private static ProxyPoints?[] Proxies(BodySurface body, int[] group, int parts)
    {
        var sums = new Dictionary<(int X, int Y, int Z, int Facing), (Vector3 At, Vector3 Normal, int Count)>[parts];
        for (var p = 0; p < parts; p++)
            sums[p] = [];
        // The last part that took each vertex, plus one.
        var taken = new int[body.VertexCount];
        for (var t = 0; t < group.Length; t++)
        {
            var part = group[t];
            if (part < 0 || !body.IsOuter(t))
                continue;
            for (var c = 0; c < 3; c++)
            {
                var vertex = body.CornerVertex(t, c);
                if (taken[vertex] == part + 1)
                    continue;
                taken[vertex] = part + 1;
                var normal = body.VertexNormal(vertex);
                if (normal.LengthSquared() < 1e-12f)
                    normal = body.FaceNormal(t);
                if (normal.LengthSquared() < 1e-12f)
                    continue;
                var at = body.Vertex(vertex);
                var abs = Vector3.Abs(normal);
                var facing = abs.X >= abs.Y && abs.X >= abs.Z ? (normal.X > 0 ? 0 : 1) : abs.Y >= abs.Z ? (normal.Y > 0 ? 2 : 3) : normal.Z > 0 ? 4 : 5;
                var key = ((int)MathF.Floor(at.X / ProxyCell), (int)MathF.Floor(at.Y / ProxyCell), (int)MathF.Floor(at.Z / ProxyCell), facing);
                sums[part][key] = sums[part].TryGetValue(key, out var sum) ? (sum.At + at, sum.Normal + Vector3.Normalize(normal), sum.Count + 1) : (at, Vector3.Normalize(normal), 1);
            }
        }
        var proxies = new ProxyPoints?[parts];
        for (var p = 0; p < parts; p++)
        {
            var points = sums[p].Values.Where(sum => sum.Normal.LengthSquared() > 1e-8f).Select(sum => (sum.At / sum.Count, Vector3.Normalize(sum.Normal))).ToArray();
            proxies[p] = points.Length > 0 ? new ProxyPoints(points) : null;
        }
        return proxies;
    }
}

/// <summary>
/// Points with normals in a dense grid over their bounds (one start and count per cell), for the nearest point to a spot. Immutable; any thread.
/// </summary>
internal sealed class ProxyPoints
{
    // The grid's cell, metres, at least this; coarser where the points spread far enough to need more than MaxCells.
    private const float MinCell = .025f;
    private const int MaxCells = 1 << 20;

    private readonly Vector3[] at;
    private readonly Vector3[] normal;
    private readonly int[] start;
    private readonly Vector3 low;
    private readonly float size;
    private readonly (int X, int Y, int Z) count;

    public ProxyPoints((Vector3 At, Vector3 Normal)[] points)
    {
        low = new Vector3(float.MaxValue);
        var high = new Vector3(float.MinValue);
        foreach (var (p, _) in points)
            (low, high) = (Vector3.Min(low, p), Vector3.Max(high, p));
        var span = high - low;
        size = MathF.Max(MinCell, MathF.Cbrt((span.X + MinCell) * (span.Y + MinCell) * (span.Z + MinCell) / MaxCells));
        count = ((int)(span.X / size) + 1, (int)(span.Y / size) + 1, (int)(span.Z / size) + 1);
        var cells = new int[points.Length];
        start = new int[count.X * count.Y * count.Z + 1];
        for (var i = 0; i < points.Length; i++)
        {
            var (x, y, z) = Cell(points[i].At);
            cells[i] = (z * count.Y + y) * count.X + x;
            start[cells[i] + 1]++;
        }
        for (var c = 1; c < start.Length; c++)
            start[c] += start[c - 1];
        var cursor = (int[])start.Clone();
        (at, normal) = (new Vector3[points.Length], new Vector3[points.Length]);
        for (var i = 0; i < points.Length; i++)
        {
            var slot = cursor[cells[i]]++;
            (at[slot], normal[slot]) = points[i];
        }
    }

    public int Count => at.Length;

    public Vector3 At(int point) => at[point];

    public Vector3 Normal(int point) => normal[point];

    /// <summary>The nearest point within <paramref name="max"/> of <paramref name="point"/>, -1 for none. Allocates nothing.</summary>
    public int Nearest(Vector3 point, float max)
    {
        var (lx, ly, lz) = Cell(point - new Vector3(max));
        var (hx, hy, hz) = Cell(point + new Vector3(max));
        if (!float.IsFinite(point.X + point.Y + point.Z) || hx < 0 || hy < 0 || hz < 0 || lx >= count.X || ly >= count.Y || lz >= count.Z)
            return -1;
        (lx, ly, lz) = (Math.Max(lx, 0), Math.Max(ly, 0), Math.Max(lz, 0));
        (hx, hy, hz) = (Math.Min(hx, count.X - 1), Math.Min(hy, count.Y - 1), Math.Min(hz, count.Z - 1));
        var best = max * max;
        var found = -1;
        var local = point - low;
        for (var z = lz; z <= hz; z++)
        {
            var gz = Gap(local.Z, z);
            for (var y = ly; y <= hy; y++)
            {
                var gzy = gz + Gap(local.Y, y);
                if (gzy > best)
                    continue;
                var row = (z * count.Y + y) * count.X;
                for (var x = lx; x <= hx; x++)
                {
                    if (gzy + Gap(local.X, x) > best)
                        continue;
                    for (int i = start[row + x], end = start[row + x + 1]; i < end; i++)
                        if (Vector3.DistanceSquared(at[i], point) is var d2 && d2 < best)
                            (best, found) = (d2, i);
                }
            }
        }
        return found;
    }

    private (int X, int Y, int Z) Cell(Vector3 point)
    {
        var cell = (point - low) / size;
        return (Clamp(cell.X, count.X), Clamp(cell.Y, count.Y), Clamp(cell.Z, count.Z));
    }

    // A cell coordinate, kept a step outside the grid at most so far points stay cheap and in range of int.
    private static int Clamp(float cell, int count) => cell < -1 ? -1 : cell >= count ? count : (int)MathF.Floor(cell);

    // The squared distance from a coordinate (from the grid's low corner) to a cell's span on that axis.
    private float Gap(float at, int cell)
    {
        var (from, to) = (cell * size, (cell + 1) * size);
        var gap = at < from ? from - at : at > to ? at - to : 0;
        return gap * gap;
    }
}
