using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// A spot on a body surface: where it is, the normal there (the corners' normals blended), its triangle, the bone with the most weight at the
/// triangle's nearest corner, the actor (object index) it belongs to and how far it lies from the query (along the ray for a raycast).
/// </summary>
public readonly record struct SurfacePoint(Vector3 Point, Vector3 Normal, int Triangle, string Bone, int Actor, float Distance);

/// <summary>
/// The posed meshes of one or more actors as one triangle soup in world space, for contact (<see cref="SurfaceBuilder"/> makes one): an adaptive
/// uniform hash grid (<see cref="SurfaceCells"/>, a cell three times the median edge, 1.2 to 5 cm), the closest point to a spot (rings of
/// cells walked outward), a raycast (the grid walked along the ray), and each triangle's outer-layer flag: a triangle is covered when a ray
/// of <see cref="CoverRay"/> along its normal meets the back of another triangle of the same actor that isn't hair, so a hand lands on the
/// clothing, not the skin under it, while surfaces facing each other (an inner arm and the torso, inner thighs, creases) both stay outer. The flags are worked out when a query first needs them (or all at once by <see cref="ComputeOuterLayer"/>).
/// Which side of a body a point is on its winding number tells (<see cref="Side(int, Vector3)"/>), not the nearest triangle.
/// Immutable but for those flags, whose writes are idempotent, so queries may run on any threads at once.
/// </summary>
public sealed class BodySurface
{
    public const float MinCell = 0.012f;
    public const float MaxCell = 0.05f;

    /// <summary>How far along its normal a triangle looks for cover, metres.</summary>
    public const float CoverRay = 0.08f;

    // The cover ray starts this far off its triangle, so neighbours sharing its edges don't count.
    private const float CoverStart = 0.0005f;
    // How far off a triangle the point is that tells whether it is skin.
    private const float SkinOff = 0.0005f;
    // How far, metres, a cover ray's ends may lie on one side of a triangle's plane and the triangle still be tested: the plane test only
    // passes over triangles whose plane the ray can't cross, with a margin far past float noise, so the ray test decides every other one.
    private const float PlaneSlack = 1e-5f;
    // LeftOut: not in this surface (Without), though its number stands.
    private const byte Unknown = 0, Outer = 1, CoveredFlag = 2, LeftOut = 3;
    // The winding number up to which a point is outside a body, and from which it is inside. Half is what the mouth of a hole reads (a neck, the
    // rim a limb was cut off at); a body's inside reads 1, and little less where cloth is lined.
    private const float OutsideTo = .5f, InsideFrom = .75f;
    private const int MaxRings = 256;
    private const int MaxSteps = 1 << 16;
    // Edges measured for the median at most: a sample spread over the triangles.
    private const int EdgeSample = 24576;

    private readonly Vector3[] positions;
    private readonly Vector3[] normals;
    private readonly int[] triangles;
    private readonly int[] triangleActor;
    private readonly bool[] triangleHair;
    private readonly int[] vertexBone;
    private readonly string[] boneNames;
    private readonly int[] actors;
    private readonly Vector3[] faceNormals;
    // Each triangle's plane for the cover rays: its face normal and that normal's dot with its first corner taken from its bounding sphere's
    // centre, so the numbers stay small however far the surface spans or lies from the world's origin.
    private readonly Vector4[] planes;
    // Each triangle's actor for the cover rays, -1 for hair (which never covers): one read passes over both.
    private readonly int[] coverActor;
    // Each triangle's bounding sphere: its corners' mean and the farthest corner's distance from it, a cheap bound for the closest-spot search.
    private readonly Vector4[] spheres;
    private readonly byte[] outer;
    // Whether each triangle is skin for a distance (IsSkin), by the same marks.
    private readonly byte[] skin;
    // Each actor's triangles but its hair as a solid, what of them is left out as another, and the box round all of them.
    private readonly Lazy<RestWinding>[] solids;
    private readonly Lazy<RestWinding>?[] missing;
    private readonly Func<int, bool> isSkin;
    private readonly (Vector3 Low, Vector3 High)[] boxes;
    // How far each actor's normals agree with the way its triangles are wound, by area; below 0 it is wound inside out.
    private readonly float[] wound;
    private readonly SurfaceCells cells;
    private readonly Vector3 low;
    private readonly Vector3 high;
    // The box round the hair.
    private readonly Vector3 hairLow = new(float.PositiveInfinity), hairHigh = new(float.NegativeInfinity);

    /// <param name="positions">Each vertex in the world.</param>
    /// <param name="normals">Each vertex's normal in the world, zero where it has none.</param>
    /// <param name="triangles">Three vertex indices per triangle; every corner finite.</param>
    /// <param name="triangleActor">Each triangle's actor, an index into <paramref name="actors"/>.</param>
    /// <param name="triangleHair">Whether each triangle is hair, which never counts as cover.</param>
    /// <param name="vertexBone">Each vertex's bone with the most weight, an index into <paramref name="boneNames"/>, -1 for none.</param>
    /// <param name="actors">The actors' object indices.</param>
    /// <param name="cell">The grid's cell, metres; by default three times the median edge, kept to 1.2-5 cm.</param>
    public BodySurface(Vector3[] positions, Vector3[] normals, int[] triangles, int[] triangleActor, bool[] triangleHair, int[] vertexBone,
        string[] boneNames, int[] actors, float? cell = null)
    {
        this.positions = positions;
        this.normals = normals;
        this.triangles = triangles;
        this.triangleActor = triangleActor;
        this.triangleHair = triangleHair;
        this.vertexBone = vertexBone;
        this.boneNames = boneNames;
        this.actors = actors;
        var count = triangles.Length / 3;
        faceNormals = new Vector3[count];
        spheres = new Vector4[count];
        (outer, skin) = (new byte[count], new byte[count]);
        low = new Vector3(float.MaxValue);
        high = new Vector3(float.MinValue);
        (boxes, wound) = (new (Vector3, Vector3)[actors.Length], new float[actors.Length]);
        Array.Fill(boxes, (low, high));
        for (var t = 0; t < count; t++)
        {
            var (a, b, c) = (triangles[t * 3], triangles[t * 3 + 1], triangles[t * 3 + 2]);
            var face = Vector3.Cross(positions[b] - positions[a], positions[c] - positions[a]);
            var length = face.Length();
            face = length > 1e-12f ? face / length : Vector3.Zero;
            wound[triangleActor[t]] += Vector3.Dot(face * length, normals[a] + normals[b] + normals[c]);
            // The winding says outward (counter-clockwise seen from outside); the corners' normals win where they disagree.
            if (Vector3.Dot(face, normals[a] + normals[b] + normals[c]) < 0)
                face = -face;
            faceNormals[t] = face;
            var middle = (positions[a] + positions[b] + positions[c]) / 3;
            spheres[t] = new Vector4(middle, MathF.Sqrt(MathF.Max(Vector3.DistanceSquared(middle, positions[a]),
                MathF.Max(Vector3.DistanceSquared(middle, positions[b]), Vector3.DistanceSquared(middle, positions[c])))));
            if (triangleHair[t])
                (hairLow, hairHigh) = (Vector3.Min(hairLow, Vector3.Min(positions[a], Vector3.Min(positions[b], positions[c]))),
                    Vector3.Max(hairHigh, Vector3.Max(positions[a], Vector3.Max(positions[b], positions[c]))));
            ref var box = ref boxes[triangleActor[t]];
            box = (Vector3.Min(box.Low, Vector3.Min(positions[a], Vector3.Min(positions[b], positions[c]))),
                Vector3.Max(box.High, Vector3.Max(positions[a], Vector3.Max(positions[b], positions[c]))));
        }
        foreach (var box in boxes)
            (low, high) = (Vector3.Min(low, box.Low), Vector3.Max(high, box.High));
        solids = [.. actors.Select((_, slot) => new Lazy<RestWinding>(() => SolidOf(slot, false)))];
        missing = new Lazy<RestWinding>?[actors.Length];
        isSkin = IsSkin;
        planes = new Vector4[count];
        coverActor = new int[count];
        for (var t = 0; t < count; t++)
        {
            planes[t] = new Vector4(faceNormals[t], Vector3.Dot(faceNormals[t], new Vector3(spheres[t].X, spheres[t].Y, spheres[t].Z) - positions[triangles[t * 3]]));
            coverActor[t] = triangleHair[t] ? -1 : triangleActor[t];
        }
        MedianEdge = MedianEdgeOf(positions, triangles);
        Cell = cell ?? Math.Clamp(3 * MedianEdge, MinCell, MaxCell);
        cells = SurfaceCells.Build(positions, triangles, Cell);
    }

    // `whole` without the triangles flagged as left out: everything else is shared.
    private BodySurface(BodySurface whole, byte[] outer, byte[] skin, int actor)
    {
        (positions, normals, triangles, triangleActor, triangleHair, vertexBone, boneNames, actors) =
            (whole.positions, whole.normals, whole.triangles, whole.triangleActor, whole.triangleHair, whole.vertexBone, whole.boneNames, whole.actors);
        (faceNormals, planes, coverActor, spheres, cells, low, high, hairLow, hairHigh, boxes, wound) =
            (whole.faceNormals, whole.planes, whole.coverActor, whole.spheres, whole.cells, whole.low, whole.high, whole.hairLow, whole.hairHigh, whole.boxes, whole.wound);
        (MedianEdge, Cell, this.outer, this.skin, solids, isSkin) = (whole.MedianEdge, whole.Cell, outer, skin, whole.solids, IsSkin);
        missing = [.. whole.missing.Select((was, slot) => actors[slot] == actor ? new Lazy<RestWinding>(() => SolidOf(slot, true)) : was)];
    }

    /// <summary>How many triangles there are, those left out (<see cref="IsLeftOut"/>) among them.</summary>
    public int TriangleCount => faceNormals.Length;

    public int VertexCount => positions.Length;

    /// <summary>The grid's cell, metres.</summary>
    public float Cell { get; }

    public float MedianEdge { get; }

    public int CellCount => cells.CellCount;

    /// <summary>The actors' object indices.</summary>
    public IReadOnlyList<int> Actors => actors;

    /// <summary>A triangle's corner in the world.</summary>
    public Vector3 Corner(int triangle, int corner) => positions[triangles[triangle * 3 + corner]];

    public Vector3 FaceNormal(int triangle) => faceNormals[triangle];

    /// <summary>A triangle's corner's vertex index.</summary>
    public int CornerVertex(int triangle, int corner) => triangles[triangle * 3 + corner];

    /// <summary>A vertex's normal in the world, zero where it has none.</summary>
    public Vector3 VertexNormal(int vertex) => normals[vertex];

    /// <summary>A vertex in the world.</summary>
    public Vector3 Vertex(int vertex) => positions[vertex];

    /// <summary>The object index of a triangle's actor.</summary>
    public int ActorOf(int triangle) => actors[triangleActor[triangle]];

    /// <summary>How many bone names the surface's vertices refer to (<see cref="BoneName"/>).</summary>
    public int BoneCount => boneNames.Length;

    /// <summary>A bone's name by its index in the surface's table.</summary>
    public string BoneName(int bone) => boneNames[bone];

    /// <summary>The bone with the most weight at a triangle's corner, an index into the surface's table (<see cref="BoneName"/>), -1 for none.</summary>
    public int CornerBone(int triangle, int corner) => vertexBone[triangles[triangle * 3 + corner]];

    public bool IsHair(int triangle) => triangleHair[triangle];

    /// <summary>Whether <see cref="Without"/> took the triangle out: no query finds it.</summary>
    public bool IsLeftOut(int triangle) => outer[triangle] == LeftOut;

    /// <summary>Whether no triangle of its own actor (hair aside) faces away from it within <see cref="CoverRay"/> along its normal.</summary>
    public bool IsOuter(int triangle)
    {
        var known = outer[triangle];
        if (known != Unknown)
            return known == Outer;
        var covered = Covered(triangle);
        outer[triangle] = covered ? CoveredFlag : Outer;
        return !covered;
    }

    /// <summary>Works out every triangle's outer-layer flag, on several threads.</summary>
    public void ComputeOuterLayer()
    {
        if (TriangleCount == 0)
            return;
        Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, TriangleCount, 2048), range =>
        {
            for (var t = range.Item1; t < range.Item2; t++)
                IsOuter(t);
        });
    }

    /// <summary>How many triangles are known to be outer layer (all are known after <see cref="ComputeOuterLayer"/>).</summary>
    public int OuterCount()
    {
        var count = 0;
        foreach (var flag in outer)
            if (flag == Outer)
                count++;
        return count;
    }

    /// <summary>
    /// The surface's closest spot to <paramref name="point"/> within <paramref name="maxDistance"/>, on the outer layer only unless
    /// <paramref name="outerOnly"/> is false; null when there is none.
    /// </summary>
    public SurfacePoint? Closest(Vector3 point, float maxDistance, bool outerOnly = true) => Closest(point, maxDistance, outerOnly, null);

    /// <summary><see cref="Closest(Vector3, float, bool)"/> on the outer layer, hair passed over.</summary>
    public SurfacePoint? ClosestSkin(Vector3 point, float maxDistance) => Closest(point, maxDistance, true, false);

    /// <summary>The hair's closest spot to <paramref name="point"/> within <paramref name="maxDistance"/>, on the outer layer.</summary>
    internal SurfacePoint? ClosestHair(Vector3 point, float maxDistance) =>
        Vector3.Max(hairLow - point, point - hairHigh) is var gap && MathF.Max(gap.X, MathF.Max(gap.Y, gap.Z)) < maxDistance ? Closest(point, maxDistance, true, true) : null;

    /// <summary>How far <paramref name="point"/> is from one actor's skin (<see cref="IsSkin"/>, by its place in <see cref="Actors"/>), hair passed over; <paramref name="maxDistance"/> with none nearer.</summary>
    internal float Distance(int slot, Vector3 point, float maxDistance) => Distance(solids[slot].Value, point, maxDistance);

    /// <summary>The same for a solid of its own (<see cref="Solid"/>).</summary>
    internal float Distance(RestWinding solid, Vector3 point, float maxDistance) => solid.Nearest(point, maxDistance, isSkin);

    /// <summary>
    /// Whether a triangle is skin that a distance is measured to: the point just off its face is outside its actor by the winding number, so where the
    /// side changes (<see cref="Side(int, Vector3)"/>) the distance is nothing. What lies under cloth isn't, as there the point is still inside.
    /// Unlike <see cref="IsOuter"/>, skin that faces other skin close by always is.
    /// </summary>
    internal bool IsSkin(int triangle)
    {
        var known = skin[triangle];
        if (known != Unknown)
            return known == Outer;
        var (a, b, c) = (Corner(triangle, 0), Corner(triangle, 1), Corner(triangle, 2));
        var (slot, face) = (triangleActor[triangle], Vector3.Cross(b - a, c - a));
        var length = face.Length();
        var air = length > 1e-12f && Turns(slot, Centroid(triangle) + face * ((wound[slot] < 0 ? -SkinOff : SkinOff) / length)) < InsideFrom;
        skin[triangle] = air ? Outer : CoveredFlag;
        return air;
    }

    private float Turns(int slot, Vector3 point) => solids[slot].Value.Turns(point) - (missing[slot]?.Value.Turns(point) ?? 0);

    /// <summary>
    /// Which side of one actor's body (by its place in <see cref="Actors"/>) <paramref name="point"/> is on, all it wears with it and hair left
    /// out: 1 outside, -1 inside, and smoothly from the one to the other through a hole in the mesh.
    /// </summary>
    internal float Side(int slot, Vector3 point) =>
        Vector3.Clamp(point, boxes[slot].Low, boxes[slot].High) == point ? Side(Turns(slot, point)) : 1;

    /// <summary>The side a winding number tells, as <see cref="Side(int, Vector3)"/> gives it.</summary>
    internal static float Side(float turns) => 1 - 2 * MotionMath.SmoothStep(Math.Clamp((turns - OutsideTo) / (InsideFrom - OutsideTo), 0, 1));

    /// <summary>Works out every actor's winding number now, on several threads; otherwise the first point asked about does.</summary>
    public void ComputeSolids() => Parallel.For(0, solids.Length, slot => _ = (solids[slot].Value, missing[slot]?.Value));

    /// <summary>
    /// Some of one actor's triangles as a solid, for a point's winding number and distance: wound as the mesh has them, as its normals are smoothed
    /// over folds and lie there, but all turned round when most of them say the actor is wound inside out (a mirrored body, say).
    /// </summary>
    internal RestWinding Solid(List<int> of)
    {
        var corners = new Vector3[of.Count * 3];
        var turn = of.Count > 0 && wound[triangleActor[of[0]]] < 0;
        for (var i = 0; i < corners.Length; i++)
            corners[turn ? i / 3 * 3 + 2 - i % 3 : i] = positions[triangles[of[i / 3] * 3 + i % 3]];
        return new RestWinding(corners, [.. of], far: 2);
    }

    // An actor's triangles but its hair, or those of them left out.
    private RestWinding SolidOf(int slot, bool leftOut)
    {
        var own = new List<int>();
        for (var t = 0; t < TriangleCount; t++)
            if (triangleActor[t] == slot && !triangleHair[t] && (!leftOut || IsLeftOut(t)))
                own.Add(t);
        return Solid(own);
    }

    // Hair passed over, or anything else, when `hair` says which.
    private SurfacePoint? Closest(Vector3 point, float maxDistance, bool outerOnly, bool? hair)
    {
        if (TriangleCount == 0 || !(maxDistance > 0) || !float.IsFinite(point.X + point.Y + point.Z))
            return null;
        // Nothing to find when the point is farther than that from everything.
        var outside = Vector3.Max(Vector3.Zero, Vector3.Max(low - point, point - high));
        if (outside.LengthSquared() > maxDistance * maxDistance)
            return null;
        var size = cells.Size;
        var (cx, cy, cz) = cells.CellOf(point);
        var rings = Math.Min(MaxRings, (int)MathF.Ceiling(maxDistance / size));
        var best = maxDistance * maxDistance * 1.000001f;
        var bestRoot = MathF.Sqrt(best);
        var found = -1;
        var weights = Vector3.Zero;
        var at = Vector3.Zero;
        var visit = Visits.Next(TriangleCount);
        var seen = Visits.Stamps();
        for (var r = 0; r <= rings; r++)
        {
            for (var dx = -r; dx <= r; dx++)
                for (var dy = -r; dy <= r; dy++)
                {
                    var shell = Math.Abs(dx) == r || Math.Abs(dy) == r;
                    for (var dz = -r; dz <= r; dz += shell || r == 0 ? 1 : 2 * r)
                    {
                        // A cell no nearer than the best so far holds nothing closer (the cube's corners past the search's reach, mostly).
                        if (Gap(point.X, cx + dx, size) + Gap(point.Y, cy + dy, size) + Gap(point.Z, cz + dz, size) > best)
                            continue;
                        foreach (var t in cells.At(cx + dx, cy + dy, cz + dz))
                        {
                            if (seen[t] == visit)
                                continue;
                            seen[t] = visit;
                            if (hair is { } only && triangleHair[t] != only || outer[t] == LeftOut)
                                continue;
                            // No nearer than its bounding sphere: past the best so far, no need to find its closest spot.
                            var sphere = spheres[t];
                            var bound = bestRoot + sphere.W;
                            if (Vector3.DistanceSquared(point, new Vector3(sphere.X, sphere.Y, sphere.Z)) > bound * bound)
                                continue;
                            var q = SkinMath.Closest(point, Corner(t, 0), Corner(t, 1), Corner(t, 2), out var w);
                            var d2 = Vector3.DistanceSquared(q, point);
                            if (d2 >= best || outerOnly && !(IsOuter(t) && IsSkin(t)))
                                continue;
                            (best, found, weights, at) = (d2, t, w, q);
                            bestRoot = MathF.Sqrt(d2);
                        }
                    }
                }
            // Every triangle not seen yet lies in cells at least r cells away.
            if (r * size * (r * size) >= best)
                break;
        }
        return found < 0 ? null : Spot(found, at, weights, MathF.Sqrt(best));
    }

    // The squared distance from a coordinate to a cell's span on that axis, the span widened a hair for the grid's rounding.
    private static float Gap(float at, int cell, float size)
    {
        var (from, to) = (cell * size - 1e-5f, (cell + 1) * size + 1e-5f);
        var gap = at < from ? from - at : at > to ? at - to : 0;
        return gap * gap;
    }

    /// <summary>
    /// The first spot along the ray from <paramref name="origin"/> within <paramref name="maxDistance"/>, hit from either side, any layer;
    /// null when it misses.
    /// </summary>
    public SurfacePoint? Raycast(Vector3 origin, Vector3 direction, float maxDistance, bool noHair = false)
    {
        if (!float.IsFinite(origin.X + origin.Y + origin.Z) || direction.LengthSquared() is not (>= 1e-12f and < float.PositiveInfinity))
            return null;
        direction = Vector3.Normalize(direction);
        if (Cast(origin, direction, maxDistance, noHair) is not { } hit)
            return null;
        var at = origin + direction * hit.Distance;
        var weights = new Vector3(1 - hit.Barycentric.X - hit.Barycentric.Y, hit.Barycentric.X, hit.Barycentric.Y);
        return Spot(hit.Triangle, at, weights, hit.Distance);
    }

    /// <summary>
    /// The normal over the patch around <paramref name="at"/>: the area-weighted mean of the outer-layer triangles of its actor that come
    /// within <paramref name="radius"/> of it, for a palm to lie flat on. The spot's own normal when there are none.
    /// </summary>
    public Vector3 PatchNormal(SurfacePoint at, float radius = 0.03f)
    {
        if (TriangleCount == 0 || !(radius > 0))
            return at.Normal;
        var actor = triangleActor[at.Triangle];
        var (lx, ly, lz) = cells.CellOf(at.Point - new Vector3(radius));
        var (hx, hy, hz) = cells.CellOf(at.Point + new Vector3(radius));
        var sum = Vector3.Zero;
        var visit = Visits.Next(TriangleCount);
        var seen = Visits.Stamps();
        for (var x = lx; x <= hx; x++)
            for (var y = ly; y <= hy; y++)
                for (var z = lz; z <= hz; z++)
                    foreach (var t in cells.At(x, y, z))
                    {
                        if (seen[t] == visit)
                            continue;
                        seen[t] = visit;
                        if (triangleActor[t] != actor || Vector3.DistanceSquared(SkinMath.Closest(at.Point, Corner(t, 0), Corner(t, 1), Corner(t, 2), out _), at.Point) > radius * radius
                            || !(IsOuter(t) && IsSkin(t)))
                            continue;
                        // The cross product's length is twice the area.
                        sum += faceNormals[t] * Vector3.Cross(Corner(t, 1) - Corner(t, 0), Corner(t, 2) - Corner(t, 0)).Length();
                    }
        return sum.LengthSquared() > 1e-20f ? Vector3.Normalize(sum) : at.Normal;
    }

    /// <summary>
    /// The surface without <paramref name="actor"/>'s triangles that have a corner on one of <paramref name="bones"/> (by the surface's table,
    /// <see cref="BoneName"/>), as if they had been left out when it was built: what they covered is outer layer again. Itself when there are none.
    /// It shares all but two bytes a triangle with this one, and the triangles keep their numbers (<see cref="IsLeftOut"/>).
    /// </summary>
    public BodySurface Without(int actor, ReadOnlySpan<bool> bones)
    {
        var (flags, skins, any) = ((byte[])outer.Clone(), (byte[])skin.Clone(), false);
        for (var t = 0; t < TriangleCount; t++)
        {
            if (ActorOf(t) != actor || flags[t] == LeftOut)
                continue;
            var (a, b, c) = (CornerBone(t, 0), CornerBone(t, 1), CornerBone(t, 2));
            if (a >= 0 && bones[a] || b >= 0 && bones[b] || c >= 0 && bones[c])
                (flags[t], skins[t], any) = (LeftOut, LeftOut, true);
            else
            {
                if (flags[t] == CoveredFlag)
                    flags[t] = Unknown;
                if (skins[t] == CoveredFlag)
                    skins[t] = Unknown;
            }
        }
        return any ? new BodySurface(this, flags, skins, actor) : this;
    }

    /// <summary>The median edge length of a sample of the triangles' edges, metres; 0 without triangles.</summary>
    private static float MedianEdgeOf(Vector3[] positions, int[] triangles)
    {
        var count = triangles.Length / 3;
        if (count == 0)
            return 0;
        var step = Math.Max(1, count * 3 / EdgeSample);
        var lengths = new List<float>(Math.Min(count * 3, EdgeSample + 3));
        for (var t = 0; t < count; t += step)
        {
            var (a, b, c) = (positions[triangles[t * 3]], positions[triangles[t * 3 + 1]], positions[triangles[t * 3 + 2]]);
            lengths.Add(Vector3.Distance(a, b));
            lengths.Add(Vector3.Distance(b, c));
            lengths.Add(Vector3.Distance(c, a));
        }
        lengths.Sort();
        return lengths[lengths.Count / 2];
    }

    private Vector3 Centroid(int t) => (Corner(t, 0) + Corner(t, 1) + Corner(t, 2)) / 3;

    // The spot on triangle t at `point` with barycentric weights of its corners.
    private SurfacePoint Spot(int t, Vector3 point, Vector3 weights, float distance)
    {
        var (a, b, c) = (triangles[t * 3], triangles[t * 3 + 1], triangles[t * 3 + 2]);
        var normal = normals[a] * weights.X + normals[b] * weights.Y + normals[c] * weights.Z;
        normal = normal.LengthSquared() > 1e-12f ? Vector3.Normalize(normal) : faceNormals[t];
        var nearest = weights.X >= weights.Y && weights.X >= weights.Z ? a : weights.Y >= weights.Z ? b : c;
        var bone = vertexBone[nearest];
        return new SurfacePoint(point, normal, t, bone >= 0 ? boneNames[bone] : string.Empty, actors[triangleActor[t]], distance);
    }

    /// <summary>
    /// Whether <paramref name="triangle"/>'s cover ray (<see cref="CoverRay"/> along its normal from just off its centroid) meets the back of
    /// another triangle of its actor that isn't hair. It walks the grid's cells as <see cref="Cast"/> does, but from the ray's start rather
    /// than where it enters the bounds and on to its end rather than where it leaves them (past them lie only empty cells), stops at the first
    /// hit, passes over a triangle whose plane both its ends lie on one side of before the ray test (<see cref="planes"/>), and marks nothing: a
    /// triangle in two cells is tested twice, which costs less than the marks. All in plain floats, which an unoptimised (Debug) build runs far
    /// faster than vector calls: the outer layer is most of a surface's build.
    /// </summary>
    private bool Covered(int triangle)
    {
        var face = faceNormals[triangle];
        if (face == Vector3.Zero)
            return false;
        var origin = Centroid(triangle) + face * CoverStart;
        var actor = triangleActor[triangle];
        var size = cells.Size;
        var (x, y, z) = cells.CellOf(origin);
        var (dx, dy, dz) = (face.X, face.Y, face.Z);

        int sx = MathF.Sign(dx), sy = MathF.Sign(dy), sz = MathF.Sign(dz);
        var nx = sx == 0 ? float.PositiveInfinity : ((x + (sx > 0 ? 1 : 0)) * size - origin.X) / dx;
        var ny = sy == 0 ? float.PositiveInfinity : ((y + (sy > 0 ? 1 : 0)) * size - origin.Y) / dy;
        var nz = sz == 0 ? float.PositiveInfinity : ((z + (sz > 0 ? 1 : 0)) * size - origin.Z) / dz;
        var ex = MathF.Abs(dx) < 1e-12f ? float.PositiveInfinity : size / MathF.Abs(dx);
        var ey = MathF.Abs(dy) < 1e-12f ? float.PositiveInfinity : size / MathF.Abs(dy);
        var ez = MathF.Abs(dz) < 1e-12f ? float.PositiveInfinity : size / MathF.Abs(dz);
        var items = cells.Items;
        for (var steps = 0; steps < MaxSteps; steps++)
        {
            cells.Find(x, y, z, out var first, out var end);
            for (var i = first; i < end; i++)
            {
                var t = items[i];
                if (coverActor[t] != actor || t == triangle || outer[t] == LeftOut)
                    continue;
                ref readonly var plane = ref planes[t];
                var along = plane.X * dx + plane.Y * dy + plane.Z * dz;
                if (along <= 0)
                    continue;
                // Where the ray's ends lie from the plane (through the sphere's centre: n·(origin − centre) + n·(centre − corner)): both in
                // front, or both behind, and it can't cross it.
                ref readonly var sphere = ref spheres[t];
                var (wx, wy, wz) = (sphere.X - origin.X, sphere.Y - origin.Y, sphere.Z - origin.Z);
                var start = plane.W - (plane.X * wx + plane.Y * wy + plane.Z * wz);
                if (start > PlaneSlack || start + along * CoverRay < -PlaneSlack)
                    continue;
                // Nor can it meet a triangle whose bounding sphere lies off the ray (a plane tilted across it, beside it).
                var at = Math.Clamp(wx * dx + wy * dy + wz * dz, 0, CoverRay);
                var (px, py, pz) = (wx - dx * at, wy - dy * at, wz - dz * at);
                var reach = sphere.W + PlaneSlack;
                if (px * px + py * py + pz * pz > reach * reach)
                    continue;
                var corner = t * 3;
                if (SkinMath.Hit(origin, face, positions[triangles[corner]], positions[triangles[corner + 1]], positions[triangles[corner + 2]], out var length, out _) &&
                    length <= CoverRay)
                    return true;
            }
            if (nx <= ny && nx <= nz)
            {
                if (nx > CoverRay)
                    return false;
                x += sx;
                nx += ex;
            }
            else if (ny <= nz)
            {
                if (ny > CoverRay)
                    return false;
                y += sy;
                ny += ey;
            }
            else
            {
                if (nz > CoverRay)
                    return false;
                z += sz;
                nz += ez;
            }
        }
        return false;
    }

    /// <summary>
    /// The nearest triangle the ray hits within <paramref name="maxDistance"/>, walking the grid's cells along the ray (Amanatides and Woo),
    /// hair passed over with <paramref name="noHair"/>.
    /// </summary>
    private (int Triangle, float Distance, Vector2 Barycentric)? Cast(Vector3 origin, Vector3 direction, float maxDistance, bool noHair)
    {
        if (TriangleCount == 0 || !(maxDistance > 0))
            return null;
        // The part of the ray inside the surface's bounds.
        var enter = 0f;
        var exit = maxDistance;
        for (var axis = 0; axis < 3; axis++)
        {
            var o = origin[axis];
            var d = direction[axis];
            var (lo, hi) = (low[axis] - 1e-4f, high[axis] + 1e-4f);
            if (MathF.Abs(d) < 1e-12f)
            {
                if (o < lo || o > hi)
                    return null;
                continue;
            }
            var (t0, t1) = ((lo - o) / d, (hi - o) / d);
            if (t0 > t1)
                (t0, t1) = (t1, t0);
            enter = MathF.Max(enter, t0);
            exit = MathF.Min(exit, t1);
            if (enter > exit)
                return null;
        }
        var size = cells.Size;
        var (x, y, z) = cells.CellOf(origin + direction * enter);
        var step = (X: MathF.Sign(direction.X), Y: MathF.Sign(direction.Y), Z: MathF.Sign(direction.Z));
        float Next(int cell, int sign, float o, float d) =>
            sign == 0 ? float.PositiveInfinity : ((cell + (sign > 0 ? 1 : 0)) * size - o) / d;
        float Delta(float d) => MathF.Abs(d) < 1e-12f ? float.PositiveInfinity : size / MathF.Abs(d);
        var next = (X: Next(x, step.X, origin.X, direction.X), Y: Next(y, step.Y, origin.Y, direction.Y), Z: Next(z, step.Z, origin.Z, direction.Z));
        var delta = (X: Delta(direction.X), Y: Delta(direction.Y), Z: Delta(direction.Z));
        var best = maxDistance;
        var found = -1;
        var barycentric = Vector2.Zero;
        var visit = Visits.Next(TriangleCount);
        var seen = Visits.Stamps();
        for (var steps = 0; steps < MaxSteps; steps++)
        {
            foreach (var t in cells.At(x, y, z))
            {
                if (seen[t] == visit)
                    continue;
                seen[t] = visit;
                if (noHair && triangleHair[t] || outer[t] == LeftOut)
                    continue;
                if (SkinMath.Hit(origin, direction, Corner(t, 0), Corner(t, 1), Corner(t, 2), out var distance, out var at) && distance <= best)
                    (best, found, barycentric) = (distance, t, at);
            }
            var leave = MathF.Min(next.X, MathF.Min(next.Y, next.Z));
            // A hit inside this cell can't be beaten by a later one; past the bounds there is nothing.
            if (found >= 0 && best <= leave || leave > exit)
                break;
            if (next.X <= next.Y && next.X <= next.Z)
            {
                x += step.X;
                next.X += delta.X;
            }
            else if (next.Y <= next.Z)
            {
                y += step.Y;
                next.Y += delta.Y;
            }
            else
            {
                z += step.Z;
                next.Z += delta.Z;
            }
        }
        return found < 0 ? null : (found, best, barycentric);
    }

    /// <summary>
    /// The marks that keep a query from testing a triangle twice (a triangle sits in every cell it touches): one array per thread, stamped with
    /// a new number per query, so queries on several threads never share one. The cover rays inside a query mark nothing.
    /// </summary>
    private static class Visits
    {
        [ThreadStatic] private static int[]? stamps;
        [ThreadStatic] private static int generation;

        public static int[] Stamps() => stamps!;

        /// <summary>A fresh stamp, the array at least <paramref name="count"/> long.</summary>
        public static int Next(int count)
        {
            if (stamps == null || stamps.Length < count)
            {
                stamps = new int[Math.Max(count, 1024)];
                generation = 0;
            }
            if (++generation == int.MaxValue)
            {
                Array.Clear(stamps);
                generation = 1;
            }
            return generation;
        }
    }
}
