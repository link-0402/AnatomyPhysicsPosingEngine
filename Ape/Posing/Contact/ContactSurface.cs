using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// A spot on a body surface in the posed actor's model space: where it is, the normal over the patch around it (for a palm to lie flat on),
/// how far it lies from the query, and whose it is (the actor's object index and the bone with the most weight there).
/// </summary>
public readonly record struct ContactSpot(Vector3 Point, Vector3 Normal, float Distance, int Actor, string Bone)
{
    internal bool Hair { get; init; }
}

/// <summary>
/// A <see cref="BodySurface"/> (world space) seen from one actor's model space, as a hand drag's solve works in it: points go out through
/// <see cref="World"/> and come back through its inverse, lengths in model units (world metres over the actor's scale, which is uniform). Only the
/// outer layer counts, so a hand settles on the clothing. Also the body a whole arm keeps out of, for the contact's own scoring
/// (<see cref="IArmObstacle"/>): the surface was built when the drag began, so it doesn't follow the bones a solve turns (<see cref="PosedSurface"/>
/// does, for a whole-arm drag). Pure.
/// </summary>
public sealed class ContactSurface : IArmObstacle
{
    /// <summary>The patch a palm's normal is averaged over, world metres.</summary>
    public const float PatchRadius = 0.03f;

    private readonly Matrix4x4 back;

    /// <param name="surface">The surface, in the world.</param>
    /// <param name="world">The posed actor's model space to the world (row vectors, its scale uniform).</param>
    public ContactSurface(BodySurface surface, Matrix4x4 world)
    {
        Surface = surface;
        World = world;
        if (!Matrix4x4.Invert(world, out back))
            back = Matrix4x4.Identity;
        var scale = MathF.Max(new Vector3(world.M11, world.M12, world.M13).Length(),
            MathF.Max(new Vector3(world.M21, world.M22, world.M23).Length(), new Vector3(world.M31, world.M32, world.M33).Length()));
        Scale = scale > 1e-6f && float.IsFinite(scale) ? scale : 1;
    }

    public BodySurface Surface { get; }

    public Matrix4x4 World { get; }

    /// <summary>World metres per model unit.</summary>
    public float Scale { get; }

    /// <summary>A length of <paramref name="metres"/> in the world, in model units.</summary>
    public float Model(float metres) => metres / Scale;

    /// <summary>The outer layer's closest spot to <paramref name="point"/> (model space) within <paramref name="max"/> model units, with its patch normal; null when there is none.</summary>
    public ContactSpot? Closest(Vector3 point, float max) => Spot(Surface.Closest(Vector3.Transform(point, World), max * Scale));

    // A strand over clothing should not intercept a drag. A direct pick can still target hair.
    internal ContactSpot? ClosestForDrag(Vector3 point, float max)
    {
        var at = Vector3.Transform(point, World);
        return Spot(Surface.ClosestSkin(at, max * Scale) ?? Surface.ClosestHair(at, max * Scale));
    }

    private ContactSpot? Spot(SurfacePoint? found)
    {
        if (found is not { } spot)
            return null;
        var normal = Back(Surface.PatchNormal(spot, PatchRadius));
        return normal == Vector3.Zero ? null : new ContactSpot(Vector3.Transform(spot.Point, back), normal, spot.Distance / Scale, spot.Actor, spot.Bone)
            { Hair = Surface.IsHair(spot.Triangle) };
    }

    /// <summary>How far from a picked point (<see cref="At"/>) its spot may lie, world metres.</summary>
    public const float AtReach = 0.01f;

    /// <summary>
    /// The outer layer's spot at <paramref name="world"/>, a point picked on the surface in the world, seen in model space with its patch normal;
    /// null when none lies within <see cref="AtReach"/>.
    /// </summary>
    public ContactSpot? At(Vector3 world) => Closest(Vector3.Transform(world, back), Model(AtReach));

    /// <summary>The same surface seen through <paramref name="world"/> instead (a body gaze's turn of the chest put on top, say).</summary>
    public ContactSurface Seen(Matrix4x4 world) => world == World ? this : new ContactSurface(Surface, world);

    /// <summary>
    /// How far <paramref name="point"/> (model space) lies outside the outer layer, in model units: negative inside a body, by its winding number
    /// (<see cref="BodySurface.Side(int, Vector3)"/>), so it passes through 0 in the mouth of a hole too. With nothing within
    /// <paramref name="max"/>, <paramref name="max"/> outside and -<paramref name="max"/> inside.
    /// </summary>
    public float Signed(Vector3 point, float max) => Signed(point, max, out _);

    /// <summary>
    /// <see cref="Signed(Vector3, float)"/>, with the object index of the actor whose surface told it: the one it lies deepest in, else the closest
    /// spot's; -1 when nothing did (outside, nothing near).
    /// </summary>
    public float Signed(Vector3 point, float max, out int actor) => Signed(point, max, out actor, false);

    /// <summary>
    /// <see cref="Signed(Vector3, float, out int)"/>, hair passed over with <paramref name="noHair"/>. Hair is part of no body's inside: its cards
    /// have two sides only, told by their normal.
    /// </summary>
    public float Signed(Vector3 point, float max, out int actor, bool noHair)
    {
        var world = Vector3.Transform(point, World);
        var (far, signed) = (max * Scale, max * Scale);
        actor = -1;
        // Each body on its own: the point may lie in one and nearer to another's skin.
        for (var slot = 0; slot < Surface.Actors.Count; slot++)
            if (Surface.Side(slot, world) * Surface.Distance(slot, world, far) is var from && from < signed)
                (signed, actor) = (from, Surface.Actors[slot]);
        // Hair tells only outside of every body, and nearer than the skin.
        if (!noHair && signed > 0 && Surface.ClosestHair(world, signed) is { } spot)
            (signed, actor) = (Vector3.Dot(world - spot.Point, spot.Normal) < 0 ? -spot.Distance : spot.Distance, spot.Actor);
        return signed / Scale;
    }

    /// <summary>Whether <paramref name="world"/> (world space) lies inside a body, by its winding number.</summary>
    public bool Inside(Vector3 world) => Enumerable.Range(0, Surface.Actors.Count).Any(slot => Surface.Side(slot, world) < 0);

    public int Parts => 1;

    /// <summary>How deep a ball at <paramref name="point"/> <paramref name="radius"/> thick sinks into the surface; the pose doesn't move it.</summary>
    public float Depth(int part, Vector3 point, float radius, ReadOnlySpan<MotionTransform> model) => radius - Signed(point, radius + Model(0.03f));

    // A world normal in model space: the actor's scale is uniform, so its turn alone.
    private Vector3 Back(Vector3 normal)
    {
        var turned = Vector3.TransformNormal(normal, back);
        return turned.LengthSquared() > 1e-20f ? Vector3.Normalize(turned) : Vector3.Zero;
    }
}
