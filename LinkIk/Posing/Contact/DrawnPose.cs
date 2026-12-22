using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// Where the bones of a pose are drawn. A solve works on the bones as a plugin writes them (built); Customize+ scales, turns and shifts them after
/// that, and a body's surface is read as drawn. Measured once from the two poses where a drag begins, this gives any pose solved from there as it
/// will be drawn, so that a limb and the bodies can be compared where they are seen. The solve itself stays on the built bones.
/// <para>
/// It works as Customize+ does, bone by bone from the top: a bone is scaled, turned about itself and shifted along its own axes, and either only its
/// own skin takes that or what hangs from it goes along, with or without the turn and with or without a scale, which spreads it along the
/// character's axes. The two poses don't say which, so each bone gets the one of these that puts its children nearest to where they are drawn. All
/// of it stays the same over a drag. A body gaze's turn of the chest is a turn handed on like any other.
/// </para>
/// Immutable; any thread.
/// </summary>
public sealed class DrawnPose
{
    // A drawn pose no farther than this from the built one is the same one: metres and shares of a scale, and the cosine of half a turn.
    private const float Same = 1e-4f, Unturned = 1 - 1e-6f;
    // What a child's scale (a share) and turn (radians) count beside its place, in metres: enough to tell where the places can't, as with a child
    // that lies on the axis its parent turns about.
    private const float Beside = 0.01f;
    // How much nearer the children have to come for a bone to hand its change on, square metres: float noise.
    private const float Noise = 1e-10f;

    private readonly PoseRig skeleton;
    // Each bone's own change: its shift along its drawn axes, its turn about itself, and its scale against the one at rest.
    private readonly Vector3[] shift, size;
    private readonly Quaternion[] turn;
    // What it hands on: whether its shift, the scale, whether its turn; and the nearest bone, itself or above it, that hands a scale or a turn on.
    private readonly bool[] shifts, turns;
    private readonly Vector3[] scale;
    private readonly int[] giver;

    private DrawnPose(PoseRig skeleton, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn)
    {
        this.skeleton = skeleton;
        var (bones, rest) = (skeleton.Bones, skeleton.RestModel());
        (shift, size, scale, turn) = (new Vector3[bones.Length], new Vector3[bones.Length], new Vector3[bones.Length], new Quaternion[bones.Length]);
        (shifts, turns, giver) = (new bool[bones.Length], new bool[bones.Length], new int[bones.Length]);
        // The scale each bone's children are given by it and all above it.
        var given = new Vector3[bones.Length];
        for (var b = 0; b < bones.Length; b++)
        {
            var parent = bones[b].Parent;
            var (rotation, above) = (Quaternion.Normalize(drawn[b].Rotation), parent < 0 ? Vector3.One : given[parent]);
            var before = Before(b, built, drawn, out var turned);
            shift[b] = Vector3.Transform(drawn[b].Position - before, Quaternion.Inverse(rotation));
            turn[b] = Quaternion.Normalize(Quaternion.Inverse(turned * Quaternion.Normalize(built[b].Rotation)) * rotation);
            size[b] = Share(drawn[b].Scale, rest[b].Scale);
            (scale[b], giver[b], given[b]) = (Vector3.One, parent < 0 ? -1 : giver[parent], above);
            var farthest = -1;
            for (var c = b + 1; c < bones.Length; c++)
                if (bones[c].Parent == b && (farthest < 0 || Vector3.DistanceSquared(built[c].Position, built[b].Position) > Vector3.DistanceSquared(built[farthest].Position, built[b].Position)))
                    farthest = c;
            if (farthest < 0)
                continue;
            // Its own scale is what it hands on, or, as Customize+ allows, another one, which its children then have. That one could as well be a scale
            // of their own: it counts only when it, and nothing else, puts them all right where they are drawn.
            var (own, other) = (Share(Share(drawn[b].Scale, built[b].Scale), above), Share(Share(drawn[farthest].Scale, built[farthest].Scale), above));
            var (nearest, best) = (Off(b, given, built, drawn), (Shifts: false, Scale: Vector3.One, Turns: false));
            for (var way = 0; way < 6; way++)
            {
                var handed = (true, way < 2 ? Vector3.One : way < 4 ? own : other, way % 2 == 1);
                Give(b, handed, above, given);
                var off = Off(b, given, built, drawn);
                if (off.Place + off.Beside < nearest.Place + nearest.Beside - Noise && (way < 4 || off.Place < Noise && nearest.Place > Noise))
                    (nearest, best) = (off, handed);
            }
            Give(b, best, above, given);
        }
    }

    private void Give(int bone, (bool Shifts, Vector3 Scale, bool Turns) handed, Vector3 above, Vector3[] given)
    {
        (shifts[bone], scale[bone], turns[bone]) = handed;
        given[bone] = above * handed.Scale;
        var parent = skeleton.Bones[bone].Parent;
        giver[bone] = handed.Turns || handed.Scale != Vector3.One ? bone : parent < 0 ? -1 : giver[parent];
    }

    /// <summary>How far, squared, the bones that hang from this one would be from where they are drawn, and their scales and turns from theirs, without a change of their own.</summary>
    private (float Place, float Beside) Off(int bone, Vector3[] given, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn)
    {
        var (off, beside) = (0f, 0f);
        for (var c = bone + 1; c < built.Length; c++)
        {
            if (skeleton.Bones[c].Parent != bone)
                continue;
            var place = Before(c, built, drawn, out var turned);
            var dot = MathF.Min(1, MathF.Abs(Quaternion.Dot(Quaternion.Normalize(turned * Quaternion.Normalize(built[c].Rotation)), Quaternion.Normalize(drawn[c].Rotation))));
            off += Vector3.DistanceSquared(drawn[c].Position, place);
            beside += Beside * Beside * (Vector3.DistanceSquared(Share(drawn[c].Scale, built[c].Scale), given[bone]) + 8 * (1 - dot));
        }
        return (off, beside);
    }

    /// <summary>
    /// From the same pose of <paramref name="skeleton"/> as <paramref name="built"/> and as <paramref name="drawn"/> (model space); null when every bone
    /// is drawn where it is built, so that nothing has to be worked out for a character without a profile.
    /// </summary>
    public static DrawnPose? For(PoseRig skeleton, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn)
    {
        if (built.Length != skeleton.Bones.Length || drawn.Length != built.Length)
            throw new InvalidDataException("The pose does not match the skeleton.");
        for (var b = 0; b < built.Length; b++)
            if (!(Vector3.Distance(built[b].Position, drawn[b].Position) <= Same && Vector3.Distance(built[b].Scale, drawn[b].Scale) <= Same &&
                  MathF.Abs(Quaternion.Dot(Quaternion.Normalize(built[b].Rotation), Quaternion.Normalize(drawn[b].Rotation))) >= Unturned))
                return new DrawnPose(skeleton, built, drawn);
        return null;
    }

    /// <summary><paramref name="model"/> (model space, solved from the pose this was measured on) with every bone where and as it is drawn; its scales as they were.</summary>
    public MotionTransform[] Of(ReadOnlySpan<MotionTransform> model)
    {
        var drawn = new MotionTransform[model.Length];
        for (var b = 0; b < drawn.Length; b++)
            Place(b, model, drawn);
        return drawn;
    }

    /// <summary><paramref name="drawn"/>, <see cref="Of"/> a pose, brought up to <paramref name="model"/>, in which only <paramref name="from"/> and what hangs from it changed.</summary>
    public void Refresh(ReadOnlySpan<MotionTransform> model, MotionTransform[] drawn, int from)
    {
        var bones = skeleton.Bones;
        Span<bool> below = bones.Length <= 1024 ? stackalloc bool[bones.Length] : new bool[bones.Length];
        for (var b = from; b < bones.Length; b++)
            if (below[b] = b == from || bones[b].Parent >= 0 && below[bones[b].Parent])
                Place(b, model, drawn);
    }

    /// <summary>
    /// How many times as thick as at rest the skin on <paramref name="bone"/> is drawn, square to the way from there to <paramref name="end"/>:
    /// the mean of the scales across.
    /// </summary>
    public float Thickness(int bone, int end)
    {
        var rest = skeleton.RestModel();
        var along = Vector3.Transform(rest[end].Position - rest[bone].Position, Quaternion.Inverse(Quaternion.Normalize(rest[bone].Rotation)));
        var share = along.LengthSquared() < 1e-12f ? new Vector3(1 / 3f) : along * along / along.LengthSquared();
        return Vector3.Dot(size[bone], (Vector3.One - share) / 2);
    }

    /// <summary>Where at rest the skin of <paramref name="bone"/> is that <paramref name="drawn"/>, <see cref="Of"/> a pose, has at <paramref name="point"/>.</summary>
    public Vector3 AtRest(int bone, Vector3 point, ReadOnlySpan<MotionTransform> drawn)
    {
        var (rest, along) = (skeleton.RestModel()[bone], Vector3.Transform(point - drawn[bone].Position, Quaternion.Inverse(Quaternion.Normalize(drawn[bone].Rotation))));
        return rest.Position + Vector3.Transform(Share(along, size[bone]), Quaternion.Normalize(rest.Rotation));
    }

    private void Place(int bone, ReadOnlySpan<MotionTransform> model, MotionTransform[] drawn)
    {
        var before = Before(bone, model, drawn, out var turned);
        var rotation = Quaternion.Normalize(turned * Quaternion.Normalize(model[bone].Rotation) * turn[bone]);
        drawn[bone] = new MotionTransform(before + Vector3.Transform(shift[bone], rotation), rotation, model[bone].Scale);
    }

    /// <summary>Where a bone would be drawn without its own change, its parent being drawn already, and the turn it is given from above.</summary>
    private Vector3 Before(int bone, ReadOnlySpan<MotionTransform> model, ReadOnlySpan<MotionTransform> drawn, out Quaternion turned)
    {
        turned = Quaternion.Identity;
        var parent = skeleton.Bones[bone].Parent;
        if (parent < 0)
            return model[bone].Position;
        var way = Given(giver[parent], model[bone].Position - model[parent].Position, drawn, ref turned);
        return drawn[parent].Position + way - (shifts[parent] ? Vector3.Zero : Vector3.Transform(shift[parent], drawn[parent].Rotation));
    }

    /// <summary>A built way between two bones below <paramref name="from"/> as that one and all above it that hand something on draw it, the topmost first.</summary>
    private Vector3 Given(int from, Vector3 way, ReadOnlySpan<MotionTransform> drawn, ref Quaternion turned)
    {
        if (from < 0)
            return way;
        if (skeleton.Bones[from].Parent is var parent and >= 0)
            way = Given(giver[parent], way, drawn, ref turned);
        if (turns[from])
        {
            // The bone's turn about itself, seen in the character's axes.
            var rotation = Quaternion.Normalize(drawn[from].Rotation);
            var by = Quaternion.Normalize(rotation * turn[from] * Quaternion.Inverse(rotation));
            (way, turned) = (Vector3.Transform(way, by), Quaternion.Normalize(by * turned));
        }
        return scale[from] * way;
    }

    private static Vector3 Share(Vector3 value, Vector3 of) => new(
        MathF.Abs(of.X) < 1e-6f ? 1 : value.X / of.X,
        MathF.Abs(of.Y) < 1e-6f ? 1 : value.Y / of.Y,
        MathF.Abs(of.Z) < 1e-6f ? 1 : value.Z / of.Z);
}
