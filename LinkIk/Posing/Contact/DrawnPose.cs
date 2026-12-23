using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// Where the bones of a pose are drawn. A solve works on the bones as a plugin writes them (built); a gaze turns some of them, and Customize+ scales,
/// turns and shifts them after that, and a body's surface is read as drawn. Measured once from the poses where a drag begins, this gives any pose
/// solved from there as it will be drawn, so that a limb and the bodies can be compared where they are seen. The solve itself stays on the built bones.
/// <para>
/// It works as Customize+ does (2.2.1.3), bone by bone from the top. A bone is scaled, turned about itself and shifted along its own axes. Either only
/// its own skin takes that, or it hands some of it on: what hangs from it is then spread from the bone's new place along the character's axes, turned
/// about that place, and shifted as the bone was; Havok keeps no shear, so a bone spread unevenly twice is turned a little too. The poses don't say what
/// is handed on, so each bone gets what leaves the fewest changes for the bones below it to have of their own: a profile holds a few, and a wrong guess
/// shows as one more on nearly every bone below. All of it stays the same over a drag.
/// </para>
/// Immutable; any thread.
/// </summary>
public sealed class DrawnPose
{
    // A bone drawn no farther than this from where it would be without a change of its own has none: metres, radians and shares of a scale.
    private const float SamePlace = 2e-4f, SameTurn = 1e-3f, SameSize = 1e-3f;
    // How many bones down a guess is followed: past a knee or an elbow and its helper to the foot or the hand, and on to the last toe or finger while two
    // guesses leave as many changes.
    private const int Deep = 3, Deepest = 6;
    // How much the size of a change counts beside there being one: enough to tell between guesses that leave as many.
    private const float Beside = .01f;
    // How far a limb is turned either way to see where that takes its end, radians.
    private const float Swing = .3f;
    // Two guesses leave as many changes when no more than this lies between them.
    private const float Tied = .5f;

    private readonly PoseRig skeleton;
    private readonly int[][] children;
    // The gaze's turn at each bone, on the left (model space); null without one.
    private readonly Quaternion[]? gaze;
    // Each bone's own change: its shift along its drawn axes, its turn about itself and its scale; its scale as built, and as drawn against the one at rest.
    private readonly Vector3[] shift, own, begun, size;
    private readonly Quaternion[] turn;
    // What it hands on: anything at all, its turn, and a scale; and the nearest bone, itself or above it, that hands a scale or a turn on.
    private readonly bool[] gives, turns;
    private readonly Vector3[] scale;
    private readonly int[] giver;

    private DrawnPose(PoseRig skeleton, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn, ReadOnlySpan<MotionTransform> gazed)
    {
        this.skeleton = skeleton;
        var (count, rest, seen) = (built.Length, skeleton.RestModel(), drawn.ToArray());
        var below = new List<int>[count];
        for (var b = 0; b < count; b++)
        {
            below[b] = [];
            if (Parent(b) is var parent and >= 0)
                below[parent].Add(b);
            seen[b] = seen[b] with { Rotation = Quaternion.Normalize(seen[b].Rotation) };
        }
        children = [.. below.Select(list => list.ToArray())];
        if (!gazed.IsEmpty)
        {
            gaze = new Quaternion[count];
            for (var b = 0; b < count; b++)
                gaze[b] = Quaternion.Normalize(Quaternion.Normalize(gazed[b].Rotation) * Quaternion.Inverse(Quaternion.Normalize(built[b].Rotation)));
        }
        (shift, own, begun, size, scale) = (new Vector3[count], new Vector3[count], new Vector3[count], new Vector3[count], new Vector3[count]);
        (turn, gives, turns, giver) = (new Quaternion[count], new bool[count], new bool[count], new int[count]);
        for (var b = 0; b < count; b++)
            (begun[b], size[b]) = (built[b].Scale, Share(drawn[b].Scale, rest[b].Scale));
        for (var b = 0; b < count; b++)
        {
            var best = default(Handed);
            if (Measure(b, built, seen) >= 1)
                for (var (deep, tied) = (Deep, true); tied && deep <= Deepest; deep++)
                    (best, _, tied) = Best(b, deep, built, seen, float.PositiveInfinity, Tied);
            Give(b, best);
        }
    }

    private int Parent(int bone) => skeleton.Bones[bone].Parent;

    // ---- What each bone hands on ----

    // What a bone may hand on; Scale null for none. Other says that the scale isn't its own: Customize+ allows that, as one more thing set.
    private readonly record struct Handed(bool Any, Vector3? Scale, bool Turns, bool Other);

    private void Give(int bone, Handed handed)
    {
        (gives[bone], scale[bone], turns[bone]) = (handed.Any, handed.Scale ?? Vector3.One, handed.Turns);
        giver[bone] = handed.Turns || handed.Scale != null ? bone : Parent(bone) is var parent and >= 0 ? giver[parent] : -1;
    }

    /// <summary>A bone's own change, those above it being known: how many of a shift, a turn and a scale it has, and a hundredth by how much.</summary>
    private float Measure(int bone, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn)
    {
        var (before, rotation) = (Before(bone, built, drawn, out var turned, out var spread), drawn[bone].Rotation);
        shift[bone] = Vector3.Transform(drawn[bone].Position - before, Quaternion.Inverse(rotation));
        turn[bone] = Quaternion.Normalize(Quaternion.Inverse(turned) * rotation);
        own[bone] = Share(drawn[bone].Scale, spread);
        var (far, angle, grown) = (shift[bone].Length(), Angle(turn[bone]), Largest(own[bone] - Vector3.One));
        if (grown <= SameSize)
            own[bone] = Vector3.One;
        return (far > SamePlace ? 1 : 0) + (angle > SameTurn ? 1 : 0) + (grown > SameSize ? 1 : 0) + Beside * MathF.Min(1, far + angle + grown);
    }

    /// <summary>
    /// What <paramref name="bone"/>, its own change known, hands on so that the bones below it need the fewest changes of their own, and how many those
    /// are; one that needs <paramref name="most"/> isn't worked out. Also whether another comes within <paramref name="near"/> of it.
    /// </summary>
    private (Handed Handed, float Needs, bool Tied) Best(int bone, int deep, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn, float most, float near = 0)
    {
        var (best, least, second) = (default(Handed), most, float.PositiveInfinity);
        if (children[bone].Length == 0)
            return (best, 0, false);
        void Try(Handed handed, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn)
        {
            Give(bone, handed);
            var needs = (handed.Other ? 1 : 0) + Needs(bone, deep - 1, built, drawn, least + near);
            if (needs < least)
                (best, least, second) = (handed, needs, least);
            else
                second = MathF.Min(second, needs);
        }
        var (moved, turned, scaled) = (shift[bone].Length() > SamePlace, Angle(turn[bone]) > SameTurn, own[bone] != Vector3.One);
        Try(default, built, drawn);
        if (moved)
            Try(new(true, null, false, false), built, drawn);
        if (turned)
            Try(new(true, null, true, false), built, drawn);
        if (scaled)
        {
            Try(new(true, own[bone], false, false), built, drawn);
            if (turned)
                Try(new(true, own[bone], true, false), built, drawn);
            // Another scale than its own: the one that a child, as large as it is drawn, asks for.
            if (least >= 2)
                foreach (var other in Others(bone, built, drawn))
                {
                    Try(new(true, other, false, true), built, drawn);
                    if (turned)
                        Try(new(true, other, true, true), built, drawn);
                }
        }
        Give(bone, best);
        return (best, least, second < least + near);
    }

    /// <summary>How many changes the bones below <paramref name="bone"/> need of their own, as many bones down as asked for; at <paramref name="most"/> it stops.</summary>
    private float Needs(int bone, int deep, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn, float most)
    {
        var sum = 0f;
        foreach (var c in children[bone])
        {
            var needs = Measure(c, built, drawn);
            sum += needs;
            if (deep > 0 && sum < most)
            {
                if (needs >= 1)
                    sum += Best(c, deep, built, drawn, most - sum).Needs;
                else
                {
                    Give(c, default);
                    sum += Needs(c, deep - 1, built, drawn, most - sum);
                }
            }
            if (sum >= most)
                return sum;
        }
        return sum;
    }

    private List<Vector3> Others(int bone, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn)
    {
        var found = new List<Vector3>();
        Give(bone, default);
        foreach (var c in children[bone])
        {
            Before(c, built, drawn, out var rotation, out var spread);
            var wanted = Share(drawn[c].Scale, spread);
            if (Largest(wanted - new Vector3(wanted.X)) > SameSize)
            {
                // Each of the bone's axes is stretched by the three scales, by the square of its share along each of the character's.
                var m = Matrix4x4.CreateFromQuaternion(rotation);
                var (x, y, z) = (new Vector3(m.M11, m.M21, m.M31), new Vector3(m.M12, m.M22, m.M32), new Vector3(m.M13, m.M23, m.M33));
                (x, y, z) = (x * x, y * y, z * z);
                var by = Vector3.Dot(x, Vector3.Cross(y, z));
                if (MathF.Abs(by) < .05f)
                    continue;
                wanted = new Vector3(Vector3.Dot(wanted, Vector3.Cross(y, z)), Vector3.Dot(x, Vector3.Cross(wanted, z)), Vector3.Dot(x, Vector3.Cross(y, wanted))) / by;
            }
            if (Largest(wanted - Vector3.One) > SameSize && Largest(wanted - own[bone]) > SameSize && found.Count < 3 && found.All(other => Largest(other - wanted) > SameSize))
                found.Add(wanted);
        }
        return found;
    }

    // ---- A pose as drawn ----

    /// <summary>
    /// From the same pose of <paramref name="skeleton"/> as <paramref name="built"/> and as <paramref name="drawn"/> (model space), and with a gaze's
    /// turns alone, before Customize+, as <paramref name="gazed"/> (empty without a gaze); null when every bone is drawn where it is built, so that
    /// nothing has to be worked out for a character without either.
    /// </summary>
    public static DrawnPose? For(PoseRig skeleton, ReadOnlySpan<MotionTransform> built, ReadOnlySpan<MotionTransform> drawn, ReadOnlySpan<MotionTransform> gazed = default)
    {
        if (built.Length != skeleton.Bones.Length || drawn.Length != built.Length || !gazed.IsEmpty && gazed.Length != built.Length)
            throw new InvalidDataException("The pose does not match the skeleton.");
        for (var b = 0; b < built.Length; b++)
            if (!(Vector3.Distance(built[b].Position, drawn[b].Position) <= SamePlace && Largest(built[b].Scale - drawn[b].Scale) <= SameSize &&
                  Angle(Quaternion.Inverse(Quaternion.Normalize(built[b].Rotation)) * Quaternion.Normalize(drawn[b].Rotation)) <= SameTurn))
                return new DrawnPose(skeleton, built, drawn, gazed);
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

    /// <summary><paramref name="drawn"/>, <see cref="Of"/> a pose, brought up to <paramref name="model"/> at <paramref name="bones"/>, parents before their children.</summary>
    public void Refresh(ReadOnlySpan<MotionTransform> model, MotionTransform[] drawn, ReadOnlySpan<int> bones)
    {
        foreach (var b in bones)
            Place(b, model, drawn);
    }

    /// <summary><paramref name="bone"/> of <paramref name="model"/> where and as it is drawn.</summary>
    public MotionTransform At(ReadOnlySpan<MotionTransform> model, int bone)
    {
        Span<MotionTransform> drawn = model.Length <= 512 ? stackalloc MotionTransform[model.Length] : new MotionTransform[model.Length];
        PlaceWithParents(bone, model, drawn);
        return drawn[bone];
    }

    /// <summary>How many times as large as at rest the skin on <paramref name="bone"/> is drawn, along its own axes.</summary>
    public Vector3 Size(int bone) => size[bone];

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

    // ---- A limb swung whole ----

    /// <summary>
    /// The way, through <paramref name="root"/> as built, about which a limb turned whole moves <paramref name="end"/> least where it is drawn: from the
    /// root to the end as built when nothing on the limb is handed on. The end then stays exactly, unless the limb hands on an uneven scale together
    /// with a turn, a shift or another scale.
    /// </summary>
    public Vector3 Line(ReadOnlySpan<MotionTransform> model, int root, int end)
    {
        var (way, built, posed, drawn) = (model[end].Position - model[root].Position, model.ToArray(), model.ToArray(), new MotionTransform[model.Length]);
        PlaceWithParents(end, model, drawn);
        // How far the limb's turn about each axis takes the end.
        Vector3 Moves(Vector3 axis) => Swung(end, root, Quaternion.CreateFromAxisAngle(axis, Swing), built, posed, drawn) -
            Swung(end, root, Quaternion.CreateFromAxisAngle(axis, -Swing), built, posed, drawn);
        var (x, y, z) = (Moves(Vector3.UnitX), Moves(Vector3.UnitY), Moves(Vector3.UnitZ));
        // The axis with the smallest of their squares, by inverse iteration from the way.
        var (a, b, c) = (new Vector3(Vector3.Dot(x, x), Vector3.Dot(x, y), Vector3.Dot(x, z)), new Vector3(Vector3.Dot(x, y), Vector3.Dot(y, y), Vector3.Dot(y, z)),
            new Vector3(Vector3.Dot(x, z), Vector3.Dot(y, z), Vector3.Dot(z, z)));
        var (u, v, w) = (Vector3.Cross(b, c), Vector3.Cross(c, a), Vector3.Cross(a, b));
        var line = Vector3.Normalize(way);
        for (var i = 0; i < 8; i++)
            line = Vector3.Normalize(new Vector3(Vector3.Dot(u, line), Vector3.Dot(v, line), Vector3.Dot(w, line)));
        return float.IsFinite(line.X) ? line * way.Length() : way;
    }

    /// <summary>Where a limb's bone is drawn, but for its own change, when the limb is turned by <paramref name="by"/> about its root.</summary>
    private Vector3 Swung(int bone, int root, Quaternion by, MotionTransform[] built, MotionTransform[] posed, MotionTransform[] drawn)
    {
        if (bone != root)
            Swung(Parent(bone), root, by, built, posed, drawn);
        var at = built[root].Position;
        posed[bone] = new MotionTransform(at + Vector3.Transform(built[bone].Position - at, by), Quaternion.Normalize(by * built[bone].Rotation), built[bone].Scale);
        var before = Before(bone, posed, drawn, out _, out _);
        Place(bone, posed, drawn);
        return before;
    }

    /// <summary>The turn <paramref name="bone"/> is given from above in <paramref name="model"/>, made on the left of its built one.</summary>
    public Quaternion Given(ReadOnlySpan<MotionTransform> model, int bone)
    {
        Span<MotionTransform> drawn = model.Length <= 512 ? stackalloc MotionTransform[model.Length] : new MotionTransform[model.Length];
        if (Parent(bone) is var parent and >= 0)
            PlaceWithParents(parent, model, drawn);
        Before(bone, model, drawn, out var turned, out _);
        return Quaternion.Normalize(turned * Quaternion.Inverse(Quaternion.Normalize(model[bone].Rotation)));
    }

    // ---- Customize+'s way ----

    private void PlaceWithParents(int bone, ReadOnlySpan<MotionTransform> model, Span<MotionTransform> drawn)
    {
        if (Parent(bone) is var parent and >= 0)
            PlaceWithParents(parent, model, drawn);
        Place(bone, model, drawn);
    }

    private void Place(int bone, ReadOnlySpan<MotionTransform> model, Span<MotionTransform> drawn)
    {
        var before = Before(bone, model, drawn, out var turned, out _);
        var rotation = Quaternion.Normalize(turned * turn[bone]);
        drawn[bone] = new MotionTransform(before + Vector3.Transform(shift[bone], rotation), rotation, model[bone].Scale);
    }

    /// <summary>Where, how turned and how large a bone would be drawn without its own change, its parent being drawn already.</summary>
    private Vector3 Before(int bone, ReadOnlySpan<MotionTransform> model, ReadOnlySpan<MotionTransform> drawn, out Quaternion rotation, out Vector3 spread)
    {
        (rotation, spread) = (Quaternion.Normalize(model[bone].Rotation), begun[bone]);
        if (gaze != null)
            rotation = Quaternion.Normalize(gaze[bone] * rotation);
        var parent = Parent(bone);
        if (parent < 0)
            return model[bone].Position;
        var way = model[bone].Position - model[parent].Position;
        if (gaze != null)
            way = Vector3.Transform(way, gaze[parent]);
        if (Parent(parent) is var above and >= 0)
            Above(giver[above], drawn, ref way, ref rotation, ref spread);
        var moved = Vector3.Transform(shift[parent], drawn[parent].Rotation);
        if (!gives[parent])
            return drawn[parent].Position + way - moved;
        // Measured from the parent's new place, and moved on by as much as the parent was.
        way -= moved;
        if (giver[parent] == parent)
            By(parent, drawn, ref way, ref rotation, ref spread);
        return drawn[parent].Position + way + moved;
    }

    /// <summary>What <paramref name="from"/> and all above it hand on to a bone below, the topmost first.</summary>
    private void Above(int from, ReadOnlySpan<MotionTransform> drawn, ref Vector3 way, ref Quaternion rotation, ref Vector3 spread)
    {
        if (from < 0)
            return;
        if (Parent(from) is var parent and >= 0)
            Above(giver[parent], drawn, ref way, ref rotation, ref spread);
        By(from, drawn, ref way, ref rotation, ref spread);
    }

    /// <summary>One bone's scale along the character's axes, then its turn.</summary>
    private void By(int from, ReadOnlySpan<MotionTransform> drawn, ref Vector3 way, ref Quaternion rotation, ref Vector3 spread)
    {
        way = scale[from] * way;
        if (scale[from] == new Vector3(scale[from].X))
            spread *= scale[from].X;
        else
            Stretch(scale[from], ref rotation, ref spread);
        if (turns[from])
        {
            var by = Turn(from, drawn);
            (way, rotation) = (Vector3.Transform(way, by), Quaternion.Normalize(by * rotation));
        }
    }

    /// <summary>A bone's turn about itself, seen in the character's axes.</summary>
    private Quaternion Turn(int bone, ReadOnlySpan<MotionTransform> drawn) =>
        Quaternion.Normalize(drawn[bone].Rotation * turn[bone] * Quaternion.Inverse(drawn[bone].Rotation));

    /// <summary>
    /// A turned and scaled bone stretched along the character's axes, as Havok keeps it: the nearest turn and how much its own axes are stretched, the
    /// shear dropped. An evenly scaled bone keeps its turn.
    /// </summary>
    private static void Stretch(Vector3 by, ref Quaternion rotation, ref Vector3 spread)
    {
        var m = Matrix4x4.CreateFromQuaternion(rotation);
        var (x, y, z) = (new Vector3(m.M11, m.M12, m.M13), new Vector3(m.M21, m.M22, m.M23), new Vector3(m.M31, m.M32, m.M33));
        var (a, b, c) = (spread.X * by * x, spread.Y * by * y, spread.Z * by * z);
        if (Largest(spread - new Vector3(spread.X)) > 1e-5f)
        {
            // The polar decomposition by Newton's steps: the mean of the matrix and its inverse transposed.
            (x, y, z) = (a, b, c);
            for (var i = 0; i < 12; i++)
            {
                var volume = Vector3.Dot(x, Vector3.Cross(y, z));
                if (!(MathF.Abs(volume) > 1e-9f))
                    return;
                var (u, v, w) = ((x + Vector3.Cross(y, z) / volume) / 2, (y + Vector3.Cross(z, x) / volume) / 2, (z + Vector3.Cross(x, y) / volume) / 2);
                var change = Vector3.DistanceSquared(u, x) + Vector3.DistanceSquared(v, y) + Vector3.DistanceSquared(w, z);
                (x, y, z) = (u, v, w);
                if (change < 1e-11f)
                    break;
            }
            rotation = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(new Matrix4x4(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, 0, 0, 0, 1)));
        }
        spread = new Vector3(Vector3.Dot(a, x), Vector3.Dot(b, y), Vector3.Dot(c, z));
    }

    private static float Angle(Quaternion turn) => 2 * MathF.Atan2(new Vector3(turn.X, turn.Y, turn.Z).Length(), MathF.Abs(turn.W));

    private static float Largest(Vector3 value) => MathF.Max(MathF.Abs(value.X), MathF.Max(MathF.Abs(value.Y), MathF.Abs(value.Z)));

    private static Vector3 Share(Vector3 value, Vector3 of) => new(
        MathF.Abs(of.X) < 1e-6f ? 1 : value.X / of.X,
        MathF.Abs(of.Y) < 1e-6f ? 1 : value.Y / of.Y,
        MathF.Abs(of.Z) < 1e-6f ? 1 : value.Z / of.Z);
}
