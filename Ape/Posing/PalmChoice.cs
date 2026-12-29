using System.Numerics;

namespace Ape.Posing;

/// <summary>Measured in model metres. Along goes all the way from wrist to middle knuckle.</summary>
public readonly record struct PalmRest(Vector3 Centre, Vector3 Normal, Vector3 Along)
{
    /// <summary>Use the middle knuckle itself for contact there. A missing palm returns default.</summary>
    public static PalmRest From(MotionSide side, Vector3 wrist, Vector3 middle, Vector3 index, Vector3 little, bool knuckle = false)
    {
        var fingers = middle - wrist;
        var n = Vector3.Cross(fingers, index - little);
        if (!(n.LengthSquared() is >= 1e-10f and < float.PositiveInfinity)) return default;
        return new(knuckle ? middle : Vector3.Lerp(wrist, middle, .6f),
            Vector3.Normalize(n) * (side == MotionSide.Left ? 1 : -1), fingers);
    }
}

/// <summary>A palm point in model metres and two unit directions, before undoing any change in how the hand is drawn.</summary>
public readonly record struct PalmContact(Vector3 Point, Vector3 Facing, Vector3 Fingers)
{
    /// <summary>The way out from the grip axis.</summary>
    public Vector3 Radial => -Facing;

    /// <summary>
    /// Lift off an optional support, then undo the drawn hand transform. Only the point's shift
    /// goes on the other body's links. All distances in model metres.
    /// </summary>
    public PalmContact BeforeDrawn(in Matrix4x4 undo, out Vector3 shift,
        (Vector3 Point, float Within, float Thickness)? support = null)
    {
        var at = Point;
        if (support is { } under)
        {
            float apart = Vector3.Distance(under.Point, at);
            if (apart < under.Within) at -= Facing * (under.Thickness * MotionMath.SmoothStep(1 - apart / under.Within));
        }
        var posed = Vector3.Transform(at, undo);
        shift = posed - at;
        // Both are axes of the drawn hand.
        return new(posed, Axis(Facing, undo), Axis(Fingers, undo));

        static Vector3 Axis(Vector3 v, in Matrix4x4 undo)
        {
            var before = Vector3.TransformNormal(v, undo);
            return before.LengthSquared() > 1e-10f ? Vector3.Normalize(before) : v;
        }
    }
}

/// <summary>Follow the reach, or turn the palm toward the axis from above or below.</summary>
public enum GripSide : byte { Free, Over, Under }

/// <summary>
/// A circular grip about a unit Axis with perpendicular axes X and Y, where Y is up.
/// At is on the axis. Outward and Along offset the palm from it against the facing and fingers,
/// in model metres. TiltDegrees slants the fingers toward the thumb.
/// </summary>
public readonly record struct GripArc(Vector3 At, Vector3 Axis, Vector3 X, Vector3 Y,
    float Outward, float Along, float TiltDegrees)
{
    /// <summary>Keep the palm on the approaching side and the same thumb through a free sliding grip.</summary>
    public bool Sliding { get; init; }
}

/// <summary>One grip's turn and thumb transition. Pass a copy for a preview. Reset to default on a new grip.</summary>
public record struct GripTurnHistory
{
    /// <summary>Chosen turn from the side in radians, before easing.</summary>
    public float Turn { get; internal set; }
    /// <summary>Angle shown in the X,Y frame in radians.</summary>
    public float Around { get; internal set; }
    /// <summary>+1 along the axis, -1 against it, zero before the first choice.</summary>
    public int Thumb { get; internal set; }
    /// <summary>The contact shown by the last radial grip.</summary>
    public PalmContact Last { get; internal set; }
    /// <summary>The contact Last is on its way to, before easing round the axis and turning the thumb over.</summary>
    public PalmContact Settled { get; internal set; }
    internal bool Known;
    internal int AroundThumb;
    internal GripSide Side;
    internal float? WrongFor, TurningFor;
    internal PalmContact Start;
}

/// <summary>One placement from the same starting arm as every other trial. The angle is in radians.</summary>
public interface IPalmTrials
{
    /// <summary>Try a turn without committing any arm history.</summary>
    PalmPlacement At(float radians);
}

/// <summary>
/// Arm, collar and clearance inputs shared by a grip's trials. Positions and distances are model
/// metres. Supply the original body links and drawn hand rotation as for <see cref="ArmPlacer.Place"/>.
/// </summary>
public readonly ref struct GripPlacement(ArmBones bones, ArmTurns start, Quaternion collar, PalmRest palm,
    Vector3 pivot, CollarRule rule, ReadOnlySpan<BodyLink> links, int actor, Quaternion drawnHand)
{
    internal readonly ArmBones Bones = bones;
    internal readonly ArmTurns Start = start;
    internal readonly ArmHang Hang = new(start.Chest, collar, start.Shoulder,
        Vector3.Distance(start.Shoulder, start.Elbow), Vector3.Distance(start.Elbow, start.Wrist));
    internal readonly PalmRest Palm = palm;
    internal readonly Vector3 Pivot = pivot;
    internal readonly CollarRule Rule = rule;
    internal readonly ReadOnlySpan<BodyLink> Links = links;
    internal readonly int Actor = actor;
    internal readonly Quaternion DrawnHand = drawnHand;

    /// <summary>Extra collar turn allowed to clear an obstacle, in degrees.</summary>
    public float CollarDegrees { get; init; }
    /// <summary>Outward swing on top of the elbow direction, in degrees.</summary>
    public float SwingDegrees { get; init; }
    /// <summary>Initial bend in model axes if held steady. Otherwise follow the arm and drop by ElbowDrop.</summary>
    public Vector3? Steady { get; init; }
    /// <summary>Share of the bend radius to drop along the collar rule's down direction.</summary>
    public float ElbowDrop { get; init; }
    /// <summary>Preferred elbow direction in model axes. Zero keeps the initial bend.</summary>
    public Vector3 Preferred { get; init; }
    /// <summary>Signed turn about the reach after choosing the elbow direction, in degrees.</summary>
    public float ElbowDegrees { get; init; }
    /// <summary>Inverse of the drawn hand change, in model space.</summary>
    public Matrix4x4 Undo { get; init; } = Matrix4x4.Identity;
    /// <summary>Optional supporting point, reach of the lift and maximum lift, in model metres.</summary>
    public (Vector3 Point, float Within, float Thickness)? Support { get; init; }
    /// <summary>Disjoint storage for all links when Undo shifts another body's links.</summary>
    public Span<BodyLink> Scratch { get; init; }
    /// <summary>Allow hand and forearm contact with this body inside the given radius in metres.</summary>
    public (Part Part, float Radius)? Held { get; init; }
    /// <summary>Leave the opposite arm out while it awaits placement.</summary>
    public bool OtherPending { get; init; }
}

/// <summary>
/// Optional storage for one grip's last full search. Prepare off the posing thread with room
/// for all links. Use a separate search for a preview, or omit it there.
/// </summary>
public sealed class GripSearch(int capacity)
{
    private const float Angle = 2 * ArmRig.Degree;
    private readonly BodyLink[] saved = new BodyLink[capacity];
    private int count = -1;
    private ArmBones? bones;
    private ArmHang hang;
    private PalmGoal goal;
    private Quaternion hand;
    private Vector3 origin, axis, pivot;
    private float toward, collar;
    private int actor, thumb;
    private GripSide side;
    private (Part Part, float Radius)? held;
    private bool pending;

    /// <summary>Force the next request to search again.</summary>
    public void Reset() => count = -1;

    internal static bool SameTurn(float a, float b) => MathF.Abs(a - b) < Angle;

    // Compare with the last search, so many small changes still add up.
    internal bool Keep(in GripPlacement arm, in GripArc arc, GripSide from, int sign, float turn,
        in ArmHang moved, in PalmGoal aimed, ReadOnlySpan<BodyLink> links)
    {
        const float shift = .005f;
        static bool Near(Vector3 a, Vector3 b) => Vector3.DistanceSquared(a, b) < shift * shift;
        static bool Alike(Vector3 a, Vector3 b) => Vector3.Dot(a, b) > MathF.Cos(Angle);
        static bool Close(Quaternion a, Quaternion b) => MathF.Abs(Quaternion.Dot(a, b)) > MathF.Cos(Angle / 2);

        bool same = count == links.Length && arm.Bones == bones && side == from && thumb == sign &&
            Near(origin, arc.At) && Alike(axis, arc.Axis) && SameTurn(toward, turn) &&
            Near(pivot, arm.Pivot) && Near(hang.Shoulder, moved.Shoulder) &&
            Close(hang.Chest, moved.Chest) && Close(hang.Collar, moved.Collar) &&
            Near(goal.Point, aimed.Point) && Near(goal.InHand, aimed.InHand) && Close(goal.Hand, aimed.Hand) &&
            Alike(goal.Elbow, aimed.Elbow) && MathF.Abs(goal.Swing - aimed.Swing) < 2 &&
            actor == arm.Actor && held == arm.Held && pending == arm.OtherPending &&
            collar == arm.CollarDegrees && Close(hand, arm.DrawnHand);
        for (int i = 0; same && i < count; i++)
        {
            var (a, b) = (saved[i].Shape, links[i].Shape);
            same = saved[i].Part == links[i].Part && Near(a.A, b.A) && Near(a.B, b.B) &&
                MathF.Abs(a.RadiusA - b.RadiusA) < shift && MathF.Abs(a.RadiusB - b.RadiusB) < shift;
        }
        if (same) return true;
        (bones, hang, goal, pivot, hand) = (arm.Bones, moved, aimed, arm.Pivot, arm.DrawnHand);
        (origin, axis, side, thumb, toward) = (arc.At, arc.Axis, from, sign, turn);
        (actor, held, pending, collar) = (arm.Actor, arm.Held, arm.OtherPending, arm.CollarDegrees);
        count = links.Length <= saved.Length ? links.Length : -1;
        if (count >= 0) links.CopyTo(saved);
        return false;
    }
}

public static partial class ArmPlacer
{
    /// <summary>
    /// Aim a measured palm or knuckle at a point in model metres. Centre, normal and along come
    /// from the starting hand. Swing is positive outward as in PalmGoal. Set Elbow after calling
    /// <see cref="Wrist"/>. An invalid frame returns default.
    /// </summary>
    public static PalmGoal Palm(in ArmTurns arm, Vector3 centre, Vector3 normal, Vector3 along, Vector3 target,
        Vector3 facing, Vector3 fingers, float swingDegrees)
    {
        if (!ValidTurn(arm.Hand) || !(normal.LengthSquared() > 0 && facing.LengthSquared() > 0 && along.LengthSquared() > 0) ||
            !float.IsFinite(arm.Wrist.LengthSquared() + centre.LengthSquared() + normal.LengthSquared() + along.LengthSquared() +
                target.LengthSquared() + facing.LengthSquared() + fingers.LengthSquared() + MathF.Abs(swingDegrees))) return default;
        var local = Vector3.Transform(centre - arm.Wrist, Quaternion.Inverse(arm.Hand));
        var by = PalmTurn(along, normal, fingers, facing);
        return new(target, Quaternion.Normalize(by * arm.Hand), local, default, swingDegrees);
    }

    private static Quaternion PalmTurn(Vector3 from, Vector3 normal, Vector3 fingers, Vector3 facing)
    {
        static Matrix4x4 Basis(Vector3 f, Vector3 n)
        {
            HandSeat.Frame(n, f, out var x, out var y, out var across);
            if ((f - y * Vector3.Dot(f, y)).LengthSquared() <= 1e-10f)
            {
                x = TwoBone.Unit(Vector3.Cross(y, Vector3.UnitX), Vector3.UnitY);
                across = Vector3.Cross(y, x);
            }
            return new(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, -across.X, -across.Y, -across.Z, 0, 0, 0, 0, 1);
        }
        var turn = Matrix4x4.Transpose(Basis(from, normal)) * Basis(fingers, facing);
        return Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(turn));
    }

    /// <summary>Where the desired fingers nearly follow the facing, use the reach across the palm to avoid a flip.</summary>
    public static Vector3 FingersAcrossPalm(Vector3 fingers, Vector3 facing, Vector3 point, Vector3 shoulder)
    {
        var flat = fingers - facing * Vector3.Dot(fingers, facing);
        float sure = Math.Clamp(flat.Length() / .5f, 0, 1);
        if (sure >= 1 || Across(point - shoulder, facing) is not { } reach) return fingers;
        var meant = flat.LengthSquared() > 1e-8f ? Vector3.Normalize(flat) : reach;
        var axis = Vector3.Normalize(facing);
        float angle = Round(reach, meant, axis);
        return TwoBone.Unit(Vector3.Transform(reach, Quaternion.CreateFromAxisAngle(axis, angle * sure)), fingers);
    }

    /// <summary>Carry a radial frame from its rest axis to the current unit axis, including through vertical.</summary>
    public static (Vector3 X, Vector3 Y) GripFrame(Vector3 restAxis, Vector3 up, Vector3 axis)
    {
        if (!(axis.LengthSquared() is > 1e-10f and < float.PositiveInfinity)) return default;
        restAxis = TwoBone.Unit(restAxis, Vector3.UnitZ);
        var initial = Vector3.Cross(up, restAxis);
        if (initial.LengthSquared() <= 1e-10f)
            initial = Vector3.Cross(MathF.Abs(restAxis.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ, restAxis);
        initial = Vector3.Normalize(initial);
        var x = TwoBone.Unit(Vector3.Transform(initial, TowardHand(restAxis, axis)), initial);
        x = TwoBone.Unit(x - axis * Vector3.Dot(x, axis), initial);
        return (x, Vector3.Cross(axis, x));
    }

    /// <summary>
    /// Choose a signed turn from a fixed starting direction, in radians. Returns the angle eased
    /// over seconds. History.Turn holds the choice before easing. Changing thumb sign starts afresh.
    /// </summary>
    public static float GripTurn<T>(in T trials, float requested, int thumb, float seconds, ref GripTurnHistory history)
        where T : struct, IPalmTrials, allows ref struct
    {
        if (!float.IsFinite(requested) || !float.IsFinite(seconds)) return float.NaN;
        float? before = history.Known && history.AroundThumb == thumb ? history.Turn : null;
        history.Turn = ChooseTurn(trials, requested, before);
        history.Thumb = thumb;
        return EaseAround(history.Turn, thumb, seconds, ref history);
    }

    private static float ChooseTurn<T>(in T trials, float toward, float? previous) where T : struct, IPalmTrials, allows ref struct
    {
        static bool Fits(in PalmPlacement p, bool keeping) => p.Pose.Found && p.Miss <= MissMargin &&
            p.TurnMiss <= TurnMargin && p.Depth <= Touch && (keeping ? p.Pose.Strain.Most : p.Take.Most) <= 1;

        if (MathF.Abs(toward) < 1e-4f) return toward;
        float before = previous ?? 0;
        var full = trials.At(toward);
        if (Fits(full, previous.HasValue && GripSearch.SameTurn(before, toward))) return toward;

        // Even when nothing fits, a sway shouldn't start the choice over from the side.
        var kept = before == toward ? full : trials.At(before);
        float start = before * toward > 0 && MathF.Abs(before) < MathF.Abs(toward) && Fits(kept, true) ? before : 0;
        var best = kept;
        float pick = before, far = toward;
        if (Prefer(best, full)) (best, pick) = (full, toward);
        for (int i = 7; i >= 0; i--)
        {
            float turn = start + (toward - start) * i / 8;
            var tried = turn == before ? kept : trials.At(turn);
            if (Fits(tried, i == 0 && start != 0))
            {
                for (int j = 0; j < 4; j++)
                {
                    float half = (turn + far) * .5f;
                    if (Fits(trials.At(half), false)) turn = half;
                    else far = half;
                }
                return turn;
            }
            if (Prefer(best, tried)) (best, pick) = (tried, turn);
            far = turn;
        }
        return pick;
    }

    private static float EaseAround(float want, int thumb, float seconds, ref GripTurnHistory history)
    {
        // The thumb transition already takes the palm around. Don't add a second, slower turn.
        if (!history.Known || thumb != 0 && history.AroundThumb != thumb) history.Around = want;
        else
        {
            float dt = Math.Clamp(seconds, 0, .1f);
            float step = GripAngle(want - history.Around) * (1 - MathF.Exp(-dt * 6));
            history.Around += Math.Clamp(step, -2.5f * dt, 2.5f * dt);
        }
        history.Known = true;
        if (thumb != 0) history.AroundThumb = thumb;
        return history.Around;
    }

    private static float GripAngle(float angle)
    {
        angle %= MathF.Tau;
        if (angle > MathF.PI) angle -= MathF.Tau;
        if (angle < -MathF.PI) angle += MathF.Tau;
        return angle;
    }

    /// <summary>
    /// Choose a palm around an axis. Thumb is +1 along it, -1 against it or 0 for automatic choice.
    /// Over and Under with a placement search the requested arc with a fixed thumb. Without a
    /// placement they turn at most 45 degrees from the side. Advance once per frame, in seconds.
    /// A missing reach or invalid input returns default without changing the grip.
    /// </summary>
    public static PalmContact Grip(in GripArc arc, Vector3 shoulder, MotionSide side, GripSide from, int thumb,
        float seconds, ref GripTurnHistory history, in GripPlacement placement = default, GripSearch? search = null)
    {
        var reach = arc.At - shoulder;
        bool directed = from != GripSide.Free && placement.Bones != null;
        if (!(reach.LengthSquared() >= 1e-8f && arc.Axis.LengthSquared() > 0 && arc.X.LengthSquared() > 0 && arc.Y.LengthSquared() > 0) ||
            !float.IsFinite(reach.LengthSquared() + arc.Axis.LengthSquared() + arc.X.LengthSquared() + arc.Y.LengthSquared() +
                MathF.Abs(arc.TiltDegrees) + MathF.Abs(arc.Outward) + MathF.Abs(arc.Along) + MathF.Abs(seconds)) ||
            thumb is < -1 or > 1 || directed && (thumb == 0 || placement.Bones?.Left != (side == MotionSide.Left) || !Ready(placement)))
            return default;

        var way = Vector3.Normalize(reach);
        float axial = Vector3.Dot(way, arc.Axis);
        var across = way - arc.Axis * axial;
        var down = TwoBone.Unit(-arc.Y - arc.Axis * Vector3.Dot(-arc.Y, arc.Axis), -arc.Y);
        var hand = TwoBone.Unit(across + down * .2f, down);
        float handed = side == MotionSide.Right ? 1 : -1;
        float slant = Math.Clamp(arc.TiltDegrees + 10 * MathF.Abs(axial), 0, 30) * MathF.PI / 180;
        if (arc.Sliding && from == GripSide.Free)
        {
            // Following the reach with the fingers alone puts the palm a quarter turn away,
            // sometimes across the tube. Favour the near side with the palm as well. When
            // looking nearly down the axis, the arm's own side resolves the ambiguity.
            var near = -across - handed * MathF.Abs(axial) * Vector3.UnitX;
            var tangent = Vector3.Cross(arc.Axis * handed, near);
            if (thumb == 0) thumb = history.Thumb != 0 ? history.Thumb : Vector3.Dot(tangent, way) + axial * MathF.Sin(slant) >= 0 ? 1 : -1;
            hand = TwoBone.Unit(tangent * thumb + across, hand);
        }
        float start = MathF.Atan2(Vector3.Dot(hand, arc.Y), Vector3.Dot(hand, arc.X));
        float want = start;
        int sign = 0;
        if (!directed || !history.Known) search?.Reset();
        if (from != GripSide.Free)
        {
            sign = directed ? thumb : history.Thumb != 0 ? history.Thumb : 1;
            float? before = null;
            if (history.Known)
            {
                if (!directed) before = GripAngle(history.Around - start);
                else if (history.AroundThumb == sign && history.Side == from) before = history.Turn;
            }
            float acrossSign = handed * sign * (from == GripSide.Over ? -1 : 1);
            float toward = GripAngle((acrossSign > 0 ? 0 : MathF.PI) - start);
            // Near a half turn, keep going the same way through a sway.
            if (MathF.Abs(toward) > 120 * MathF.PI / 180 && before is { } last && MathF.Abs(last) > 1e-3f &&
                MathF.Sign(last) != MathF.Sign(toward)) toward -= MathF.Tau * MathF.Sign(toward);

            if (directed)
            {
                var trials = new ArcTrials(placement, arc, start, sign, handed, slant);
                bool keep = false;
                if (MathF.Abs(toward) < 1e-4f) search?.Reset();
                else if (search != null)
                {
                    var full = trials.Aim(toward);
                    keep = search.Keep(placement, arc, from, sign, toward, full.Hang, full.Goal, GripLinks(placement, full.Shift));
                }
                toward = keep && before.HasValue ? before.Value : ChooseTurn(trials, toward, before);
                want += toward;
            }
            else want += Math.Clamp(toward, -MathF.PI / 4, MathF.PI / 4);
            history.Turn = directed ? toward : 0;
        }
        else history.Turn = 0;
        history.Side = from;
        float around = EaseAround(want, sign, seconds, ref history);
        hand = RoundGrip(arc, around, hand);
        seconds = MathF.Max(0, seconds);
        PickThumb(arc.Axis, hand, handed, way.Y, axial, thumb, seconds, ref history);
        var contact = GripContact(arc, hand, history.Thumb, handed, slant);
        history.Settled = GripContact(arc, RoundGrip(arc, want, hand), history.Thumb, handed, slant);
        if (history.TurningFor is { } elapsed)
        {
            float t = elapsed / .35f;
            if (t >= 1) history.TurningFor = null;
            else
            {
                var old = history.Start;
                var turn = PalmTurn(old.Fingers, old.Facing, contact.Fingers, contact.Facing);
                var part = Quaternion.Slerp(Quaternion.Identity, turn, MotionMath.SmoothStep(t));
                var face = TwoBone.Unit(Vector3.Transform(old.Facing, part), contact.Facing);
                var fingers = TwoBone.Unit(Vector3.Transform(old.Fingers, part), contact.Fingers);
                contact = new(arc.At - face * arc.Outward - fingers * arc.Along, face, fingers);
            }
        }
        return history.Last = contact;
    }

    private static void PickThumb(Vector3 axis, Vector3 hand, float handed, float height, float axial,
        int thumb, float seconds, ref GripTurnHistory history)
    {
        history.TurningFor += seconds;
        if (thumb == 0)
        {
            var sideways = Vector3.UnitX - axis * Vector3.Dot(Vector3.UnitX, axis);
            float lean = height > -.6f && sideways.Length() > .5f
                ? Vector3.Dot(Vector3.Cross(axis * handed, hand), Vector3.Normalize(sideways)) * handed : 0;
            if (history.Thumb == 0) thumb = MathF.Abs(lean) > .2f ? MathF.Sign(lean) : axial >= -.1f ? 1 : -1;
            else if (MathF.Abs(lean) > .4f && MathF.Sign(lean) != history.Thumb)
            {
                history.WrongFor = history.WrongFor.HasValue ? history.WrongFor.Value + seconds : 0;
                if (history.WrongFor <= .4f) return;
                thumb = MathF.Sign(lean);
            }
            else thumb = history.Thumb;
        }
        history.WrongFor = null;
        if (thumb == history.Thumb) return;
        if (history.Last.Facing != default)
        {
            history.Start = history.Last;
            history.TurningFor = 0;
        }
        history.Thumb = thumb;
    }

    private static Vector3 RoundGrip(in GripArc arc, float angle, Vector3 fallback) =>
        TwoBone.Unit(arc.X * MathF.Cos(angle) + arc.Y * MathF.Sin(angle), fallback);

    private static PalmContact GripContact(in GripArc arc, Vector3 hand, int sign, float handed, float slant)
    {
        var thumb = arc.Axis * sign;
        var face = TwoBone.Unit(Vector3.Cross(thumb * handed, hand), arc.X);
        var fingers = TwoBone.Unit(hand * MathF.Cos(slant) + thumb * MathF.Sin(slant), hand);
        return new(arc.At - face * arc.Outward - fingers * arc.Along, face, fingers);
    }

    private readonly ref struct ArcTrials(GripPlacement placement, GripArc arc, float start, int sign, float handed, float slant) : IPalmTrials
    {
        private readonly GripPlacement arm = placement;

        internal GripAim Aim(float radians)
        {
            var hand = RoundGrip(arc, start + radians, arc.X);
            return AimGrip(arm, GripContact(arc, hand, sign, handed, slant), Quaternion.Identity, 1);
        }

        public PalmPlacement At(float radians) => PlaceAim(arm, Aim(radians), default, 0, out _);
    }

    private readonly record struct GripAim(ArmHang Hang, PalmGoal Goal, Quaternion Follow, Vector3 Shift);

    private static GripAim AimGrip(in GripPlacement arm, in PalmContact contact, Quaternion previousFollow, float blend)
    {
        var posed = contact.BeforeDrawn(arm.Undo, out var shift, arm.Support);
        var goal = Palm(arm.Start, arm.Palm.Centre, arm.Palm.Normal, arm.Palm.Along,
            posed.Point, posed.Facing, posed.Fingers, arm.SwingDegrees);
        var delta = Follow(arm.Hang, arm.Pivot, goal.Point, arm.Rule, previousFollow, blend);
        var moved = Turn(arm.Hang, arm.Pivot, delta);
        // Turning the hand moves the wrist too. Each trial needs its own elbow.
        var line = TwoBone.Unit(Wrist(goal) - moved.Shoulder, -Vector3.UnitY);
        var bend = arm.Steady ?? Vector3.Transform(arm.Start.Elbow - arm.Start.Shoulder, delta);
        bend -= line * Vector3.Dot(bend, line);
        if (!arm.Steady.HasValue)
        {
            bend -= arm.Rule.Up * arm.ElbowDrop * MathF.Max(bend.Length(), .05f);
            bend -= line * Vector3.Dot(bend, line);
        }
        var pole = TwoBone.Unit(bend, TwoBone.Unit(Vector3.Cross(line, Vector3.UnitX), -arm.Rule.Up));
        pole = TwoBone.Unit(arm.Preferred - line * Vector3.Dot(arm.Preferred, line), pole);
        if (arm.ElbowDegrees != 0)
            pole = Vector3.Transform(pole, Quaternion.CreateFromAxisAngle(line, arm.ElbowDegrees * MathF.PI / 180));
        return new(moved, goal with { Elbow = pole }, delta, shift);
    }

    private static bool Ready(in GripPlacement arm)
    {
        if (!Usable(arm.Hang, arm.Start.Wrist, arm.Start.Elbow, arm.Start.Hand) || !ValidTurn(arm.DrawnHand) ||
            !(arm.Palm.Normal.LengthSquared() > 0 && arm.Palm.Along.LengthSquared() > 0) ||
            !float.IsFinite(arm.Pivot.LengthSquared() + arm.Palm.Centre.LengthSquared() + arm.Palm.Normal.LengthSquared() +
                arm.Palm.Along.LengthSquared() + arm.Preferred.LengthSquared() + arm.Steady.GetValueOrDefault().LengthSquared() +
                arm.Rule.Up.LengthSquared() + MathF.Abs(arm.ElbowDegrees) + MathF.Abs(arm.ElbowDrop) +
                MathF.Abs(arm.CollarDegrees) + MathF.Abs(arm.SwingDegrees))) return false;
        if (arm.Undo.IsIdentity) return true;
        float det = arm.Undo.GetDeterminant();
        if (det == 0 || !float.IsFinite(det)) return false;
        foreach (var link in arm.Links)
            if (link.Part.Actor != arm.Actor)
                return arm.Scratch.Length >= arm.Links.Length && !arm.Links.Overlaps(arm.Scratch);
        return true;
    }

    private static ReadOnlySpan<BodyLink> GripLinks(in GripPlacement arm, Vector3 shift)
    {
        if (arm.Undo.IsIdentity || shift == default) return arm.Links;
        var moved = arm.Scratch;
        bool copied = false;
        for (int i = 0; i < arm.Links.Length; i++)
        {
            var link = arm.Links[i];
            if (link.Part.Actor == arm.Actor) continue;
            if (!copied) arm.Links.CopyTo(moved);
            copied = true;
            var s = link.Shape;
            moved[i] = link with { Shape = s with { A = s.A + shift, B = s.B + shift } };
        }
        return copied ? moved[..arm.Links.Length] : arm.Links;
    }

    private static PalmPlacement PlaceAim(in GripPlacement arm, in GripAim aim, in ArmPlaceHistory previous,
        float seconds, out ArmPlaceHistory next) =>
        Place(arm.Bones, aim.Hang, aim.Goal, previous, seconds, out next, GripLinks(arm, aim.Shift),
            arm.Actor, arm.DrawnHand, arm.OtherPending, arm.Held is { } held ? (held.Part, aim.Goal.Point, held.Radius) : null,
            collar: (arm.Pivot, arm.CollarDegrees));

    /// <summary>
    /// Place the chosen contact once with the last arm's history. Apply follow about the pivot
    /// before the placement's extra collar turn. Keep next and follow only for a pose shown.
    /// </summary>
    public static PalmPlacement PlaceGrip(in GripPlacement arm, in PalmContact contact, in ArmPlaceHistory previous,
        float seconds, out ArmPlaceHistory next, out Quaternion follow, Quaternion previousFollow = default, float blend = 1)
    {
        next = previous;
        follow = previousFollow;
        if (arm.Bones == null || !Ready(arm) || !float.IsFinite(seconds) || !float.IsFinite(blend)) return default;
        var aim = AimGrip(arm, contact, previousFollow, blend);
        if (aim.Goal.Hand == default) return default;
        var result = PlaceAim(arm, aim, previous, seconds, out next);
        if (result.Pose.Found) follow = aim.Follow;
        return result;
    }
}
