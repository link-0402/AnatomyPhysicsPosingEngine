using System.Numerics;

namespace Ape.Posing;

/// <summary>What an elbow's drag keeps from one frame to the next: where it was aimed, how far it has swung and which limit stopped it. One per drag, used by one thread.</summary>
public sealed class ElbowDragState
{
    internal Vector3? Aim { get; set; }

    /// <summary>The limit an aim past the elbow's room has it at: -1 the inward one, 1 the outward, 0 none.</summary>
    internal int Stopped { get; set; }

    /// <summary>The swing the last solve gave, in degrees outward from where the drag began.</summary>
    public float Swing { get; internal set; }
}

/// <summary>How far an elbow may swing from where it is, in degrees: inward (0 or less) and outward (0 or more).</summary>
public readonly record struct ElbowRoom(float In, float Out)
{
    /// <summary>As much of <paramref name="swing"/> as there is room for.</summary>
    public float Within(float swing) => Math.Clamp(ElbowSolver.Wrap(swing), In, Out);
}

/// <summary>An arm with its elbow swung and its helper bones' turns with it, model space.</summary>
public readonly record struct SwungArm(ArmTurns Arm, Quaternion ShoulderHelper, Quaternion WristHelper);

/// <summary>
/// An arm dragged at its elbow or forearm: the hand keeps its place and its turn. With shoulder, wrist and both lengths fixed the elbow can only go
/// round the line between shoulder and wrist, so a drag is one angle, the swing. It goes as far as the shoulder and the wrist stay inside
/// <see cref="ArmLimits.Keep"/>; an arm the pose has past that already may stay so, but gets no further out. On a nearly straight arm the circle is
/// small and the elbow hardly moves. Pure.
/// </summary>
public static partial class ElbowSolver
{
    /// <summary>How much farther than the aim the elbow goes at most: pi, what it takes for one step from the start to always arrive.</summary>
    public const float Pace = MathF.PI;
    /// <summary>The radius the pace is reckoned with at least, in metres: on a straighter arm a hair's drag would turn the arm half round.</summary>
    public const float LeastRadius = .02f;
    /// <summary>How fast a swing that is followed goes round, degrees a second: its room can jump on a body that moves.</summary>
    public const float SwingPace = 360;

    // The steps the room is looked for in, and how exactly its edge is found, degrees.
    private const float Step = 3, Edge = .05f;
    // The most the upper arm's roll changes for its helper, per degree of swing: only an arm turned nearly opposite to its rest has more.
    private const float MostRoll = 3;
    // How far an elbow cut off from its room gives way before it goes back to it, degrees.
    private const float Give = 15;
    // Float noise in a strain.
    private const float Noise = 1e-4f;
    private const float Tiny = 1e-4f;

    /// <summary>
    /// How far the elbow may swing from where <paramref name="start"/> has it: the unbroken stretch round the start, half a turn either way at most.
    /// </summary>
    public static ElbowRoom Room(ArmBones arm, in ArmTurns start)
    {
        var from = ArmLimits.Keep(arm.Angles(start));
        var most = new Vector2(MathF.Max(1, from.Shoulder), MathF.Max(1, from.Wrist)) + new Vector2(Noise);
        return new(-Reach(arm, start, most, -1), Reach(arm, start, most, 1));
    }

    private static float Reach(ArmBones arm, in ArmTurns start, Vector2 most, int way)
    {
        for (var far = Step; far <= 180; far += Step)
        {
            if (Fits(arm, start, most, way * far))
                continue;
            var (inside, outside) = (far - Step, far);
            while (outside - inside > Edge)
            {
                var middle = (inside + outside) / 2;
                if (Fits(arm, start, most, way * middle))
                    inside = middle;
                else
                    outside = middle;
            }
            return inside;
        }
        return 180;
    }

    /// <summary>
    /// A swing kept on an arm that moves, one frame on: toward <paramref name="asked"/> as far as the arm has room for it, at <see cref="SwingPace"/>.
    /// <paramref name="start"/> is the arm without it in this frame, <paramref name="was"/> what this gave the frame before (null: straight there).
    /// </summary>
    /// <param name="seconds">Since the last frame.</param>
    /// <param name="room">How far the elbow could go now: hold a drag's own value to it.</param>
    public static float Follow(ArmBones arm, in ArmTurns start, float asked, float? was, float seconds, out ElbowRoom room)
    {
        room = Room(arm, start);
        asked = float.IsFinite(asked) ? Wrap(asked) : 0;
        var swing = room.Within(asked);
        if (was is not { } last)
            return swing;
        // Cut off from the start by a narrow place that has just come up, though it is natural where it is or a little nearer: it stays there, or it
        // would wave to and fro on a body that breathes.
        if (last * asked > 0 && MathF.Abs(asked) >= MathF.Abs(last))
            for (var (at, side) = (MathF.Abs(last), MathF.Sign(last)); at > MathF.Abs(swing) && at > MathF.Abs(last) - Give; at -= 1)
                if (Fits(arm, start, new(1.02f), at * side))
                {
                    swing = at * side;
                    room = new(MathF.Min(room.In, swing), MathF.Max(room.Out, swing));
                    break;
                }
        // Through its room, not round the back, which may be shorter; all the way round is open only without any limit.
        var most = seconds > 0 ? SwingPace * MathF.Min(seconds, .1f) : 0;
        var on = room.Out - room.In < 360 ? swing - last : Wrap(swing - last);
        return Wrap(last + Math.Clamp(on, -most, most));
    }

    private static bool Fits(ArmBones arm, in ArmTurns start, Vector2 most, float swing)
    {
        var strain = ArmLimits.Keep(arm.Angles(start.Swung(arm, swing)));
        return strain.Shoulder <= most.X && strain.Wrist <= most.Y;
    }

    /// <summary>
    /// The swing that brings the elbow nearest <paramref name="aim"/> (model space: where the elbow was, moved as the mouse has). It never jumps where the
    /// aim crosses the arm's line: the elbow goes round at <see cref="Pace"/> times the aim's own way at most. Stopped at a limit it stays there until the
    /// aim is back in its room, from either side. An aim back at the start is no swing.
    /// </summary>
    public static float Toward(ArmBones arm, in ArmTurns start, Vector3 aim, ElbowDragState state)
    {
        if (!float.IsFinite(aim.LengthSquared()))
            return state.Swing;
        var (from, to) = (start.Off, start.Across(aim - start.Shoulder));
        var radius = from.Length();
        var way = Vector3.Distance(aim, state.Aim ?? start.Elbow);
        var all = Vector3.Distance(aim, start.Elbow);
        state.Aim = aim;
        if (all == 0 || radius < Tiny)
        {
            state.Stopped = 0;
            return state.Swing = 0;
        }
        var line = Vector3.Normalize(start.Wrist - start.Shoulder);
        var goal = to.Length() < Tiny ? state.Swing
            : MathF.Atan2(Vector3.Dot(Vector3.Cross(from, to), line), Vector3.Dot(from, to)) / ArmRig.Degree * arm.Out;
        var room = Room(arm, start);
        if (goal >= room.In && goal <= room.Out)
            state.Stopped = 0;
        else
        {
            // The limit on the elbow's own way there, however few of the mouse's places on it were seen.
            if (state.Stopped == 0)
                state.Stopped = Wrap(goal - state.Swing) < 0 ? -1 : 1;
            goal = state.Stopped < 0 ? room.In : room.Out;
        }
        var pace = Pace / MathF.Max(radius, LeastRadius) / ArmRig.Degree;
        var swing = state.Swing + Math.Clamp(goal - state.Swing, -pace * way, pace * way);
        return state.Swing = Math.Clamp(swing, -pace * all, pace * all);
    }

    /// <summary>
    /// Drags the elbow of the pose toward <paramref name="aim"/> (<see cref="Toward"/>). <paramref name="local"/> and <paramref name="model"/> are copies of
    /// the pose the drag began with; they change in place and stay in step. The wrist's and the shoulder's helper bones go along as in the game's clips.
    /// Returns the bones whose local turn changed, ascending: none for a drag that hasn't moved, and the pose is then its start to the bit.
    /// </summary>
    public static int[] Drag(PoseRig skeleton, MotionTransform[] local, MotionTransform[] model, ArmBones arm, Vector3 aim, ElbowDragState state)
    {
        var start = ArmTurns.Of(arm, model);
        var swing = Toward(arm, start, aim, state);
        return swing == 0 ? [] : Swing(skeleton, local, model, arm, swing);
    }

    /// <summary>Swings the elbow of the pose outward by <paramref name="swing"/> degrees, as <see cref="Drag"/> does; nothing holds it back.</summary>
    public static int[] Swing(PoseRig skeleton, MotionTransform[] local, MotionTransform[] model, ArmBones arm, float swing)
    {
        var swung = Swung(arm, ArmTurns.Of(arm, model), Quaternion.Normalize(model[arm.Collar].Rotation), Now(arm.ShoulderHelper), Now(arm.WristHelper), swing);
        PinSolver.HoldTurn(skeleton, local, model, arm.Upper, swung.Arm.Upper);
        PinSolver.HoldTurn(skeleton, local, model, arm.Hand, swung.Arm.Hand);
        if (arm.ShoulderHelper >= 0)
            PinSolver.HoldTurn(skeleton, local, model, arm.ShoulderHelper, swung.ShoulderHelper);
        if (arm.WristHelper >= 0)
            PinSolver.HoldTurn(skeleton, local, model, arm.WristHelper, swung.WristHelper);
        return [.. arm.Turned];

        Quaternion Now(int bone) => bone >= 0 ? Quaternion.Normalize(model[bone].Rotation) : Quaternion.Identity;
    }

    /// <summary>
    /// The arm with its elbow swung outward by <paramref name="swing"/> degrees and its helper bones going along, for a program that turns the bones of a
    /// live pose itself: all turns in model space. Nothing holds the swing back; ask <see cref="Room"/> first.
    /// </summary>
    public static SwungArm Swung(ArmBones arm, in ArmTurns start, Quaternion collar, Quaternion shoulderHelper, Quaternion wristHelper, float swing)
    {
        var swung = start.Swung(arm, swing);
        // The upper arm's roll starts anew at a half turn: its change is followed along the swing.
        var (roll, last) = (0f, arm.UpperRoll(collar, start.Upper));
        for (var done = 0f; done < MathF.Abs(swing); done += Step)
        {
            var to = MathF.Min(done + Step, MathF.Abs(swing));
            var next = arm.UpperRoll(collar, start.SwingTurn(arm, to * MathF.Sign(swing)) * start.Upper);
            var most = MostRoll * (to - done) * ArmRig.Degree;
            roll += Math.Clamp(MathF.IEEERemainder(next - last, MathF.Tau), -most, most);
            last = next;
        }
        var shoulder = Quaternion.CreateFromAxisAngle(Vector3.UnitX, roll * ArmBones.ShoulderShare) * Quaternion.Inverse(start.Upper) * shoulderHelper;
        var (was, now) = (Quaternion.Inverse(start.Fore), Quaternion.Inverse(swung.Fore));
        var wrist = MotionMath.HelperTurn(arm.HandAt, was * start.Hand, now * swung.Hand, was * wristHelper);
        return new(swung, Quaternion.Normalize(swung.Upper * shoulder), Quaternion.Normalize(swung.Fore * wrist));
    }

    internal static float Wrap(float degrees) => MathF.IEEERemainder(degrees, 360);
}
