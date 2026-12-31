using System.Numerics;

namespace Ape.Posing;

/// <summary>Where an arm hangs in one frame, model space: the chest's and the collarbone's turn, the shoulder, and the bones' lengths as drawn.</summary>
public readonly record struct ArmHang(Quaternion Chest, Quaternion Collar, Vector3 Shoulder, float Upper, float Fore);

/// <summary>What a placed hand asks for, model space: the wrist's place, the hand's turn, the way the elbow goes by itself, and the user's own swing on top of that (degrees, positive outward).</summary>
/// <param name="Room">Whether <see cref="PlacedArm.Room"/> is wanted. It is only for an elbow somebody drags, and looking for it takes most of the time an arm does:
/// without it an arm that isn't swung is placed the same, to the bit, and says no room.</param>
public readonly record struct ArmAsked(Vector3 Wrist, Quaternion Hand, Vector3 Elbow, float Swing, bool Room = true);

/// <summary>What an arm for a placed hand keeps from one frame to the next. One per arm, used by one thread; a new one, or a reset one, goes straight to what is asked.</summary>
public sealed class ArmPlaceState
{
    internal ArmPlaceHistory History { get; set; }

    public void Reset() => History = default;
}

/// <summary>Start each trial from the same frame. Keep the history of the arm shown, or use default to start anew.</summary>
public record struct ArmPlaceHistory
{
    /// <summary>The way from the shoulder to the wrist and the elbow's way off it before the user's swing, in the chest's frame.</summary>
    internal (Vector3 Way, Vector3 Elbow)? Elbow { get; set; }
    internal float? Swing { get; set; }
    // The extra turn toward the fitted collar, after any turn the caller gave it.
    internal Quaternion Fit { get; set; }
    internal Vector3 FitPivot { get; set; }
    // Only an automatic repair should stay when the arm is just touching.
    internal bool Clearing { get; set; }
    // A search that found no way out: the scene it was for, the collar turn it could use, how deep the arm was, and the seconds since.
    internal (int Key, float Most, float Depth, float Since)? Blocked { get; set; }
    // The wrist and hand requested and the joints actually shown, for pacing a repair.
    internal (Vector3 Wrist, Quaternion Hand) Aim { get; set; }
    internal (Vector3 Shoulder, Vector3 Wrist, Vector3 Elbow, Quaternion Hand) Shown { get; set; }
    /// <summary>The upper arm's roll as the shoulder's helper goes by it, radians: on from the last, not starting anew at a half turn.</summary>
    internal float? Roll { get; set; }
    /// <summary>How the hand was asked to be turned on the forearm, and how it was: its roll and its bend, in radians.</summary>
    internal (Quaternion Asked, Vector3 Shown)? Wrist { get; set; }
    /// <summary>The end of its roll a palm is held for near a half turn: -1 or 1, 0 while it is well short of either.</summary>
    internal int Side { get; set; }
}

/// <summary>
/// An arm for a placed hand: its turns, its helper bones' (model space), the swing it really has, how far that could go from where the elbow goes by itself,
/// and how strained it is (<see cref="ArmLimits.Keep"/>).
/// </summary>
public readonly record struct PlacedArm(ArmTurns Arm, Quaternion ShoulderHelper, Quaternion ElbowHelper, Quaternion WristHelper, float Swing, ElbowRoom Room, ArmStrain Strain)
{
    /// <summary>False where there was no arm to work with: a bone without length, a place or a turn that is none. Nothing else is set then.</summary>
    public bool Found => Arm.Hand != default;
}

/// <summary>
/// The arm for a hand that is put somewhere and turned some way, frame after frame on a moving body: a sign, something held up. It bends like the
/// game's: the elbow is a pure hinge, the hand takes the roll about the forearm, and the helper bones follow. The hand is always placed, its wrist past
/// its range too if it is turned so; what the user swings the elbow on top stops where the shoulder or the wrist would leave theirs. For a hand on
/// skin, which may be refused, use <see cref="ArmSolver"/>. Pure.
/// </summary>
public static partial class ArmPlacer
{
    /// <summary>How far the hand rolls about the forearm and how far the forearm then rolls with it, degrees. The game's own never does; a hand asked further round has to.</summary>
    public const float HandRoll = 98, ForeRoll = 70;
    /// <summary>The most a wrist bends, whatever is asked, degrees.</summary>
    public const float WristBend = 90;
    /// <summary>The most an elbow folds, degrees from straight.</summary>
    public const float Fold = 156;
    /// <summary>How fast an elbow goes round to where it is asked to be, by itself and by the user's swing, degrees a second: either can jump.</summary>
    public const float SwingPace = ElbowSolver.SwingPace;
    /// <summary>How much faster than asked a hand turns where it has to turn over, and the most the upper arm's roll changes for its helper, degrees a second.</summary>
    public const float TurnPace = 720;

    // A roll asked this near a half turn keeps its side, as long as the other side can't have it either.
    private const float RoundBack = 150;
    private const float MostRoll = (HandRoll + ForeRoll) * ArmRig.Degree;
    // How far the shoulder's helper follows the upper arm round before it takes the shorter way.
    private const float MostUpperRoll = 225 * ArmRig.Degree;
    // An elbow asked to go nearly along the arm's line has hardly a way: with less of it than this across the line it goes over to its own.
    private const float ClearWay = .3f;
    // A bone shorter than this is none, metres.
    private const float Tiny = 1e-4f;

    /// <param name="seconds">Since the last frame.</param>
    public static PlacedArm Solve(ArmBones arm, in ArmHang hang, in ArmAsked asked, ArmPlaceState state, float seconds)
    {
        var placed = Trial(arm, hang, asked, state.History, seconds, out var next);
        state.History = next;
        return placed;
    }

    internal static PlacedArm Trial(ArmBones arm, in ArmHang hang, in ArmAsked asked, in ArmPlaceHistory previous, float seconds, out ArmPlaceHistory state,
        bool followTurn = true, int? side = null)
    {
        state = previous;
        if (!Usable(hang, asked.Wrist, asked.Elbow, asked.Hand))
            return default;
        state.Fit = default;
        state.FitPivot = default;
        state.Clearing = false;
        state.Blocked = null;
        seconds = seconds > 0 ? MathF.Min(seconds, .1f) : 0;
        var pace = SwingPace * seconds;
        var (way, far) = Line(hang, asked.Wrist);
        var toward = Toward(arm, hang, way, far, asked.Elbow);
        // On from where it was, taken along with the arm: a way that turns over is gone round to, not jumped to.
        var own = Quaternion.Normalize(hang.Chest);
        if (state.Elbow is { } had)
        {
            var carried = Vector3.Transform(Vector3.Transform(had.Elbow, TwoBone.Between(had.Way, Vector3.Transform(way, Quaternion.Inverse(own)))), own);
            var round = Round(carried, toward, way) / ArmRig.Degree;
            if (MathF.Abs(round) > pace)
                toward = Across(Vector3.Transform(carried, Quaternion.CreateFromAxisAngle(way, MathF.Sign(round) * pace * ArmRig.Degree)), way) ?? toward;
        }
        state.Elbow = (Vector3.Transform(way, Quaternion.Inverse(own)), Vector3.Transform(toward, Quaternion.Inverse(own)));
        var bent = Bent(hang, way, far, toward, asked.Hand);

        // The elbow's room is that of the hand as shown: past a half turn the one asked for would seem to turn further out the nearer it comes.
        var end = side ?? KeptSide(arm, bent, previous.Side);
        state.Side = end;
        var (swing, room) = (0f, default(ElbowRoom));
        if (asked.Room || asked.Swing != 0 || (state.Swing ?? 0) != 0)
            swing = ElbowSolver.Follow(arm, Held(arm, bent, end), asked.Swing, state.Swing, seconds, out room);
        state.Swing = swing;
        if (swing != 0)
            bent = bent.Swung(arm, swing);

        // The hand on the forearm: its roll, kept on the side it was on where that is a toss-up, and its bend, each as far as it goes.
        var hinged = bent.Fore;
        var turned = Quaternion.Normalize(Quaternion.Inverse(hinged) * bent.Hand);
        var free = ArmPose.Wrist(arm.Zero.HandRest, hinged, bent.Hand);
        var wrist = free with { X = HeldRoll(free.X, end) };
        var bend = MathF.Sqrt(wrist.Y * wrist.Y + wrist.Z * wrist.Z);
        if (bend > WristBend * ArmRig.Degree)
            wrist = wrist with { Y = wrist.Y * WristBend * ArmRig.Degree / bend, Z = wrist.Z * WristBend * ArmRig.Degree / bend };
        // Past those ends the nearest turn a wrist has can lie far from the last one: there it goes over at its own pace, not at once.
        if (state.Wrist is { } last)
        {
            var most = TurnPace * seconds * ArmRig.Degree;
            // A paced change of grip already has its share of the frame. Don't add the whole jump again.
            if (followTurn)
                most += 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(turned, last.Asked)), 0, 1)) * 1.5f;
            var (roll, aside) = (wrist.X - last.Shown.X, (wrist - last.Shown) with { X = 0 });
            if (MathF.Abs(roll) > most)
                wrist.X = last.Shown.X + most * MathF.Sign(roll);
            if (aside.Length() > most)
                wrist = last.Shown + aside * (most / aside.Length()) + new Vector3(wrist.X - last.Shown.X, 0, 0);
        }
        state.Wrist = (turned, wrist);
        if (wrist != free)
            bent = bent with { Hand = ArmPose.Jointed(arm.Zero.HandRest, hinged, wrist) };
        var fore = wrist.X - Math.Clamp(wrist.X, -HandRoll * ArmRig.Degree, HandRoll * ArmRig.Degree);
        if (fore != 0)
        {
            bent = bent with { Fore = Quaternion.Normalize(hinged * Quaternion.CreateFromAxisAngle(Vector3.UnitX, fore)) };
            wrist = ArmPose.Wrist(arm.Zero.HandRest, bent.Fore, bent.Hand);
        }

        // The upper arm's roll starts anew at a half turn, which its helper's share of it can't.
        var upperRoll = arm.UpperRoll(hang.Collar, bent.Upper);
        if (state.Roll is { } rolled)
        {
            var to = rolled + MathF.IEEERemainder(upperRoll - rolled, MathF.Tau);
            if (MathF.Abs(to) > MostUpperRoll)
                to = upperRoll;
            upperRoll = rolled + Math.Clamp(to - rolled, -TurnPace * seconds * ArmRig.Degree, TurnPace * seconds * ArmRig.Degree);
        }
        state.Roll = upperRoll;
        state.Aim = (asked.Wrist, asked.Hand);
        state.Shown = (bent.Shoulder, bent.Wrist, bent.Elbow, bent.Hand);
        return Whole(arm, bent, hinged, upperRoll, wrist.X, swing, room);
    }

    /// <summary>
    /// The arm bent so its wrist is at <paramref name="wrist"/>, its elbow toward <paramref name="elbow"/> (any length, none for by itself), and the hand
    /// left on the forearm as it is: <paramref name="hand"/> is its turn against it. Nothing is kept from frame to frame, no swing is on it.
    /// </summary>
    public static PlacedArm Bend(ArmBones arm, in ArmHang hang, Vector3 wrist, Vector3 elbow, Quaternion hand)
    {
        if (!Usable(hang, wrist, elbow, hand))
            return default;
        var (way, far) = Line(hang, wrist);
        var bent = Bent(hang, way, far, Toward(arm, hang, way, far, elbow), Quaternion.Identity);
        bent = bent with { Hand = Quaternion.Normalize(bent.Fore * hand) };
        return Whole(arm, bent, bent.Fore, arm.UpperRoll(hang.Collar, bent.Upper), ArmPose.Wrist(arm.Zero.HandRest, bent.Fore, bent.Hand).X, 0, default);
    }

    private static bool Usable(in ArmHang hang, Vector3 wrist, Vector3 elbow, Quaternion hand) => hang.Upper > Tiny && hang.Fore > Tiny &&
        float.IsFinite(hang.Upper + hang.Fore + hang.Shoulder.LengthSquared() + wrist.LengthSquared() + elbow.LengthSquared()) &&
        ValidTurn(hang.Chest) && ValidTurn(hang.Collar) && ValidTurn(hand);

    private static bool ValidTurn(Quaternion q) => q.LengthSquared() is > 1e-6f and < float.PositiveInfinity;

    /// <summary>The arm with its helper bones as the game's clips have them, for an upper arm and a hand rolled so (radians).</summary>
    private static PlacedArm Whole(ArmBones arm, in ArmTurns bent, Quaternion hinged, float upperRoll, float handRoll, float swing, ElbowRoom room)
    {
        var fold = 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(bent.Upper, hinged)), 0, 1));
        return new(bent, Quaternion.Normalize(bent.Upper * Quaternion.CreateFromAxisAngle(Vector3.UnitX, upperRoll * ArmBones.ShoulderShare)),
            Quaternion.Normalize(hinged * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, fold / 2)),
            Quaternion.Normalize(bent.Fore * arm.Zero.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, handRoll * ArmBones.WristShare)),
            // The elbow is a pure hinge; the forearm rolling with the hand is no strain on it.
            swing, room, ArmLimits.Keep(arm.Angles(bent) with { Aside = 0 }));
    }

    private static float Reach(in ArmHang hang) => (hang.Upper + hang.Fore) * .9995f;

    /// <summary>The way from the shoulder to the wrist, and how far along it the arm gets.</summary>
    private static (Vector3 Way, float Far) Line(in ArmHang hang, Vector3 wrist)
    {
        var (a, b) = (hang.Upper, hang.Fore);
        var line = wrist - hang.Shoulder;
        var far = line.Length();
        var way = far > 1e-5f ? line / far : Vector3.Transform(Vector3.UnitZ, Quaternion.Normalize(hang.Chest));
        var folded = MathF.Sqrt(MathF.Max(0, a * a + b * b + 2 * a * b * MathF.Cos(Fold * ArmRig.Degree)));
        var most = Reach(hang);
        return (way, Math.Clamp(far, MathF.Min(MathF.Max(folded, MathF.Abs(a - b) * 1.001f), most), most));
    }

    /// <summary>The elbow for a strike. A reach behind keeps the arm's natural bend as it straightens.</summary>
    public static Vector3 StrikePole(ArmBones arm, in ArmHang hang, in PalmGoal goal, Vector3 elbow)
    {
        float back = arm.Behind(hang, goal.Point);
        if (!(back > 0) || goal.Swing != 0) return elbow;
        var (way, far) = Line(hang, Wrist(goal));
        var asked = Toward(arm, hang, way, far, elbow);
        var natural = Toward(arm, hang, way, far, default);
        return Vector3.Transform(asked, Quaternion.CreateFromAxisAngle(way, Round(asked, natural, way) * back));
    }

    /// <summary>The elbow's way off the arm's line, square to it: as asked, and by itself the less there is of that across the line.</summary>
    private static Vector3 Toward(ArmBones arm, in ArmHang hang, Vector3 way, float far, Vector3 asked)
    {
        var across = asked - way * Vector3.Dot(asked, way);
        var share = across.Length() / MathF.Max(asked.Length(), 1e-9f);
        if (share >= ClearWay && Across(asked, way) is { } clear)
            return clear;
        var natural = Across(arm.Natural(Quaternion.Normalize(hang.Chest), way * far, hang.Upper + hang.Fore), way) ??
            Vector3.Normalize(Vector3.Cross(way, MathF.Abs(way.X) < .9f ? Vector3.UnitX : Vector3.UnitY));
        return Across(asked, way) is { } faint
            ? Vector3.Transform(natural, Quaternion.CreateFromAxisAngle(way, Round(natural, faint, way) * MotionMath.SmoothStep(share / ClearWay))) : natural;
    }

    /// <summary>The part of <paramref name="v"/> square to <paramref name="way"/>, made one long; null where there is none.</summary>
    private static Vector3? Across(Vector3 v, Vector3 way)
    {
        v -= way * Vector3.Dot(v, way);
        return v.LengthSquared() > 1e-8f ? Vector3.Normalize(v) : null;
    }

    /// <summary>The turn about <paramref name="way"/> from one way square to it to another, radians, the short way.</summary>
    private static float Round(Vector3 from, Vector3 to, Vector3 way) => MathF.Atan2(Vector3.Dot(Vector3.Cross(from, to), way), Vector3.Dot(from, to));

    /// <summary>The arm bent on its hinge, its elbow off the line that way.</summary>
    private static ArmTurns Bent(in ArmHang hang, Vector3 way, float far, Vector3 pole, Quaternion hand)
    {
        var (a, b) = (hang.Upper, hang.Fore);
        var cos = Math.Clamp((a * a + far * far - b * b) / (2 * a * far), -1, 1);
        var elbow = hang.Shoulder + (way * cos + pole * MathF.Sqrt(1 - cos * cos)) * a;
        var wrist = hang.Shoulder + way * far;
        var hinge = Vector3.Cross(way, pole);
        return new(Quaternion.Normalize(hang.Chest), hang.Shoulder, Hinged(elbow - hang.Shoulder), elbow, Hinged(wrist - elbow), wrist, Quaternion.Normalize(hand));

        // Every bone of the arm points along its X and the elbow bends about its Z.
        Quaternion Hinged(Vector3 along)
        {
            var x = Vector3.Normalize(along);
            return Quaternion.Normalize(ArmRig.Axes(x, Vector3.Cross(hinge, x), hinge));
        }
    }
}
