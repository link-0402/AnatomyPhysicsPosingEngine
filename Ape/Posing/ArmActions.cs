using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

/// <summary>Requested lift, bend and inward turn at the upper arm and forearm, in degrees.
/// The three ramps are start and end along the arm (0 to 2), facing cosine, and along the arm again.</summary>
public readonly record struct ArmPresentation(Vector3 UpperDegrees, Vector3 ForeDegrees, Vector2 UpperRange,
    Vector2 FacingRange, Vector2 ForeRange);

/// <summary>When an arm may be held forward and how far it bends, in degrees. new() has the usual figures, default has none.</summary>
public readonly record struct ArmPresentRule()
{
    /// <summary>The most the elbow bends in all, from straight.</summary>
    public float BendMost { get; init; } = 130;
    /// <summary>The bend an arm may already have before it counts toward the one asked for.</summary>
    public float BendFree { get; init; } = 30;
    /// <summary>How far the upper arm must hang for it, from none to all of it, as the cosine to straight down.</summary>
    public Vector2 DownRange { get; init; } = new(.6f, .85f);
    /// <summary>The elbow's bend over which it is given up, from all of it to none.</summary>
    public Vector2 FoldRange { get; init; } = new(60, 100);
    /// <summary>How near the drawn turn must come to the predicted one to count as there.</summary>
    public float Arrived { get; init; } = .2f;
}

/// <summary>Keep per arm. All angles are degrees and velocity is degrees per second. Reset to default on a discontinuity.</summary>
public record struct ArmPresentHistory
{
    public Vector3 Turn { get; set; }
    public Vector3 Drawn { get; set; }
    public Vector3 Speed { get; set; }
    public bool There { get; set; }
    internal bool Known { get; set; }
}

/// <summary>Angular speeds at contact in radians per second, remaining bend in radians, and the factor for turning round the normal.</summary>
public readonly record struct ArmStrike(float Wrist, float Elbow, float Upper, float WristRoom, float ElbowRoom, float Round)
{
    internal Vector3 Normal { get; init; }
    internal Vector3 Contact { get; init; }
    internal Vector3 Thumb { get; init; }
    public bool Found => Normal != default;
}

public static partial class ArmPlacer
{
    private static bool ValidArm(in ArmTurns arm) =>
        ValidTurn(arm.Chest) && ValidTurn(arm.Upper) && ValidTurn(arm.Fore) && ValidTurn(arm.Hand) &&
        float.IsFinite(arm.Shoulder.LengthSquared() + arm.Elbow.LengthSquared() + arm.Wrist.LengthSquared()) &&
        Vector3.DistanceSquared(arm.Shoulder, arm.Elbow) > Tiny * Tiny && Vector3.DistanceSquared(arm.Elbow, arm.Wrist) > Tiny * Tiny;

    // ReachMove rotates a branch, so each child has already turned with its parent.
    private static void Branch(Span<ReachMove> moves, ArmBones? bones, Quaternion upper, Quaternion fore, Quaternion last, bool helper)
    {
        moves[0] = new(bones?.Upper ?? 0, default, Quaternion.Normalize(upper));
        moves[1] = new(bones?.Fore ?? 1, default, Quaternion.Normalize(fore * Quaternion.Inverse(upper)));
        int end = helper ? bones?.ElbowHelper ?? 3 : bones?.Hand ?? 2;
        moves[2] = new(end, default, end < 0 ? Quaternion.Identity : Quaternion.Normalize(last * Quaternion.Inverse(fore)));
    }

    /// <summary>Reach a hand-local contact in model metres, then correct the facing by at most faceMost radians and reach once more.
    /// For normal-only alignment supply the hand-local normal. Writes three parent-first moves for upper, fore and hand.
    /// The goal's swing is degrees outward, for the arm the bones or the side name. With keepPlane the elbow stays in the plane the arm
    /// already bends in, so the swing is ignored and its elbow direction only counts for a straight arm. With a normal a facing within
    /// faceLeast radians is left as it is.</summary>
    public static bool ReachPalm(in ArmTurns start, in PalmGoal goal, bool keepPlane, float near, float far, float faceMost,
        Span<ReachMove> moves, out float miss, ArmBones? bones = null, Vector3 localNormal = default, float faceShare = 1,
        MotionSide side = MotionSide.Left, float faceLeast = .02f)
    {
        miss = 0;
        if (!ValidArm(start) || moves.Length < 3 || !ValidTurn(goal.Hand) || !(near >= 0 && far >= near && faceMost >= 0) ||
            !float.IsFinite(goal.Point.LengthSquared() + goal.InHand.LengthSquared() + goal.Elbow.LengthSquared() +
                goal.Swing + localNormal.LengthSquared() + faceShare)) return false;
        var (shoulder, elbow, wrist, hand) = (start.Shoulder, start.Elbow, start.Wrist, start.Hand);
        var upper = Quaternion.Identity;
        var fore = Quaternion.Identity;
        for (int pass = 0; pass < 2; pass++)
        {
            var target = goal.Point - Vector3.Transform(goal.InHand, hand);
            Quaternion first, second;
            if (keepPlane)
            {
                if (!InPlane(shoulder, elbow, wrist, target, out var bend, out first, goal.Elbow, near, far)) return false;
                second = first * bend;
            }
            else
            {
                var line = target - shoulder;
                var way = Unit(line, Vector3.UnitZ);
                var pole = Vector3.Transform(goal.Elbow, Quaternion.CreateFromAxisAngle(way, goal.Swing * ArmRig.Degree *
                    ((bones?.Left ?? side == MotionSide.Left) ? 1 : -1)));
                target = shoulder + way * Math.Clamp(line.Length(), near, far);
                if (!TwoBone.Toward(shoulder, elbow, wrist, target, pole, out first, out _, out var bend)) return false;
                second = bend * first;
            }
            var lower = Vector3.Transform(wrist - elbow, second);
            elbow = shoulder + Vector3.Transform(elbow - shoulder, first);
            wrist = elbow + lower;
            upper = Quaternion.Normalize(first * upper);
            fore = Quaternion.Normalize(second * fore);
            hand = Quaternion.Normalize(second * hand);
            if (pass != 0 || faceMost == 0) break;
            var turn = localNormal == default ? Quaternion.Normalize(goal.Hand * Quaternion.Inverse(hand)) :
                TwoBone.Between(Vector3.Transform(localNormal, hand), Vector3.Transform(localNormal, goal.Hand));
            var angle = 2 * MathF.Acos(Math.Clamp(MathF.Abs(turn.W), 0, 1));
            if (angle <= (localNormal == default ? 0 : faceLeast)) break;
            hand = Quaternion.Normalize(Quaternion.Slerp(Quaternion.Identity, turn,
                Math.Clamp(faceShare, 0, 1) * MathF.Min(1, faceMost / angle)) * hand);
        }
        var error = Vector3.Distance(goal.Point, wrist + Vector3.Transform(goal.InHand, hand));
        if (!float.IsFinite(error)) return false;
        Branch(moves, bones, upper, fore, hand * Quaternion.Inverse(start.Hand), false);
        miss = error;
        return true;
    }

    /// <summary>Project a rest-space point onto both arm segments and weight the requested turns by its facing.
    /// Rest axes are X left, Y up, Z forward. Returns whole degrees.</summary>
    public static Vector3 Presentation(Vector3 shoulder, Vector3 elbow, Vector3 wrist, Vector3 point, Vector3 normal,
        MotionSide side, in ArmPresentation rule)
    {
        var upper = elbow - shoulder;
        var fore = wrist - elbow;
        if (upper.LengthSquared() < 1e-8f || fore.LengthSquared() < 1e-8f ||
            !float.IsFinite(upper.LengthSquared() + fore.LengthSquared() + point.LengthSquared() + normal.LengthSquared())) return default;
        static float Share(Vector3 from, Vector3 way) => Math.Clamp(Vector3.Dot(from, way) / MathF.Max(way.LengthSquared(), 1e-6f), 0, 1);
        var outside = Unit(Vector3.Cross(Vector3.UnitZ, upper) * (side == MotionSide.Left ? 1 : -1), Vector3.UnitY);
        var front = Unit(Vector3.UnitZ - upper * (upper.Z / MathF.Max(upper.LengthSquared(), 1e-6f)), Vector3.UnitZ);
        var along = Share(point - shoulder, upper) + Share(point - elbow, fore);
        var facing = Vector3.Dot(Unit(normal, Vector3.Zero), front + outside) / MathF.Sqrt(2);
        var amount = Ramp(along, rule.UpperRange) * Ramp(facing, rule.FacingRange);
        var to = Vector3.Lerp(rule.UpperDegrees * amount, rule.ForeDegrees, Ramp(along, rule.ForeRange));
        return new(MathF.Round(to.X), MathF.Round(to.Y), MathF.Round(to.Z));
    }

    private static float Ramp(float x, Vector2 range) =>
        range.X == range.Y ? (x >= range.X ? 1 : 0) : MotionMath.SmoothStep(Math.Clamp((x - range.X) / (range.Y - range.X), 0, 1));

    /// <summary>Predict and draw an arm held forward. Chest turns the body axes from rest. Attached follows the drawn arm,
    /// coming lets it set out. Both sets of three moves start at the input arm and end with the elbow helper.</summary>
    public static bool Present(in ArmTurns start, Vector3 requestedDegrees, bool attached, bool coming, float seconds,
        ref ArmPresentHistory history, Span<ReachMove> predicted, Span<ReachMove> shown,
        ArmBones? bones = null, MotionSide side = MotionSide.Left, float spring = 10, ArmPresentRule? rule = null)
    {
        var by = rule ?? new();
        if (!ValidArm(start) || predicted.Length < 3 || shown.Length < 3 || predicted.Overlaps(shown) ||
            !float.IsFinite(requestedDegrees.LengthSquared() + seconds + spring + history.Speed.LengthSquared() +
                history.Turn.LengthSquared() + history.Drawn.LengthSquared())) return false;
        var way = Vector3.Normalize(start.Elbow - start.Shoulder);
        var up = Vector3.Transform(Vector3.UnitY, start.Chest);
        var front = Vector3.Transform(Vector3.UnitZ, start.Chest);
        var axis = Vector3.Transform(-Vector3.UnitX, start.Chest);
        var bent = MathF.Acos(Math.Clamp(Vector3.Dot(way, Vector3.Normalize(start.Wrist - start.Elbow)), -1, 1)) * 180 / MathF.PI;
        var down = Vector3.Dot(way, -up);
        var ahead = MathF.Atan2(Vector3.Dot(way, front), down) * 180 / MathF.PI;
        var room = MathF.Max(0, by.BendMost - bent);
        var want = new Vector3(MathF.Max(0, requestedDegrees.X - MathF.Max(0, ahead)),
            Math.Clamp(requestedDegrees.Y - MathF.Max(0, bent - by.BendFree), 0, room), requestedDegrees.Z) *
            (Ramp(down, by.DownRange) * (1 - Ramp(bent, by.FoldRange)));
        if (!history.Known && !attached) history.Turn = want;
        history.Known = true;
        history.There |= attached;
        var dt = Math.Clamp(seconds, 0, .1f);
        var fade = MathF.Exp(-spring * dt);
        if (!history.There) history.Turn = want + (history.Turn - want) * fade;
        var to = !coming ? Vector3.Zero : history.There ? want : history.Turn;
        var (drawn, speed) = (history.Drawn, history.Speed);
        MotionMath.Spring(ref drawn, ref speed, to, spring, dt);
        (history.Drawn, history.Speed) = (drawn, speed);
        history.There |= Vector3.Distance(history.Drawn, history.Turn) < by.Arrived;
        if (history.There) history.Turn = history.Drawn;
        history.Turn = history.Turn with { Y = MathF.Min(history.Turn.Y, room) };
        history.Drawn = history.Drawn with { Y = MathF.Min(history.Drawn.Y, room) };
        Turns(history.Turn, predicted);
        Turns(history.Drawn, shown);
        return true;

        void Turns(Vector3 turn, Span<ReachMove> moves)
        {
            static Quaternion Rotate(Vector3 axis, float degrees) => Quaternion.CreateFromAxisAngle(axis, degrees * MathF.PI / 180);
            var upper = Rotate(axis, turn.X);
            var inward = Rotate(Vector3.Transform(way, upper), (bones?.Left ?? side == MotionSide.Left) ? turn.Z : -turn.Z);
            Branch(moves, bones, upper, inward * Rotate(axis, turn.Y) * upper, inward * Rotate(axis, turn.Y / 2) * upper, true);
        }
    }

    private static Vector3 Hinge(Vector3 upper, Vector3 fore, Vector3 normal)
    {
        var axis = Vector3.Cross(upper, fore);
        return axis.Length() > .05f ? Vector3.Normalize(axis) : Unit(Vector3.Cross(upper, normal), Vector3.UnitX);
    }

    /// <summary>Learn a strike once at contact. Speed is metres per second in the supplied arm's space.
    /// The chest has X left, Y up and Z forward for either arm. Say which arm it is to StrikeMoves. Shares assign speed to the elbow and wrist.</summary>
    public static ArmStrike Strike(in ArmTurns start, Vector3 palmAt, Vector3 fingers, Vector3 palm, Vector3 normal,
        float speed, float elbowShare, float wristShare)
    {
        if (!ValidArm(start) || !float.IsFinite(palmAt.LengthSquared() + fingers.LengthSquared() + palm.LengthSquared() +
            normal.LengthSquared() + speed + elbowShare + wristShare)) return default;
        const float d = ArmRig.Degree;
        var o = Unit(normal, -Vector3.UnitZ);
        var r = palmAt - start.Shoulder;
        var lever = Vector3.Cross(r, o).Length();
        var u = Vector3.Normalize(start.Elbow - start.Shoulder);
        var w = Vector3.Normalize(start.Wrist - start.Elbow);
        var opens = Vector3.Dot(Vector3.Cross(Hinge(u, w, o), palmAt - start.Elbow), o);
        var room = MathF.Acos(Math.Clamp(Vector3.Dot(u, w), -1, 1));
        var share = elbowShare * Math.Clamp((MathF.Abs(opens) - .05f) / .10f, 0, 1);
        if (opens < 0) share *= Math.Clamp((room - 30 * d) / (40 * d), 0, 1);
        var along = MathF.Max(.04f, Vector3.Dot(palmAt - start.Wrist, fingers));
        var thumb = Vector3.Cross(fingers, palm);
        var way = Vector3.Dot(Vector3.Cross(thumb, fingers), o) < 0 ? -1 : 1;
        var upper = MathF.Min((1 - share - wristShare) * speed / MathF.Max(lever, .12f), 16);
        var elbow = MathF.Abs(opens) > .05f ? Math.Clamp(share * speed / opens, -22, 22) : 0;
        var free = MathF.Max(.02f, 62 * d - MathF.Max(0, MathF.Asin(Math.Clamp(Vector3.Dot(w, palm), -1, 1))));
        var side = Vector3.Cross(o, r);
        var round = Math.Clamp(Vector3.Dot(side, Vector3.Transform(Vector3.UnitX, start.Chest)) / MathF.Max(side.Length(), .05f), -1, 1) *
            Math.Clamp(side.Length() / .2f, 0, 1);
        var back = Quaternion.Inverse(start.Hand);
        return new ArmStrike(way * wristShare * speed / along, elbow, upper, free, room, round)
        {
            Normal = o, Contact = Vector3.Transform(palmAt - start.Wrist, back), Thumb = Vector3.Transform(Unit(thumb, Vector3.UnitX), back)
        };
    }

    /// <summary>Travel contains the sampled wrist, elbow and upper speed integrals in seconds, then round in radians.
    /// Recoil is metres, kick is radians. Normal is the target's current one, of any length, for a target that turns while the hand
    /// is on its way. Without it the one learned stays. Writes three parent-first branch moves equivalent to turning the wrist first.</summary>
    public static int StrikeMoves(in ArmStrike strike, in ArmTurns current, Vector4 travel, float recoil, Span<ReachMove> moves,
        ArmBones? bones = null, MotionSide side = MotionSide.Left, float kick = 0, Vector3 normal = default)
    {
        if (!strike.Found || !ValidArm(current) || moves.Length < 3 ||
            !float.IsFinite(travel.LengthSquared() + recoil + kick + normal.LengthSquared())) return 0;
        normal = Unit(normal, strike.Normal);
        var palm = current.Wrist + Vector3.Transform(strike.Contact, current.Hand);
        var axis = Unit(Vector3.Cross(palm - current.Shoulder, normal), Vector3.UnitX);
        var thumb = Vector3.Transform(strike.Thumb, current.Hand);
        var hinge = Hinge(Vector3.Normalize(current.Elbow - current.Shoulder), Vector3.Normalize(current.Wrist - current.Elbow), normal);
        var back = MathF.CopySign(strike.WristRoom, strike.Wrist) * MathF.Tanh((MathF.Abs(strike.Wrist * travel.X) + kick) / strike.WristRoom);
        var bend = MathF.Max(strike.Elbow * travel.Y, -MathF.Max(0, strike.ElbowRoom - 8 * ArmRig.Degree));
        var up = strike.Upper * travel.Z + recoil / MathF.Max(Vector3.Cross(axis, palm - current.Shoulder).Length(), .12f);
        var round = travel.W * strike.Round * ((bones?.Left ?? side == MotionSide.Left) ? 1 : -1);
        var upper = Quaternion.CreateFromAxisAngle(normal, round) * Quaternion.CreateFromAxisAngle(axis, up);
        var fore = upper * Quaternion.CreateFromAxisAngle(hinge, bend);
        Branch(moves, bones, upper, fore, fore * Quaternion.CreateFromAxisAngle(thumb, back), false);
        return 3;
    }
}
