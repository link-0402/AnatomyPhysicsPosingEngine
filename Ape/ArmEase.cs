using System.Numerics;

namespace Ape;

/// <summary>
/// How the held arm goes after the one that leads it: from where it is, with the speed it has, to there and to rest, as on a spring that never
/// swings over. The body carries it like any hand on it. Whatever comes out is tested like any other arm before it is held. Where it fails the
/// hand waits, or goes over what is in the way when that is no more than a small step.
/// </summary>
sealed class ArmEase(ArmRig rig) {
    internal const float Rate = 36;       // a second: a hand that is dragged stays behind by twice its way in one of these
    internal const float Small = .012f; // metres the elbow and the wrist may go in a frame over what is in the way
    const float Most = .035f;    // and at most, for one that has waited
    internal const float Give = .004f; // metres deeper than an arm is held that one on its way may be, rather than stop
    const int Enough = 100;      // body queries, with which it stops looking for a way over while the hand can stay
    const float Span = .01f;     // metres behind from which it lies on the skin as it is there
    const float WaitMost = .2f;  // seconds
    // Seconds without getting nearer to a leading one that stands still, and metres it is off it: with something in its way it would try for ever, to and fro.
    const float LateMost = .3f, LateOff = .003f;

    /// <summary>What lies between two arms, in body space: the palm's spot in metres, the hand's turn about an axis in radians, and the elbow's
    /// swing, the collarbone's raise and forward in degrees with the palm's lift in metres.</summary>
    readonly record struct Apart(Vector3 At, Vector3 Turn, Vector4 Arm) {
        public static Apart operator +(in Apart a, in Apart b) => new(a.At + b.At, a.Turn + b.Turn, a.Arm + b.Arm);
        public static Apart operator *(in Apart a, float by) => new(a.At * by, a.Turn * by, a.Arm * by);

        public bool Under(float by) => At.LengthSquared() < 1e-8f * by * by && Turn.LengthSquared() < 4e-6f * by * by &&
            MathF.Abs(Arm.X) + MathF.Abs(Arm.Y) + MathF.Abs(Arm.Z) < .1f * by && MathF.Abs(Arm.W) < 1e-4f * by;
    }

    Apart pace;     // the held arm's speed over the body
    float waited;   // seconds something has been in its way
    bool hindered;  // something was since it was last there
    // Seconds in which it hasn't got nearer, how near it was, and how the leading one was held then.
    (float For, float Off, ArmSetting Lead) late;

    /// <summary>The held arm is the leading one.</summary>
    public bool There { get; private set; } = true;
    /// <summary>Metres the held hand is behind.</summary>
    public float Behind { get; private set; }
    /// <summary>Where the held hand lies and how the skin faces there, body space.</summary>
    public (Vector3 At, Vector3 Outward) Spot { get; private set; }

    public void Release() {
        pace = default;
        waited = Behind = 0;
        hindered = false;
        late = default;
        There = true;
    }

    /// <summary>The held arm's next step. False: there is no way to the leading one, and it is held where it is no longer or has waited too long.</summary>
    /// <param name="now">The held hand's spot and the way the skin faces there, carried along by the body. In body space, as the leading one's.</param>
    /// <param name="rest">Seconds since the leading hand's last step.</param>
    public bool Follow(ArmSolver held, ArmSolver lead, (Vector3 At, Vector3 Outward) now, (Vector3 At, Vector3 Outward) to, in ArmFrame frame, PointSurface skin,
        ReadOnlySpan<Part> own, float seconds, float rest) {
        var last = held.Pose;
        var was = held.Built(frame, now.At, now.Outward);
        bool stays = was.Reaches;
        if (!stays) was = last;
        var (a, b) = (was.Setting, lead.Pose.Setting);
        var off = new Apart(now.At - to.At, About(was.Hand * Quaternion.Conjugate(lead.Pose.Hand)),
            new(Round(lead.Pose, was), a.Raise - b.Raise, a.Forward - b.Forward, a.Lift - b.Lift));
        if (off.Under(1) && pace.Under(Rate)) {
            Release();
            held.As(lead);
            Spot = to;
            return true;
        }
        There = false;
        float left = MathF.Max(Vector3.Distance(last.ElbowAt, lead.Pose.ElbowAt), Vector3.Distance(last.WristAt, lead.Pose.WristAt));
        if (rest <= 0 || left < late.Off * .7f || Moved(late.Lead, b)) late = (0, left, b);
        else if ((late.For += seconds) > LateMost && hindered && left > LateOff) return false;
        // The spring, solved for the time that has passed: the same way at any number of frames a second.
        float share = MathF.Exp(-Rate * seconds);
        var by = (pace + off * Rate) * seconds;
        var (next, speed) = ((off + by) * share, (pace + by * -Rate) * share);
        held.Toward(lead, seconds);
        if (Shown(next, Most, frame, own)) {
            hindered |= held.Reseated;
            return Went(next, speed);
        }
        hindered = true;
        var half = (off + next) * .5f;
        if (Shown(half, Most, frame, own)) return Went(half, speed * .5f);
        held.Give = Give;
        bool gives = Shown(next, Most, frame, own);
        held.Give = 0;
        if (gives) return Went(next, speed);
        // The hand waits, the arm goes on.
        waited += seconds;
        var (stay, go) = (was.Setting, next.Arm - off.Arm);
        bool fits = stays && (held.Fits(frame, now.At, now.Outward, stay with { Swing = stay.Swing + go.X * rig.Out, Raise = stay.Raise + go.Y, Forward = stay.Forward + go.Z }, skin, own) ||
            held.Fits(frame, now.At, now.Outward, stay, skin, own));
        for (int i = 3; i >= 0 && (!fits || held.Queries < Enough); i--) if (Shown(off * (i * .25f), Small, frame, own)) return Went(off * (i * .25f), speed * (i * .25f));
        if (fits && waited < WaitMost) {
            pace = new(default, default, speed.Arm with { W = 0 });
            (Spot, Behind) = (now, off.At.Length());
            return true;
        }
        for (int i = 3; i >= 0; i--) if (Shown(off * (i * .25f), Most, frame, own)) return Went(off * (i * .25f), default);
        return false;

        bool Went(in Apart left, in Apart speed) {
            (pace, waited, Behind) = (speed, 0, left.At.Length());
            return true;
        }

        bool Shown(in Apart by, float most, in ArmFrame frame, ReadOnlySpan<Part> own) {
            var hand = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(by.Turn == default ? Vector3.UnitX : Vector3.Normalize(by.Turn), by.Turn.Length()) * lead.Pose.Hand);
            // Between two spots on a curve it would be under the skin. Close to one that is held the skin is where that one has it.
            var spot = to.At + by.At;
            if (by.At != default && skin.Skin(frame.ToWorld(spot), Vector3.Transform(to.Outward, frame.Turn), .008f) is { } near) {
                var way = Vector3.Transform(near.Facing, Quaternion.Conjugate(frame.Turn));
                spot -= way * (Vector3.Dot(spot - frame.ToBody(near.At), way) * MathF.Min(1, by.At.Length() / Span));
            }
            if (!held.Between(lead, frame, spot, hand, by.Arm, last, most, skin, own, out var facing)) return false;
            Spot = (spot, facing);
            return true;
        }
    }

    // Whether an arm is held another way by more than comfort does in some frames.
    static bool Moved(in ArmSetting a, in ArmSetting b) =>
        MathF.Max(MathF.Max(MathF.Abs(a.Swing - b.Swing), MathF.Abs(a.Turn - b.Turn)), MathF.Max(MathF.Abs(a.Raise - b.Raise), MathF.Abs(a.Forward - b.Forward))) > 1 || MathF.Abs(a.Lift - b.Lift) > .001f;

    internal static Vector3 About(Quaternion q) {
        if (q.W < 0) q = -q;
        var v = new Vector3(q.X, q.Y, q.Z);
        float sin = v.Length();
        return sin < 1e-7f ? v * 2 : v * (2 * MathF.Atan2(sin, q.W) / sin);
    }

    /// <summary>Degrees about the line from shoulder to wrist from one arm's elbow to another's, whichever way they point.</summary>
    internal static float Round(in ArmPose from, in ArmPose to) {
        var (a, b) = (Vector3.Normalize(from.WristAt - from.ShoulderAt), Vector3.Normalize(to.WristAt - to.ShoulderAt));
        var x = from.ElbowAt - from.ShoulderAt;
        var y = Vector3.Transform(to.ElbowAt - to.ShoulderAt, ArmPose.Shortest(b, a));
        x -= a * Vector3.Dot(x, a);
        y -= a * Vector3.Dot(y, a);
        return MathF.Atan2(Vector3.Dot(a, Vector3.Cross(x, y)), Vector3.Dot(x, y)) / ArmRig.Degree;
    }
}

public sealed partial class ArmSolver {
    const float FingerRate = 25; // a second: the fingers of an arm that goes after another, on a spring as it is

    ArmSolver? model;            // the arm this one goes after
    Grip fingerPace;
    /// <summary>Metres deeper in the body than an arm may be held.</summary>
    internal float Give { get; set; }

    /// <summary>This arm on a frame's body with its hand on a spot there, body space, untested.</summary>
    internal ArmPose Built(in ArmFrame frame, Vector3 spot, Vector3 outward) => ArmPose.Build(rig, frame, new(spot, outward, Along(fingers, outward)), setting);

    static Vector3 Along(Vector3 fingers, Vector3 outward) {
        var way = fingers - outward * Vector3.Dot(fingers, outward);
        return Vector3.Normalize(way.LengthSquared() > 1e-8f ? way : Vector3.Cross(outward, MathF.Abs(outward.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ));
    }

    /// <summary>The same arm as another solver's, or none as it has none.</summary>
    internal void As(ArmSolver other) {
        if (other.State != ArmState.Held) {
            Release();
            State = other.State;
            return;
        }
        fingerPace = default;
        soft = other.soft;
        (Stand, reaching, Pose, Room, State, held) = (other.Stand, other.reaching, other.Pose, other.Room, ArmState.Held, true);
        (armRoom, palmRoom, fingerRoom) = (other.armRoom, other.palmRoom, other.fingerRoom);
    }

    /// <summary>A new frame: the fingers go toward the other arm's.</summary>
    internal void Toward(ArmSolver lead, float seconds) {
        Queries = 0;
        (closing, shut, model) = (0, 0, lead);
        // It comes after: so it gets firm after.
        soft = MathF.Max(lead.soft, soft - FirmSpeed / 2 * seconds);
        float share = MathF.Exp(-FingerRate * seconds);
        for (int i = 0; i < ArmRig.Fingers; i++) {
            Vector2 off = grip[i] - lead.grip[i], by = (fingerPace[i] + off * FingerRate) * seconds;
            fingerPace[i] = (fingerPace[i] - by * FingerRate) * share;
            grip[i] = lead.grip[i] + (off + by) * share;
        }
    }

    // A finger that finds no way out of the skin by itself lies as the leading arm's does, if it may there.
    bool Lent(in ArmFrame frame, int finger, Vector3 wrist, Quaternion hand, IBodyClearance body, ReadOnlySpan<Part> own) {
        handGrip[finger] = model!.grip[finger];
        var (first, second) = FingerGaps(frame, finger, handGrip[finger], wrist, hand, body, own);
        bendRoom = MathF.Min(first, second) - fingerError + HandPress + soft + Give;
        return bendRoom >= 0;
    }

    /// <summary>An arm somewhere between this one and another's, held if it passes and moves no further than that. False: all is as before.</summary>
    /// <param name="spot">Of the palm, and its <paramref name="hand"/>, body space.</param>
    /// <param name="off">From the other's: the elbow in degrees round the arm's line, raise, forward and lift.</param>
    internal bool Between(ArmSolver lead, in ArmFrame frame, Vector3 spot, Quaternion hand, Vector4 off, in ArmPose last, float most, IBodyClearance body, ReadOnlySpan<Part> own,
        out Vector3 outward) {
        // The same hand as a seat and a setting on it.
        var goal = lead.setting;
        var flat = hand * Quaternion.Conjugate(ArmPose.Tilt(rig, goal) * rig.PalmTurn);
        outward = -Vector3.Normalize(Vector3.Transform(Vector3.UnitY, flat));
        var way = Vector3.Transform(Vector3.UnitX, flat);
        var from = Along(lead.fingers, outward);
        float turn = MathF.Atan2(Vector3.Dot(outward, Vector3.Cross(from, way)), Vector3.Dot(from, way)) * rig.Out / ArmRig.Degree;
        var s = goal with { Turn = turn, Raise = goal.Raise + off.Y, Forward = goal.Forward + off.Z, Lift = Math.Clamp(goal.Lift + off.W, 0, LiftMost) };
        var pose = ArmPose.Build(rig, frame, new(spot, outward, from), s);
        if (!pose.Reaches) return false;
        s = s with { Swing = MathF.IEEERemainder(s.Swing + (off.X - ArmEase.Round(lead.Pose, pose)) * rig.Out, 360) };
        var kept = fingers;
        fingers = from;
        if (Fits(frame, spot, outward, s, body, own, last, most)) {
            reaching = lead.reaching;
            return true;
        }
        fingers = kept;
        return false;
    }

    /// <summary>The arm that was held last had its palm lifted for it.</summary>
    internal bool Reseated { get; private set; }

    /// <summary>Holds this arm if it passes, its palm lifted out of the skin where it has to be, and is no further than that from the last one.</summary>
    internal bool Fits(in ArmFrame frame, Vector3 spot, Vector3 outward, ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose last = default, float most = float.PositiveInfinity) {
        var seat = new Seat(spot, outward, Along(fingers, outward));
        for (int round = 0; round < 2; round++) {
            var pose = ArmPose.Build(rig, frame, seat, s);
            if (!pose.Reaches || !(ArmLimits.Keep(pose.Angles).Most <= 1)) return false;
            if (most < float.PositiveInfinity) {
                float turned = MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(last.Hand, pose.Hand)))) * .2f; // the way of the fingertips
                if (MathF.Max(turned, MathF.Max(Vector3.Distance(last.ElbowAt, pose.ElbowAt), Vector3.Distance(last.WristAt, pose.WristAt))) > most) return false;
            }
            var lies = ArmIn(frame, pose, body, own);
            if (!(lies.Spare >= left)) return false;
            handOf = (float.NaN, 0, 0, 0);
            if (HandRoom(frame, seat, s, body, own) >= 0) {
                fingers = seat.Fingers;
                Reseated = round > 0;
                Accept(pose, lies);
                return true;
            }
            if (round > 0 || !SeatHand(frame, seat, s, body, own, out s, true, Queries + 40)) return false;
        }
        return false;
    }
}
