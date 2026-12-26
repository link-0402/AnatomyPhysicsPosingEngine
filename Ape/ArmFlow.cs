using System.Numerics;

namespace Ape;

/// <summary>
/// The last step before an arm is written. It is shown as it comes, but where that jumps, stops dead or sets off all at once, as when a hand
/// goes over to another arm, the shown one goes on with the speed it has and what is between them fades out. One per hand, for every frame.
/// </summary>
public sealed class ArmFlow(ArmRig rig) {
    const float Sudden = .2f;           // metres a second that the elbow, the wrist or the fingertips may change their speed by in a 60th of a second
    const float Slow = 6, Quick = 16;   // a second: the least and the most of the rate that makes
    const float JointsMost = 1.1f;      // of the wider limits, as on an ArmWay
    const float Yield = 25;                       // a second: the rate at which it gives way to them
    const float StraightMost = .4f;     // metres, the elbow and the wrist
    const float Leap = 3;               // metres a second that nothing sets off with: right after a break that is another one
    const float PalmMost = .05f;        // metres the palm may go into a body on the way straight over
    const float Hand = .15f;            // metres from the wrist to the fingertips
    const float Snap = 900, Fade = 14;  // degrees a second a finger may go by itself, and a second: the rate at which what goes faster is made up for

    /// <summary>About the metres a second squared it takes to bring an arm back to its way.</summary>
    public const float Push = 20;

    /// <summary>What lies between two arms, body space: the wrist, in radians the hand's turn, the collarbone's and the elbow's round the arm, and how much
    /// flatter one is that is all but straight.</summary>
    readonly record struct Apart(Vector3 Wrist, Vector3 Hand, Vector3 Collar, float Elbow, float Flat = 0) {
        public static Apart operator +(in Apart a, in Apart b) => new(a.Wrist + b.Wrist, a.Hand + b.Hand, a.Collar + b.Collar, a.Elbow + b.Elbow, a.Flat + b.Flat);
        public static Apart operator *(in Apart a, float by) => new(a.Wrist * by, a.Hand * by, a.Collar * by, a.Elbow * by, a.Flat * by);
        public float Size => MathF.Max(MathF.Max(Wrist.Length(), MathF.Abs(Flat) * .016f), MathF.Max(Hand.Length() * ArmFlow.Hand, MathF.Max(Collar.Length(), MathF.Abs(Elbow)) * .2f));
    }

    ArmFrame at;
    ArmPose came, shown;     // last frame's, as it came and as it was shown
    Apart off, offPace;      // the shown one from the one that came, and how fast that changes
    Apart pace, camePace;    // how fast the two went, a second
    (Vector3 Elbow, Vector3 Wrist) stepped; // the shown one's, metres a second
    float rate;
    float part, partPace;    // how much of it the joints let show, and how fast that changes
    Grip bent;               // the shown fingers from those that came
    bool known;              // the speed of what comes: not in the first frame, nor in the one after a break

    /// <summary>The shown arm is not the one that came.</summary>
    public bool Eases { get; private set; }

    /// <summary>Metres a second the shown elbow, wrist and fingertips go at most.</summary>
    const float Fastest = 5;

    public void Release() {
        Eases = false;
        came = shown = default;
        off = offPace = pace = camePace = default;
        stepped = default;
        bent = default;
        known = false;
    }

    /// <summary>What comes next sets out from the arm as it is shown, from a stand, as on an <see cref="ArmWay"/> looked for from there. The shown one may still be moving.</summary>
    public void Anew() {
        if (!shown.Reaches) return;
        (came, off, offPace, camePace) = (shown, default, pace, default);
        (part, partPace, bent, known) = (1, 0, default, true);
        rate = Math.Clamp(Push / (2 * MathF.Max(pace.Size, 1e-4f)), Slow, Quick);
    }

    /// <summary>Whether a hand can go from one arm to another just like that, no <see cref="ArmWay"/> round the body needed: not far, with every
    /// arm between them about as easy on the joints, and with a body to ask, with the palm not deep in it.</summary>
    public static bool Straight(ArmRig rig, in ArmFrame frame, in ArmPose from, in ArmPose to, IBodyClearance? body = null, ReadOnlySpan<Part> own = default) =>
        Straight(rig, frame, from, to, body, own, null, false);

    internal static bool Straight(ArmRig rig, in ArmFrame frame, in ArmPose from, in ArmPose to, IBodyClearance? body, ReadOnlySpan<Part> own, GraspTube? tube, bool grasp) {
        if (!(MathF.Max(Vector3.Distance(from.ElbowAt, to.ElbowAt), Vector3.Distance(from.WristAt, to.WristAt)) < StraightMost)) return false;
        var lies = Loose(frame, to, from);
        if (grasp) {
            // A straight change can put the palm through a tube even when the grips are close.
            for (int n = 1; n < 20; n++) {
                var test = Beside(rig, frame, to, lies, n * .05f);
                if (n % 2 == 0 && body != null && !ArmWay.ClearGrasp(rig, frame, test, body, own)) return false;
                if (tube == null) continue;
                for (int p = 0; p < ArmRig.PalmLimbs; p++)
                    if (tube.Gap(ArmPose.PalmSweep(rig, frame, p, test.WristAt, test.Hand)) < -ArmSolver.HandPress) return false;
            }
        }
        for (float share = .2f; share < .9f; share += .2f) {
            var arm = Beside(rig, frame, to, lies, share);
            if (!(ArmLimits.Keep(arm.Angles).Most <= JointsMost)) return false;
            if (!grasp && body?.Query(ArmPose.PalmSweep(rig, frame, 1, arm.WristAt, arm.Hand), own, .1f) is { } palm && !(palm.Gap - palm.Error >= -PalmMost)) return false;
        }
        return true;
    }

    /// <summary>The arm to show for the one that comes this frame.</summary>
    /// <param name="most">How much of what lies between the two may show: down to 0 where the arm goes out, so that nothing of it is left to jump.</param>
    /// <param name="pushed">Metres a second squared the one that comes is pushed by on purpose, as on an <see cref="ArmWay"/>: no jump.</param>
    public ArmPose Next(in ArmFrame frame, in ArmPose to, float seconds, float most = 1, float pushed = 0) {
        if (!to.Reaches || !frame.IsValid) {
            Release();
            return to;
        }
        if (!(seconds > 1e-5f)) return shown.Reaches ? shown : to;
        if (!shown.Reaches || seconds > .1f) {
            Release();
            return came = shown = to;
        }
        Apart goes = Between(came, to) * (1 / seconds), loose = Loose(frame, came, to) * (1 / seconds);
        float fade = MathF.Exp(-Fade * seconds);
        for (int i = 0; i < ArmRig.Fingers; i++) bent[i] = Vector2.Distance(to.Grip[i], came.Grip[i]) > Snap * seconds ? shown.Grip[i] - to.Grip[i] : bent[i] * fade;
        (came, at) = (to, frame);
        bool breaks = known ? (goes + camePace * -1).Size > Sudden * MathF.Max(1, 60 * seconds) + pushed * seconds : goes.Size > Leap;
        if (breaks) {
            // On as it went. What came last says nothing about where it goes from here. The choices together can swing the elbow wider on this
            // arm than on the last one: so much of their speed as makes the same step.
            var lies = Loose(frame, to, shown);
            float best = float.PositiveInfinity, keeps = 0;
            for (float k = 1; k >= 0; k -= .125f) {
                off = lies + pace * (k * seconds);
                var arm = Beside(1);
                float other = MathF.Max(Vector3.Distance(arm.ElbowAt - shown.ElbowAt, stepped.Elbow * seconds), Vector3.Distance(arm.WristAt - shown.WristAt, stepped.Wrist * seconds));
                if (other < best) (best, keeps) = (other, k);
            }
            pace *= keeps;
            off = lies + pace * seconds;
            float far = off.Size, fast = pace.Size;
            rate = Math.Clamp(MathF.Min(MathF.Sqrt(Push / MathF.Max(far, 1e-4f)), Push / (2 * MathF.Max(fast, 1e-4f))), Slow, Quick);
            known = false;
        } else {
            if (!known && off != default) {
                // The one that comes may go on after a jump: the faster the two go apart, the softer it is caught up with.
                offPace = pace + loose * -1;
                rate = Math.Clamp(MathF.Min(rate, Push / (2 * MathF.Max(offPace.Size, 1e-4f))), Slow, Quick);
            }
            known = true;
            var by = (offPace + off * rate) * seconds;
            float share = MathF.Exp(-rate * seconds);
            (off, offPace) = ((off + by) * share, (offPace + by * -rate) * share);
            if (off.Size < 1e-4f && offPace.Size < 2e-3f) off = offPace = default;
        }
        camePace = goes;
        var next = to;
        if (off == default) (part, partPace) = (1, 0);
        else {
            // Within the joints' limits: as far beside the one that comes as they let it, and there without a jerk either.
            float limit = MathF.Max(JointsMost, ArmLimits.Keep(to.Angles).Most), share = 1, past = 1;
            while (share > 0 && Past(Beside(share))) share = MathF.Max((past = share) - .125f, 0);
            for (int i = 0; i < 6 && past > share; i++) {
                float half = (share + past) / 2;
                if (Past(Beside(half))) past = half;
                else share = half;
            }
            if (breaks) (part, partPace) = (1, 0);
            float by = (partPace + (part - share) * Yield) * seconds, fades = MathF.Exp(-Yield * seconds);
            (part, partPace) = (share + (part - share + by) * fades, (partPace - by * Yield) * fades);
            next = Beside(part * most);

            bool Past(in ArmPose arm) => !(ArmLimits.Keep(arm.Angles).Most <= limit);
        }
        // No arm goes that fast, whatever comes: the rest of the way is made up for as any other.
        float goesBy = Step(next), may = Fastest * seconds;
        if (goesBy > may) {
            var (toward, by) = (Loose(frame, shown, next), may / goesBy);
            next = Beside(rig, frame, shown, toward, by);
            for (int i = 0; i < 4 && Step(next) > may * 1.05f; i++) next = Beside(rig, frame, shown, toward, by *= .6f);
            (off, part, partPace) = (Loose(frame, to, next), 1, 0);
            if (rate == 0) rate = Quick;
        }
        Eases = off != default;
        var grip = to.Grip;
        for (int i = 0; i < ArmRig.Fingers; i++) {
            if (bent[i].LengthSquared() < .01f) bent[i] = default;
            Eases |= bent[i] != default;
            grip[i] += bent[i];
        }
        next = next.With(grip, to.Opposed);
        pace = Loose(frame, shown, next) * (1 / seconds);
        stepped = ((next.ElbowAt - shown.ElbowAt) / seconds, (next.WristAt - shown.WristAt) / seconds);
        return shown = next;
    }

    float Step(in ArmPose to) => MathF.Max(ArmEase.About(to.Hand * Quaternion.Conjugate(shown.Hand)).Length() * Hand,
        MathF.Max(Vector3.Distance(shown.ElbowAt, to.ElbowAt), Vector3.Distance(shown.WristAt, to.WristAt)));

    ArmPose Beside(float share) => share > 0 ? Beside(rig, at, came, off, share) : came;

    static ArmPose Beside(ArmRig rig, in ArmFrame frame, in ArmPose arm, in Apart by, float share) =>
        ArmPose.Beside(rig, frame, arm, by.Wrist * share, by.Hand * share, by.Collar * share, by.Elbow * share, by.Flat * share);

    // Wrists as if the arms stretched evenly all the way: added on to an arm, it stops short of straight as softly as any.
    static Apart Loose(in ArmFrame frame, in ArmPose from, in ArmPose to) =>
        Between(from, to) with { Wrist = to.Loose(frame, out float flat) - from.Loose(frame, out float was), Flat = flat - was };

    static Apart Between(in ArmPose from, in ArmPose to) => new(to.WristAt - from.WristAt, ArmEase.About(to.Hand * Quaternion.Conjugate(from.Hand)),
        ArmEase.About(to.Collar * Quaternion.Conjugate(from.Collar)), ArmEase.Round(from, to) * ArmRig.Degree);
}

public readonly partial struct ArmPose {
    /// <summary>An arm a little beside another one: its wrist moved, hand and collarbone turned, the elbow round the arm, radians, and so much flatter.</summary>
    internal static ArmPose Beside(ArmRig rig, in ArmFrame frame, in ArmPose arm, Vector3 wrist, Vector3 hand, Vector3 collar, float elbow, float flatter) {
        var by = new ArmPose(arm.Setting, arm.Angles, arm.ShoulderAt, arm.ElbowAt, arm.WristAt, Quaternion.Normalize(Turn(collar) * arm.Collar), arm.Upper, arm.Fore,
            Quaternion.Normalize(Turn(hand) * arm.Hand));
        return Between(rig, frame, by, by, arm.Loose(frame, out _) + wrist, elbow, 1, flatter: flatter).With(arm.Grip, arm.Opposed);

        static Quaternion Turn(Vector3 v) => v.Length() is > 1e-7f and var angle ? Quaternion.CreateFromAxisAngle(v / angle, angle) : Quaternion.Identity;
    }
}
