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
    Vector3? support;        // the point carrying a held hand, in the owner's body frame
    ArmPose gliding, contact;  // the stroke before and after pressing against the skin
    Vector3 lifting;         // how fast the skin lifts the wrist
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

    /// <summary>For a stroke, the last bound skin. Keep this surface with its exclusions unchanged through Next.</summary>
    public PointSurface? Stroke { private get; set; }

    /// <summary>Follow small changes to a planted grip continuously, including motion over triangle edges.</summary>
    public bool Planted { private get; set; }

    /// <summary>Metres a second the shown elbow, wrist and fingertips go at most.</summary>
    const float Fastest = 5;
    // Allow a hand to catch up with a stroke at half again its sliding speed. Keep the same limit
    // through a change of arm, including the turn measured at the fingertips.
    internal const float Sliding = ArmSlide.SpeedMost * 1.5f;

    public void Release() {
        Eases = false;
        support = null;
        Stroke = null;
        Planted = false;
        came = shown = gliding = contact = default;
        off = offPace = pace = camePace = default;
        stepped = default;
        bent = default;
        known = false;
    }

    /// <summary>What comes next sets out from the arm as it is shown, from a stand, as on an <see cref="ArmWay"/> looked for from there. The shown one may still be moving.</summary>
    public void Anew() {
        support = null;
        FromShown();
    }

    void FromShown() {
        if (contact.Reaches) (shown, gliding, contact) = (contact, default, default);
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

    // A hand already on the skin has only the give of a sliding palm. Check both edges too, along the same
    // interpolation as Next: two legal endpoints can put a turning palm well inside a curved body in between.
    internal static bool Slides(ArmRig rig, in ArmFrame frame, in ArmPose from, in ArmPose to, IBodyClearance body, ReadOnlySpan<Part> own, out int queries) {
        queries = 0;
        if (!from.Reaches || !to.Reaches || !Straight(rig, frame, from, to)) return false;
        var lies = Loose(frame, to, from);
        int steps = Math.Clamp((int)MathF.Ceiling(lies.Size / .01f), 2, 40);
        for (int i = 1; i < steps; i++) {
            float share = (float)i / steps;
            var arm = Beside(rig, frame, to, lies, share);
            for (int p = -ArmRig.PalmLimbs; p < ArmRig.Fingers; p++) {
                float allowed = (p < 0 ? ArmSolver.PalmPress : ArmSolver.HandPress) + ArmEase.Give;
                var sweep = p < 0 ? ArmPose.PalmSweep(rig, frame, ~p, arm.WristAt, arm.Hand)
                    : ArmPose.FingerSweep(rig, frame, p, 1, Vector2.Lerp(to.Grip[p], from.Grip[p], share), arm.WristAt, arm.Hand, arm.Opposed);
                var c = body.Query(sweep, own, allowed);
                queries++;
                if (!(c.Gap - c.Error >= -allowed)) return false;
            }
        }
        return true;
    }

    /// <summary>After Next followed the old grip, measure the next frame's motion from the new grip on the same body, in world metres.</summary>
    public void FollowFrom(in ArmFrame frame, Vector3 point) {
        if (support != null) support = frame.ToBody(point);
    }

    /// <summary>The arm to show for the one that comes this frame.</summary>
    /// <param name="most">How much of what lies between the two may show: down to 0 where the arm goes out, so that nothing of it is left to jump.</param>
    /// <param name="pushed">Metres a second squared the one that comes is pushed by on purpose, as on an <see cref="ArmWay"/>: no jump.</param>
    /// <param name="heldAt">The previous grip's spot on the moving body now, in world metres. Omit without a common contact.</param>
    public ArmPose Next(in ArmFrame frame, in ArmPose to, float seconds, float most = 1, float pushed = 0, Vector3? heldAt = null) =>
        Next(frame, to, seconds, most, pushed, heldAt, 1);

    internal ArmPose Next(in ArmFrame frame, in ArmPose to, float seconds, float most, float pushed, Vector3? heldAt, float playback) {
        if (!to.Reaches || !frame.IsValid) {
            Release();
            return to;
        }
        if (!(seconds > 1e-5f)) return contact.Reaches ? contact : shown.Reaches ? shown : to;
        // Enter and leave a stroke from the hand on screen. Taking the first step into the skin
        // as a free velocity would carry the wrist through the body when the input stops.
        // A stroke can begin while the same skin still carries the arm.
        if ((Stroke != null) != contact.Reaches) FromShown();
        Vector3? on = heldAt is { } point ? frame.ToBody(point) : null;
        if (!shown.Reaches || seconds > .1f) {
            Release();
            support = on;
            return came = shown = to;
        }
        // An animation sampled less often than we draw it repeatedly stops and starts. Its motion
        // belongs to the skin. Ease only changes of the arm relative to that moving grip.
        if (support is { } last && on is { } now && (now - last) is var shift &&
            shift.LengthSquared() > 0 && shift.LengthSquared() <= Fastest * Fastest * seconds * seconds) {
            came = ArmPose.Beside(rig, frame, came, shift, default, default, 0, 0);
            shown = ArmPose.Beside(rig, frame, shown, shift, default, default, 0, 0);
            if (contact.Reaches) contact = ArmPose.Beside(rig, frame, contact, shift, default, default, 0, 0);
            if (gliding.Reaches) gliding = ArmPose.Beside(rig, frame, gliding, shift, default, default, 0, 0);
        }
        support = on;
        Apart goes = Between(came, to) * (1 / seconds), loose = Loose(frame, came, to) * (1 / seconds);
        float fade = MathF.Exp(-Fade * seconds);
        for (int i = 0; i < ArmRig.Fingers; i++) {
            // A new sample under a sliding finger may change the bend by just a few
            // degrees. Passing all those steps through directly makes it chatter.
            if (Planted) bent[i] = (shown.Grip[i] - to.Grip[i]) * fade;
            else bent[i] = Vector2.Distance(to.Grip[i], came.Grip[i]) > Snap * seconds ? shown.Grip[i] - to.Grip[i] : bent[i] * fade;
        }
        (came, at) = (to, frame);
        bool breaks = known ? (goes + camePace * -1).Size > Sudden * MathF.Max(1, 60 * seconds) + pushed * seconds : goes.Size > Leap * playback;
        bool slide = Planted && Stroke != null;
        if (breaks && !slide) {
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
            if (slide) {
                // A new triangle can tip the palm even when the pointer has hardly moved.
                // Track the target relative to the moving support at every sample, with
                // the same spring through starts, stops and changes of triangle.
                off = Loose(frame, to, shown);
                offPace = pace;
                rate = Quick;
            } else if (!known && off != default) {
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
            if (breaks && !slide) (part, partPace) = (1, 0);
            float by = (partPace + (part - share) * Yield) * seconds, fades = MathF.Exp(-Yield * seconds);
            (part, partPace) = (share + (part - share + by) * fades, (partPace - by * Yield) * fades);
            next = Beside(part * most);

            bool Past(in ArmPose arm) => !(ArmLimits.Keep(arm.Angles).Most <= limit);
        }
        // A timed way can run on a faster clock. Unplanned changes still have the ordinary limit.
        float stride = Fastest * seconds * playback;
        if (Step(shown, next) > stride) {
            next = Limited(frame, shown, next, stride);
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
        var was = shown;
        shown = next;
        if (Stroke is not { } skin) return shown;
        // Keep the lift separate from the arm's velocity. A seam under one finger must not
        // change the direction of the whole stroke for one frame.
        if (!contact.Reaches) (contact, gliding, lifting) = (was, was, default);
        float may = Sliding * seconds;
        var priorLift = contact.WristAt - gliding.WristAt;
        gliding = Limited(frame, gliding, next, may);
        var clear = gliding;
        Clear(frame, skin, ref clear);
        var lift = clear.WristAt - gliding.WristAt;
        var error = priorLift - lift;
        var change = (lifting + error * ArmEase.Rate) * seconds;
        float decay = MathF.Exp(-ArmEase.Rate * seconds);
        lifting = (lifting - change * ArmEase.Rate) * decay;
        lift += (error + change) * decay;
        var pressed = lift.LengthSquared() < 1e-10f ? gliding : ArmPose.Beside(rig, frame, gliding, lift, default, default, 0, 0);
        contact = Limited(frame, contact, pressed, may);
        Eases |= Step(contact, shown) > 1e-5f;
        return contact;
    }

    ArmPose Limited(in ArmFrame frame, in ArmPose from, in ArmPose to, float may) {
        float step = Step(from, to);
        if (!(step > may)) return to;
        var (toward, by) = (Loose(frame, from, to), may / step);
        var arm = Beside(rig, frame, from, toward, by);
        for (int i = 0; i < 4 && Step(from, arm) > may * 1.05f; i++) arm = Beside(rig, frame, from, toward, by *= .6f);
        return arm.With(to.Grip, to.Opposed);
    }

    // Even when both poses are clear, the chord between them cuts into a convex surface. Check the palm
    // and the fingertips after easing, moving the wrist only as much as the worst contact requires.
    void Clear(in ArmFrame frame, PointSurface skin, ref ArmPose arm) {
        var test = arm;
        float best = float.PositiveInfinity;
        for (int step = 0; step <= 3; step++) {
            float deep = 0;
            Vector3 at = default;
            for (int i = -ArmRig.PalmLimbs; i < (Planted ? 2 : 1) * ArmRig.Fingers; i++) {
                int finger = i % ArmRig.Fingers;
                var sweep = i < 0 ? ArmPose.PalmSweep(rig, frame, ~i, test.WristAt, test.Hand)
                    : ArmPose.FingerSweep(rig, frame, finger, i < ArmRig.Fingers ? 1 : 0, test.Grip[finger], test.WristAt, test.Hand, test.Opposed, fullThumb: Planted);
                var room = skin.Query(sweep, skin.Excluded, .1f);
                float into = room.Error - room.Gap - (i < 0 ? ArmSolver.PalmPress : ArmSolver.HandPress);
                if (into > deep) (deep, at) = (into, (sweep.A + sweep.B) * .5f);
            }
            if (!(deep < best)) return;
            if (step > 0) arm = test;
            if (step == 3 || deep <= 0) return;
            best = deep;
            var back = -Vector3.Transform(rig.PalmSide, frame.Turn * arm.Hand);
            var away = skin.Skin(at, back, .02f)?.Facing ?? back;
            var by = Vector3.Transform(away, Quaternion.Conjugate(frame.Turn)) * deep;
            test = ArmPose.Beside(rig, frame, arm, by, default, default, 0, 0);
            if (!(ArmLimits.Keep(test.Angles).Most <= MathF.Max(JointsMost, ArmLimits.Keep(arm.Angles).Most))) return;
        }
    }

    internal static float Step(in ArmPose shown, in ArmPose to) => MathF.Max(ArmEase.About(to.Hand * Quaternion.Conjugate(shown.Hand)).Length() * Hand,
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
