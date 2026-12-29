using System.Numerics;

namespace Ape;

// A hand that nobody moves any more. The skin under it swells and falls with every breath and every step of an emote. A hand that is fitted to it
// anew in every frame flaps with it, so at rest it stays as it lies: flesh gives a little more, what is still too much makes it give way by just that,
// and it comes down again only by what has been free all along for longer than most emotes take to come round.
public sealed partial class ArmSolver {
    const float RestGive = .006f;    // metres deeper than a moving one that the palm and the fingers of a resting hand may press in
    const float FirmSpeed = .05f;    // metres a second at which that ends when the hand is moved again
    const float RestSpan = 2.5f;     // seconds: what has been free for one to two of these is free
    const float Hovers = .003f;      // metres free all along that are worth coming down for
    const float SinkSpeed = .02f, FoldSpeed = 20; // metres and degrees a second at which it does
    const float Slackness = 8;       // degrees a resting arm is off its best before it goes after it

    /// <summary>The least a value has been over the last while.</summary>
    struct Least {
        float before, now;
        public static readonly Least Unknown = new() { before = float.NegativeInfinity, now = float.PositiveInfinity };
        /// <summary>Negative infinity until it has been watched for long enough.</summary>
        public readonly float Of => MathF.Min(before, now);
        public void Add(float value) => now = MathF.Min(now, value);
        public void Turn() => (before, now) = (now, float.PositiveInfinity);
    }

    bool rests;
    float soft, softer;    // metres deeper than its usual press the hand may be, and in the last frame
    float spanned;         // seconds of the span that is being watched
    float floor = float.PositiveInfinity; // the lift the palm comes down to
    float lay, keepBend;   // its lift in the last frame, and the bend it leaves the arm
    Grip folds;            // what the fingers bend further to by and by
    int folding;           // which of them do
    readonly float[] handOff = new float[ArmRig.Fingers], restOff = new float[ArmRig.Fingers]; // metres each fingertip is off the skin: of the hand just tested, and as held
    readonly Least[] free = new Least[ArmRig.Fingers];
    Least hung = Least.Unknown, amiss = Least.Unknown;

    /// <summary>How far the palm of a resting hand has hung over the skin all along, metres. Of one that isn't resting, how far it does now.</summary>
    internal float Hung => rests ? MathF.Max(hung.Of, 0) : Aloft;
    /// <summary>How far a resting hand has been from lying as well as it could all along: over the skin, and its arm in the body.</summary>
    internal float Amiss => MathF.Max(amiss.Of, 0);

    /// <summary>Before a frame's tries: whether nobody has moved the hand for a while.</summary>
    /// <param name="bend">Degrees of bend that a palm coming down leaves the arm.</param>
    internal void Rest(bool now, float seconds, float bend) {
        keepBend = bend;
        if (now && !rests) Watch();
        rests = now;
        softer = soft;
        soft = now ? RestGive : MathF.Max(soft - FirmSpeed * seconds, 0);
        if (!now) (floor, folding) = (float.PositiveInfinity, 0);
    }

    internal bool Rests => rests;
    /// <summary>Metres deeper than a moving one's that the hand may be.</summary>
    internal float Soft { get => soft; set => soft = value; }


    /// <summary>As deep as before this frame, when that was deeper.</summary>
    internal bool Soften() {
        if (!(softer > soft)) return false;
        soft = softer;
        return true;
    }

    /// <summary>The way the fingers count from has been turned like that, by no more than takes a hand along.</summary>
    internal void Carry(Vector3 from, Vector3 to) {
        if (Vector3.Dot(from, to) > FollowsMost) fingers = Vector3.Normalize(Vector3.Transform(fingers, ArmPose.Shortest(from, to)));
    }
    static readonly float FollowsMost = MathF.Cos(FollowMost * ArmRig.Degree);

    void Watch() {
        spanned = 0;
        (hung, amiss) = (Least.Unknown, Least.Unknown);
        free.AsSpan().Fill(Least.Unknown);
    }

    /// <summary>After a frame in which it was held.</summary>
    internal void Rested(in ArmFrame frame, IBodyClearance body, ReadOnlySpan<Part> own, float seconds) {
        if (!rests) return;
        if (setting.Lift > lay + 1e-5f) floor = float.PositiveInfinity; // pushed up again: from there it has to be free all along anew
        lay = setting.Lift;
        for (int i = 0; i < ArmRig.Fingers; i++) {
            free[i].Add(restOff[i]);
            if ((folding >> i & 1) == 0) continue;
            // On with it, as long as nothing comes in its way.
            var bend = grip[i];
            float left = Vector2.Distance(bend, folds[i]), by = FoldSpeed * seconds;
            bend = left <= by ? folds[i] : bend + (folds[i] - bend) * (by / left);
            if (left <= by) folding &= ~(1 << i);
            var (first, second) = FingerGaps(frame, i, bend, Pose.WristAt, Pose.Hand, body, own);
            if (MathF.Min(first, second) >= -Deep) (grip[i], sound[i]) = (bend, bend);
            else folding &= ~(1 << i);
        }
        Pose = Pose.With(grip);
        hung.Add(Aloft);
        amiss.Add(Aloft + MathF.Max(-Room, 0));
        if ((spanned += seconds) < RestSpan) return;
        spanned = 0;
        hung.Turn();
        amiss.Turn();
        // The palm first: the fingers lie otherwise under it.
        bool sinks = hung.Of > Hovers;
        if (sinks) floor = MathF.Max(setting.Lift - hung.Of, 0);
        for (int i = 0; i < ArmRig.Fingers; i++) {
            free[i].Turn();
            if (sinks || !(free[i].Of > Hovers)) continue;
            bool meets = Meets(frame, i, grip[i], Pose.WristAt, Pose.Hand, body, own, out _);
            reaching = reaching & ~(1 << i) | (meets ? 1 << i : 0);
            var (past, all) = Lengths(frame, i);
            var to = grip[i];
            Close(ref to, free[i].Of, free[i].Of, all, past, meets ? Most(i) : new(Relaxed), 90);
            if (to == grip[i]) continue;
            folds[i] = to;
            folding |= 1 << i;
            free[i] = Least.Unknown;
        }
        if (sinks) free.AsSpan().Fill(Least.Unknown);
    }

    // The palm of a resting hand a little lower, where there has been room for it all along.
    bool Sink(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before, float seconds) {
        if (!(s.Lift > floor)) return false;
        var pose = ArmPose.Build(rig, frame, seat, s with { Lift = MathF.Max(s.Lift - SinkSpeed * seconds, floor) });
        bool bent = pose.Angles.Bend >= MathF.Min(before.Angles.Bend, keepBend);
        if (bent && Near(before, pose) && Judge(frame, seat, pose, body, own, armRoom < Reserve ? float.NegativeInfinity : Reserve, 0, out var lies)) {
            Accept(pose, lies);
            if (setting.Lift <= floor) {
                floor = float.PositiveInfinity;
                Watch();
            }
            return true;
        }
        floor = float.PositiveInfinity;
        return false;
    }

    // From the middle joint to the fingertip, and from the knuckle all the way.
    (float Past, float All) Lengths(in ArmFrame frame, int finger) {
        var size = frame.Fingers[finger].X;
        var tip = rig.FingerLimbs[finger * 2 + 1];
        float past = (Vector3.Distance(tip.B, rig.Middles[finger]) + tip.RadiusB) * size;
        return (past, Vector3.Distance(rig.Middles[finger], rig.Knuckles[finger]) * size + past);
    }

    // A finger of a resting hand: as it is. One that is pushed goes back by just that.
    bool Stays(in ArmFrame frame, int finger, ref Vector2 bend, Vector3 wrist, Quaternion hand, IBodyClearance body, ReadOnlySpan<Part> own) {
        var (past, all) = Lengths(frame, finger);
        float open = finger == ArmRig.Fingers - 1 ? -ThumbOpen : -OpenMost;
        for (int round = 0; ; round++) {
            var (first, second) = FingerGaps(frame, finger, bend, wrist, hand, body, own);
            float least = MathF.Min(first, second);
            if (!float.IsFinite(least)) return false;
            bendRoom = least - fingerError + HandPress + soft + Give;
            handOff[finger] = second;
            if (bendRoom >= 0) return true;
            if (round == 6) return false;
            var before = bend;
            float by = (5e-4f - bendRoom) / ArmRig.Degree * (1 + round * .5f);
            if (second <= first && bend.Y > 0) bend.Y = MathF.Max(0, bend.Y - by / past);
            else bend.X = MathF.Max(open, bend.X - by / all);
            if (bend == before) return false;
        }
    }
}
