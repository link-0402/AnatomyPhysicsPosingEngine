using System.Numerics;

namespace Ape;

/// <summary>
/// The choices a hand has that reaches out: its palm turned about the line of the arm from the natural way, degrees (positive: further
/// down, negative: the thumb up), and its fingertips kept off the skin, metres.
/// </summary>
public readonly record struct ArmReach(float Roll, float Lift);

/// <summary>
/// A hand that reaches out for a spot no arm can lay its palm on: its fingertips there, or as near as they get. The further off the spot, the straighter
/// the arm and the hand on it; the nearer, the more the fingers lie on the skin. A closed form that moves as evenly as what it is asked,
/// to be made anew on every frame. It knows the joints and nothing of the bodies: <see cref="Free"/> asks about those.
/// </summary>
public sealed partial class ArmRig {
    const float Stretch = .98f, Softly = .9f;    // of its length: as straight as it gets, and from where on it gets there by less and less
    const float TipBack = 60, TipDown = -30;     // degrees the hand bends back at most, and the other way
    const float RollMost = 65, BendMost = .85f;  // degrees it turns about the forearm, and of the wrist's limits
    const float Deep = .03f, HandDeep = .012f;   // metres it may be in a body, the arm and the hand
    const float RollGain = .005f;                // metres nearer it has to get for the palm to be turned
    internal static readonly ArmReach[] Reaches = [.. from roll in new[] { 0, 40, -40 } from lift in new[] { 0, .02f, .04f } select new ArmReach(roll, lift)];
    static readonly Vector2[] loose = [new(8, 12), new(10, 14), new(12, 16), new(14, 18), new(6, 12)]; // the fingers of a hand at ease, the thumb last

    /// <param name="shortBy">Metres the middle fingertip is off the spot.</param>
    /// <returns>Does not reach where the joints have no such arm.</returns>
    public ArmPose Toward(in ArmFrame frame, in ArmAsk ask, ArmReach how, out float shortBy) {
        shortBy = float.PositiveInfinity;
        if (!frame.IsValid || !(ask.Outward.LengthSquared() > 1e-12f) || !float.IsFinite(ask.Outward.LengthSquared() + ask.Spot.LengthSquared())) return default;
        var outward = Vector3.Normalize(Vector3.Transform(ask.Outward, Quaternion.Conjugate(frame.Turn)));
        var grip = new Grip();
        for (int i = 0; i < Fingers; i++) grip[i] = loose[i];
        var end = ArmPose.FingerSweep(this, frame, 1, 1, grip[1], default, Quaternion.Identity);
        var tip = frame.ToBody(end.B);
        var spot = frame.ToBody(ask.Spot) + outward * end.RadiusB;
        var goal = spot + outward * how.Lift;
        // An arm held out ahead has its palm down and in, one held out another way as if it had been taken there.
        var ease = new Vector3(-.6f * Out, -.8f, 0);
        var arm = default(ArmPose);
        var wrist = goal;
        // The collarbone goes with the wrist and the wrist with the hand: round by round, the last with the hand as the forearm lets it be.
        for (int i = 0; i < 4; i++) {
            var shoulder = ArmPose.Shoulder(this, frame, wrist);
            Quaternion hand;
            if (i < 3) {
                var way = goal - shoulder;
                float off = way.Length(), length = tip.Length();
                if (!(off > .05f)) return default;
                way /= off;
                // The palm somewhat toward the skin with the hand on from the arm, and bent back for the rest of it: by what there is to spare.
                var palm = Vector3.Transform(ease, ArmPose.Shortest(Vector3.UnitZ, way)) * 1.3f - (outward - way * Vector3.Dot(outward, way));
                palm = Vector3.Transform(Vector3.Normalize(palm), Quaternion.CreateFromAxisAngle(way, how.Roll * Out * Degree));
                float spare = MathF.Max(0, ((frame.Upper + frame.Fore) * Stretch + length - off) / length);
                float lies = MathF.Atan2(-Vector3.Dot(way, outward), MathF.Max(-Vector3.Dot(palm, outward), .2f)) / Degree;
                float bent = Math.Clamp(lies, TipDown, TipBack) * MathF.Min(1, 1.5f * spare * spare / (spare + .1f));
                var (sin, cos) = MathF.SinCos(bent * Degree);
                hand = Basis(way * cos - palm * sin, palm * cos + way * sin) * PalmTurn;
            } else hand = arm.Eased(this, RollMost, BendMost);
            wrist = Near(goal - Vector3.Transform(tip, hand), shoulder, frame);
            arm = ArmPose.Build(this, frame, wrist, hand, default, true);
            if (!arm.Reaches) return default;
        }
        if (!(ArmLimits.Take(arm.Angles).Most <= 1) && !Swung(frame, ref arm)) return default;
        shortBy = Vector3.Distance(arm.WristAt + Vector3.Transform(tip, arm.Hand), spot);
        return arm.With(grip);
    }

    /// <summary>The choices with which its fingertips get nearest to the spot while it is out of the bodies. None: there are no such.</summary>
    /// <param name="most">Metres they may be off it, less than that.</param>
    /// <param name="shortBy">Metres they are.</param>
    public ArmReach? Toward(in ArmFrame frame, in ArmAsk ask, IBodyClearance body, ReadOnlySpan<Part> own, float most, out float shortBy) {
        ArmReach? best = null;
        shortBy = most;
        foreach (var how in Reaches) {
            var arm = Toward(frame, ask, how, out float off);
            if (!arm.Reaches || off + (how.Roll == 0 ? 0 : RollGain) >= shortBy || !Free(frame, arm, body, own)) continue;
            (best, shortBy) = (how, off);
        }
        return best;
    }

    /// <summary>Whether an arm that reaches out is out of the bodies, but for what flesh gives.</summary>
    /// <param name="more">Metres it may be deeper than one that is taken: for one that is there already.</param>
    public bool Free(in ArmFrame frame, in ArmPose arm, IBodyClearance body, ReadOnlySpan<Part> own, float more = 0) {
        if (!arm.Reaches) return false;
        for (int i = 0; i < 3 + PalmLimbs + Fingers * 2; i++) {
            int f = i - 3 - PalmLimbs;
            var sweep = i == 0 ? arm.ForeSweep(this, frame) : i == 1 ? arm.UpperSweep(this, frame) : i == 2 ? arm.WristSweep(this, frame)
                : f < 0 ? ArmPose.PalmSweep(this, frame, i - 3, arm.WristAt, arm.Hand) : ArmPose.FingerSweep(this, frame, f / 2, f % 2, arm.Grip[f / 2], arm.WristAt, arm.Hand, arm.Opposed);
            float deep = (i < 3 ? Deep : HandDeep) + more;
            var c = body.Query(sweep, own, deep + .01f);
            if (!(c.Quality == Quality.ProvenClear && c.Gap - c.Error >= -deep)) return false;
        }
        return true;
    }

    // No arm is stretched all the way, nor stops at once where it can't go on.
    static Vector3 Near(Vector3 wrist, Vector3 shoulder, in ArmFrame frame) {
        var way = wrist - shoulder;
        float off = way.Length(), from = (frame.Upper + frame.Fore) * Softly, more = (frame.Upper + frame.Fore) * (Stretch - Softly);
        return off <= from ? wrist : shoulder + way / off * (from + more * (1 - MathF.Exp((from - off) / more)));
    }

    // The elbow round to where the joints allow it, no further than it has to.
    bool Swung(in ArmFrame frame, ref ArmPose arm) {
        for (int swing = 10; swing <= 90; swing += 10)
            foreach (int side in (ReadOnlySpan<int>)[1, -1]) {
                var was = arm;
                if (!Fits(swing * side, was, frame, out var there)) continue;
                float least = swing - 10, most = swing;
                for (int i = 0; i < 5; i++) {
                    float half = (least + most) / 2;
                    if (Fits(half * side, was, frame, out var nearer)) (most, there) = (half, nearer);
                    else least = half;
                }
                arm = there;
                return true;
            }
        return false;

        bool Fits(float swing, in ArmPose of, in ArmFrame frame, out ArmPose there) =>
            (there = ArmPose.Build(this, frame, of.WristAt, of.Hand, new(0, swing, 0, 0), true)).Reaches && ArmLimits.Take(there.Angles).Most <= 1;
    }
}

public readonly partial struct ArmPose {
    /// <summary>Where the shoulder goes with the wrist there, body space.</summary>
    internal static Vector3 Shoulder(ArmRig rig, in ArmFrame frame, Vector3 wrist) => Vector3.Transform(frame.Shoulder, Collared(rig, frame, wrist, default));

    /// <summary>The hand on this forearm, turned and bent no further than so many degrees and so much of the wrist's limits.</summary>
    internal Quaternion Eased(ArmRig rig, float roll, float bend) {
        var wrist = Wrist(rig, Fore, Hand);
        float most = roll * ArmRig.Degree, strain = ArmLimits.Take(Angles with { HandRoll = 0 }).Wrist;
        if (MathF.Abs(wrist.X) <= most && strain <= bend) return Hand;
        float by = MathF.Min(1, bend / MathF.Max(strain, 1e-3f));
        return Jointed(rig, Fore, new(Math.Clamp(wrist.X, -most, most), wrist.Y * by, wrist.Z * by));
    }
}
