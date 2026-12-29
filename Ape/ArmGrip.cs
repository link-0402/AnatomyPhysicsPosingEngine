using System.Numerics;

namespace Ape;

// The hand on the skin: how the palm tips and how each finger bends until it touches.
public sealed partial class ArmSolver {
    // Metres. A finger closes until it lies Pressed in the skin and stays from where it touches it. One deeper than Deep is
    // bent back. Where skin curves the body's answer is a few millimetres too near: a finger that only just touched would hover.
    const float Pressed = .001f, Deep = .0017f, AtSkin = .003f, Sunk = .02f;
    const float FirstMost = 70, SecondMost = 85, OpenMost = 24, ThumbOpen = 36, ThumbMost = 30, ThumbTip = 40; // degrees
    const float Relaxed = 12;       // a finger with nothing in reach
    const float FingerSpeed = 150;  // degrees a second while closing
    const float TiltMost = 20, TiltSpeed = 40, TiltEase = 2.5f;
    const int LookEvery = 8;        // frames between two looks for skin in a finger's reach, and at how the palm lies

    // As held: the bends, and which fingers have something to touch.
    Grip grip;
    int reaching, looked, beat;
    internal bool Reaches(int finger) => (reaching >> finger & 1) != 0;
    Vector2 level; // how the palm should tip: pitch and rock

    static Vector2 Most(int finger) => finger == ArmRig.Fingers - 1 ? new(ThumbMost, ThumbTip) : new(FirstMost, SecondMost);

    // How far a finger's two limbs are from the skin, negative inside. Not a number when the body doesn't say.
    (float First, float Second) FingerGaps(in ArmFrame frame, int finger, Vector2 bend, Vector3 wrist, Quaternion hand, IBodyClearance body, ReadOnlySpan<Part> own) {
        Queries += 2;
        // Asked with more press-in than allowed, or a deep one would only say that it is too deep.
        var second = body.Query(ArmPose.FingerSweep(rig, frame, finger, 1, bend, wrist, hand), own, Sunk);
        var first = body.Query(ArmPose.FingerSweep(rig, frame, finger, 0, bend, wrist, hand), own, Sunk);
        fingerError = MathF.Max(first.Error, second.Error);
        return (first.Gap, second.Gap);
    }

    float fingerError;
    // What a finger lying so could still press in, and of all five the least: of the hand just tested, and as held.
    float bendRoom, handFingers, fingerRoom;

    // The bends that were tested last, before the fingers closed on from them. A finger that closed into what was free before met one of
    // the places where the body's answer jumps: it goes back there and stays, until the hand has moved.
    Grip sound, handSound;
    int shut, handShut;
    Vector3 shutAt;
    const float Elsewhere = .005f; // metres

    /// <summary>
    /// Bend one finger to the skin from how it was, no faster than a given turn, or back at once when it is deeper than allowed. A turn
    /// moves no part of it further than its length allows, so closing by the gap over the length never goes in.
    /// </summary>
    /// <returns>Whether it may lie so.</returns>
    bool Bend(in ArmFrame frame, int finger, ref Vector2 bend, float most, Vector3 wrist, Quaternion hand, IBodyClearance body, ReadOnlySpan<Part> own) {
        var size = frame.Fingers[finger].X;
        var tip = rig.FingerLimbs[finger * 2 + 1];
        float past = (Vector3.Distance(tip.B, rig.Middles[finger]) + tip.RadiusB) * size;
        float all = Vector3.Distance(rig.Middles[finger], rig.Knuckles[finger]) * size + past;
        float open = finger == ArmRig.Fingers - 1 ? -ThumbOpen : -OpenMost;
        for (int round = 0; ; round++) {
            var (first, second) = FingerGaps(frame, finger, bend, wrist, hand, body, own);
            float least = MathF.Min(first, second);
            if (!float.IsFinite(least)) return false;
            bendRoom = least - fingerError + HandPress;
            bool may = bendRoom >= 0;
            if (least < -Deep && round < 6 && !(may && most > 0)) {
                var before = bend;
                if (round == 0 && most > 0 && bend != sound[finger]) {
                    bend = sound[finger];
                    handShut |= 1 << finger;
                    continue;
                }
                // The joint that brought it in goes back first. A little more than needed: the skin curves. While held first no further
                // than it has to, or it would close again at once.
                bool gentle = most > 0 && round < 3;
                float spare = gentle ? Deep * .9f : 0, more = gentle ? 0 : .02f;
                if (second < -Deep && bend.Y > 0) bend.Y = MathF.Max(0, bend.Y + ((second + spare) / past - more) / ArmRig.Degree * 1.2f);
                else bend.X = MathF.Max(open, bend.X + ((least + spare) / all - more) / ArmRig.Degree * 1.2f);
                if (bend != before) continue;
            }
            if (!may) return false;
            if (!(most > 0)) return true;
            handSound[finger] = bend;
            if (round > 0) return true;
            if (least < -Deep) {
                var before = bend;
                if (second < -Deep && bend.Y > 0) bend.Y = MathF.Max(0, bend.Y - MathF.Min((-second - Deep * .9f) / past / ArmRig.Degree, most));
                else bend.X = MathF.Max(open, bend.X - MathF.Min((-least - Deep * .9f) / all / ArmRig.Degree, most));
                // Not when that way is no way out: something may lie behind it.
                (first, second) = FingerGaps(frame, finger, bend, wrist, hand, body, own);
                if (MathF.Min(first, second) >= least) bendRoom = MathF.Min(first, second) - fingerError + HandPress;
                else bend = before;
                return true;
            }
            if (!(second > 0) || (handShut >> finger & 1) != 0) return true;
            var limit = (reaching >> finger & 1) != 0 ? Most(finger) : new(Relaxed);
            var tested = bend;
            Close(ref bend, first, second, all, past, limit, most);
            if (bend == tested) return true;
            (first, second) = FingerGaps(frame, finger, bend, wrist, hand, body, own);
            if (MathF.Min(first, second) >= -Deep) {
                bendRoom = MathF.Min(first, second) - fingerError + HandPress;
                return true;
            }
            bend = tested;
            handShut |= 1 << finger;
            return true;
        }
    }

    // One step toward the skin. Both joints together while the first part is free, then the second alone.
    static void Close(ref Vector2 bend, float first, float second, float all, float past, Vector2 limit, float most) {
        if (first > 0 && bend.X < limit.X) {
            float by = MathF.Min((MathF.Min(first, second) + Pressed) / (all + past) / ArmRig.Degree, most);
            bend = new(MathF.Min(bend.X + by, limit.X), bend.Y < limit.Y ? MathF.Min(bend.Y + by, limit.Y) : bend.Y);
        } else if (bend.Y < limit.Y) bend.Y = MathF.Min(bend.Y + MathF.Min((second + Pressed) / past / ArmRig.Degree, most), limit.Y);
    }

    // Find the finished grip for both the preview and the end of the approach.
    // ArmWay opens it for travel. Refit only digits that have lost contact.
    internal bool FitGrip(in ArmFrame frame, in ArmPose arm, IBodyClearance body, ReadOnlySpan<Part> own, out Grip fitted) {
        fitted = arm.Grip;
        handShut = reaching = 0;
        for (int i = 0; i < ArmRig.Fingers; i++) {
            ref var bend = ref fitted[i];
            var (first, second) = FingerGaps(frame, i, bend, arm.WristAt, arm.Hand, body, own);
            float least = MathF.Min(first, second);
            // Deep is the target when closing. Once resting, keep the same two angles
            // as long as both links are within the measured compression allowance.
            if (least - fingerError >= -HandPress && second <= AtSkin) continue;

            // Keep the joint distribution as the patch moves. Opening both joints
            // to refit a small change can swap which phalanx carries the contact.
            if (bend != default && Bend(frame, i, ref bend, 0, arm.WristAt, arm.Hand, body, own) &&
                Meets(frame, i, bend, arm.WristAt, arm.Hand, body, own, out var continued)) {
                bend = continued;
                continue;
            }
            // A fold can run out before the tip reaches it. Try again from open.
            bend = default;
            if (!Bend(frame, i, ref bend, 0, arm.WristAt, arm.Hand, body, own)) return false;
            if (Meets(frame, i, bend, arm.WristAt, arm.Hand, body, own, out var touching)) {
                bend = touching;
            } else {
                sound[i] = bend;
                if (!Bend(frame, i, ref bend, Relaxed, arm.WristAt, arm.Hand, body, own)) return false;
                if (!(bendRoom >= 0)) bend = sound[i];
            }
        }
        return true;
    }

    // Whether a finger that closes all the way would meet the skin.
    bool Meets(in ArmFrame frame, int finger, Vector2 bend, Vector3 wrist, Quaternion hand, IBodyClearance body, ReadOnlySpan<Part> own, out Vector2 touching) {
        touching = bend;
        var size = frame.Fingers[finger].X;
        var tip = rig.FingerLimbs[finger * 2 + 1];
        float past = (Vector3.Distance(tip.B, rig.Middles[finger]) + tip.RadiusB) * size;
        float all = Vector3.Distance(rig.Middles[finger], rig.Knuckles[finger]) * size + past;
        for (int i = 0; i < 12; i++) {
            var (first, second) = FingerGaps(frame, finger, bend, wrist, hand, body, own);
            if (!float.IsFinite(first + second)) return false;
            // Retain the last checked bend if a step runs into a thin fold.
            float least = MathF.Min(first, second);
            if (least >= -Deep && least - fingerError >= -HandPress) touching = bend;
            if (second <= AtSkin) return true;
            var before = bend;
            Close(ref bend, first, second, all, past, Most(finger), 60);
            if (bend == before) return false;
        }
        return true; // still coming nearer
    }

    // Now and then, on the arm as held: does a finger that touches nothing have something in reach, and does the palm lie level?
    void Look(in ArmFrame frame, in Seat seat, IBodyClearance body, ReadOnlySpan<Part> own) {
        if (looked >= ArmRig.Fingers && ++beat % LookEvery != 0) return;
        var wrist = Pose.WristAt;
        int finger = looked++ % ArmRig.Fingers;
        if (Meets(frame, finger, grip[finger], wrist, Pose.Hand, body, own, out _)) reaching |= 1 << finger;
        else reaching &= ~(1 << finger);
        if (finger != 0) return;
        level = Level(frame, seat, setting, body, own);
        // Level it may only fit when it is lifted: then it stays as it is.
        if (!Fits(frame, seat, setting with { Pitch = level.X, Rock = level.Y }, body, own, true)) level = new(setting.Pitch, setting.Rock);
    }

    /// <summary>How the palm would tip to lie level on the skin under its corners.</summary>
    Vector2 Level(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own) {
        var hand = ArmPose.HandTurn(rig, seat, s);
        var wrist = ArmPose.WristOf(rig, frame, seat, s, hand);
        float heel = 0, front = 0, thumb = 0, little = 0, length = 0, width = 0;
        for (int i = 0; i < ArmRig.PalmLimbs; i += ArmRig.PalmLimbs - 1) {
            var limb = ArmPose.PalmSweep(rig, frame, i, wrist, hand);
            Queries += 2;
            float a = body.Query(Sweep.Ball(limb.A, limb.RadiusA), own, Sunk).Gap, b = body.Query(Sweep.Ball(limb.B, limb.RadiusB), own, Sunk).Gap;
            (heel, front, length) = (heel + a / 2, front + b / 2, length + Vector3.Distance(limb.A, limb.B) / 2);
            if (i == 0) thumb = (a + b) / 2;
            else little = (a + b) / 2;
            width += Vector3.Dot((limb.A + limb.B) / 2 - frame.ToWorld(wrist), Vector3.Transform(Vector3.Transform(Vector3.UnitZ, Quaternion.Inverse(rig.PalmTurn)), frame.Turn * hand)) * (i == 0 ? 1 : -1);
        }
        var by = new Vector2(MathF.Atan2(front - heel, length), MathF.Atan2(thumb - little, MathF.Abs(width))) / ArmRig.Degree;
        if (!float.IsFinite(by.X + by.Y)) return new(s.Pitch, s.Rock);
        return Vector2.Clamp(new Vector2(s.Pitch, s.Rock) + by, new(-TiltMost), new(TiltMost));
    }

    // Toward level at an eased pace, once it is off by enough to see.
    float Tipped(float now, float to, float seconds) =>
        MathF.Abs(to - now) < TiltEase ? now : now + Math.Clamp((to - now) * .2f, -TiltSpeed * seconds, TiltSpeed * seconds);
}
