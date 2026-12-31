using System.Numerics;

namespace Ape;

/// <summary>
/// The four choices an arm has once its hand rests on a spot, in degrees from the natural ones: the hand's turn
/// on the skin, the elbow's swing about the line from shoulder to wrist (positive outward), the collarbone's
/// raise and its forward turn. Lift takes the palm off the spot, metres. Pitch tips its knuckles toward the skin
/// and its heel away, Rock the thumb's side toward the skin and the little finger's away.
/// </summary>
public readonly record struct ArmSetting(float Turn, float Swing, float Raise, float Forward, float Lift = 0, float Pitch = 0, float Rock = 0);

/// <summary>
/// The fingers against a flat hand, in degrees: X bends one at its first joint and Y at its second, toward the
/// palm. Index finger first, the thumb last: flat, it lies beside the palm. Round a tube it is opposed (<see cref="ArmPose.Opposed"/>):
/// at no bend it stands straight out of the palm, and bends toward the knuckles.
/// </summary>
[System.Runtime.CompilerServices.InlineArray(ArmRig.Fingers)]
public struct Grip {
    Vector2 first;
}

/// <summary>Where the hand rests, in body space: the spot, the way the skin faces and the way the fingers point.</summary>
readonly record struct Seat(Vector3 Spot, Vector3 Outward, Vector3 Fingers);

/// <summary>What an arm's joints are counted from: its rest, in body space, and the hand's under the forearm. Outward is minus X on the right arm.</summary>
readonly record struct ArmZero(float Out, Vector3 UpperWay, Vector3 Hinge, Quaternion HandRest);

/// <summary>One complete arm: what is tested is what is written.</summary>
public readonly partial struct ArmPose {
    public ArmSetting Setting { get; }
    public ArmAngles Angles { get; }
    public Grip Grip { get; private init; }
    /// <summary>The thumb's bends count from straight out of the palm, as round a tube, not from beside it.</summary>
    public bool Opposed { get; private init; }
    // Body space.
    internal readonly Vector3 ShoulderAt, ElbowAt, WristAt;
    internal readonly Quaternion Collar, Upper, Fore, Hand;
    /// <summary>False when the wrist is out of the arm's length. Nothing else holds then.</summary>
    public bool Reaches { get; }

    ArmPose(in ArmSetting setting, in ArmAngles angles, Vector3 shoulder, Vector3 elbow, Vector3 wrist,
        Quaternion collar, Quaternion upper, Quaternion fore, Quaternion hand) {
        Setting = setting;
        Angles = angles;
        (ShoulderAt, ElbowAt, WristAt) = (shoulder, elbow, wrist);
        (Collar, Upper, Fore, Hand) = (collar, upper, fore, hand);
        Reaches = true;
    }

    /// <summary>The hand alone: it does not depend on the elbow or the collarbone.</summary>
    internal static Quaternion HandTurn(ArmRig rig, in Seat seat, in ArmSetting s) {
        var fingers = Vector3.Transform(seat.Fingers, Quaternion.CreateFromAxisAngle(seat.Outward, s.Turn * rig.Out * ArmRig.Degree));
        return ArmRig.Basis(fingers, -seat.Outward) * Tilt(rig, s) * rig.PalmTurn;
    }

    internal static Quaternion Tilt(ArmRig rig, in ArmSetting s) =>
        Quaternion.CreateFromAxisAngle(Vector3.UnitZ, s.Pitch * ArmRig.Degree) * Quaternion.CreateFromAxisAngle(Vector3.UnitX, -s.Rock * rig.ThumbSide * ArmRig.Degree);

    /// <summary>The same arm with its fingers bent so.</summary>
    internal ArmPose With(in Grip grip, bool opposed = false) => this with { Grip = grip, Opposed = opposed };

    internal static Vector3 WristOf(ArmRig rig, in ArmFrame frame, in Seat seat, in ArmSetting s, Quaternion hand) {
        var palm = rig.PalmPoint;
        float out_ = Vector3.Dot(palm, rig.PalmSide);
        var offset = (palm - rig.PalmSide * out_) * frame.AlongHand + rig.PalmSide * out_ * frame.ThickHand;
        return seat.Spot + seat.Outward * s.Lift - Vector3.Transform(offset, hand);
    }

    internal static ArmPose Build(ArmRig rig, in ArmFrame frame, in Seat seat, in ArmSetting s) {
        var hand = HandTurn(rig, seat, s);
        return Build(rig, frame, WristOf(rig, frame, seat, s, hand), hand, s);
    }

    /// <param name="pull">A wrist out of the arm's length is brought in to where it reaches.</param>
    internal static ArmPose Build(ArmRig rig, in ArmFrame frame, Vector3 wrist, Quaternion hand, in ArmSetting s, bool pull = false) {
        float length = frame.Upper + frame.Fore;
        var collar = Collared(rig, frame, wrist, s);
        var shoulder = Vector3.Transform(frame.Shoulder, collar);

        var line = wrist - shoulder;
        float far = line.Length();
        float least = MathF.Abs(frame.Upper - frame.Fore) + 1e-4f;
        bool reaches = far > least && far < length - 1e-5f;
        if (!reaches && !(pull && far > 1e-4f)) return default;
        var way = line / far;
        if (!reaches) {
            far = Math.Clamp(far, least + 1e-4f, length - 1e-4f);
            wrist = shoulder + way * far;
            line = way * far;
        }

        // The elbow's natural side, likewise.
        var pole = Sided(rig.Out, NaturalElbow(Sided(rig.Out, line) / length));
        pole -= way * Vector3.Dot(pole, way);
        if (pole.LengthSquared() < 1e-6f) return default;
        pole = Vector3.Transform(Vector3.Normalize(pole), Quaternion.CreateFromAxisAngle(way, s.Swing * rig.Out * ArmRig.Degree));

        float cos = Math.Clamp((frame.Upper * frame.Upper + far * far - frame.Fore * frame.Fore) / (2 * frame.Upper * far), -1, 1);
        var elbow = shoulder + (way * cos + pole * MathF.Sqrt(1 - cos * cos)) * frame.Upper;
        var x = (elbow - shoulder) / frame.Upper;
        var hinge = Vector3.Cross(way, pole);
        var upper = ArmRig.Axes(x, Vector3.Cross(hinge, x), hinge);
        x = Vector3.Normalize(wrist - elbow);
        var fore = ArmRig.Axes(x, Vector3.Cross(hinge, x), hinge);
        return new(s, Read(rig, upper, fore, hand), shoulder, elbow, wrist, collar, upper, fore, hand);
    }

    /// <summary>The way an elbow points by itself, for a wrist that far off the shoulder in arm lengths: both (out, up, front).</summary>
    internal static Vector3 NaturalElbow(Vector3 v) => new(.497f - .618f * v.X + .315f * v.Y + .247f * v.Z,
        -.284f - .109f * v.X - .269f * v.Y - .665f * v.Z, .117f - .934f * v.X + .848f * v.Y - .126f * v.Z);

    // The collarbone follows the wrist, as in the game's clips.
    static Quaternion Collared(ArmRig rig, in ArmFrame frame, Vector3 wrist, in ArmSetting s) =>
        Collared(rig.Out, rig.CollarWay, rig.CollarBody, wrist, frame.Upper + frame.Fore, s);

    // At full reach a millimetre of wrist travel can move the elbow by centimetres. Let the collarbone
    // take the last part of the reach. Use the wrist we actually reached, even if the skin went further.
    internal ArmPose EaseReach(ArmRig rig, in ArmFrame frame) {
        const float turn = 1; // degrees
        var line = WristAt - ShoulderAt;
        float radius = ShoulderAt.Length(), far = line.Length(), left = MathF.Max(0, frame.Length - Hair - far);
        if (!(radius > 1e-5f && far > 1e-5f && left < 4 * turn * ArmRig.Degree * radius)) return this;

        // How much raising and bringing the collar forward each gain along the arm, per radian.
        var collar = Sided(rig.Out, ShoulderAt / radius);
        var toward = Sided(rig.Out, line / far);
        var forward = new Vector3(-collar.Z, 0, collar.X);
        if (forward.LengthSquared() < 1e-6f) return this;
        var up = Vector3.Normalize(Vector3.Cross(forward, collar));
        var gain = new Vector2(Vector3.Dot(toward, up), Vector3.Dot(toward, forward));
        var from = new Vector2(Setting.Raise, Setting.Forward);
        var limit = new Vector2(ArmSolver.CollarMost);
        var by = Vector2.Clamp(from + turn * gain, -limit, limit) - from;
        // Start the collar at rest. Over four times the distance it can gain, the quadratic
        // takes up half the wrist's speed by the time the arm would have been straight.
        float span = 4 * radius * ArmRig.Degree * Vector2.Dot(by, gain);
        if (span <= left) return this;
        // A fixed hand can already be at the wrist's limit. Only then look for how much
        // of the turn fits, so the elbow doesn't jump back to straight at that boundary.
        float allowed = MathF.Max(1, ArmLimits.Keep(Angles).Most);
        float low = 0, high = 1 - left / span, share = high;
        var best = this;
        for (int i = 0; i <= 6; i++) {
            var at = from + by * (share * share);
            var eased = Build(rig, frame, WristAt, Hand, Setting with { Raise = at.X, Forward = at.Y });
            if (eased.Reaches && ArmLimits.Keep(eased.Angles).Most <= allowed) {
                best = eased;
                if (i == 0) break;
                low = share;
            } else high = share;
            share = (low + high) * .5f;
        }
        return best.With(Grip, Opposed);
    }

    internal static Quaternion Collared(float side, Vector3 way, Quaternion rest, Vector3 wrist, float length, in ArmSetting s) {
        var v = Sided(side, wrist) / length;
        float raise = 14.16f + 1.3f * v.X + 15.28f * v.Y - 5.47f * v.Z + s.Raise;
        float forward = 1.7f - 4.84f * v.X - .69f * v.Y + 12.9f * v.Z + s.Forward;
        var (sinR, cosR) = MathF.SinCos(raise * ArmRig.Degree);
        var (sinF, cosF) = MathF.SinCos(forward * ArmRig.Degree);
        return Shortest(way, Sided(side, new(cosR * cosF, sinR, cosR * sinF))) * rest;
    }

    /// <summary>Body axes to (out, up, front), and back: the same mirror.</summary>
    static Vector3 Sided(float side, Vector3 v) => new(v.X * side, v.Y, v.Z);

    internal static Quaternion Shortest(Vector3 from, Vector3 to) {
        var q = new Quaternion(Vector3.Cross(from, to), 1 + Vector3.Dot(from, to));
        return q.LengthSquared() < 1e-9f ? Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI) : Quaternion.Normalize(q);
    }

    /// <summary>The joints of an arm from its bones' turns in body space, however it was posed.</summary>
    internal static ArmAngles Read(ArmRig rig, Quaternion upper, Quaternion fore, Quaternion hand) => Read(rig.Zero, upper, fore, hand);

    internal static ArmAngles Read(in ArmZero rig, Quaternion upper, Quaternion fore, Quaternion hand) {
        var x = Vector3.Transform(Vector3.UnitX, upper);
        var hinge = Vector3.Transform(Vector3.UnitZ, upper);
        var natural = Vector3.Transform(rig.Hinge, Shortest(rig.UpperWay, x));
        float roll = MathF.Atan2(Vector3.Dot(hinge, Vector3.Cross(x, natural)), Vector3.Dot(hinge, natural)) * rig.Out;
        var turn = Quaternion.Inverse(upper) * fore;
        if (turn.W < 0) turn = -turn;
        float bend = -2 * MathF.Atan2(turn.Z, turn.W);
        float aside = 2 * MathF.Asin(MathF.Min(1, MathF.Sqrt(turn.X * turn.X + turn.Y * turn.Y)));
        var wrist = Wrist(rig.HandRest, fore, hand);
        const float d = 1 / ArmRig.Degree;
        return new(MathF.Asin(Math.Clamp(x.Y, -1, 1)) * d, MathF.Atan2(x.Z, x.X * rig.Out) * d, roll * d, bend * d, aside * d,
            -wrist.X * rig.Out * d, -wrist.Y * rig.Out * d, wrist.Z * d);
    }

    // How a hand is turned on its forearm, radians: first the roll about the forearm, then the bend in the hand's own frame.
    static Vector3 Wrist(ArmRig rig, Quaternion fore, Quaternion hand) => Wrist(rig.HandRest, fore, hand);

    internal static Vector3 Wrist(Quaternion rest, Quaternion fore, Quaternion hand) {
        var off = Quaternion.Inverse(rest) * Quaternion.Inverse(fore) * hand;
        if (off.W < 0) off = -off;
        float twist = 2 * MathF.Atan2(off.X, off.W);
        var bent = Quaternion.CreateFromAxisAngle(Vector3.UnitX, -twist) * off;
        if (bent.W < 0) bent = -bent;
        float sin = MathF.Sqrt(bent.Y * bent.Y + bent.Z * bent.Z);
        float scale = sin > 1e-6f ? 2 * MathF.Atan2(sin, bent.W) / sin : 2;
        return new(twist, bent.Y * scale, bent.Z * scale);
    }

    // ...and the hand that is turned so.
    static Quaternion Jointed(ArmRig rig, Quaternion fore, Vector3 wrist) => Jointed(rig.HandRest, fore, wrist);

    internal static Quaternion Jointed(Quaternion rest, Quaternion fore, Vector3 wrist) {
        var bend = wrist with { X = 0 };
        float angle = bend.Length();
        var off = Quaternion.CreateFromAxisAngle(Vector3.UnitX, wrist.X);
        if (angle > 1e-6f) off *= Quaternion.CreateFromAxisAngle(bend / angle, angle);
        return Quaternion.Normalize(fore * rest * off);
    }

    /// <summary>The limbs the arm is tested with, in the common space.</summary>
    internal Sweep UpperSweep(ArmRig rig, in ArmFrame f) => Place(rig.UpperLimb, f, ShoulderAt, Upper, f.AlongUpper, f.ThickUpper);
    internal Sweep ForeSweep(ArmRig rig, in ArmFrame f) => Place(rig.ForeLimb, f, ElbowAt, Fore, f.AlongFore, f.ThickFore);
    internal Sweep WristSweep(ArmRig rig, in ArmFrame f) => Place(rig.WristLimb, f, ElbowAt, Fore, f.AlongFore, f.ThickFore);

    internal static Sweep Place(in Limb limb, in ArmFrame f, Vector3 at, Quaternion turn, float along, float thick) {
        var scale = new Vector3(along, thick, thick);
        return new(f.ToWorld(at + Vector3.Transform(limb.A * scale, turn)), f.ToWorld(at + Vector3.Transform(limb.B * scale, turn)),
            limb.RadiusA * thick, limb.RadiusB * thick);
    }

    internal static Sweep PalmSweep(ArmRig rig, in ArmFrame f, int limb, Vector3 wrist, Quaternion hand) {
        var l = rig.HandLimbs[limb];
        return new(f.ToWorld(wrist + Vector3.Transform(l.A * f.AlongHand, hand)), f.ToWorld(wrist + Vector3.Transform(l.B * f.AlongHand, hand)),
            l.RadiusA * f.ThickHand, l.RadiusB * f.ThickHand);
    }

    /// <param name="part">0 up to the finger's second joint, 1 from there to the tip.</param>
    internal static Sweep FingerSweep(ArmRig rig, in ArmFrame f, int finger, int part, Vector2 bend, Vector3 wrist, Quaternion hand, bool opposed = false) {
        var l = rig.FingerLimbs[finger * 2 + part];
        var (knuckle, middle) = (rig.Knuckles[finger], rig.Middles[finger]);
        var (first, second) = rig.Bent(finger, bend, opposed);
        if (part == 1) l = l with { A = middle + Vector3.Transform(l.A - middle, second), B = middle + Vector3.Transform(l.B - middle, second) };
        // The knuckle goes with the hand, the rest with the finger's own size.
        var size = f.Fingers[finger];
        var a = knuckle * f.AlongHand + Vector3.Transform(l.A - knuckle, first) * size.X;
        var b = knuckle * f.AlongHand + Vector3.Transform(l.B - knuckle, first) * size.X;
        return new(f.ToWorld(wrist + Vector3.Transform(a, hand)), f.ToWorld(wrist + Vector3.Transform(b, hand)), l.RadiusA * size.Y, l.RadiusB * size.Y);
    }

    /// <summary>Shoulder, elbow and wrist in the common space.</summary>
    public (Vector3 Shoulder, Vector3 Elbow, Vector3 Wrist) Joints(in ArmFrame frame) =>
        (frame.ToWorld(ShoulderAt), frame.ToWorld(ElbowAt), frame.ToWorld(WristAt));

    /// <summary>
    /// Write the arm into the model pose it was read from: collarbone, both arm bones, the hand, its fingers and the
    /// three helpers the way the game's clips turn them. Everything hanging on them comes along. Scales stay.
    /// </summary>
    public void Write(ArmRig rig, in ArmFrame frame, Span<Matrix4x4> model, in Matrix4x4 modelToWorld) {
        if (!Reaches || !frame.IsValid || !Matrix4x4.Invert(modelToWorld, out var back)) return;
        var root = Quaternion.Inverse(ArmRig.Turn(modelToWorld)) * frame.Turn;
        ReadOnlySpan<int> bone = [rig.Collar, rig.Upper, rig.Fore, rig.Hand, rig.ShoulderHelp, rig.ElbowHelp, rig.WristHelp];
        Span<Matrix4x4> moved = stackalloc Matrix4x4[bone.Length];
        var a = Angles;
        // The helpers' turns follow from the joints: against the upper arm's roll, half the bend back, half the hand's roll.
        var shoulderHelp = Upper * Quaternion.CreateFromAxisAngle(Vector3.UnitX, UpperRoll(rig) * -.58f);
        var elbowHelp = Fore * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, a.Bend * .5f * ArmRig.Degree);
        var wristHelp = Fore * rig.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, -a.HandRoll * rig.Out * .49f * ArmRig.Degree);
        ReadOnlySpan<(Vector3 At, Quaternion Turn)> to = [(default, Collar), (ShoulderAt, Upper), (ElbowAt, Fore), (WristAt, Hand),
            (ShoulderAt, shoulderHelp), (ElbowAt, elbowHelp), (WristAt, wristHelp)];
        for (int i = 0; i < to.Length; i++)
            if (bone[i] >= 0) moved[i] = Undo(model[bone[i]]) * Place(root * to[i].Turn, Vector3.Transform(frame.ToWorld(to[i].At), back));
        var hand = Place(root * Hand, Vector3.Transform(frame.ToWorld(WristAt), back));
        // A hand scaled with its fingers has its knuckles further out.
        float along = frame.AlongHand / frame.Size;
        for (int b = 0; b < model.Length; b++) {
            int carrier = rig.Carrier[b];
            if (carrier < 0) continue;
            int by = bone.IndexOf(carrier);
            if (by >= 0) model[b] *= moved[by];
        }
        // The fingers from their rest, turned at both joints as they were tested.
        Span<Matrix4x4> turned = stackalloc Matrix4x4[ArmRig.Fingers * 2];
        for (int f = 0; f < ArmRig.Fingers; f++) {
            var (first, second) = rig.Bent(f, Grip[f], Opposed);
            var middle = (rig.Middles[f] - rig.Knuckles[f]) * (frame.Fingers[f].X / frame.Size);
            turned[f * 2] = Matrix4x4.CreateFromQuaternion(first) * Matrix4x4.CreateTranslation(rig.Knuckles[f] * along) * hand;
            turned[f * 2 + 1] = Matrix4x4.CreateTranslation(-middle) * Matrix4x4.CreateFromQuaternion(second) * Matrix4x4.CreateTranslation(middle) * turned[f * 2];
        }
        foreach (var (b, finger, past, inHand) in rig.FingerParts) {
            var rest = inHand;
            rest.Translation = (rest.Translation - rig.Knuckles[finger]) * (frame.Fingers[finger].X / frame.Size);
            model[b] = Scale(model[b]) * rest * turned[finger * 2 + (past ? 1 : 0)];
        }

        static Matrix4x4 Scale(in Matrix4x4 m) => Matrix4x4.CreateScale(new Vector3(m.M11, m.M12, m.M13).Length(),
            new Vector3(m.M21, m.M22, m.M23).Length(), new Vector3(m.M31, m.M32, m.M33).Length());

        static Matrix4x4 Place(Quaternion turn, Vector3 at) => Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(turn)) * Matrix4x4.CreateTranslation(at);
        static Matrix4x4 Undo(in Matrix4x4 m) =>
            Matrix4x4.CreateTranslation(-m.Translation) * Matrix4x4.CreateFromQuaternion(Quaternion.Conjugate(ArmRig.Turn(m)));
    }

    // The upper arm's roll about its own X from rest on the collarbone, as the helper's share was measured. A share
    // of an angle jumps where the angle starts anew: that is put at 145 degrees (left arm, mirrored on the right),
    // where the clips have a gap. Only an arm pointing nearly straight up can cross it.
    float UpperRoll(ArmRig rig) => UpperRoll(rig.Out, rig.UpperRest, Collar, Upper);

    internal static float UpperRoll(float side, Quaternion rest, Quaternion collar, Quaternion upper) {
        const float middle = -35 * ArmRig.Degree;
        var off = Quaternion.Inverse(rest) * Quaternion.Inverse(collar) * upper;
        return (middle + MathF.IEEERemainder(2 * MathF.Atan2(off.X, off.W) * side - middle, MathF.Tau)) * side;
    }
}
