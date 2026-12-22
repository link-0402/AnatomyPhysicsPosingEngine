using System.Numerics;

namespace LinkIk;

/// <summary>
/// The four choices an arm has once its hand rests on a spot, in degrees from the natural ones: the hand's turn
/// on the skin, the elbow's swing about the line from shoulder to wrist (positive outward), the collarbone's
/// raise and its forward turn. Lift takes the palm off the spot, metres. Lay bends the four fingers back.
/// </summary>
public readonly record struct ArmSetting(float Turn, float Swing, float Raise, float Forward, float Lift, float Lay);

/// <summary>Where the hand rests, in body space: the spot, the way the skin faces and the way the fingers point.</summary>
readonly record struct Seat(Vector3 Spot, Vector3 Outward, Vector3 Fingers);

/// <summary>One complete arm: what is tested is what is written.</summary>
public readonly struct ArmPose {
    public ArmSetting Setting { get; }
    public ArmAngles Angles { get; }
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
        return ArmRig.Basis(fingers, -seat.Outward) * rig.PalmTurn;
    }

    internal static Vector3 WristOf(ArmRig rig, in ArmFrame frame, in Seat seat, in ArmSetting s, Quaternion hand) {
        var palm = rig.PalmPoint;
        float out_ = Vector3.Dot(palm, rig.PalmSide);
        var offset = (palm - rig.PalmSide * out_) * frame.AlongHand + rig.PalmSide * out_ * frame.ThickHand;
        return seat.Spot + seat.Outward * s.Lift - Vector3.Transform(offset, hand);
    }

    internal static ArmPose Build(ArmRig rig, in ArmFrame frame, in Seat seat, in ArmSetting s) {
        var hand = HandTurn(rig, seat, s);
        var wrist = WristOf(rig, frame, seat, s, hand);
        float length = frame.Upper + frame.Fore;

        // The collarbone follows the wrist, as in the game's clips.
        var v = Sided(rig, wrist) / length;
        float raise = 14.16f + 1.3f * v.X + 15.28f * v.Y - 5.47f * v.Z + s.Raise;
        float forward = 1.7f - 4.84f * v.X - .69f * v.Y + 12.9f * v.Z + s.Forward;
        var (sinR, cosR) = MathF.SinCos(raise * ArmRig.Degree);
        var (sinF, cosF) = MathF.SinCos(forward * ArmRig.Degree);
        var collar = Shortest(rig.CollarWay, Sided(rig, new(cosR * cosF, sinR, cosR * sinF))) * rig.CollarBody;
        var shoulder = Vector3.Transform(frame.Shoulder, collar);

        var line = wrist - shoulder;
        float far = line.Length();
        if (!(far > MathF.Abs(frame.Upper - frame.Fore) + 1e-4f && far < length - 1e-5f)) return default;
        var way = line / far;

        // The elbow's natural side, likewise.
        v = Sided(rig, line) / length;
        var pole = Sided(rig, new(.497f - .618f * v.X + .315f * v.Y + .247f * v.Z,
            -.284f - .109f * v.X - .269f * v.Y - .665f * v.Z, .117f - .934f * v.X + .848f * v.Y - .126f * v.Z));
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

    /// <summary>Body axes to (out, up, front), and back: the same mirror.</summary>
    static Vector3 Sided(ArmRig rig, Vector3 v) => new(v.X * rig.Out, v.Y, v.Z);

    internal static Quaternion Shortest(Vector3 from, Vector3 to) {
        var q = new Quaternion(Vector3.Cross(from, to), 1 + Vector3.Dot(from, to));
        return q.LengthSquared() < 1e-9f ? Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI) : Quaternion.Normalize(q);
    }

    /// <summary>The joints of an arm from its bones' turns in body space, however it was posed.</summary>
    internal static ArmAngles Read(ArmRig rig, Quaternion upper, Quaternion fore, Quaternion hand) {
        var x = Vector3.Transform(Vector3.UnitX, upper);
        var hinge = Vector3.Transform(Vector3.UnitZ, upper);
        var natural = Vector3.Transform(rig.Hinge, Shortest(rig.UpperWay, x));
        float roll = MathF.Atan2(Vector3.Dot(hinge, Vector3.Cross(x, natural)), Vector3.Dot(hinge, natural)) * rig.Out;
        var turn = Quaternion.Inverse(upper) * fore;
        if (turn.W < 0) turn = -turn;
        float bend = -2 * MathF.Atan2(turn.Z, turn.W);
        float aside = 2 * MathF.Asin(MathF.Min(1, MathF.Sqrt(turn.X * turn.X + turn.Y * turn.Y)));
        // First the roll about the forearm, then the bend in the hand's own frame.
        var off = Quaternion.Inverse(rig.HandRest) * Quaternion.Inverse(fore) * hand;
        if (off.W < 0) off = -off;
        float twist = 2 * MathF.Atan2(off.X, off.W);
        var bent = Quaternion.CreateFromAxisAngle(Vector3.UnitX, -twist) * off;
        if (bent.W < 0) bent = -bent;
        float sin = MathF.Sqrt(bent.Y * bent.Y + bent.Z * bent.Z);
        float scale = sin > 1e-6f ? 2 * MathF.Atan2(sin, bent.W) / sin : 2;
        const float d = 1 / ArmRig.Degree;
        return new(MathF.Asin(Math.Clamp(x.Y, -1, 1)) * d, MathF.Atan2(x.Z, x.X * rig.Out) * d, roll * d, bend * d, aside * d,
            -twist * rig.Out * d, -bent.Y * scale * rig.Out * d, bent.Z * scale * d);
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

    internal static Sweep HandSweep(ArmRig rig, in ArmFrame f, int limb, Vector3 wrist, Quaternion hand, float lay) {
        var l = rig.HandLimbs[limb];
        if (limb >= ArmRig.PalmLimbs && limb < ArmRig.PalmLimbs + 4 && lay != 0) {
            var turn = LayTurn(rig, lay);
            l = l with { B = l.A + Vector3.Transform(l.B - l.A, turn) };
        }
        var (a, b, thick) = (l.A * f.AlongHand, l.B * f.AlongHand, f.ThickHand);
        if (limb >= ArmRig.PalmLimbs) {
            // The knuckle goes with the hand, the rest with the finger's own size.
            var knuckle = rig.Knuckles[limb - ArmRig.PalmLimbs];
            var size = f.Fingers[limb - ArmRig.PalmLimbs];
            (a, b, thick) = (knuckle * f.AlongHand + (l.A - knuckle) * size.X, knuckle * f.AlongHand + (l.B - knuckle) * size.X, size.Y);
        }
        return new(f.ToWorld(wrist + Vector3.Transform(a, hand)), f.ToWorld(wrist + Vector3.Transform(b, hand)), l.RadiusA * thick, l.RadiusB * thick);
    }

    // In the hand's frame: the fingers' way turned toward the back of the hand.
    static Quaternion LayTurn(ArmRig rig, float lay) {
        var way = Vector3.Transform(Vector3.UnitX, Quaternion.Inverse(rig.PalmTurn));
        return Quaternion.CreateFromAxisAngle(Vector3.Cross(rig.PalmSide, way), lay * ArmRig.Degree);
    }

    /// <summary>Shoulder, elbow and wrist in the common space.</summary>
    public (Vector3 Shoulder, Vector3 Elbow, Vector3 Wrist) Joints(in ArmFrame frame) =>
        (frame.ToWorld(ShoulderAt), frame.ToWorld(ElbowAt), frame.ToWorld(WristAt));

    /// <summary>
    /// Write the arm into the model pose it was read from: collarbone, both arm bones, the flat hand and the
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
            int finger = Array.IndexOf(rig.FingerBones, carrier);
            if (finger < 0) {
                model[b] *= moved[bone.IndexOf(carrier)];
                continue;
            }
            // Straight fingers as at rest, turned at the knuckle as they were tested.
            var knuckle = rig.Knuckles[finger] * along;
            var turned = Matrix4x4.CreateFromQuaternion(finger == ArmRig.Fingers - 1 ? rig.ThumbTurn : LayTurn(rig, Setting.Lay));
            var rest = rig.InHand(b);
            rest.Translation = knuckle + (rest.Translation - rig.Knuckles[finger]) * (frame.Fingers[finger].X / frame.Size);
            model[b] = Scale(model[b]) * rest * Matrix4x4.CreateTranslation(-knuckle) * turned * Matrix4x4.CreateTranslation(knuckle) * hand;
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
    float UpperRoll(ArmRig rig) {
        const float middle = -35 * ArmRig.Degree;
        var off = Quaternion.Inverse(rig.UpperRest) * Quaternion.Inverse(Collar) * Upper;
        return (middle + MathF.IEEERemainder(2 * MathF.Atan2(off.X, off.W) * rig.Out - middle, MathF.Tau)) * rig.Out;
    }
}
