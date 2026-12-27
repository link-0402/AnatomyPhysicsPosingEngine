using System.Numerics;
using static Ape.Posing.TwoBone;

namespace Ape.Posing;

/// <summary>A wrist direction and corresponding elbow direction in the same frame.</summary>
public readonly record struct ArmExample(Vector3 Reach, Vector3 Pole);

/// <summary>Model-space up, initial upper arm offset and optional directions (zero to omit). Ease is a rate per second.</summary>
public readonly record struct ArmPole(Vector3 Up, Vector3 Initial, Vector3 Explicit, Vector3 Preferred,
    float Preference, float Drop, float TurnDegrees, float Ease);

public static partial class ArmPlacer
{
    /// <summary>Blend the three nearest examples by angle. Supply examples already selected and mirrored for this arm.</summary>
    public static Vector3 ExamplePole(Vector3 reach, ReadOnlySpan<ArmExample> examples, out float confidence)
    {
        confidence = 0;
        if (!(reach.LengthSquared() is >= 1e-8f and < float.PositiveInfinity)) return Vector3.Zero;
        var way = Vector3.Normalize(reach);
        // (the three nearest by angle)
        Span<float> near = stackalloc float[3];
        Span<int> which = stackalloc int[3];
        for (var k = 0; k < 3; k++) { near[k] = -2; which[k] = -1; }
        for (var i = 0; i < examples.Length; i++)
        {
            if (!(examples[i].Reach.LengthSquared() > 1e-10f) || !float.IsFinite(examples[i].Pole.LengthSquared())) continue;
            var c = Vector3.Dot(way, Vector3.Normalize(examples[i].Reach));
            for (var k = 0; k < 3; k++)
            {
                if (c <= near[k]) continue;
                for (var m = 2; m > k; m--) { near[m] = near[m - 1]; which[m] = which[m - 1]; }
                near[k] = c; which[k] = i;
                break;
            }
        }
        if (which[0] < 0) return Vector3.Zero;
        var pole = Vector3.Zero;
        for (var k = 0; k < 3; k++)
        {
            if (which[k] < 0) continue;
            var w = MathF.Pow(MathF.Max(1e-3f, near[k] - 0.5f), 4);
            pole += examples[which[k]].Pole * w;
        }
        if (pole.LengthSquared() < 1e-8f) return Vector3.Zero;
        // (confidence when one's within about 20 degrees; none past about 40)
        confidence = Math.Clamp((near[0] - 0.75f) / 0.2f, 0, 1);
        return Vector3.Normalize(pole);
    }

    /// <summary>Apply drop, explicit direction, preference, turn and easing in order. Keep the result in chest space between calls.</summary>
    public static Vector3 Pole(in ArmHang hang, Vector3 wrist, in ArmPole rule, Vector3 previousChestPole, float seconds)
    {
        var line = wrist - hang.Shoulder;
        var way = Unit(line, -Vector3.UnitY);
        var previous = Across(Vector3.Transform(previousChestPole, hang.Chest), way);
        if (previous.HasValue && line.Length() >= Reach(hang)) return previous.Value;
        var bend = rule.Initial - way * Vector3.Dot(rule.Initial, way);
        bend -= rule.Up * (rule.Drop * MathF.Max(bend.Length(), .05f));
        var pole = Across(bend, way) ?? previous ?? Unit(Vector3.Cross(way, Vector3.UnitX), -Vector3.UnitY);
        pole = Across(rule.Explicit, way) ?? pole;
        if (Across(rule.Preferred, way) is { } preferred)
            pole = Unit(Vector3.Lerp(pole, preferred, Math.Clamp(rule.Preference, 0, 1)), pole);
        if (rule.TurnDegrees != 0)
            pole = Vector3.Transform(pole, Quaternion.CreateFromAxisAngle(way, rule.TurnDegrees * ArmRig.Degree));
        if (previous is not { } last) return pole;
        var t = 1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * rule.Ease);
        return Vector3.Dot(last, pole) < -.99999f ? BetweenPoles(last, pole, way, t) : Unit(Vector3.Lerp(last, pole, t), pole);
    }

    /// <summary>Blend elbow directions around the reach line. For successive half turns keep a sign with the overload below.</summary>
    public static Vector3 BetweenPoles(Vector3 a, Vector3 b, Vector3 reach, float share)
    {
        var way = Unit(reach, Vector3.UnitZ);
        a = Across(a, way) ?? Across(-Vector3.UnitY, way) ?? Vector3.UnitX;
        return MotionMath.TurnToward(a, Across(b, way) ?? a, share, way);
    }

    /// <summary>Keep sign from zero for one transition so a moving endpoint cannot reverse the arc.</summary>
    public static Vector3 BetweenPoles(Vector3 a, Vector3 b, Vector3 reach, float share, ref int sign)
    {
        var way = Unit(reach, Vector3.UnitZ);
        a = Across(a, way) ?? Across(-Vector3.UnitY, way) ?? Vector3.UnitX;
        return HandWay.Blended(a, Across(b, way) ?? a, way, share, ref sign);
    }

    /// <summary>Chest-relative collar turn. Direction points outward (+X left), height and forward are in arm lengths.
    /// Supply the lift and reach amplitudes and any initial reach in degrees.</summary>
    public static Quaternion Collar(Vector3 direction, float height, float forward, float liftDegrees, float forwardDegrees,
        float leadDegrees = 0)
    {
        var outward = direction.X < 0 ? -1 : 1;
        var lift = liftDegrees * MotionMath.SmoothStep(Math.Clamp((height + .20f) / 1.08f, 0, 1));
        var reach = leadDegrees + forwardDegrees * MotionMath.SmoothStep(Math.Clamp((forward - .25f) / .64f, 0, 1));
        return Quaternion.CreateFromAxisAngle(Vector3.UnitY, -outward * reach * ArmRig.Degree) *
            Quaternion.CreateFromAxisAngle(Vector3.UnitZ, outward * lift * ArmRig.Degree);
    }

    /// <summary>A wrist asked for in model space, brought along its line from the shoulder to at most that many metres from it.</summary>
    public static Vector3 Within(Vector3 shoulder, Vector3 wrist, float most)
    {
        var line = wrist - shoulder;
        float far = line.Length();
        return far > most && far > 0 ? shoulder + line * (most / far) : wrist;
    }

    /// <summary>Orient a grip across an axis. The offset in metres runs along the fingers then out of the palm.
    /// The returned frame has fingers on Z and palm on Y. Supply a signed axis and a downwards pole.</summary>
    public static bool FitAxis(in ArmHang hang, Vector3 point, Vector3 axis, Vector3 pole, Vector2 offset, out ArmAsked asked,
        float swingRadians = 0, Vector3 fingerBias = default)
    {
        asked = default;
        if (!Usable(hang, point, pole, Quaternion.Identity) || MathF.Min(hang.Upper, hang.Fore) < .001f || axis.LengthSquared() < 1e-10f ||
            !float.IsFinite(axis.LengthSquared() + offset.LengthSquared() + swingRadians + fingerBias.LengthSquared())) return false;
        axis = Vector3.Normalize(axis);
        var wrist = point;
        var fingers = Across(Vector3.UnitY, axis) ?? Vector3.UnitZ;
        var palm = Vector3.Zero;
        var bend = pole;
        for (int i = 0; i < 4; i++)
        {
            var line = wrist - hang.Shoulder;
            var way = Unit(line, axis);
            var far = Math.Clamp(line.Length(), MathF.Abs(hang.Upper - hang.Fore) + .001f,
                MathF.Max(.01f, hang.Upper + hang.Fore - .001f));
            var cos = Cosine(hang.Upper, hang.Fore, far);
            bend = Across(pole, way) ?? Across(Vector3.UnitZ, way) ?? Vector3.UnitX;
            bend = Vector3.Transform(bend, Quaternion.CreateFromAxisAngle(way, swingRadians));
            var elbow = hang.Shoulder + way * hang.Upper * cos + bend * hang.Upper * MathF.Sqrt(1 - cos * cos);
            var fore = Unit(hang.Shoulder + way * far - elbow, way);
            fingers = Across(fore + fingerBias, axis) ?? fingers;
            palm = Vector3.Cross(fingers, axis);
            wrist = point - palm * offset.Y - fingers * offset.X;
        }
        asked = new(wrist, ArmSample.Frame(fingers, palm), bend, 0);
        return true;
    }

    /// <summary>Ease an elbow clear of a support in model metres. A zero edge direction extends the plane to infinity.</summary>
    public static Vector3 ClearEdge(in ArmHang hang, Vector3 wrist, Vector3 pole, Vector3 point, Vector3 normal, Vector3 edge,
        float extent, float previousSwing, float seconds) =>
        ClearEdge(hang, wrist, pole, point, normal, edge, extent, previousSwing, seconds, out _);

    /// <summary>Keep swing in radians for the next frame. Positive is outwards. Pass a requested swing to override the search.</summary>
    public static Vector3 ClearEdge(in ArmHang hang, Vector3 wrist, Vector3 pole, Vector3 point, Vector3 normal, Vector3 edge,
        float extent, float previousSwing, float seconds, out float swing, MotionSide side = MotionSide.Left,
        float? requested = null, float referenceLength = .4604f)
    {
        swing = previousSwing;
        if (!Usable(hang, wrist, pole, Quaternion.Identity) || !(referenceLength > 0) ||
            !float.IsFinite(point.LengthSquared() + normal.LengthSquared() + edge.LengthSquared() + previousSwing + seconds)) return pole;
        var reach = Math.Clamp(Vector3.Distance(wrist, hang.Shoulder), MathF.Min(MathF.Abs(hang.Upper - hang.Fore) + .001f, Reach(hang)), Reach(hang));
        var over = new Support(hang, wrist, reach, pole, point, normal, edge, extent, side, referenceLength);
        var want = requested ?? 0;
        if (!requested.HasValue && Vector3.Distance(wrist, hang.Shoulder) > .01f)
            want = previousSwing > 0 && over.Into(0) > .002f && over.Into(previousSwing) < .002f ? previousSwing : over.Least();
        swing += (want - swing) * (1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * 9));
        return MathF.Abs(swing) < .003f ? pole : over.Swung(swing);
    }

    /// <summary>
    /// The outward swing in radians that takes the forearm off a support, from this pose alone: none if it's clear, otherwise the
    /// first of nine 9-degree steps that clears it or the one it's least deep at. For a caller that eases the swing itself and
    /// wants it back down with the arm. The elbow folds as far as Bend and Place have it. ClearEdge keeps a swing that still clears.
    /// </summary>
    public static float EdgeSwing(in ArmHang hang, Vector3 wrist, Vector3 pole, Vector3 point, Vector3 normal, Vector3 edge,
        float extent, MotionSide side = MotionSide.Left, float referenceLength = .4604f) =>
        Usable(hang, wrist, pole, Quaternion.Identity) && referenceLength > 0 && Vector3.Distance(wrist, hang.Shoulder) > .01f &&
        float.IsFinite(point.LengthSquared() + normal.LengthSquared() + edge.LengthSquared())
            ? new Support(hang, wrist, Line(hang, wrist).Far, pole, point, normal, edge, extent, side, referenceLength).Least() : 0;

    // An arm of the given lengths over a support that ends a way in front of the point.
    private readonly struct Support(in ArmHang hang, Vector3 wrist, float reach, Vector3 pole, Vector3 point, Vector3 normal, Vector3 edge,
        float extent, MotionSide side, float referenceLength)
    {
        private readonly Vector3 shoulder = hang.Shoulder, pole = pole, along = Unit(wrist - hang.Shoulder, Vector3.UnitZ);
        private readonly float upper = hang.Upper, fore = hang.Fore, reach = reach, thick = (hang.Upper + hang.Fore) / referenceLength;

        public Vector3 Swung(float by) => Vector3.Transform(pole, Quaternion.CreateFromAxisAngle(along, side == MotionSide.Left ? by : -by));

        public float Into(float by)
        {
            var angle = MathF.Acos(Cosine(upper, fore, reach));
            var bends = Across(Swung(by), along) ?? -Vector3.UnitY;
            var elbow = shoulder + (along * MathF.Cos(angle) + bends * MathF.Sin(angle)) * upper;
            var depth = 0f;
            for (int i = 0; i <= 8; i++)
            {
                var p = Vector3.Lerp(elbow, shoulder + along * reach, i / 9f);
                if (Vector3.Dot(point - p, edge) > extent + .02f) continue;
                depth = MathF.Max(depth, (.038f - .012f * i / 9) * thick - Vector3.Dot(p - point, normal));
            }
            return depth;
        }

        public float Least()
        {
            float want = 0, least = Into(0);
            if (!(least > .002f)) return 0;
            for (int i = 1; i <= 9; i++)
            {
                var by = i * 9 * MathF.PI / 180;
                var depth = Into(by);
                if (depth < least - .001f) (least, want) = (depth, by);
                if (depth < .002f) break;
            }
            return want;
        }
    }

    /// <summary>
    /// How far to move a hand along a unit way to bring it within reach of its shoulder, in metres. Zero if it's within reach or
    /// already past the nearest point of that way, and as far as that point if even that is out of reach.
    /// </summary>
    public static float SlideIntoReach(Vector3 fromShoulder, Vector3 way, float reach)
    {
        float square = fromShoulder.LengthSquared(), along = -Vector3.Dot(fromShoulder, way);
        if (!(reach > 0) || !float.IsFinite(square + along) || square <= reach * reach)
            return 0;
        return MathF.Max(0, along - MathF.Sqrt(MathF.Max(0, reach * reach - (square - along * along))));
    }

    /// <summary>
    /// Bring a wrist, given from its shoulder, within reach without taking it off what it's on: along a unit axis for a bar, over
    /// the plane with that normal otherwise. As the bar or plane itself gets as far off as the arm is long the wrist eases over to
    /// the straight way back to the shoulder, during the last ease as a share of the reach.
    /// </summary>
    public static Vector3 KeepInReach(Vector3 fromShoulder, Vector3 axis, bool bar, float reach, float ease)
    {
        float far = fromShoulder.Length();
        if (!(far > reach) || !(reach > 0) || !float.IsFinite(far + axis.LengthSquared()))
            return fromShoulder;
        float off = Vector3.Dot(fromShoulder, axis);
        var across = fromShoulder - axis * off;
        var back = fromShoulder * (reach / far);
        float stays = bar ? across.Length() : MathF.Abs(off);
        if (stays >= reach)
            return back;
        float rest = MathF.Sqrt(reach * reach - stays * stays);
        var on = bar ? across + axis * (MathF.Sign(off) * rest) : axis * off + across * (rest / MathF.Max(across.Length(), 1e-4f));
        return Vector3.Lerp(back, on, MotionMath.SmoothStep(Math.Clamp((reach - stays) / MathF.Max(ease * reach, 1e-6f), 0, 1)));
    }

    /// <summary>Apply wrist bend, side and twist in degrees, then axial upper and forearm turns.
    /// The upper turn affects only its skin. The forearm carries the hand and helpers. Fingers and palm are model directions,
    /// by default those of the hand bone: X on either arm, and -Z on the left or Z on the right. Pass measured ones when available.</summary>
    public static PlacedArm Adjust(ArmBones bones, in PlacedArm placed, Vector3 wristDegrees, Vector2 axialDegrees,
        Vector3 fingers = default, Vector3 palm = default)
    {
        if (!placed.Found || !ValidArm(placed.Arm) || !float.IsFinite(wristDegrees.LengthSquared() + axialDegrees.LengthSquared() +
            fingers.LengthSquared() + palm.LengthSquared())) return default;
        var a = placed.Arm;
        palm = Unit(palm, Vector3.Transform(-bones.Out * Vector3.UnitZ, a.Hand));
        if (fingers == default) fingers = Vector3.Transform(Vector3.UnitX, a.Hand);
        var along = Across(fingers, palm) ?? Across(Vector3.UnitX, palm) ?? Vector3.UnitZ;
        var sideways = Unit(Vector3.Cross(palm, along), Vector3.UnitZ);
        Quaternion Twist(Vector3 axis, float degrees) =>
            Quaternion.CreateFromAxisAngle(axis, Math.Clamp(degrees, -180, 180) * bones.Out * ArmRig.Degree);
        var bend = Quaternion.CreateFromAxisAngle(sideways, Math.Clamp(wristDegrees.X, -180, 180) * ArmRig.Degree);
        var wrist = Quaternion.Normalize(Twist(along, wristDegrees.Z) * Twist(palm, wristDegrees.Y) * bend);
        var upper = Twist(Vector3.Normalize(a.Elbow - a.Shoulder), axialDegrees.X);
        var fore = Twist(Vector3.Normalize(a.Wrist - a.Elbow), axialDegrees.Y);
        static Quaternion Changed(Quaternion delta, Quaternion start) =>
            delta == Quaternion.Identity ? start : Quaternion.Normalize(delta * start);
        return placed with
        {
            Arm = a with { Upper = Changed(upper, a.Upper), Fore = Changed(fore, a.Fore), Hand = Changed(fore * wrist, a.Hand) },
            ElbowHelper = Changed(fore, placed.ElbowHelper),
            WristHelper = Changed(fore, placed.WristHelper)
        };
    }
}
