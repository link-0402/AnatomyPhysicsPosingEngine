using System.Numerics;

namespace Ape.Posing;

public static partial class BodyReach
{
    // The spine can turn without a head, either shoulder or legs.
    private static bool HasBack(in ReachFrame frame, int count)
    {
        if (!frame.Posed) return false;
        foreach (int bone in frame.Rig.Back[..count])
            if (bone < 0 || !ReachMath.Valid(frame.Model[bone])) return false;
        return true;
    }

    /// <summary>
    /// Turn the three back joints toward weighted world points. Keep yaw in radians from frame to frame,
    /// initially zero. Optional model turns are applied on top of each joint's yaw, lowest joint first.
    /// </summary>
    public static int TurnFor(in ReachFrame frame, ReadOnlySpan<Vector3> goals, ReadOnlySpan<float> weights,
        ReadOnlySpan<Quaternion> additional, float seconds, ref float yaw, Span<ReachMove> moves,
        float free = 30 * Degree, float gain = .75f, float limit = 50 * Degree, float rate = 5)
    {
        if (goals.Length != weights.Length || additional.Length is not (0 or 3) || moves.Length < 3 || !HasBack(frame, 3) ||
            !float.IsFinite(yaw + seconds + free + gain + limit + rate) || rate < 0 || limit < 0) return 0;
        var back = frame.Rig.Back;
        var chest = frame.Model[back[2]].Position;
        float want = 0, sum = 0, strongest = 0;
        for (int i = 0; i < goals.Length; i++)
        {
            var spot = frame.ToModel(goals[i]);
            var way = new Vector2(spot.X - chest.X, spot.Z - chest.Z);
            if (!float.IsFinite(spot.LengthSquared()) || !float.IsFinite(weights[i])) return 0;
            if (way.LengthSquared() < .0025f) continue;
            float angle = MathF.Atan2(way.X, way.Y);
            float past = MathF.Max(MathF.Abs(angle) - free, 0);
            float weight = MotionMath.SmoothStep(Math.Clamp(weights[i], 0, 1));
            want += MathF.Sign(angle) * MathF.Min(past * gain, limit) * weight;
            sum += weight;
            strongest = MathF.Max(strongest, weight);
        }
        want = sum > .001f ? want / sum : 0;
        float eased = yaw + (want - yaw) * (1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * rate));
        float now = eased * strongest;
        if (!float.IsFinite(now)) return 0;
        Span<ReachMove> next = stackalloc ReachMove[3];
        for (int i = 0; i < next.Length; i++)
        {
            var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, now * (i == 0 ? .3f : .35f));
            if (!additional.IsEmpty) turn = additional[i] * turn;
            if (!ReachMath.Valid(turn)) return 0;
            next[i] = new(back[i], default, turn);
        }
        yaw = strongest <= .001f && additional.IsEmpty ? 0 : eased;
        if (MathF.Abs(now) < .002f && additional.IsEmpty) return 0;
        next.CopyTo(moves);
        return next.Length;
    }

    /// <summary>Distribute signed yaw, pitch and roll (XYZ in radians) in a model heading's axes, from the waist up.</summary>
    public static int TurnBack(in ReachFrame frame, Quaternion heading, Vector3 angles, ReadOnlySpan<float> shares, Span<ReachMove> moves)
    {
        if (shares.Length is < 1 or > BackMoves || moves.Length < shares.Length || !HasBack(frame, shares.Length) ||
            !ReachMath.Valid(heading) || !float.IsFinite(angles.LengthSquared())) return 0;
        Span<ReachMove> next = stackalloc ReachMove[BackMoves];
        var inverse = Quaternion.Inverse(heading);
        for (int i = 0; i < shares.Length; i++)
        {
            var part = angles * shares[i];
            var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, part.X) *
                Quaternion.CreateFromAxisAngle(Vector3.UnitX, part.Y) * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, part.Z);
            turn = Quaternion.Normalize(heading * turn * inverse);
            if (!ReachMath.Valid(turn)) return 0;
            next[i] = new(frame.Rig.Back[i], default, turn);
        }
        next[..shares.Length].CopyTo(moves);
        return shares.Length;
    }

    /// <summary>
    /// Bend waist to neck toward a world point by up to most radians. Supply four shares from the waist up.
    /// Counter turns the head back and hang restores the upper arms, both by fractions. Allow seven moves.
    /// A spine without one or both joints between waist and neck bends by the others' shares.
    /// </summary>
    public static int BendToward(in ReachFrame frame, Vector3 target, float most, ReadOnlySpan<float> shares,
        float counter, float hang, Span<ReachMove> moves)
    {
        if (shares.Length != 4 || !frame.Posed || most <= 0 || !float.IsFinite(most + counter + hang)) return 0;
        var back = frame.Rig.Trunk;
        if (!frame.Bone(back[0]) || !frame.Bone(back[3])) return 0;
        var waist = frame.Model[back[0]].Position;
        var up = frame.Model[back[3]].Position - waist;
        var to = frame.ToModel(target) - waist;
        if (up.LengthSquared() < 1e-6f || to.LengthSquared() is not (>= 1e-6f and < float.PositiveInfinity)) return 0;
        up = Vector3.Normalize(up);
        to = Vector3.Normalize(to);
        var axis = Vector3.Cross(up, to);
        if (axis.LengthSquared() < 1e-8f) return 0;
        axis = Vector3.Normalize(axis);
        float angle = MathF.Min(most, MathF.Acos(Math.Clamp(Vector3.Dot(up, to), -1, 1)));
        Span<ReachMove> next = stackalloc ReachMove[7];
        int count = 0;
        Span<Quaternion> turned = stackalloc Quaternion[4];
        var all = Quaternion.Identity;
        for (int i = 0; i < shares.Length; i++)
        {
            if (frame.Bone(back[i]))
            {
                var turn = Quaternion.CreateFromAxisAngle(axis, angle * shares[i]);
                if (!ReachMath.Valid(turn)) return 0;
                next[count++] = new(back[i], default, turn);
                all = Quaternion.Normalize(turn * all);
            }
            turned[i] = all;
        }
        if (counter > 0 && frame.Bone(back[4]))
            next[count++] = new(back[4], default, Quaternion.CreateFromAxisAngle(axis, -angle * MathF.Min(counter, 1)));
        if (hang > 0)
            for (int side = 0; side < 2; side++)
            {
                var (arm, on) = side == 0 ? frame.Rig.LeftArm : frame.Rig.RightArm;
                if (!frame.Bone(arm)) continue;
                next[count++] = new(arm, default, Quaternion.Slerp(Quaternion.Identity, Quaternion.Conjugate(turned[on]), MathF.Min(hang, 1)));
            }
        if (moves.Length < count) return 0;
        next[..count].CopyTo(moves);
        return count;
    }

    /// <summary>
    /// Follow a world displacement with the head pivot while keeping its orientation. Share and cap the
    /// change in the upper back's opening (radians). Soften the last soft model metres of extension.
    /// </summary>
    public static int Rock(in ReachFrame frame, Vector3 displacement, float share, float most, float soft, Span<ReachMove> moves)
    {
        if (moves.Length < 3 || !frame.ValidFor(ReachPoint.HeadPoint) || !float.IsFinite(share + most + soft) ||
            most < 0 || soft < 0) return 0;
        var by = Vector3.Transform(displacement, Quaternion.Inverse(frame.Root.Rotation)) / frame.Root.Scale;
        if (by.LengthSquared() is not (>= 1e-8f and < float.PositiveInfinity)) return 0;
        var back = frame.Rig.Back;
        var low = frame.Model[back[0]].Position;
        var high = frame.Model[back[2]].Position;
        var head = frame.Model[back[4]].Position;
        var target = head + by;
        var hips = frame.Model[frame.Rig.Left.Thigh].Position - frame.Model[frame.Rig.Right.Thigh].Position;
        var axis = -Unit(hips, Vector3.UnitX);
        Vector3 FlatPart(Vector3 v) => v - axis * Vector3.Dot(v, axis);
        var down = FlatPart(low - high);
        var up = FlatPart(head - high);
        float a = down.Length(), b = up.Length();
        if (a < .001f || b < .001f) return 0;
        float longest = a + b, zone = MathF.Min(soft, .25f * longest);
        float Open(float length)
        {
            if (zone > 0 && length > longest - zone)
                length = longest - zone * MathF.Exp(-(length - (longest - zone)) / zone);
            length = MathF.Max(length, MathF.Abs(a - b));
            return MathF.Acos(Math.Clamp((a * a + b * b - length * length) / (2 * a * b), -1, 1));
        }
        float want = Open(FlatPart(target - low).Length()) - Open(FlatPart(head - low).Length());
        if (Vector3.Dot(axis, Vector3.Cross(down, up)) < 0) want = -want;
        float change = Math.Clamp(want * share, -most, most);
        var bend = MathF.Abs(change) > 1e-5f ? Quaternion.CreateFromAxisAngle(axis, change) : Quaternion.Identity;
        var from = high + Vector3.Transform(head - high, bend) - low;
        var to = target - low;
        var swing = from.LengthSquared() > 1e-6f && to.LengthSquared() > 1e-6f ? PinSolver.AimTurn(from, to) : Quaternion.Identity;
        // The fit bent the chest first. Carry its axis through the lower turn to replay parent first.
        var all = Quaternion.Normalize(swing * bend);
        if (!ReachMath.Valid(all)) return 0;
        moves[0] = new(back[0], default, swing);
        moves[1] = new(back[2], default, Quaternion.Normalize(all * Quaternion.Conjugate(swing)));
        moves[2] = new(back[4], default, Quaternion.Conjugate(all));
        return 3;
    }

    /// <summary>
    /// Slide a point on the head toward a target, both in world metres. Turn about a model axis.
    /// The neck and head each have most radians across both passes.
    /// </summary>
    public static int Nod(in ReachFrame frame, Vector3 point, Vector3 target, Vector3 axis, float most, Span<ReachMove> moves)
    {
        if (moves.Length < 2 || !frame.ValidFor(ReachPoint.HeadPoint) || most is not (>= 0 and < float.PositiveInfinity) ||
            axis.LengthSquared() is not (> 1e-12f and < float.PositiveInfinity)) return 0;
        axis = Vector3.Normalize(axis);
        var back = frame.Rig.Back;
        var neck = frame.Model[back[3]].Position;
        var head = frame.Model[back[4]].Position;
        var at = frame.ToModel(point);
        var goal = frame.ToModel(target);
        float neckDone = 0, headDone = 0;
        for (int pass = 0; pass < 2; pass++)
        {
            var n = Vector3.Cross(axis, at - neck);
            var h = Vector3.Cross(axis, at - head);
            float a = n.LengthSquared(), b = Vector3.Dot(n, h), c = h.LengthSquared();
            float ridge = 1e-4f * (a + c) + 1e-12f;
            a += ridge;
            c += ridge;
            float g = Vector3.Dot(n, goal - at), f = Vector3.Dot(h, goal - at), det = a * c - b * b;
            float dn = (g * c - b * f) / det, dh = (a * f - b * g) / det;
            if (!float.IsFinite(dn) || !float.IsFinite(dh)) return 0;
            // Shorten both by the same fraction so the point still travels the requested way.
            float fits = 1;
            if (MathF.Abs(dn) > 1e-7f) fits = MathF.Min(fits, (MathF.CopySign(most, dn) - neckDone) / dn);
            if (MathF.Abs(dh) > 1e-7f) fits = MathF.Min(fits, (MathF.CopySign(most, dh) - headDone) / dh);
            fits = MathF.Max(0, fits);
            dn = Math.Clamp(neckDone + dn * fits, -most, most) - neckDone;
            dh = Math.Clamp(headDone + dh * fits, -most, most) - headDone;
            neckDone += dn;
            headDone += dh;
            var turn = Quaternion.CreateFromAxisAngle(axis, dn);
            head = neck + Vector3.Transform(head - neck, turn);
            at = neck + Vector3.Transform(at - neck, turn);
            at = head + Vector3.Transform(at - head, Quaternion.CreateFromAxisAngle(axis, dh));
        }
        moves[0] = new(back[3], default, Quaternion.CreateFromAxisAngle(axis, neckDone));
        moves[1] = new(back[4], default, Quaternion.CreateFromAxisAngle(axis, headDone));
        return 2;
    }
}
