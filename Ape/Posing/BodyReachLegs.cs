using System.Numerics;

namespace Ape.Posing;

/// <summary>Translate this branch, then turn it about the moved joint. Both changes are in model space, parent first.</summary>
public readonly record struct ReachMove(int Bone, Vector3 Translation, Quaternion Rotation);

/// <summary>Where the knees bent off the legs' lines in model space, before the user's swing. Keep only the pose shown.</summary>
public readonly record struct ReachState(Vector3 LeftPole, Vector3 RightPole)
{
    /// <summary>The posture kept by Solve, or null after a prescribed pose.</summary>
    public ReachPosture? Posture { get; internal init; }
    internal ReachSpots Spots { get; init; }
}

/// <summary>The body's achieved position, the way still to go and the larger support error, in world metres.</summary>
public readonly record struct ReachResult(int MoveCount, Vector3 Hips, Vector3 Remaining, float SupportError, ReachState Next)
{
    /// <summary>The cost of the posture chosen by Solve. Zero for a prescribed pose.</summary>
    public float Cost { get; internal init; }

    /// <summary>Forward bend already applied about the hips when kneeling, in radians.</summary>
    public float Hinge { get; internal init; }

    /// <summary>False for an unusable pose, incompatible pins or too little output room. No moves were written.</summary>
    public bool Found => MoveCount != 0;
}

/// <summary>A live body reaching from its feet or its knees. Only the caller's moves are written.</summary>
public static partial class BodyReach
{
    /// <summary>The body and each leg's thigh, knee and ankle.</summary>
    public const int LegMoves = 7;

    /// <summary>Put the joint carrying the pelvis and back (n_hara) as near the world target as both legs allow.</summary>
    public static ReachResult PlaceHips(in ReachFrame frame, Vector3 target, Span<ReachMove> moves, in ReachState previous = default) =>
        Stand(frame, target, 0, false, moves, previous, Quaternion.Identity);

    /// <summary>
    /// Lower the hips by drop at size one, sitting back a little. Straight goes down over the feet until the shins
    /// lean forward 50 degrees, then sits back just enough to keep the soles flat.
    /// </summary>
    public static ReachResult Squat(in ReachFrame frame, float drop, bool straight, Span<ReachMove> moves, in ReachState previous = default) =>
        Stand(frame, null, drop, straight, moves, previous, Quaternion.Identity);

    private static ReachResult Stand(in ReachFrame frame, Vector3? target, float drop, bool straight,
        Span<ReachMove> moves, in ReachState previous, Quaternion hinge)
    {
        if (moves.Length < LegMoves || !frame.Valid || !(drop >= 0) ||
            !float.IsFinite(previous.LeftPole.LengthSquared()) || !float.IsFinite(previous.RightPole.LengthSquared()))
            return default;
        var left = new Leg(frame, frame.Rig.Left, frame.Left, hinge);
        var right = new Leg(frame, frame.Rig.Right, frame.Right, hinge);
        if (!left.Valid || !right.Valid)
            return default;

        var body = frame.Model[frame.Rig.Body].Position;
        var shift = target is { } at ? frame.ToModel(at) - body : new Vector3(0, -drop, straight ? 0 : -.3f * drop) * frame.Unit;
        var goal = target ?? frame.ToWorld(body + shift);
        if (!float.IsFinite(shift.LengthSquared()) || !float.IsFinite(goal.LengthSquared()))
            return default;
        if (target == null)
        {
            // Don't go through a tucked leg and out the other side on a very short body.
            shift.Y = MathF.Max(shift.Y, MathF.Min(0, MathF.Max(left.Centre.Y + left.Near, right.Centre.Y + right.Near)));
            if (drop > 0)
                shift.Z = straight ? MathF.Min(left.BackAt(shift.Y), right.BackAt(shift.Y)) : .3f * shift.Y;
        }
        if (!Fit(left, right, shift, out shift))
            return default;

        var l = left.Bend(frame, shift, previous.LeftPole, false);
        var r = right.Bend(frame, shift, previous.RightPole, true);
        return Supported(frame, moves, shift, l, r, goal, hinge);
    }

    private static ReachResult Supported(in ReachFrame frame, Span<ReachMove> moves, Vector3 shift, in Turns l,
        in Turns r, Vector3? goal, Quaternion hinge)
    {
        var hips = frame.ToWorld(frame.Model[frame.Rig.Body].Position + shift);
        var remaining = (goal ?? hips) - hips;
        if (!l.Valid || !r.Valid || !ReachMath.Valid(hinge) || !float.IsFinite(shift.LengthSquared()) ||
            !float.IsFinite(hips.LengthSquared()) || !float.IsFinite(remaining.LengthSquared()))
            return default;

        moves[0] = new(frame.Rig.Body, shift, hinge);
        l.Write(frame.Rig.Left, moves[1..]);
        r.Write(frame.Rig.Right, moves[4..]);
        return new(LegMoves, hips, remaining, MathF.Max(l.Error, r.Error), new(l.Pole, r.Pole));
    }

    private readonly record struct Turns(Quaternion Thigh, Quaternion Knee, Quaternion Foot, Vector3 Pole, float Error)
    {
        // Even a straight leg hands its pole to the next frame.
        public bool Valid => ReachMath.Valid(Thigh) && ReachMath.Valid(Knee) && ReachMath.Valid(Foot) &&
            float.IsFinite(Pole.LengthSquared()) && float.IsFinite(Error);

        public void Write(ReachRig.Leg leg, Span<ReachMove> moves)
        {
            moves[0] = new(leg.Thigh, default, Thigh);
            moves[1] = new(leg.Knee, default, Knee);
            moves[2] = new(leg.Ankle, default, Foot);
        }
    }

    // In the space of hip translations each leg allows a shell centred on the pin minus the hip.
    private readonly partial struct Leg
    {
        private readonly Vector3 hip, upper, lower, original, pin, world, toe, pole;
        private readonly Quaternion turn;
        private readonly float thigh, shin, swing;
        public Vector3 Centre => pin - hip;
        public float Near => MathF.Abs(thigh - shin);
        public float Far => thigh + shin;

        public Leg(in ReachFrame frame, ReachRig.Leg bones, FootTarget? foot)
        {
            var ankle = frame.Model[bones.Ankle];
            hip = frame.Model[bones.Thigh].Position;
            original = ankle.Position - hip;
            var knee = frame.Model[bones.Knee].Position;
            upper = knee - hip;
            // The calf link between knee and ankle keeps its animated turn.
            lower = ankle.Position - knee;
            thigh = upper.Length();
            shin = lower.Length();
            if (foot is { } given)
            {
                var inverse = Quaternion.Conjugate(Quaternion.Normalize(frame.Root.Rotation));
                world = given.At;
                pin = frame.ToModel(world);
                turn = Quaternion.Normalize(inverse * given.Turn * Quaternion.Conjugate(ankle.Rotation));
                pole = Vector3.Transform(given.Pole, inverse) / frame.Root.Scale;
                swing = given.Swing;
            }
            else
            {
                world = frame.ToWorld(ankle.Position);
                pin = ankle.Position;
                turn = Quaternion.Identity;
            }
            if (bones.Toe >= 0)
                toe = Vector3.Transform(frame.Model[bones.Toe].Position - ankle.Position, turn);
        }

        // Only for where the hips may go: a shell of its own about the pin.
        public Leg(Vector3 hip, Vector3 pin, float near, float far) : this()
        {
            (this.hip, this.pin, thigh, shin) = (hip, pin, (far + near) / 2, (far - near) / 2);
        }

        public bool Valid => thigh > 1e-4f && shin > 1e-4f && float.IsFinite(Far) && float.IsFinite(Centre.LengthSquared()) &&
            ReachMath.Valid(turn) && float.IsFinite(pole.LengthSquared()) && float.IsFinite(swing);

        // Put the shin at its steepest forward tilt and trace the thigh back to the requested height.
        public float BackAt(float shiftY)
        {
            const float most = 50 * MathF.PI / 180;
            float y = shiftY - Centre.Y - shin * MathF.Cos(most);
            return MathF.Abs(y) < thigh ? MathF.Min(0, Centre.Z + shin * MathF.Sin(most) - MathF.Sqrt(thigh * thigh - y * y)) : 0;
        }

        public bool Fits(Vector3 shift)
        {
            float distance = Vector3.Distance(shift, Centre);
            return distance >= Near - Roundoff && distance <= Far + Roundoff;
        }

        public Vector3 Project(Vector3 shift)
        {
            var off = shift - Centre;
            return Centre + Unit(off, Vector3.UnitY) * Math.Clamp(off.Length(), Near, Far);
        }

        public Turns Bend(in ReachFrame frame, Vector3 shift, Vector3 previous, bool right, Vector3? toward = null)
        {
            var line = Centre - shift;
            float distance = line.Length();
            var axis = Unit(line, -Vector3.UnitY);
            var way = toward is { } direction ? Unit(Across(direction, axis), previous) :
                KneeWay(frame, axis, previous, right, -shift.Y);
            if (toward == null && line == original && pole == default && swing == 0)
                return new(Quaternion.Identity, Quaternion.Identity, turn, way, Vector3.Distance(world, frame.ToWorld(hip + shift + original)));
            var outwards = toward != null || swing == 0 ? way :
                Vector3.Transform(way, Quaternion.CreateFromAxisAngle(axis, right ? -swing : swing));

            // At full extension the knee lies on the line exactly. Reserving bend room here would move the foot.
            float along = distance >= Far - Roundoff ? thigh :
                distance <= Near + Roundoff ? (thigh == shin ? 0 : MathF.CopySign(thigh, thigh - shin)) :
                ((thigh - shin) * Far + distance * distance) / (2 * distance);
            var toKnee = axis * along + outwards * MathF.Sqrt(MathF.Max(0, thigh * thigh - along * along));
            var first = Aim(upper, toKnee, outwards);
            var bent = Vector3.Transform(upper, first);
            var calf = Vector3.Transform(lower, first);
            var second = Aim(calf, line - bent, -outwards);
            var at = hip + shift + bent + Vector3.Transform(calf, second);
            var foot = Quaternion.Normalize(turn * Quaternion.Conjugate(second * first));
            return new(first, second, foot, way, Vector3.Distance(world, frame.ToWorld(at)));
        }

        private Vector3 KneeWay(in ReachFrame frame, Vector3 axis, Vector3 previous, bool right, float down)
        {
            var asked = Across(pole, axis);
            if (asked.LengthSquared() > 1e-10f)
                return Vector3.Normalize(asked);

            var ahead = Across(toe with { Y = 0 }, axis);
            int hips = frame.Rig.Hips;
            var natural = ahead.LengthSquared() > 1e-10f ? Vector3.Normalize(ahead) : LimbSwing.Natural(axis,
                frame.Model[hips].Rotation * Quaternion.Conjugate(frame.Rig.Rest[hips].Rotation), LimbKind.Leg, right);
            var own = Across(upper, Unit(original, axis));
            // Fade in the animated pole from 1.5 to 4.5 degrees. A hard cut here jumps on an idle.
            float trust = MotionMath.SmoothStep(Math.Clamp((own.Length() / thigh - .02618f) / (.07846f - .02618f), 0, 1));
            float share = MotionMath.SmoothStep(Math.Clamp(down / (.12f * frame.Unit), 0, 1));
            var live = Unit(Across(own, axis), natural);
            var wanted = live * (trust * (1 - share)) + natural * share;
            // Start in the same direction a held pose would settle on.
            var kept = Unit(Across(previous, axis), Unit(wanted, natural));
            return Unit(wanted + kept * ((1 - trust) * (1 - share)), natural);
        }
    }

    private const float Roundoff = 1e-6f;
    private static Vector3 Unit(Vector3 v, Vector3 fallback) => v.LengthSquared() > 1e-12f ? Vector3.Normalize(v) : fallback;
    private static Vector3 Across(Vector3 v, Vector3 axis) => Vector3.Cross(axis, Vector3.Cross(v, axis));

    // Between snaps a near half turn to a half turn. Go by a point in the bend's plane to keep the ankle on its pin.
    private static Quaternion Aim(Vector3 from, Vector3 to, Vector3 bend)
    {
        var q = TwoBone.Between(from, to);
        if (q.W > .01f)
            return q;
        var axis = Vector3.Normalize(from);
        var via = Unit(Across(to, axis), Across(bend, axis));
        if (via.LengthSquared() < 1e-10f)
            return q;
        return Quaternion.Normalize(TwoBone.Between(via, to) * TwoBone.Between(from, via));
    }

    // The nearest allowed translation is on one boundary or on the circle where two boundaries meet.
    // Solving that circle directly also covers two fully stretched legs where alternate projections converge slowly.
    private static bool Fit(in Leg left, in Leg right, Vector3 wanted, out Vector3 shift)
    {
        shift = wanted;
        bool l = left.Fits(wanted), r = right.Fits(wanted);
        if (l && r)
            return true;
        if (!l && right.Fits(shift = left.Project(wanted)))
            return true;
        if (!r && left.Fits(shift = right.Project(wanted)))
            return true;

        var span = right.Centre - left.Centre;
        float distance = span.Length();
        if (distance < Roundoff)
            return false;
        var axis = span / distance;
        var radial = Across(wanted - left.Centre, axis);
        var way = Unit(radial, Unit(Across(Vector3.UnitY, axis), -Vector3.UnitZ));
        float best = float.PositiveInfinity;
        for (int i = 0; i < 4; i++)
        {
            float a = (i & 1) == 0 ? left.Far : left.Near;
            float b = (i & 2) == 0 ? right.Far : right.Near;
            if (distance > a + b + Roundoff || distance < MathF.Abs(a - b) - Roundoff)
                continue;
            float along = ((a - b) * (a + b) + distance * distance) / (2 * distance);
            var at = left.Centre + axis * along + way * MathF.Sqrt(MathF.Max(0, a * a - along * along));
            float cost = Vector3.DistanceSquared(wanted, at);
            if (cost < best)
                (best, shift) = (cost, at);
        }
        return float.IsFinite(best);
    }
}
