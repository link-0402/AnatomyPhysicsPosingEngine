using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// A squat or a kneel to glide to. GroundY is a world height, KneesBelow in model metres, the angles in radians, all else at size one.
/// Drop lowers the hips from where the rig rests, whatever the animation does with them. A kneel starts with them as high as
/// that squat and Seat takes them on to MostSit, from zero to one. They stay over the spot the squat at Over has them at.
/// </summary>
/// <param name="KneesBelow">How much lower a kneel's knees are drawn than a squat's feet, see <see cref="SupportHistory.KneesBelow"/>.</param>
public readonly record struct StanceTarget(float GroundY, float Drop, bool Kneel = false, float Seat = 0, float Over = 0,
    float MostSit = 68 * MathF.PI / 180, float KneesBelow = 0, float KneeHeight = .055f, float AnkleHeight = .045f, float ToeHeight = .015f);

/// <summary>Where a leg's knee, ankle and ball of the foot are, in model metres.</summary>
public readonly record struct StanceLeg(Vector3 Knee, Vector3 Ankle, Vector3 Ball);

/// <summary>Where the joint carrying the pelvis and back and both legs are, in model metres.</summary>
public readonly record struct StanceJoints(Vector3 Hips, StanceLeg Left, StanceLeg Right);

/// <summary>
/// A stance on its way, kept by the caller from one frame to the next. Default starts at the animation. To go on from
/// a stance another solver has shown, give its joints and how far on to its knees it was, from zero to one.
/// </summary>
public struct StanceGlide
{
    internal readonly StanceJoints? From;
    internal bool On;
    internal BodyReach.GlideJoints Shown;
    internal float Knelt, Before, Sit;

    public StanceGlide(in StanceJoints from, float kneeling = 0) => (From, Before) = (from, kneeling);

    /// <summary>Where the hips are going, in model metres.</summary>
    public Vector3 Goal { get; internal set; }

    /// <summary>How far they still are from there.</summary>
    public readonly float Left => Vector3.Distance(Shown.Hips, Goal);
}

public static partial class BodyReach
{
    // Which way the foot points instead of where its ball is, so that it can turn over on the way.
    internal readonly record struct GlideLeg(Vector3 Knee, Vector3 Ankle, Vector3 Way, float Planted = 0)
    {
        // Undo only the blend with the animation. Leave the planted part on the live pin across a handoff.
        public static GlideLeg TakeOver(in GlideLeg now, in StanceLeg shown, float kneeling, float weight)
        {
            var way = Unit(shown.Ball - shown.Ankle, now.Way);
            return new(now.Knee + (shown.Knee - now.Knee) / weight,
                now.Ankle * kneeling + (shown.Ankle - now.Ankle) / weight,
                now.Way * kneeling + (way - now.Way) / weight, 1 - kneeling);
        }

        // The planted share comes from this frame's pin, even if the root has moved since the last frame.
        public static GlideLeg OnPin(Vector3 knee) => new(knee, default, default, 1);

        // Keep the length through both blends. Normalizing here loses the inverse of a partial handoff.
        public static GlideLeg Lerp(in GlideLeg a, in GlideLeg b, float share) =>
            new(Vector3.Lerp(a.Knee, b.Knee, share), Vector3.Lerp(a.Ankle, b.Ankle, share),
                Vector3.Lerp(a.Way, b.Way, share), float.Lerp(a.Planted, b.Planted, share));
    }

    internal readonly record struct GlideJoints(Vector3 Hips, GlideLeg Left, GlideLeg Right)
    {
        public static GlideJoints Lerp(in GlideJoints a, in GlideJoints b, float share) =>
            new(Vector3.Lerp(a.Hips, b.Hips, share), GlideLeg.Lerp(a.Left, b.Left, share), GlideLeg.Lerp(a.Right, b.Right, share));
    }

    /// <summary>
    /// Let the hips, the knees and the feet all glide to a stance at once, on to the knees and off them as well. In a squat both feet
    /// keep their pins. On the way to a kneel each heel lifts as far as keeps the ball of the foot off the floor, and once the
    /// knees are down they keep to it, however the hips go on. The hips are level over both knees by as much as those carry.
    /// </summary>
    /// <param name="turn">The body turned by this about the joint that carries it, the pins left where they are.</param>
    /// <param name="step">How much of what is left of the way the joints go now. The caller sets the pace.</param>
    /// <param name="weight">How much of the stance to show, from the animation at zero to one.</param>
    /// <param name="moves">Needs LegMoves, plus three to level the hips. They go on the pose before the turn.</param>
    public static ReachResult GlideStance(in ReachFrame frame, Quaternion turn, in StanceTarget target, float step, float weight,
        Span<ReachMove> moves, ref StanceGlide glide, in ReachState previous = default)
    {
        if (moves.Length < LegMoves + 3 || !frame.Valid || !ReachMath.Valid(turn) || !(step is >= 0 and <= 1 && weight is >= 0 and <= 1) ||
            !(target.Drop >= 0 && target.Over >= 0 && target.Seat is >= 0 and <= 1 && target.MostSit is > 0 and <= MathF.PI / 2) ||
            !(target.KneeHeight >= 0 && target.AnkleHeight >= 0 && target.ToeHeight >= 0 && glide.Before is >= 0 and <= 1) ||
            !float.IsFinite((target.KneeHeight + target.AnkleHeight + target.ToeHeight) * frame.Unit) ||
            !float.IsFinite(target.GroundY + target.KneesBelow + (target.Drop + target.Over) * frame.Unit))
            return default;
        turn = Quaternion.Normalize(turn);
        var body = new GlideBody(frame, turn, target);
        if (!body.Valid)
            return default;

        var next = glide;
        if (!next.On)
        {
            var now = body.Now;
            next.Shown = next.From is { } from && weight > 0
                ? new(now.Hips + (from.Hips - now.Hips) / weight,
                    GlideLeg.TakeOver(now.Left, from.Left, next.Before, weight), GlideLeg.TakeOver(now.Right, from.Right, next.Before, weight))
                : new(now.Hips, GlideLeg.OnPin(now.Left.Knee), GlideLeg.OnPin(now.Right.Knee));
            next.On = true;
        }
        next.Goal = body.Hips(out float sit);
        next.Sit = next.Knelt == 0 ? sit : float.Lerp(next.Sit, sit, step);
        next.Knelt = float.Lerp(next.Knelt, target.Kneel ? 1 : 0, step);
        next.Before *= 1 - step;
        var hips = Vector3.Lerp(next.Shown.Hips, next.Goal, step);
        // Gliding after hips that rise or sit back, knees already down would go through the floor.
        float down = target.Kneel ? MotionMath.SmoothStep(Math.Clamp((next.Knelt - .9f) / .09f, 0, 1)) : 0;
        hips += body.Settling(next.Shown.Hips, hips, .6f * step) * down;
        var goal = target.Kneel ? body.Knees(Vector3.Lerp(next.Goal, hips, down), next.Sit) : body.Soles(next.Goal);
        next.Shown = GlideJoints.Lerp(next.Shown, goal, float.Lerp(step, 1, down)) with { Hips = hips };
        var shown = GlideJoints.Lerp(body.Now, next.Shown, weight);

        var roll = body.Level(MotionMath.SmoothStep(MathF.Min(1, 2 * MathF.Min(MathF.Max(next.Knelt, next.Before), weight))));
        // Solve in the original root, with the sockets already turned. Turning a virtual root would
        // also turn the hip translation and, under unequal scale, change the distance between pins.
        var hinge = Quaternion.Normalize(turn * roll);
        var placed = frame with
        {
            Left = body.Pin(frame.Rig.Left, body.Now.Left, shown.Left, shown.Hips, hinge),
            Right = body.Pin(frame.Rig.Right, body.Now.Right, shown.Right, shown.Hips, hinge)
        };
        var result = Stand(placed, frame.ToWorld(shown.Hips), 0, false, moves, previous, hinge);
        if (!result.Found)
            return default;
        // The caller turns about the moved hips last. Express the leg turns in the axes before that turn.
        moves[0] = moves[0] with { Rotation = roll };
        if (turn != Quaternion.Identity)
            for (int i = 1; i < LegMoves; i++)
                moves[i] = moves[i] with { Rotation = Quaternion.Normalize(Quaternion.Conjugate(turn) * moves[i].Rotation * turn) };
        glide = next;
        return Balance(frame, result, moves, roll);
    }

    // One body in one frame of a glide. All in the model space the caller keeps, before the turn.
    private readonly ref struct GlideBody
    {
        private readonly ReachFrame frame;
        private readonly StanceTarget target;
        private readonly Floor floor;
        private readonly Quaternion turn;
        private readonly Vector3 forward, left, joint;
        // The thigh sockets off the joint that carries them: forward, up and to the left, the hips level on a kneel.
        private readonly Vector3 leftHip, rightHip;
        private readonly Vector2 leftLeg, rightLeg;
        // At rest from the side, forward and up.
        private readonly Vector2 rest, hip, ankle;
        private readonly float thigh, shin, aside;
        public readonly GlideJoints Now;

        public GlideBody(in ReachFrame frame, Quaternion turn, in StanceTarget target)
        {
            this.frame = frame;
            (this.target, this.turn) = (target, turn);
            floor = new(frame, new(target.GroundY, 0, KneeHeight: target.KneeHeight, AnkleHeight: target.AnkleHeight));
            (forward, left) = (Vector3.Transform(floor.Forward, turn), Vector3.Transform(floor.Left, turn));
            joint = frame.Model[frame.Rig.Body].Position;
            (leftLeg, rightLeg) = (Lengths(frame.Model, frame.Rig.Left), Lengths(frame.Model, frame.Rig.Right));
            var level = Level(1);
            (leftHip, rightHip) = (Socket(frame.Rig.Left, level), Socket(frame.Rig.Right, level));
            Now = new(joint, Live(frame, frame.Rig.Left, frame.Left), Live(frame, frame.Rig.Right, frame.Right));

            // The rig rests at its own size. The legs tell how big the live one is.
            var bones = frame.Rig.Left;
            var (one, other) = (Lengths(frame.Rig.Rest, bones), Lengths(frame.Rig.Rest, frame.Rig.Right));
            float size = (leftLeg.X + leftLeg.Y + rightLeg.X + rightLeg.Y) / (one.X + one.Y + other.X + other.Y);
            var (hips, socket, knee, end) = (frame.Rig.Rest[frame.Rig.Body].Position * size, frame.Rig.Rest[bones.Thigh].Position * size,
                frame.Rig.Rest[bones.Knee].Position * size, frame.Rig.Rest[bones.Ankle].Position * size);
            (rest, hip, ankle) = (Side(hips), Side(socket), Side(end));
            thigh = Vector2.Distance(hip, Side(knee));
            shin = Vector2.Distance(Side(knee), ankle);
            aside = MathF.Abs(floor.Side(socket));
        }

        public bool Valid => thigh > Roundoff && shin > Roundoff && float.IsFinite(thigh + shin + aside + rest.LengthSquared() + hip.LengthSquared());

        private Vector2 Side(Vector3 p) => new(floor.Depth(p), floor.Height(p));
        private Vector3 At(float ahead, float up) => forward * ahead + floor.Up * up;

        private Vector3 Socket(ReachRig.Leg bones, Quaternion level)
        {
            var off = Vector3.Transform(frame.Model[bones.Thigh].Position - joint, level);
            return new(floor.Depth(off), floor.Height(off), floor.Side(off));
        }

        // The thigh's and the shin's. A pin can hold the foot away from both.
        private static Vector2 Lengths(ReadOnlySpan<MotionTransform> model, ReachRig.Leg bones) =>
            new(Vector3.Distance(model[bones.Thigh].Position, model[bones.Knee].Position), Vector3.Distance(model[bones.Knee].Position, model[bones.Ankle].Position));

        private static GlideLeg Live(in ReachFrame frame, ReachRig.Leg bones, FootTarget? pin)
        {
            var end = frame.Model[bones.Ankle];
            var ball = bones.Toe < 0 ? Vector3.UnitZ : frame.Model[bones.Toe].Position - end.Position;
            if (pin is not { } given)
                return new(frame.Model[bones.Knee].Position, end.Position, Unit(ball, Vector3.UnitZ));
            var own = Quaternion.Conjugate(Quaternion.Normalize(frame.Root.Rotation)) * given.Turn * Quaternion.Conjugate(end.Rotation);
            return new(frame.Model[bones.Knee].Position, frame.ToModel(given.At), Unit(Vector3.Transform(ball, Quaternion.Normalize(own)), Vector3.UnitZ));
        }

        // Straight down, and back only as far as keeps the soles flat with the shins at their steepest.
        private Vector2 Squat(float drop)
        {
            const float most = 50 * Degree;
            var at = hip - new Vector2(0, drop * frame.Unit);
            var knee = ankle + shin * new Vector2(MathF.Sin(most), MathF.Cos(most));
            float down = at.Y - knee.Y;
            return MathF.Abs(down) < thigh ? at with { X = MathF.Min(at.X, knee.X - Flat(thigh, down)) } : at;
        }

        /// <summary>Where the hips go, and how far back the thighs lean on the knees.</summary>
        public Vector3 Hips(out float sit)
        {
            sit = 0;
            var off = hip - rest;
            var low = Squat(target.Drop);
            if (!target.Kneel)
                return At(low.X - off.X, low.Y - off.Y);
            sit = SitForHeight(low.Y + target.KneesBelow, floor.Knee, thigh, 0, target.MostSit);
            sit = float.Lerp(sit, target.MostSit, target.Seat);
            // Upright, a thigh whose knee is off to the side doesn't get as high. The knees keep their place.
            float apart = Apart(sit);
            float most = floor.Knee + MathF.Min(Flat(leftLeg.X, apart - leftHip.Z) - leftHip.Y, Flat(rightLeg.X, apart + rightHip.Z) - rightHip.Y);
            return At(Squat(target.Over).X - off.X, MathF.Min(floor.Knee + thigh * MathF.Cos(sit) - off.Y, most));
        }

        /// <summary>The soles on their pins, the knees ahead.</summary>
        public GlideJoints Soles(Vector3 hips) => new(hips, Bent(frame.Rig.Left, leftLeg, Now.Left, hips), Bent(frame.Rig.Right, rightLeg, Now.Right, hips));

        private GlideLeg Bent(ReachRig.Leg bones, Vector2 lengths, in GlideLeg leg, Vector3 hips)
        {
            var from = hips + Vector3.Transform(frame.Model[bones.Thigh].Position - joint, turn);
            float far = Vector3.Distance(from, leg.Ankle), most = (lengths.X + lengths.Y) * .999f;
            var to = far > most ? from + (leg.Ankle - from) * (most / far) : leg.Ankle;
            var mid = from + Vector3.UnitX * lengths.X;
            TwoBone.Toward(from, mid, mid + Vector3.UnitX * lengths.Y, to, forward, out _, out var knee, out _);
            return GlideLeg.OnPin(knee);
        }

        /// <summary>Both knees on the floor under hips there, as far ahead as the thighs reach and a little apart sat back.</summary>
        public GlideJoints Knees(Vector3 hips, float sit)
        {
            float apart = Apart(sit);
            return new(hips, Knee(leftLeg, hips, leftHip, apart), Knee(rightLeg, hips, rightHip, -apart));
        }

        /// <summary>How much less the hips sink for now. Under a thigh straight up the knee would slide far ahead at the first millimetre.</summary>
        public Vector3 Settling(Vector3 from, Vector3 to, float most)
        {
            float length = MathF.Min(leftLeg.X, rightLeg.X), socket = MathF.Min(leftHip.Y, rightHip.Y) - floor.Knee;
            float ahead = Flat(length, MathF.Min(length, floor.Height(from) + socket)) + most * frame.Unit;
            float above = floor.Height(to) + socket;
            return ahead < length && above < Flat(length, ahead) ? floor.Up * (Flat(length, ahead) - above) : default;
        }

        private float Apart(float sit) => aside * (1 + .5f * sit / target.MostSit);

        // Each leg by its own lengths. The foot lies back with room for its toes.
        private GlideLeg Knee(Vector2 lengths, Vector3 hips, Vector3 socket, float apart)
        {
            float above = floor.Height(hips) + socket.Y - floor.Knee;
            float ahead = Vector3.Dot(hips, forward) + socket.X + Flat(Flat(lengths.X, above), apart - socket.Z);
            float back = ahead - Flat(lengths.Y, floor.Knee - floor.Ankle);
            return new(At(ahead, floor.Knee) + left * apart, At(back, floor.Ankle) + left * apart, Vector3.Normalize(-.11f * forward - .03f * floor.Up));
        }

        public FootTarget Pin(ReachRig.Leg bones, in GlideLeg now, in GlideLeg leg, Vector3 hips, Quaternion hinge)
        {
            var at = leg.Ankle + now.Ankle * leg.Planted;
            var way = Unit(leg.Way + now.Way * leg.Planted, now.Way);
            // Lift only this heel, using the ball as far from the ankle as the live foot has it.
            if (bones.Toe >= 0)
            {
                float foot = Vector3.Distance(frame.Model[bones.Ankle].Position, frame.Model[bones.Toe].Position);
                float least = MathF.Min(floor.Ground + target.ToeHeight * frame.Unit, floor.Height(now.Ankle + now.Way * foot));
                at += floor.Up * MathF.Max(0, least - floor.Height(at + way * foot));
            }

            var root = Quaternion.Normalize(frame.Root.Rotation);
            var pin = bones.Thigh == frame.Rig.Left.Thigh ? frame.Left : frame.Right;
            var stands = pin?.Turn ?? root * frame.Model[bones.Ankle].Rotation;
            var socket = hips + Vector3.Transform(frame.Model[bones.Thigh].Position - joint, hinge);
            var over = root * TwoBone.Between(now.Way, way) * Quaternion.Conjugate(root);
            return new(frame.ToWorld(at), Quaternion.Normalize(over * stands), frame.ToWorld(leg.Knee) - frame.ToWorld(socket));
        }

        /// <summary>The turn that takes so much of the sideways tilt out of the hips. None without the back to turn against it.</summary>
        public Quaternion Level(float share)
        {
            if (!(share > 0))
                return Quaternion.Identity;
            foreach (int bone in frame.Rig.Back[..3])
                if (bone < 0 || !ReachMath.Valid(frame.Model[bone]))
                    return Quaternion.Identity;
            var span = frame.Model[frame.Rig.Left.Thigh].Position - frame.Model[frame.Rig.Right.Thigh].Position;
            return Quaternion.CreateFromAxisAngle(floor.Forward, -MathF.Atan2(floor.Height(span), floor.Side(span)) * share);
        }
    }
}
