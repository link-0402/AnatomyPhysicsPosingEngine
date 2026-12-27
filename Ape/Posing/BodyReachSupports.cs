using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Sit back in radians from upright. GroundY and the optional height of n_hara (HipY) are world heights.
/// Other distances are at size one. KneeAhead measures from the root, Spread from the centre to each knee.
/// KneeWidth sets the full distance across the knees about the middle of the hips instead.
/// LevelHips removes a fraction of the sideways tilt as the knees take the weight.
/// Without KneeAhead keep the depth of the straight squat at Drop. Transfer goes from that squat to both knees.
/// </summary>
public readonly record struct KneelTarget(float GroundY, float Sit, float? KneeAhead = null, float Spread = 0,
    float KneeHeight = .055f, float AnkleHeight = .045f, float Drop = 0, float Transfer = 1, float? HipY = null,
    float? KneeWidth = null, float LevelHips = 0);

/// <summary>What a raised heel does to its foot, in model axes: the ankle's way in metres and the turn of the foot about the ball.</summary>
public readonly record struct HeelLift(Vector3 By, Quaternion Turn);

public static partial class BodyReach
{
    /// <summary>The legs and a counter-turn of each toe.</summary>
    public const int TiptoeMoves = LegMoves + 2;

    /// <summary>Raise each heel by rise at size one, up to the top of its arc about the ball of the foot.</summary>
    public static ReachResult Tiptoe(in ReachFrame frame, float rise, Span<ReachMove> moves, in ReachState previous = default)
    {
        if (moves.Length < TiptoeMoves || !frame.Valid || !frame.Rig.CanTiptoe || !(rise >= 0) || !float.IsFinite(rise * frame.Unit))
            return default;

        var up = Vector3.Normalize(HeightAxis(frame.Root));
        float lift = rise * frame.Unit;
        if (!Roll(frame, frame.Rig.Left, frame.Left, up, lift, out var left, out var l) ||
            !Roll(frame, frame.Rig.Right, frame.Right, up, lift, out var right, out var r))
            return default;

        var hips = frame.ToWorld(frame.Model[frame.Rig.Body].Position + up * lift);
        var raised = frame with { Left = left, Right = right };
        var result = PlaceHips(raised, hips, moves, previous);
        if (!result.Found)
            return default;
        moves[LegMoves] = new(frame.Rig.Left.Toe, default, Quaternion.Conjugate(l));
        moves[LegMoves + 1] = new(frame.Rig.Right.Toe, default, Quaternion.Conjugate(r));
        return result with { MoveCount = TiptoeMoves };
    }

    /// <summary>
    /// One heel up over the ball of its foot by a share from 0 to 1 of most radians. Joints in model metres, unit their size. The heel
    /// stays down as far as the foot isn't flat below its knee, with the legs crossed or lying down. On a leg almost straight it comes up
    /// more gently: the knee moves with the square root of the lift. Turn the toes back by the conjugate to keep them on the floor.
    /// </summary>
    public static HeelLift LiftHeel(Vector3 hip, Vector3 knee, Vector3 ankle, Vector3 ball, float share, float unit = 1, float most = 25 * Degree)
    {
        var foot = ball - ankle;
        var level = new Vector3(foot.X, 0, foot.Z);
        // Flat has the ball ahead of the ankle and hardly lower. Upright has the knee well above it.
        float flat = Math.Clamp((level.Length() - .8f * MathF.Abs(foot.Y + .05f * unit)) / (.03f * unit), 0, 1) *
            Math.Clamp(((knee.Y - ankle.Y) / unit - .18f) / .08f, 0, 1);
        if (!(share > 0 && flat > 0))
            return new(default, Quaternion.Identity);
        float straight = Math.Clamp((Vector3.Dot(Unit(knee - hip, default), Unit(ankle - knee, default)) - .99f) * 100, 0, 1);
        share *= 1 - .3f * straight * straight * (1 - share * share);
        var turn = Quaternion.CreateFromAxisAngle(Unit(Vector3.Cross(Vector3.UnitY, level), Vector3.UnitX), share * flat * most);
        return new(foot - Vector3.Transform(foot, turn), turn);
    }

    private static bool Roll(in ReachFrame frame, ReachRig.Leg bones, FootTarget? pin, Vector3 up, float lift,
        out FootTarget? raised, out Quaternion roll)
    {
        raised = pin;
        roll = Quaternion.Identity;
        var ankle = frame.Model[bones.Ankle];
        var root = Quaternion.Normalize(frame.Root.Rotation);
        var foot = pin ?? new FootTarget(frame.ToWorld(ankle.Position), root * ankle.Rotation);
        var turn = Quaternion.Normalize(Quaternion.Conjugate(root) * foot.Turn * Quaternion.Conjugate(ankle.Rotation));
        var offset = Vector3.Transform(frame.Model[bones.Toe].Position - ankle.Position, turn);
        float radius = offset.Length();
        if (!(radius > Roundoff))
            return false;
        if (lift == 0)
            return true;

        float height = -Vector3.Dot(offset, up);
        float pitch = MathF.Asin(Math.Clamp((height + lift) / radius, -1, 1));
        var axis = Unit(Vector3.Cross(up, offset), Unit(Across(Vector3.UnitX, up), Vector3.UnitZ));
        roll = Quaternion.CreateFromAxisAngle(axis, pitch - MathF.Asin(Math.Clamp(height / radius, -1, 1)));
        if (!ReachMath.Valid(roll))
            return false;
        var ball = frame.ToModel(foot.At) + offset;
        raised = foot with {
            At = frame.ToWorld(ball - Vector3.Transform(offset, roll)),
            Turn = Quaternion.Normalize(root * roll * Quaternion.Conjugate(root) * foot.Turn),
        };
        return true;
    }

    // Dotting a model offset with this gives its change in world height, even under unequal root scale.
    private static Vector3 HeightAxis(in MotionTransform root) =>
        Vector3.Transform(Vector3.UnitY, Quaternion.Conjugate(Quaternion.Normalize(root.Rotation))) * root.Scale;

    private readonly struct Floor
    {
        public readonly Vector3 Up, Forward, Left;
        public readonly float Ground, Knee, Ankle, Scale;

        public Floor(in ReachFrame frame, in KneelTarget target)
        {
            var axis = HeightAxis(frame.Root);
            Scale = axis.Length();
            Up = axis / Scale;
            Forward = Unit(Across(Vector3.UnitZ, Up), Vector3.UnitY);
            Left = Vector3.Cross(Up, Forward);
            // The root already includes any lift from the shoes.
            Ground = (target.GroundY - frame.Root.Position.Y) / Scale;
            Knee = Ground + target.KneeHeight * frame.Unit;
            Ankle = Ground + target.AnkleHeight * frame.Unit;
        }

        public float Height(Vector3 p) => Vector3.Dot(p, Up);
        public float Depth(Vector3 p) => Vector3.Dot(p, Forward);
        public float Side(Vector3 p) => Vector3.Dot(p, Left);
    }

    /// <summary>
    /// Settle onto both knees, or rise on them to HipY, up to upright. At half transfer the knees and soles
    /// all bear weight. Supply the same starting pose throughout, including on the way back. Allow three
    /// more moves than LegMoves for the back when levelling the hips.
    /// </summary>
    public static ReachResult Kneel(in ReachFrame frame, in KneelTarget target, Span<ReachMove> moves, in ReachState previous = default)
    {
        if (target.LevelHips > 0 && target.Transfer > 0 && moves.Length < LegMoves + 3)
            return default;
        var legs = Kneel(frame, target, moves, previous, true, Quaternion.Identity, null, out var roll);
        return Balance(frame, legs, moves, roll);
    }

    private static bool ValidWidth(float? width, float unit) =>
        width is not { } value || value >= 0 && float.IsFinite(value * unit);

    private static ReachResult Kneel(in ReachFrame frame, in KneelTarget target, Span<ReachMove> moves, in ReachState previous,
        bool straight, Quaternion hinge, float? kneeStop, out Quaternion roll)
    {
        roll = Quaternion.Identity;
        if (moves.Length < LegMoves || !frame.Valid || !(target.Transfer is >= 0 and <= 1) ||
            !(target.LevelHips is >= 0 and <= 1) ||
            !(MathF.Abs(target.Sit) <= MathF.PI / 2) || !(target.Drop >= 0 && target.Spread >= 0 &&
            target.KneeHeight >= 0 && target.AnkleHeight >= 0) ||
            !float.IsFinite((target.Drop + target.Spread + target.KneeHeight + target.AnkleHeight) * frame.Unit) ||
            !float.IsFinite(target.GroundY) || !ValidWidth(target.KneeWidth, frame.Unit) ||
            !float.IsFinite(target.HipY ?? 0) || !float.IsFinite(target.KneeAhead ?? 0))
            return default;
        if (target.Transfer == 0)
            return Squat(frame, target.Drop, straight, moves, previous);

        float t = target.Transfer * 2 - 1;
        float sit = target.Sit;
        if (target.HipY == null && sit < 0 && t is > 0 and < 1)
        {
            // Going straight from forward to backward can swing a knee either way round the hip.
            // Settle upright first. Let the time past upright shrink to zero with the angle.
            const float settle = 45 * Degree;
            float upright = settle / (settle - sit);
            sit = t <= upright ? 0 : sit * MotionMath.SmoothStep((t - upright) / (1 - upright));
            t = MathF.Min(1, t / upright);
        }

        Span<ReachMove> start = stackalloc ReachMove[LegMoves];
        ReachResult standing = default;
        if (t < 1 || target.KneeAhead == null)
        {
            standing = Squat(frame, target.Drop, straight, start, previous);
            if (!standing.Found)
                return default;
        }

        var floor = new Floor(frame, target);
        if (target.LevelHips > 0)
        {
            foreach (int bone in frame.Rig.Back[..3])
                if (bone < 0 || !ReachMath.Valid(frame.Model[bone]))
                    return default;

            // Measure across the thigh sockets after the bow. At touchdown both knees bear weight.
            var span = frame.Model[frame.Rig.Left.Thigh].Position - frame.Model[frame.Rig.Right.Thigh].Position;
            span = Vector3.Transform(span, hinge);
            float tilt = MathF.Atan2(floor.Height(span), floor.Side(span));
            float amount = target.LevelHips * MotionMath.SmoothStep(MathF.Min(1, 2 * target.Transfer));
            roll = Quaternion.CreateFromAxisAngle(floor.Forward, -tilt * amount);
            hinge = Quaternion.Normalize(roll * hinge);
        }
        var left = new Leg(frame, frame.Rig.Left, frame.Left, hinge);
        var right = new Leg(frame, frame.Rig.Right, frame.Right, hinge);
        if (!left.Valid || !right.Valid)
            return default;
        var body = frame.Model[frame.Rig.Body].Position;
        float spread = target.Spread * frame.Unit;
        float a = left.Projected(floor, spread), b = right.Projected(floor, spread);
        float l = floor.Knee - floor.Height(left.Hip), r = floor.Knee - floor.Height(right.Hip);
        float low = MathF.Max(l, r), high = MathF.Min(l + a, r + b);
        if (!(low <= high))
            return default;

        float cosine = MathF.Cos(sit);
        float want = target.HipY is { } y ? (y - frame.ToWorld(body).Y) / floor.Scale :
            MathF.Min(l + a * cosine, r + b * cosine);
        float height = Math.Clamp(want, low, high);
        // Adding the hip offset and taking it away can leave a small bend at full height.
        float leftHeight = height == l + a ? a : height - l;
        float rightHeight = height == r + b ? b : height - r;
        float ahead = MathF.Min(Flat(a, leftHeight), Flat(b, rightHeight));
        if (target.HipY == null && sit < 0)
            ahead = -ahead;
        float depth = target.KneeAhead is { } z ? z * frame.Unit - ahead - MathF.Max(floor.Depth(left.Hip), floor.Depth(right.Hip)) :
            floor.Depth(start[0].Translation);
        Vector3 lk, rk;
        bool back = false;
        if (target.KneeWidth is { } apart)
        {
            // Equal and opposite offsets keep the centre with the hips, even on a swaying idle.
            float side = .5f * (apart * frame.Unit - floor.Side(left.Hip - right.Hip));
            float stagger = 0;
            if (target.HipY == null)
            {
                // Yaw can still put one hip ahead. Near upright let the thighs meet halfway in depth.
                float radius = side;
                if (target.LevelHips > 0)
                {
                    float half = .5f * floor.Depth(left.Hip - right.Hip) * target.LevelHips;
                    stagger = MathF.CopySign(MathF.Max(0, MathF.Abs(half) - MathF.Abs(ahead)), half);
                    radius = MathF.Sqrt(side * side + stagger * stagger);
                }
                // A vertical thigh has no room sideways. Give it up to 2 mm of height, so asking for
                // a width beyond reach cannot turn an upright kneel into a sit.
                float limit = MathF.Min(l + left.HeightAt(radius), r + right.HeightAt(radius));
                height = Math.Clamp(limit, MathF.Max(low, height - .002f * frame.Unit), height);
            }
            // Pick the direction of the final sit even while passing through upright. The thigh
            // with room left mustn't flip from in front of the hip to behind it in one frame.
            back = target.HipY == null && target.Sit < 0;
            lk = left.AtWidth(floor, height - l, side, back, stagger);
            rk = right.AtWidth(floor, height - r, -side, back, -stagger);
            // KneeAhead still places the hips. Only an explicit stop holds the farther knee back.
            if (kneeStop is { } stop)
                depth = MathF.Min(depth, stop * frame.Unit - MathF.Max(floor.Depth(left.Hip + lk), floor.Depth(right.Hip + rk)));
        }
        else
        {
            lk = left.Kneeling(floor, leftHeight, ahead, spread, false);
            rk = right.Kneeling(floor, rightHeight, ahead, spread, true);
        }
        var shift = floor.Up * height + floor.Forward * depth;

        Turns first, second;
        Vector3 lc = default, rc = default;
        if (t < 1)
        {
            var squat = start[0].Translation;
            // Meet the floor at the squat height where possible, before either foot comes free.
            float least = MathF.Max(l + left.ContactHeight(floor), r + right.ContactHeight(floor));
            if (least > high)
                return default;
            // Land over the middle of the shins when levelling or reaching. Coming up over the knees
            // can carry the back past a low goal and leaves a vertical thigh with no direction to follow.
            bool upright = straight && target.LevelHips == 0;
            float land = upright ? high : MathF.Min(l + left.ContactHeight(floor, .5f), r + right.ContactHeight(floor, .5f));
            float contact = Math.Clamp(MathF.Min(floor.Height(squat), land), least, high);
            float leftDepth = left.TouchDepth(floor, contact), rightDepth = right.TouchDepth(floor, contact);
            float forward = MathF.Max(leftDepth, rightDepth);
            // Where the feet trade the lead, the knee circles can touch at just one point.
            // Round the maximum by at most a millimetre so the knee can turn out gradually.
            float width = .004f * frame.Unit;
            float overlap = width - MathF.Abs(leftDepth - rightDepth);
            if (!upright && overlap > 0)
                forward += overlap * overlap / (4 * width);
            // With one foot behind the other, an upright thigh may have to bend to meet the farther ankle.
            float ceiling = MathF.Min(l + left.TouchHeight(floor, forward), r + right.TouchHeight(floor, forward));
            if (contact > ceiling)
            {
                contact = MathF.Max(least, ceiling);
                forward = MathF.Max(left.TouchDepth(floor, contact), right.TouchDepth(floor, contact));
            }
            var touch = floor.Up * contact + floor.Forward * forward;
            if (!left.Touch(floor, touch, false, out lc) || !right.Touch(floor, touch, true, out rc))
                return default;
            if (t <= 0)
            {
                float down = MotionMath.SmoothStep(1 + t);
                shift = Vector3.Lerp(squat, touch, down);
                // The bow can lift a hip before the descent gives a straight leg any slack.
                if (!Fit(left, right, shift, out shift))
                    return default;
                first = left.Lower(frame, shift, squat, start[1].Rotation, standing.Next.LeftPole,
                    touch, lc, down, false, target.LevelHips > 0);
                second = right.Lower(frame, shift, squat, start[4].Rotation, standing.Next.RightPole,
                    touch, rc, down, true, target.LevelHips > 0);
                return Supported(frame, moves, shift, first, second, null, hinge);
            }
            t = MotionMath.SmoothStep(t);
            shift = Vector3.Lerp(touch, shift, t);
        }
        first = left.Settle(frame, floor, shift, lc, lk, -.2f * spread, t,
            target.KneeWidth != null, back ? floor.Left : floor.Forward);
        second = right.Settle(frame, floor, shift, rc, rk, .2f * spread, t,
            target.KneeWidth != null, back ? -floor.Left : floor.Forward);
        Vector3? goal = want == height ? null : frame.ToWorld(body + shift) + Vector3.UnitY * ((want - height) * floor.Scale * t);
        return Supported(frame, moves, shift, first, second, goal, hinge);
    }

    private static float Flat(float length, float vertical) => MathF.Sqrt(MathF.Max(0, (length - vertical) * (length + vertical)));

    private readonly partial struct Leg
    {
        public Vector3 Hip => hip;

        // The pelvis carries the leg into the bow. Its pin and the desired foot turn stay behind.
        public Leg(in ReachFrame frame, ReachRig.Leg bones, FootTarget? foot, Quaternion hinge) : this(frame, bones, foot)
        {
            if (hinge == Quaternion.Identity)
                return;
            var body = frame.Model[frame.Rig.Body].Position;
            hip = body + Vector3.Transform(hip - body, hinge);
            original = Vector3.Transform(original, hinge);
            upper = Vector3.Transform(upper, hinge);
            lower = Vector3.Transform(lower, hinge);
            turn = Quaternion.Normalize(turn * Quaternion.Conjugate(hinge));
        }

        public float Projected(in Floor floor, float spread)
        {
            float side = spread == 0 ? 0 : spread - MathF.Abs(floor.Side(hip));
            return MathF.Abs(side) <= thigh ? Flat(thigh, side) : float.NaN;
        }

        public float HeightAt(float side) => Flat(thigh, side);

        public Vector3 AtWidth(in Floor floor, float height, float side, bool back, float stagger)
        {
            float radius = Flat(thigh, height);
            side = Math.Clamp(side, -radius, radius);
            float ahead = Flat(radius, side);
            // A thigh with room left mustn't flip as the other hip takes the lead. Only turn
            // against the sit to take up the stagger, going round the side as that need fades.
            float lead = 2 * (back ? -stagger : stagger);
            if (lead > 0 && ahead < 2 * lead)
            {
                if (ahead <= lead)
                    ahead = -ahead;
                else
                {
                    ahead = float.Lerp(-ahead, ahead, MotionMath.SmoothStep(ahead / lead - 1));
                    side = MathF.CopySign(Flat(radius, ahead), side);
                }
            }
            return floor.Left * side + floor.Forward * (back ? -ahead : ahead) - floor.Up * height;
        }

        // The shorter thigh sets the depth. The longer one bends farther out to keep both knees level.
        public Vector3 Kneeling(in Floor floor, float height, float ahead, float spread, bool right)
        {
            float radius = Flat(thigh, height);
            float side = Flat(radius, ahead);
            float own = MathF.Abs(floor.Side(hip));
            if (spread == 0)
            {
                const float most = 68 * MathF.PI / 180;
                float sit = MathF.Asin(Math.Clamp(ahead / thigh, 0, 1));
                side = MathF.Max(side, MathF.Min(radius, .5f * own * MathF.Min(1, sit / most)));
                ahead = MathF.CopySign(Flat(radius, side), ahead);
            }
            else if (spread < own)
                side = -side;
            return floor.Left * (right ? -side : side) + floor.Forward * ahead - floor.Up * height;
        }

        // Keep the hip behind the knee even when the thigh is longer than the shin.
        public float ContactHeight(in Floor floor, float share = 1) => Flat(thigh, share * Flat(shin, floor.Height(pin) - floor.Knee));

        // At touchdown the knee lies on two circles in the floor plane, one about the hip and one about the ankle.
        public float TouchDepth(in Floor floor, float height)
        {
            float fromHip = Flat(thigh, floor.Height(hip) + height - floor.Knee);
            float fromPin = Flat(shin, floor.Height(pin) - floor.Knee);
            // Come far enough forward that a foot out to the side cannot pull the knee across the body.
            return floor.Depth(Centre) + MathF.Max(0, Flat(fromPin, floor.Side(Centre)) - fromHip);
        }

        public float TouchHeight(in Floor floor, float depth)
        {
            float distance = Across(floor.Forward * depth - Centre, floor.Up).Length();
            return Flat(thigh, distance - Flat(shin, floor.Height(pin) - floor.Knee));
        }

        public bool Touch(in Floor floor, Vector3 shift, bool right, out Vector3 knee)
        {
            knee = default;
            float high = floor.Height(hip + shift) - floor.Knee;
            float sole = floor.Height(pin) - floor.Knee;
            float a = Flat(thigh, high), b = Flat(shin, sole);
            var span = Across(shift - Centre, floor.Up);
            float d = span.Length();
            if (MathF.Abs(sole) > shin || d > a + b + Roundoff || d < MathF.Abs(a - b) - Roundoff)
                return false;
            var axis = Unit(span, floor.Forward);
            float along = d < Roundoff ? b : ((b - a) * (b + a) + d * d) / (2 * d);
            var side = Vector3.Cross(floor.Up, axis);
            if (floor.Side(side) == 0 ? floor.Depth(side) < 0 : right)
                side = -side;
            knee = axis * (along - d) + side * Flat(b, along) - floor.Up * high;
            return true;
        }

        public Turns Lower(in ReachFrame frame, Vector3 shift, Vector3 squat, Quaternion start, Vector3 startPole,
            Vector3 touch, Vector3 knee, float t, bool right, bool level)
        {
            var toward = Unit(Across(knee, Unit(Centre - touch, -Vector3.UnitY)), Vector3.UnitZ);
            // Read the starting bend about the starting hip. Even a small hinge can put it on the other side.
            var leg = right ? frame.Rig.Right : frame.Rig.Left;
            var at = frame.Model[leg.Thigh].Position;
            var bent = Vector3.Transform(frame.Model[leg.Knee].Position - at, start);
            // A pin can straighten the starting leg. The squat still knows which way it bends.
            var axis = Unit(pin - at - squat, -Vector3.UnitY);
            if (swing != 0)
                startPole = Vector3.Transform(startPole, Quaternion.CreateFromAxisAngle(axis, right ? -swing : swing));
            // Levelling can bend a nearly straight leg well before touchdown. Use the squat's
            // pole then, since a millimetre of sway can reverse the bend read from the knee.
            var from = level ? startPole : Unit(Across(bent, axis), startPole);
            return Bend(frame, shift, toward, right, Vector3.Lerp(from, toward, t));
        }

        public Turns Settle(in ReachFrame frame, in Floor floor, Vector3 shift, Vector3 contact, Vector3 goal,
            float inward, float t, bool width, Vector3 around)
        {
            float high = floor.Height(hip + shift) - floor.Knee;
            var knee = goal;
            if (t < 1)
            {
                // A nearly upright thigh has little say in the direction. Keep the lengths until after the blend.
                var from = Across(contact, floor.Up);
                var to = Across(goal, floor.Up);
                var way = Vector3.Lerp(from, to, t);
                float opposed = -Vector3.Dot(from, to);
                if (opposed > 0)
                {
                    // Opposite offsets would cancel. Go round the front, or outwards for a knee
                    // headed behind its hip so a little sway can't send it round the other way.
                    var via = Vector3.Cross(from - to, floor.Up);
                    if (Vector3.Dot(via, around) < 0)
                        via = -via;
                    way += Unit(via, floor.Forward) * (2 * t * (1 - t) * MathF.Sqrt(opposed));
                }
                knee = Unit(way, Unit(from, floor.Forward)) * Flat(thigh, high) - floor.Up * high;
            }

            var foot = turn;
            float ankle = float.Lerp(floor.Height(pin), floor.Ankle, t);
            float length = toe.Length();
            if (length > Roundoff)
            {
                // Lift the ankle while the toes pass underneath it.
                float down = MathF.Min(floor.Ankle - floor.Ground, length * .03f / MathF.Sqrt(.11f * .11f + .03f * .03f));
                var end = -floor.Forward * Flat(length, down) - floor.Up * down;
                var roll = Quaternion.Slerp(Quaternion.Identity, Aim(toe, end, -floor.Up), t);
                foot = Quaternion.Normalize(roll * turn);
                ankle = MathF.Max(ankle, floor.Ground - floor.Height(Vector3.Transform(toe, roll)));
            }
            var at = hip + shift + knee;
            float rise = ankle - floor.Knee;
            float side = float.Lerp(floor.Side(pin - at), inward, t);
            float flat = Flat(shin, rise);
            // Once the sole is free a knee moving across can carry the ankle with it.
            if (width)
                side = Math.Clamp(side, -flat, flat);
            if (MathF.Abs(rise) > shin || MathF.Abs(side) > flat + Roundoff)
                return new(default, default, default, default, float.NaN);
            var toFoot = floor.Up * rise + floor.Left * side - floor.Forward * Flat(flat, side);
            var first = Aim(upper, knee, floor.Forward);
            var second = Aim(Vector3.Transform(lower, first), toFoot, -floor.Forward);
            var third = Quaternion.Normalize(foot * Quaternion.Conjugate(second * first));
            var placed = hip + shift + Vector3.Transform(upper, first);
            var wayOut = Unit(Across(knee, Unit(knee + toFoot, -floor.Up)), floor.Forward);
            return new(first, second, third, wayOut, Vector3.Distance(frame.ToWorld(placed), frame.ToWorld(at)));
        }
    }
}
