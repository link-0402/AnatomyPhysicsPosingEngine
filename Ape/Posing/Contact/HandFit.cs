using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Pad centre in model metres, direction of pressure and tangent in model axes. Weight blends from
/// the supplied pose (0) to full reach (1). Bend gives absolute link angles and Spread the swing
/// toward the index side, all in radians in the palm frame.
/// </summary>
public readonly record struct FingerGoal(HandFinger Finger, Vector3 Point, Vector3 Normal,
    Vector3 Tangent, Vector3 Bend, float Spread, float Weight)
{
    /// <summary>Fraction of the last link, 1 for the tip. Defaults to .72 for a finger and .62 for a thumb.</summary>
    public float? Pad { get; init; }

    /// <summary>Skin radius in model metres for clearance along the links.</summary>
    public float Radius { get; init; }
}

/// <summary>
/// Mean fitted pad centre and the first pad's contact frame. Miss and Depth are the largest
/// remaining distance to a goal and penetration respectively, all in model metres.
/// </summary>
public readonly record struct HandFit(bool Found, Vector3 Point, Vector3 Normal, Vector3 Along, float Miss, float Depth);

public static partial class HandShapes
{
    /// <summary>
    /// Fit a static grasp on a worker. Rest is the measured model pose. Supply at most one goal per
    /// digit and one hinge per joint, in the starting model axes. Solids and negative half-spaces
    /// are excluded. Write absolute local rotations by skeleton index for the fitted fingers only.
    /// Missing fingers are skipped. Failure leaves local untouched. No state is kept.
    /// </summary>
    public static HandFit Fit(HandRig rig, ReadOnlySpan<MotionTransform> rest, ReadOnlySpan<FingerGoal> goals,
        ReadOnlySpan<FingerConstraint> limits, ReadOnlySpan<Sweep> solids, ReadOnlySpan<Plane> planes, Span<Quaternion> local)
    {
        if (!PalmFrame.TryMake(rig, rest, out var palm)) return default;
        foreach (var solid in solids) if (!solid.IsValid) return default;
        foreach (var plane in planes)
            if (!(plane.Normal.LengthSquared() is > 1e-10f and < float.PositiveInfinity && float.IsFinite(plane.D))) return default;
        foreach (var hinge in limits)
            if (hinge.Joint < 0 || !(hinge.Axis.LengthSquared() is > 1e-10f and < float.PositiveInfinity &&
                hinge.Low <= hinge.High && float.IsFinite(hinge.Share))) return default;

        Span<Quaternion> turns = stackalloc Quaternion[15];
        Span<int> indices = stackalloc int[15];
        int count = 0, fitted = 0, seen = 0;
        Vector3 sum = default, normal = default, along = default;
        float miss = 0, depth = 0;
        foreach (var goal in goals)
        {
            int bit = 1 << (int)goal.Finger;
            if (goal.Finger > HandFinger.Little || (seen & bit) != 0) return default;
            seen |= bit;
            foreach (var chain in rig.Chains)
            {
                if (chain.Finger != goal.Finger) continue;
                bool thumb = chain.Finger == HandFinger.Thumb;
                float pad = goal.Pad ?? (thumb ? .62f : .72f);
                if (!(goal.Weight is >= 0 and <= 1 && pad is >= 0 and <= 1 && goal.Radius >= 0 &&
                    float.IsFinite(goal.Point.LengthSquared() + goal.Normal.LengthSquared() + goal.Tangent.LengthSquared() +
                        goal.Bend.LengthSquared() + MathF.Abs(goal.Spread) + goal.Radius))) return default;
                var bones = chain.Bones;
                if (bones.Length is < 2 or > 3 || chain.Frames.IsDefault || chain.Frames.Length != bones.Length ||
                    chain.Parent >= 0 && !ValidBone(rest, chain.Parent)) return default;
                foreach (int bone in bones)
                {
                    if (!ValidBone(rest, bone) || bone >= local.Length) return default;
                    indices[count++] = bone;
                }
                var finger = FingerMeasure.From(chain.Finger, palm.Point(rest[bones[0]].Position),
                    palm.Point(rest[bones[1]].Position), bones.Length == 3 ? palm.Point(rest[bones[2]].Position) : null);
                if (!(finger.Lengths.X is >= .02f and <= 2 && finger.Lengths.Y > 0 && float.IsFinite(finger.Lengths.Y))) return default;

                var space = new FitSpace(palm, chain, goal, rest, limits, solids, planes);
                var point = palm.Point(goal.Point);
                var aim = space.Blend(finger, goal.Weight == 0 ? default : thumb ? space.Thumb(finger, point, pad)
                    : new(Search(finger, point, pad, space).Bend, default, default), pad);
                var fit = space.Place(finger, aim, pad, turns.Slice(count - bones.Length, bones.Length));
                if (!float.IsFinite(fit.Miss + fit.Depth)) return default;
                sum += fit.Point;
                miss = MathF.Max(miss, fit.Miss);
                depth = MathF.Max(depth, fit.Depth);
                if (fitted++ == 0)
                {
                    normal = Unit(goal.Normal, palm.Y);
                    along = Perpendicular(normal, goal.Tangent, palm.X);
                }
                break;
            }
        }
        if (fitted == 0) return default;
        for (int i = 0; i < count; i++) if (!ReachMath.Valid(turns[i])) return default;
        for (int i = 0; i < count; i++) local[indices[i]] = turns[i];
        return new(true, sum / fitted, normal, along, miss, depth);
    }

    private static bool ValidBone(ReadOnlySpan<MotionTransform> rest, int bone) =>
        (uint)bone < rest.Length && ReachMath.Valid(rest[bone]);

    private static Vector3 Perpendicular(Vector3 axis, Vector3 want, Vector3 fallback)
    {
        var side = want - axis * Vector3.Dot(axis, want);
        if (side.LengthSquared() <= 1e-10f) side = fallback - axis * Vector3.Dot(axis, fallback);
        if (side.LengthSquared() <= 1e-10f) side = Vector3.Cross(axis, MathF.Abs(axis.X) < .9f ? Vector3.UnitX : Vector3.UnitY);
        return Vector3.Normalize(side);
    }

    // Keep the index side positive on both hands. One frame is a reflection.
    private readonly record struct PalmFrame(Vector3 Wrist, Vector3 X, Vector3 Y, Vector3 Z, float Length)
    {
        internal Vector3 Point(Vector3 point) => Direction(point - Wrist) / Length;
        internal Vector3 Direction(Vector3 v) => new(Vector3.Dot(v, X), Vector3.Dot(v, Y), Vector3.Dot(v, Z));
        internal Vector3 Model(Vector3 v) => X * v.X + Y * v.Y + Z * v.Z;

        internal static bool TryMake(HandRig rig, ReadOnlySpan<MotionTransform> rest, out PalmFrame frame)
        {
            frame = default;
            if (rig.Chains.IsDefaultOrEmpty || !ValidBone(rest, rig.Wrist)) return false;
            HandChain? first = null, last = null, middle = null;
            foreach (var chain in rig.Chains)
            {
                if (chain.Finger == HandFinger.Thumb) continue;
                if (chain.Bones.IsDefaultOrEmpty) return false;
                first ??= chain;
                last = chain;
                if (chain.Finger == HandFinger.Middle) middle = chain;
            }
            if (first == null || last == null) return false;
            int a = first.Bones[0], b = last.Bones[0], m = (middle ?? first).Bones[0];
            if (!ValidBone(rest, a) || !ValidBone(rest, b) || !ValidBone(rest, m)) return false;
            var wrist = rest[rig.Wrist].Position;
            var line = rest[m].Position - wrist;
            var across = rest[a].Position - rest[b].Position;
            float length = line.Length();
            if (!(length >= 1e-4f)) return false;
            var x = line / length;
            var y = Vector3.Cross(across, x);
            if (!(y.LengthSquared() >= 1e-12f)) return false;
            y = Vector3.Normalize(y);
            if (Vector3.Dot(y, Vector3.Transform(first.SpreadAxis, rest[a].Rotation)) < 0) y = -y;
            var z = Unit(across - x * Vector3.Dot(across, x) - y * Vector3.Dot(across, y), Vector3.Cross(x, y));
            frame = new(wrist, x, y, z, length);
            return true;
        }
    }

    private readonly record struct Links(Vector3 First, Vector3 Second, Vector3 Last, Vector3 Across, Vector3 NextAcross)
    {
        internal Links(ThumbReach thumb) : this(thumb.First, thumb.Second, thumb.Second, thumb.Across, thumb.SecondAcross) { }
    }

    // The whole reach of a finger as its bend, or of a thumb as the ways of its two links, all in palm axes.
    private readonly record struct Reached(FingerBend Bend, Vector3 First, Vector3 Second);

    private readonly ref struct FitSpace
    {
        internal readonly PalmFrame Palm;
        private readonly HandChain chain;
        private readonly FingerGoal goal;
        private readonly ReadOnlySpan<MotionTransform> rest;
        private readonly ReadOnlySpan<FingerConstraint> limits;
        private readonly ReadOnlySpan<Sweep> solids;
        private readonly ReadOnlySpan<Plane> planes;

        internal FitSpace(PalmFrame palm, HandChain chain, FingerGoal goal, ReadOnlySpan<MotionTransform> rest,
            ReadOnlySpan<FingerConstraint> limits, ReadOnlySpan<Sweep> solids, ReadOnlySpan<Plane> planes)
        {
            Palm = palm;
            this.chain = chain;
            this.goal = goal;
            this.rest = rest;
            this.limits = limits;
            this.solids = solids;
            this.planes = planes;
        }

        internal bool Constrained => !limits.IsEmpty || !solids.IsEmpty || !planes.IsEmpty;

        /// <summary>The goal's share of the way from the supplied pose to the reach. Both can be clear with something between them:
        /// then the nearest share that is clear, or the one least deep.</summary>
        internal Links Blend(FingerMeasure finger, in Reached reach, float pad)
        {
            var best = At(finger, reach, goal.Weight);
            if (!Constrained || goal.Weight is 0 or 1) return best;
            float depth = Place(finger, best, pad, default).Depth;
            const float step = .05f;
            for (float by = step; depth > 0 && by < 1; by += step)
                for (int way = 1; way >= -1 && depth > 0; way -= 2)
                {
                    float share = goal.Weight + way * by;
                    if (share <= -step || share >= 1 + step) continue;
                    share = Math.Clamp(share, 0, 1);
                    var trial = At(finger, reach, share);
                    float into = Place(finger, trial, pad, default).Depth;
                    if (into >= depth) continue;
                    (best, depth) = (trial, into);
                    if (into > 0) continue;
                    // Back toward the share asked for, as far as it stays clear.
                    float near = goal.Weight + way * (by - step);
                    for (int i = 0; i < 6; i++)
                    {
                        float middle = (near + share) / 2;
                        trial = At(finger, reach, middle);
                        if (Place(finger, trial, pad, default).Depth > 0) near = middle;
                        else (share, best) = (middle, trial);
                    }
                }
            return best;
        }

        private Links At(FingerMeasure finger, in Reached reach, float weight) => chain.Finger == HandFinger.Thumb
            ? ThumbLinks(finger, reach.First, reach.Second, Palm.Direction(Unit(goal.Normal, Palm.Y)), weight) : Aim(finger, reach.Bend, weight);

        internal Links Aim(FingerMeasure finger, FingerBend reach, float weight)
        {
            var bend = finger.Fold(new(Vector3.Lerp(goal.Bend * (180 / MathF.PI), reach.Degrees, weight),
                float.Lerp(goal.Spread * (180 / MathF.PI), reach.SpreadDegrees, weight)));
            return new(FingerBend.Way(bend.Degrees.X, bend.SpreadDegrees), FingerBend.Way(bend.Degrees.Y, bend.SpreadDegrees),
                FingerBend.Way(bend.Degrees.Z, bend.SpreadDegrees), bend.Across, bend.Across);
        }

        internal Reached Thumb(FingerMeasure finger, Vector3 point, float pad)
        {
            var press = Palm.Direction(Unit(goal.Normal, Palm.Y));
            var reach = ThumbTo(finger, point, press, pad);
            var best = new Reached(default, reach.First, reach.Second);
            if (!Constrained) return best;
            var fit = Place(finger, new(reach), pad, default);
            if (fit.Depth == 0) return best;
            // Swing the knuckle about the same reach before giving up contact.
            var axis = Unit(point - finger.Root, finger.Rest);
            for (int i = 1; i < 16; i++)
            {
                var by = Quaternion.CreateFromAxisAngle(axis, i * MathF.Tau / 16);
                var trial = new Reached(default, Vector3.Transform(reach.First, by), Vector3.Transform(reach.Second, by));
                var next = Place(finger, ThumbLinks(finger, trial.First, trial.Second, press, 1), pad, default);
                if (next.Depth < fit.Depth || next.Depth == fit.Depth && next.Miss < fit.Miss) (best, fit) = (trial, next);
            }
            return best;
        }

        private Links ThumbLinks(FingerMeasure finger, Vector3 first, Vector3 second, Vector3 press, float weight)
        {
            if (weight < 1)
            {
                var d = goal.Bend * (180 / MathF.PI);
                float spread = goal.Spread * (180 / MathF.PI);
                first = Vector3.Lerp(FingerBend.Way(d.X, spread), first, weight);
                second = Vector3.Lerp(FingerBend.Way(d.Y, spread), second, weight);
            }
            return new(Roll(finger.Rest, first, second, press));
        }

        internal (Vector3 Point, float Miss, float Depth) Place(FingerMeasure finger, Links aim, float pad, scoped Span<Quaternion> local)
        {
            var parent = chain.Parent < 0 ? Quaternion.Identity : Quaternion.Normalize(rest[chain.Parent].Rotation);
            var at = rest[chain.Bones[0]].Position;
            var direction = Vector3.Zero;
            float depth = 0;
            int links = chain.Finger == HandFinger.Thumb ? 2 : 3;
            var point = at;
            for (int i = 0; i < Math.Max(links, chain.Bones.Length); i++)
            {
                if (i < chain.Bones.Length)
                {
                    int bone = chain.Bones[i];
                    var frame = chain.Frames[i];
                    // A change of proportions can move a child off the original axis.
                    if (i + 1 < chain.Bones.Length)
                    {
                        var line = rest[chain.Bones[i + 1]].Position - rest[bone].Position;
                        frame.Along = Vector3.Normalize(Vector3.Transform(line, Quaternion.Inverse(Quaternion.Normalize(rest[bone].Rotation))));
                    }
                    var want = Palm.Model(i == 0 ? aim.First : i == 1 ? aim.Second : aim.Last);
                    var side = Palm.Model(i == 0 ? aim.Across : aim.NextAcross);
                    var model = Basis(side, want) * Quaternion.Inverse(Basis(frame.Across, frame.Along));
                    var turn = Quaternion.Normalize(Quaternion.Inverse(parent) * model);
                    foreach (var limit in limits)
                    {
                        if (limit.Joint != bone) continue;
                        int above = i == 0 ? chain.Parent : chain.Bones[i - 1];
                        var back = above < 0 ? Quaternion.Identity : Quaternion.Inverse(Quaternion.Normalize(rest[above].Rotation));
                        var start = back * Quaternion.Normalize(rest[bone].Rotation);
                        var axis = Vector3.Normalize(Vector3.Transform(limit.Axis, back));
                        float angle = Twist(turn * Quaternion.Inverse(start), axis) * MathF.PI / 180;
                        turn = Quaternion.CreateFromAxisAngle(axis, Math.Clamp(angle, limit.Low, limit.High)) * start;
                        break;
                    }
                    if (!local.IsEmpty) local[i] = turn;
                    parent = Quaternion.Normalize(parent * turn);
                    direction = Vector3.Transform(frame.Along, parent);
                }
                if (i >= links) break;
                var end = at + direction * (finger.Lengths[i] * Palm.Length);
                var link = new Sweep(at, end, goal.Radius, goal.Radius);
                foreach (var solid in solids) depth = MathF.Max(depth, -GraspTube.Gap(link, solid));
                foreach (var plane in planes)
                {
                    float gap = MathF.Min(Plane.DotCoordinate(plane, at), Plane.DotCoordinate(plane, end)) / plane.Normal.Length();
                    depth = MathF.Max(depth, goal.Radius - gap);
                }
                if (i == links - 1) point = Vector3.Lerp(at, end, pad);
                at = end;
            }
            return (point, Vector3.Distance(point, goal.Point), depth);

            static Quaternion Basis(Vector3 side, Vector3 along)
            {
                var way = Vector3.Normalize(along);
                return ArmRig.Basis(Perpendicular(way, side, Vector3.UnitX), way);
            }
        }
    }
}
