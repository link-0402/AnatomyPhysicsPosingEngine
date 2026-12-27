using System.Numerics;

namespace Ape.Posing;

/// <summary>Rest points and lengths in reference metres, X out, Y up, Z forward. The grip is off the wrist along the fingers and palm normal.</summary>
public readonly record struct ArmReference(Vector3 Waist, Vector3 Collar, Vector3 Shoulder, float Upper, float Fore, Vector2 GripOffset)
{
    /// <summary>Elbow, wrist and hand radii, hand length and clearance ball at the grip, in metres.</summary>
    public Vector3 Radii { get; init; } = new(.036f, .026f, .040f);
    public float HandLength { get; init; } = .10f;
    public float GripRadius { get; init; } = .03f;
    public float Nearest { get; init; } = .075f;
}

/// <summary>Reference positions in metres and the unit axes of the hand.</summary>
public readonly record struct ArmGuidePose(Vector3 Shoulder, Vector3 Elbow, Vector3 Wrist, Vector3 Fingers, Vector3 Palm, Vector3 Grip);

/// <summary>Grip in reference metres, unit finger direction and palm normal.</summary>
public readonly record struct ArmGuideGoal(Vector3 Grip, Vector3 Fingers, Vector3 Palm)
{
    internal bool Valid => float.IsFinite(Grip.LengthSquared() + Fingers.LengthSquared() + Palm.LengthSquared()) &&
        Vector3.Cross(Fingers, Palm).LengthSquared() > 1e-12f;
}

/// <summary>Depth in the body and grip miss in metres. TurnDegrees adds the two hand axis errors. PastDegrees is the worst excess at a joint.</summary>
public readonly record struct ArmGuideFit(bool Found, float Cost, float Depth, float PastDegrees, float Miss, float TurnDegrees);

/// <summary>
/// A reference arm fitted from examples. Prepare once and share read-only. Joints are twelve radians in the order below.
/// The first three turn the trunk. SwingX and SwingZ are components of one rotation vector.
/// </summary>
public sealed partial class ArmGuide
{
    public const int Twist = 0, Lean = 1, Side = 2, Lift = 3, Forward = 4, SwingX = 5, SwingZ = 6, Turn = 7,
        Elbow = 8, Pronate = 9, Bend = 10, Sideways = 11, Joints = 12, Columns = 14;
    private const float D = ArmRig.Degree;

    private readonly ArmReference rig;
    private readonly Vector3 first, cell;
    private readonly int nx, ny, nz, count, sheets;
    private readonly float[] samples, routes;
    private readonly byte[] valid, moving;
    private readonly Sweep[] obstacles;
    private readonly Vector3[] limits;

    /// <summary>
    /// Copies whole sheets in X,Y,Z order (Z fastest), starting at first relative to the shoulder, cell spacing in metres.
    /// Each row has five joint angles then three vectors (pole, fingers, palm). One validity byte per cell.
    /// Via contains complete twelve-angle midpoints. Each obstacle has one byte, nonzero to turn with the trunk.
    /// Elevation rows are increasing plane, maximum and easy elevation in degrees.
    /// </summary>
    public ArmGuide(ArmReference reference, Vector3 first, Vector3 cell, int nx, int ny, int nz, ReadOnlySpan<float> samples,
        ReadOnlySpan<byte> valid, ReadOnlySpan<float> via, ReadOnlySpan<Sweep> obstacles, ReadOnlySpan<byte> moving,
        ReadOnlySpan<Vector3> elevationLimits)
    {
        if (!(reference.Upper > 0 && reference.Fore > 0 && reference.Nearest >= 0 && reference.HandLength >= 0 &&
            reference.GripRadius >= 0 && Vector3.Min(reference.Radii, Vector3.Zero) == Vector3.Zero &&
            cell.X > 0 && cell.Y > 0 && cell.Z > 0) || !float.IsFinite(reference.Upper + reference.Fore + reference.Nearest +
            reference.HandLength + reference.GripRadius + reference.Radii.LengthSquared() + reference.GripOffset.LengthSquared() +
            reference.Waist.LengthSquared() + reference.Collar.LengthSquared() + reference.Shoulder.LengthSquared() +
            first.LengthSquared() + cell.LengthSquared()))
            throw new ArgumentException("Invalid reference arm or cell spacing.");
        count = checked(nx * ny * nz);
        if (nx < 2 || ny < 2 || nz < 2 || valid.IsEmpty || valid.Length % count != 0 ||
            samples.Length != (long)valid.Length * Columns || via.Length % Joints != 0)
            throw new ArgumentException("Expected full sheets of examples and complete route poses.");
        if (moving.Length != obstacles.Length || obstacles.Length > 256 || elevationLimits.IsEmpty)
            throw new ArgumentException("Supply an attachment per obstacle (up to 256) and an elevation curve.");
        foreach (var obstacle in obstacles)
            if (!obstacle.IsValid) throw new ArgumentException("Invalid obstacle.");
        var plane = float.NegativeInfinity;
        foreach (var row in elevationLimits)
        {
            if (!(row.X > plane && row.Y > row.Z) || !float.IsFinite(row.LengthSquared()))
                throw new ArgumentException("Invalid elevation curve.");
            plane = row.X;
        }
        if (!Finite(samples) || !Finite(via)) throw new ArgumentException("Invalid example or route.");
        (rig, this.first, this.cell, this.nx, this.ny, this.nz) = (reference, first, cell, nx, ny, nz);
        sheets = valid.Length / count;
        this.samples = samples.ToArray();
        this.valid = valid.ToArray();
        routes = via.ToArray();
        this.obstacles = obstacles.ToArray();
        this.moving = moving.ToArray();
        limits = elevationLimits.ToArray();
    }

    private static bool Finite(ReadOnlySpan<float> values)
    {
        foreach (var value in values)
            if (!float.IsFinite(value)) return false;
        return true;
    }

    internal static bool Valid(ReadOnlySpan<float> q) => q.Length >= Joints && Finite(q[..Joints]);

    // Keep the order and axes in which the examples were fitted.
    private readonly struct Rot(Vector3 x, Vector3 y, Vector3 z)
    {
        private readonly Vector3 X = x, Y = y, Z = z;          // (its columns)
        public Vector3 On(Vector3 v) => X * v.X + Y * v.Y + Z * v.Z;
        public Vector3 Back(Vector3 v) => new(Vector3.Dot(X, v), Vector3.Dot(Y, v), Vector3.Dot(Z, v));
        public static Rot operator *(in Rot a, in Rot b) => new(a.On(b.X), a.On(b.Y), a.On(b.Z));
        public static Rot AboutX(float t) { var (s, c) = MathF.SinCos(t); return new(Vector3.UnitX, new(0, c, s), new(0, -s, c)); }
        public static Rot AboutY(float t) { var (s, c) = MathF.SinCos(t); return new(new(c, 0, -s), Vector3.UnitY, new(s, 0, c)); }
        public static Rot AboutZ(float t) { var (s, c) = MathF.SinCos(t); return new(new(c, s, 0), new(-s, c, 0), Vector3.UnitZ); }
        public static Rot About(Vector3 a, float t)
        {
            var l = a.Length();
            if (l < 1e-9f) return new(Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ);
            a /= l;
            var (s, c) = MathF.SinCos(t);
            var k = 1 - c;
            return new(new(c + a.X * a.X * k, a.Y * a.X * k + a.Z * s, a.Z * a.X * k - a.Y * s), new(a.X * a.Y * k - a.Z * s, c + a.Y * a.Y * k, a.Z * a.Y * k + a.X * s),
                new(a.X * a.Z * k + a.Y * s, a.Y * a.Z * k - a.X * s, c + a.Z * a.Z * k));
        }
    }

    private struct Posed
    {
        public Vector3 Shoulder, Elbow, Wrist, Grip, Fingers, Palm;
        public float Raise, Plane;                             // (the upper arm: how far it's raised, which way)
    }

    private static Vector3 Unit(Vector3 v) { var l = v.Length(); return l < 1e-9f ? -Vector3.UnitY : v / l; }
    private static float Angle(float cos) => MathF.Acos(Math.Clamp(cos, -1f, 1f));

    private static Rot Torso(ReadOnlySpan<float> q) => Rot.AboutY(-q[Twist]) * (Rot.AboutX(q[Lean]) * Rot.AboutZ(-q[Side]));

    private Vector3 ShoulderOf(ReadOnlySpan<float> q, in Rot torso)
    {
        var collar = Rot.AboutY(-q[Forward]) * Rot.AboutZ(q[Lift]);
        return rig.Waist + torso.On(rig.Collar - rig.Waist) + torso.On(collar.On(rig.Shoulder - rig.Collar));
    }

    /// <summary>Forward kinematics, in the reference frame. A missing or nonfinite vector gives the default pose.</summary>
    public ArmGuidePose Pose(ReadOnlySpan<float> joints)
    {
        if (!Valid(joints)) return default;
        var torso = Torso(joints);
        var p = Pose(joints, torso, ShoulderOf(joints, torso));
        return new(p.Shoulder, p.Elbow, p.Wrist, p.Fingers, p.Palm, p.Grip);
    }

    private Posed Pose(ReadOnlySpan<float> q, in Rot torso, Vector3 shoulder)
    {
        var p = new Posed { Shoulder = shoulder };
        var axis = new Vector3(q[SwingX], 0, q[SwingZ]);
        p.Raise = axis.Length();
        var swing = Rot.About(axis, p.Raise);
        var down = swing.On(-Vector3.UnitY);
        p.Plane = MathF.Atan2(down.Z, down.X);
        p.Elbow = shoulder + torso.On(down) * rig.Upper;
        var fore = torso * (swing * (Rot.AboutY(-q[Turn]) * Rot.AboutX(-q[Elbow])));
        p.Wrist = p.Elbow + fore.On(-Vector3.UnitY) * rig.Fore;
        var hand = fore * (Rot.AboutY(-q[Pronate]) * (Rot.AboutZ(-q[Bend]) * Rot.AboutX(-q[Sideways])));
        p.Fingers = hand.On(-Vector3.UnitY);
        p.Palm = hand.On(-Vector3.UnitX);
        p.Grip = p.Wrist + p.Fingers * rig.GripOffset.X + p.Palm * rig.GripOffset.Y;
        return p;
    }

    private static float Smooth(float x, float a, float b) => MotionMath.SmoothStep(Math.Clamp((x - a) / (b - a), 0, 1));

    private (float Most, float Easy) RaiseLimits(float plane)
    {
        if (plane <= -180) plane += 360;
        for (int i = 1; i < limits.Length; i++)
        {
            var a = limits[i - 1];
            var b = limits[i];
            if (plane > b.X) continue;
            var t = Smooth(plane, a.X, b.X);
            return (a.Y + (b.Y - a.Y) * t, a.Z + (b.Z - a.Z) * t);
        }
        return (limits[^1].Y, limits[^1].Z);
    }

    // (the collarbone goes with the arm: up as it's raised, forward as it reaches ahead or across, back as it goes back)
    private static (float Lift, float Forward) Rhythm(float raise, float plane)
    {
        var e = raise / D;
        var s = MathF.Sin(MathF.Min(raise, MathF.PI / 2));
        var ahead = MathF.Sin(plane);
        var across = -MathF.Cos(plane);
        return (26 * Smooth(e, 25, 160) * D,
            ((ahead > 0 ? 11 * ahead : 14 * ahead) + (ahead > 0 && across > 0 ? 8 * across : 0)) * s * (1 - .6f * Smooth(e, 95, 160)) * D);
    }

    private void Turned(in Rot torso, Span<Sweep> ends)
    {
        for (int i = 0; i < obstacles.Length; i++)
        {
            var b = obstacles[i];
            ends[i] = moving[i] == 0 ? b : b with
            {
                A = rig.Waist + torso.On(b.A - rig.Waist),
                B = rig.Waist + torso.On(b.B - rig.Waist)
            };
        }
    }

    // (0 in the easy range, 1 at the end of it, then a lot more for every degree past)
    private static float Strain(float x, float lo, float hi, float easyLo, float easyHi)
    {
        var o = x > easyHi ? (x - easyHi) / (hi - easyHi) : x < easyLo ? (easyLo - x) / (easyLo - lo) : 0;
        var past = x > hi ? x - hi : x < lo ? lo - x : 0;
        o += past / D * .8f;
        return o * o;
    }

    private static float Sq(float x) => x * x;

    // Once the joints alone lose, the body can only add to their cost.
    private (float Cost, float Deep) Uneasy(ReadOnlySpan<float> q, in Posed p, ReadOnlySpan<Sweep> ends, float atMost = float.MaxValue)
    {
        var c = Sq(q[Twist] / D * .045f) + Sq(q[Lean] / D * .075f) + Sq(q[Side] / D * .085f)
            + Strain(q[Twist], -45 * D, 45 * D, -25 * D, 25 * D) + Strain(q[Lean], -12 * D, 40 * D, -4 * D, 15 * D) + Strain(q[Side], -20 * D, 20 * D, -8 * D, 8 * D);
        var (lift, forward) = Rhythm(p.Raise, p.Plane);
        c += Sq((q[Lift] - lift) / D * .13f) + Sq((q[Forward] - forward) / D * .13f) + Strain(q[Lift], -8 * D, 40 * D, -4 * D, 30 * D) + Strain(q[Forward], -22 * D, 30 * D, -15 * D, 20 * D);
        var up = p.Raise / D;
        var (most, easy) = RaiseLimits(p.Plane / D);
        if (up > easy) c += Sq((up - easy) / (most - easy) * 1.1f);
        if (up > most) c += Sq((up - most) * .8f);
        c += Sq((1 - MathF.Cos(p.Raise)) * 1.15f);             // (the arm's own weight: the elbow hangs)
        // (the turn of the upper arm about itself: how much there is depends how high it's raised)
        float hi = (75 - 15 * Smooth(up, 60, 150)) * D, lo = -(70 - 25 * Smooth(up, 100, 170)) * D;
        c += Sq((q[Turn] - 15 * D) / D * .012f) + Strain(q[Turn], lo, hi, -25 * D, 50 * D) + Strain(q[Elbow], 2 * D, 148 * D, 12 * D, 115 * D) + Sq((q[Elbow] - 70 * D) / D * .003f)
            + Sq((q[Pronate] - 10 * D) / D * .012f) + Strain(q[Pronate], -85 * D, 80 * D, -45 * D, 50 * D) + Sq(q[Bend] / D * .022f) + Strain(q[Bend], -65 * D, 68 * D, -32 * D, 35 * D)
            + Sq(q[Sideways] / D * .035f) + Strain(q[Sideways], -33 * D, 20 * D, -15 * D, 9 * D);
        if (c > atMost) return (c, 0);
        var middle = p.Shoulder + (p.Elbow - p.Shoulder) * .5f;
        var radii = rig.Radii;
        var upper = new Sweep(middle, p.Elbow, radii.X, radii.X);
        var fore = new Sweep(p.Elbow, p.Wrist, radii.X, radii.Y);
        var hand = new Sweep(p.Wrist, p.Wrist + p.Fingers * rig.HandLength, radii.Y, radii.Z);
        var grip = Sweep.Ball(p.Grip, rig.GripRadius);
        var least = 0f;
        foreach (ref readonly var body in ends)
        {
            var a = GraspTube.Gap(upper, body);
            var b = GraspTube.Gap(fore, body);
            var h = GraspTube.Gap(hand, body);
            var o = GraspTube.Gap(grip, body);
            if (a < 0) c += Sq(a * 350);
            if (b < .004f) c += Sq((b - .004f) * 350);
            if (h < .004f) c += Sq((h - .004f) * 350);
            if (o < 0) c += Sq(o * 350);
            least = MathF.Min(least, MathF.Min(a, MathF.Min(b, h)));
        }
        return (c, -least);
    }

    private (float Cost, float Deep) Uneasy(ReadOnlySpan<float> q)
    {
        var torso = Torso(q);
        Span<Sweep> ends = stackalloc Sweep[obstacles.Length];
        Turned(torso, ends);
        return Uneasy(q, Pose(q, torso, ShoulderOf(q, torso)), ends);
    }

    /// <summary>How many degrees its worst joint is past what it does (0: none).</summary>
    private float Past(ReadOnlySpan<float> q)
    {
        var axis = new Vector3(q[SwingX], 0, q[SwingZ]);
        var up = axis.Length();
        var down = Rot.About(axis, up).On(-Vector3.UnitY);
        up /= D;
        var o = MathF.Max(0, up - RaiseLimits(MathF.Atan2(down.Z, down.X) / D).Most);
        void Over(float x, float lo, float hi) => o = MathF.Max(o, MathF.Max(x / D - hi, lo - x / D));
        Over(q[Turn], -(70 - 25 * Smooth(up, 100, 170)), 75 - 15 * Smooth(up, 60, 150));
        Over(q[Elbow], 0, 148);
        Over(q[Pronate], -85, 80);
        Over(q[Bend], -65, 68);
        Over(q[Sideways], -33, 20);
        Over(q[Lift], -8, 40);
        Over(q[Forward], -22, 30);
        return o;
    }

    /// <summary>Score the reference posture with the missed distance and hand turn. The axes should be unit vectors.</summary>
    public ArmGuideFit Score(ReadOnlySpan<float> joints, in ArmGuideGoal goal)
    {
        if (!Valid(joints) || !goal.Valid) return default;
        var torso = Torso(joints);
        var p = Pose(joints, torso, ShoulderOf(joints, torso));
        Span<Sweep> ends = stackalloc Sweep[obstacles.Length];
        Turned(torso, ends);
        var (cost, depth) = Uneasy(joints, p, ends);
        var off = Angle(Vector3.Dot(goal.Fingers, p.Fingers)) + Angle(Vector3.Dot(goal.Palm, p.Palm));
        var miss = Vector3.Distance(p.Grip, goal.Grip);
        cost += 3000 * MathF.Max(0, depth - .004f);
        cost += .25f * off / D;
        cost += 400 * MathF.Max(0, miss - .001f);
        return new(float.IsFinite(cost), cost, depth, Past(joints), miss, off / D);
    }

    /// <summary>Angular distance in degrees without the trunk. Roll and wrist changes count twice.</summary>
    public float Apart(ReadOnlySpan<float> a, ReadOnlySpan<float> b)
    {
        float sum = 0;
        for (int i = Lift; i < Joints; i++) sum += MathF.Abs(a[i] - b[i]) * (i >= Pronate ? 2 : 1);
        return sum / D;
    }

    /// <summary>Penalty for the actual wrist bend when the requested wrist and fingers must be restored after fitting.</summary>
    public float FoldCost(ReadOnlySpan<float> joints, Vector3 wrist, Vector3 fingers)
    {
        var bent = Angle(Vector3.Dot(Unit(wrist - Pose(joints).Elbow), fingers)) / D;
        return 1.6f * MathF.Max(0, bent - 45) + 2.4f * MathF.Max(0, bent - 65);
    }

    /// <summary>The wrist a goal asks for, in reference metres.</summary>
    public Vector3 WristOf(in ArmGuideGoal goal) => goal.Grip - goal.Fingers * rig.GripOffset.X - goal.Palm * rig.GripOffset.Y;

    /// <summary>How far the hand is bent off this forearm once the requested wrist and fingers are restored, in degrees.</summary>
    public float Folded(ReadOnlySpan<float> joints, in ArmGuideGoal goal) =>
        Angle(Vector3.Dot(Unit(WristOf(goal) - Pose(joints).Elbow), goal.Fingers)) / D;

    /// <summary>The collar's turn on a chest with X left, Y up and Z forward.</summary>
    public static Quaternion Collar(ReadOnlySpan<float> joints, MotionSide side)
    {
        var outward = side == MotionSide.Left ? 1 : -1;
        return Quaternion.CreateFromAxisAngle(Vector3.UnitY, -outward * joints[Forward]) *
            Quaternion.CreateFromAxisAngle(Vector3.UnitZ, outward * joints[Lift]);
    }
}
