using LinkIk.Posing;
using System.Numerics;

// What a swing out of a body has to be worth (LimbClear): a knee isn't taken far round for a few millimetres while the drag is watched, and the pose
// the drag leaves behind comes out whenever a swing brings it out. On a body whose depth is told by how far the knee has swung.
static class SteadyTests
{
    static Action<string, bool, string> report = null!;

    static void Check(string name, bool ok, string detail = "") => report("steady: " + name, ok, detail);

    public static void Run(Action<string, bool, string> check)
    {
        report = check;
        FarForLittleIsNotTaken();
        WorthItIsTaken();
        TheClearlyBetterSwingIsTaken();
        LeftBehindClear();
        LeftBehindAsDragged();
        AGrazeInSmallSteps();
    }

    /// <summary>A body the knee alone sinks into, as deep (metres) as told for the degrees it has swung from where the solve had it.</summary>
    sealed class Told(PinChain limb) : IArmObstacle
    {
        public MotionTransform[]? Plain;
        public Func<float, float> Depth = _ => 0;

        public int Parts => 1;

        float IArmObstacle.Depth(int part, Vector3 point, float radius, ReadOnlySpan<MotionTransform> model) =>
            Plain != null && Vector3.Distance(point, model[limb.Mid].Position) < 1e-4f ? Depth(Turned(Plain, model)) : 0;

        /// <summary>The degrees the knee lies further round the leg's line than in the solve.</summary>
        public float Turned(MotionTransform[] plain, ReadOnlySpan<MotionTransform> model)
        {
            var line = Vector3.Normalize(plain[limb.End].Position - plain[limb.Root].Position);
            Vector3 Off(Vector3 knee) => knee - plain[limb.Root].Position is var way ? way - Vector3.Dot(way, line) * line : default;
            var (was, now) = (Off(plain[limb.Mid].Position), Off(model[limb.Mid].Position));
            return MathF.Atan2(Vector3.Dot(Vector3.Cross(was, now), line), Vector3.Dot(was, now)) * 180 / MathF.PI;
        }
    }

    /// <summary>A foot dragged up and forward, its knee well bent, and what keeps the leg out of the body.</summary>
    sealed class Leg
    {
        readonly MotionTransform[] solved;
        readonly PinChain chain;
        readonly Told body;
        public readonly LimbClear Clear;

        public Leg()
        {
            var figure = PosingTests.Hanging.Value;
            chain = PinSolver.Limb(figure.Rig, "j_asi_d_l").Chain;
            solved = figure.Drag("j_asi_d_l", figure.Place("j_asi_d_l") + new Vector3(0, .35f, .15f)).Pose;
            body = new(chain);
            Clear = LimbClear.For(figure.Rig, "j_asi_d_l", figure.Pose, body)!;
        }

        /// <summary>How far off the leg's line the knee lies: the millimetres it goes for a radian.</summary>
        public float Off => Vector3.Cross(solved[chain.Mid].Position - solved[chain.Root].Position, Vector3.Normalize(solved[chain.End].Position - solved[chain.Root].Position)).Length() * 1000;

        /// <summary>The solve again, in a body this deep (mm) by the degrees swung. The degrees it was swung, and the way of the knee since the last one.</summary>
        public (float Angle, float Step) Drag(Func<float, float> depth, bool left = false)
        {
            (body.Plain, body.Depth) = (solved, degrees => depth(degrees) / 1000);
            var pose = Clear.Apply(solved, left);
            float step = last == null ? 0 : Vector3.Distance(last[chain.Mid].Position, pose[chain.Mid].Position) * 1000;
            last = pose;
            return (body.Turned(solved, pose), step);
        }

        MotionTransform[]? last;
    }

    static void FarForLittleIsNotTaken()
    {
        // As measured in game: a knee 28 mm deep that some 18 cm round is 24 mm deep.
        var leg = new Leg();
        float far = 180 / leg.Off * 180 / MathF.PI;
        float angle = leg.Drag(a => 28 - 4 * MathF.Min(MathF.Abs(a) / far, 1)).Angle;
        Check("a knee stays rather than going 18 cm for 4 mm", leg.Off > 100 && MathF.Abs(angle) < 1, $"{angle:F1} of {far:F0} degrees, the knee {leg.Off:F0} mm off the leg's line");
    }

    static void WorthItIsTaken()
    {
        foreach (int side in new[] { 1, -1 })
        {
            var leg = new Leg();
            float angle = leg.Drag(a => 28 * (1 - Math.Clamp(a * side / 30, 0, 1))).Angle;
            Check($"30 degrees that bring it out are taken, side {side}", MathF.Abs(angle * side - 30) < 2 && leg.Clear.Last.After < .0013f, $"{angle:F1} degrees, left {leg.Clear.Last.After * 1000:F2} mm");
        }
    }

    static void TheClearlyBetterSwingIsTaken()
    {
        // Two hollows on one side, the knee kept in the first; the other as deep, then half as deep.
        var leg = new Leg();
        Func<float, float> Hollows(float first, float second) => a => MathF.Min(first + MathF.Abs(a - 10), second + MathF.Abs(a - 30));
        float begun = leg.Drag(Hollows(10, 30)).Angle, same = leg.Drag(Hollows(10, 9)).Angle, better = leg.Drag(Hollows(20, 5)).Angle;
        Check("a swing kept is left only for one clearly better", MathF.Abs(begun - 10) < 1 && MathF.Abs(same - 10) < 1 && MathF.Abs(better - 30) < 1, $"{begun:F1}, {same:F1}, {better:F1}");
    }

    static void LeftBehindClear()
    {
        // 3 mm that take the knee more than 10 cm: not while it is watched, but the pose left behind comes out.
        var leg = new Leg();
        Func<float, float> graze = a => 4 * (1 - Math.Clamp(a / 50, 0, 1));
        var (dragged, watched) = (leg.Drag(graze).Angle, leg.Clear.Last.After);
        var (left, after) = (leg.Drag(graze, left: true).Angle, leg.Clear.Last.After);
        Check("a graze far round is left while the drag is watched", MathF.Abs(dragged) < 1 && watched > .003f, $"{dragged:F1} degrees, {watched * 1000:F1} mm deep");
        Check("the pose left behind comes out", left > 30 && after < .0013f, $"{left:F1} degrees, {after * 1000:F2} mm deep");
        // Kept to one side by the drag, with the way out on the other.
        leg = new Leg();
        leg.Drag(a => 20 * (1 - Math.Clamp(a / 20, 0, 1)));
        Func<float, float> other = a => a > 0 ? 20 - MathF.Min(a, 5) : 20 * (1 - Math.Clamp(-a / 20, 0, 1));
        float kept = leg.Drag(other).Angle, out_ = leg.Drag(other, left: true).Angle;
        Check("on the other side too", kept > -1 && MathF.Abs(out_ + 20) < 2, $"{kept:F1}, then {out_:F1}");
    }

    static void LeftBehindAsDragged()
    {
        // Nothing brings it out: the knee stays where the drag had it, though a move made in one step would go to the other side.
        var leg = new Leg();
        leg.Drag(a => 20 * (1 - Math.Clamp(a / 20, 0, 1)));
        Func<float, float> deep = a => a > 0 ? 10 + MathF.Abs(a - 20) : 8 + MathF.Abs(a + 20);
        var (dragged, last) = (leg.Drag(deep), leg.Clear.Last);
        var left = leg.Drag(deep, left: true);
        Check("a pose no swing brings out is left as it was dragged", MathF.Abs(dragged.Angle - 20) < 2 && left.Step < .5f && leg.Clear.Last.Angle * dragged.Angle > 0,
            $"{dragged.Angle:F1}, then {left.Angle:F1}, {left.Step:F2} mm on, {last}");
    }

    static void AGrazeInSmallSteps()
    {
        // The body a little deeper each step up to 12 mm and back, with a hollow 40 degrees round that is always 3 mm less deep.
        var leg = new Leg();
        float most = 0;
        for (int i = 0; i <= 400; i++)
        {
            float deep = 12 * (1 - MathF.Abs(i - 200) / 200f);
            most = MathF.Max(most, leg.Drag(a => MathF.Max(0, deep - 3 * MathF.Max(0, 1 - MathF.Abs(MathF.Abs(a) - 40) / 10))).Step);
        }
        Check("a knee grazing a body in 400 steps never jumps", most < 5, $"{most:F1} mm at most");
    }
}
