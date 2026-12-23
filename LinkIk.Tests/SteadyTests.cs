using LinkIk.Posing;
using System.Numerics;

// What a swing out of a body has to be worth (LimbClear): the way it takes the knee aside and the way there from the swing kept, at one price. A move made
// in one step comes out however far that is. On a body whose depth is told by how far the knee has swung.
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
        OutOnTheOtherSide();
        BackAsTheNeedFades();
        ASideIsKeptWhileItIsClear();
        InOneStep();
        AgainIsTheSame();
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
        public (float Angle, float Step) Drag(Func<float, float> depth, bool once = false)
        {
            (body.Plain, body.Depth) = (solved, degrees => depth(degrees) / 1000);
            var pose = Clear.Apply(solved, once);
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

    static void OutOnTheOtherSide()
    {
        // Swung to one side, which then stops helping, with the way out on the other.
        foreach (float helps in new[] { 0f, 5 })
        {
            var leg = new Leg();
            float first = leg.Drag(a => 60 * (1 - Math.Clamp(a / 20, 0, 1))).Angle;
            float then = leg.Drag(a => a > 0 ? 60 - MathF.Min(a, helps) : 60 * (1 - Math.Clamp(-a / 20, 0, 1))).Angle;
            Check($"a limb deep in a body goes to the side it gets out on, the old one worth {helps} mm", MathF.Abs(first - 20) < 2 && MathF.Abs(then + 20) < 2, $"{first:F1}, then {then:F1}");
        }
    }

    static void BackAsTheNeedFades()
    {
        // The way out grows shorter by a degree at a time.
        var leg = new Leg();
        float off = 0, step = 0;
        for (int need = 40; need > 0; need--)
        {
            var (angle, moved) = leg.Drag(a => 60 * (1 - Math.Clamp(a / need, 0, 1)));
            (off, step) = (MathF.Max(off, MathF.Abs(angle - need)), MathF.Max(step, moved));
        }
        Check("a swing goes back as the need for it fades", off < 1.5f && step < 2 * leg.Off * MathF.PI / 180, $"{off:F2} degrees off the least at most, {step:F1} mm a step");
    }

    static void ASideIsKeptWhileItIsClear()
    {
        // Pushed on from 10 to 50 degrees on the one side, while the other gets from 70 to 1.
        var leg = new Leg();
        float least = 90;
        for (int i = 0; i <= 40; i++)
            least = MathF.Min(least, leg.Drag(a => 60 * (1 - MathF.Max(Math.Clamp(a / (10 + i), 0, 1), Math.Clamp(-a / MathF.Max(1, 70 - 2 * i), 0, 1)))).Angle);
        float fresh = new Leg().Drag(a => 60 * (1 - MathF.Max(Math.Clamp(a / 50, 0, 1), Math.Clamp(-a, 0, 1)))).Angle;
        Check("a limb that is out never changes sides, however near the other gets", least > 8 && fresh < 0, $"{least:F1} degrees at least, {fresh:F1} for a drag that comes there at once");
    }

    static void InOneStep()
    {
        // 3 mm that take the knee more than 10 cm: not while it is watched, but in one step it comes out.
        var leg = new Leg();
        Func<float, float> graze = a => 4 * (1 - Math.Clamp(a / 50, 0, 1));
        var (dragged, watched) = (leg.Drag(graze).Angle, leg.Clear.Last.After);
        var (once, after) = (leg.Drag(graze, once: true).Angle, leg.Clear.Last.After);
        Check("a graze far round is left while the drag is watched", MathF.Abs(dragged) < 1 && watched > .003f, $"{dragged:F1} degrees, {watched * 1000:F1} mm deep");
        Check("a move made in one step comes out", once > 30 && after < .0013f, $"{once:F1} degrees, {after * 1000:F2} mm deep");
    }

    static void AgainIsTheSame()
    {
        // The frames after the mouse stops: two hollows that are no way out, the knee in the one a little deeper.
        var leg = new Leg();
        Func<float, float> deep = a => a > 0 ? 10 + MathF.Abs(a - 20) : 8 + MathF.Abs(a + 20);
        leg.Drag(a => 20 * (1 - Math.Clamp(a / 20, 0, 1)));
        float first = leg.Drag(deep).Angle, moved = 0;
        for (int i = 0; i < 20; i++) moved = MathF.Max(moved, leg.Drag(deep).Step);
        Check("a pose solved again and again leaves the knee where it is", MathF.Abs(first - 20) < 2 && moved < .1f, $"{first:F1} degrees, {moved:F3} mm");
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
