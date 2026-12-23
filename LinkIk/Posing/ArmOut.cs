using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// Which way round a body one drag's arm goes. Often there are two that cost nearly the same, and a solve that sees one frame only may take the one
/// now and the other a hair on. With this (one object per drag, given to every <see cref="ArmReachSolver.Solve"/> of it) the arm stays on the way of
/// the pose last kept until another costs less than half. Only <see cref="Keep"/> changes it, so solves in between, tried and thrown away, all give
/// the same answer. A hand that <see cref="HandContactDrag"/> settles on a body lies elsewhere than the drag's own solve puts it, so each of the two
/// has a way of its own in here, and where the palm was shown is kept with them. One thread at a time.
/// </summary>
public sealed class ReachWay
{
    /// <summary>One of the two solves of a frame: the way it kept and the one it last went, and its last answer.</summary>
    internal sealed class Track
    {
        // The swing in radians, the lean as a rotation vector and the elbow's change of bend in radians; null for an arm that had to give nothing.
        public (float Swing, Vector3 Lean, float Bend)? Kept, Tried;
        // What the last solve was asked and gave, for the same question asked again before the next Keep.
        public (object Skeleton, object Arm, object? Body, Vector3 Aim, float Bend, bool HoldHead, bool BackGazed, ArmStage Most, MotionTransform[] Start, MotionTransform[] Before) Asked;
        public (MotionTransform[] Local, MotionTransform[] Model, ArmStage Stage, int Iterations)? Answer;

        public void Keep() => (Kept, Answer) = (Tried, null);
    }

    private readonly Track own = new(), hand = new();

    /// <summary>Whether the solves are those of a hand settling on a body now; <see cref="HandContactDrag"/> says so.</summary>
    internal bool Settling { get; set; }

    internal Track Now => Settling ? hand : own;

    /// <summary>The way to stay on: the settling hand's first solve goes the drag's own.</summary>
    internal (float Swing, Vector3 Lean, float Bend)? Stay => Settling ? hand.Kept ?? own.Tried : own.Kept;

    /// <summary>Where <see cref="HandContactDrag"/> showed the palm in the pose last kept, and in the last one tried; null when it had no say in it.</summary>
    internal PalmPlace? Palm, PalmTried;

    /// <summary>Whether a pose was kept yet.</summary>
    internal bool Begun { get; private set; }

    /// <summary>A new frame's settling begins: nothing tried yet.</summary>
    internal void Settle() => (Settling, hand.Tried, hand.Answer, PalmTried) = (true, null, null, null);

    /// <summary>The last solves are the pose shown: the next ones start from their ways. Once a frame, whether a hand settled in it or not.</summary>
    public void Keep()
    {
        own.Keep();
        hand.Keep();
        (Palm, PalmTried, Begun) = (PalmTried, null, true);
    }
}

/// <summary>
/// The arm alone brought out of a body it sinks into, for <see cref="ArmReachSolver"/>, by one smooth cost, so that a small move of the aim is a small
/// move of the arm:
/// <list type="bullet">
/// <item>First the arm is swung whole about the line from its shoulder to its hand, as little as brings it out: the hand stays on its aim and the elbow
/// keeps its bend. The straighter the arm the less far it may swing, none for a straight one, which a swing only twists.</item>
/// <item>What no swing brings out the hand gives way for: the whole arm leans, the elbow bends or straightens and the swing moves on with them, by
/// least squares over the hand's miss and the depth left.</item>
/// <item>The upper arm's range is held inside every try and what that costs the hand counts, so no answer has to be clamped afterwards.</item>
/// </list>
/// The arm is turned on its bones as built, the hand kept where they have it, and looked at where it is drawn (<see cref="IArmObstacle.Drawn"/>).
/// (It replaced a free solve of the upper arm's turn and the elbow's bend. That had no single best answer: it gave another one every 0.05 mm of the aim,
/// up to 133° apart; docs/posing.md.)
/// </summary>
internal sealed class ArmOut
{
    // The cost, in metres: of a radian swung, of a radian the elbow changes its bend, and of a radian the swing moves on while the hand gives way; and
    // how much a depth counts against the hand's miss.
    private const float SwingWeight = 1e-3f, BendWeight = .05f, MoveWeight = .01f, BodyWeight = 5;
    // The scan's step and the widest swing, in degrees, and how far off the line from shoulder to hand, as a share of the arm's length, the elbow has to
    // lie for it.
    private const float Scan = 5, Most = 90, Bent = .1f;
    // How much of the rest pose's hinge is mixed into the elbow's own, so that of an arm passing through straight doesn't turn over.
    private const float RestHinge = .02f;
    // What a swing may leave before the hand gives way, in metres.
    private const float Left = .0002f;
    // The way kept is left for one that costs under this share of it, and by no less than float noise (squared metres).
    private const float Better = .5f, Noise = 1e-6f;
    private const float Inside = 1e-3f;
    private const float Rad = MathF.PI / 180;

    // Another way's cost is worked out no closer than to this share of it before it is held against the kept one's.
    private const double Rough = .02;

    /// <summary>
    /// A least squares solve: from the unknowns and their damping, over so many residuals, until a step gains less than a share of the cost; the unknowns
    /// it ends at and their cost.
    /// </summary>
    internal delegate (double[] X, double Cost) Solver(double[] x, double[] damping, int rows, Func<double[], double[], double> residuals, double gain = 1e-9);

    private readonly IArmObstacle body;
    private readonly MotionTransform[] model;
    // Where the bones are drawn when the body is measured so: the pose with the arm as it is tried, and that as drawn.
    private readonly DrawnPose? drawn;
    private readonly MotionTransform[] posed, seen;
    private readonly int[] bones;
    // The points along the arm the body is tested at: on the upper arm or the forearm, and the share along; how deep each may lie in each part.
    private readonly (bool Upper, float T)[] samples;
    private readonly float[] allowed, deep;
    private readonly float[] radii;
    private readonly float clear, free;
    private readonly Vector3 aim, root, hand, line, axis, upper, lower, hinge;
    private readonly float bent, least, widest;
    private readonly Quaternion above, turn, rest;
    private readonly Vector3 from;
    private readonly JointLimit? range;

    /// <param name="local">The pose to bring out, with its model space <paramref name="model"/>; the hand not on the shoulder. Neither is changed.</param>
    /// <param name="start">The upper arm's local turn where the drag began: its range takes that in, and where it stands now.</param>
    /// <param name="radii">How thick the arm is at each of the points.</param>
    /// <param name="clear">How far from the aim, which may lie on the body, the body counts wholly.</param>
    /// <param name="free">How much deeper than <paramref name="allowed"/> costs nothing.</param>
    public ArmOut(PoseRig skeleton, ArmChain arm, MotionTransform[] local, MotionTransform[] model, Quaternion start, IArmObstacle body,
        (int From, int To, float T)[] samples, float[] allowed, float[] radii, float clear, float free, Vector3 aim)
    {
        (this.body, this.model, this.allowed, this.radii, this.clear, this.free, this.aim) = (body, model, allowed, radii, clear, free, aim);
        (drawn, bones) = (body.Drawn, [arm.Upper, arm.Forearm, arm.Hand]);
        (posed, seen) = drawn != null ? ((MotionTransform[])model.Clone(), drawn.Of(model)) : (model, model);
        this.samples = [.. samples.Select(s => (s.From == arm.Upper, s.T))];
        deep = new float[allowed.Length];
        (root, hand) = (model[arm.Upper].Position, model[arm.Hand].Position);
        (upper, lower, line) = (model[arm.Forearm].Position - root, hand - model[arm.Forearm].Position, hand - root);
        axis = Vector3.Normalize(line);
        turn = Quaternion.Normalize(model[arm.Upper].Rotation);
        above = Quaternion.Inverse(Quaternion.Normalize(model[skeleton.Bones[arm.Upper].Parent].Rotation));
        rest = skeleton.Bones[arm.Upper].Reference.Rotation;
        from = JointLimits.Angles(rest, start);
        var now = JointLimits.Angles(rest, local[arm.Upper].Rotation);
        range = JointLimits.For(skeleton, arm.Upper) is { } l
            ? new JointLimit(l.Twist.Taking(from.X).Taking(now.X), l.SwingY.Taking(from.Y).Taking(now.Y), l.SwingZ.Taking(from.Z).Taking(now.Z)) : null;
        var cross = Vector3.Cross(upper, lower);
        hinge = Vector3.Normalize(cross + RestHinge * upper.Length() * lower.Length() * Vector3.Transform(arm.Rest.Normal, turn));
        bent = MathF.Atan2(Vector3.Dot(cross, hinge), Vector3.Dot(upper, lower));
        (least, widest) = (MathF.Min(0, bent) - bent, MathF.Max(bent, PinSolver.MaxBend * Rad) - bent);
    }

    /// <summary>The widest swing, in radians, of an arm whose hand lies <paramref name="whole"/> from its shoulder.</summary>
    private float Widest(Vector3 whole) =>
        Most * Rad * MotionMath.SmoothStep(MathF.Min(1, Vector3.Cross(upper, whole).Length() / whole.Length() / (Bent * (upper.Length() + lower.Length()))));

    /// <summary>
    /// The arm with its elbow bent <paramref name="bend"/> further, swung, then leaned by the rotation vector <paramref name="lean"/>, the upper arm in
    /// its range: the turns of the upper arm and, under it, of the forearm (model space, made on the left), and where the elbow and the hand are.
    /// </summary>
    private (Quaternion Turn, Quaternion Fold, Vector3 Elbow, Vector3 Hand) Arm(float swing, Vector3 lean, float bend)
    {
        var fold = Quaternion.CreateFromAxisAngle(hinge, Math.Clamp(bend, least, widest));
        var whole = upper + Vector3.Transform(lower, fold);
        var most = Widest(whole);
        var by = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(axis, Math.Clamp(swing, -most, most)) * PinSolver.Between(whole, line));
        if (lean.Length() is var angle && angle > 1e-9f)
            by = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(lean / angle, angle) * by);
        if (range is { } limit && JointLimits.Angles(rest, above * by * turn) is var angles && JointLimits.Excess(limit, angles, from) > Inside)
            by = Quaternion.Normalize(Quaternion.Inverse(above) * JointLimits.FromAngles(rest, JointLimits.Clamp(limit, angles, from)) * Quaternion.Inverse(turn));
        return (by, fold, root + Vector3.Transform(upper, by), root + Vector3.Transform(whole, by));
    }

    /// <summary>Where the body meets an arm: its joints, and the aim as far off as the hand is, as drawn, <see cref="seen"/> then having it so.</summary>
    private (Vector3 Root, Vector3 Elbow, Vector3 Hand, Vector3 Aim) See(in (Quaternion Turn, Quaternion Fold, Vector3 Elbow, Vector3 Hand) arm)
    {
        if (drawn == null)
            return (root, arm.Elbow, arm.Hand, aim);
        var fold = Quaternion.Normalize(arm.Turn * arm.Fold);
        posed[bones[0]] = model[bones[0]] with { Rotation = Quaternion.Normalize(arm.Turn * turn) };
        posed[bones[1]] = model[bones[1]] with { Position = arm.Elbow, Rotation = Quaternion.Normalize(fold * Quaternion.Normalize(model[bones[1]].Rotation)) };
        posed[bones[2]] = model[bones[2]] with { Position = arm.Hand, Rotation = Quaternion.Normalize(fold * Quaternion.Normalize(model[bones[2]].Rotation)) };
        drawn.Refresh(posed, seen, bones);
        var end = seen[bones[2]].Position;
        return (seen[bones[0]].Position, seen[bones[1]].Position, end, aim + (end - arm.Hand));
    }

    /// <summary>How much deeper than it may each point of an arm lies in each part, past <paramref name="free"/>, into <see cref="deep"/>; the worst.</summary>
    private float Deep(in (Vector3 Root, Vector3 Elbow, Vector3 Hand, Vector3 Aim) at, float free)
    {
        var worst = 0f;
        for (var s = 0; s < samples.Length; s++)
            worst = MathF.Max(worst, Deep(s, at, free));
        return worst;
    }

    /// <summary>The same for one of the points.</summary>
    private float Deep(int sample, in (Vector3 Root, Vector3 Elbow, Vector3 Hand, Vector3 Aim) at, float free)
    {
        var (upper, t) = samples[sample];
        var point = upper ? Vector3.Lerp(at.Root, at.Elbow, t) : Vector3.Lerp(at.Elbow, at.Hand, t);
        var fade = MotionMath.SmoothStep(Math.Clamp(Vector3.Distance(point, at.Aim) / clear, 0, 1));
        var worst = 0f;
        for (int p = 0, k = sample * body.Parts; p < body.Parts; p++, k++)
            worst = MathF.Max(worst, deep[k] = fade > 0 ? MathF.Max(0, fade * (body.Depth(p, point, radii[sample], seen) - allowed[k]) - free) : 0);
        return worst;
    }

    /// <summary>
    /// What a swing alone costs: itself, the depth it leaves, and the hand's miss where the upper arm's range stops it. No more is worked out than shows
    /// that it is over <paramref name="least"/>.
    /// </summary>
    private float Cost(float swing, float least = float.PositiveInfinity)
    {
        var arm = Arm(swing, default, 0);
        var (at, cost) = (See(arm), swing * swing * SwingWeight * SwingWeight + Vector3.DistanceSquared(arm.Hand, hand) / (BodyWeight * BodyWeight));
        // The elbow first, which mostly tells.
        for (var n = 1; n <= samples.Length && cost <= least; n++)
        {
            var s = n % samples.Length;
            Deep(s, at, free);
            foreach (var depth in deep.AsSpan(s * body.Parts, body.Parts))
                cost += depth * depth;
        }
        return cost;
    }

    /// <summary>The best swing within <paramref name="scan"/> of <paramref name="best"/>, which costs <paramref name="lowest"/>, by golden section.</summary>
    private (float Swing, float Cost) Narrow(float best, float lowest, float scan, float most)
    {
        var (lo, hi) = (MathF.Max(-most, best - scan), MathF.Min(most, best + scan));
        var (c, d) = (hi - .618034f * (hi - lo), lo + .618034f * (hi - lo));
        // Of two only the lesser one's cost has to be known.
        var costC = Cost(c);
        var costD = Cost(d, costC);
        for (var i = 0; i < 16; i++)
            if (costC < costD)
            {
                (hi, d, costD) = (d, c, costC);
                costC = Cost(c = hi - .618034f * (hi - lo), costD);
            }
            else
            {
                (lo, c, costC) = (c, d, costD);
                costD = Cost(d = lo + .618034f * (hi - lo), costC);
            }
        if (costC < lowest)
            (best, lowest) = (c, costC);
        if (costD < lowest)
            (best, lowest) = (d, costD);
        return (best, lowest);
    }

    /// <summary><see cref="Cost"/> as residuals of the swing in <paramref name="x"/>.</summary>
    private double Residuals(double[] x, double[] r)
    {
        var arm = Arm((float)x[0], default, 0);
        var miss = (arm.Hand - hand) / BodyWeight;
        (r[0], r[1], r[2], r[3]) = (SwingWeight * x[0], miss.X, miss.Y, miss.Z);
        Deep(See(arm), free);
        var cost = 0d;
        for (var k = 0; k < r.Length; k++)
            cost += (k < 4 ? r[k] : r[k] = deep[k - 4]) * r[k];
        return cost;
    }

    /// <summary>The swing that costs least; the kept one's own, followed downhill, unless that costs under half of it.</summary>
    private float Swing(float? kept, Solver minimise)
    {
        // With a way kept another only has to be found, not the best of all: every second step does.
        var (scan, most) = ((kept == null ? 1 : 2) * Scan * Rad, Widest(line));
        var near = (Swing: 0f, Cost: float.PositiveInfinity);
        if (kept is { } last)
        {
            near.Swing = Math.Clamp((float)minimise([Math.Clamp(last, -most, most)], [.05], 4 + deep.Length, Residuals).X[0], -most, most);
            near.Cost = Cost(near.Swing);
            // No other can cost so much less: nothing to look for.
            if (Better * near.Cost <= Noise)
                return near.Swing;
        }
        var (best, lowest) = (0f, Cost(0));
        // Outward from none, both ways at each step: once the swing itself costs more than the best, a wider one can't win.
        for (var step = scan; step <= most && step * step * SwingWeight * SwingWeight < lowest; step += scan)
            foreach (var swing in (ReadOnlySpan<float>)[step, -step])
                if (Cost(swing, lowest) is var cost && cost < lowest)
                    (best, lowest) = (swing, cost);
        (best, lowest) = Narrow(best, lowest, scan, most);
        return lowest > Better * near.Cost - Noise ? near.Swing : best;
    }

    /// <summary>
    /// The turns (model space, made on the left) that bring the arm out: the upper arm's, and the forearm's with it. With <paramref name="way"/> it goes
    /// the way kept there while that is good, and tells there the way it went.
    /// </summary>
    public (Quaternion Upper, Quaternion Forearm) Find(ReachWay? way, Solver minimise)
    {
        var stay = way?.Stay;
        var swing = Swing(stay?.Swing, minimise);
        var (lean, bend) = (Vector3.Zero, 0f);
        var found = Arm(swing, lean, bend);
        if (Deep(See(found), free) is var worst && worst > Left)
        {
            // The lean about two axes square to the line, the bend and the swing.
            var side = Vector3.Normalize(Vector3.Cross(axis, MathF.Abs(axis.X) < .7f ? Vector3.UnitX : Vector3.UnitY));
            var other = Vector3.Cross(axis, side);
            double[] damping = [1, 1, .05, .05];
            var rows = 5 + deep.Length;
            double Give(double[] x, double[] r)
            {
                var arm = Arm((float)x[3], side * (float)x[0] + other * (float)x[1], (float)x[2]);
                var miss = arm.Hand - hand;
                (r[0], r[1], r[2], r[3], r[4]) = (miss.X, miss.Y, miss.Z, BendWeight * x[2], MoveWeight * (x[3] - swing));
                Deep(See(arm), free + Left);
                for (var k = 0; k < deep.Length; k++)
                    r[5 + k] = BodyWeight * deep[k];
                var cost = 0d;
                foreach (var residual in r)
                    cost += residual * residual;
                return cost;
            }
            // From the best of a ring of leans about as far as the arm is deep, the elbow as it is or bent to bring the hand that much nearer.
            double[] First()
            {
                var (l1, l2, away) = (upper.Length(), lower.Length(), line.Length());
                var nearer = MathF.Acos(Math.Clamp((MathF.Pow(away - worst, 2) - l1 * l1 - l2 * l2) / (2 * l1 * l2), -1, 1)) - bent;
                var tried = new double[rows];
                var (first, lowest) = (new double[] { 0, 0, 0, swing }, double.PositiveInfinity);
                foreach (var fold in new[] { 0, nearer })
                    for (var i = -1; i < 8; i++)
                    {
                        var (sin, cos) = MathF.SinCos(i * MathF.PI / 4);
                        var by = i < 0 ? 0 : worst * 1.2f / away;
                        double[] x = [cos * by, sin * by, fold, swing];
                        if (Give(x, tried) is var cost && cost < lowest)
                            (first, lowest) = (x, cost);
                    }
                return first;
            }
            (double[] X, double Cost) solved;
            if (stay is { } kept)
            {
                solved = minimise([Vector3.Dot(kept.Lean, side), Vector3.Dot(kept.Lean, other), kept.Bend, kept.Swing], damping, rows, Give);
                // Another way is solved closely only when it is the better one.
                if (Better * solved.Cost > Noise && minimise(First(), damping, rows, Give, Rough) is var another && another.Cost < Better * solved.Cost - Noise)
                    solved = minimise(another.X, damping, rows, Give);
            }
            else
                solved = minimise(First(), damping, rows, Give);
            (lean, bend) = (side * (float)solved.X[0] + other * (float)solved.X[1], Math.Clamp((float)solved.X[2], least, widest));
            var most = Widest(upper + Vector3.Transform(lower, Quaternion.CreateFromAxisAngle(hinge, bend)));
            swing = Math.Clamp((float)solved.X[3], -most, most);
            found = Arm(swing, lean, bend);
        }
        if (way != null)
            way.Now.Tried = (swing, lean, bend);
        return (found.Turn, Quaternion.Normalize(found.Turn * found.Fold));
    }
}
