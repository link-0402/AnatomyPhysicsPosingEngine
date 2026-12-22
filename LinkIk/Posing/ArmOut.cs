using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// Which way round a body one drag's arm goes. Often there are two that cost nearly the same, and a solve that sees one frame only may take the one
/// now and the other a hair on. With this (one object per drag, given to every <see cref="ArmReachSolver.Solve"/> of it) the arm stays on the way of
/// the pose last kept until another costs less than half. Only <see cref="Keep"/> changes it, so solves in between, tried and thrown away, all give
/// the same answer. One thread at a time.
/// </summary>
public sealed class ReachWay
{
    // The swing in radians, the lean as a rotation vector and the elbow's change of bend in radians; null for an arm that had to give nothing.
    internal (float Swing, Vector3 Lean, float Bend)? Kept, Tried;

    /// <summary>The last solve is the pose shown: the next ones start from its way. Once a frame.</summary>
    public void Keep() => Kept = Tried;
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

    /// <summary>A least squares solve: from the unknowns and their damping, over so many residuals; the unknowns it ends at and their cost.</summary>
    internal delegate (double[] X, double Cost) Solver(double[] x, double[] damping, int rows, Func<double[], double[], double> residuals);

    private readonly IArmObstacle body;
    private readonly MotionTransform[] model;
    // The points along the arm the body is tested at: on the upper arm or the forearm, and the share along; how deep each may lie in each part.
    private readonly (bool Upper, float T)[] samples;
    private readonly float[] allowed, deep;
    private readonly float radius, clear, free;
    private readonly Vector3 aim, root, hand, line, axis, upper, lower, hinge;
    private readonly float bent, least, widest;
    private readonly Quaternion above, turn, rest;
    private readonly Vector3 from;
    private readonly JointLimit? range;

    /// <param name="local">The pose to bring out, with its model space <paramref name="model"/>; the hand not on the shoulder. Neither is changed.</param>
    /// <param name="start">The upper arm's local turn where the drag began: its range takes that in, and where it stands now.</param>
    /// <param name="radius">How thick the arm is.</param>
    /// <param name="clear">How far from the aim, which may lie on the body, the body counts wholly.</param>
    /// <param name="free">How much deeper than <paramref name="allowed"/> costs nothing.</param>
    public ArmOut(PoseRig skeleton, ArmChain arm, MotionTransform[] local, MotionTransform[] model, Quaternion start, IArmObstacle body,
        (int From, int To, float T)[] samples, float[] allowed, float radius, float clear, float free, Vector3 aim)
    {
        (this.body, this.model, this.allowed, this.radius, this.clear, this.free, this.aim) = (body, model, allowed, radius, clear, free, aim);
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

    /// <summary>How much deeper than it may each point of an arm lies in each part, past <paramref name="free"/>, into <see cref="deep"/>; the worst.</summary>
    private float Deep(Vector3 elbow, Vector3 end, float free)
    {
        var worst = 0f;
        for (int s = 0, k = 0; s < samples.Length; s++)
        {
            var point = samples[s].Upper ? Vector3.Lerp(root, elbow, samples[s].T) : Vector3.Lerp(elbow, end, samples[s].T);
            var fade = MotionMath.SmoothStep(Math.Clamp(Vector3.Distance(point, aim) / clear, 0, 1));
            for (var p = 0; p < body.Parts; p++, k++)
                worst = MathF.Max(worst, deep[k] = fade > 0 ? MathF.Max(0, fade * (body.Depth(p, point, radius, model) - allowed[k]) - free) : 0);
        }
        return worst;
    }

    /// <summary>What a swing alone costs: itself, the depth it leaves, and the hand's miss where the upper arm's range stops it.</summary>
    private float Cost(float swing)
    {
        var (_, _, elbow, end) = Arm(swing, default, 0);
        var cost = swing * swing * SwingWeight * SwingWeight + Vector3.DistanceSquared(end, hand) / (BodyWeight * BodyWeight);
        Deep(elbow, end, free);
        foreach (var depth in deep)
            cost += depth * depth;
        return cost;
    }

    /// <summary>The best swing within a scan step of <paramref name="best"/>, which costs <paramref name="lowest"/>, by golden section.</summary>
    private (float Swing, float Cost) Narrow(float best, float lowest, float most)
    {
        var (lo, hi) = (MathF.Max(-most, best - Scan * Rad), MathF.Min(most, best + Scan * Rad));
        var (c, d) = (hi - .618034f * (hi - lo), lo + .618034f * (hi - lo));
        var (costC, costD) = (Cost(c), Cost(d));
        for (var i = 0; i < 16; i++)
            if (costC < costD)
            {
                (hi, d, costD) = (d, c, costC);
                costC = Cost(c = hi - .618034f * (hi - lo));
            }
            else
            {
                (lo, c, costC) = (c, d, costD);
                costD = Cost(d = lo + .618034f * (hi - lo));
            }
        if (costC < lowest)
            (best, lowest) = (c, costC);
        if (costD < lowest)
            (best, lowest) = (d, costD);
        return (best, lowest);
    }

    /// <summary>The swing that costs least; the kept one's own, followed downhill, unless that costs under half of it.</summary>
    private float Swing(float? kept)
    {
        var (scan, most) = (Scan * Rad, Widest(line));
        var (best, lowest) = (0f, Cost(0));
        // Outward from none, both ways at each step: once the swing itself costs more than the best, a wider one can't win.
        for (var step = scan; step <= most && step * step * SwingWeight * SwingWeight < lowest; step += scan)
            foreach (var swing in new[] { step, -step })
                if (Cost(swing) is var cost && cost < lowest)
                    (best, lowest) = (swing, cost);
        (best, lowest) = Narrow(best, lowest, most);
        // The way kept is the best one, nearly always: nothing to follow.
        if (kept is not { } last || MathF.Abs(last - best) < .1f * Rad)
            return best;
        var near = (Swing: Math.Clamp(last, -most, most), Cost: 0f);
        near.Cost = Cost(near.Swing);
        for (var moved = scan; moved >= .98f * scan;)
        {
            var was = near.Swing;
            near = Narrow(was, near.Cost, most);
            moved = MathF.Abs(near.Swing - was);
        }
        return lowest > Better * near.Cost - Noise ? near.Swing : best;
    }

    /// <summary>
    /// The turns (model space, made on the left) that bring the arm out: the upper arm's, and the forearm's with it. With <paramref name="way"/> it goes
    /// the way kept there while that is good, and tells there the way it went.
    /// </summary>
    public (Quaternion Upper, Quaternion Forearm) Find(ReachWay? way, Solver minimise)
    {
        var swing = Swing(way?.Kept?.Swing);
        var (lean, bend) = (Vector3.Zero, 0f);
        var found = Arm(swing, lean, bend);
        if (Deep(found.Elbow, found.Hand, free) is var worst && worst > Left)
        {
            // The lean about two axes square to the line, the bend and the swing.
            var side = Vector3.Normalize(Vector3.Cross(axis, MathF.Abs(axis.X) < .7f ? Vector3.UnitX : Vector3.UnitY));
            var other = Vector3.Cross(axis, side);
            double[] damping = [1, 1, .05, .05];
            var rows = 5 + deep.Length;
            double Give(double[] x, double[] r)
            {
                var (_, _, elbow, end) = Arm((float)x[3], side * (float)x[0] + other * (float)x[1], (float)x[2]);
                var miss = end - hand;
                (r[0], r[1], r[2], r[3], r[4]) = (miss.X, miss.Y, miss.Z, BendWeight * x[2], MoveWeight * (x[3] - swing));
                Deep(elbow, end, free + Left);
                for (var k = 0; k < deep.Length; k++)
                    r[5 + k] = BodyWeight * deep[k];
                var cost = 0d;
                foreach (var residual in r)
                    cost += residual * residual;
                return cost;
            }
            // From the best of a ring of leans about as far as the arm is deep, the elbow as it is or bent to bring the hand that much nearer.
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
            var solved = minimise(first, damping, rows, Give);
            if (way?.Kept is { } kept)
            {
                var near = minimise([Vector3.Dot(kept.Lean, side), Vector3.Dot(kept.Lean, other), kept.Bend, kept.Swing], damping, rows, Give);
                if (solved.Cost > Better * near.Cost - Noise)
                    solved = near;
            }
            (lean, bend) = (side * (float)solved.X[0] + other * (float)solved.X[1], Math.Clamp((float)solved.X[2], least, widest));
            var most = Widest(upper + Vector3.Transform(lower, Quaternion.CreateFromAxisAngle(hinge, bend)));
            swing = Math.Clamp((float)solved.X[3], -most, most);
            found = Arm(swing, lean, bend);
        }
        if (way != null)
            way.Tried = (swing, lean, bend);
        return (found.Turn, Quaternion.Normalize(found.Turn * found.Fold));
    }
}
