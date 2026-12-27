using System.Numerics;

namespace Ape.Posing;

public sealed partial class ArmGuide
{
    internal static float Distance(ReadOnlySpan<float> a, ReadOnlySpan<float> b)
    {
        float far = 0;
        for (int i = SwingX; i <= Elbow; i++) far = MathF.Max(far, MathF.Abs(b[i] - a[i]));
        return far;
    }

    internal static float Duration(float far) => Math.Clamp(far / (420 * D), .3f, .55f);

    internal static void Between(ReadOnlySpan<float> a, ReadOnlySpan<float> by, ReadOnlySpan<float> b, float u, Span<float> q)
    {
        for (var i = 0; i < Joints; i++)
            q[i] = by.IsEmpty ? a[i] + (b[i] - a[i]) * u : (1 - u) * (1 - u) * a[i] + 2 * u * (1 - u) * (2 * by[i] - .5f * (a[i] + b[i])) + u * u * b[i];
    }

    /// <summary>Compare the direct path and all supplied midpoints off the frame thread. True writes a midpoint.
    /// False with positive seconds means a direct crossing, false with zero seconds means invalid input.</summary>
    public bool Plan(ReadOnlySpan<float> from, ReadOnlySpan<float> to, Span<float> via, out float seconds)
    {
        seconds = 0;
        if (!Valid(from) || !Valid(to) || via.Length < Joints) return false;
        seconds = Duration(Distance(from, to));
        var least = float.PositiveInfinity;
        ReadOnlySpan<float> best = default;
        Span<float> q = stackalloc float[Joints];
        for (int v = -Joints; v < routes.Length; v += Joints)
        {
            ReadOnlySpan<float> by = v < 0 ? default : routes.AsSpan(v, Joints);
            float deep = 0, past = 0, far = 0;
            for (int k = 1; k < 10; k++)
            {
                Between(from, by, to, k / 10f, q);
                deep = MathF.Max(deep, Uneasy(q).Deep);
                past = MathF.Max(past, Past(q));
            }
            for (int i = SwingX; i <= Elbow; i++)
                far += by.IsEmpty ? MathF.Abs(to[i] - from[i]) : MathF.Abs(by[i] - from[i]) + MathF.Abs(to[i] - by[i]);
            var cost = MathF.Max(0, deep - .005f) * 400 + past * .15f + far * .8f;
            if (cost < least) { least = cost; best = by; }
        }
        best.CopyTo(via);
        return !best.IsEmpty;
    }

    /// <summary>Draw one frame from prepared angles. Pass an empty via for a direct path. Only the shown arm advances.</summary>
    public ArmGuideFit Step(in ArmGuideGoal goal, ArmGuideState state, float seconds, ReadOnlySpan<float> candidate,
        ReadOnlySpan<float> via, Span<float> shown)
    {
        if (!goal.Valid || !Valid(candidate) || !via.IsEmpty && !Valid(via) || shown.Length < Joints ||
            !float.IsFinite(seconds) || seconds < 0) return default;
        state.Advance(this, goal, candidate[..Joints], via, seconds);
        state.Now.CopyTo(shown);
        return Score(shown, goal);
    }

    internal bool Holds(ReadOnlySpan<float> eased, in ArmGuideFit fit) =>
        fit.Found && fit.PastDegrees <= 3 && fit.Depth <= MathF.Max(.012f, Uneasy(eased).Deep);

    /// <summary>True when interpolating the hand directly saves more than .8 radians of turning along the joint path.</summary>
    public bool Straight(ReadOnlySpan<float> a, ReadOnlySpan<float> b) =>
        Straight(a, b, Quaternion.Identity, Quaternion.Identity, Quaternion.Identity, Quaternion.Identity, false, default);

    /// <summary>Include corrections in the two hand frames and an attached frame at either end. Mirror before applying the attachment.
    /// The prior rotation vector selects the continuous side of a half turn.</summary>
    public bool Straight(ReadOnlySpan<float> a, ReadOnlySpan<float> b, Quaternion correctionA, Quaternion correctionB,
        Quaternion attachedA, Quaternion attachedB, bool mirror, Vector3 previous)
    {
        if (!Valid(a) || !Valid(b)) return false;
        static float Change(Quaternion x, Quaternion y) => 2 * Angle(MathF.Abs(Quaternion.Dot(x, y)));
        Quaternion At(ReadOnlySpan<float> q, float t)
        {
            var p = Pose(q);
            var turn = ArmSample.Frame(p.Fingers, p.Palm) * Quaternion.Slerp(correctionA, correctionB, t);
            if (mirror)
            {
                var f = MotionMirror.Position(Vector3.Transform(Vector3.UnitZ, turn));
                var n = MotionMirror.Position(Vector3.Transform(Vector3.UnitY, turn));
                turn = ArmSample.Frame(f, n);
            }
            return Quaternion.Normalize(turn * MotionMath.ContinuousTurn(attachedA, attachedB, t, ref previous));
        }
        var first = At(a, 0);
        var was = first;
        float sum = 0;
        Span<float> mid = stackalloc float[Joints];
        for (int k = 1; k <= 10; k++)
        {
            for (int i = 0; i < Joints; i++) mid[i] = a[i] + (b[i] - a[i]) * k * .1f;
            var now = At(mid, k * .1f);
            sum += Change(was, now);
            was = now;
        }
        return sum - Change(first, was) > .8f;
    }

    /// <summary>Interpolate joint groups on one clock. Save progress as the next start on reversal.
    /// Start and end are the upper, elbow and wrist windows on the forward journey.</summary>
    public static void Travel(ReadOnlySpan<float> a, ReadOnlySpan<float> b, Vector3 from, bool forward, float clock,
        Vector3 start, Vector3 end, out Vector3 progress, Span<float> joints)
    {
        progress = from;
        if (!Valid(a) || !Valid(b) || joints.Length < Joints || !float.IsFinite(clock + start.LengthSquared() +
            end.LengthSquared() + from.LengthSquared()) || start.X >= end.X || start.Y >= end.Y || start.Z >= end.Z) return;
        if (!forward) (start, end) = (Vector3.One - end, Vector3.One - start);
        var t = (new Vector3(clock) - start) / (end - start);
        progress += ((forward ? Vector3.One : Vector3.Zero) - from) *
            new Vector3(MotionMath.Quintic(t.X), MotionMath.Quintic(t.Y), MotionMath.Quintic(t.Z));
        for (int i = 0; i < Joints; i++)
            joints[i] = a[i] + (b[i] - a[i]) * (i < Elbow ? progress.X : i == Elbow ? progress.Y : progress.Z);
    }
}

/// <summary>One owner's search and travel history. Reset on a new arm or a discontinuity. Never share a mutable state across threads.</summary>
public sealed class ArmGuideState
{
    private const float D = ArmRig.Degree;
    private const int N = ArmGuide.Joints;
    private readonly float[] joints = new float[N], from = new float[N], goal = new float[N], overTo = new float[N], by = new float[N];
    private readonly float[] kept = new float[ArmGuide.Columns];
    private int keptTable = -1, keptSteps;
    private bool over, detour;
    private float overAt, overLong, on = 1;

    internal bool Known { get; private set; }
    internal Vector3 Pole { get; private set; }
    internal float Swing { get; private set; }
    internal ReadOnlySpan<float> Kept => kept;
    public int Sheet { get; private set; } = -1;
    public ReadOnlySpan<float> Now => joints;
    /// <summary>In a crossing, or less than halfway back to holding the grip.</summary>
    public bool Moving => over || on < .5f;

    public void Reset()
    {
        Known = over = false;
        Sheet = keptTable = -1;
        Swing = 0;
        on = 1;
    }

    /// <summary>Start from an existing arm. After a plain reset the next step arrives at once.</summary>
    public void From(ReadOnlySpan<float> arm)
    {
        if (!ArmGuide.Valid(arm)) return;
        Reset();
        arm[..N].CopyTo(joints);
        arm[..N].CopyTo(goal);
        Known = true;
    }

    internal void Pick(int sheet, Vector3 pole, float swing) => (Sheet, Pole, Swing) = (sheet, pole, swing);
    internal void Keep(int sheet, ReadOnlySpan<float> row)
    {
        row.CopyTo(kept);
        keptTable = sheet;
    }

    internal bool Reuse(int sheet)
    {
        if (keptTable == sheet && keptSteps > 0) { keptSteps--; return true; }
        (keptTable, keptSteps) = (-1, 6);
        return false;
    }

    internal void ForgetCorner() => keptSteps = 0;

    /// <summary>What a search leaves for the next one, without the arm shown.</summary>
    internal void Remember(ArmGuideState search)
    {
        (Sheet, Pole, Swing, keptTable, keptSteps) = (search.Sheet, search.Pole, search.Swing, search.keptTable, search.keptSteps);
        search.kept.CopyTo(kept, 0);
    }

    /// <summary>The arm shown as well. A crossing stays behind, a search has no use for it.</summary>
    internal void Copy(ArmGuideState other)
    {
        Remember(other);
        other.joints.CopyTo(joints, 0);
        Known = other.Known;
    }

    // With plan it finds its own way over, .08 ms once. With wait, a hand the candidate can't hold on the grip stays where it is.
    internal void Advance(ArmGuide guide, in ArmGuideGoal target, ReadOnlySpan<float> candidate, ReadOnlySpan<float> via, float dt,
        bool plan = false, bool wait = false)
    {
        candidate.CopyTo(goal);
        if (!Known) { goal.CopyTo(joints, 0); Known = true; return; }
        if (over)
        {
            // (the hand's off its place meanwhile - a third to half a second - then on it again)
            var off = 1e-9f;
            for (var i = 0; i < N; i++) off = MathF.Max(off, MathF.Abs(goal[i] - overTo[i]));
            for (var i = 0; i < N; i++) overTo[i] += (goal[i] - overTo[i]) * MathF.Min(1, 600 * D * dt / off);
            overAt = MathF.Min(1, overAt + dt / overLong);
            var u = MotionMath.SmoothStep(overAt);
            ArmGuide.Between(from, detour ? by.AsSpan() : default, overTo, u, joints);
            if (overAt < 1) return;
            over = false;
            off = 0;
            for (var i = 0; i < N; i++) off = MathF.Max(off, MathF.Abs(goal[i] - overTo[i]));
            on = off > 10 * D ? 0 : 1;
            return;
        }
        // 1. the joints to the new pose, joint by joint: none leaves its range on the way
        Span<float> eased = stackalloc float[N], put = stackalloc float[N];
        var share = 1 - MathF.Exp(-dt / .08f);
        var most = 1e-9f;
        for (var i = 0; i < N; i++) most = MathF.Max(most, MathF.Abs((goal[i] - joints[i]) * share));
        share *= MathF.Min(1, 400 * D * dt / most);
        for (var i = 0; i < N; i++) eased[i] = joints[i] + (goal[i] - joints[i]) * share;
        var fit = guide.Refit(target, eased, 0, put);
        var holds = guide.Holds(eased, fit);
        for (int i = 5; i < N && holds; i++) holds = MathF.Abs(put[i] - eased[i]) < 45 * D;
        if (wait && !holds) return;
        var far = ArmGuide.Distance(joints, goal);
        if (!holds && far > 50 * D)
        {
            joints.CopyTo(from, 0);
            goal.CopyTo(overTo, 0);
            detour = plan ? guide.Plan(joints, goal, by, out _) : !via.IsEmpty;
            if (detour && !plan) via[..N].CopyTo(by);
            (over, overAt, overLong) = (true, 0, ArmGuide.Duration(far));
            return;
        }
        on = Math.Clamp(on + (holds ? dt : -dt) / .12f, 0f, 1f);
        var hold = fit.Found ? MotionMath.SmoothStep(on) : 0;
        for (int i = 0; i < N; i++) joints[i] = fit.Found ? eased[i] + (put[i] - eased[i]) * hold : eased[i];
    }

    /// <summary>Is it there: nothing left to ease.</summary>
    public bool Settled
    {
        get
        {
            if (!Known || over || on < 1) return false;
            for (var i = 0; i < N; i++) if (MathF.Abs(goal[i] - joints[i]) > .001f) return false;
            return true;
        }
    }
}
