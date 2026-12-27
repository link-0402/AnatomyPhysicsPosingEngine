using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// One arm that follows a moving grip. Where the examples give an easy arm it is found in the frame. Where they strain a joint
/// the search is long, so that one is handed out, and the arm shown goes on meanwhile with its hand on the live grip.
/// One per arm, made once. Share the guide. Call everything here on the drawing thread, only <see cref="ArmGuideSearch.Find"/>
/// belongs on a worker.
/// </summary>
public sealed class ArmGuideDriver(ArmGuide guide)
{
    private readonly ArmGuideState arm = new();
    private readonly ArmGuideSearch search = new(guide);
    private readonly float[] candidate = new float[ArmGuide.Joints];
    private ArmGuideGoal aimed, last;
    private bool guided, asked, lost, wanted;

    /// <summary>The arm shown.</summary>
    public ReadOnlySpan<float> Now => arm.Now;
    /// <summary>The sheet it's on, for <see cref="ArmGuide.Natural"/> and <see cref="ArmGuide.Estimate"/>. -1 to start.</summary>
    public int Sheet => arm.Sheet;
    /// <summary>In a crossing, or less than halfway back to holding the grip.</summary>
    public bool Moving => arm.Moving;
    /// <summary>At the arm for the last goal, with nothing left to ease or to look for.</summary>
    public bool Settled { get; private set; }

    /// <summary>A new arm, or one lost from sight. The next step arrives at once. A search still running is ignored.</summary>
    public void Reset()
    {
        arm.Reset();
        lost = asked;
        guided = wanted = Settled = false;
    }

    /// <summary>Start from an existing arm. The next step eases from it.</summary>
    public void From(ReadOnlySpan<float> joints)
    {
        Reset();
        arm.From(joints);
    }

    /// <summary>
    /// Draw once, in seconds. It takes about .06 ms, and next to nothing once settled until the goal moves. Only the first step
    /// after <see cref="Reset"/> or <see cref="From"/> can do a long search here, up to 3 ms, so that no other arm is seen first.
    /// </summary>
    public ArmGuideFit Step(in ArmGuideGoal goal, float seconds)
    {
        if (!goal.Valid || !float.IsFinite(seconds) || seconds < 0) return default;
        if (Settled && Same(aimed, goal)) return guide.Score(Now, goal);
        if (asked && search.Done) Take(goal);
        var found = guide.Aim(goal, arm, candidate, default, easy: guided).Found;
        if (found) (aimed, guided, lost) = (goal, true, asked);
        else if (!guided) return default;
        // After a jump the last elbow may not reach. Wait for the next one before leaving the grip.
        arm.Advance(guide, goal, candidate, default, seconds, plan: true, wait: Off(aimed, goal) > 1);
        var fit = guide.Score(Now, goal);
        Settled = fit.Found && Same(aimed, goal) && arm.Settled;
        (last, wanted) = (goal, !found && !Settled);
        return fit;
    }

    /// <summary>
    /// After a step, the search to run beside the frame, or null when there is none or the last is still out.
    /// Always run what you get. A later step takes the answer. One that comes late only shows the last elbow for longer.
    /// </summary>
    public ArmGuideSearch? Request()
    {
        if (asked || !wanted) return null;
        search.Set(last, arm);
        (asked, lost, wanted) = (true, false, false);
        return search;
    }

    private void Take(in ArmGuideGoal goal)
    {
        asked = false;
        // An answer for where the grip was a moment ago still beats an older one. After a reversal it may not.
        if (lost || !search.Found || Off(search.Goal, goal) > MathF.Max(1, Off(aimed, goal))) return;
        arm.Remember(search.State);
        search.Candidate.CopyTo(candidate, 0);
        aimed = search.Goal;
    }

    // How far apart two goals are. Up to 1 they share the neighbourhood of the grid, and an elbow for one does for the other.
    private float Off(in ArmGuideGoal a, in ArmGuideGoal b) => MathF.Max(guide.Cells(a.Grip, b.Grip),
        10 * (1 - MathF.Min(Vector3.Dot(a.Fingers, b.Fingers), Vector3.Dot(a.Palm, b.Palm))));

    private static bool Same(in ArmGuideGoal a, in ArmGuideGoal b) => Vector3.DistanceSquared(a.Grip, b.Grip) < 2.5e-7f &&
        Vector3.Dot(a.Fingers, b.Fingers) > .99999f && Vector3.Dot(a.Palm, b.Palm) > .99999f;
}

/// <summary>A search <see cref="ArmGuideDriver.Request"/> gave out. It holds copies of all it needs, and belongs to the worker until it's found.</summary>
public sealed class ArmGuideSearch
{
    private readonly ArmGuide guide;
    private volatile bool done;

    internal ArmGuideSearch(ArmGuide guide) => this.guide = guide;
    internal ArmGuideState State { get; } = new();
    internal float[] Candidate { get; } = new float[ArmGuide.Joints];
    internal ArmGuideGoal Goal { get; private set; }
    internal bool Found { get; private set; }
    internal bool Done => done;

    internal void Set(in ArmGuideGoal goal, ArmGuideState arm)
    {
        (Goal, Found) = (goal, false);
        State.Copy(arm);
        done = false;
    }

    /// <summary>Once, on the worker. About 2 ms, 3 at most.</summary>
    public void Find()
    {
        try { Found = guide.Aim(Goal, State, Candidate).Found; }
        finally { done = true; }
    }
}
