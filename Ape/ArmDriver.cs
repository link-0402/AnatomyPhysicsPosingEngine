using System.Numerics;

namespace Ape;

/// <summary>Where the arm is after this frame.</summary>
public enum ArmProgress {
    /// <summary>Back in the animation. Nothing was written.</summary>
    Home,
    /// <summary>Looking for a way, on it, or still easing.</summary>
    Moving,
    /// <summary>At the arm asked for.</summary>
    There
}

/// <summary>One hand from the animation to a held arm, over to another and back. One per arm. Allocates only when made.</summary>
public sealed class ArmDriver(ArmRig rig) {
    const float Least = .15f, Most = 1.25f, MostGrasp = 1.7f, Hurry = 3;
    const float Back = .6f, HangTime = .25f, Wait = .25f, HomeBy = 1.7f;
    const int Questions = 2500;

    ArmWay way = new(rig), over = new(rig);
    readonly ArmFlow aim = new(rig), flow = new(rig);
    readonly IBodyClearance empty = Nobody.There;
    readonly Matrix4x4[] last = new Matrix4x4[rig.Body.Bones.Length];
    ArmPose posed, goal, from;
    float weight, share, hung, missing, backFor;
    bool leaving, hurry;
    int number, waiting, spent;

    /// <summary>The last arm drawn, before what hangs on it is blended. Does not reach when home.</summary>
    public ArmPose Shown { get; private set; }

    internal bool Grasp { get; init; }
    ArmWay Going => from.Reaches ? over : way;

    /// <summary>
    /// For a caller looking for the way elsewhere. Zero unless waiting. Write start into a copy of the animation and read
    /// the frame again before looking for the way to end. Where start doesn't reach, use the animation as it is.
    /// </summary>
    public int Request(out ArmPose start, out ArmPose end) {
        (start, end) = (from, goal);
        return waiting;
    }

    /// <summary>On the drawing thread, take a finished way made with the same rig and give back a spare. False for an old request.</summary>
    public bool Take(int request, ref ArmWay found) {
        if (request == 0 || request != waiting || !found.Found) return false;
        if (from.Reaches) (over, found) = (found, over);
        else (way, found) = (found, way);
        found.Release();
        waiting = spent = 0;
        return true;
    }

    /// <summary>Write into the animated pose the frame was read from. Give a default pose to go home.</summary>
    /// <param name="changed">Once when switching to another arm. A moving hold stays the same arm.</param>
    /// <param name="pushed">How hard the goal is accelerated on purpose, metres a second squared, as in <see cref="ArmFlow.Next"/>.</param>
    /// <param name="queries">About how many questions a way may ask this frame. Zero to supply it by <see cref="Take"/>.</param>
    /// <param name="quick">With changed, hurry over to a hand somebody is waiting for.</param>
    /// <param name="tube">A tube to keep the palm out of on the way, in the same space as the bodies.</param>
    public ArmProgress Write(in ArmFrame frame, in ArmPose to, Span<Matrix4x4> model, in Matrix4x4 modelToWorld, float seconds,
        IBodyClearance? body = null, ReadOnlySpan<Part> own = default, int queries = 250, bool changed = false, float pushed = 0, bool quick = false,
        GraspTube? tube = null) {
        if (!(seconds > 0)) return Hold(model);
        var here = frame;
        bool back = !to.Reaches;
        if (!here.IsValid) {
            if ((missing += seconds) < Wait) return Hold(model);
            // The caller may have lost the target while the animation is still readable.
            here = rig.Read(model, modelToWorld);
            if (!here.IsValid) return Out();
            back = true;
        } else if (!back) missing = 0; // One wait in all on the way home, even if the frame comes and goes.

        bool halt = false;
        bool grasp = Grasp || tube != null;
        // Give the fingers time to open and close on a long detour.
        float longest = grasp && !back ? MostGrasp : Most;
        if (back) {
            leaving = false;
            if (!Shown.Reaches || (backFor += seconds) >= HomeBy) return Out();
            if (from.Reaches) {
                // Let go on the way over: go back from where it comes to a stand.
                halt = over.Moves || hung < 1;
                if (!halt) {
                    posed = Shown;
                    from = default;
                    Restart();
                }
            }
        } else {
            backFor = 0;
            if (changed) {
                leaving = goal.Reaches && !ArmFlow.Straight(rig, here, goal, to, body, own, tube, grasp);
                hurry = quick;
            }
            if (leaving) {
                halt = Going.Moves;
                if (!halt) {
                    leaving = false;
                    (from, share) = (Shown, 0);
                    Restart();
                }
            }
            if (!halt) posed = to;
        }

        // A change of arm must still be eased even when the new arm is moving fast.
        if (changed || halt || back) pushed = 0;
        goal = aim.Next(here, posed, seconds, pushed: pushed);
        if (from.Reaches) {
            weight = 1;
            way.Release();
            way.Keep(model);
            from.Write(rig, here, model, modelToWorld);
            var start = rig.Read(model, modelToWorld);
            Find(start, model, modelToWorld, body, own, queries, tube);
            if (!over.Found && !halt) return Hold(model);
            if (over.Found) share = over.Go(share, halt ? 0 : 1, seconds, start, model, modelToWorld, goal, Least, longest, hurry ? Hurry : 1);
            if (share > 0) Shown = over.Write(share, start, goal, model, modelToWorld, flow, seconds);
            else (Shown = flow.Next(here, from, seconds)).Write(rig, here, model, modelToWorld);
            // A hand sent elsewhere on its way out may still have the animation's fingers.
            hung = MathF.Min(1, hung + seconds / HangTime);
            if (hung < 1) way.Hang(hung, model);
            if (share >= 1) from = default;
        } else if (weight >= 1 && !back) {
            // The first step off a way includes the stop at its end.
            float came = way.Found ? way.Pushing : over.Found ? over.Pushing : 0;
            waiting = spent = 0;
            way.Release();
            over.Release();
            hung = 1;
            float push = MathF.Max(pushed, came > 0 ? came : aim.Eases ? ArmFlow.Push : 0);
            (Shown = flow.Next(here, goal, seconds, pushed: push)).Write(rig, here, model, modelToWorld);
        } else {
            Find(here, model, modelToWorld, body, own, queries, tube);
            if (!way.Found) return Hold(model);
            weight = way.Go(weight, halt ? 0 : back ? -1 : 1, seconds, here, model, modelToWorld, goal, back ? Back : Least, longest, back || grasp ? 1 : Hurry);
            // The animation can keep moving the end of the way. Leave time to fade the last of the arm out by the clock.
            if (back) {
                weight = MathF.Min(weight, (HomeBy - backFor) / Back);
                if (weight <= 0) return Out();
            }
            Shown = way.Write(weight, here, goal, model, modelToWorld, flow, seconds, MathF.Min(1, weight * 4));
            hung = ArmWay.Hanging(way.At(weight));
        }
        if (Shown.Reaches) model.CopyTo(last);
        return !back && !leaving && !from.Reaches && weight >= 1 && !flow.Eases && !aim.Eases ? ArmProgress.There : ArmProgress.Moving;
    }

    void Restart() {
        waiting = spent = 0;
        Going.Release();
        aim.Release();
        flow.Anew();
    }

    void Find(in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, IBodyClearance? body, ReadOnlySpan<Part> own, int queries, GraspTube? tube) {
        var path = Going;
        if (path.Found) return;
        if (waiting == 0) waiting = ++number;
        // A late worker mustn't leave a released hand out forever.
        if (queries <= 0) {
            if (backFor < Wait) return;
            body = empty;
        }
        // A grasp asks about twice as many limbs, down to each fingertip.
        int budget = Grasp || tube != null ? Questions * 2 : Questions;
        queries = Math.Clamp(queries, 1, Math.Max(1, budget - spent));
        if (Grasp || tube != null) path.FindGrasp(frame, model, modelToWorld, goal, body ?? empty, own, tube, queries);
        else path.Find(frame, model, modelToWorld, goal, body ?? empty, own, queries);
        spent += path.Queries;
        if (!path.Found && (spent >= budget || backFor >= Wait)) path.Take(frame, model, modelToWorld, goal);
        if (path.Found) waiting = spent = 0;
    }

    // Nothing new to draw. Keep the fingers and helpers exactly where they were too.
    internal ArmProgress Hold(Span<Matrix4x4> model) {
        if (!Shown.Reaches) return waiting == 0 ? ArmProgress.Home : ArmProgress.Moving;
        if (model.Length == last.Length)
            for (int i = 0; i < last.Length; i++)
                if (rig.Carrier[i] >= 0) model[i] = last[i];
        return ArmProgress.Moving;
    }

    ArmProgress Out() {
        waiting = spent = 0;
        weight = share = hung = missing = backFor = 0;
        posed = from = goal = Shown = default;
        leaving = false;
        flow.Release();
        aim.Release();
        way.Release();
        over.Release();
        return ArmProgress.Home;
    }
}
