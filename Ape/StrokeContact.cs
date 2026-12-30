using System.Numerics;

namespace Ape;

public sealed partial class ArmGrasp {
    /// <summary>
    /// Opt in to one approach for the whole stroke. Endpoints are shares of the measured tube, or metres of finger depth.
    /// Null keeps the single-position search. Set before taking the grip and update with its measurements every frame.
    /// </summary>
    public (float From, float To)? StrokeRange {
        get;
        set {
            // (what is listed so far was listed for the other kind of search)
            if (value.HasValue != field.HasValue) searching = false;
            field = value;
        }
    }

    /// <summary>Convert the stroke about the measured contact point, even when the posed tube and the motion have different lengths.</summary>
    public static (float From, float To) StrokeShares(GraspTube tube, float share, float at, float length, (float From, float To) stroke) {
        if (!(tube.Length > 0 && length > 0) || !float.IsFinite(at + length + stroke.From + stroke.To)) return (share, share);
        float scale = length / tube.Length;
        return (Math.Clamp(share + (stroke.From - at) * scale, 0, 1), Math.Clamp(share + (stroke.To - at) * scale, 0, 1));
    }

    // How far a new grip may be in a body, past what each part may press in: the closest one first, and only where there's none, one further in.
    const float StrokeClose = -.008f, StrokeDeep = -.025f;
    // Metres of the stroke left out that cost as much as an elbow swung out by Relaxed.
    const float StrokeShort = .015f;
    // Held, a little more, so that one found at the edge isn't dropped by the next breath.
    const float StrokeGive = .005f;
    bool strokeDeep;
    float StrokeFloor => strokeDeep ? StrokeDeep : StrokeClose;
    float strokeMiss, strokeSwing;
    Vector3 strokeRefused;
    (float From, float To) strokeSpan;

    float StrokeMiddle => (strokeSpan.From + strokeSpan.To) * .5f;
    float StrokeStart => pickup == 1 ? strokeSpan.From : pickup == 2 ? strokeSpan.To : StrokeMiddle;

    ArmState RunStroke(in ArmFrame frame, IBodyClearance body, float seconds, int queries, (float From, float To) range) {
        float dt = seconds > 0 ? MathF.Min(seconds, Hitch) : 0;
        strokeSpan = float.IsFinite(range.From + range.To) ? range : (asked, asked);
        if (kind == Kind.Tube) strokeSpan = (Math.Clamp(strokeSpan.From, 0, 1), Math.Clamp(strokeSpan.To, 0, 1));
        if (held) {
            // A reversal changes the target, never the chosen approach. The user's elbow and turn controls stay live.
            float swing = float.IsFinite(PreferredSwing) ? PreferredSwing - strokeSwing : 0;
            float round = (Preferred(frame, StrokeMiddle) - weighed.Around) ?? 0;
            var want = goal with { Swing = Math.Clamp(goal.Swing + swing, -120, 120), Around = goal.Around + round };
            var eased = Toward(setting, want, dt);
            if (FollowStroke(frame, body, eased, dt) || eased != setting && FollowStroke(frame, body, setting, dt)) {
                (gone, strokeMiss) = (0, 0);
                return ArmState.Held;
            }
            gone++;
            strokeMiss += dt;
            // Do not change sides for a missing sample or two. Show keeps the last valid arm through this short gap.
            if (strokeMiss < .12f) return ArmState.Lost;
            // (there's little time for another before the arm goes home: any that will do, the least deep still first)
            (held, strokeDeep) = (false, true);
        }
        // Movement within a stroke isn't a new body position. Retry on relative motion or after a short cooldown.
        var centre = frame.ToBody(kind == Kind.Tube ? tube!.At(StrokeMiddle).At : opening.Entry);
        if (refused) {
            since += dt;
            if (since < .35f && Vector3.DistanceSquared(centre, strokeRefused) < Moved * Moved) return ArmState.Refused;
            (refused, again) = (false, true);
        }
        (along, back) = (asked, 0);
        var state = Search(frame, body, queries);
        // (soon the arm goes home: the best so far will do)
        if (state == ArmState.Searching && gone > 0 && strokeMiss > .25f && float.IsFinite(bestCost)) state = Begin(frame, body);
        if (state == ArmState.Held) {
            strokeSwing = float.IsFinite(PreferredSwing) ? PreferredSwing : 0;
            weighed = (StrokeMiddle, Preferred(frame, StrokeMiddle));
            (strokeMiss, again) = (0, false);
            return state;
        }
        bool late = gone > 0 && (strokeMiss += dt) > .4f;
        if (state == ArmState.Refused && !strokeDeep && !late) {
            (strokeDeep, refused) = (true, false);
            Retry();
            return again ? ArmState.Refused : ArmState.Searching;
        }
        if (late || state is ArmState.Refused or ArmState.Lost) {
            strokeRefused = centre;
            held = strokeDeep = false;
            gone = 0;
            return Refuse();
        }
        return again ? ArmState.Refused : state;
    }

    // Clamp a partial stroke to its reachable section. On body contact at an end, keep the last clear share on the
    // current tube, never the last world-space wrist. Publish only a valid pose so the next attempt starts there.
    bool FollowStroke(in ArmFrame frame, IBodyClearance body, in GraspSetting choice, float dt) {
        var was = setting;
        setting = choice;
        var (from, to) = kind == Kind.Tube ? (Along, asked) : (stood, 0);
        float near = Unit(kind == Kind.Tube ? Far : .015f);
        if (gone == 0) {
            float step = StrokeStep(dt);
            to = from + Math.Clamp(to - from, -step, step);
        }
        if (Nearest(frame, choice, from, to, near) && Put(frame, body, dt) == ArmState.Held) return true;
        if (kind == Kind.Tube && along != from && Able(frame, choice, from) && Put(frame, body, dt) == ArmState.Held) return true;
        setting = was;
        return false;
    }

    bool OnStroke() {
        if (kind == Kind.Finger) return MathF.Abs(back) <= .015f;
        float start = MathF.Min(strokeSpan.From, strokeSpan.To), end = MathF.Max(strokeSpan.From, strokeSpan.To);
        return along >= MathF.Min(asked, start) - Unit(.01f) && along <= MathF.Max(asked, end) + Unit(.01f);
    }

    // The usual joint search already puts the most comfortable approaches first. Compare their worst frames as well,
    // before spending any body queries. Bound the work independently of how many elbows the joints allowed.
    void RankStroke(in ArmFrame frame) {
        int count = Math.Min(192, options);
        var (from, to) = strokeSpan;
        var here = along;
        for (int i = 0; i < count; i++) {
            var choice = SelectOption(i);
            float worst = MathF.Max(StrokeCost(frame, choice, from, here), StrokeCost(frame, choice, to, here));
            cost[i] += worst;
        }
        along = here;
        // The rest remain available if these fail clearance, still in order of comfort.
        for (int i = count; i < options; i++) cost[i] += 2 * Past;
        Array.Sort(cost, option, 0, count);
    }

    float StrokeCost(in ArmFrame frame, in GraspSetting choice, float at, float here) {
        along = at;
        var pose = Bare(frame, choice, out _);
        if (Kept(pose) || kind != Kind.Tube) return Cost(frame, choice, pose, at, Preferred(frame, at));
        float good = here, bad = at;
        for (int i = 0; i < 4; i++) {
            along = (bad + good) * .5f;
            if (Kept(Bare(frame, choice, out _))) good = along;
            else bad = along;
        }
        // A relaxed arm that stops a little short is better than a twisted one that gets all the way.
        return Cost(frame, choice, Bare(frame, choice, out _), good, Preferred(frame, good)) + MathF.Abs(good - at) / Unit(StrokeShort);
    }
}
