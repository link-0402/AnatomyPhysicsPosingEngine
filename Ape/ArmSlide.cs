using System.Numerics;

namespace Ape;

/// <summary>
/// Where and how an <see cref="ArmSlide"/> holds its hand, for another one to take hold the same way: over the same bodies in the same order, a
/// little later and with a surface of its own. A plain value, for any thread.
/// </summary>
public readonly struct ArmStart {
    internal readonly PointLayout[]? Of; // the bodies the spot is on
    internal readonly SkinAnchor At;
    internal readonly ((ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand, Vector4 Rooms, int Reaching, ArmPose Pose) Arm;
    internal readonly ArmSlide.Mark Declined, Settled; // the asked spot, when no arm was found there, and where there was no better one
    internal readonly (ArmSlide.Mark Asked, float Alone, float Still) Left; // the asked spot, the seconds since anybody moved it and since the last step

    internal ArmStart(PointLayout[] of, in SkinAnchor at, ArmSolver solver, in ArmSlide.Mark declined, in ArmSlide.Mark settled, in (ArmSlide.Mark, float, float) left) =>
        (Of, At, Arm, Declined, Settled, Left) = (of, at, solver.Taken, declined, settled, left);
}

/// <summary>
/// An arm as an <see cref="ArmSlide"/> held it, and the skin its hand lay on. On the same bodies a little later it goes along with that skin as a held one does, so an
/// arm can be worked out beside the frames it is shown in. A plain value, for any thread.
/// </summary>
public readonly struct ArmLaid {
    readonly ArmPose arm;
    readonly SkinAnchor on;
    readonly Vector3 spot, outward; // body space: where the hand was

    internal ArmLaid(in ArmPose arm, in ArmFrame frame, in SkinAnchor on, Vector3 spot, Vector3 outward) =>
        (this.arm, this.on, this.spot, this.outward) = (arm, on, frame.ToBody(spot), Vector3.Transform(outward, Quaternion.Conjugate(frame.Turn)));

    /// <summary>Where the last landing is on the skin now, before taking the next step of a slide.</summary>
    public Vector3? SpotOn(PointSurface skin) => skin.Where(on)?.At;

    /// <summary>The arm on the bodies as they are now, and where its hand is held. Of the surface it takes their poses only: it needn't be rebound.</summary>
    /// <returns>Does not reach when there is no arm.</returns>
    public ArmPose On(ArmRig rig, in ArmFrame frame, PointSurface skin, out Vector3 spot, out Vector3 outward) {
        (spot, outward) = skin.Where(on) ?? (frame.ToWorld(this.spot), Vector3.Transform(this.outward, frame.Turn));
        if (!arm.Reaches || !frame.IsValid) return default;
        var by = ArmPose.Shortest(this.outward, Vector3.Transform(outward, Quaternion.Conjugate(frame.Turn)));
        return ArmPose.Build(rig, frame, frame.ToBody(spot) + Vector3.Transform(arm.WristAt - this.spot, by), Quaternion.Normalize(by * arm.Hand), arm.Setting, true).With(arm.Grip, arm.Opposed);
    }

    /// <summary>On moving skin, optionally let the collarbone ease the elbow into full extension at the same wrist position.</summary>
    public ArmPose On(ArmRig rig, in ArmFrame frame, PointSurface skin, out Vector3 spot, out Vector3 outward, bool easeReach) {
        var placed = On(rig, frame, skin, out spot, out outward);
        return easeReach && placed.Reaches ? placed.EaseReach(rig, frame) : placed;
    }
}

/// <summary>
/// A hand that is dragged over the body. It stays on the skin and goes toward the asked spot as far as an arm can
/// follow: straight, along the edge of what can be held, or not at all until the asked spot is somewhere else.
/// A step that no arm can make is taken back as if it had never been tried, so the hand never lets go over it.
/// Where it stands off the asked spot, or that has jumped, a second solver looks for an arm there: the hand then goes over to it,
/// by an <see cref="ArmWay"/> of the caller's. A spot to begin with that no arm can hold is given up for the nearest one that can be.
/// All of this a leading arm does, in steps. The one that is held and shown, <see cref="Solver"/>, is eased after it.
/// One instance per hand. Allocates only when created.
/// </summary>
public sealed class ArmSlide {
    const float StepMost = .005f;    // metres a step
    const float StepsMost = 120;     // a second, two in a frame at least
    const float AheadMost = .04f;    // metres it goes ahead of the held hand
    internal const float SpeedMost = .8f;     // metres a second
    const float There = .0005f;      // metres: arrived
    const float Gain = .0003f;       // metres nearer a step has to bring it
    const float Elsewhere = .003f;   // metres the asked spot has to move for a stopped hand to try again at once
    const float Again = .25f;        // seconds until it does anyway
    const float Shy = 2, ShyMost = 16; // seconds it keeps from the edge that just came toward it, twice as long every time it does
    // Metres the body has to take a stopped hand further off for it to count from there again. Well below a step: with more, no step would bring it nearer
    // than it once was, and it would stay there for good.
    const float Carried = .002f;
    const float SideFor = 1;         // seconds after a step to one side in which it does not try the other
    const float ElbowMost = .012f;   // metres the elbow may have moved in a frame's first step for there to be a second
    const float Angle = 15;          // degrees between two ways that are tried
    const int Angles = 5;            // so many of them to a side
    const int TryQueries = 60;       // body queries an arm may look for room with on a step to the side
    const int FrameQueries = 140;    // and all tries of a sixtieth of a second, one after the other: what is left of them goes on in the next frame
    const int LeastQueries = 30;     // with fewer left a try isn't begun: it would only be cut off
    const int LookQueries = 30;      // for a short look at a spot
    const int YieldQueries = 2000;   // for a hold that is about to be lost, which is rare
    const float Ledge = .008f;       // metres a step may go over the edge of a cuff or a plate
    const float Jump = .12f;         // metres the asked spot jumps in a frame to be a new one
    const float Off = .02f, OffFor = .05f; // metres and seconds the hand is off the asked spot before another arm is looked for
    const float Closing = .1f;       // metres a second it has to go toward it for that time not to count
    const int ScoutQueries = 200, FarQueries = 400; // a sixtieth of a second for that other arm, and when the hand is further off than Far
    const float Far = .1f;
    // While the asked spot is on its way, another arm has to bring the hand nearer by such a share of the way elbow or wrist go for it: a hand that
    // goes from one to the next all the time swings its elbow more by that than by all its steps.
    const float Pays = .3f;
    // Metres of a resting hand's lift, its arm's depth in the body and its way to the asked spot together for another arm to be looked for,
    // metres that one has to gain, how much more for each metre a shown elbow swings for it, and seconds the hand has to rest.
    const float Short = .008f, Gains = .004f, Swings = .5f, RestFor = .3f;
    // Metres a resting palm may hang over the skin until it goes back to where it can lie on it, metres a second it goes, and of way at most for each
    // metre it hangs.
    const float Hangs = .006f, BackSpeed = .1f, BackWorth = 2;
    // An arm almost straight swings its elbow by centimetres for a millimetre that the body moves. So a hand off the asked spot keeps so many degrees
    // of bend, rising to that between so many metres off it: near it, it goes as far as it gets. With less than the first share of that it goes back
    // until it has the second, the elbow no faster than so many metres a second.
    const float Slack = 20, SlackFrom = .01f, SlackTo = .05f, Tight = .6f, Eased = .8f, ElbowSpeed = .3f;
    // Seconds after which a hand that nobody moves rests: it lies still on the skin, and looks no more for something a little better. Then it goes on toward
    // the asked spot not sooner than after so long, and over to another arm only for so many metres. The more often the body has pushed it off its spot the
    // longer it waits to go back there, up to so many seconds. The last few millimetres aren't worth a step at all.
    const float RestAfter = 1, RestAgain = 8, RestGains = .02f, RestNearer = .03f, RestMost = 60, RestThere = .005f;
    // One at an edge rests once it has made no step for so long, as its arm comes to ease by and by and lets it a little further, or after so long in any case.
    const float EdgeFor = 2.5f, EdgeMost = 6;
    const float CalmSpeed = .1f;     // metres a second a hand goes on that was stopped, when nobody has moved the asked spot since
    const int NearMost = 40000;      // body queries for the skin round a spot that can't be held
    const int PickQueries = 6, JointQueries = 20; // the time it takes to pick a place there and to ask the joints, as queries
    const float Stray = .05f;        // metres the asked spot may go on from a place there while that is looked at
    const float Better = .01f, BetterBy = .1f; // metres, and of its way to the asked spot, that a held hand has to come nearer by going over to one
    const int FirstQueries = 600;    // while there is no arm yet, a sixtieth of a second: a hand that is waited for comes as soon at any number of frames
    const float SettleStep = .05f, Still = 5e-4f; // seconds at a time in which a hand settles, and metres in which it counts as at rest
    // Seconds after which a spot without an arm, or without a better one, is looked at again once the body has moved it by Off: twice as long every time,
    // up to ShyMost. Two bodies that sway would find an arm at every turn, and lose it at the next. Once it is moved by Far they stand otherwise.
    // And where the hand was once, after so many at most.
    const float LookAfter = 1, OnceMost = 4;

    /// <summary>A spot as it was asked for: on the skin, and in body space, with the seconds since.</summary>
    internal struct Mark {
        public SkinAnchor At;
        public Vector3 Goal;
        public float For;
    }

    static readonly Mark Nowhere = new() { Goal = new(float.PositiveInfinity) };

    readonly ArmRig rig;
    // The arm that leads: it goes over the skin in steps, as fast as the asked spot, and gives way at once. The held one is eased after it.
    ArmSolver lead;
    readonly ArmEase ease;
    Vector3 spot, outward; // where it is, in the common space
    SkinAnchor anchor, heldAt;
    PointLayout[] on = []; // the bodies it is an anchor on
    Mark asked;        // the asked spot, as of when it last moved over the skin
    bool dear;         // an arm was found there that didn't pay as long as it moves
    float nearest;     // the least distance to it so far
    int enough;        // body queries for the tries of this frame
    float waited, shy, shyFor, sided;
    int side, angle;   // the way it goes round an edge: which side, how many angles off
    int next;          // the next way to try, over frames
    bool stopped, onward; // onward: a step was made since the body last pushed it back
    bool calm;         // it was stopped, and nobody has moved the asked spot since
    // A little way back, where it stood before: the body can come in only so fast.
    (SkinAnchor Anchor, (ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand)? trail;
    ArmSolver scout;
    bool scouting;
    float off, went;   // seconds it has been off the asked spot without going toward it, and how far it went that way last time
    Vector3 goalWas;   // body space: the asked spot last time
    float rest;        // seconds since its last step
    float alone;       // seconds since anybody has moved the asked spot
    float pushed = float.PositiveInfinity; // seconds since the body last pushed the resting hand off its place
    bool rests, near;  // near: it lies where it was asked to
    bool backing;      // it is on its way back to where its palm can lie
    bool had;          // it has lain at the asked spot since that was last moved: what the body took away it may give back
    float look = LookAfter; // how long what was looked for in vain counts now
    Mark declined, refusedAt, settled; // where the scout found no arm, no search at all, and nothing better for a resting hand
    // The skin round a spot that can't be held, for the first hold and for a held hand that can't get there.
    readonly ArmPlaces places = new();
    int spent;         // the queries so far
    float sought;      // how far round the refused spot all is done with
    bool seeking;      // that is what the scout looks at
    bool settling;     // nothing is shown yet: any better arm will do

    /// <summary>
    /// Metres round a spot no arm can hold in which another is looked for, .05 to .6. When it grows after a refusal the
    /// search goes on where it ended.
    /// </summary>
    public float Reach { get; set => field = Math.Clamp(value, .05f, .6f); } = .05f;
    /// <summary>The arm being shown during a continuous stroke. A replacement must be able to slide from here.
    /// Leave empty for a new placement, or when the caller can take the hand off the skin.</summary>
    public ArmPose Following { get; set; }
    /// <summary>The arm as it is shown. It goes after the one that leads it, eased.</summary>
    public ArmSolver Solver { get; }
    /// <summary>The arm it goes after, and whether it is there.</summary>
    internal ArmSolver Leading => lead;
    internal bool Arrived => ease.There;
    /// <summary>In this call the hand was taken over to another arm. <see cref="Left"/> is the one it had.</summary>
    public bool Switched { get; private set; }
    public ArmPose Left { get; private set; }
    /// <summary>Where the hand is held and how the skin faces there, in the common space.</summary>
    public Vector3 Spot { get; private set; }
    public Vector3 Outward { get; private set; }
    /// <summary>The hand is held, but no arm reaches further toward the asked spot from here.</summary>
    public bool AtEdge => stopped && ease.Behind < .01f; // (else it is still on its way there)
    /// <summary>Body queries made by the last call.</summary>
    public int Queries { get; private set; }

    public ArmSlide(ArmRig rig) {
        lead = new(this.rig = rig);
        Solver = new(rig, false);
        ease = new(rig);
        scout = new(rig);
        Release();
    }

    /// <summary>The hand as it is held now, null unless it is.</summary>
    public ArmStart? Start => Solver.State == ArmState.Held ? new(on, heldAt, Solver, declined, settled, (asked, alone, rest)) : null;

    /// <summary>The held arm to be shown a little later, on the bodies as they are then. None unless it is held.</summary>
    /// <param name="frame">Of the last call.</param>
    public ArmLaid Laid(in ArmFrame frame) => Solver.State == ArmState.Held ? new(Solver.Pose, frame, heldAt, Spot, Outward) : default;

    /// <summary>
    /// Takes hold at once with an arm found by another slide. Where the body has come into it since, the hand gives way as any held one does.
    /// If nothing close by passes in this frame, all is as after <see cref="Release"/>. The spot asked for may be another than the held one, as in
    /// <see cref="Update"/>.
    /// </summary>
    public bool Begin(in ArmStart start, in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds) {
        Release();
        Queries = 0;
        Switched = false;
        // Dressed anew or somebody else: its samples are others.
        if (!Usable(frame, ask) || start.Of == null || !start.Of.AsSpan().SequenceEqual(skin.Layouts, null) || skin.Where(start.At) is not { } at) return false;
        lead.Begin(start.Arm, frame, ask with { Spot = at.At, Outward = at.Facing });
        Held(skin, at.At, at.Facing);
        (declined, settled) = (start.Declined, start.Settled); // what the other one has looked for in vain isn't looked for again
        (asked, alone, rest) = start.Left; // and one that rested rests on
        near = true;
        goalWas = frame.ToBody(ask.Spot);
        if (Try(frame, ask, skin, own, spot, outward, seconds, ArmSolver.RepairMost) || Yield(frame, ask, skin, own, seconds, goalWas)) {
            Show(skin);
            return true;
        }
        Release();
        return false;
    }

    static bool Usable(in ArmFrame frame, in ArmAsk ask) => frame.IsValid && ask.Outward.LengthSquared() > 1e-12f &&
        float.IsFinite(ask.Outward.LengthSquared() + ask.Spot.LengthSquared() + ask.Fingers.LengthSquared());

    /// <summary>Forget the spot. The next call searches anew.</summary>
    public void Release() {
        Following = default;
        lead.Release();
        Solver.Release();
        ease.Release();
        Rest();
        places.Forget();
        (spent, sought) = (0, 0);
        refusedAt = Nowhere;
        goalWas = new(float.NaN);
    }

    void Rest() {
        (waited, shy, sided, side, angle, next) = (0, 0, 0, 0, 0, 0);
        nearest = float.PositiveInfinity;
        stopped = onward = scouting = seeking = dear = false;
        shyFor = Shy / 2;
        trail = null;
        scout.Release();
        off = rest = alone = 0;
        pushed = float.PositiveInfinity;
        backing = rests = near = false;
        asked = declined = settled = Nowhere;
    }

    /// <summary>
    /// As <see cref="ArmSolver.Update"/>. The asked spot may be anywhere on the skin and may jump. The surface must be bound to
    /// this frame and to the same own parts.
    /// </summary>
    public ArmState Update(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds) {
        Queries = 0;
        Switched = false;
        // Not usable: as if it had never been asked.
        if (!Usable(frame, ask)) return ArmState.None;
        seconds = Math.Clamp(seconds, 0, .1f);
        bool held = lead.State == ArmState.Held;
        var way = lead.Fingers;
        var state = Lead(frame, ask, skin, own, seconds);
        if (state != ArmState.Held || !held || Switched) {
            Show(skin);
            return state;
        }
        // The way the limb turns a resting hand is no step to be eased: both go along with it.
        if (lead.Rests) Solver.Carry(way, lead.Fingers);
        var back = Quaternion.Conjugate(frame.Turn);
        var now = skin.Where(heldAt) ?? (Spot, Outward);
        bool goes = ease.Follow(Solver, lead, (frame.ToBody(now.At), Vector3.Transform(now.Facing, back)), (frame.ToBody(spot), Vector3.Transform(outward, back)), frame, skin, own, seconds, backing ? 0 : rest);
        // What little a resting arm can't be eased over is no other arm.
        if (!goes && !(lead.Rests && ArmFlow.Step(Solver.Pose, lead.Pose) < ArmEase.Small)) (Left, Switched) = (Solver.Pose, true);
        if (!goes || ease.There) Show(skin);
        else {
            Queries += Solver.Queries;
            (Spot, Outward) = (frame.ToWorld(ease.Spot.At), Vector3.Transform(ease.Spot.Outward, frame.Turn));
            heldAt = skin.Anchor(Spot, Outward);
        }
        return state;
    }

    /// <summary>
    /// On with the search for another arm where <see cref="Update"/> has left it, on the same frame: for a caller with time to spare. Nothing else moves.
    /// </summary>
    /// <returns>Whether it goes on still. When the hand was taken over to the arm it found, <see cref="Switched"/> says so.</returns>
    public bool Further(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own) {
        if (!scouting || lead.State != ArmState.Held || !Usable(frame, ask)) return false;
        if (Scout(frame, ask, skin, own, 0, frame.ToBody(ask.Spot), false)) Show(skin);
        return scouting;
    }

    /// <summary>
    /// A held hand as it would be a while later on the body as it is now: at the edge toward the asked spot, with the arm at ease. For one that isn't
    /// shown there yet, so that it doesn't change any more while it goes there. Nothing is eased.
    /// </summary>
    /// <param name="seconds">How much later at most. Once nothing moves and nothing is looked for it is done.</param>
    /// <param name="queries">About how many body queries it may make.</param>
    public ArmState Settle(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, int queries) {
        Queries = 0;
        if (lead.State != ArmState.Held || !Usable(frame, ask)) return Solver.State;
        var state = ArmState.Held;
        int still = 0; // a solver waits for a call or two before it tries another way
        settling = true;
        for (float at = 0; at < seconds && Queries < queries && state == ArmState.Held && !(at > RestFor && still > 3 && !scouting); at += SettleStep) {
            var was = lead.Pose;
            state = Lead(frame, ask, skin, own, SettleStep);
            still = Vector3.Distance(was.ElbowAt, lead.Pose.ElbowAt) + Vector3.Distance(was.WristAt, lead.Pose.WristAt) < Still ? still + 1 : 0;
        }
        settling = false;
        Show(skin);
        return state;
    }

    // Nothing to ease from: the held arm is the leading one.
    void Show(PointSurface skin) {
        ease.Release();
        Solver.As(lead);
        if (lead.State == ArmState.Held) (Spot, Outward, heldAt) = (spot, outward, anchor);
    }

    ArmState Lead(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds) {
        if (lead.State == ArmState.Held) {
            if (!settling) alone += seconds;
            pushed += seconds;
            // Once it has got as far as it does and has looked for what there is.
            rests = !settling && alone > RestAfter && rest > RestFor && (rests || !scouting && (near || stopped && (rest > EdgeFor || alone > EdgeMost)));
            // The hand lies still before that: at an edge it may take a while.
            // And it goes on to while another arm is looked for. Coming down it doesn't straighten its arm so far that it would have to go back.
            lead.Rest(!settling && alone > RestAfter && rest > RestFor && (lead.Rests || !scouting), seconds, Bent(ask, spot) * Eased);
        }
        var state = Leads(frame, ask, skin, own, seconds);
        if (state == ArmState.Held && !Switched) {
            int before = lead.Queries;
            lead.Rested(frame, skin, own, seconds);
            Queries += lead.Queries - before;
        }
        // The asked spot may lie a little over the skin or under it.
        var to = ask.Spot - spot;
        float over = Vector3.Dot(to, outward);
        near = state == ArmState.Held && MathF.Abs(over) < Ledge && (to - outward * over).Length() < Elsewhere;
        return state;
    }

    ArmState Leads(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds) {
        var goal = frame.ToBody(ask.Spot);
        if (lead.State != ArmState.Held) {
            var state = Take(frame, ask, skin, own, seconds, goal);
            // A refused spot that is looked at again stays refused until there is an arm.
            return state == ArmState.Searching && Since(skin, refusedAt, ask, goal) <= StepMost ? ArmState.Refused : state;
        }
        // Carried by the body since the last frame.
        if (skin.Where(anchor) is { } now) (spot, outward) = now;
        bool jumped = Vector3.Distance(goal, goalWas) > Jump && Vector3.Distance(ask.Spot, spot) > Jump;
        goalWas = goal;
        if (Scout(frame, ask, skin, own, seconds, goal, jumped)) return ArmState.Held;
        // While another arm is looked for right after a jump it stays: it won't need to go there on the skin.
        bool still = seeking && places.Asked && off == float.PositiveInfinity;
        if (!still && (Go(frame, ask, skin, own, seconds, goal) || Back(frame, ask, skin, own, seconds, goal))) return ArmState.Held;
        if (Try(frame, ask, skin, own, spot, outward, seconds, ArmSolver.RepairMost)) return ArmState.Held;
        // It has just been moved off its rest, where it lay deeper: no firmer yet.
        if (lead.Soften() && Try(frame, ask, skin, own, spot, outward, seconds, ArmSolver.RepairMost)) return ArmState.Held;
        if (Yield(frame, ask, skin, own, seconds, goal)) return ArmState.Held;
        // For what the caller sees it is the solver that lost it.
        var lost = lead.Update(frame, ask with { Spot = spot, Outward = outward }, skin, own, seconds);
        Queries += lead.Queries;
        return lost;
    }

    // The same time to look at any number of frames a second.
    static int PerFrame(int queries, float seconds) => (int)(queries * Math.Clamp(seconds * 60, .4f, 3));

    // The first hold: the asked spot, or the nearest one round it that an arm can hold.
    ArmState Take(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal) {
        goalWas = goal;
        int most = PerFrame(FirstQueries, seconds);
        if (Settled(skin, ref refusedAt, ask, goal, seconds)) {
            if (sought >= Reach) return ArmState.Refused;
            (spent, sought, refusedAt) = (0, 0, Nowhere); // on with it, further off
        } else if (sought > 0) {
            // Somewhere else, or the body has moved: then what had no arm may have one.
            if (refusedAt.For > LookAfter) places.Forget();
            (spent, sought) = (0, 0);
            lead.Release();
        }
        var state = Seek(lead, frame, ask, skin, own, seconds, Reach, most);
        if (state == ArmState.Held) return Held(skin, spot, outward);
        if (state == ArmState.Refused) (sought, refusedAt) = (Reach, Marked(skin, ask, goal));
        return state;
    }

    // Goes on looking for an arm at the asked spot and then round it, within so many metres. Held: there it is, at spot and outward.
    // Refused: there is none.
    ArmState Seek(ArmSolver by, in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, float within, int most) {
        // The asked spot has moved on, and what is looked at is no use any more. Till then it is looked at to the end: a mouse never waits.
        if (by.State == ArmState.Searching && !(skin.Where(places.At) is { } was && Vector3.Distance(was.At, ask.Spot) is var gone
            && gone <= MathF.Max(within, Off) && gone <= places.Away * 1.5f + Stray)) by.Release();
        if (by.State == ArmState.Searching && places.Asked) places.Follow(skin, ask);
        int used = 0;
        var state = ArmState.Searching;
        while (state == ArmState.Searching && used < most) {
            bool looks = by.State == ArmState.Searching;
            if (spent >= NearMost) (state, looks) = (ArmState.Refused, false);
            else if (by.State != ArmState.Searching) {
                used += PickQueries;
                if (!places.Next(skin, frame, ask, within)) state = ArmState.Refused;
                else {
                    int turns = -1;
                    // The asked spot is searched whatever the joints say: they miss a few at the very limit.
                    if (!places.Asked) {
                        used += JointQueries;
                        turns = skin.Where(places.At) is { } at ? by.Reachable(frame, ask with { Spot = at.At, Outward = at.Facing }, true) : 0;
                    }
                    if (turns == 0) places.Rule(skin);
                    else {
                        by.Release();
                        by.Turned = turns;
                        looks = true;
                    }
                }
            }
            if (!looks) continue;
            if (skin.Where(places.At) is not { } now) break;
            if (by == scout) by.From = Gliding ? Following : default;
            var found = by.Update(frame, ask with { Spot = now.At, Outward = now.Facing }, skin, own, seconds, Math.Max(most - used, 1));
            used += by.Queries;
            spent += by.Queries;
            if (found == ArmState.Searching) break; // on with it next frame
            // A held hand isn't taken to where it would only go back from.
            if (found == ArmState.Held && !(by == scout && by.Pose.Angles.Bend < Bent(ask, now.At))) (state, spot, outward) = (found, now.At, now.Facing);
            else {
                by.Release();
                places.Rule(skin);
            }
        }
        Queries += used;
        return state;
    }

    ArmState Held(PointSurface skin, Vector3 at, Vector3 outward) {
        (spent, sought) = (0, 0);
        refusedAt = Nowhere;
        (had, look) = (false, LookAfter);
        Rest();
        Stay(skin, at, outward);
        return ArmState.Held;
    }

    /// <summary>Whether a different arm, including a fingertip reach, can take over without breaking the stroke.
    /// A jump to a new target or an arm still being settled can take another way.</summary>
    public bool CanFollow(in ArmFrame frame, in ArmPose to, PointSurface skin, ReadOnlySpan<Part> own) {
        if (!Gliding) return true;
        bool clear = ArmFlow.Slides(rig, frame, Following, to, skin, own, out int queries);
        Queries += queries;
        return clear;
    }

    bool Gliding => Following.Reaches && !settling && !float.IsPositiveInfinity(off);

    // Looks for an arm at the asked spot while the hand is held elsewhere, or for one nearer to it. True when it was taken over to it.
    bool Scout(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal, bool jumped) {
        float away = Vector3.Distance(ask.Spot, spot);
        had |= away < Off;
        asked.For += seconds;
        if (jumped) off = float.PositiveInfinity;
        else if (away < Off) off = 0;
        else if (seeking || went < Closing * seconds) off += seconds;
        // Pausing a stroke leaves the hand where it is unless the gain is worth moving the arm.
        bool goes = off < float.PositiveInfinity && !settling && (Following.Reaches || !(asked.For > RestFor && Since(skin, asked, ask, goal) <= Elsewhere));
        rest += seconds;
        float nearer = rests ? RestNearer : Better;
        if (off >= OffFor && away > nearer && (!Settled(skin, ref declined, ask, goal, seconds, true, had) || dear && !goes)) {
            if (!seeking) {
                dear = false;
                scout.Release();
                spent = 0;
                // The body has moved since: what had no arm may have one.
                if (declined.For > LookAfter) places.Forget();
            }
            scouting = seeking = true;
            var was = (spot, outward);
            var found = Seek(scout, frame, ask, skin, own, seconds, MathF.Max(MathF.Min(Reach, away * (1 - BetterBy) - nearer), 0), PerFrame(away > Far ? FarQueries : ScoutQueries, seconds));
            if (found == ArmState.Held) {
                dear = goes && away - Vector3.Distance(ask.Spot, spot) <=
                    Pays * MathF.Max(Vector3.Distance(scout.Pose.ElbowAt, lead.Pose.ElbowAt), Vector3.Distance(scout.Pose.WristAt, lead.Pose.WristAt));
                if (!dear) {
                    Over(skin, spot, outward);
                    return true;
                }
                scout.Release();
            }
            (spot, outward) = was;
            if (found == ArmState.Searching) return false;
            scouting = seeking = false;
            Looked();
            declined = Marked(skin, ask, goal); // once that spot has moved on it is looked at at once: the hand is still behind
            return false;
        }
        if (seeking) {
            scout.Release();
            scouting = seeking = false;
        }
        // Nothing to look for there. But where it rests, or on the asked spot when that is near, another arm may hold it that lets
        // the palm down, gets there or is out of the body.
        // A resting one stays with less. But where the body pushed it off its spot and has let it be since, it lies as it was pushed.
        bool content = lead.Rests && !(had && away > RestThere && pushed > OnceMost && pushed < float.PositiveInfinity);
        float up = content ? lead.Amiss : Up(lead);
        (Vector3 At, Vector3 Outward)? place = null;
        if (rest > RestFor && (content ? up > RestGains : up + (away < Off ? away : 0) > Short)) {
            var at = (away < Off ? Laid(skin, ask.Spot, ask.Outward) : null) ?? (spot, outward);
            if (up + Vector3.Distance(at.At, spot) > Short
                && !Settled(skin, ref settled, ask with { Spot = at.At, Outward = at.Outward }, frame.ToBody(at.At), seconds)) place = at;
        }
        if (place is not { } there) {
            if (scouting) scout.Release();
            scouting = false;
            return false;
        }
        scouting = true;
        scout.From = Gliding ? Following : default;
        var state = scout.Update(frame, ask with { Spot = there.At, Outward = there.Outward }, skin, own, seconds, PerFrame(ScoutQueries, seconds));
        Queries += scout.Queries;
        if (state == ArmState.Searching) return false;
        float gain = lead.Pose.Setting.Lift - scout.Pose.Setting.Lift + Deep(lead) - Deep(scout) + Vector3.Distance(there.At, spot);
        if (state != ArmState.Held || gain <= (content ? RestGains : Gains) + (settling ? 0 : Swings * Vector3.Distance(scout.Pose.ElbowAt, lead.Pose.ElbowAt))) {
            scout.Release();
            scouting = false;
            Looked();
            settled = Marked(skin, ask with { Spot = there.At, Outward = there.Outward }, frame.ToBody(there.At));
            return false;
        }
        var kept = declined;
        Over(skin, there.At, there.Outward);
        declined = kept;
        return true;
    }

    // The scout's arm is the one that is held from now on.
    void Over(PointSurface skin, Vector3 to, Vector3 outward) {
        Left = Solver.Pose;
        Switched = true;
        (lead, scout) = (scout, lead);
        var kept = (asked, alone);
        Rest();
        (asked, alone) = kept; // nobody has moved it
        Looked();
        Stay(skin, to, outward);
    }

    // Another arm was looked for: the next time not so soon, as long as nobody moves the asked spot.
    void Looked() => look = MathF.Min(look * 2, MathF.Max(look, ShyMost));

    // How far a hand is from lying as well as it could: the palm off the skin, and the arm in the body.
    static float Up(ArmSolver of) => of.Pose.Setting.Lift + Deep(of);
    static float Deep(ArmSolver of) => MathF.Max(-of.Room, 0);

    static Mark Marked(PointSurface skin, in ArmAsk ask, Vector3 goal) => new() { At = skin.Anchor(ask.Spot, ask.Outward), Goal = goal };

    // How far the asked spot has moved over the skin since it was marked. The body's own moves don't count, unless it was off the skin.
    static float Since(PointSurface skin, in Mark from, in ArmAsk ask, Vector3 goal) =>
        skin.Where(from.At) is { } was ? Vector3.Distance(was.At, ask.Spot) : Vector3.Distance(from.Goal, goal);

    // No arm was found there, and nothing has changed that could give one: neither the spot nor how the body holds it. A held hand looks again for all that,
    // by and by, once the body has stirred: near the end of its reach a millimetre decides. And sooner where it was once: then something else of the body
    // came in, and may be gone.
    bool Settled(PointSurface skin, ref Mark mark, in ArmAsk ask, Vector3 goal, float seconds, bool held = false, bool once = false) {
        mark.For += seconds;
        float moved = Vector3.Distance(mark.Goal, goal);
        return Since(skin, mark, ask, goal) <= StepMost && !(mark.For > (moved > Far && !rests ? LookAfter : moved > Off ? look : once ? rests ? look : MathF.Min(look, OnceMost) : held && moved > Still ? look : float.PositiveInfinity));
    }

    // Toward the asked spot. False when no step was made.
    bool Go(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal) {
        float left = Vector3.Distance(ask.Spot, spot);
        went = 0;
        shy -= seconds;
        waited += seconds;
        if ((sided += seconds) > SideFor) side = 0;
        // In a crease the body alone moves two spots against each other a little: that wakes no resting hand.
        if (Since(skin, asked, ask, goal) > Elsewhere + (alone > RestAfter ? .1f * Vector3.Distance(asked.Goal, goal) : 0)) {
            asked = Marked(skin, ask, goal);
            (alone, pushed, rests) = (0, float.PositiveInfinity, false);
            lead.Rest(false, 0, 0);
            nearest = float.PositiveInfinity;
            // The round of ways it is in goes on: a mouse that moves on every frame would keep it at the first few.
            if (stopped) next = 0;
            stopped = calm = had = false;
            (shy, shyFor, look) = (0, Shy / 2, LookAfter);
        }
        if (rests && (left < RestThere || waited < MathF.Max(RestAgain, look))) return false;
        if (stopped) {
            if (waited < Again || shy > 0) return false;
            if (left > nearest + Carried) nearest = float.PositiveInfinity;
        }
        float way = MathF.Min(MathF.Min((calm ? CalmSpeed : SpeedMost) * seconds, left), AheadMost - ease.Behind);
        if (left < There || way < There * .1f) return false;
        // Looking for another arm must not take away the step that would keep this one moving.
        enough = (Gliding ? Queries : 0) + (int)(FrameQueries * MathF.Max(1, seconds * 60));
        int steps = Math.Clamp((int)MathF.Ceiling(way / StepMost), 1, Math.Max(2, (int)MathF.Round(StepsMost * seconds)));
        float length = MathF.Min(way / steps, StepMost);
        bool moved = false;
        // What a resting hand presses in more is no reach: it goes on only where a moving one could.
        float soft = lead.Soft;
        lead.Soft = MathF.Min(soft, alone > RestAfter ? 0 : soft);
        for (int i = 0; i < steps; i++) {
            var elbow = lead.Pose.ElbowAt;
            if (!Step(frame, ask, skin, own, length, seconds / steps)) break;
            moved = true;
            if (stopped || Vector3.Distance(elbow, lead.Pose.ElbowAt) > ElbowMost) break;
        }
        if (!moved) lead.Soft = soft;
        return moved;
    }

    // One step, straight or as little off it as an arm can follow.
    bool Step(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float length, float seconds) {
        var to = ask.Spot - spot;
        to -= outward * Vector3.Dot(to, outward);
        float flat = to.Length();
        nearest = MathF.Min(nearest, Vector3.Distance(ask.Spot, spot));
        var before = (anchor, lead.Stand);
        if (flat <= There) {
            // There, though the asked spot may be a little over the skin. Far over it, it's on another side: no nearer than this.
            (stopped, next, waited) = (Vector3.Distance(ask.Spot, spot) > Ledge, 0, 0);
            return false;
        }
        to /= flat;
        length = MathF.Min(length, flat);
        for (; next < 2 * Angles + 1; next++) {
            if (Queries > enough - LeastQueries) return false; // on with it next frame
            float off = Angled(next);
            if (float.IsNaN(off)) continue;
            var along = Vector3.Transform(to, Quaternion.CreateFromAxisAngle(outward, off * Angle * ArmRig.Degree));
            // As if it slid along a wall: the more it goes aside, the slower.
            float reach = length * MathF.Cos(off * Angle * ArmRig.Degree);
            if (Laid(skin, spot + along * reach, outward) is not { } there) continue;
            float gone = Vector3.Distance(there.At, spot);
            // Not over a wide gap or round a corner, and always nearer: it can't go round in circles.
            if (gone > reach + Ledge || Vector3.Dot(there.Outward, outward) < .7f || !(Vector3.Distance(ask.Spot, there.At) < nearest - Gain * reach / StepMost)) continue;
            if (!Try(frame, ask, skin, own, there.At, there.Outward, seconds, Math.Min(off == 0 ? ArmSolver.RepairMost : TryQueries, enough - Queries), true, Bent(ask, there.At))) continue;
            if (trail is not { } last || skin.Where(last.Anchor) is not { } was || Vector3.Distance(was.At, there.At) > 2 * StepMost) trail = before;
            went += Vector3.Dot(there.At - spot, to);
            Stay(skin, there.At, there.Outward);
            angle = Math.Abs((int)off);
            if (angle > 0) (side, sided) = (Math.Sign(off), 0);
            next = 0;
            rest = 0;
            stopped = false;
            onward = true;
            return true;
        }
        (stopped, calm, next, waited, angle) = (true, true, 0, 0, 0);
        return false;
    }

    // The ways in the order they are tried. Along an edge: a little straighter than the last step, as that, then further
    // off, and never to the other side: it would go back and forth. Else straight and then to both sides in turn.
    float Angled(int n) {
        if (side == 0) return n == 0 ? 0 : (n + 1) / 2 * (n % 2 == 1 ? 1 : -1);
        int off = Math.Max(angle - 1, 0) + n;
        return off <= Angles ? off * side : float.NaN;
    }

    // The body moved into the held arm. Back as it stood a little earlier, else the nearest spot around that still holds.
    bool Yield(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal) {
        if (trail is { } last && skin.Where(last.Anchor) is { } back) {
            var now = lead.Stand;
            lead.Stand = last.Stand;
            if (Try(frame, ask, skin, own, back.At, back.Facing, seconds, ArmSolver.RepairMost)) {
                Stay(skin, back.At, back.Facing);
                Shun(skin, ask, goal);
                return true;
            }
            lead.Stand = now;
        }
        var from = spot - ask.Spot;
        from -= outward * Vector3.Dot(from, outward);
        if (from.LengthSquared() < 1e-8f) from = frame.ToWorld(default) - spot; // toward the shoulder
        from -= outward * Vector3.Dot(from, outward);
        if (from.LengthSquared() < 1e-8f) return false;
        from = Vector3.Normalize(from);
        // A short look at each of them first: mostly one of them holds almost as it is.
        for (int n = 0; n < 32; n++) {
            if (Queries >= YieldQueries) return false;
            int i = n % 8, ring = n / 8 % 2 + 1;
            var along = Vector3.Transform(from, Quaternion.CreateFromAxisAngle(outward, (i + 1) / 2 * (i % 2 == 1 ? 45 : -45) * ArmRig.Degree));
            if (Laid(skin, spot + along * (ring * StepMost), outward) is not { } there || Vector3.Distance(there.At, spot) > ring * StepMost * 1.6f) continue;
            if (!Try(frame, ask, skin, own, there.At, there.Outward, seconds, n < 16 ? LookQueries : ArmSolver.RepairMost)) continue;
            Stay(skin, there.At, there.Outward);
            Shun(skin, ask, goal);
            return true;
        }
        return false;
    }

    // The bend an arm keeps with its hand there.
    static float Bent(in ArmAsk ask, Vector3 at) => Slack * Math.Clamp((Vector3.Distance(ask.Spot, at) - SlackFrom) / (SlackTo - SlackFrom), 0, 1);

    // A resting palm that the body has left in the air, or an arm that it has pulled straight: over the skin back to where the hand lies at ease,
    // toward the shoulder, as that is the least way.
    bool Back(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal) {
        bool was = backing;
        backing = false;
        float bend = lead.Pose.Angles.Bend;
        if (bend >= Bent(ask, spot) * (was ? Eased : Tight) && (lead.Hung <= (was ? Hangs / 2 : Hangs) || rest <= RestFor || scouting)) return false;
        var to = frame.ToWorld(lead.Pose.ShoulderAt) - spot;
        float over = Vector3.Dot(to, outward);
        to -= outward * over;
        // Straight under the shoulder it would go far for little.
        if (to.Length() * BackWorth < over || to.LengthSquared() < 1e-6f) return false;
        float way = MathF.Min(BackSpeed, 2 * MathF.Tan(bend / 2 * ArmRig.Degree) * ElbowSpeed) * seconds;
        int steps = Math.Max(1, (int)MathF.Ceiling(way / StepMost));
        to = Vector3.Normalize(to) * (way / steps);
        for (int i = 0; i < steps; i++) {
            if (Laid(skin, spot + to, outward) is not { } there || Vector3.Distance(there.At, spot) > StepMost + Ledge || Vector3.Dot(there.Outward, outward) < .7f ||
                !Try(frame, ask, skin, own, there.At, there.Outward, seconds / steps, TryQueries, true)) break;
            Stay(skin, there.At, there.Outward);
            backing = true;
        }
        if (!backing) return false;
        Shun(skin, ask, goal);
        declined = Marked(skin, ask, goal); // the arm it had there is known
        return true;
    }

    // Not straight back to where it just had to go from.
    void Shun(PointSurface skin, in ArmAsk ask, Vector3 goal) {
        // What an emote takes away at every turn it gives back at every turn. The hand stays where it was pushed to, longer every time.
        if (rests) {
            if (pushed > OnceMost / 2) look = Math.Clamp(look * 2, OnceMost, RestMost);
            declined = Marked(skin, ask, goal);
            pushed = 0;
        }
        (waited, angle, next, trail) = (0, 0, 0, null);
        asked = Marked(skin, ask, goal);
        nearest = float.PositiveInfinity; // it counts from where it is now
        if (onward || shyFor < Shy) shyFor = MathF.Min(shyFor * 2, ShyMost); // not for every push of the same one
        onward = false;
        stopped = calm = true;
        shy = shyFor;
    }

    bool Try(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, Vector3 at, Vector3 outward, float seconds, int repair, bool further = false, float bend = 0) {
        bool held = lead.Try(frame, ask with { Spot = at, Outward = outward }, skin, own, seconds, repair, further, bend);
        Queries += lead.Queries;
        return held;
    }

    void Stay(PointSurface skin, Vector3 at, Vector3 outward) {
        (spot, this.outward) = (at, outward);
        (anchor, on) = (skin.Anchor(at, outward), skin.Layouts);
    }

    // On the smoothed skin nearest to a point, with the way a palm lies there.
    internal static (Vector3 At, Vector3 Outward)? Laid(PointSurface skin, Vector3 at, Vector3 facing) {
        for (int i = 0; i < 2; i++) {
            if (skin.Skin(at, facing, .008f) is not { } near) return null;
            at -= near.Facing * Vector3.Dot(at - near.At, near.Facing);
        }
        return skin.Skin(at, facing, .02f) is { } wide ? (at, wide.Facing) : null;
    }
}
