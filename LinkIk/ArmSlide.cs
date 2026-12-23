using System.Numerics;

namespace LinkIk;

/// <summary>
/// Where and how an <see cref="ArmSlide"/> holds its hand, for another one to take hold the same way: over the same bodies in the same order, a
/// little later and with a surface of its own. A plain value, for any thread.
/// </summary>
public readonly struct ArmStart {
    internal readonly PointLayout[]? Of; // the bodies the spot is on
    internal readonly SkinAnchor At;
    internal readonly ((ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand, Vector3 Rooms, float Give, int Reaching, ArmPose Pose) Arm;
    internal readonly ArmSlide.Mark Declined, Settled; // the asked spot, when no arm was found there, and where there was no better one

    internal ArmStart(PointLayout[] of, in SkinAnchor at, ArmSolver solver, in ArmSlide.Mark declined, in ArmSlide.Mark settled) =>
        (Of, At, Arm, Declined, Settled) = (of, at, solver.Taken, declined, settled);
}

/// <summary>
/// A hand that is dragged over the body. It stays on the skin and goes toward the asked spot as far as an arm can
/// follow: straight, along the edge of what can be held, or not at all until the asked spot is somewhere else.
/// A step that no arm can make is taken back as if it had never been tried, so the hand never lets go over it.
/// Where it stands off the asked spot, or that has jumped, a second solver looks for an arm there: the hand then goes over to it,
/// by an <see cref="ArmWay"/> of the caller's. A spot to begin with that no arm can hold is given up for the nearest one that can be.
/// One instance per hand. Allocates only when created.
/// </summary>
public sealed class ArmSlide {
    const float StepMost = .005f;    // metres a step
    const int StepsMost = 2;         // a frame
    const float SpeedMost = .8f;     // metres a second
    const float Pull = 14, Ease = 25; // a second: how fast what is left is made up, and how fast that speed is taken up
    const float There = .0005f;      // metres: arrived
    const float Gain = .0003f;       // metres nearer a step has to bring it
    const float Elsewhere = .003f;   // metres the asked spot has to move for a stopped hand to try again at once
    const float Again = .25f;        // seconds until it does anyway
    const float Shy = 2, ShyMost = 16; // seconds it keeps from the edge that just came toward it, twice as long every time it does
    const float Carried = .01f;      // metres the body has to take a stopped hand further off for it to count from there again
    const float SideFor = 1;         // seconds after a step to one side in which it does not try the other
    const float ElbowMost = .012f;   // metres the elbow may have moved in a frame's first step for there to be a second
    const float Angle = 15;          // degrees between two ways that are tried
    const int Angles = 5;            // so many of them to a side
    const int TryQueries = 60;       // body queries an arm may look for room with on a step to the side
    const int FrameQueries = 120;    // and all tries of a frame, one after the other: what is left of them goes on in the next
    const int LeastQueries = 30;     // with fewer left a try isn't begun: it would only be cut off
    const int LookQueries = 30;      // for a short look at a spot
    const int YieldQueries = 2000;   // for a hold that is about to be lost, which is rare
    const float Ledge = .008f;       // metres a step may go over the edge of a cuff or a plate
    const float Jump = .12f;         // metres the asked spot jumps in a frame to be a new one
    const float Off = .02f, OffFor = .15f; // metres and seconds the hand is off the asked spot before another arm is looked for
    const float Closing = .1f;       // metres a second it has to go toward it for that time not to count
    const int ScoutQueries = 100;    // a frame for that other arm
    // Metres a resting hand is off the asked spot, its lift and the way there together, for another arm to be looked for, metres
    // that one has to gain, and seconds it has to rest.
    const float Short = .008f, Gains = .004f, RestFor = .3f;
    const float Ring = .01f;         // metres a step over the skin round a spot that can't be held
    const int Ways = 12;             // from there
    static ReadOnlySpan<int> Rings => [1, 2, 3, 4, 5, 7, 10, 15]; // at so many steps a place is tried. Further off a few do: the hand slides nearer from there
    const int NearRings = 5;         // those within the least Reach
    const int NearQueries = 400, NearMost = 40000; // for all of that a frame, and in all
    const float LookAfter = 1;       // seconds after which a spot without an arm is looked at again, once the body has moved it by Off

    /// <summary>A spot as it was asked for: on the skin, and in body space, with the seconds since.</summary>
    internal struct Mark {
        public SkinAnchor At;
        public Vector3 Goal;
        public float For;
    }

    static readonly Mark Nowhere = new() { Goal = new(float.PositiveInfinity) };

    readonly ArmRig rig;
    SkinAnchor anchor;
    PointLayout[] on = []; // the bodies it is an anchor on
    Mark asked;        // the asked spot, as of when it last moved over the skin
    float nearest;     // the least distance to it so far
    float speed, waited, shy, shyFor, sided;
    int side, angle;   // the way it goes round an edge: which side, how many angles off
    int next;          // the next way to try, over frames
    bool stopped, onward; // onward: a step was made since the body last pushed it back
    // A little way back, where it stood before: the body can come in only so fast.
    (SkinAnchor Anchor, (ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand)? trail;
    ArmSolver scout;
    bool scouting;
    float off, went;   // seconds it has been off the asked spot without going toward it, and how far it went that way last time
    Vector3 goalWas;   // body space: the asked spot last time
    float rest;        // seconds since its last step
    Mark declined, refusedAt, settled; // where the scout found no arm, no search at all, and nothing better for a resting hand
    // The skin round a spot that can't be held.
    int near, spent;   // the next place, none when negative; the queries so far
    int ruled;         // how many places round the refused spot are done with
    Mark nearOf;       // the spot they are round
    SkinAnchor nearAt;

    /// <summary>
    /// Metres round a spot no arm can hold in which another is looked for, .05 to .15 over the skin. When it grows after a refusal the
    /// search goes on where it ended.
    /// </summary>
    public float Reach { get; set => field = Math.Clamp(value, .05f, .15f); } = .05f;
    int Places {
        get {
            int rings = NearRings;
            while (rings < Rings.Length && Rings[rings] * Ring < Reach + 1e-4f) rings++;
            return rings * Ways;
        }
    }

    /// <summary>The solver that holds the hand. Not always the same one.</summary>
    public ArmSolver Solver { get; private set; }
    /// <summary>In this call the hand was taken over to another arm. <see cref="Left"/> is the one it had.</summary>
    public bool Switched { get; private set; }
    public ArmPose Left { get; private set; }
    /// <summary>Where the hand is held and how the skin faces there, in the common space.</summary>
    public Vector3 Spot { get; private set; }
    public Vector3 Outward { get; private set; }
    /// <summary>The hand is held, but no arm reaches further toward the asked spot from here.</summary>
    public bool AtEdge => stopped;
    /// <summary>Body queries made by the last call.</summary>
    public int Queries { get; private set; }

    public ArmSlide(ArmRig rig) {
        Solver = new(this.rig = rig);
        scout = new(rig);
        Release();
    }

    /// <summary>The hand as it is held now, null unless it is.</summary>
    public ArmStart? Start => Solver.State == ArmState.Held ? new(on, anchor, Solver, declined, settled) : null;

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
        Solver.Begin(start.Arm, frame, ask with { Spot = at.At, Outward = at.Facing });
        Held(skin, at.At, at.Facing);
        (declined, settled) = (start.Declined, start.Settled); // what the other one has looked for in vain isn't looked for again
        goalWas = frame.ToBody(ask.Spot);
        if (Try(frame, ask, skin, own, Spot, Outward, seconds, ArmSolver.RepairMost) || Yield(frame, ask, skin, own, seconds, goalWas)) return true;
        Release();
        return false;
    }

    static bool Usable(in ArmFrame frame, in ArmAsk ask) => frame.IsValid && ask.Outward.LengthSquared() > 1e-12f &&
        float.IsFinite(ask.Outward.LengthSquared() + ask.Spot.LengthSquared() + ask.Fingers.LengthSquared());

    /// <summary>Forget the spot. The next call searches anew.</summary>
    public void Release() {
        Solver.Release();
        Rest();
        near = -1;
        refusedAt = Nowhere;
        goalWas = new(float.NaN);
    }

    void Rest() {
        (speed, waited, shy, sided, side, angle, next) = (0, 0, 0, 0, 0, 0, 0);
        nearest = float.PositiveInfinity;
        stopped = onward = scouting = false;
        shyFor = Shy / 2;
        trail = null;
        scout.Release();
        off = rest = 0;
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
        var goal = frame.ToBody(ask.Spot);
        if (Solver.State != ArmState.Held) {
            var state = Take(frame, ask, skin, own, seconds, goal);
            // A refused spot that is looked at again stays refused until there is an arm.
            return state == ArmState.Searching && Since(skin, refusedAt, ask, goal) <= StepMost ? ArmState.Refused : state;
        }
        // Carried by the body since the last frame.
        if (skin.Where(anchor) is { } now) (Spot, Outward) = now;
        bool jumped = Vector3.Distance(goal, goalWas) > Jump && Vector3.Distance(ask.Spot, Spot) > Jump;
        goalWas = goal;
        if (Scout(frame, ask, skin, own, seconds, goal, jumped)) return ArmState.Held;
        // While another arm is looked for right after a jump it stays: it won't need to go there on the skin.
        bool still = scouting && off == float.PositiveInfinity;
        if (!still && Go(frame, ask, skin, own, seconds, goal)) return ArmState.Held;
        if (Try(frame, ask, skin, own, Spot, Outward, seconds, ArmSolver.RepairMost)) return ArmState.Held;
        if (Yield(frame, ask, skin, own, seconds, goal)) return ArmState.Held;
        // For what the caller sees it is the solver that lost it.
        var lost = Solver.Update(frame, ask with { Spot = Spot, Outward = Outward }, skin, own, seconds);
        Queries += Solver.Queries;
        return lost;
    }

    // The first hold: the asked spot, or the nearest one round it that an arm can hold.
    ArmState Take(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal) {
        goalWas = goal;
        // However the body sways: each place is searched where it is now.
        if (near >= 0 && (Since(skin, nearOf, ask, goal) > Off || Vector3.Distance(nearOf.Goal, goal) > Jump)) {
            near = -1;
            Solver.Release();
        }
        if (near < 0) {
            if (Settled(skin, ref refusedAt, ask, goal, seconds)) {
                if (ruled >= Places) return ArmState.Refused;
                (near, spent, nearOf, refusedAt) = (ruled, 0, Marked(skin, ask, goal), Nowhere);
                Solver.Release();
                return ArmState.Searching;
            }
            var there = Laid(skin, ask.Spot, ask.Outward) is { } spot ? ask with { Spot = spot.At, Outward = spot.Outward } : ask;
            var state = Solver.Update(frame, there, skin, own, seconds);
            Queries = Solver.Queries;
            if (state == ArmState.Held) return Held(skin, there.Spot, there.Outward);
            if (state != ArmState.Refused) return state;
            (near, spent, nearOf) = (0, 0, Marked(skin, ask, goal));
            Solver.Release();
        }
        // Each is searched like a spot of its own, but not those the joints rule out.
        int places = Places;
        // With further ones among them, only the turns of the hand that the joints allow are searched: with all, one in twenty waits half as long again.
        // Not with the least Reach, where now and then another place would come of it than before.
        bool all = places > NearRings * Ways;
        while (near < places && spent < NearMost) {
            if (Solver.State != ArmState.Searching) {
                var place = Round(skin, ask, near);
                int turns = 0;
                if (place is not { } at || (turns = Solver.Reachable(frame, ask with { Spot = at.At, Outward = at.Outward }, all)) == 0) {
                    near++;
                    Queries += place == null ? 20 : 90; // the time it took, as queries
                    if (Queries >= NearQueries) return ArmState.Searching;
                    continue;
                }
                nearAt = skin.Anchor(at.At, at.Outward);
                if (all) {
                    Solver.Turned = turns;
                    Queries += 90;
                }
            }
            if (skin.Where(nearAt) is not { } now) return ArmState.Searching;
            var state = Solver.Update(frame, ask with { Spot = now.At, Outward = now.Facing }, skin, own, seconds, NearQueries - Queries);
            Queries += Solver.Queries;
            spent += Solver.Queries;
            if (state == ArmState.Held) return Held(skin, now.At, now.Facing);
            if (state != ArmState.Refused) return ArmState.Searching;
            near++;
            Solver.Release();
            if (Queries >= NearQueries) return ArmState.Searching;
        }
        (near, ruled, Solver.Turned) = (-1, places, -1);
        refusedAt = Marked(skin, ask, goal);
        return ArmState.Refused;
    }

    ArmState Held(PointSurface skin, Vector3 at, Vector3 outward) {
        near = -1;
        refusedAt = Nowhere;
        Rest();
        Stay(skin, at, outward);
        return ArmState.Held;
    }

    // A place on the skin round the asked spot, walked to over the skin.
    static (Vector3 At, Vector3 Outward)? Round(PointSurface skin, in ArmAsk ask, int place) {
        if (Laid(skin, ask.Spot, ask.Outward) is not { } at) return null;
        var way = Vector3.Transform(Vector3.Normalize(Vector3.Cross(at.Outward, MathF.Abs(at.Outward.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ)),
            Quaternion.CreateFromAxisAngle(at.Outward, place % Ways * MathF.Tau / Ways));
        for (int i = 0; i < Rings[place / Ways]; i++) {
            way -= at.Outward * Vector3.Dot(way, at.Outward);
            if (way.LengthSquared() < 1e-6f || Laid(skin, at.At + Vector3.Normalize(way) * Ring, at.Outward) is not { } next || Vector3.Distance(next.At, at.At) > Ring * 1.6f) return null;
            at = next;
        }
        return at;
    }

    // Looks for an arm at the asked spot itself while the hand is held elsewhere. True when it was taken over to it.
    bool Scout(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal, bool jumped) {
        float away = Vector3.Distance(ask.Spot, Spot);
        if (jumped) off = float.PositiveInfinity;
        else if (away < Off) off = 0;
        else if (scouting || went < Closing * seconds) off += seconds;
        rest += seconds;
        bool here = false;
        (Vector3 At, Vector3 Outward)? place = null;
        if (off < OffFor || Settled(skin, ref declined, ask, goal, seconds)) {
            // Nothing to look for there. But where it rests, or on the asked spot when that is near, another arm may hold it that lets
            // the palm down or gets there.
            float lift = Solver.Pose.Setting.Lift;
            if (rest > RestFor && lift + (away < Off ? away : 0) > Short) {
                var at = (away < Off ? Laid(skin, ask.Spot, ask.Outward) : null) ?? (Spot, Outward);
                here = lift + Vector3.Distance(at.At, Spot) > Short
                    && !Settled(skin, ref settled, ask with { Spot = at.At, Outward = at.Outward }, frame.ToBody(at.At), seconds);
                place = at;
            }
            if (!here) {
                if (scouting) scout.Release();
                scouting = false;
                return false;
            }
        }
        scouting = true;
        if ((here ? place : Laid(skin, ask.Spot, ask.Outward)) is not { } there) {
            scouting = false; // no skin to lie on
            off = 0;
            return false;
        }
        var state = scout.Update(frame, ask with { Spot = there.At, Outward = there.Outward }, skin, own, seconds, ScoutQueries);
        Queries += scout.Queries;
        if (state == ArmState.Searching) return false;
        if (here && !(state == ArmState.Held && scout.Pose.Setting.Lift < Solver.Pose.Setting.Lift + Vector3.Distance(there.At, Spot) - Gains)) {
            scout.Release();
            scouting = false;
            settled = Marked(skin, ask with { Spot = there.At, Outward = there.Outward }, frame.ToBody(there.At));
            return false;
        }
        if (state != ArmState.Held) {
            scouting = false;
            off = 0;
            declined = Marked(skin, ask, goal);
            return false;
        }
        Left = Solver.Pose;
        Switched = true;
        (Solver, scout) = (scout, Solver);
        var was = declined;
        Rest();
        if (here) declined = was;
        Stay(skin, there.At, there.Outward);
        return true;
    }

    static Mark Marked(PointSurface skin, in ArmAsk ask, Vector3 goal) => new() { At = skin.Anchor(ask.Spot, ask.Outward), Goal = goal };

    // How far the asked spot has moved over the skin since it was marked. The body's own moves don't count, unless it was off the skin.
    static float Since(PointSurface skin, in Mark from, in ArmAsk ask, Vector3 goal) =>
        skin.Where(from.At) is { } was ? Vector3.Distance(was.At, ask.Spot) : Vector3.Distance(from.Goal, goal);

    // No arm was found there, and nothing has changed that could give one: neither the spot nor how the body holds it.
    static bool Settled(PointSurface skin, ref Mark mark, in ArmAsk ask, Vector3 goal, float seconds) {
        mark.For += seconds;
        return Since(skin, mark, ask, goal) <= StepMost && !(mark.For > LookAfter && Vector3.Distance(mark.Goal, goal) > Off);
    }

    // Toward the asked spot. False when no step was made.
    bool Go(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, Vector3 goal) {
        float left = Vector3.Distance(ask.Spot, Spot);
        went = 0;
        shy -= seconds;
        waited += seconds;
        if ((sided += seconds) > SideFor) side = 0;
        if (Since(skin, asked, ask, goal) > Elsewhere) {
            asked = Marked(skin, ask, goal);
            nearest = float.PositiveInfinity;
            // The round of ways it is in goes on: a mouse that moves on every frame would keep it at the first few.
            if (stopped) next = 0;
            stopped = false;
            (shy, shyFor) = (0, Shy / 2);
        }
        if (stopped) {
            if (waited < Again || shy > 0) return false;
            if (left > nearest + Carried) nearest = float.PositiveInfinity;
        }
        speed += (MathF.Min(left * Pull, SpeedMost) - speed) * (1 - MathF.Exp(-Ease * seconds));
        float way = MathF.Min(speed * seconds, left);
        if (left < There || way < There * .1f) return false;
        int steps = Math.Clamp((int)MathF.Ceiling(way / StepMost), 1, StepsMost);
        float length = MathF.Min(way / steps, StepMost);
        bool moved = false;
        for (int i = 0; i < steps; i++) {
            var elbow = Solver.Pose.ElbowAt;
            if (!Step(frame, ask, skin, own, length, seconds / steps)) break;
            moved = true;
            if (stopped || Vector3.Distance(elbow, Solver.Pose.ElbowAt) > ElbowMost) break;
        }
        return moved;
    }

    // One step, straight or as little off it as an arm can follow.
    bool Step(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float length, float seconds) {
        var to = ask.Spot - Spot;
        to -= Outward * Vector3.Dot(to, Outward);
        float flat = to.Length();
        nearest = MathF.Min(nearest, Vector3.Distance(ask.Spot, Spot));
        var before = (anchor, Solver.Stand);
        if (flat <= There) {
            // There, though the asked spot may be a little over the skin. Far over it, it's on another side: no nearer than this.
            (stopped, next, waited, speed) = (Vector3.Distance(ask.Spot, Spot) > Ledge, 0, 0, 0);
            return false;
        }
        to /= flat;
        length = MathF.Min(length, flat);
        for (; next < 2 * Angles + 1; next++) {
            if (Queries > FrameQueries - LeastQueries) return false; // on with it next frame
            float off = Angled(next);
            if (float.IsNaN(off)) continue;
            var along = Vector3.Transform(to, Quaternion.CreateFromAxisAngle(Outward, off * Angle * ArmRig.Degree));
            // As if it slid along a wall: the more it goes aside, the slower.
            float reach = length * MathF.Cos(off * Angle * ArmRig.Degree);
            if (Laid(skin, Spot + along * reach, Outward) is not { } there) continue;
            float gone = Vector3.Distance(there.At, Spot);
            // Not over a wide gap or round a corner, and always nearer: it can't go round in circles.
            if (gone > reach + Ledge || Vector3.Dot(there.Outward, Outward) < .7f || !(Vector3.Distance(ask.Spot, there.At) < nearest - Gain * reach / StepMost)) continue;
            if (!Try(frame, ask, skin, own, there.At, there.Outward, seconds, Math.Min(off == 0 ? ArmSolver.RepairMost : TryQueries, FrameQueries - Queries))) continue;
            if (trail is not { } last || skin.Where(last.Anchor) is not { } was || Vector3.Distance(was.At, there.At) > 2 * StepMost) trail = before;
            went += Vector3.Dot(there.At - Spot, to);
            Stay(skin, there.At, there.Outward);
            angle = Math.Abs((int)off);
            if (angle > 0) (side, sided) = (Math.Sign(off), 0);
            next = 0;
            rest = 0;
            stopped = false;
            onward = true;
            return true;
        }
        (stopped, next, waited, speed, angle) = (true, 0, 0, 0, 0);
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
            var now = Solver.Stand;
            Solver.Stand = last.Stand;
            if (Try(frame, ask, skin, own, back.At, back.Facing, seconds, ArmSolver.RepairMost)) {
                Stay(skin, back.At, back.Facing);
                Shun(skin, ask, goal);
                return true;
            }
            Solver.Stand = now;
        }
        var from = Spot - ask.Spot;
        from -= Outward * Vector3.Dot(from, Outward);
        if (from.LengthSquared() < 1e-8f) from = frame.ToWorld(default) - Spot; // toward the shoulder
        from -= Outward * Vector3.Dot(from, Outward);
        if (from.LengthSquared() < 1e-8f) return false;
        from = Vector3.Normalize(from);
        // A short look at each of them first: mostly one of them holds almost as it is.
        for (int n = 0; n < 32; n++) {
            if (Queries >= YieldQueries) return false;
            int i = n % 8, ring = n / 8 % 2 + 1;
            var along = Vector3.Transform(from, Quaternion.CreateFromAxisAngle(Outward, (i + 1) / 2 * (i % 2 == 1 ? 45 : -45) * ArmRig.Degree));
            if (Laid(skin, Spot + along * (ring * StepMost), Outward) is not { } there || Vector3.Distance(there.At, Spot) > ring * StepMost * 1.6f) continue;
            if (!Try(frame, ask, skin, own, there.At, there.Outward, seconds, n < 16 ? LookQueries : ArmSolver.RepairMost)) continue;
            Stay(skin, there.At, there.Outward);
            Shun(skin, ask, goal);
            return true;
        }
        return false;
    }

    // Not straight back to where it just had to go from.
    void Shun(PointSurface skin, in ArmAsk ask, Vector3 goal) {
        (speed, waited, angle, next, trail) = (0, 0, 0, 0, null);
        asked = Marked(skin, ask, goal);
        nearest = float.PositiveInfinity; // it counts from where it is now
        if (onward || shyFor < Shy) shyFor = MathF.Min(shyFor * 2, ShyMost); // not for every push of the same one
        onward = false;
        stopped = true;
        shy = shyFor;
    }

    bool Try(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, Vector3 at, Vector3 outward, float seconds, int repair) {
        bool held = Solver.Try(frame, ask with { Spot = at, Outward = outward }, skin, own, seconds, repair);
        Queries += Solver.Queries;
        return held;
    }

    void Stay(PointSurface skin, Vector3 at, Vector3 outward) {
        (Spot, Outward) = (at, outward);
        (anchor, on) = (skin.Anchor(at, outward), skin.Layouts);
    }

    // On the smoothed skin nearest to a point, with the way a palm lies there.
    static (Vector3 At, Vector3 Outward)? Laid(PointSurface skin, Vector3 at, Vector3 facing) {
        for (int i = 0; i < 2; i++) {
            if (skin.Skin(at, facing, .008f) is not { } near) return null;
            at -= near.Facing * Vector3.Dot(at - near.At, near.Facing);
        }
        return skin.Skin(at, facing, .02f) is { } wide ? (at, wide.Facing) : null;
    }
}
