using System.Numerics;

namespace LinkIk;

/// <summary>A hand wanted on a spot of skin, in the common space.</summary>
/// <param name="Spot">Where the palm's middle goes.</param>
/// <param name="Outward">The way the skin faces there, taken over about a palm's width.</param>
/// <param name="Fingers">The way the fingers should point. Zero: any way that suits the arm.</param>
/// <param name="TurnMost">How far, in degrees, the hand may turn off that way.</param>
public readonly record struct ArmAsk(Vector3 Spot, Vector3 Outward, Vector3 Fingers = default, float TurnMost = 60);

public enum ArmState {
    /// <summary>Nothing usable was asked, or the frame is not usable. A hold or a search goes on with the next good one.</summary>
    None,
    /// <summary>Still looking. Call again next frame.</summary>
    Searching,
    /// <summary>The pose is valid for this frame.</summary>
    Held,
    /// <summary>The held pose failed and nothing valid is near. The pose is the last one, no longer valid.</summary>
    Lost,
    /// <summary>The whole grid was looked through and no arm can hold this spot. Searches again once the spot moves on.</summary>
    Refused
}

/// <summary>
/// Keeps one hand on a spot. It holds its four choices (hand turn, elbow swing, collarbone) from frame to
/// frame, rebuilds the arm from them for each frame's body, tests all of it, and moves on toward a more
/// comfortable arm in small steps that pass the test themselves. A pose far away is only ever reached by a new
/// search, never by a jump. One instance per hand. Allocates only when created.
/// </summary>
public sealed partial class ArmSolver {
    // Metres clear of the body that taking a pose needs beyond holding it. Not for the wrist and the hand: they lie on it.
    const float Reserve = .003f;
    // While held the arm gives way below the reserve and goes toward comfort only down to this. Between the two it
    // stays, or it would go back and forth on a body that breathes. Likewise the hand, which comes down from the
    // second to the first.
    const float Ease = .006f, HandEase = .003f, HandLoose = .005f, FingerEase = .002f, FingerLow = .0005f;
    const float Hover = .003f, Worth = .002f, DownSpeed = .04f; // metres of lift worth a look, metres it has to gain, metres a second
    internal const int RepairMost = 200;  // body queries spent on keeping a hold before it lets go
    // Metres a limb may press into the body, the way flesh gives. The game's own idle arms go 15 to 34 mm in.
    internal const float HandPress = .005f, WristPress = .006f, ForePress = .006f, UpperPress = .01f;
    // Where no arm fits like that, flesh gives this much more under it, still less than under an idle arm. Never under the hand.
    internal const float Soft = .009f;
    const float LiftMost = .02f;
    const float JumpMost = .025f;  // metres the elbow and the wrist may move in one step while held
    const float SwingSpeed = 120, TurnSpeed = 90, CollarSpeed = 30, LiftSpeed = .02f; // a second
    const float Straight = 15;   // degrees of elbow bend
    const float FollowMost = 5;  // degrees a call that a given way for the fingers takes a held hand along
    const float DriftMost = .005f; // metres around where a search began for which its refusal stands
    const float AgainAfter = .5f;  // seconds a refusal stands for a spot that only drifts away from there
    const int Turns = 36, Swings = 25, Variants = 5;
    const float NearMiss = .06f, JointMiss = .03f, MostPast = 1.25f, Past = 1000;
    static readonly Vector2[] collars = [new(0, 0), new(10, 0), new(-10, 0), new(0, 10), new(0, -10), new(10, 10), new(-10, -10), new(10, -10), new(-10, 10)];

    readonly ArmRig rig;
    readonly float[] cost = new float[Turns * Swings * collars.Length];
    readonly ArmSetting[] option = new ArmSetting[Turns * Swings * collars.Length];
    readonly (Vector3 Elbow, Vector3 Wrist, Vector3 Shoulder, float Depth)[] blocked = new (Vector3, Vector3, Vector3, float)[24];
    readonly ArmSetting[] seedAt = new ArmSetting[12];
    readonly float[] seedRoom = new float[12];
    int turn, options, next, blockedCount, seeds, seed, move;
    int variant, wait, repairs = RepairMost;
    bool searching, walking, held, refused, drifted, again, twice; // twice: this search is the second, as the spot drifted during the first
    float since;
    // What the search began with and what its last call was asked.
    Seat start, last;
    float startMost;
    ArmSetting setting;
    // The way the hand's turn is counted from, in body space.
    Vector3 fingers;
    // Of the held arm: the arm's own room and the palm's.
    float armRoom, palmRoom;
    float give; // how much further than usual the arm may press in: nothing, or Soft
    float tight; // the last arm's least room without what the wrist is spared
    // The hand does not depend on the elbow or the collarbone: within one call each hand is tested once.
    (float Turn, float Lift, float Pitch, float Rock) handOf;
    float handRoom;
    Grip handGrip;
    float closing; // degrees a finger may close in this call
    int handTight; // the limb with the least room last time goes first
    // Where a palm that hovers would lie if it were seated anew, whether that is worth going to, and in how many calls to look again.
    // Only a hint, tested all the way there: a Try that is taken back leaves it.
    ArmSetting lie;
    bool sinking;
    int lieIn;

    public ArmState State { get; private set; }
    /// <summary>The last pose, in the body space of the frame it was made for.</summary>
    public ArmPose Pose { get; private set; }
    /// <summary>How far the held arm is from its nearest limit: metres off the body, less what may press in.</summary>
    public float Room { get; private set; }
    /// <summary>How much further than usual this arm may press in, in metres. Zero unless there was no other.</summary>
    public float Give => give;
    /// <summary>Body queries made by the last call.</summary>
    public int Queries { get; private set; }

    internal Vector3 Fingers => fingers;

    public ArmSolver(ArmRig rig) => this.rig = rig;

    /// <summary>Forget the spot. The next call searches anew.</summary>
    public void Release() {
        held = searching = refused = again = twice = false;
        Turned = -1;
        State = ArmState.None;
    }

    /// <param name="frame">This frame's body, read by the rig.</param>
    /// <param name="body">Everything the arm may meet, in the same frame.</param>
    /// <param name="own">The parts that are this arm, for the query to leave out.</param>
    /// <param name="seconds">Since the last call.</param>
    /// <param name="queries">About how many body queries a search may make in this call. With none it does not go on.</param>
    public ArmState Update(in ArmFrame frame, in ArmAsk ask, IBodyClearance body, ReadOnlySpan<Part> own, float seconds, int queries = 60) {
        Queries = 0;
        handOf = (float.NaN, 0, 0, 0);
        if (!frame.IsValid || !Seated(frame, ask, out var seat, out float most)) return State = ArmState.None;
        if (held) return State = Hold(frame, seat, most, body, own, Math.Clamp(seconds, 0, .1f));
        if (refused) {
            since += Math.Max(seconds, 0);
            float apart = most == startMost ? Apart(seat, start) : float.PositiveInfinity;
            again = apart <= JumpMost;
            if (apart <= DriftMost || again && since < AgainAfter) return State = ArmState.Refused;
            refused = false;
        }
        // Looking again at a spot that was refused, it stays refused until there is an arm.
        var found = Search(frame, seat, most, body, own, queries);
        return State = found == ArmState.Searching && again ? ArmState.Refused : found;
    }

    /// <summary>How the hand is held, for going back to it later. The pose stays what it is: nothing jumps.</summary>
    internal (ArmSetting Setting, Vector3 Fingers, Grip Grip, Grip Sound, int Shut, Vector3 ShutAt, Vector2 Level) Stand {
        get => (setting, fingers, grip, sound, shut, shutAt, level);
        set => (setting, fingers, grip, sound, shut, shutAt, level) = value;
    }

    /// <summary>For a held hand: as <see cref="Update"/>, but when it does not hold, everything is as before the call.</summary>
    /// <param name="repair">Body queries it may spend on looking for room.</param>
    internal bool Try(in ArmFrame frame, in ArmAsk ask, IBodyClearance body, ReadOnlySpan<Part> own, float seconds, int repair) {
        var kept = Stand;
        var looks = (reaching, looked, beat, variant, wait, handTight);
        var rooms = (armRoom, palmRoom, fingerRoom, tight, Room, Pose);
        repairs = repair;
        var state = Update(frame, ask, body, own, seconds);
        repairs = RepairMost;
        if (state == ArmState.Held) return true;
        Stand = kept;
        (reaching, looked, beat, variant, wait, handTight) = looks;
        (armRoom, palmRoom, fingerRoom, tight, Room, Pose) = rooms;
        State = ArmState.Held;
        return false;
    }

    /// <summary>The held arm with what <see cref="Stand"/> leaves out, for another solver to take over.</summary>
    internal ((ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand, Vector3 Rooms, float Give, int Reaching, ArmPose Pose) Taken =>
        (Stand, new(armRoom, palmRoom, fingerRoom), give, reaching, Pose);

    /// <summary>Stands with another solver's arm on this frame's body, untested: it counts as held only once a <see cref="Try"/> says so.</summary>
    internal void Begin(in ((ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand, Vector3 Rooms, float Give, int Reaching, ArmPose Pose) taken,
        in ArmFrame frame, in ArmAsk ask) {
        Release();
        held = true;
        (Stand, give, reaching) = (taken.Stand, taken.Give, taken.Reaching);
        (armRoom, palmRoom, fingerRoom) = (taken.Rooms.X, taken.Rooms.Y, taken.Rooms.Z);
        (looked, variant, wait, lieIn, sinking) = (0, 0, 0, 0, false);
        // Nothing is shown of it yet, so what it may move by counts from the same arm on this frame's body. A stretched one may just not
        // reach there any more: then from where it was.
        Pose = taken.Pose;
        if (Seated(frame, ask, out var seat, out _) && ArmPose.Build(rig, frame, seat, setting) is { Reaches: true } pose) Pose = pose.With(grip);
    }

    // The spot in body space with a way for the fingers: the given one, the last one, or away from the elbow.
    bool Seated(in ArmFrame frame, in ArmAsk ask, out Seat seat, out float most) {
        seat = default;
        most = Math.Clamp(ask.TurnMost, 0, 180);
        var back = Quaternion.Conjugate(frame.Turn);
        float size = ask.Outward.Length();
        if (!(size > 1e-6f && float.IsFinite(size + ask.Spot.LengthSquared() + ask.Fingers.LengthSquared()))) return false;
        var spot = frame.ToBody(ask.Spot);
        var outward = Vector3.Transform(ask.Outward / size, back);
        var way = Vector3.Transform(ask.Fingers, back);
        if (way.LengthSquared() < 1e-12f) {
            most = 180;
            way = held || searching ? fingers : spot - new Vector3(rig.Out * .5f, -.3f, -.1f);
        }
        way -= outward * Vector3.Dot(way, outward);
        if (way.LengthSquared() < 1e-6f) {
            way = Vector3.UnitY - outward * outward.Y;
            if (way.LengthSquared() < 1e-3f) way = Vector3.UnitZ - outward * outward.Z;
        }
        way = Vector3.Normalize(way);
        if (held) {
            // A given way that turns slowly takes the hand along. One that jumps leaves the hand where it lies.
            float turned = MathF.Atan2(Vector3.Dot(outward, Vector3.Cross(fingers, way)), Vector3.Dot(fingers, way)) * rig.Out / ArmRig.Degree;
            if (MathF.Abs(turned) > FollowMost) setting = setting with { Turn = MathF.IEEERemainder(setting.Turn - turned, 360) };
        }
        fingers = way;
        seat = new(spot, outward, way);
        return true;
    }

    // ---- searching

    /// <summary>The only turns of the hand a search looks at, as <see cref="Reachable"/> gives them, until the next <see cref="Release"/>. Seating
    /// a hand is most of what a search costs, and most turns are none the joints allow an arm for.</summary>
    internal int Turned { get; set; } = -1;

    ArmState Search(in ArmFrame frame, in Seat seat, float most, IBodyClearance body, ReadOnlySpan<Part> own, int queries) {
        // The grid answers for one spot. A jump to another one begins again. One that drifts keeps going, as every
        // arm is tested where the spot is now, but the first time round it can't end in a refusal: what was tested early was
        // tested elsewhere. The second time it does. On two bodies that both breathe a spot never stops drifting.
        bool jumped = searching && (most != startMost || Apart(seat, last) > JumpMost);
        if (!searching || jumped) {
            if (jumped) again = twice = false;
            searching = true;
            turn = options = next = blockedCount = 0;
            give = 0;
            walking = drifted = false;
            (start, startMost) = (seat, most);
        }
        last = seat;
        drifted |= Apart(seat, start) > DriftMost;
        // The hand first: it settles which turns are worth an arm. Then every arm its joints allow.
        while (turn < Turns && Queries < queries) {
            float angle = (turn + 1) / 2 * (turn % 2 == 0 ? 1 : -1) * 360f / Turns;
            turn++;
            // Both of Reachable's turns it lies between, or the one it is.
            int at = ((int)MathF.Round(angle / 10) + 16 + Turns) % Turns;
            if (((Turned >> at / 2 | Turned >> (at + 1) / 2 % CoarseTurns) & 1) == 0) continue;
            if (MathF.Abs(angle) > most + .01f || !SeatHand(frame, seat, new(angle, 0, 0, 0), body, own, out var hand)) continue;
            foreach (var c in collars)
                for (int i = 0; i < Swings; i++) {
                    var s = hand with { Swing = (i - Swings / 2) * 10, Raise = c.X, Forward = c.Y };
                    var pose = ArmPose.Build(rig, frame, seat, s);
                    if (!pose.Reaches) continue;
                    var strain = ArmLimits.Take(pose.Angles);
                    if (!(strain.Most <= MostPast)) continue;
                    // One just past a joint's limit comes last: only to start a walk from.
                    option[options] = s;
                    cost[options++] = strain.Most <= 1 ? Cost(s, strain) : Past + strain.Most;
                }
        }
        if (turn < Turns) return ArmState.Searching;
        if (next == 0) Array.Sort(cost, option, 0, options);
        while (next < options) {
            if (Queries >= queries) return ArmState.Searching;
            var s = option[next++];
            var pose = ArmPose.Build(rig, frame, seat, s);
            bool tested = false;
            float room = Hopeless(pose) ? float.NegativeInfinity : Score(frame, pose, body, own, out tested);
            if (room >= Reserve && Settle(frame, seat, pose, room, body, own)) return ArmState.Held;
            // Sorted by comfort until here, by how near it came from here on.
            if (tested) Block(pose, room);
            cost[next - 1] = -room;
        }
        // The grid is coarse. From its nearest misses, walk toward more room.
        if (!walking) {
            Array.Sort(cost, option, 0, options);
            walking = true;
            seeds = seed = move = 0;
            for (int i = 0; i < options && seeds < seedAt.Length && cost[i] < NearMiss; i++) {
                bool same = false;
                for (int k = 0; k < seeds && !same; k++)
                    same = MathF.Abs(seedAt[k].Turn - option[i].Turn) < 20 && MathF.Abs(seedAt[k].Swing - option[i].Swing) < 25;
                if (same) continue;
                seedRoom[seeds] = -cost[i];
                seedAt[seeds++] = option[i];
            }
        }
        for (; seed < seeds; seed++, move = 0)
            while (move < walks.Length) {
                if (Queries >= queries) return ArmState.Searching;
                var pose = ArmPose.Build(rig, frame, seat, Shift(seedAt[seed], walks[move++], most));
                float room = Score(frame, pose, body, own, out _);
                if (room >= Reserve && Settle(frame, seat, pose, room, body, own)) return ArmState.Held;
                if (!(room > seedRoom[seed] + 3e-4f)) continue;
                seedAt[seed] = pose.Setting;
                seedRoom[seed] = room;
                move = 0;
            }
        // None is clear. The same arms again where flesh gives, the least deep first.
        if (give == 0) {
            give = Soft;
            while (options > 0 && !(cost[options - 1] < NearMiss)) options--;
            next = blockedCount = 0;
            walking = false;
            return ArmState.Searching;
        }
        searching = false;
        if (twice = drifted && !twice) return ArmState.Searching;
        refused = true;
        since = 0;
        return ArmState.Refused;
    }

    const int CoarseTurns = Turns / 2;

    /// <summary>Whether the joints alone allow any arm at a spot. A coarse look without the body: a few spots at the very limit are missed.</summary>
    internal bool Reachable(in ArmFrame frame, in ArmAsk ask) => Reachable(frame, ask, false) != 0;

    /// <summary>
    /// The turns of the hand at which they do, a bit for each 20 degrees from -160.
    /// </summary>
    /// <param name="all">False: the first one found will do.</param>
    internal int Reachable(in ArmFrame frame, in ArmAsk ask, bool all) {
        int turns = 0;
        if (!frame.IsValid || !Seated(frame, ask, out var seat, out float most)) return 0;
        for (int i = 0; i < CoarseTurns && (all || turns == 0); i++) {
            int turn = i * 20 - 160;
            if (MathF.Abs(turn) > most + .01f) continue;
            if (Any(frame, seat, turn)) turns |= 1 << i;
        }
        return turns;

        bool Any(in ArmFrame frame, in Seat seat, int turn) {
            foreach (var c in collars)
                for (int swing = -120; swing <= 120; swing += 20) {
                    var pose = ArmPose.Build(rig, frame, seat, new(turn, swing, c.X, c.Y));
                    if (pose.Reaches && ArmLimits.Take(pose.Angles).Most <= 1) return true;
                }
            return false;
        }
    }

    // Metres between two seats: the spot, and how far a hand's length swings with the rest.
    static float Apart(in Seat a, in Seat b) =>
        Vector3.Distance(a.Spot, b.Spot) + .1f * (Vector3.Distance(a.Outward, b.Outward) + Vector3.Distance(a.Fingers, b.Fingers));

    // Room for the arm in metres. Past a joint's limit, how far past, as less room than any near miss has: then it
    // was not tested against the body.
    float Score(in ArmFrame frame, in ArmPose pose, IBodyClearance body, ReadOnlySpan<Part> own, out bool tested) {
        tested = false;
        if (!pose.Reaches) return float.NegativeInfinity;
        float past = ArmLimits.Take(pose.Angles).Most - 1;
        if (!(past <= 0)) return past <= MostPast - 1 ? -JointMiss - past * .1f : float.NegativeInfinity;
        tested = true;
        return ArmRoom(frame, pose, body, own);
    }

    static readonly Vector4[] walks = [new(0, 5, 0, 0), new(0, -5, 0, 0), new(5, 0, 0, 0), new(-5, 0, 0, 0), new(0, 0, 4, 0), new(0, 0, -4, 0),
        new(0, 0, 0, 4), new(0, 0, 0, -4), new(0, 2, 0, 0), new(0, -2, 0, 0)];

    static ArmSetting Shift(in ArmSetting s, Vector4 by, float most) => s with {
        Turn = Math.Clamp(s.Turn + by.X, -most, most), Swing = s.Swing + by.Y,
        Raise = Math.Clamp(s.Raise + by.Z, -12, 12), Forward = Math.Clamp(s.Forward + by.W, -12, 12)
    };

    // The arm is clear. If the hand is too, this is the pose.
    bool Settle(in ArmFrame frame, in Seat seat, in ArmPose pose, float room, IBodyClearance body, ReadOnlySpan<Part> own) {
        (closing, shut) = (0, 0);
        grip = sound = default;
        if (HandRoom(frame, seat, pose.Setting, body, own) < 0) return false;
        reaching = looked = 0;
        level = new(pose.Setting.Pitch, pose.Setting.Rock);
        sinking = false;
        lieIn = 0;
        searching = false;
        held = true;
        variant = wait = 0;
        Accept(pose, room);
        return true;
    }

    // The whole arm passed, the hand last: this is the pose for this frame.
    void Accept(in ArmPose pose, float room) {
        setting = pose.Setting;
        grip = handGrip;
        sound = closing > 0 ? handSound : grip;
        if ((handShut & ~shut) != 0) shutAt = pose.WristAt;
        shut = Vector3.Distance(pose.WristAt, shutAt) > Elsewhere ? 0 : handShut;
        Pose = pose.With(grip);
        (armRoom, palmRoom, fingerRoom, Room) = (room, handRoom, handFingers, MathF.Min(tight, handRoom));
    }

    // What is comfortable: the elbow where clips have it, a straight wrist, the hand and collarbone as meant.
    static float Cost(in ArmSetting s, in ArmStrain take) {
        float swing = s.Swing / 90, turn = s.Turn / 60;
        return swing * swing + take.Wrist * take.Wrist + .5f * take.Shoulder * take.Shoulder + .35f * turn * turn +
            .1f * (s.Raise * s.Raise + s.Forward * s.Forward) / 64 + s.Lift / LiftMost * .5f + .1f * (s.Pitch * s.Pitch + s.Rock * s.Rock) / 400;
    }

    // A limb that is depth inside stays inside until some point of it moves that far.
    bool Hopeless(in ArmPose pose) {
        for (int i = 0; i < Math.Min(blockedCount, blocked.Length); i++) {
            ref readonly var b = ref blocked[i];
            float moved = MathF.Max(Vector3.Distance(pose.ElbowAt, b.Elbow),
                MathF.Max(Vector3.Distance(pose.WristAt, b.Wrist), Vector3.Distance(pose.ShoulderAt, b.Shoulder)));
            if (moved < b.Depth) return true;
        }
        return false;
    }

    void Block(in ArmPose pose, float room) {
        // Turning flesh about its own bone moves it a little too.
        float depth = -room - .01f;
        if (depth > .005f && float.IsFinite(depth)) blocked[blockedCount++ % blocked.Length] = (pose.ElbowAt, pose.WristAt, pose.ShoulderAt, depth);
    }

    // ---- holding

    ArmState Hold(in ArmFrame frame, in Seat seat, float most, IBodyClearance body, ReadOnlySpan<Part> own, float seconds) {
        var before = Pose;
        closing = FingerSpeed * seconds;
        Look(frame, seat, body, own);
        var s = setting with { Turn = Math.Clamp(setting.Turn, -most, most) };
        if (Down(frame, seat, s, body, own, before, seconds)) return ArmState.Held;
        // The next step toward comfort goes first: when it is allowed, the arm it would leave needs no test.
        if (wait > 0) wait--;
        else {
            var step = Step(frame, seat, most, s, seconds);
            if (step != s) wait = 2;
            while (step != s) {
                var tried = ArmPose.Build(rig, frame, seat, step);
                if (!Near(before, tried) || !Allowed(tried)) break;
                float need = MathF.Min(Ease, armRoom + 2e-4f);
                bool same = (step.Turn, step.Lift, step.Pitch, step.Rock) == (s.Turn, s.Lift, s.Pitch, s.Rock);
                float there = Judge(frame, seat, tried, body, own, need, same ? 0 : MathF.Min(HandEase, palmRoom));
                if (there < need) break;
                if (same || handFingers >= MathF.Min(FingerEase, fingerRoom)) {
                    wait = 0;
                    Accept(tried, there);
                    return ArmState.Held;
                }
                // It would take a finger to where it has no room left. The arm alone may still go.
                step = s with { Swing = step.Swing, Raise = step.Raise, Forward = step.Forward };
            }
            // Blocked this way, or nothing to do this way: another choice alone may still go.
            variant = (variant + 1) % Variants;
        }
        var pose = ArmPose.Build(rig, frame, seat, s);
        float room = Near(before, pose) ? Judge(frame, seat, pose, body, own, 0, 0) : float.NegativeInfinity;
        // Something moved in. The nearest arm that is still allowed, if there is one within a step.
        if (room < 0 && !Repair(frame, seat, most, body, own, before, ref s, ref pose, ref room)) return ArmState.Lost;
        Accept(pose, room);
        return ArmState.Held;
    }

    // A palm that hovers. On its way over the skin it is lifted where it has to be, the fingers close under it, and by itself it
    // would not come down any more: one edge of it, a finger or a joint is always in the way of the next small step. So it goes to
    // where it would lie if it were seated anew, lift and tips together, with the fingers opening as they have to. The arm need not
    // become more comfortable by it, only stay well inside what it may be.
    bool Down(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before, float seconds) {
        if (s.Lift < Hover) return sinking = false;
        if (--lieIn <= 0) {
            lieIn = LookEvery;
            sinking = SeatHand(frame, seat, s with { Lift = 0, Pitch = level.X, Rock = level.Y }, body, own, out lie) && lie.Lift < s.Lift - Worth;
        }
        float left = s.Lift - lie.Lift, tip = MathF.Max(MathF.Abs(s.Pitch - lie.Pitch), MathF.Abs(s.Rock - lie.Rock));
        if (!sinking || left < 1e-4f) return sinking = false;
        float by = MathF.Min(1, MathF.Min(DownSpeed * seconds / left, TiltSpeed * seconds / MathF.Max(tip, 1e-3f)));
        var step = s with { Lift = s.Lift - left * by, Pitch = s.Pitch + (lie.Pitch - s.Pitch) * by, Rock = s.Rock + (lie.Rock - s.Rock) * by };
        var pose = ArmPose.Build(rig, frame, seat, step);
        float need = MathF.Min(Reserve, armRoom + 2e-4f), share = ArmLimits.Keep(pose.Angles).Most;
        if (Near(before, pose) && (share < .95f || share < ArmLimits.Keep(Pose.Angles).Most)) {
            float room = Judge(frame, seat, pose, body, own, need, MathF.Min(HandEase, palmRoom));
            if (room >= need && handFingers >= MathF.Min(FingerLow, fingerRoom)) {
                Accept(pose, room);
                return true;
            }
        }
        return sinking = false;
    }

    // All choices together, the hand's turn alone, the elbow alone, and with little room left the elbow either way.
    ArmSetting Step(in ArmFrame frame, in Seat seat, float most, in ArmSetting s, float seconds) {
        if (variant >= 3) {
            float missing = Math.Clamp((Reserve - armRoom) / Reserve, 0, 1);
            return missing == 0 ? s : s with { Swing = s.Swing + (variant == 3 ? 1 : -1) * MathF.Max(missing, .1f) * SwingSpeed * seconds };
        }
        var better = Better(frame, seat, most, s, seconds);
        return variant switch { 0 => better, 1 => better with { Swing = s.Swing }, _ => s with { Swing = better.Swing } };
    }

    internal static bool Near(in ArmPose a, in ArmPose b) => b.Reaches && Vector3.Distance(a.ElbowAt, b.ElbowAt) <= JumpMost &&
        Vector3.Distance(a.WristAt, b.WristAt) <= JumpMost;

    // Inside the inner bounds, or at least no further out than now. An arm this straight gets no straighter: a hair of reach
    // swings its elbow by centimetres.
    bool Allowed(in ArmPose to) {
        if (to.Angles.Bend < Straight && to.Angles.Bend < Pose.Angles.Bend) return false;
        float share = ArmLimits.Take(to.Angles).Most;
        return share <= 1 || share < ArmLimits.Take(Pose.Angles).Most;
    }

    // The arm's room under the outer bounds, negative when any of it fails, the hand included. The hand needs none to
    // spare to stay as it is: it lies on the skin. Stops once the arm has less than needed.
    float Judge(in ArmFrame frame, in Seat seat, in ArmPose pose, IBodyClearance body, ReadOnlySpan<Part> own, float need, float needHand) {
        if (!pose.Reaches || !(ArmLimits.Keep(pose.Angles).Most <= 1)) return float.NegativeInfinity;
        float room = ArmRoom(frame, pose, body, own);
        return room < need || HandRoom(frame, seat, pose.Setting, body, own, needHand) >= needHand ? room : float.NegativeInfinity;
    }

    // One step downhill in comfort, each choice by its own parabola and at its own pace.
    ArmSetting Better(in ArmFrame frame, in Seat seat, float most, in ArmSetting s, float seconds) {
        float at = CostAt(frame, seat, s);
        if (!float.IsFinite(at)) at = 1e6f;
        float turn = Math.Clamp(Downhill(frame, seat, s, at, 0, 3), -TurnSpeed * seconds, TurnSpeed * seconds);
        float swing = Math.Clamp(Downhill(frame, seat, s, at, 1, 4), -SwingSpeed * seconds, SwingSpeed * seconds);
        float raise = Math.Clamp(-s.Raise * .1f, -CollarSpeed * seconds, CollarSpeed * seconds);
        float forward = Math.Clamp(-s.Forward * .1f, -CollarSpeed * seconds, CollarSpeed * seconds);
        // Come down gently when nothing presses.
        float lift = palmRoom > HandLoose ? MathF.Min(s.Lift, LiftSpeed * seconds) : 0;
        return new(Math.Clamp(s.Turn + turn, -most, most), s.Swing + swing, s.Raise + raise, s.Forward + forward, s.Lift - lift,
            Tipped(s.Pitch, level.X, seconds), Tipped(s.Rock, level.Y, seconds));
    }

    float Downhill(in ArmFrame frame, in Seat seat, in ArmSetting s, float at, int which, float h) {
        float up = CostAt(frame, seat, Moved(s, which, h)), down = CostAt(frame, seat, Moved(s, which, -h));
        if (!float.IsFinite(up) || !float.IsFinite(down)) return 0;
        float curve = up - 2 * at + down, slope = (up - down) / 2;
        // A tenth of the way a frame, so it settles without a kick. Too small a gain is no reason to move.
        float way = curve > 1e-4f ? -slope / curve * h : -MathF.Sign(slope) * 30;
        return MathF.Abs(way) < 1.5f ? 0 : way * .1f;
    }

    static ArmSetting Moved(in ArmSetting s, int which, float by) => which == 0 ? s with { Turn = s.Turn + by } : s with { Swing = s.Swing + by };

    float CostAt(in ArmFrame frame, in Seat seat, in ArmSetting s) {
        var pose = ArmPose.Build(rig, frame, seat, s);
        return pose.Reaches ? Cost(s, ArmLimits.Take(pose.Angles)) : float.PositiveInfinity;
    }

    static readonly float[] lower = [.001f, .003f];
    static readonly float[] reseats = [3, -3, 6, -6, 10, -10, 14, -14];
    // Swing, raise, forward in degrees and lift in metres.
    static readonly Vector4[] climbs = [new(2, 0, 0, 0), new(-2, 0, 0, 0), new(0, 2, 0, 0), new(0, -2, 0, 0), new(0, 0, 2, 0), new(0, 0, -2, 0),
        new(0, 0, 0, .002f), new(5, 0, 0, 0), new(-5, 0, 0, 0), new(3, 3, 0, 0), new(-3, 3, 0, 0), new(3, -3, 0, 0), new(-3, -3, 0, 0)];
    readonly ArmSetting[] seats = new ArmSetting[8];
    readonly float[] seatRoom = new float[8];

    // The held arm failed. From where it is, climb toward more room until an arm passes, all within a step of the
    // last pose. When this turn of the hand has none, the same from the turns beside it, the most promising first.
    bool Repair(in ArmFrame frame, in Seat seat, float most, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before,
        ref ArmSetting s, ref ArmPose pose, ref float room) {
        int stop = Queries + repairs, count = 0;
        if (Lies(frame, seat, s, body, own, stop, out var hand)) {
            float at = Beside(frame, seat, hand, body, own, before, out var there);
            if (Climb(frame, seat, body, own, before, hand, there, at, stop, ref s, ref pose, ref room)) return true;
        }
        foreach (float by in reseats) {
            if (Queries >= stop) break;
            float turn = Math.Clamp(s.Turn + by, -most, most);
            if (turn == s.Turn) continue;
            // By the arm alone: seating a hand costs many times as much.
            seats[count] = s with { Turn = turn };
            seatRoom[count] = -Beside(frame, seat, seats[count], body, own, before, out _);
            count++;
        }
        Array.Sort(seatRoom, seats, 0, count);
        for (int i = 0; i < count && Queries < stop; i++) {
            if (!Lies(frame, seat, seats[i], body, own, stop, out hand)) continue;
            float at = Beside(frame, seat, hand, body, own, before, out var there);
            if (Climb(frame, seat, body, own, before, hand, there, at, stop, ref s, ref pose, ref room)) return true;
        }
        return false;
    }

    // The hand does not depend on the arm. Where it does not lie on the skin it is seated anew.
    bool Lies(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, int stop, out ArmSetting hand) {
        hand = s;
        if (HandRoom(frame, seat, s, body, own) >= 0) return true;
        // Under a chin or between the legs there is skin above it too: then it is down that it has to go.
        foreach (float down in lower) {
            if (s.Lift <= 0) break;
            hand = s with { Lift = MathF.Max(s.Lift - down, 0) };
            if (HandRoom(frame, seat, hand, body, own) >= 0) return true;
        }
        return SeatHand(frame, seat, s, body, own, out hand, true, stop);
    }

    // The arm's room, in metres. Further than a step from the last pose or past a joint's limit: by how much, as less
    // room than any near miss has.
    float Beside(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before, out ArmPose there) {
        there = ArmPose.Build(rig, frame, seat, s);
        if (!there.Reaches) return float.NegativeInfinity;
        float moved = MathF.Max(Vector3.Distance(before.ElbowAt, there.ElbowAt), Vector3.Distance(before.WristAt, there.WristAt)) - JumpMost;
        float past = MathF.Max(moved, (ArmLimits.Keep(there.Angles).Most - 1) * .1f);
        return past > 0 ? -JointMiss - past : ArmRoom(frame, there, body, own);
    }

    bool Climb(in ArmFrame frame, in Seat seat, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before, ArmSetting at, ArmPose there, float got,
        int stop, ref ArmSetting s, ref ArmPose pose, ref float room) {
        for (int move = 0; got < 0;) {
            if (move == climbs.Length || Queries >= stop) return false;
            var by = climbs[move];
            var tried = at with { Swing = at.Swing + by.X, Raise = Math.Clamp(at.Raise + by.Y, -12, 12), Forward = Math.Clamp(at.Forward + by.Z, -12, 12), Lift = MathF.Min(at.Lift + by.W, LiftMost) };
            float more = Beside(frame, seat, tried, body, own, before, out var next);
            if (more > got + 1e-4f) (at, there, got) = (tried, next, more); // and on in the same way
            else move++;
        }
        if (HandRoom(frame, seat, at, body, own) < 0) return false;
        (s, pose, room) = (at, there, got);
        return true;
    }
    // ---- the body

    // How much closer the upper arm and forearm could come. Unknown answers count as no room at all.
    float ArmRoom(in ArmFrame frame, in ArmPose pose, IBodyClearance body, ReadOnlySpan<Part> own) {
        float room = Ask(body, pose.ForeSweep(rig, frame), own, ForePress + give);
        if (room >= 0) room = MathF.Min(room, Ask(body, pose.UpperSweep(rig, frame), own, UpperPress + give));
        if (room < 0) return room;
        float wrist = Ask(body, pose.WristSweep(rig, frame), own, WristPress + give);
        tight = MathF.Min(room, wrist);
        return MathF.Min(room, wrist < 0 ? wrist : wrist + Reserve);
    }

    // The palm's room, and every finger bent to the skin from how it was held. Stops at the first limb with less than needed.
    float HandRoom(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, float need = 0) {
        if (handOf == (s.Turn, s.Lift, s.Pitch, s.Rock)) return handRoom;
        var hand = ArmPose.HandTurn(rig, seat, s);
        var wrist = ArmPose.WristOf(rig, frame, seat, s, hand);
        float room = float.PositiveInfinity;
        int first = handTight;
        for (int i = 0; i < ArmRig.PalmLimbs && room >= need; i++) {
            int limb = (first + i) % ArmRig.PalmLimbs;
            float got = Ask(body, ArmPose.PalmSweep(rig, frame, limb, wrist, hand), own, HandPress);
            if (got < room) (room, handTight) = (got, limb);
        }
        if (room >= 0 && room < need) return room;
        (handGrip, handSound, handShut) = (grip, sound, shut);
        handFingers = float.PositiveInfinity;
        for (int i = 0; i < ArmRig.Fingers && room >= 0; i++)
            if (Bend(frame, i, ref handGrip[i], closing, wrist, hand, body, own)) handFingers = MathF.Min(handFingers, bendRoom);
            else room = float.NegativeInfinity;
        (handOf, handRoom) = ((s.Turn, s.Lift, s.Pitch, s.Rock), room);
        return room;
    }

    float Ask(IBodyClearance body, in Sweep sweep, ReadOnlySpan<Part> own, float press) {
        Queries++;
        var c = body.Query(sweep, own, press);
        float room = c.Gap - c.Error + press;
        return float.IsNaN(room) || room >= 0 && c.Quality != Quality.ProvenClear ? float.NegativeInfinity : room;
    }

    // Tip and lift the palm until it lies on the skin instead of in it, with fingers that can bend back far enough.
    // While held only by what is missing, and as tipped as it is: the hand follows the skin and does not hop. Given up at so many queries.
    bool SeatHand(in ArmFrame frame, in Seat seat, ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, out ArmSetting seated, bool gently = false, int stop = int.MaxValue) {
        float least = gently ? .0005f : .002f, spare = gently ? .0005f : .001f, forFingers = gently ? .002f : .005f;
        seated = s;
        for (int round = 0, tips = gently ? 0 : 2; round < 8 && Queries < stop; round++) {
            var hand = ArmPose.HandTurn(rig, seat, s);
            var wrist = ArmPose.WristOf(rig, frame, seat, s, hand);
            float room = float.PositiveInfinity;
            for (int i = 0; i < ArmRig.PalmLimbs; i++)
                room = MathF.Min(room, Ask(body, ArmPose.PalmSweep(rig, frame, i, wrist, hand), own, HandPress));
            if (room < 0) {
                if (tips-- > 0) {
                    var to = Level(frame, seat, s, body, own);
                    if (Vector2.Distance(to, new(s.Pitch, s.Rock)) > 1) {
                        s = s with { Pitch = to.X, Rock = to.Y };
                        continue;
                    }
                }
                if (s.Lift - room > LiftMost + .004f || s.Lift == LiftMost) return false;
                s = s with { Lift = MathF.Min(s.Lift + MathF.Max(spare - room, least), LiftMost) };
                continue;
            }
            bool fits = true;
            for (int i = 0; i < ArmRig.Fingers && fits; i++) {
                var bend = gently ? grip[i] : default;
                fits = Bend(frame, i, ref bend, 0, wrist, hand, body, own);
            }
            if (fits) {
                seated = s;
                return true;
            }
            if (s.Lift == LiftMost) return false;
            s = s with { Lift = MathF.Min(s.Lift + forFingers, LiftMost) };
        }
        return false;
    }
}
