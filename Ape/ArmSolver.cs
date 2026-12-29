using System.Numerics;

namespace Ape;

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
    const float TipMost = 8, TipLeast = 4; // degrees by which a lifted palm is tipped to lie lower
    const float Hover = .003f, Worth = .002f, DownSpeed = .04f; // metres of lift worth a look, metres it has to gain, metres a second
    internal const int RepairMost = 200;  // body queries spent on keeping a hold before it lets go
    // Metres a limb may press into the body, the way flesh gives. The game's own idle arms go 15 to 34 mm in.
    internal const float HandPress = .005f, WristPress = .006f, ForePress = .006f, UpperPress = .01f;
    // Past that the body is a price for the upper arm, the forearm and the wrist, never for the hand, and this deep in the body it ends. So
    // much deeper than it may press in, with its reserve, a limb costs twice what an elbow swung out 90 degrees does, twice that six times.
    internal const float Buried = .08f;
    // Metres deeper yet that a held arm may come to be before it is lost: a body that breathes would take away one found close to that end, and again the next one.
    internal const float Deeper = .02f;
    const float Firm = .012f;
    internal const float PalmPress = .007f;
    const float LiftMost = .03f;
    const float AloftMost = .004f; // metres the palm may hang over the skin after a step to another spot
    internal const float CollarMost = 18; // degrees off its natural place, each way: 98 of 100 samples of the clips lie within
    const float JumpMost = .025f;  // metres the elbow and the wrist may move in one step while held
    const float Comfort = 6.3f;    // a second: the share of the way to a better arm
    const float SwingSpeed = 120, TurnSpeed = 90, CollarSpeed = 30, LiftSpeed = .02f; // a second
    const float Straight = 15;   // degrees of elbow bend
    const float StrainFrom = .7f; // of a joint's limit
    const float FollowMost = 5;  // degrees a call that a given way for the fingers takes a held hand along
    const float DriftMost = .005f; // metres around where a search began for which its refusal stands
    const float AgainAfter = .5f;  // seconds a refusal stands for a spot that only drifts away from there
    const int Turns = 36, Swings = 25, Variants = 3;
    const float NearMiss = .06f, JointMiss = .03f, MostPast = 1.25f, Past = 1000;
    const float Worse = 3; // more than the cheapest arm costs one may that is found sooner
    static readonly Vector2[] collars = [new(0, 0), new(10, 0), new(-10, 0), new(0, 10), new(0, -10), new(10, 10), new(-10, -10), new(10, -10), new(-10, 10),
        new(17, 0), new(-17, 0), new(0, 17), new(0, -17), new(17, 17), new(-17, -17), new(17, -17), new(-17, 17)];

    readonly ArmRig rig;
    readonly (ArmSetting Setting, float Total, bool Tested)[] option; // with what it costs, as far as that is known
    readonly float[] miss; // metres an arm lacks: depth past what may be, or a joint past its limit as more than any
    readonly PriorityQueue<int, float> open; // what is still to be tested by what it costs at least: arms, and turns of the hand as ~turn
    readonly (Vector3 Elbow, Vector3 Wrist, Vector3 Shoulder, float Depth)[] blocked = new (Vector3, Vector3, Vector3, float)[24];
    readonly ArmSetting[] seedAt = new ArmSetting[12];
    readonly float[] seedRoom = new float[12];
    int options, tested, blockedCount, seeds, seed, move;
    int variant, wait, repairs = RepairMost;
    float left = -Deeper; // metres less deep than one may be taken that the held arm has to stay in this call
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

    // When looking ahead for a sliding hand, rate the arm by how far it will have to move as well as comfort.
    internal ArmPose From { private get; set; }
    public ArmState State { get; private set; }
    /// <summary>The last pose, in the body space of the frame it was made for.</summary>
    public ArmPose Pose { get; private set; }
    /// <summary>The held arm's least room off the body, metres, less what may press in: negative by how much deeper it is.</summary>
    public float Room { get; private set; }
    /// <summary>Body queries made by the last call.</summary>
    public int Queries { get; private set; }

    internal Vector3 Fingers => fingers;
    /// <summary>How far the held palm hangs over the skin, metres: lifted off it with nothing under it.</summary>
    internal float Aloft => Over(palmRoom, setting.Lift);
    static float Over(float room, float lift) => MathF.Max(MathF.Min(room - PalmPress, lift), 0);

    public ArmSolver(ArmRig rig) : this(rig, true) { }

    /// <param name="searches">False for one that only ever goes on with an arm found by another: without the room a search needs, 0.7 MB.</param>
    internal ArmSolver(ArmRig rig, bool searches) {
        this.rig = rig;
        int most = searches ? Turns * Swings * collars.Length : 0;
        (option, miss, open) = (new (ArmSetting, float, bool)[most], new float[most], new(searches ? most + Turns : 0));
    }

    /// <summary>Forget the spot. The next call searches anew.</summary>
    public void Release() {
        From = default;
        held = searching = refused = again = twice = rests = false;
        soft = softer = 0;
        (floor, folding) = (float.PositiveInfinity, 0);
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
        // (its way has jumped away from under a held hand: it turns there as it can, not all at once)
        if (held) return State = Hold(frame, seat, MathF.Max(most, MathF.Abs(setting.Turn)), body, own, Math.Clamp(seconds, 0, .1f));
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
    /// <param name="further">To another spot: not so deep in the body there that its next breath makes the arm give way, and not with the palm off the
    /// skin for it. Lifted it gets a little further, but a hand in the air is no nearer.</param>
    /// <param name="bend">Degrees the elbow keeps on that way, unless it has less as it is.</param>
    internal bool Try(in ArmFrame frame, in ArmAsk ask, IBodyClearance body, ReadOnlySpan<Part> own, float seconds, int repair, bool further = false, float bend = 0) {
        var kept = Stand;
        var looks = (reaching, looked, beat, variant, wait, handTight);
        var rooms = (armRoom, palmRoom, fingerRoom, Room, Pose);
        (repairs, left) = (repair, further ? Reserve : -Deeper);
        var state = Update(frame, ask, body, own, seconds);
        (repairs, left) = (RepairMost, -Deeper);
        if (state == ArmState.Held && !(further && (Aloft > MathF.Max(AloftMost, Over(rooms.palmRoom, kept.Setting.Lift)) ||
            Pose.Angles.Bend < MathF.Min(bend, rooms.Pose.Angles.Bend)))) return true;
        Stand = kept;
        (reaching, looked, beat, variant, wait, handTight) = looks;
        (armRoom, palmRoom, fingerRoom, Room, Pose) = rooms;
        State = ArmState.Held;
        return false;
    }

    /// <summary>The held arm with what <see cref="Stand"/> leaves out, for another solver to take over.</summary>
    internal ((ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand, Vector4 Rooms, int Reaching, ArmPose Pose) Taken =>
        (Stand, new(armRoom, palmRoom, fingerRoom, soft), reaching, Pose);

    /// <summary>Stands with another solver's arm on this frame's body, untested: it counts as held only once a <see cref="Try"/> says so.</summary>
    internal void Begin(in ((ArmSetting, Vector3, Grip, Grip, int, Vector3, Vector2) Stand, Vector4 Rooms, int Reaching, ArmPose Pose) taken,
        in ArmFrame frame, in ArmAsk ask) {
        Release();
        held = true;
        (Stand, reaching) = (taken.Stand, taken.Reaching);
        (armRoom, palmRoom, fingerRoom, soft) = (taken.Rooms.X, taken.Rooms.Y, taken.Rooms.Z, taken.Rooms.W);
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
            options = tested = blockedCount = 0;
            walking = drifted = false;
            open.Clear();
            (closing, grip, sound) = (0, default, default); // not as the last hold left the fingers
            (start, startMost) = (seat, most);
            for (int t = 0; t < Turns; t++) {
                float angle = (t + 1) / 2 * (t % 2 == 0 ? 1 : -1) * 360f / Turns;
                // Both of Reachable's turns it lies between, or the one it is.
                int at = ((int)MathF.Round(angle / 10) + 16 + Turns) % Turns;
                if (((Turned >> at / 2 | Turned >> (at + 1) / 2 % CoarseTurns) & 1) != 0 && MathF.Abs(angle) <= most + .01f) open.Enqueue(~t, Guess(frame, seat, angle));
            }
        }
        last = seat;
        drifted |= Apart(seat, start) > DriftMost;
        // The cheapest first: an arm that passes and costs no more than any other could is the one. Its depth in the body is part of the price,
        // and so is what is known of it from the arms beside it.
        while (open.TryPeek(out int one, out float least)) {
            if (Queries >= queries) return ArmState.Searching;
            open.Dequeue();
            if (one < 0) {
                Seat(~one, frame, seat, body, own);
                continue;
            }
            ref var o = ref option[one];
            // Listed where the spot was then: it may have gone past a joint's limit since.
            var pose = ArmPose.Build(rig, frame, seat, o.Setting);
            float past = pose.Reaches ? ArmLimits.Enter(pose.Angles).Most - 1 : float.PositiveInfinity;
            if (!(past <= 0)) {
                miss[one] = JointMiss + past * .1f;
                continue;
            }
            if (!o.Tested) {
                float inside = Inside(pose);
                if (inside > Buried - ForePress) {
                    miss[one] = inside - Buried + ForePress;
                    continue;
                }
                if (Price(-inside) + o.Total is var more && more > least + .1f) {
                    open.Enqueue(one, more);
                    continue;
                }
            }
            var lies = ArmIn(frame, pose, body, own, Reserve - Buried);
            miss[one] = MathF.Max(Reserve - lies.Spare, 0);
            if (!(lies.Spare >= Reserve)) {
                Block(pose, lies.Room);
                continue;
            }
            o.Total = Total(pose, lies) + Travel(frame, pose);
            // One in the body only when it is the cheapest: there may be a clear one yet.
            if (!o.Tested && o.Total > least + (lies.Price > 0 ? 0 : Worse)) {
                Block(pose, lies.Room);
                (o.Tested, tested) = (true, tested + 1);
                open.Enqueue(one, o.Total);
            } else if (Settle(frame, seat, pose, lies, body, own)) return ArmState.Held;
        }
        // The grid is coarse. From its nearest misses, walk toward more room.
        if (!walking) {
            Array.Sort(miss, option, 0, options);
            walking = true;
            seeds = seed = move = 0;
            for (int i = 0; i < options && seeds < seedAt.Length && miss[i] < NearMiss; i++) {
                bool same = false;
                for (int k = 0; k < seeds && !same; k++)
                    same = MathF.Abs(seedAt[k].Turn - option[i].Setting.Turn) < 20 && MathF.Abs(seedAt[k].Swing - option[i].Setting.Swing) < 25;
                if (same) continue;
                seedRoom[seeds] = -miss[i];
                seedAt[seeds++] = option[i].Setting;
            }
        }
        for (; seed < seeds; seed++, move = 0)
            while (move < walks.Length) {
                if (Queries >= queries) return ArmState.Searching;
                var pose = ArmPose.Build(rig, frame, seat, Shift(seedAt[seed], walks[move++], most));
                float room = Score(frame, pose, body, own, out var lies);
                if (room >= Reserve && Settle(frame, seat, pose, lies, body, own)) return ArmState.Held;
                if (!(room > seedRoom[seed] + 3e-4f)) continue;
                seedAt[seed] = pose.Setting;
                seedRoom[seed] = room;
                move = 0;
            }
        searching = false;
        if (twice = drifted && !twice) return ArmState.Searching;
        refused = true;
        since = 0;
        return ArmState.Refused;
    }

    // About what the cheapest arm costs with the hand turned like that.
    float Guess(in ArmFrame frame, in Seat seat, float angle) {
        float least = Past;
        var way = new ArmSetting(angle, 0, 0, 0);
        var hand = ArmPose.HandTurn(rig, seat, way);
        var wrist = ArmPose.WristOf(rig, frame, seat, way, hand);
        for (int swing = -120; swing <= 120; swing += 20) {
            var s = way with { Swing = swing };
            var pose = ArmPose.Build(rig, frame, wrist, hand, s);
            if (!pose.Reaches) break;
            if (ArmLimits.Enter(pose.Angles).Most <= 1) least = MathF.Min(least, Cost(s, ArmLimits.Take(pose.Angles)) + Travel(frame, pose));
        }
        return least;
    }

    // Lays the hand on the skin, turned like that, and lists every arm the joints allow it.
    void Seat(int turn, in ArmFrame frame, in Seat seat, IBodyClearance body, ReadOnlySpan<Part> own) {
        float angle = (turn + 1) / 2 * (turn % 2 == 0 ? 1 : -1) * 360f / Turns;
        if (!SeatHand(frame, seat, new(angle, 0, 0, 0), body, own, out var hand)) return;
        foreach (var c in collars)
            for (int i = 0; i < Swings; i++) {
                var s = hand with { Swing = (i - Swings / 2) * 10, Raise = c.X, Forward = c.Y };
                var pose = ArmPose.Build(rig, frame, seat, s);
                if (!pose.Reaches) break; // whatever the swing
                float past = ArmLimits.Enter(pose.Angles).Most - 1;
                if (!(past <= MostPast - 1)) continue;
                // One just past a joint's limit is only to start a walk from.
                float total = Cost(s, ArmLimits.Take(pose.Angles)) + Travel(frame, pose);
                miss[options] = JointMiss + past * .1f;
                if (past <= 0) open.Enqueue(options, total);
                option[options++] = (s, total, false);
            }
    }

    const int CoarseTurns = Turns / 2;
    const float WristMost = 79; // degrees: a little more than ArmLimits.Enter lets a wrist bend

    /// <summary>Whether the joints alone allow any arm at a spot. A coarse look without the body: a few spots at the very limit are missed.</summary>
    internal bool Reachable(in ArmFrame frame, in ArmAsk ask) => Reachable(frame, ask, false) != 0;

    /// <summary>
    /// The turns of the hand at which they do, a bit for each 20 degrees from -160.
    /// </summary>
    /// <param name="all">False: the first one found will do.</param>
    internal int Reachable(in ArmFrame frame, in ArmAsk ask, bool all) {
        int turns = 0;
        if (!frame.IsValid || !Seated(frame, ask, out var seat, out float most)) return 0;
        float rest = Between(Vector3.UnitX, Vector3.Transform(Vector3.UnitX, rig.HandRest));
        for (int i = 0; i < CoarseTurns && (all || turns == 0); i++) {
            int turn = i * 20 - 160;
            if (MathF.Abs(turn) > most + .01f) continue;
            if (Any(frame, seat, turn)) turns |= 1 << i;
        }
        return turns;

        bool Any(in ArmFrame frame, in Seat seat, int turn) {
            // The hand is the same for every arm, how far the elbow bends for every swing.
            var way = new ArmSetting(turn, 0, 0, 0);
            var hand = ArmPose.HandTurn(rig, seat, way);
            var wrist = ArmPose.WristOf(rig, frame, seat, way, hand);
            var points = Vector3.Transform(Vector3.UnitX, hand);
            for (int k = 0; k < collars.Length; k += k == 0 ? 9 : 1) { // the natural one and those furthest off it
                var c = collars[k];
                for (int swing = -120; swing <= 120; swing += 20) {
                    var pose = ArmPose.Build(rig, frame, wrist, hand, new(turn, swing, c.X, c.Y));
                    if (!pose.Reaches) break;
                    var strain = ArmLimits.Enter(pose.Angles);
                    if (strain.Most <= 1) return true;
                    if (strain.Elbow > 1) break;
                    // With the swing the forearm goes round the line from shoulder to wrist. Where it comes nowhere near enough to the hand's way, no swing will do.
                    if (swing > -120) continue;
                    var line = wrist - pose.ShoulderAt;
                    if (MathF.Abs(Between(line, wrist - pose.ElbowAt) - Between(line, points)) > WristMost + rest) break;
                }
            }
            return false;
        }

        static float Between(Vector3 a, Vector3 b) => MathF.Acos(Math.Clamp(Vector3.Dot(a, b) / MathF.Sqrt(a.LengthSquared() * b.LengthSquared()), -1, 1)) / ArmRig.Degree;
    }

    // Metres between two seats: the spot, and how far a hand's length swings with the rest.
    static float Apart(in Seat a, in Seat b) =>
        Vector3.Distance(a.Spot, b.Spot) + .1f * (Vector3.Distance(a.Outward, b.Outward) + Vector3.Distance(a.Fingers, b.Fingers));

    // How much deeper the arm may go, metres. Past a joint's limit, how far past, as less than any near miss has: then it was not tested
    // against the body.
    float Score(in ArmFrame frame, in ArmPose pose, IBodyClearance body, ReadOnlySpan<Part> own, out Lying lies) {
        lies = default;
        if (!pose.Reaches) return float.NegativeInfinity;
        float past = ArmLimits.Enter(pose.Angles).Most - 1;
        if (!(past <= 0)) return past <= MostPast - 1 ? -JointMiss - past * .1f : float.NegativeInfinity;
        lies = ArmIn(frame, pose, body, own);
        return lies.Spare;
    }

    static readonly Vector4[] walks = [new(0, 5, 0, 0), new(0, -5, 0, 0), new(5, 0, 0, 0), new(-5, 0, 0, 0), new(0, 0, 4, 0), new(0, 0, -4, 0),
        new(0, 0, 0, 4), new(0, 0, 0, -4), new(0, 2, 0, 0), new(0, -2, 0, 0)];

    static ArmSetting Shift(in ArmSetting s, Vector4 by, float most) => s with {
        Turn = Math.Clamp(s.Turn + by.X, -most, most), Swing = s.Swing + by.Y,
        Raise = Math.Clamp(s.Raise + by.Z, -CollarMost, CollarMost), Forward = Math.Clamp(s.Forward + by.W, -CollarMost, CollarMost)
    };

    // The arm is clear. If the hand is too, this is the pose.
    bool Settle(in ArmFrame frame, in Seat seat, in ArmPose pose, in Lying lies, IBodyClearance body, ReadOnlySpan<Part> own) {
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
        Accept(pose, lies);
        return true;
    }

    // The whole arm passed, the hand last: this is the pose for this frame.
    void Accept(in ArmPose pose, in Lying lies) {
        setting = pose.Setting;
        grip = handGrip;
        sound = closing > 0 ? handSound : grip;
        if ((handShut & ~shut) != 0) shutAt = pose.WristAt;
        shut = Vector3.Distance(pose.WristAt, shutAt) > Elsewhere ? 0 : handShut;
        Pose = pose.With(grip);
        // One that lies deeper than usual has nothing to spare, but owes nothing either: what the next step needs would fall with every step.
        (armRoom, palmRoom, fingerRoom, Room) = (lies.Room, MathF.Max(handRoom - soft, 0), handFingers, MathF.Min(lies.Bare, handRoom));
        handOff.CopyTo(restOff, 0);
    }

    // Moving a joint by half a forearm or turning the hand a right angle costs about as much as a right
    // angle of elbow swing. Compare actual turns, since the surface normal changes between the two seats.
    float Travel(in ArmFrame frame, in ArmPose pose) {
        if (!From.Reaches) return 0;
        float turn = Quaternion.Dot(From.Hand, pose.Hand);
        float moved = Vector3.DistanceSquared(From.ElbowAt, pose.ElbowAt) + Vector3.DistanceSquared(From.WristAt, pose.WristAt);
        return 4 * moved / (frame.Fore * frame.Fore) + 2 * (1 - turn * turn);
    }

    // What is comfortable: the elbow where clips have it, a straight wrist, the hand and collarbone as meant.
    static float Cost(in ArmSetting s, in ArmStrain take) {
        float swing = s.Swing / 90, turn = s.Turn / 60;
        return swing * swing + take.Wrist * take.Wrist + .5f * take.Shoulder * take.Shoulder + .35f * turn * turn +
            .1f * (s.Raise * s.Raise + s.Forward * s.Forward) / 64 + s.Lift * 25 + .1f * (s.Pitch * s.Pitch + s.Rock * s.Rock) / 400 +
            Strained(take.Shoulder) + Strained(take.Elbow) + Strained(take.Wrist);
    }

    // What a joint costs that comes near its limit. Without it the arm would only give way at the limit, by a leap of the elbow.
    static float Strained(float share) => share > StrainFrom ? 25 * (share - StrainFrom) * (share - StrainFrom) : 0;

    static float Total(in ArmPose pose, in Lying lies) => Cost(pose.Setting, ArmLimits.Take(pose.Angles)) + lies.Price;

    // What a limb with so much room costs. Something for the first millimetre: where a clear arm is near, it wins.
    static float Price(float room) {
        float deep = MathF.Max(Reserve - room, 0) / Firm;
        return deep + deep * deep;
    }

    // How deep a limb of this arm is at least, by those tested: one that is depth inside stays inside until some point of it moves that far.
    float Inside(in ArmPose pose) {
        float most = 0;
        for (int i = 0; i < Math.Min(blockedCount, blocked.Length); i++) {
            ref readonly var b = ref blocked[i];
            float moved = MathF.Max(Vector3.Distance(pose.ElbowAt, b.Elbow),
                MathF.Max(Vector3.Distance(pose.WristAt, b.Wrist), Vector3.Distance(pose.ShoulderAt, b.Shoulder)));
            most = MathF.Max(most, b.Depth - moved);
        }
        return most;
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
        if (!rests) Look(frame, seat, body, own);
        var s = setting with { Turn = Math.Clamp(setting.Turn, -most, most) };
        if (rests ? Sink(frame, seat, s, body, own, before, seconds) : Down(frame, seat, s, body, own, before, seconds)) return ArmState.Held;
        // The next step toward comfort goes first: when it is allowed, the arm it would leave needs no test. One that lies in the body goes
        // where comfort and depth together cost less, at the same speeds.
        bool pressed = armRoom < Reserve;
        var pose = ArmPose.Build(rig, frame, seat, s);
        var lies = pressed && pose.Reaches ? ArmIn(frame, pose, body, own) : default;
        if (wait > 0) wait--;
        else {
            float now = !pressed ? 0 : pose.Reaches && lies.Spare >= left ? Total(pose, lies) : float.PositiveInfinity;
            var step = Step(frame, seat, most, s, seconds, pressed ? body : null, own);
            if (pressed || step != s) wait = 2;
            while (step != s) {
                var tried = ArmPose.Build(rig, frame, seat, step);
                bool same = (step.Turn, step.Lift, step.Pitch, step.Rock) == (s.Turn, s.Lift, s.Pitch, s.Rock);
                float need = pressed ? float.NegativeInfinity : MathF.Min(Ease, armRoom + 2e-4f);
                Lying there = default;
                bool may = Near(before, tried) && Allowed(tried) && Judge(frame, seat, tried, body, own, need, same ? 0 : MathF.Min(HandEase, palmRoom), out there)
                    && (!pressed || Total(tried, there) < now);
                if (may && (same || handFingers >= MathF.Min(FingerEase, fingerRoom))) {
                    wait = 0;
                    Accept(tried, there);
                    return ArmState.Held;
                }
                if (same || !may && !pressed) break;
                // It would take a finger to where it has no room left. The arm alone may still go.
                step = s with { Swing = step.Swing, Raise = step.Raise, Forward = step.Forward };
            }
            // Blocked this way, or nothing to do this way: another choice alone may still go.
            variant = (variant + 1) % Variants;
        }
        if (!pressed && pose.Reaches) lies = ArmIn(frame, pose, body, own);
        // The hand is no longer clear, a joint is past its range or the arm is too deep. The nearest arm that is still allowed, if there is one within a step.
        if (!(Near(before, pose) && ArmLimits.Keep(pose.Angles).Most <= 1 && lies.Spare >= left && HandRoom(frame, seat, s, body, own) >= 0) &&
            !Repair(frame, seat, most, body, own, before, ref s, ref pose, ref lies)) return ArmState.Lost;
        Accept(pose, lies);
        return ArmState.Held;
    }

    // A palm that hovers. On its way over the skin it is lifted where it has to be, the fingers close under it, and by itself it
    // would not come down any more: one edge of it, a finger or a joint is always in the way of the next small step. So it goes to
    // where it would lie if it were seated anew, lift and tips together, with the fingers opening as they have to. The arm need not
    // become more comfortable by it, only stay well inside what it may be. One that lies in the body anyway may go a little deeper by it.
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
        float need = armRoom < Reserve ? float.NegativeInfinity : Reserve, share = ArmLimits.Keep(pose.Angles).Most;
        if (Near(before, pose) && (share < .95f || share < ArmLimits.Keep(Pose.Angles).Most)) {
            if (Judge(frame, seat, pose, body, own, need, MathF.Min(HandEase, palmRoom), out var lies) && handFingers >= MathF.Min(FingerLow, fingerRoom)) {
                Accept(pose, lies);
                return true;
            }
        }
        return sinking = false;
    }

    // All choices together, all but the elbow's, and the elbow's alone.
    ArmSetting Step(in ArmFrame frame, in Seat seat, float most, in ArmSetting s, float seconds, IBodyClearance? body, ReadOnlySpan<Part> own) {
        var better = Better(frame, seat, most, s, seconds, body, own);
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

    // Whether an arm may be: under the outer bounds, with so much room off the body, no deeper than any may be, and the hand with it. The hand
    // needs none to spare to stay as it is: it lies on the skin.
    bool Judge(in ArmFrame frame, in Seat seat, in ArmPose pose, IBodyClearance body, ReadOnlySpan<Part> own, float need, float needHand, out Lying lies) {
        lies = default;
        if (!pose.Reaches || !(ArmLimits.Keep(pose.Angles).Most <= 1)) return false;
        lies = ArmIn(frame, pose, body, own, need);
        return lies.Room >= need && lies.Spare >= left && HandRoom(frame, seat, pose.Setting, body, own, needHand) >= needHand;
    }

    // One step downhill in comfort, each choice by its own parabola and at its own pace. With a body, in comfort and depth together.
    ArmSetting Better(in ArmFrame frame, in Seat seat, float most, in ArmSetting s, float seconds, IBodyClearance? body, ReadOnlySpan<Part> own) {
        float at = CostAt(frame, seat, s, body, own);
        if (!float.IsFinite(at)) at = 1e6f;
        // A tenth of the way in a sixtieth of a second, so it settles without a kick.
        float share = 1 - MathF.Exp(-Comfort * seconds);
        float turn = Math.Clamp(share * Downhill(frame, seat, s, at, 0, 3, body, own), -TurnSpeed * seconds, TurnSpeed * seconds);
        float swing = Math.Clamp(share * Downhill(frame, seat, s, at, 1, 4, body, own), -SwingSpeed * seconds, SwingSpeed * seconds);
        float raise = Math.Clamp(share * (body == null ? -s.Raise : Downhill(frame, seat, s, at, 2, 3, body, own)), -CollarSpeed * seconds, CollarSpeed * seconds);
        float forward = Math.Clamp(share * (body == null ? -s.Forward : Downhill(frame, seat, s, at, 3, 3, body, own)), -CollarSpeed * seconds, CollarSpeed * seconds);
        // The hand of a resting one stays as it lies: only the arm goes on.
        if (rests) return s with { Swing = s.Swing + swing, Raise = Math.Clamp(s.Raise + raise, -CollarMost, CollarMost), Forward = Math.Clamp(s.Forward + forward, -CollarMost, CollarMost) };
        // Come down gently when nothing presses.
        float lift = palmRoom > HandLoose ? MathF.Min(s.Lift, LiftSpeed * seconds) : 0;
        return new(Math.Clamp(s.Turn + turn, -most, most), s.Swing + swing, Math.Clamp(s.Raise + raise, -CollarMost, CollarMost), Math.Clamp(s.Forward + forward, -CollarMost, CollarMost), s.Lift - lift,
            Tipped(s.Pitch, level.X, seconds), Tipped(s.Rock, level.Y, seconds));
    }

    float Downhill(in ArmFrame frame, in Seat seat, in ArmSetting s, float at, int which, float h, IBodyClearance? body, ReadOnlySpan<Part> own) {
        float up = CostAt(frame, seat, Moved(s, which, h), body, own), down = CostAt(frame, seat, Moved(s, which, -h), body, own);
        if (!float.IsFinite(up) || !float.IsFinite(down)) return 0;
        float curve = up - 2 * at + down, slope = (up - down) / 2;
        // Too small a gain is no reason to move.
        float way = curve > 1e-4f ? -slope / curve * h : -MathF.Sign(slope) * 30;
        if (rests) return way - Math.Clamp(way, -Slackness, Slackness);
        return MathF.Abs(way) < 1.5f ? 0 : way;
    }

    static ArmSetting Moved(in ArmSetting s, int which, float by) => which switch {
        0 => s with { Turn = s.Turn + by }, 1 => s with { Swing = s.Swing + by }, 2 => s with { Raise = s.Raise + by }, _ => s with { Forward = s.Forward + by }
    };

    float CostAt(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance? body, ReadOnlySpan<Part> own) {
        var pose = ArmPose.Build(rig, frame, seat, s);
        return !pose.Reaches ? float.PositiveInfinity : Total(pose, body == null ? default : ArmIn(frame, pose, body, own));
    }

    static readonly float[] lower = [.001f, .003f];
    static readonly float[] reseats = [3, -3, 6, -6, 10, -10, 14, -14];
    // Swing, raise, forward in degrees and lift in metres.
    static readonly Vector4[] climbs = [new(2, 0, 0, 0), new(-2, 0, 0, 0), new(0, 2, 0, 0), new(0, -2, 0, 0), new(0, 0, 2, 0), new(0, 0, -2, 0),
        new(0, 0, 0, .002f), new(5, 0, 0, 0), new(-5, 0, 0, 0), new(3, 3, 0, 0), new(-3, 3, 0, 0), new(3, -3, 0, 0), new(-3, -3, 0, 0)];
    readonly ArmSetting[] seats = new ArmSetting[8];
    readonly float[] seatRoom = new float[8];

    // The held arm failed. From where it is, climb out of the body until an arm passes, all within a step of the
    // last pose. When this turn of the hand has none, the same from the turns beside it, the most promising first.
    bool Repair(in ArmFrame frame, in Seat seat, float most, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before,
        ref ArmSetting s, ref ArmPose pose, ref Lying lies) {
        int stop = Queries + repairs, count = 0;
        if (Lies(frame, seat, s, body, own, stop, out var hand)) {
            float at = Beside(frame, seat, hand, body, own, before, out var there, out var lie);
            if (Climb(frame, seat, body, own, before, hand, there, lie, at, stop, ref s, ref pose, ref lies)) return true;
        }
        foreach (float by in reseats) {
            if (Queries >= stop) break;
            float turn = Math.Clamp(s.Turn + by, -most, most);
            if (turn == s.Turn) continue;
            // By the arm alone: seating a hand costs many times as much.
            seats[count] = s with { Turn = turn };
            seatRoom[count] = -Beside(frame, seat, seats[count], body, own, before, out _, out _);
            count++;
        }
        Array.Sort(seatRoom, seats, 0, count);
        for (int i = 0; i < count && Queries < stop; i++) {
            if (!Lies(frame, seat, seats[i], body, own, stop, out hand)) continue;
            float at = Beside(frame, seat, hand, body, own, before, out var there, out var lie);
            if (Climb(frame, seat, body, own, before, hand, there, lie, at, stop, ref s, ref pose, ref lies)) return true;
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

    // How much deeper the arm may go, in metres. Further than a step from the last pose or past a joint's limit: by how much, as less
    // than any near miss has.
    float Beside(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before, out ArmPose there, out Lying lies) {
        there = ArmPose.Build(rig, frame, seat, s);
        lies = default;
        if (!there.Reaches) return float.NegativeInfinity;
        float moved = MathF.Max(Vector3.Distance(before.ElbowAt, there.ElbowAt), Vector3.Distance(before.WristAt, there.WristAt)) - JumpMost;
        float past = MathF.Max(moved, (ArmLimits.Keep(there.Angles).Most - 1) * .1f);
        if (past > 0) return -JointMiss - past;
        lies = ArmIn(frame, there, body, own);
        return lies.Spare;
    }

    bool Climb(in ArmFrame frame, in Seat seat, IBodyClearance body, ReadOnlySpan<Part> own, in ArmPose before, ArmSetting at, ArmPose there, Lying lie, float got,
        int stop, ref ArmSetting s, ref ArmPose pose, ref Lying lies) {
        for (int move = 0; got < left;) {
            if (move == climbs.Length || Queries >= stop) return false;
            var by = climbs[move];
            var tried = at with { Swing = at.Swing + by.X, Raise = Math.Clamp(at.Raise + by.Y, -CollarMost, CollarMost), Forward = Math.Clamp(at.Forward + by.Z, -CollarMost, CollarMost), Lift = MathF.Min(at.Lift + by.W, LiftMost) };
            float more = Beside(frame, seat, tried, body, own, before, out var next, out var nextLie);
            if (more > got + 1e-4f) (at, there, lie, got) = (tried, next, nextLie, more); // and on in the same way
            else move++;
        }
        if (HandRoom(frame, seat, at, body, own) < 0) return false;
        (s, pose, lies) = (at, there, lie);
        return true;
    }

    // ---- the body

    /// <summary>An arm against the body, metres. Room: the least of any limb, less what may press in; Bare: the same without what the wrist is
    /// spared; Spare: how much deeper one may be taken; Price: what its depth costs.</summary>
    readonly record struct Lying(float Room, float Bare, float Spare, float Price);

    // Stops at the first limb with less room than needed. Unknown answers count as no room at all.
    Lying ArmIn(in ArmFrame frame, in ArmPose pose, IBodyClearance body, ReadOnlySpan<Part> own, float need = float.NegativeInfinity) {
        float room = float.PositiveInfinity, bare = room, spare = room, price = 0;
        for (int i = 0; i < 3 && room >= need; i++) {
            var (sweep, press) = i switch { 0 => (pose.ForeSweep(rig, frame), ForePress), 1 => (pose.UpperSweep(rig, frame), UpperPress), _ => (pose.WristSweep(rig, frame), WristPress) };
            // By how deep it may be at most: a deeper one's answer only says that it is too deep.
            float more = Ask(body, sweep, own, Buried + Deeper + Give) - Deeper, at = more - Buried - Give + press;
            (bare, spare) = (MathF.Min(bare, at), MathF.Min(spare, more));
            // The wrist lies on the skin and keeps no reserve.
            if (i == 2) at += Reserve;
            room = MathF.Min(room, at);
            price += Price(at);
        }
        return new(room, bare, spare, price);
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
            float got = Ask(body, ArmPose.PalmSweep(rig, frame, limb, wrist, hand), own, PalmPress + soft + Give);
            if (got < room) (room, handTight) = (got, limb);
        }
        if (room >= 0 && room < need) return room;
        (handGrip, handSound, handShut) = (grip, sound, shut);
        handFingers = float.PositiveInfinity;
        for (int i = 0; i < ArmRig.Fingers && room >= 0; i++)
            if ((soft > 0 ? Stays(frame, i, ref handGrip[i], wrist, hand, body, own) : Bend(frame, i, ref handGrip[i], closing, wrist, hand, body, own)) ||
                model != null && Lent(frame, i, wrist, hand, body, own)) handFingers = MathF.Min(handFingers, bendRoom);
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

    // Whether a hand turned, tipped and lifted so may lie on the skin, with its fingers as held or open.
    bool Fits(in ArmFrame frame, in Seat seat, in ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, bool gently) {
        var hand = ArmPose.HandTurn(rig, seat, s);
        var wrist = ArmPose.WristOf(rig, frame, seat, s, hand);
        for (int i = 0; i < ArmRig.PalmLimbs; i++)
            if (Ask(body, ArmPose.PalmSweep(rig, frame, i, wrist, hand), own, PalmPress) < 0) return false;
        for (int i = 0; i < ArmRig.Fingers; i++) {
            var bend = gently ? grip[i] : default;
            if (!Bend(frame, i, ref bend, 0, wrist, hand, body, own)) return false;
        }
        return true;
    }

    // A palm that had to be lifted may lie lower tipped otherwise than level: with the fingers up beside a breast, or over the edge it lies on. A tip
    // with which it does is taken and tried again, down to where none helps.
    void Lower(in ArmFrame frame, in Seat seat, ref ArmSetting s, IBodyClearance body, ReadOnlySpan<Part> own, int stop) {
        for (float by = TipMost; by >= TipLeast; by /= 2)
            for (int way = 0, vain = 0; vain < 4 && s.Lift > Hover && Queries < stop; way = (way + 1) % 4) {
                float more = way % 2 == 0 ? by : -by;
                var tried = Down(s) with { Pitch = s.Pitch + (way < 2 ? more : 0), Rock = s.Rock + (way < 2 ? 0 : more) };
                if (MathF.Max(MathF.Abs(tried.Pitch), MathF.Abs(tried.Rock)) > TiltMost || !Fits(frame, seat, tried, body, own, false)) {
                    vain++;
                    continue;
                }
                do s = tried;
                while (s.Lift > 0 && Fits(frame, seat, tried = Down(s), body, own, false));
                vain = 0;
            }

        static ArmSetting Down(in ArmSetting s) => s with { Lift = MathF.Max(s.Lift - Hover, 0) };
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
                room = MathF.Min(room, Ask(body, ArmPose.PalmSweep(rig, frame, i, wrist, hand), own, PalmPress + (gently ? soft : 0)));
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
                fits = gently && soft > 0 ? Stays(frame, i, ref bend, wrist, hand, body, own) : Bend(frame, i, ref bend, 0, wrist, hand, body, own);
            }
            if (fits) {
                if (!gently) Lower(frame, seat, ref s, body, own, stop);
                seated = s;
                return true;
            }
            if (s.Lift == LiftMost) return false;
            s = s with { Lift = MathF.Min(s.Lift + forFingers, LiftMost) };
        }
        return false;
    }
}
