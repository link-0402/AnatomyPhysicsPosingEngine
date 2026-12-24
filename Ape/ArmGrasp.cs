using System.Numerics;

namespace Ape;

/// <summary>
/// A tube as it is posed now, in the common space: the middles and radii of its rings from root to tip, the last one where the round
/// end begins. Filled every frame, from a <see cref="BodyTube"/> or by hand. Allocates only when made.
/// </summary>
public sealed class GraspTube {
    readonly Vector3[] at;
    readonly float[] radius, start;
    int count;

    public GraspTube(int most = 64) {
        at = new Vector3[Math.Max(most, 2)];
        radius = new float[at.Length];
        start = new float[at.Length];
    }

    /// <summary>Rings in it. Under two, it is no tube.</summary>
    public int Count => count;
    /// <summary>Metres from the first ring's middle to the tip, round end included.</summary>
    public float Length => count < 2 ? 0 : start[count - 1] + radius[count - 1];

    public void Clear() => count = 0;

    /// <summary>The next ring toward the tip. One that does not lie further on than the last, or beyond room, is left out.</summary>
    public void Add(Vector3 middle, float ringRadius) {
        if (count == at.Length || !(ringRadius > 0) || !float.IsFinite(middle.LengthSquared() + ringRadius)) return;
        if (count > 0 && !(Vector3.Distance(at[count - 1], middle) > 1e-4f)) return;
        start[count] = count == 0 ? 0 : start[count - 1] + Vector3.Distance(at[count - 1], middle);
        (at[count], radius[count]) = (middle, ringRadius);
        count++;
    }

    /// <summary>
    /// The tube with the body's bones at these places. Its tip is the end of a round cap as wide as the last ring.
    /// </summary>
    /// <returns>False when it has fewer than two rings.</returns>
    public bool Set(BodyTube tube, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld) {
        Clear();
        float size = MathF.Cbrt(MathF.Abs(modelToWorld.GetDeterminant()));
        foreach (var ring in tube.Rings) {
            var (middle, r) = ring.At(model);
            Add(Vector3.Transform(middle, modelToWorld), r * size);
        }
        if (count < 2) return false;
        var tip = Vector3.Transform(tube.Tip.At(model).At, modelToWorld);
        var last = at[count - 1];
        float r0 = radius[count - 1], far = Vector3.Distance(last, tip);
        if (far > r0) Add(tip - (tip - last) / far * r0, r0);
        return count >= 2;
    }

    /// <summary>The place a share of the way along, the way the tube runs there (smooth over its joints), and its radius.</summary>
    public (Vector3 At, Vector3 Way, float Radius) At(float share) {
        if (count < 2) return (default, default, float.NaN);
        float along = Math.Clamp(share, 0, 1) * Length;
        along = MathF.Min(along, start[count - 1]);
        int i = 0;
        while (i < count - 2 && start[i + 1] < along) i++;
        float t = Math.Clamp((along - start[i]) / MathF.Max(start[i + 1] - start[i], 1e-6f), 0, 1);
        var place = Vector3.Lerp(at[i], at[i + 1], t);
        var way = Vector3.Normalize(Vector3.Lerp(Way(i), Way(i + 1), t));
        return (place, way, float.Lerp(radius[i], radius[i + 1], t));

        // At a ring between the pieces either side of it.
        Vector3 Way(int ring) {
            var before = ring > 0 ? Vector3.Normalize(at[ring] - at[ring - 1]) : default;
            var after = ring < count - 1 ? Vector3.Normalize(at[ring + 1] - at[ring]) : default;
            return Vector3.Normalize(before + after);
        }
    }

    /// <summary>How far a point is from the tube's skin, negative inside. A tapered piece is taken as its rings' radii blended.</summary>
    public float Gap(Vector3 p) {
        float least = float.PositiveInfinity;
        for (int i = 0; i + 1 < count; i++) {
            var a = at[i];
            var ab = at[i + 1] - a;
            float t = Math.Clamp(Vector3.Dot(p - a, ab) / ab.LengthSquared(), 0, 1);
            least = MathF.Min(least, Vector3.Distance(p, a + ab * t) - float.Lerp(radius[i], radius[i + 1], t));
        }
        return least;
    }

    /// <summary>
    /// The least gap of a limb: at the nearest points of its line and of each piece's middle line, the radii there taken off.
    /// Where both taper, the true least lies a little beside that, by far less than a millimetre.
    /// </summary>
    public float Gap(in Sweep sweep) {
        float least = float.PositiveInfinity;
        for (int i = 0; i + 1 < count; i++) {
            least = MathF.Min(least, Gap(sweep, new(at[i], at[i + 1], radius[i], radius[i + 1])));
        }
        return least;
    }

    /// <summary>The gap between two limbs, likewise.</summary>
    internal static float Gap(in Sweep a, in Sweep b) {
        var (s, t) = Nearest(a.A, a.B, b.A, b.B);
        float apart = Vector3.Distance(Vector3.Lerp(a.A, a.B, s), Vector3.Lerp(b.A, b.B, t));
        return apart - float.Lerp(b.RadiusA, b.RadiusB, t) - float.Lerp(a.RadiusA, a.RadiusB, s);
    }

    // Where two pieces of line come nearest, as shares of each (Ericson, Real-Time Collision Detection, 5.1.9).
    static (float S, float T) Nearest(Vector3 p1, Vector3 q1, Vector3 p2, Vector3 q2) {
        Vector3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
        float a = d1.LengthSquared(), e = d2.LengthSquared(), f = Vector3.Dot(d2, r);
        const float tiny = 1e-12f;
        if (a <= tiny) return (0, e <= tiny ? 0 : Math.Clamp(f / e, 0, 1));
        float c = Vector3.Dot(d1, r);
        if (e <= tiny) return (Math.Clamp(-c / a, 0, 1), 0);
        float b = Vector3.Dot(d1, d2), under = a * e - b * b;
        float s = under > tiny ? Math.Clamp((b * f - c * e) / under, 0, 1) : 0;
        float t = (b * s + f) / e;
        if (t < 0) return (Math.Clamp(-c / a, 0, 1), 0);
        if (t > 1) return (Math.Clamp((b - c) / a, 0, 1), 1);
        return (s, t);
    }
}

/// <summary>An opening in the common space: where it is on the skin, the way into the body, and how wide it is to each side.</summary>
public readonly record struct GraspOpening(Vector3 Entry, Vector3 In, float HalfWidth) {
    /// <summary>The opening with the body's bones at these places, going in against the way its skin faces.</summary>
    public static GraspOpening From(BodyOpening opening, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld) {
        var (at, facing) = opening.Spot.At(model);
        float size = MathF.Cbrt(MathF.Abs(modelToWorld.GetDeterminant()));
        float half = opening.HalfWidth(model, at, facing);
        return new(Vector3.Transform(at, modelToWorld), -Vector3.Normalize(Vector3.TransformNormal(facing, modelToWorld)),
            (float.IsFinite(half) ? half : .006f) * size);
    }
}

/// <summary>What a grasp chose, in degrees: round the tube or about the way in, how far the inserted fingers bend at their knuckles, and the arm's three.</summary>
public readonly record struct GraspSetting(float Around, float Knuckle, float Swing, float Raise, float Forward);

/// <summary>
/// A grasp in the numbers another machine needs to make it again from its own measure of the tube or the opening, without a search
/// and without a mesh. The place along the tube or the depth comes from the stroke there. Hold: the hand's point that lies on the
/// tube's skin or at the depth, in the hand's frame, as the mesh puts it; Turn: how the hand lies in the frame of what it holds.
/// Along: the place along the tube the grip was told for, so that the fingers can follow its girth elsewhere; NaN: they stay as told.
/// </summary>
public readonly record struct GraspTold(GraspSetting Setting, int Inserted, Grip Grip, Quaternion Turn, Vector3 Hold, float Along = float.NaN);

/// <summary>
/// A hand that holds by the shape of what it holds, not by lying on skin: round a tube (a shaft), or with fingers into an opening. The
/// hand follows from a few numbers exactly, the fingers round a tube from the tube itself; only the arm and the rest of the hand are
/// searched and tested against the bodies. Once held, the hand is where it is asked to be every frame, and the choices change at limited
/// speeds: a little in the body is better than an arm that jumps out of it. One instance per hand. Allocates only when made, and when
/// the parts to leave out grow.
/// </summary>
public sealed class ArmGrasp {
    // Where the tube lies across the palm: a share of the way from its heel to the knuckles, at the fingers' root.
    const float GripAt = .8f;
    // Metres the tube's skin gives under the palm and the fingers.
    const float TubePress = .001f;
    // The most a finger bends round a tube, degrees, at its first joint and its second, opening at most OpenMost; the opposed thumb likewise.
    const float FirstMost = 90, SecondMost = 110, OpenMost = 24, ThumbFirst = 90, ThumbSecond = 70, ThumbOpen = 45;
    // An inserted finger's channel: this much wider than the opening, and from this far outside it.
    const float ChannelMore = .01f, ChannelOut = .015f;
    // The other fingers when one is in: curled, opened as far as they have to be.
    static readonly Vector2 Curled = new(60, 80), ThumbRest = new(10, 10);
    const float Reserve = .003f; // metres an arm has to spare to be clear
    const float Deepest = .03f;  // metres past what may press in that a new grasp may be in the body where none is clear
    const float Firm = .012f;    // metres a limb is in the body that cost twice what an elbow swung out 90 degrees does; twice as deep costs three times that
    const int Limbs = 3, Arounds = 24, Swings = 25;
    static readonly float[] knuckles = [0, 30, 60, 75, 90];
    static readonly Vector2[] collars = [new(0, 0), new(10, 0), new(-10, 0), new(0, 10), new(0, -10), new(10, 10), new(-10, -10), new(10, -10), new(-10, 10)];
    // The smallest first.
    static readonly Vector4[] climbs = [new(2, 0, 0, 0), new(-2, 0, 0, 0), new(0, 2, 0, 0), new(0, -2, 0, 0), new(0, 0, 2, 0), new(0, 0, -2, 0),
        new(0, 0, 0, 2), new(0, 0, 0, -2), new(0, 0, 4, 0), new(0, 0, -4, 0), new(0, 0, 0, 4), new(0, 0, 0, -4),
        new(5, 0, 0, 0), new(-5, 0, 0, 0), new(0, 5, 0, 0), new(0, -5, 0, 0), new(5, 5, 0, 0), new(-5, -5, 0, 0), new(5, -5, 0, 0), new(-5, 5, 0, 0),
        new(10, 0, 0, 0), new(-10, 0, 0, 0), new(0, 10, 0, 0), new(0, -10, 0, 0), new(20, 0, 0, 0), new(-20, 0, 0, 0)];
    const float AgainAfter = 1; // seconds before a refused grasp is looked for again
    const float Moved = .02f;   // metres the ask moves before a refused grasp is looked for again at once
    const float Scan = 6;       // degrees a finger closes between looks for the first touch: a finger may pass a tube by
    const float AroundSpeed = 90, SwingSpeed = 120, CollarSpeed = 30; // the most a held choice changes, degrees a second
    const float FingerSpeed = 240; // and a finger's bend
    const float Settling = 4;   // the share a second of the way left that they go
    const float Worth = .05f;   // what other choices have to be better by, so that the goal does not go to and fro between two alike
    const float Hitch = .1f;    // the most seconds a frame counts for while holding
    const float Lately = 15;    // seconds at least that a place the hand was asked to be at counts for its choices: the slowest strokes take 6
    const float Blend = .05f;   // metres from the pivot's line within which round counts from the body's front
    const float Past = 1000;    // what an arm past what may be kept costs, before how far past

    enum Kind { None, Tube, Finger }

    readonly ArmRig rig;
    readonly GraspSetting[] option = new GraspSetting[Arounds * 5 * Swings * 9];
    readonly float[] cost = new float[Arounds * 5 * Swings * 9];
    Part[] leave = new Part[8];
    int leaveCount;
    int options, next;
    bool searching, held, refused, built, pressing, again; // pressing: none was clear, looking for the one least in the way
    float since, refusedAt, bestCost;
    Grip guess; // the fingers round the tube while choices are weighed, much the same all round it
    Kind kind;
    GraspSetting setting, aim, goal; // what is held, what it goes toward, and what that goes toward: so it starts as softly as it stops
    int move;                   // the step from the goal to try next
    bool half;                  // it was tried at one end of the stroke, with this gain
    float gained;
    // What is held, and the place along the tube or the depth asked for. Along: where the hand is made. HoldAt: how the held hand
    // lies on what it holds.
    GraspTube? tube;
    bool toTip;
    GraspOpening opening;
    int inserted;
    float asked, along;
    Placed holdAt, judged;
    // The least and the most asked for since a while ago, and in the while before that.
    float least, most, leastBefore, mostBefore, begun;

    public ArmState State { get; private set; }
    /// <summary>The last pose, in the body space of the frame it was made for.</summary>
    public ArmPose Pose { get; private set; }
    /// <summary>The held choices.</summary>
    public GraspSetting Setting => setting;
    /// <summary>
    /// Where the held hand is: the share along the tube, or the depth. The one asked for, or as near to it as the arm's length and
    /// joints allow.
    /// </summary>
    public float Along { get; private set; }
    /// <summary>The held arm's least room off the bodies, metres, less what may press in: negative by how deep it is in one.</summary>
    public float Room { get; private set; }
    /// <summary>Body queries made by the last call.</summary>
    public int Queries { get; private set; }

    public ArmGrasp(ArmRig rig) => this.rig = rig;

    /// <summary>Let go. The next call searches anew.</summary>
    public void Release() {
        held = searching = refused = again = false;
        State = ArmState.None;
    }

    /// <summary>
    /// A hand round a tube at a share of the way along it, the thumb toward its tip or its root.
    /// </summary>
    /// <param name="frame">This frame's body, read by the rig.</param>
    /// <param name="body">Everything the arm may meet.</param>
    /// <param name="own">This arm's parts.</param>
    /// <param name="tubeParts">The tube's own parts in the body (its region, <see cref="BodyData.Shaft"/>): left out, the tube itself
    /// stands for them. Empty when it is not in the body.</param>
    /// <param name="queries">About how many body queries a search may make in this call.</param>
    public ArmState Tube(in ArmFrame frame, GraspTube tube, float share, bool thumbToTip, IBodyClearance body, ReadOnlySpan<Part> own,
        ReadOnlySpan<Part> tubeParts, float seconds, int queries = 60) {
        Queries = 0;
        if (kind != Kind.Tube || toTip != thumbToTip) Release();
        (kind, this.tube, asked, toTip) = (Kind.Tube, tube, Math.Clamp(share, 0, 1), thumbToTip);
        if (!frame.IsValid || tube.Count < 2 || !float.IsFinite(share)) return State = ArmState.None;
        Leave(own, tubeParts);
        return Run(frame, body, seconds, queries);
    }

    /// <summary>
    /// Fingers into an opening to a depth, metres past its entry. Inserted: a mask of the fingers that go in, index finger first, the
    /// thumb never; the rest of the hand stays outside.
    /// </summary>
    public ArmState Finger(in ArmFrame frame, in GraspOpening opening, float depth, int inserted, IBodyClearance body, ReadOnlySpan<Part> own,
        float seconds, int queries = 60) {
        Queries = 0;
        inserted &= 0b1111;
        if (kind != Kind.Finger || this.inserted != inserted) Release();
        (kind, this.opening, asked, this.inserted) = (Kind.Finger, opening, depth, inserted);
        float way = opening.In.Length();
        if (!frame.IsValid || inserted == 0 || !(way > 1e-6f) || !float.IsFinite(depth + opening.Entry.LengthSquared() + opening.HalfWidth))
            return State = ArmState.None;
        this.opening = opening with { In = opening.In / way, HalfWidth = MathF.Max(opening.HalfWidth, 0) };
        Leave(own, default);
        return Run(frame, body, seconds, queries);
    }

    /// <summary>The held grasp, for another machine.</summary>
    public GraspTold Tell() => new(setting, kind == Kind.Finger ? inserted : 0, Pose.Grip, holdAt.Turn, holdAt.Point, kind == Kind.Tube ? Along : float.NaN);

    void Leave(ReadOnlySpan<Part> own, ReadOnlySpan<Part> more) {
        if (leave.Length < own.Length + more.Length) leave = new Part[own.Length + more.Length];
        own.CopyTo(leave);
        more.CopyTo(leave.AsSpan(own.Length));
        leaveCount = own.Length + more.Length;
    }

    ReadOnlySpan<Part> Left => leave.AsSpan(0, leaveCount);

    ArmState Run(in ArmFrame frame, IBodyClearance body, float seconds, int queries) {
        if (held) {
            return State = Hold(frame, body, seconds > 0 ? MathF.Min(seconds, Hitch) : 0);
        }
        along = asked;
        if (refused) {
            since += Math.Max(seconds, 0);
            // Again after a while, or at once when somewhere else is asked for. Meanwhile it stays refused, not searching.
            if (since < AgainAfter && MathF.Abs(asked - refusedAt) < Unit(Moved)) return State = ArmState.Refused;
            (refused, again) = (false, true);
        }
        var state = Search(frame, body, queries);
        if (state == ArmState.Held) again = false;
        return State = state == ArmState.Searching && again ? ArmState.Refused : state;
    }

    /// <summary>Metres as the place along: a share of the tube's length, or a depth.</summary>
    float Unit(float metres) => kind == Kind.Tube ? metres / MathF.Max(tube!.Length, 1e-3f) : metres;

    // ---- the hand from its numbers

    /// <summary>The hand for these choices, in body space, with the fingers that follow from them alone. False: no such hand.</summary>
    bool Hand(in ArmFrame frame, in GraspSetting s, out Vector3 wrist, out Quaternion hand, ref Grip grip, bool wrap = true) {
        return kind == Kind.Tube ? TubeHand(rig, frame, tube!, along, toTip, s, null, out wrist, out hand, ref grip, out judged, wrap)
                                 : FingerHand(rig, frame, opening, along, inserted, s, null, out wrist, out hand, ref grip, out judged);
    }

    /// <summary>
    /// How the hand lies in the frame of what it holds (round a tube: X along its skin the way the fingers wrap, Y in to its middle;
    /// in an opening: X the way in, Y to the side the choice of round gives), and the hand's point placed there, in its own frame.
    /// Spread: how far the inserted fingers lie off their middle line, metres.
    /// </summary>
    readonly record struct Placed(Quaternion Turn, Vector3 Point, float Spread = 0);

    /// <summary>Across the hand from its little finger toward its thumb's side, in the hand's frame, unit.</summary>
    static Vector3 Across(ArmRig rig) =>
        Vector3.Normalize(Vector3.Cross(Vector3.Normalize(rig.PalmPoint - rig.PalmSide * Vector3.Dot(rig.PalmPoint, rig.PalmSide)), rig.PalmSide)) * rig.ThumbSide;

    /// <summary>The way round the tube or about the way in that the choice of round is counted from: toward the collarbone's pivot.</summary>
    static Vector3 Toward(in ArmFrame frame, Vector3 at, Vector3 way) {
        var to = frame.Pivot - at;
        to -= way * Vector3.Dot(to, way);
        // Near the pivot's line the way to it turns fast: there it is blended into the body's front, so that it turns smoothly.
        var front = Vector3.Transform(Vector3.UnitZ, frame.Turn);
        front -= way * Vector3.Dot(front, way);
        if (front.LengthSquared() < 1e-4f) {
            front = Vector3.Transform(Vector3.UnitY, frame.Turn);
            front -= way * Vector3.Dot(front, way);
        }
        front = Vector3.Normalize(front);
        to += front * MathF.Max(0, Blend - to.Length());
        return Vector3.Normalize(to.LengthSquared() > 1e-10f ? to : front);
    }

    /// <param name="told">How the hand lies, as another machine measured it; null: measured here.</param>
    static bool TubeHand(ArmRig rig, in ArmFrame frame, GraspTube tube, float share, bool toTip, in GraspSetting s, Placed? told,
        out Vector3 wrist, out Quaternion hand, ref Grip grip, out Placed placed, bool wrap = true) {
        (wrist, hand, placed) = (default, Quaternion.Identity, default);
        var (at, way, radius) = tube.At(share);
        if (!float.IsFinite(radius)) return false;
        // The palm on the side toward the shoulder at no turn, its fingers on round the tube.
        var radial = Vector3.Transform(Toward(frame, at, way), Quaternion.CreateFromAxisAngle(way, s.Around * ArmRig.Degree));
        var place = ArmRig.Basis(Vector3.Cross(way, radial), -radial);
        if (told is { } given) placed = given;
        else {
            // The palm's slant on the tube; the other way round the tube (half a turn about the way in) for the thumb the other way.
            var turn = rig.PalmTurn;
            if (Vector3.Dot(Vector3.Transform(Across(rig), place * turn), way) < 0 == toTip) turn = new Quaternion(0, 1, 0, 0) * turn;
            placed = new(turn, TubeContact(rig, frame));
        }
        hand = Quaternion.Normalize(Quaternion.Conjugate(frame.Turn) * place * placed.Turn);
        wrist = frame.ToBody(at + radial * (radius - TubePress)) - Vector3.Transform(placed.Point, hand);
        if (wrap) Wrap(rig, frame, tube, wrist, hand, ref grip);
        return true;
    }

    /// <summary>In the hand's frame: where the tube touches the palm's skin.</summary>
    internal static Vector3 TubeContact(ArmRig rig, in ArmFrame frame) {
        var limb = rig.HandLimbs[1];
        var normal = Vector3.Transform(Vector3.UnitY, Quaternion.Inverse(rig.PalmTurn));
        return Vector3.Lerp(limb.A, limb.B, GripAt) * frame.AlongHand + normal * float.Lerp(limb.RadiusA, limb.RadiusB, GripAt) * frame.ThickHand;
    }

    /// <summary>
    /// Each finger round the tube, the thumb opposed: the first joint until its part touches, then the second. The thumb comes last
    /// and stops on the fingers too, where they are already round a thin tube.
    /// </summary>
    static void Wrap(ArmRig rig, in ArmFrame frame, GraspTube tube, Vector3 wrist, Quaternion hand, ref Grip grip) {
        Span<Sweep> fingers = stackalloc Sweep[(ArmRig.Fingers - 1) * 2];
        for (int f = 0; f < ArmRig.Fingers; f++) {
            bool thumb = f == ArmRig.Fingers - 1;
            var over = thumb ? fingers : default;
            float open = thumb ? ThumbOpen : OpenMost, most1 = thumb ? ThumbFirst : FirstMost, most2 = thumb ? ThumbSecond : SecondMost;
            // The first joint, open as far as needed, until either part touches, the rest straight on; then the second until the rest does.
            float first = Touch(rig, frame, tube, over, f, false, 0, -open, most1, wrist, hand);
            float second = Touch(rig, frame, tube, over, f, true, first, 0, most2, wrist, hand);
            grip[f] = new(first, second);
            for (int part = 0; part < 2 && !thumb; part++) fingers[f * 2 + part] = ArmPose.FingerSweep(rig, frame, f, part, grip[f], wrist, hand);
        }
    }

    // The least gap, to the tube and to the limbs over it, of the parts that one joint moves: both for the first, the rest for the second.
    static float FingerGap(ArmRig rig, in ArmFrame frame, GraspTube tube, ReadOnlySpan<Sweep> over, int f, bool second, Vector2 bend, Vector3 wrist, Quaternion hand) {
        float gap = float.PositiveInfinity;
        for (int part = second ? 1 : 0; part < 2; part++) {
            var limb = ArmPose.FingerSweep(rig, frame, f, part, bend, wrist, hand, true);
            gap = MathF.Min(gap, tube.Gap(limb));
            foreach (var other in over) gap = MathF.Min(gap, GraspTube.Gap(limb, other));
        }
        return gap + TubePress;
    }

    /// <summary>
    /// The first bend of one joint from <paramref name="low"/> on (the second joint when <paramref name="second"/>, the other held at
    /// <paramref name="other"/>) at which the finger touches the tube or a limb over it; <paramref name="high"/> when it touches nowhere. A finger can
    /// pass a tube by, clear before and after, so the way is walked in steps of <see cref="Scan"/> and the step it touches in halved.
    /// </summary>
    static float Touch(ArmRig rig, in ArmFrame frame, GraspTube tube, ReadOnlySpan<Sweep> over, int f, bool second, float other, float low, float high, Vector3 wrist, Quaternion hand) {
        if (FingerGap(rig, frame, tube, over, f, second, Bend(low), wrist, hand) <= 0) return low;
        for (float clear = low; clear < high;) {
            float to = MathF.Min(clear + Scan, high);
            if (FingerGap(rig, frame, tube, over, f, second, Bend(to), wrist, hand) > 0) {
                clear = to;
                continue;
            }
            for (int i = 0; i < 9; i++) {
                float mid = (clear + to) / 2;
                if (FingerGap(rig, frame, tube, over, f, second, Bend(mid), wrist, hand) > 0) clear = mid;
                else to = mid;
            }
            return clear;
        }
        return high;

        Vector2 Bend(float v) => second ? new(other, v) : new(v, other);
    }

    /// <param name="told">How the hand lies, as another machine measured it; null: measured here.</param>
    static bool FingerHand(ArmRig rig, in ArmFrame frame, in GraspOpening opening, float depth, int inserted, in GraspSetting s, Placed? told,
        out Vector3 wrist, out Quaternion hand, ref Grip grip, out Placed placed) {
        (wrist, hand, placed) = (default, Quaternion.Identity, default);
        // The inserted fingers straight on from their knuckles, bent there by the choice: their line goes along the way in. Built
        // with the wrist at the body's origin and the hand unturned, so that back in body space they are in the hand's own frame.
        Vector3 knuckle = default, tip = default;
        int n = 0;
        for (int f = 0; f < ArmRig.Fingers - 1; f++) {
            if ((inserted >> f & 1) == 0) continue;
            var bend = new Vector2(s.Knuckle, 0);
            grip[f] = bend;
            n++;
            if (told != null) continue;
            var root = ArmPose.FingerSweep(rig, frame, f, 0, bend, default, Quaternion.Identity);
            var end = ArmPose.FingerSweep(rig, frame, f, 1, bend, default, Quaternion.Identity);
            var (a, b) = (frame.ToBody(end.A), frame.ToBody(end.B));
            knuckle += frame.ToBody(root.A);
            tip += b + Vector3.Normalize(b - a) * end.RadiusB;
        }
        if (n == 0) return false;
        if (told is { } given) placed = given;
        else {
            // The fingers' line, and across the hand square to it: the knuckles bend about that, so it stays square at any bend.
            var u = tip - knuckle;
            if (!(u.LengthSquared() > 1e-8f)) return false;
            u = Vector3.Normalize(u);
            var across = Across(rig);
            across -= u * Vector3.Dot(across, u);
            if (across.LengthSquared() < 1e-6f) return false;
            // How far the fingers lie off their middle line, at their knuckles and their tips.
            (knuckle, tip) = (knuckle / n, tip / n);
            float spread = 0;
            for (int f = 0; f < ArmRig.Fingers - 1 && n > 1; f++) {
                if ((inserted >> f & 1) == 0) continue;
                var bend = new Vector2(s.Knuckle, 0);
                var end = ArmPose.FingerSweep(rig, frame, f, 1, bend, default, Quaternion.Identity);
                var (a, b) = (frame.ToBody(end.A), frame.ToBody(end.B));
                var off = frame.ToBody(ArmPose.FingerSweep(rig, frame, f, 0, bend, default, Quaternion.Identity).A) - knuckle;
                var offTip = b + Vector3.Normalize(b - a) * end.RadiusB - tip;
                spread = MathF.Max(spread, MathF.Max((off - u * Vector3.Dot(off, u)).Length(), (offTip - u * Vector3.Dot(offTip, u)).Length()));
            }
            float size = Vector3.Distance(frame.ToWorld(Vector3.UnitX), frame.ToWorld(default));
            placed = new(Quaternion.Inverse(ArmRig.Basis(u, Vector3.Normalize(across))), tip, spread * size);
        }
        var back = Quaternion.Conjugate(frame.Turn);
        var inward = Vector3.Normalize(Vector3.Transform(opening.In, back));
        var side = Vector3.Transform(Toward(frame, opening.Entry, opening.In), back);
        side = Vector3.Transform(side, Quaternion.CreateFromAxisAngle(inward, s.Around * ArmRig.Degree));
        hand = Quaternion.Normalize(ArmRig.Basis(inward, side) * placed.Turn);
        wrist = frame.ToBody(opening.Entry) + inward * depth - Vector3.Transform(placed.Point, hand);
        return true;
    }

    // ---- testing

    float Ask(IBodyClearance body, in Sweep sweep, float press) {
        Queries++;
        var c = body.Query(sweep, Left, press);
        float room = c.Gap - c.Error + press;
        return float.IsNaN(room) || room >= 0 && c.Quality != Quality.ProvenClear ? float.NegativeInfinity : room;
    }

    /// <summary>The same, and where there is none how deep it is in the body: what may press in is asked for as more than any depth.</summary>
    float Deep(IBodyClearance body, in Sweep sweep, float press) {
        Queries++;
        var c = body.Query(sweep, Left, 1);
        float room = c.Gap - c.Error + press;
        return float.IsFinite(room) ? room : -Deepest;
    }

    (Sweep Sweep, float Press) Limb(in ArmFrame frame, in ArmPose pose, int limb) => limb switch {
        0 => (pose.ForeSweep(rig, frame), ArmSolver.ForePress),
        1 => (pose.UpperSweep(rig, frame), ArmSolver.UpperPress),
        2 => (pose.WristSweep(rig, frame), ArmSolver.WristPress),
        _ => (ArmPose.PalmSweep(rig, frame, limb - Limbs, pose.WristAt, pose.Hand), ArmSolver.HandPress)
    };

    /// <summary>The arm's room off the bodies, and off the tube, metres. Stops below the reserve.</summary>
    float ArmRoom(in ArmFrame frame, in ArmPose pose, IBodyClearance body) {
        float room = float.PositiveInfinity;
        for (int i = 0; i < Limbs && room >= Reserve; i++) {
            var (sweep, press) = Limb(frame, pose, i);
            if (kind == Kind.Tube) room = MathF.Min(room, tube!.Gap(sweep) + press);
            if (room >= Reserve) room = MathF.Min(room, Ask(body, sweep, press));
        }
        return room;
    }

    /// <summary>
    /// What it costs the arm and the hand to be in the body. Little for a few millimetres, but never nothing, so that a clear arm wins
    /// where one is near; more and more for every one further. Stops at a cost of <paramref name="most"/> and below
    /// <paramref name="floor"/>, a room.
    /// </summary>
    /// <param name="room">The least of any limb, negative by how deep it is.</param>
    float InBody(in ArmFrame frame, in ArmPose pose, in Grip grip, IBodyClearance body, float most, float floor, out float room) {
        float price = 0;
        room = float.PositiveInfinity;
        for (int i = 0; i < Limbs + ArmRig.PalmLimbs && price < most && room >= floor; i++) {
            var (sweep, press) = Limb(frame, pose, i);
            float at = Deep(body, sweep, press);
            // The palm lies on the tube as it is, by the hand's shape and not by the choices.
            if (kind == Kind.Tube && i < Limbs) at = MathF.Min(at, tube!.Gap(sweep) + press);
            Count(at, i < Limbs ? Reserve : 0, ref price, ref room);
        }
        for (int f = 0; f < ArmRig.Fingers && price < most && room >= floor; f++) {
            if (kind == Kind.Finger && (inserted >> f & 1) == 0) {
                // It opens as far as it has to.
                float at = FingerDeep(frame, f, f == ArmRig.Fingers - 1 ? ThumbRest : Curled, pose, body);
                Count(at < 0 ? MathF.Max(at, FingerDeep(frame, f, default, pose, body)) : at, 0, ref price, ref room);
                continue;
            }
            for (int part = 0; part < 2; part++) {
                var sweep = ArmPose.FingerSweep(rig, frame, f, part, grip[f], pose.WristAt, pose.Hand, kind == Kind.Tube);
                if (kind == Kind.Finger && !Outside(sweep, out sweep)) continue;
                Count(Deep(body, sweep, ArmSolver.HandPress), 0, ref price, ref room);
            }
        }
        return price;

        // The arm's reserve counts as well: it goes a little clear, not just clear.
        static void Count(float at, float reserve, ref float price, ref float room) {
            room = MathF.Min(room, at);
            float deep = MathF.Max(reserve - at, 0) / Firm;
            price += deep + deep * deep;
        }
    }

    float FingerDeep(in ArmFrame frame, int f, Vector2 bend, in ArmPose pose, IBodyClearance body) =>
        MathF.Min(Deep(body, ArmPose.FingerSweep(rig, frame, f, 0, bend, pose.WristAt, pose.Hand), ArmSolver.HandPress),
            Deep(body, ArmPose.FingerSweep(rig, frame, f, 1, bend, pose.WristAt, pose.Hand), ArmSolver.HandPress));

    /// <summary>
    /// The hand's room off the bodies: the palm, and every finger. The tube itself is not asked about: palm and fingers lie on it; with fingers in, the inserted ones are tested only outside their channel, and the others open until they are clear.
    /// </summary>
    float HandRoom(in ArmFrame frame, Vector3 wrist, Quaternion hand, ref Grip grip, IBodyClearance body, float need) {
        float room = float.PositiveInfinity;
        for (int i = 0; i < ArmRig.PalmLimbs && room >= need; i++) {
            var palm = ArmPose.PalmSweep(rig, frame, i, wrist, hand);
            room = MathF.Min(room, Ask(body, palm, ArmSolver.HandPress));
        }
        for (int f = 0; f < ArmRig.Fingers && room >= need; f++) {
            if (kind == Kind.Finger && (inserted >> f & 1) != 0) {
                for (int part = 0; part < 2 && room >= need; part++)
                    if (Outside(ArmPose.FingerSweep(rig, frame, f, part, grip[f], wrist, hand), out var outside))
                        room = MathF.Min(room, Ask(body, outside, ArmSolver.HandPress));
                continue;
            }
            if (kind == Kind.Finger) {
                grip[f] = Opened(frame, f, wrist, hand, body, out float clear);
                room = MathF.Min(room, clear);
                continue;
            }
            for (int part = 0; part < 2 && room >= need; part++)
                room = MathF.Min(room, Ask(body, ArmPose.FingerSweep(rig, frame, f, part, grip[f], wrist, hand, kind == Kind.Tube), ArmSolver.HandPress));
        }
        return room;
    }

    /// <summary>A finger that is not in: curled, opened as far as it has to be to stay out of the body.</summary>
    Vector2 Opened(in ArmFrame frame, int f, Vector3 wrist, Quaternion hand, IBodyClearance body, out float room) {
        var curled = f == ArmRig.Fingers - 1 ? ThumbRest : Curled;
        room = FingerRoom(frame, f, curled, wrist, hand, body);
        if (room >= 0) return curled;
        float open = FingerRoom(frame, f, default, wrist, hand, body);
        if (!(open >= 0)) {
            room = open;
            return default;
        }
        float low = 0, high = 1; // clear, not
        for (int i = 0; i < 5; i++) {
            float mid = (low + high) / 2;
            if (FingerRoom(frame, f, curled * mid, wrist, hand, body) >= 0) low = mid;
            else high = mid;
        }
        room = FingerRoom(frame, f, curled * low, wrist, hand, body);
        return curled * low;
    }

    float FingerRoom(in ArmFrame frame, int f, Vector2 bend, Vector3 wrist, Quaternion hand, IBodyClearance body) =>
        MathF.Min(Ask(body, ArmPose.FingerSweep(rig, frame, f, 0, bend, wrist, hand), ArmSolver.HandPress),
            Ask(body, ArmPose.FingerSweep(rig, frame, f, 1, bend, wrist, hand), ArmSolver.HandPress));

    /// <summary>The part of an inserted finger's limb outside its channel. False: all of it is inside.</summary>
    bool Outside(in Sweep limb, out Sweep outside) {
        outside = limb;
        float a = Vector3.Dot(limb.A - opening.Entry, opening.In), b = Vector3.Dot(limb.B - opening.Entry, opening.In);
        float wide = opening.HalfWidth + ChannelMore + judged.Spread;
        float deepest = along + ChannelMore;
        bool InChannel(Vector3 p, float on) => on >= -ChannelOut && on <= deepest &&
            (p - opening.Entry - opening.In * on).Length() <= wide;
        bool inA = InChannel(limb.A, a), inB = InChannel(limb.B, b);
        if (inA && inB) return false;
        if (!inA && !inB) return true;
        // Cut where it leaves the channel's outer end: the side of it is not where a straight finger leaves.
        float t = Math.Clamp((-ChannelOut - a) / (b - a), 0, 1);
        var cut = Vector3.Lerp(limb.A, limb.B, t);
        float r = float.Lerp(limb.RadiusA, limb.RadiusB, t);
        outside = inA ? new(cut, limb.B, r, limb.RadiusB) : new(limb.A, cut, limb.RadiusA, r);
        return true;
    }

    /// <summary>The arm for these choices, its hand at along; no fingers but the inserted ones. Default where it reaches none.</summary>
    ArmPose Bare(in ArmFrame frame, in GraspSetting s, out Grip grip) {
        grip = default;
        return Hand(frame, s, out var wrist, out var hand, ref grip, false) ? ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward)) : default;
    }

    /// <summary>Whether these choices make a grasp that is clear, the arm with its reserve.</summary>
    bool Clear(in ArmFrame frame, in GraspSetting s, IBodyClearance body) {
        var pose = Bare(frame, s, out var grip);
        if (!pose.Reaches || ArmRoom(frame, pose, body) < Reserve) return false;
        // The fingers round the tube only for an arm that is clear: wrapping costs more than all the rest.
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
        // The hand rests on what it holds and on the skin by it: clear is enough, it keeps no reserve.
        return HandRoom(frame, pose.WristAt, pose.Hand, ref grip, body, 0) >= 0;
    }

    // What is comfortable, as ArmSolver has it. The fingers play no part: the hand is not wrapped for it. An arm past what may be taken
    // but within what may be kept costs more the further past it is, so that it comes back; past that it costs more than any clear or
    // comfortable one gains.
    static float Cost(in GraspSetting s, in ArmPose pose) {
        if (!pose.Reaches) return 2 * Past;
        float keep = ArmLimits.Keep(pose.Angles).Most;
        if (!(keep <= 1)) return Past + 100 * MathF.Min(keep - 1, 5);
        var take = ArmLimits.Take(pose.Angles);
        float swing = s.Swing / 90, around = s.Around / 90;
        return swing * swing + take.Wrist * take.Wrist + .5f * take.Shoulder * take.Shoulder + .1f * around * around +
            .1f * (s.Raise * s.Raise + s.Forward * s.Forward) / 64 + .05f * s.Knuckle / 90 + 20 * MathF.Max(take.Most - 1, 0);
    }

    /// <summary>For a person to read: how deep these choices are in the body, and how far into the joints' ranges.</summary>
    internal string Why(in ArmFrame frame, IBodyClearance body) => Why(frame, setting, body);

    internal string Why(in ArmFrame frame, in GraspSetting s, IBodyClearance body) {
        var pose = Bare(frame, s, out var grip);
        if (!pose.Reaches) return $"{s}: out of reach";
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
        float price = InBody(frame, pose, grip, body, float.PositiveInfinity, float.NegativeInfinity, out float room);
        return $"{s}: keep {ArmLimits.Keep(pose.Angles).Most:F2}, cost {Cost(s, pose):F2} and {price:F2} for the body, room {room * 1000:F1} mm";
    }

    /// <summary>For a person to read: the choices the joints allow here, the one least in the body and the most comfortable ones.</summary>
    internal string Choices(in ArmFrame frame, IBodyClearance body, int show, out float least) {
        searching = false;
        along = asked;
        Search(frame, body, 0);
        least = float.NegativeInfinity;
        int best = 0;
        for (int i = 0; i < options; i++) {
            var pose = Bare(frame, option[i], out var grip);
            if (kind == Kind.Tube) grip = guess;
            InBody(frame, pose, grip, body, float.PositiveInfinity, least, out float room);
            if (room > least) (least, best) = (room, i);
        }
        var text = $"{options} choices";
        if (options > 0) text += $", least in the body {Why(frame, option[best], body)}";
        for (int i = 0; i < Math.Min(show, options); i++) text += $"; {Why(frame, option[i], body)}";
        Release();
        return text;
    }

    // ---- searching

    ArmState Search(in ArmFrame frame, IBodyClearance body, int queries) {
        if (!searching) {
            searching = true;
            built = pressing = false;
            options = next = 0;
        }
        if (!built) {
            // Every choice the joints allow, the most comfortable first. No body query.
            int bends = kind == Kind.Finger ? knuckles.Length : 1;
            for (int a = 0; a < Arounds; a++)
                for (int k = 0; k < bends; k++) {
                    Grip grip = default;
                    var hand = new GraspSetting((a - Arounds / 2) * 360f / Arounds, knuckles[k], 0, 0, 0);
                    if (!Hand(frame, hand, out var wrist, out var turn, ref grip, false)) continue;
                    foreach (var c in collars)
                        for (int i = 0; i < Swings; i++) {
                            var s = hand with { Swing = (i - Swings / 2) * 10, Raise = c.X, Forward = c.Y };
                            var pose = ArmPose.Build(rig, frame, wrist, turn, new(0, s.Swing, s.Raise, s.Forward));
                            if (!pose.Reaches || !(ArmLimits.Take(pose.Angles).Most <= 1)) continue;
                            option[options] = s;
                            cost[options++] = Cost(s, pose);
                        }
                }
            Array.Sort(cost, option, 0, options);
            guess = default;
            if (options > 0 && kind == Kind.Tube) Hand(frame, option[0], out _, out _, ref guess);
            built = true;
            return ArmState.Searching;
        }
        // Every choice tried counts as a query too, so that ones failing before any query still end the call.
        for (int tried = 0; next < options; tried++) {
            // The most comfortable clear one. None clear: the one whose comfort and being in the body together cost least, as while it is held.
            if (pressing && cost[next] >= bestCost) break;
            if (Queries + tried >= queries) return ArmState.Searching;
            var s = option[next];
            float at = cost[next++];
            if (!pressing) {
                if (!Clear(frame, s, body)) continue;
                goal = s;
                return Begin(frame, body);
            }
            var pose = Bare(frame, s, out var grip);
            at += InBody(frame, pose, kind == Kind.Tube ? guess : grip, body, bestCost - at, -Deepest, out float room);
            if (room >= -Deepest && at < bestCost) (goal, bestCost) = (s, at);
        }
        if (!pressing) {
            (pressing, next, bestCost) = (true, 0, float.PositiveInfinity);
            return ArmState.Searching;
        }
        if (float.IsFinite(bestCost)) return Begin(frame, body);
        searching = false;
        refused = true;
        (since, refusedAt) = (0, along);
        return ArmState.Refused;
    }

    ArmState Begin(in ArmFrame frame, IBodyClearance body) {
        (setting, aim, held, searching) = (goal, goal, true, false);
        least = most = leastBefore = mostBefore = along;
        (begun, move, half) = (0, 0, false);
        return Put(frame, body, float.PositiveInfinity);
    }

    // ---- holding

    // One frame of a held grasp. The hand is where it is asked to be. The choices go toward the best ones at no more than their speeds,
    // whatever moves; the body has a say in which are best, never in whether the hand is held or where.
    ArmState Hold(in ArmFrame frame, IBodyClearance body, float seconds) {
        Been(seconds);
        Look(frame, body);
        aim = Toward(aim, goal, seconds);
        var to = Toward(setting, aim, seconds);
        // Where the joints leave these no place near, as they were.
        if (Nearest(frame, to)) setting = to;
        else if (!Nearest(frame, setting)) return ArmState.Lost;
        return Put(frame, body, seconds);
    }

    // The places of a stroke, which its choices are weighed for from one end to the other, so that they need not change within it.
    void Been(float seconds) {
        (least, most) = (MathF.Min(least, asked), MathF.Max(most, asked));
        if ((begun += seconds) < Lately) return;
        (leastBefore, mostBefore, least, most, begun) = (least, most, asked, asked, 0);
    }

    // One neighbour of the goal a frame, compared with it on the body as it is now, at one end of the stroke and the next frame at the
    // other. The smallest steps first; one that was better is tried again.
    void Look(in ArmFrame frame, IBodyClearance body) {
        GraspSetting tried;
        for (int i = 0; (tried = Step(goal, climbs[move])) == goal && i < climbs.Length; i++) move = (move + 1) % climbs.Length;
        float from = MathF.Min(least, leastBefore), to = MathF.Max(most, mostBefore);
        bool still = to - from < Unit(Moved / 2);
        float at = still ? asked : half ? to : from;
        float now = Total(frame, goal, at, body, float.PositiveInfinity);
        // No further than to where it can't be better any more.
        float gain = now - Total(frame, tried, at, body, still ? now - Worth : half ? now + gained - 2 * Worth : float.PositiveInfinity);
        if (half) gain = (gain + gained) / 2;
        else if (!still) {
            (gained, half) = (gain, true);
            return;
        }
        half = false;
        if (gain > Worth) goal = tried;
        else move = (move + 1) % climbs.Length;
    }

    // Comfort and being in the body together, with the hand at a place.
    float Total(in ArmFrame frame, in GraspSetting s, float at, IBodyClearance body, float upTo) {
        float here = along;
        along = at;
        var pose = Bare(frame, s, out var grip);
        float sum = Cost(s, pose);
        if (sum < Past) sum += InBody(frame, pose, kind == Kind.Tube ? Pose.Grip : grip, body, upTo - sum, float.NegativeInfinity, out _);
        along = here;
        return sum;
    }

    static GraspSetting Step(in GraspSetting s, Vector4 by) => s with {
        Around = MathF.IEEERemainder(s.Around + by.X, 360), Swing = s.Swing + by.Y,
        Raise = Math.Clamp(s.Raise + by.Z, -12, 12), Forward = Math.Clamp(s.Forward + by.W, -12, 12)
    };

    // Choices a frame on: a share of the way that is left, so that they come to rest softly, and no more than their speeds allow.
    static GraspSetting Toward(GraspSetting was, in GraspSetting to, float seconds) {
        float share = 1 - MathF.Exp(-Settling * seconds);
        return was with {
            Around = MathF.IEEERemainder(was.Around + Go(MathF.IEEERemainder(to.Around - was.Around, 360), AroundSpeed), 360),
            Swing = was.Swing + Go(to.Swing - was.Swing, SwingSpeed),
            Raise = was.Raise + Go(to.Raise - was.Raise, CollarSpeed), Forward = was.Forward + Go(to.Forward - was.Forward, CollarSpeed)
        };
        float Go(float way, float speed) => Math.Clamp(way * share, -speed * seconds, speed * seconds);
    }

    // Along where it is asked for, or as near to it from where the hand is as the joints let these choices be. False: nowhere near.
    bool Nearest(in ArmFrame frame, in GraspSetting s) {
        if (Able(frame, s, asked)) return true;
        float good = Along, bad = asked;
        for (int i = 1; !Able(frame, s, good); i++) {
            if (i > 10) return false;
            good = Along + Unit(.01f) * ((i + 1) / 2) * (i % 2 == 0 ? -1 : 1);
            if (kind == Kind.Tube) good = Math.Clamp(good, 0, 1);
            bad = (good - Along) * (asked - Along) > 0 ? asked : Along;
        }
        for (int i = 0; i < 12; i++) {
            float middle = (good + bad) / 2;
            if (Able(frame, s, middle)) good = middle;
            else bad = middle;
        }
        along = good;
        return true;
    }

    bool Able(in ArmFrame frame, in GraspSetting s, float at) {
        along = at;
        var pose = Bare(frame, s, out _);
        return pose.Reaches && ArmLimits.Keep(pose.Angles).Most <= 1;
    }

    // The pose of the choices with the hand at along, its fingers with it, as far as they get in so many seconds.
    ArmState Put(in ArmFrame frame, IBodyClearance body, float seconds) {
        var pose = Bare(frame, setting, out var grip);
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
        else
            for (int f = 0; f < ArmRig.Fingers; f++)
                if ((inserted >> f & 1) == 0) grip[f] = Opened(frame, f, pose.WristAt, pose.Hand, body, out _);
        if (float.IsFinite(seconds)) Ease(frame, pose, ref grip, FingerSpeed * seconds);
        Pose = pose.With(grip, kind == Kind.Tube);
        (Along, holdAt) = (along, judged);
        Room = float.PositiveInfinity;
        for (int i = 0; i < Limbs; i++) {
            var (sweep, press) = Limb(frame, pose, i);
            Room = MathF.Min(Room, Deep(body, sweep, press));
        }
        return ArmState.Held;
    }

    // The fingers from how they were held to where they lie now, so many degrees at most: where a finger's end slides off what it lay on,
    // the bend it touches at jumps. One that would be in the tube then opens at once, as far as it has to.
    void Ease(in ArmFrame frame, in ArmPose pose, ref Grip grip, float most) {
        for (int f = 0; f < ArmRig.Fingers; f++) {
            if (kind == Kind.Finger && (inserted >> f & 1) != 0) continue;
            Vector2 was = Pose.Grip[f], to = grip[f], bend = was + Vector2.Clamp(to - was, new(-most), new(most));
            grip[f] = bend;
            if (kind != Kind.Tube || bend == to || !Within(frame, pose, bend)) continue;
            // On toward where it lies, or one joint alone opened: whichever turns it least. Where none helps, as with a finger whose root
            // is in the tube at any bend, it takes its time.
            float least = float.PositiveInfinity;
            foreach (var open in (ReadOnlySpan<Vector2>)[to, bend with { Y = 0 }, bend with { X = MathF.Min(bend.X, 0) }]) {
                if (open == bend || Within(frame, pose, open)) continue;
                float low = 0, high = 1;
                for (int i = 0; i < 6; i++) {
                    float middle = (low + high) / 2;
                    if (Within(frame, pose, Vector2.Lerp(bend, open, middle))) low = middle;
                    else high = middle;
                }
                var clear = Vector2.Lerp(bend, open, high);
                if (Vector2.Distance(bend, clear) is var turned && turned < least) (least, grip[f]) = (turned, clear);
            }

            bool Within(in ArmFrame frame, in ArmPose pose, Vector2 bend) =>
                FingerGap(rig, frame, tube!, default, f, false, bend, pose.WristAt, pose.Hand) < -.0005f;
        }
    }

    // ---- told

    /// <summary>
    /// A grasp round a tube that was told, on this body and this tube, at the share the stroke has here: nothing but bones needed.
    /// The palm touches where it was told to, so a rig without the mesh makes the same hand. The fingers bend as told, and away from
    /// where they were told for (<see cref="GraspTold.Along"/>) they close or open by as much as this rig wraps them differently
    /// here than there: its own guess of how thick a finger is cancels out, the tube's girth does not.
    /// </summary>
    public static ArmPose Build(ArmRig rig, in ArmFrame frame, GraspTube tube, float share, in GraspTold told) {
        var grip = told.Grip;
        var placed = new Placed(told.Turn, told.Hold);
        if (!frame.IsValid || tube.Count < 2 || !Finite(told) ||
            !TubeHand(rig, frame, tube, share, false, told.Setting, placed, out var wrist, out var hand, ref grip, out _, false)) return default;
        if (float.IsFinite(told.Along) && MathF.Abs(told.Along - share) > 1e-4f) {
            Grip here = default, there = default;
            Wrap(rig, frame, tube, wrist, hand, ref here);
            if (TubeHand(rig, frame, tube, told.Along, false, told.Setting, placed, out var thenWrist, out var thenHand, ref there, out _, false)) {
                Wrap(rig, frame, tube, thenWrist, thenHand, ref there);
                for (int f = 0; f < ArmRig.Fingers; f++) {
                    bool thumb = f == ArmRig.Fingers - 1;
                    var moved = grip[f] + here[f] - there[f];
                    grip[f] = new(Math.Clamp(moved.X, thumb ? -ThumbOpen : -OpenMost, thumb ? ThumbFirst : FirstMost), Math.Clamp(moved.Y, 0, thumb ? ThumbSecond : SecondMost));
                }
            }
        }
        var s = told.Setting;
        return ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward)).With(grip, true);
    }

    /// <summary>Fingers in an opening that were told, on this body and this opening, to the depth the stroke has here.</summary>
    public static ArmPose Build(ArmRig rig, in ArmFrame frame, in GraspOpening opening, float depth, in GraspTold told) {
        var grip = told.Grip;
        float way = opening.In.Length();
        if (!frame.IsValid || !Finite(told) || told.Inserted == 0 || !(way > 1e-6f) ||
            !FingerHand(rig, frame, opening with { In = opening.In / way }, depth, told.Inserted, told.Setting, new(told.Turn, told.Hold), out var wrist, out var hand,
                ref grip, out _)) return default;
        var s = told.Setting;
        return ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward)).With(told.Grip);
    }

    static bool Finite(in GraspTold told) {
        var s = told.Setting;
        float sum = s.Around + s.Knuckle + s.Swing + s.Raise + s.Forward + told.Hold.LengthSquared() + told.Turn.LengthSquared();
        for (int i = 0; i < ArmRig.Fingers; i++) sum += told.Grip[i].LengthSquared();
        return float.IsFinite(sum);
    }
}
