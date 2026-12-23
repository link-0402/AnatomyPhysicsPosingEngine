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
/// searched and tested against the bodies, as <see cref="ArmSolver"/> does. The place along the tube or the depth may change every
/// frame: the choices stay, the hand goes along. One instance per hand. Allocates only when made, and when the parts to leave out grow.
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
    const float Reserve = .003f, Ease = .006f; // metres to spare for a new arm, and below which a comfort step is not taken
    const int Arounds = 24, Swings = 25, RepairMost = 200, EaseEvery = 4;
    static readonly float[] knuckles = [0, 30, 60, 75, 90];
    static readonly Vector2[] collars = [new(0, 0), new(10, 0), new(-10, 0), new(0, 10), new(0, -10), new(10, 10), new(-10, -10), new(10, -10), new(-10, 10)];
    static readonly Vector4[] climbs = [new(5, 0, 0, 0), new(-5, 0, 0, 0), new(0, 5, 0, 0), new(0, -5, 0, 0), new(0, 0, 4, 0), new(0, 0, -4, 0),
        new(0, 0, 0, 4), new(0, 0, 0, -4), new(10, 0, 0, 0), new(-10, 0, 0, 0), new(0, 10, 0, 0), new(0, -10, 0, 0), new(5, 5, 0, 0), new(-5, -5, 0, 0),
        new(5, -5, 0, 0), new(-5, 5, 0, 0), new(20, 0, 0, 0), new(-20, 0, 0, 0)];
    const float AgainAfter = 1; // seconds before a refused grasp is looked for again
    const float Moved = .02f;   // metres the ask moves before a refused grasp is looked for again at once
    const float Scan = 6;       // degrees a finger closes between looks for the first touch: a finger may pass a tube by
    const float Short = .002f;  // metres short of where a hand can go no further it waits
    const int StuckFrames = 30; // frames before an ask no repair reached is repaired again
    const float Blend = .05f;   // metres from the pivot's line within which round counts from the body's front
    const float Past = 1000;    // what a held arm past what may be taken costs, before how far past

    enum Kind { None, Tube, Finger }

    readonly ArmRig rig;
    readonly GraspSetting[] option = new GraspSetting[Arounds * 5 * Swings * 9];
    readonly float[] cost = new float[Arounds * 5 * Swings * 9];
    Part[] leave = new Part[8];
    int leaveCount;
    int options, next;
    bool searching, held, refused, soft, built, again;
    float since, refusedAt;
    int frames, stuckFor;
    Kind kind;
    GraspSetting setting;
    // What is held, and the place along the tube or the depth asked for. Along: where the hand is. Stuck: an ask that no repair
    // reached, so that one further on is not repaired again. HoldAt: how the held hand lies on what it holds.
    GraspTube? tube;
    bool toTip;
    GraspOpening opening;
    int inserted;
    float asked, along, stuck = float.NaN, judgedAt;
    Placed holdAt, judged;

    public ArmState State { get; private set; }
    /// <summary>The last pose, in the body space of the frame it was made for.</summary>
    public ArmPose Pose { get; private set; }
    /// <summary>The held choices.</summary>
    public GraspSetting Setting => setting;
    /// <summary>
    /// Where the held hand is: the share along the tube, or the depth. Short of the one asked for where the hand can go no further
    /// with any choice near its own (a hand is as wide as a short shaft); it follows again when the ask comes back.
    /// </summary>
    public float Along { get; private set; }
    /// <summary>The held arm's least room off the bodies, metres, less what may press in. The hand only has to be clear.</summary>
    public float Room { get; private set; }
    /// <summary>Body queries made by the last call.</summary>
    public int Queries { get; private set; }

    public ArmGrasp(ArmRig rig) => this.rig = rig;

    /// <summary>Let go. The next call searches anew.</summary>
    public void Release() {
        held = searching = refused = again = false;
        stuck = float.NaN;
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
        (kind, this.tube, asked, toTip) = (Kind.Tube, tube, share, thumbToTip);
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
        if (held) return State = Hold(frame, body);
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
        judgedAt = along;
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

    /// <summary>The arm's room off the bodies, and off the tube, metres. Stops below what is needed.</summary>
    float ArmRoom(in ArmFrame frame, in ArmPose pose, IBodyClearance body, float give, float need) {
        float room = float.PositiveInfinity;
        ReadOnlySpan<(int Limb, float Press)> limbs = [(0, ArmSolver.ForePress), (1, ArmSolver.UpperPress), (2, ArmSolver.WristPress)];
        foreach (var (limb, press) in limbs) {
            var sweep = limb == 0 ? pose.ForeSweep(rig, frame) : limb == 1 ? pose.UpperSweep(rig, frame) : pose.WristSweep(rig, frame);
            if (kind == Kind.Tube) room = MathF.Min(room, tube!.Gap(sweep) + press);
            room = MathF.Min(room, Ask(body, sweep, press + give));
            if (room < need) return room;
        }
        return room;
    }

    /// <summary>
    /// The hand's room off the bodies: the palm, and every finger. Round a tube the palm and fingers touch it and are left out of
    /// it; with fingers in, the inserted ones are tested only outside their channel, and the others open until they are clear.
    /// </summary>
    float HandRoom(in ArmFrame frame, Vector3 wrist, Quaternion hand, ref Grip grip, IBodyClearance body, float need) {
        float room = float.PositiveInfinity;
        for (int i = 0; i < ArmRig.PalmLimbs && room >= need; i++) {
            var palm = ArmPose.PalmSweep(rig, frame, i, wrist, hand);
            room = MathF.Min(room, Ask(body, palm, ArmSolver.HandPress));
            if (kind == Kind.Tube) room = MathF.Min(room, tube!.Gap(palm) + ArmSolver.HandPress);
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

    /// <summary>The whole grasp for these choices: its room, its pose. Below need it stops: the room is then less than need.</summary>
    float Judge(in ArmFrame frame, in GraspSetting s, IBodyClearance body, float give, float need, bool take, out ArmPose pose) {
        pose = default;
        Grip grip = default;
        if (!Hand(frame, s, out var wrist, out var hand, ref grip, false)) return float.NegativeInfinity;
        pose = ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward));
        if (!pose.Reaches) return float.NegativeInfinity;
        var strain = take ? ArmLimits.Take(pose.Angles) : ArmLimits.Keep(pose.Angles);
        if (!(strain.Most <= 1)) return float.NegativeInfinity;
        float room = ArmRoom(frame, pose, body, give, need);
        if (room < need) return room;
        // The fingers round the tube only for an arm that holds: wrapping costs more than all the rest.
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, wrist, hand, ref grip);
        // The hand rests on what it holds and on the skin by it: clear is enough, it keeps no reserve.
        float clear = HandRoom(frame, wrist, hand, ref grip, body, MathF.Min(need, 0));
        pose = pose.With(grip, kind == Kind.Tube);
        return clear < 0 ? clear : room;
    }

    // What is comfortable, as ArmSolver has it. The fingers play no part: the hand is not wrapped for it. Holding, an arm past what
    // may be taken but within what may be kept costs more the further past it is, so that it can come back; searching, nothing.
    float Cost(in ArmFrame frame, in GraspSetting s, bool holding = false) {
        Grip grip = default;
        return Hand(frame, s, out var wrist, out var hand, ref grip, false) ? Cost(frame, s, wrist, hand, holding) : float.PositiveInfinity;
    }

    float Cost(in ArmFrame frame, in GraspSetting s, Vector3 wrist, Quaternion hand, bool holding = false) {
        var pose = ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward));
        if (!pose.Reaches) return float.PositiveInfinity;
        var take = ArmLimits.Take(pose.Angles);
        if (!(take.Most <= 1))
            return holding && ArmLimits.Keep(pose.Angles).Most <= 1 ? Past + take.Most : float.PositiveInfinity;
        float swing = s.Swing / 90, around = s.Around / 90;
        return swing * swing + take.Wrist * take.Wrist + .5f * take.Shoulder * take.Shoulder + .1f * around * around +
            .1f * (s.Raise * s.Raise + s.Forward * s.Forward) / 64 + .05f * s.Knuckle / 90;
    }

    /// <summary>For a person to read: why the held choices fail this frame, if they do.</summary>
    internal string Why(in ArmFrame frame, IBodyClearance body) => Why(frame, setting, body);

    internal string Why(in ArmFrame frame, in GraspSetting s, IBodyClearance body) {
        Grip grip = default;
        if (!Hand(frame, s, out var wrist, out var hand, ref grip)) return "no hand";
        var pose = ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward));
        if (!pose.Reaches) return $"out of reach, wrist {Vector3.Distance(wrist, pose.ShoulderAt) * 1000:F0} mm from the shoulder";
        var keep = ArmLimits.Keep(pose.Angles);
        float give = soft ? ArmSolver.Soft : 0;
        return $"{s}: keep {keep.Shoulder:F2} {keep.Elbow:F2} {keep.Wrist:F2}, arm {ArmRoom(frame, pose, body, give, float.NegativeInfinity) * 1000:F1} mm, hand {HandRoom(frame, wrist, hand, ref grip, body, float.NegativeInfinity) * 1000:F1} mm";
    }

    /// <summary>For a person to read: how many choices the joints allow here, and why the most comfortable ones fail.</summary>
    internal string Choices(in ArmFrame frame, IBodyClearance body, int show) {
        searching = false;
        Search(frame, body, 0);
        var text = $"{options} choices";
        for (int i = 0; i < Math.Min(show, options); i++) text += $"; {Why(frame, option[i], body)}";
        if (options == 0)
            foreach (var s in (GraspSetting[])[new(0, 0, 0, 0, 0), new(90, 60, 0, 0, 0), new(180, 90, 0, 0, 0), new(-90, 30, 0, 0, 0)]) {
                Grip grip = default;
                bool made = Hand(frame, s, out var wrist, out var hand, ref grip);
                var pose = ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward));
                text += $"; {s}: hand {made}, wrist {frame.ToWorld(wrist)} from {frame.Pivot}, reaches {pose.Reaches}, take {(pose.Reaches ? ArmLimits.Take(pose.Angles).Most : float.NaN):F2}";
            }
        Release();
        return text;
    }

    // ---- searching

    ArmState Search(in ArmFrame frame, IBodyClearance body, int queries) {
        if (!searching) {
            searching = true;
            soft = built = false;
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
                            float at = Cost(frame, s, wrist, turn);
                            if (!float.IsFinite(at)) continue;
                            option[options] = s;
                            cost[options++] = at;
                        }
                }
            Array.Sort(cost, option, 0, options);
            built = true;
            return ArmState.Searching;
        }
        // Every choice tried counts as a query too, so that ones failing before any query still end the call.
        for (int tried = 0; next < options; tried++) {
            if (Queries + tried >= queries) return ArmState.Searching;
            var s = option[next++];
            float room = Judge(frame, s, body, soft ? ArmSolver.Soft : 0, Reserve, true, out var pose);
            if (room >= Reserve) {
                (setting, held, searching, frames) = (s, true, false, 0);
                Accept(pose, room);
                return ArmState.Held;
            }
        }
        // None clear. Once more where flesh gives under the arm.
        if (!soft) {
            soft = true;
            next = 0;
            return ArmState.Searching;
        }
        searching = false;
        refused = true;
        (since, refusedAt) = (0, along);
        return ArmState.Refused;
    }

    // The pose of the last Judge, which made the hand at judgedAt with its point judged.
    void Accept(in ArmPose pose, float room) {
        Pose = pose;
        Room = room;
        (Along, holdAt) = (judgedAt, judged);
    }

    // ---- holding

    ArmState Hold(in ArmFrame frame, IBodyClearance body) {
        float give = soft ? ArmSolver.Soft : 0;
        float was = Along;
        along = asked;
        float room = Judge(frame, setting, body, give, 0, false, out var pose);
        if (room >= 0) {
            stuck = float.NaN;
            Accept(pose, room);
            if (++frames % EaseEvery == 0) Better(frame, body, give);
            return ArmState.Held;
        }
        // Something moved in, or the hand was asked further than it goes: the nearest choices that hold there. Not again for a
        // while for an ask further on the same way than the nearest one no repair reached.
        if (!float.IsNaN(stuck) && ++stuckFor > StuckFrames) stuck = float.NaN;
        bool further = !float.IsNaN(stuck) && (asked - was) * (stuck - was) > 0 && MathF.Abs(asked - was) >= MathF.Abs(stuck - was);
        if (!further && Repair(frame, body, give)) {
            stuck = float.NaN;
            return ArmState.Held;
        }
        if (float.IsNaN(stuck) || (asked - was) * (stuck - was) <= 0 || MathF.Abs(asked - was) < MathF.Abs(stuck - was))
            (stuck, stuckFor) = (asked, 0);
        // None: the hand goes with its choices as far toward the ask as it holds, and waits a little short of that.
        along = was;
        if (Judge(frame, setting, body, give, 0, false, out _) < 0 && !Back(frame, body, give, was, !further)) return ArmState.Lost;
        float low = along, high = asked;
        for (int i = 0; i < 4; i++) {
            along = (low + high) / 2;
            if (Judge(frame, setting, body, give, 0, false, out _) >= 0) low = along;
            else high = along;
        }
        along = low - MathF.Sign(asked - low) * MathF.Min(Unit(Short), MathF.Abs(low - was));
        room = Judge(frame, setting, body, give, 0, false, out pose);
        if (room < 0) {
            along = low;
            room = Judge(frame, setting, body, give, 0, false, out pose);
        }
        if (room < 0) return ArmState.Lost;
        Accept(pose, room);
        return ArmState.Held;
    }

    // Where the hand waited no longer holds either: a little further back from the ask, or other choices there. Along is then
    // where it holds.
    bool Back(in ArmFrame frame, IBodyClearance body, float give, float was, bool repaired) {
        float away = -MathF.Sign(asked - was);
        foreach (float metres in (ReadOnlySpan<float>)[.002f, .005f, .01f]) {
            along = was + away * Unit(metres);
            if (kind == Kind.Tube) along = Math.Clamp(along, 0, 1);
            if (Judge(frame, setting, body, give, 0, false, out _) >= 0) return true;
        }
        along = was;
        return !repaired && Repair(frame, body, give);
    }

    // The most comfortable of the nearest choices that hold, at along.
    bool Repair(in ArmFrame frame, IBodyClearance body, float give) {
        int stop = Queries + RepairMost;
        GraspSetting best = default;
        float bestCost = float.PositiveInfinity;
        foreach (var by in climbs) {
            if (Queries >= stop) break;
            var s = Step(setting, by);
            float at = Cost(frame, s, true);
            if (!(at < bestCost)) continue;
            if (Judge(frame, s, body, give, 0, false, out _) >= 0) (best, bestCost) = (s, at);
        }
        if (!float.IsFinite(bestCost)) return false;
        setting = best;
        float room = Judge(frame, best, body, give, 0, false, out var pose);
        Accept(pose, room);
        return true;
    }

    static GraspSetting Step(in GraspSetting s, Vector4 by) => s with {
        Around = MathF.IEEERemainder(s.Around + by.X, 360), Swing = s.Swing + by.Y,
        Raise = Math.Clamp(s.Raise + by.Z, -12, 12), Forward = Math.Clamp(s.Forward + by.W, -12, 12)
    };

    // A small step toward comfort, taken only with room to spare.
    void Better(in ArmFrame frame, IBodyClearance body, float give) {
        float at = Cost(frame, setting, true);
        if (!float.IsFinite(at)) return;
        GraspSetting best = setting;
        float bestCost = at - 1e-3f;
        foreach (var by in (ReadOnlySpan<Vector4>)[new(2, 0, 0, 0), new(-2, 0, 0, 0), new(0, 2, 0, 0), new(0, -2, 0, 0),
            new(0, 0, -MathF.Sign(setting.Raise), 0), new(0, 0, 0, -MathF.Sign(setting.Forward))]) {
            if (by == Vector4.Zero) continue;
            var s = Step(setting, by);
            float c = Cost(frame, s, true);
            if (c < bestCost) (best, bestCost) = (s, c);
        }
        if (best == setting) return;
        float room = Judge(frame, best, body, give, MathF.Min(Ease, Room + 2e-4f), false, out var pose);
        if (room < MathF.Min(Ease, Room + 2e-4f)) return;
        setting = best;
        Accept(pose, room);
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
