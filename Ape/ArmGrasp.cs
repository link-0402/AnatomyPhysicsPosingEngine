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
    /// <summary>The hand slides along the tube, keeping its wrap as fingers pass the ends.</summary>
    public bool Sliding { get; init; }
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
        var place = Point(along, out int i, out float t);
        // A sliding palm spans several rings. Following the tangent of a single uneven ring
        // can turn the wrist past its limit in a few millimetres. Keep the actual centre and girth.
        const float halfPalm = .03f;
        var axis = Sliding ? Point(along + halfPalm, out _, out _) - Point(along - halfPalm, out _, out _) : default;
        if (axis.LengthSquared() < 1e-10f) axis = Vector3.Lerp(Way(i), Way(i + 1), t);
        return (place, Vector3.Normalize(axis), float.Lerp(radius[i], radius[i + 1], t));

        Vector3 Point(float distance, out int ring, out float blend) {
            ring = 0;
            while (ring < count - 2 && start[ring + 1] < distance) ring++;
            blend = Math.Clamp((distance - start[ring]) / MathF.Max(start[ring + 1] - start[ring], 1e-6f), 0, 1);
            return Vector3.Lerp(at[ring], at[ring + 1], blend);
        }

        // At a ring between the pieces either side of it.
        Vector3 Way(int ring) {
            var before = ring > 0 ? Vector3.Normalize(at[ring] - at[ring - 1]) : default;
            var after = ring < count - 1 ? Vector3.Normalize(at[ring + 1] - at[ring]) : default;
            return Vector3.Normalize(before + after);
        }
    }

    /// <summary>How far a point is from the tube's skin, negative inside. A tapered piece is taken as its rings' radii blended.</summary>
    public float Gap(Vector3 p) => Gap(Sweep.Ball(p));

    /// <summary>
    /// The least gap of a limb, allowing both its radius and the tube's to change along their lengths.
    /// </summary>
    public float Gap(in Sweep sweep) {
        float least = float.PositiveInfinity;
        for (int i = 0; i + 1 < count; i++) {
            least = MathF.Min(least, Gap(sweep, new(at[i], at[i + 1], radius[i], radius[i + 1])));
        }
        return least;
    }

    // A sliding hand wraps the width at the end even when an outside finger has just passed it.
    // Keep Gap itself finite: an arm can still go round the end.
    internal float WrapGap(in Sweep finger) {
        float gap = Gap(finger);
        if (!Sliding || count < 2) return gap;
        return MathF.Min(gap, MathF.Min(Beyond(finger, 0, 1), Beyond(finger, count - 1, count - 2)));
    }

    float Beyond(in Sweep finger, int end, int next) {
        var way = Vector3.Normalize(at[end] - at[next]);
        float far = MathF.Max(Vector3.Dot(finger.A - at[end], way), Vector3.Dot(finger.B - at[end], way));
        return far <= 0 ? float.PositiveInfinity : Gap(finger, new(at[end], at[end] + way * far, radius[end], radius[end]));
    }

    // From the nearest point of the middle line to the wrist, even on a bend.
    internal Vector3 Away(Vector3 wrist) {
        var away = Vector3.Zero;
        float least = float.PositiveInfinity;
        for (int i = 0; i + 1 < count; i++) {
            var (_, t) = Nearest(wrist, wrist, at[i], at[i + 1]);
            var off = wrist - Vector3.Lerp(at[i], at[i + 1], t);
            float d = off.LengthSquared();
            if (d < least) (least, away) = (d, off);
        }
        return away;
    }

    /// <summary>The least centre distance less the radii there, over both limbs.</summary>
    internal static float Gap(in Sweep a, in Sweep b) {
        float da = a.RadiusB - a.RadiusA, db = b.RadiusB - b.RadiusA;
        if (da == 0 && db == 0) {
            var (s, t) = Nearest(a.A, a.B, b.A, b.B);
            return Vector3.Distance(Vector3.Lerp(a.A, a.B, s), Vector3.Lerp(b.A, b.B, t)) - b.RadiusA - a.RadiusA;
        }
        var x = a.B - a.A;
        var y = b.B - b.A;
        var r = a.A - b.A;
        float xx = x.LengthSquared(), yy = y.LengthSquared();
        // A ball that contains the other end contains the whole limb.
        if (xx <= da * da) return da >= 0 ? EndGap(r + x, y, yy, db) - a.RadiusB - b.RadiusA : EndGap(r, y, yy, db) - a.RadiusA - b.RadiusA;
        if (yy <= db * db) return db >= 0 ? EndGap(y - r, x, xx, da) - b.RadiusB - a.RadiusA : EndGap(-r, x, xx, da) - b.RadiusA - a.RadiusA;

        // At an interior minimum the unit vector from b to a projects onto x and y as da and -db.
        // Its component normal to their plane fixes the centre distance and hence both shares.
        var n = Vector3.Cross(x, y);
        var change = db * x + da * y;
        float square = n.LengthSquared(), normal = square - change.LengthSquared();
        if (normal > 0) {
            float distance = MathF.Abs(Vector3.Dot(r, n)) / MathF.Sqrt(normal);
            float s = (Vector3.Dot(Vector3.Cross(y, r), n) + distance * Vector3.Dot(y, change)) / square;
            float t = (Vector3.Dot(Vector3.Cross(x, r), n) + distance * Vector3.Dot(x, change)) / square;
            if (s is >= 0 and <= 1 && t is >= 0 and <= 1)
                return (r + s * x - t * y).Length() - (a.RadiusA + s * da) - (b.RadiusA + t * db);
        }
        // Otherwise at least one end realizes the minimum, including on parallel lines.
        float fromA = MathF.Min(EndGap(r, y, yy, db), EndGap(r + x, y, yy, db) - da);
        float fromB = MathF.Min(EndGap(-r, x, xx, da), EndGap(y - r, x, xx, da) - db);
        return MathF.Min(fromA, fromB) - a.RadiusA - b.RadiusA;
    }

    // A fixed end against one line, with the two starting radii still to subtract.
    static float EndGap(Vector3 offset, Vector3 line, float length2, float change) {
        if (length2 <= change * change) return change >= 0 ? (offset - line).Length() - change : offset.Length();
        float t = Vector3.Dot(offset, line) / length2;
        if (change != 0) t += (offset - t * line).Length() * change / MathF.Sqrt(length2 * (length2 - change * change));
        t = Math.Clamp(t, 0, 1);
        return (offset - t * line).Length() - t * change;
    }

    // Where two pieces of line come nearest, as shares of each (Ericson, Real-Time Collision Detection, 5.1.9).
    internal static (float S, float T) Nearest(Vector3 p1, Vector3 q1, Vector3 p2, Vector3 q2) {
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
    /// <summary>Turn of the end of the finger from the way in, degrees toward the palm. Null lets the two joints follow a straight stroke.</summary>
    public float? Curl { get; init; }

    /// <summary>Preferred direction of the curl across the opening, in the common space. Zero leaves the choice of turn to the arm.</summary>
    public Vector3 CurlToward { get; init; }

    /// <summary>Share of the requested depth change carried by the hand. With an explicit curl the hand also makes up the lost reach.</summary>
    public float HandTravel => Curl.HasValue ? 1f : ArmGrasp.HandShare;

    /// <summary>Joint targets for an unmeasured hand. The first link approaches from CurlToward at hook degrees to the axis.
    /// The last two share the curl, or the second takes it all when lengths.Z is zero. Depth is the projection of the tip.</summary>
    public (Vector3 Knuckle, Vector3 Middle, Vector3 Last, Vector3 Tip) FingerTargets(Vector3 lengths, float hook, float depth) {
        var inward = Vector3.Normalize(In);
        var across = CurlToward - inward * Vector3.Dot(CurlToward, inward);
        if (!(across.LengthSquared() > 1e-8f)) return default;
        across = Vector3.Normalize(across);
        Vector3 Link(float length, float angle) {
            var (sin, cos) = MathF.SinCos(angle * ArmRig.Degree);
            return (inward * cos + across * sin) * length;
        }
        float curl = Curl ?? 0;
        float end = lengths.Z > 0 ? MathF.Max(0, curl) * .25f : 0;
        var second = Link(lengths.Y, curl - end);
        var third = Link(lengths.Z, curl + end);
        var middle = Entry + inward * (depth - Vector3.Dot(second + third, inward));
        return (middle - Link(lengths.X, -hook), middle, middle + second, middle + second + third);
    }

    /// <summary>The opening with the body's bones at these places, going in against the way its skin faces.</summary>
    public static GraspOpening From(BodyOpening opening, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld) {
        var (at, facing) = opening.Spot.At(model);
        float size = MathF.Cbrt(MathF.Abs(modelToWorld.GetDeterminant()));
        float half = opening.HalfWidth(model, at, facing);
        return new(Vector3.Transform(at, modelToWorld), -Vector3.Normalize(Vector3.TransformNormal(facing, modelToWorld)),
            (float.IsFinite(half) ? half : .006f) * size);
    }
}

/// <summary>
/// What a grasp chose, in degrees: round the tube or about the way in, the inserted fingers' hook - how far each of their two joints is bent
/// where the stroke is deepest - and the arm's three. Slant: how far the palm is turned about the way in to the tube, from lying square
/// across it. It needn't be told: <see cref="GraspTold.Turn"/> has it already.
/// </summary>
public readonly record struct GraspSetting(float Around, float Knuckle, float Swing, float Raise, float Forward, float Slant = 0);

/// <summary>
/// A grasp in the numbers another machine needs to make it again from its own measure of the tube or the opening, without a search
/// and without a mesh. The place along the tube or the depth comes from the stroke there. Hold: the hand's point that lies on the
/// tube's skin, or at the deepest place of the stroke, in the hand's frame, as the mesh puts it; Turn: how the hand lies in the frame of what it holds.
/// Along: the place along the tube the grip was told for, so that the fingers can follow its girth elsewhere; NaN: they stay as told.
/// Fingers that are in are told hooked, as at the deepest place: the same all through a stroke.
/// </summary>
public readonly record struct GraspTold(GraspSetting Setting, int Inserted, Grip Grip, Quaternion Turn, Vector3 Hold, float Along = float.NaN);

/// <summary>
/// A hand that holds by the shape of what it holds, not by lying on skin: round a tube (a shaft), or with fingers into an opening. The
/// hand follows from a few numbers exactly, the fingers round a tube from the tube itself; only the arm and the rest of the hand are
/// searched and tested against the bodies. Once held, the hand is where it is asked to be every frame, and the choices change at limited
/// speeds: a little in the body is better than an arm that jumps out of it. One instance per hand. Allocates only when made, and when
/// the parts to leave out grow.
/// </summary>
public sealed partial class ArmGrasp {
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
    // The share of an inserted finger's stroke that the hand goes along with; the rest is the finger's own.
    internal const float HandShare = .25f;
    const float Reserve = .003f; // metres an arm has to spare to be clear
    const float Buried = .03f;   // metres past what may press in before another grasp is needed
    const float Firm = .012f;    // metres a limb is in the body that cost twice what an elbow swung out 90 degrees does; twice as deep costs three times that
    const int Limbs = 3, Arounds = 24, Swings = 25, Hooks = 6;
    // At 45 the palm lies along the skin about the opening. Straighter than the first, a finger has to bend back at its knuckle to draw out.
    static readonly float[] hooks = [15, 25, 35, 45, 60, 75];
    // A tube held square across the palm leaves the wrist little to spare right in front of the body. The square one first and then in pairs.
    // A planned stroke has more to gain from it, for all of its way.
    static readonly float[] slants = [0, 15, -15, 30, -30], strokeSlants = [0, 22.5f, -22.5f, 45, -45];
    bool Planned => StrokeRange != null && kind == Kind.Tube;
    float[] Slants => Planned ? strokeSlants : slants;
    // For a planned stroke so many hands are listed with all their arms at a time, and so many of those arms are looked at. A list takes as
    // long as so many queries.
    const int HandsBest = 24, ArmsBest = 1024, ListQueries = 60;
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
    const float CatchUp = .25f; // metres a second that a hand the joints had stopped comes nearer to where it is asked to be, besides the stroke itself
    const float Far = .05f;     // metres off that a place for the hand is looked for where the joints leave none near
    const int LostMost = 6;     // frames without any before a grasp is looked for anew
    const float Settling = 4;   // the share a second of the way left that they go
    const float Worth = .05f;   // what other choices have to be better by, so that the goal does not go to and fro between two alike
    const float Hitch = .1f;    // the most seconds a frame counts for while holding
    const float Lately = 15;    // seconds at least that a place the hand was asked to be at counts for its choices: the slowest strokes take 6
    const float Blend = .05f;   // metres from the pivot's line within which round counts from the body's front
    const float Past = 1000;    // what an arm past what may be kept costs, before how far past
    const float Directed = 4;   // missing the requested side by 45 degrees costs as much as swinging the elbow 90
    const float Outer = 1;      // with either thumb: the palm 90 degrees round from the arm's own outer side costs that much
    const float Relaxed = 60;   // ...as does the elbow so many degrees off where it goes by itself

    enum Kind { None, Tube, Finger }

    readonly ArmRig rig;
    bool changed;
    float lastAt, lastSpeed;
    readonly (GraspSetting Setting, bool ToTip)[] option = new (GraspSetting, bool)[Arounds * Hooks * Swings * 9];
    readonly float[] cost = new float[Arounds * Hooks * Swings * 9];
    // Per hand of a search, which many arms share: what it costs to be in the body as it is, and its least room. NaN: not asked yet.
    readonly float[] handCost = new float[slants.Length * Arounds * Hooks], handRoom = new float[slants.Length * Arounds * Hooks];
    Part[] leave = new Part[8];
    int leaveCount;
    int options, next, tries, gone; // tries: lists that came to nothing; gone: frames since the joints left the held hand no place
    // The hands of a search, the most comfortable first, and which are listed with all their arms next. Below 0: not listed yet.
    readonly (GraspSetting Setting, bool ToTip)[] hand = new (GraspSetting, bool)[slants.Length * Arounds * Hooks];
    readonly float[] handEase = new float[slants.Length * Arounds * Hooks];
    int hands, handNext;
    int slant;  // the one listed, but for a planned stroke: that has them all in its list
    bool any;   // the joints allowed an arm so far
    int pickup; // no arm at the ask: try the middle, then a short slide away
    bool searching, held, refused, built, again;
    float since, refusedAt, bestCost, foundAt;
    Kind kind;
    GraspSetting setting, aim, goal; // what is held, what it goes toward, and what that goes toward: so it starts as softly as it stops
    (GraspSetting Setting, bool ToTip) found; // a search can be in progress while the old grasp is still held
    float foundRoom;
    GraspSetting? previous;     // the last grip before a replacement, in case the new one runs out of reach
    float retry;                // seconds left before trying to replace a buried arm again
    int move;                   // the step from the goal to try next
    bool half;                  // it was tried at one end of the stroke, with this gain
    float gained;
    // What is held, and the place along the tube or the depth asked for, now and the frame before. Along: where the hand is made. Back: how far along the way in the
    // hand with a finger in is from where the depth has it, metres, and was a frame ago. HoldAt: how the held hand lies on what it holds.
    GraspTube? tube;
    bool? requestedTip;
    bool toTip;
    Vector3 radial;
    (float At, float? Around) weighed; // preference used for the search list or the first end of a stroke
    GraspOpening opening;
    int inserted;
    float asked, before, along, deepest, back, stood;
    Placed holdAt, judged;
    // The least and the most asked for since a while ago, and in the while before that.
    float least, most, leastBefore, mostBefore, begun;
    float restingAt, restingFor;

    public ArmState State { get; private set; }
    /// <summary>The last held pose, still available after Lost. Use <see cref="Show"/> to ease into a new one.</summary>
    public ArmPose Pose { get; private set; }
    /// <summary>Look for a new grasp when the held arm is over 3 cm inside a body. Use <see cref="Show"/> for the changeover.</summary>
    public bool Regrip { get; init; }
    /// <summary>Preferred elbow swing in degrees, positive outwards. Reach, joint limits and clearance still apply.</summary>
    public float PreferredSwing { get; set; }
    /// <summary>The held choices.</summary>
    public GraspSetting Setting => setting;
    /// <summary>While holding a tube, whether the thumb points along it toward the tip.</summary>
    public bool ThumbToTip => toTip;
    /// <summary>
    /// Where the held hand is: the share along the tube, or the depth. The one asked for, or as near to it as the arm's length and
    /// joints allow. A finger that draws out less than asked, bent as far as it goes, does not count: its end is inside.
    /// </summary>
    public float Along { get; private set; }
    /// <summary>Last measured clearance in metres, negative inside. A planned tube grip measures it only when taking hold.</summary>
    public float Room { get; private set; }
    /// <summary>Body queries made by the last call.</summary>
    public int Queries { get; private set; }

    /// <summary>For Request and Take when looking for the way elsewhere. Show does the writing.</summary>
    public ArmDriver Driver { get; }

    public ArmGrasp(ArmRig rig) => (this.rig, Driver) = (rig, new(rig) { Grasp = true });

    /// <summary>Let go. Keep calling <see cref="Show"/> until the arm is back. The next grasp searches anew.</summary>
    public void Release() {
        held = searching = refused = again = strokeDeep = false;
        previous = null;
        retry = gone = 0;
        strokeMiss = 0;
        State = ArmState.None;
    }

    /// <summary>
    /// Write into the animated pose the frame was read from, once a frame after asking for a grasp. Give the same bodies,
    /// up to date on the way back. Through Lost and the search after it keep the last arm drawn. On refusal or release
    /// go back to the animation. The arm to tell stays the one in <see cref="Pose"/>.
    /// </summary>
    /// <param name="queries">About how many body queries a way may make. Zero to supply it through <see cref="Driver"/>.</param>
    public ArmProgress Show(in ArmFrame frame, Span<Matrix4x4> model, in Matrix4x4 modelToWorld, float seconds,
        IBodyClearance body, int queries = 250) {
        if (frame.IsValid && (State == ArmState.Lost || State == ArmState.Searching && gone > 0)) {
            changed = true;
            return Driver.Hold(model);
        }
        var shaft = kind == Kind.Tube && tube!.Count >= 2 ? tube : null;
        bool holds = State == ArmState.Held;
        // A stroke changes speed on purpose. Count the part that goes with the hand.
        float at = kind == Kind.Finger ? (Along - stood) * opening.HandTravel + stood : Along;
        float speed = holds && !changed && seconds > 1e-5f ? (at - lastAt) * (shaft?.Length ?? 1) / seconds : 0;
        float pushed = holds && !changed && seconds > 1e-5f ? MathF.Abs(speed - lastSpeed) / seconds : 0;
        var progress = Driver.Write(frame, holds ? Pose : default, model, modelToWorld, seconds, body, Left, queries, changed, pushed, tube: shaft);
        if (frame.IsValid && seconds > 0) (changed, lastAt, lastSpeed) = (!holds, at, speed);
        return progress;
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
        ReadOnlySpan<Part> tubeParts, float seconds, int queries = 60) =>
        TubeToward(frame, tube, share, thumbToTip, default, body, own, tubeParts, seconds, queries);

    /// <summary>Take the easiest grip around a tube with either thumb direction. Keep that direction while held.</summary>
    public ArmState TubeFree(in ArmFrame frame, GraspTube tube, float share, IBodyClearance body, ReadOnlySpan<Part> own,
        ReadOnlySpan<Part> tubeParts, float seconds, int queries = 60) =>
        AskTube(frame, tube, share, null, default, body, own, tubeParts, seconds, queries);

    /// <summary>
    /// As <see cref="Tube"/>, with a preferred direction from the tube's axis toward the palm, in the common space.
    /// A zero vector or one along the tube leaves the choice to the arm.
    /// </summary>
    public ArmState TubeToward(in ArmFrame frame, GraspTube tube, float share, bool thumbToTip, Vector3 preferredRadial, IBodyClearance body, ReadOnlySpan<Part> own,
        ReadOnlySpan<Part> tubeParts, float seconds, int queries = 60) =>
        AskTube(frame, tube, share, thumbToTip, preferredRadial, body, own, tubeParts, seconds, queries);

    ArmState AskTube(in ArmFrame frame, GraspTube tube, float share, bool? thumbToTip, Vector3 preferredRadial, IBodyClearance body, ReadOnlySpan<Part> own,
        ReadOnlySpan<Part> tubeParts, float seconds, int queries) {
        Queries = 0;
        if (kind != Kind.Tube || requestedTip != thumbToTip) Release();
        (kind, this.tube, asked, requestedTip) = (Kind.Tube, tube, Math.Clamp(share, 0, 1), thumbToTip);
        if (thumbToTip is bool tip) toTip = tip;
        if (!frame.IsValid || tube.Count < 2 || !float.IsFinite(share)) return State = ArmState.None;
        radial = preferredRadial;
        if (searching || held && half) {
            // Compare at the same place, even on a bend. Allow half a search step so a moving tube can still be taken.
            var now = Preferred(frame, weighed.At);
            if (now.HasValue != weighed.Around.HasValue || MathF.Abs(MathF.IEEERemainder((now - weighed.Around) ?? 0, 360)) > 180f / Arounds) {
                if (searching) Relist(); // Only the lists are stale. A retry still counts as refused.
                else half = false;
            }
        }
        Leave(own, tubeParts);
        return Run(frame, body, seconds, queries);
    }

    /// <summary>
    /// Fingers into an opening to a depth, metres past its entry. Normally they bend to follow the stroke and the hand goes a quarter
    /// of the way. With <see cref="GraspOpening.Curl"/> set, the fingers curl by that angle and the hand supplies the depth.
    /// </summary>
    /// <param name="deepest">The deepest place of the stroke, metres past the entry: the same every frame.</param>
    /// <param name="inserted">A mask of the fingers that go in, index finger first, the thumb never; the rest of the hand stays outside.</param>
    public ArmState Finger(in ArmFrame frame, in GraspOpening opening, float depth, float deepest, int inserted, IBodyClearance body, ReadOnlySpan<Part> own,
        float seconds, int queries = 60) {
        Queries = 0;
        inserted &= 0b1111;
        if (kind != Kind.Finger || this.inserted != inserted) Release();
        (kind, this.opening, asked, this.deepest, this.inserted) = (Kind.Finger, opening, depth, deepest, inserted);
        float way = opening.In.Length();
        if (!frame.IsValid || inserted == 0 || !(way > 1e-6f) || !float.IsFinite(depth + deepest + opening.Entry.LengthSquared() + opening.HalfWidth + (opening.Curl ?? 0)))
            return State = ArmState.None;
        this.opening = opening with { In = opening.In / way, HalfWidth = MathF.Max(opening.HalfWidth, 0) };
        Leave(own, default);
        return Run(frame, body, seconds, queries);
    }

    /// <summary>The held grasp, for another machine.</summary>
    public GraspTold Tell() {
        var grip = Pose.Grip;
        for (int f = 0; f < ArmRig.Fingers && kind == Kind.Finger; f++) if ((inserted >> f & 1) != 0) grip[f] = new(setting.Knuckle);
        return new(setting, kind == Kind.Finger ? inserted : 0, grip, holdAt.Turn, holdAt.Point, kind == Kind.Tube ? Along : float.NaN);
    }

    void Leave(ReadOnlySpan<Part> own, ReadOnlySpan<Part> more) {
        if (leave.Length < own.Length + more.Length) leave = new Part[own.Length + more.Length];
        own.CopyTo(leave);
        more.CopyTo(leave.AsSpan(own.Length));
        leaveCount = own.Length + more.Length;
    }

    ReadOnlySpan<Part> Left => leave.AsSpan(0, leaveCount);

    ArmState Run(in ArmFrame frame, IBodyClearance body, float seconds, int queries) {
        if (StrokeRange is { } range) return State = RunStroke(frame, body, seconds, queries, range);
        if (held) {
            float elapsed = seconds > 0 ? MathF.Min(seconds, Hitch) : 0;
            State = Hold(frame, body, elapsed);
            if (Regrip) {
                retry = MathF.Max(0, retry - elapsed);
                if (State != ArmState.Held || Room >= -Buried || queries <= 0) searching = false;
                else if (retry == 0) {
                    half = false;
                    Search(frame, body, queries);
                }
            }
            return State;
        }
        (along, back) = (asked, 0);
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
                                 : FingerHand(rig, frame, opening, along, deepest, back, inserted, s, null, out wrist, out hand, ref grip, out judged);
    }

    /// <summary>
    /// How the hand lies in the frame of what it holds (round a tube: X along its skin the way the fingers wrap, Y in to its middle;
    /// in an opening: X the way in, Y to the side the choice of round gives), and the hand's point placed there, in its own frame.
    /// Spread: how far the inserted fingers' ends lie off their middle line, metres.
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

    // Round is counted from the shoulder. On a tube the chosen side points to the palm. In an opening
    // it points across the fingers toward the thumb, so that the curl can go the same way on either hand.
    float? Preferred(in ArmFrame frame, float share) {
        Vector3 at, way, across;
        if (kind == Kind.Finger) {
            if (!opening.Curl.HasValue || opening.CurlToward == default) return null;
            (at, way) = (opening.Entry, opening.In);
            across = Vector3.Cross(way, opening.CurlToward) * rig.ThumbSide;
            if (!(across.LengthSquared() > 1e-10f * opening.CurlToward.LengthSquared())) return null;
        } else {
            if (kind != Kind.Tube || radial == default) return null;
            (at, way, _) = tube!.At(share);
            across = radial - way * Vector3.Dot(radial, way);
            if (!(across.LengthSquared() > 1e-10f * radial.LengthSquared())) return null;
        }
        var zero = Toward(frame, at, way);
        return MathF.Atan2(Vector3.Dot(across, Vector3.Cross(way, zero)), Vector3.Dot(across, zero)) / ArmRig.Degree;
    }

    // Where a palm lies on a tube with the arm relaxed: on the arm's own outer side, facing in as for a handshake, and round with the
    // way it reaches. Counted as the choice of round is. Weight: less the more the tube itself runs that way, where any side is as good.
    (float Angle, float Weight) OuterSide(in ArmFrame frame, float share) {
        var (at, way, _) = tube!.At(share);
        var reach = frame.ToBody(at) - frame.Shoulder;
        reach = Vector3.Normalize(new Vector3(reach.X, 0, MathF.Max(reach.Z, 0) + Blend));
        var outer = Vector3.Transform(Vector3.Cross(Vector3.UnitY, reach) * rig.Out, frame.Turn);
        outer -= way * Vector3.Dot(outer, way);
        var zero = Toward(frame, at, way);
        return (MathF.Atan2(Vector3.Dot(outer, Vector3.Cross(way, zero)), Vector3.Dot(outer, zero)) / ArmRig.Degree, Outer * outer.LengthSquared());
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
            if (s.Slant != 0) turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, s.Slant * ArmRig.Degree) * turn;
            placed = new(turn, TubeContact(rig, frame));
        }
        hand = Quaternion.Normalize(Quaternion.Conjugate(frame.Turn) * place * placed.Turn);
        wrist = frame.ToBody(at + radial * (radius - TubePress)) - Vector3.Transform(placed.Point, hand);
        // A broad knuckle can touch before the palm. No amount of opening the finger
        // then clears it. Let that knuckle support the hand, also in the placement we tell.
        if (tube.Sliding && told == null) {
            float lift = 0;
            for (int f = 0; f < ArmRig.Fingers - 1; f++) {
                var open = ArmPose.FingerSweep(rig, frame, f, 0, new(-OpenMost, 0), wrist, hand);
                lift = MathF.Max(lift, -tube.WrapGap(open) - TubePress);
            }
            if (lift > 0) {
                var off = Vector3.Transform(Vector3.UnitY * lift, Quaternion.Inverse(placed.Turn));
                placed = placed with { Point = placed.Point + off };
                wrist -= Vector3.Transform(off, hand);
            }
        }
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
    static void Wrap(ArmRig rig, in ArmFrame frame, GraspTube tube, Vector3 wrist, Quaternion hand, ref Grip grip, Grip? resting = null) {
        Span<Sweep> fingers = stackalloc Sweep[(ArmRig.Fingers - 1) * 2];
        for (int f = 0; f < ArmRig.Fingers; f++) {
            bool thumb = f == ArmRig.Fingers - 1;
            var over = thumb ? fingers : default;
            float open = thumb ? ThumbOpen : OpenMost, most1 = thumb ? ThumbFirst : FirstMost, most2 = thumb ? ThumbSecond : SecondMost;
            // The first joint, open as far as needed, until either part touches, the rest straight on; then the second until the rest does.
            var old = resting is { } was ? was[f] : new Vector2(float.NaN);
            float first = Touch(rig, frame, tube, over, f, false, 0, -open, most1, wrist, hand, old.X);
            float second = Touch(rig, frame, tube, over, f, true, first, 0, most2, wrist, hand, old.Y);
            grip[f] = new(first, second);
            for (int part = 0; part < 2 && !thumb; part++) fingers[f * 2 + part] = ArmPose.FingerSweep(rig, frame, f, part, grip[f], wrist, hand);
        }
    }

    // The least gap, to the tube and to the limbs over it, of the parts that one joint moves: both for the first, the rest for the second.
    static float FingerGap(ArmRig rig, in ArmFrame frame, GraspTube tube, ReadOnlySpan<Sweep> over, int f, bool second, Vector2 bend, Vector3 wrist, Quaternion hand) {
        float gap = float.PositiveInfinity;
        for (int part = second ? 1 : 0; part < 2; part++) {
            var limb = ArmPose.FingerSweep(rig, frame, f, part, bend, wrist, hand, true);
            gap = MathF.Min(gap, tube.WrapGap(limb));
            foreach (var other in over) gap = MathF.Min(gap, GraspTube.Gap(limb, other));
        }
        return gap + TubePress;
    }

    /// <summary>
    /// The first bend of one joint from <paramref name="low"/> on (the second joint when <paramref name="second"/>, the other held at
    /// <paramref name="other"/>) at which the finger touches the tube or a limb over it; <paramref name="high"/> when it touches nowhere. A finger can
    /// pass a tube by, clear before and after, so the way is walked in steps of <see cref="Scan"/> and the step it touches in halved.
    /// </summary>
    static float Touch(ArmRig rig, in ArmFrame frame, GraspTube tube, ReadOnlySpan<Sweep> over, int f, bool second, float other, float low, float high, Vector3 wrist, Quaternion hand, float old) {
        // A grazing fingertip can have several very different bends that touch. Keep the one already
        // drawn while it still presses within half a millimetre of the intended depth.
        const float slack = .0005f;
        float stop = 0;
        if (old >= low && old <= high) {
            float gap = FingerGap(rig, frame, tube, over, f, second, Bend(old), wrist, hand);
            if ((gap >= -slack || old == low) && (gap <= slack || old == high)) return old;
            // Correct partway into that range. Going all the way to its middle on each change
            // makes a finger follow even a small to-and-fro along a taper at full extension.
            stop = MathF.CopySign(.7f * slack, gap);
        }
        if (FingerGap(rig, frame, tube, over, f, second, Bend(low), wrist, hand) <= stop) return low;
        for (float clear = low; clear < high;) {
            float to = MathF.Min(clear + Scan, high);
            if (FingerGap(rig, frame, tube, over, f, second, Bend(to), wrist, hand) > stop) {
                clear = to;
                continue;
            }
            for (int i = 0; i < 9; i++) {
                float mid = (clear + to) / 2;
                if (FingerGap(rig, frame, tube, over, f, second, Bend(mid), wrist, hand) > stop) clear = mid;
                else to = mid;
            }
            return clear;
        }
        return high;

        Vector2 Bend(float v) => second ? new(other, v) : new(v, other);
    }

    /// <summary>
    /// The hand with its inserted fingers hooked into the deepest place, their ends along the way in, and from there a share of the way to
    /// the depth. The rest of that way the fingers go by their own bends.
    /// </summary>
    /// <param name="back">Metres the hand is further along the way in than that.</param>
    /// <param name="told">How the hand lies, as another machine measured it; null: measured here.</param>
    static bool FingerHand(ArmRig rig, in ArmFrame frame, in GraspOpening opening, float depth, float deepest, float back, int inserted, in GraspSetting s,
        Placed? told, out Vector3 wrist, out Quaternion hand, ref Grip grip, out Placed placed) {
        (wrist, hand, placed) = (default, Quaternion.Identity, default);
        // All of it in the hand's own frame. The fingers' ends, square to what they bend about: so a bend keeps the tip in the plane of the way in.
        Vector3 middle = default, tip = default, u = default;
        int n = 0;
        for (int f = 0; f < ArmRig.Fingers - 1; f++) {
            if ((inserted >> f & 1) == 0) continue;
            var finger = new Hooked(rig, frame, f, s.Knuckle);
            (middle, tip, u) = (middle + finger.Middle, tip + finger.Tip, u + finger.Way);
            n++;
        }
        if (n == 0) return false;
        (middle, tip) = (middle / n, tip / n);
        if (told is { } given) placed = given;
        else {
            if (!(u.LengthSquared() > 1e-8f)) return false;
            u = Vector3.Normalize(u);
            var across = Across(rig);
            across -= u * Vector3.Dot(across, u);
            if (across.LengthSquared() < 1e-6f) return false;
            float spread = 0;
            for (int f = 0; f < ArmRig.Fingers - 1 && n > 1; f++) {
                if ((inserted >> f & 1) == 0) continue;
                var finger = new Hooked(rig, frame, f, s.Knuckle);
                var (off, offTip) = (finger.Middle - middle, finger.Tip - tip);
                spread = MathF.Max(spread, MathF.Max((off - u * Vector3.Dot(off, u)).Length(), (offTip - u * Vector3.Dot(offTip, u)).Length()));
            }
            float size = Vector3.Distance(frame.ToWorld(Vector3.UnitX), frame.ToWorld(default));
            placed = new(Quaternion.Inverse(ArmRig.Basis(u, Vector3.Normalize(across))), tip, spread * size);
        }
        // Told, the tips are where the mesh there has them, not where this rig's guess of a finger does.
        var axis = Vector3.Transform(Vector3.UnitX, Quaternion.Inverse(placed.Turn));
        var by = axis * ((1 - HandShare) * (depth - deepest));
        float advance = deepest + opening.HandTravel * (depth - deepest) + back;
        for (int f = 0; f < ArmRig.Fingers - 1; f++) {
            if ((inserted >> f & 1) == 0) continue;
            var finger = new Hooked(rig, frame, f, s.Knuckle);
            if (opening.Curl is not { } curl) grip[f] = finger.Drawn(placed.Point - tip, by);
            else {
                // Keep the fitted approach. The ends sweep across the channel while their centre stays at depth.
                grip[f] = finger.Curled(curl, placed.Point - tip, out var lost);
                advance += Vector3.Dot(lost, axis) / n;
            }
        }
        var turned = Quaternion.Conjugate(frame.Turn);
        var inward = Vector3.Normalize(Vector3.Transform(opening.In, turned));
        var side = Vector3.Transform(Toward(frame, opening.Entry, opening.In), turned);
        side = Vector3.Transform(side, Quaternion.CreateFromAxisAngle(inward, s.Around * ArmRig.Degree));
        hand = Quaternion.Normalize(ArmRig.Basis(inward, side) * placed.Turn);
        wrist = frame.ToBody(opening.Entry) + inward * advance - Vector3.Transform(placed.Point, hand);
        return true;
    }

    /// <summary>A finger as two lines, knuckle to second joint to tip, both joints bent by the hook. In the hand's frame.</summary>
    readonly struct Hooked {
        readonly Vector3 knuckle, first, second; // the lines at no bend
        readonly Vector3 aboutFirst, aboutSecond;
        readonly Quaternion one, two;
        readonly float hook;
        /// <summary>The way its end points, square to what the second joint bends about.</summary>
        public readonly Vector3 Way;

        public Hooked(ArmRig rig, in ArmFrame frame, int f, float hook) {
            var limb = rig.FingerLimbs[f * 2 + 1];
            var size = frame.Fingers[f];
            var end = Vector3.Normalize(limb.B - limb.A);
            this.hook = hook;
            knuckle = rig.Knuckles[f] * frame.AlongHand;
            first = (rig.Middles[f] - rig.Knuckles[f]) * size.X;
            second = (limb.B - rig.Middles[f]) * size.X + end * limb.RadiusB * size.Y;
            (aboutFirst, aboutSecond) = rig.Curls(f);
            (one, two) = rig.Bent(f, new(hook));
            Way = Vector3.Transform(Vector3.Normalize(Vector3.Transform(end - aboutSecond * Vector3.Dot(end, aboutSecond), two)), one);
        }

        public Vector3 Middle => knuckle + Vector3.Transform(first, one);
        public Vector3 Tip => Middle + Vector3.Transform(Vector3.Transform(second, two), one);

        public Vector2 Curled(float degrees, Vector3 off, out Vector3 lost) {
            float bend = Math.Clamp(hook + degrees, 0, SecondMost);
            var delta = Quaternion.CreateFromAxisAngle(Vector3.Transform(aboutSecond, one), (bend - hook) * ArmRig.Degree);
            var end = Tip + off - Middle;
            lost = end - Vector3.Transform(end, delta);
            return new(hook, bend);
        }

        /// <summary>
        /// The bends with the tip moved so far, or as far on the way there as they go. Off: where the tip really is, from where this
        /// finger has it.
        /// </summary>
        public Vector2 Drawn(Vector3 off, Vector3 by) {
            if (by == default) return new(hook);
            var end = second + Vector3.Transform(Vector3.Transform(off, Quaternion.Inverse(one)), Quaternion.Inverse(two));
            var from = Tip + off - knuckle;
            if (Bends(end, from + by, out var bend)) return bend;
            float low = 0, high = 1;
            var drawn = new Vector2(hook);
            for (int i = 0; i < 14; i++) {
                float middle = (low + high) / 2;
                if (Bends(end, from + by * middle, out bend)) (low, drawn) = (middle, bend);
                else high = middle;
            }
            return drawn;
        }

        // The two bends that take the tip to a place from the knuckle. False: past what they bend, or too far away.
        bool Bends(Vector3 end, Vector3 to, out Vector2 bend) {
            // How far off the tip is goes by the second joint alone: first * end turned by it is flat + a cosine that is greatest where straightest.
            float flat = Vector3.Dot(first, aboutSecond) * Vector3.Dot(end, aboutSecond);
            float x = Vector3.Dot(first, end) - flat, y = Vector3.Dot(first, Vector3.Cross(aboutSecond, end));
            float c = ((to.LengthSquared() - first.LengthSquared() - end.LengthSquared()) / 2 - flat) / MathF.Sqrt(x * x + y * y);
            bend = default;
            if (!(MathF.Abs(c) <= 1)) return false;
            float b = MathF.Atan2(y, x) + MathF.Acos(c);
            // Then the first turns it there.
            var at = first + Vector3.Transform(end, Quaternion.CreateFromAxisAngle(aboutSecond, b));
            float a = MathF.Atan2(Vector3.Dot(aboutFirst, Vector3.Cross(at, to)), Vector3.Dot(at, to) - Vector3.Dot(aboutFirst, at) * Vector3.Dot(aboutFirst, to));
            bend = new Vector2(a, b) / ArmRig.Degree;
            return bend.X is >= -OpenMost and <= FirstMost && bend.Y is >= 0 and <= SecondMost;
        }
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
        // No answer: nothing to take hold by, and no reason to let go.
        if (c.Quality is Quality.Unknown or Quality.Unavailable || !float.IsFinite(room))
            return held ? -Buried : float.NegativeInfinity;
        return room;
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
    float InBody(in ArmFrame frame, in ArmPose pose, in Grip grip, IBodyClearance body, float most, float floor, out float room, bool placed = false) {
        float price = ArmIn(frame, pose, body, most, floor, out room);
        if (!(price < most) || room < floor) return price;
        price += HandIn(frame, pose, grip, body, most - price, floor, out float hand, placed);
        room = MathF.Min(room, hand);
        return price;
    }

    float ArmIn(in ArmFrame frame, in ArmPose pose, IBodyClearance body, float most, float floor, out float room) {
        float price = 0;
        room = float.PositiveInfinity;
        for (int i = 0; i < Limbs && price < most && room >= floor; i++) {
            var (sweep, press) = Limb(frame, pose, i);
            float at = Deep(body, sweep, press);
            if (kind == Kind.Tube) at = MathF.Min(at, tube!.Gap(sweep) + press);
            // The arm's reserve counts as well: it goes a little clear, not just clear.
            Count(at, Reserve, ref price, ref room);
        }
        return price;
    }

    // The palm lies on the tube as it is, by the hand's shape and not by the choices: only the bodies are asked about.
    float HandIn(in ArmFrame frame, in ArmPose pose, in Grip grip, IBodyClearance body, float most, float floor, out float room, bool placed = false) {
        float price = 0;
        room = float.PositiveInfinity;
        for (int i = Limbs; i < Limbs + ArmRig.PalmLimbs && price < most && room >= floor; i++) {
            var (sweep, press) = Limb(frame, pose, i);
            Count(Deep(body, sweep, press), 0, ref price, ref room);
        }
        for (int f = 0; f < ArmRig.Fingers && price < most && room >= floor; f++) {
            bool free = kind == Kind.Finger && (inserted >> f & 1) == 0;
            if (free && !placed) {
                // It opens as far as it has to.
                float at = FingerDeep(frame, f, f == ArmRig.Fingers - 1 ? ThumbRest : Curled, pose, body);
                Count(at < 0 ? MathF.Max(at, FingerDeep(frame, f, default, pose, body)) : at, 0, ref price, ref room);
                continue;
            }
            for (int part = 0; part < 2; part++) {
                var sweep = ArmPose.FingerSweep(rig, frame, f, part, grip[f], pose.WristAt, pose.Hand, kind == Kind.Tube);
                if (kind == Kind.Finger && !free && !Outside(sweep, out sweep)) continue;
                Count(Deep(body, sweep, ArmSolver.HandPress), 0, ref price, ref room);
            }
        }
        return price;
    }

    static void Count(float at, float reserve, ref float price, ref float room) {
        room = MathF.Min(room, at);
        float deep = MathF.Max(reserve - at, 0) / Firm;
        price += deep + deep * deep;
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
        float end = MathF.Max(along, deepest) + ChannelMore;
        bool InChannel(Vector3 p, float on) => on >= -ChannelOut && on <= end &&
            (p - opening.Entry - opening.In * on).Length() <= wide;
        bool inA = InChannel(limb.A, a), inB = InChannel(limb.B, b);
        if (inA && inB) return false;
        if (!inA && !inB) return true;
        // Cut where it leaves the channel: a hooked finger may do so through its side.
        float low = 0, high = 1; // of the way from the end that is in
        for (int i = 0; i < 8; i++) {
            float middle = (low + high) / 2, t = inA ? middle : 1 - middle;
            if (InChannel(Vector3.Lerp(limb.A, limb.B, t), float.Lerp(a, b, t))) low = middle;
            else high = middle;
        }
        high = inA ? high : 1 - high;
        var cut = Vector3.Lerp(limb.A, limb.B, high);
        float r = float.Lerp(limb.RadiusA, limb.RadiusB, high);
        outside = inA ? new(cut, limb.B, r, limb.RadiusB) : new(limb.A, cut, limb.RadiusA, r);
        return true;
    }

    /// <summary>The arm for these choices, its hand at along; no fingers but the inserted ones. Default where it reaches none.</summary>
    ArmPose Bare(in ArmFrame frame, in GraspSetting s, out Grip grip) {
        grip = default;
        return Hand(frame, s, out var wrist, out var hand, ref grip, false) ? ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward)) : default;
    }

    // An arm to take hold with, and one that may still be held.
    static bool Easy(in ArmPose pose) => pose.Reaches && ArmLimits.Take(pose.Angles).Most <= 1;
    static bool Kept(in ArmPose pose) => pose.Reaches && ArmLimits.Keep(pose.Angles).Most <= 1;

    /// <summary>Whether these choices make a grasp that is clear, the arm with its reserve.</summary>
    bool Clear(in ArmFrame frame, in GraspSetting s, IBodyClearance body) {
        var pose = Bare(frame, s, out var grip);
        if (!Easy(pose) || ArmRoom(frame, pose, body) < Reserve) return false;
        // The fingers round the tube only for an arm that is clear: wrapping costs more than all the rest.
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
        // The hand rests on what it holds and on the skin by it: clear is enough, it keeps no reserve.
        return HandRoom(frame, pose.WristAt, pose.Hand, ref grip, body, 0) >= 0;
    }

    // What is comfortable, as ArmSolver has it. The fingers play no part: the hand is not wrapped for it. An arm past what may be taken
    // but within what may be kept costs more the further past it is, so that it comes back; past that it costs more than any clear or
    // comfortable one gains.
    float Cost(in ArmFrame frame, in GraspSetting s, in ArmPose pose, float at, float? preferred) {
        if (!pose.Reaches) return 2 * Past;
        float keep = ArmLimits.Keep(pose.Angles).Most;
        if (!(keep <= 1)) return Past + 100 * MathF.Min(keep - 1, 5);
        var take = ArmLimits.Take(pose.Angles);
        float swing = (s.Swing - (float.IsFinite(PreferredSwing) ? Math.Clamp(PreferredSwing, -180, 180) : 0)) / 90, around = s.Around / 90;
        if (kind == Kind.Tube && requestedTip == null) {
            // Any side and either thumb will do: the one that leaves shoulder, elbow and wrist the most relaxed.
            var (angle, weight) = OuterSide(frame, at);
            around = MathF.IEEERemainder(s.Around - angle, 360) / 90;
            swing *= 90 / Relaxed;
            return swing * swing + ArmLimits.WristOff(pose.Angles) + take.Shoulder * take.Shoulder + weight * around * around +
                .1f * (s.Raise * s.Raise + s.Forward * s.Forward) / 64 + .3f * s.Slant * s.Slant / 900 + 20 * MathF.Max(take.Most - 1, 0);
        }
        float turn = .1f * around * around;
        if (preferred is float asked) {
            float off = MathF.IEEERemainder(s.Around - asked, 360) / 90;
            turn = Directed * off * off;
        }
        return swing * swing + take.Wrist * take.Wrist + .5f * take.Shoulder * take.Shoulder + turn +
            .1f * (s.Raise * s.Raise + s.Forward * s.Forward) / 64 + .05f * s.Knuckle / 90 + .3f * s.Slant * s.Slant / 900 + 20 * MathF.Max(take.Most - 1, 0);
    }

    /// <summary>For a person to read: how deep these choices are in the body, and how far into the joints' ranges.</summary>
    internal string Why(in ArmFrame frame, IBodyClearance body) => Why(frame, setting, body);

    internal string Why(in ArmFrame frame, in GraspSetting s, IBodyClearance body) {
        var pose = Bare(frame, s, out var grip);
        if (!pose.Reaches) return $"{s}: out of reach";
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
        float price = InBody(frame, pose, grip, body, float.PositiveInfinity, float.NegativeInfinity, out float room);
        return $"{s}: keep {ArmLimits.Keep(pose.Angles).Most:F2}, cost {Cost(frame, s, pose, along, Preferred(frame, along)):F2} and {price:F2} for the body, room {room * 1000:F1} mm";
    }

    /// <summary>For a person to read: the choices the joints allow here, the one least in the body and the most comfortable ones.</summary>
    internal string Choices(in ArmFrame frame, IBodyClearance body, int show, out float least) {
        searching = false;
        (along, back) = (asked, 0);
        do Search(frame, body, 0);
        while (searching && !built);
        var grips = new Dictionary<(float, bool), Grip>();
        least = float.NegativeInfinity;
        int best = 0;
        for (int i = 0; i < options; i++) {
            var choice = SelectOption(i);
            var pose = Bare(frame, choice, out var grip);
            // Wrapped once for all the arms of a hand.
            var key = (choice.Around, toTip);
            if (kind == Kind.Tube && pose.Reaches && !grips.TryGetValue(key, out grip)) {
                Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
                grips[key] = grip;
            }
            InBody(frame, pose, grip, body, float.PositiveInfinity, least, out float room);
            if (room > least) (least, best) = (room, i);
        }
        var text = $"{options} choices";
        if (options > 0) text += $", least in the body {Why(frame, SelectOption(best), body)}";
        for (int i = 0; i < Math.Min(show, options); i++) text += $"; {Why(frame, SelectOption(i), body)}";
        Release();
        return text;
    }

    // ---- searching

    // Sorting and the per-frame query limit separate a hand's construction from its clearance tests.
    GraspSetting SelectOption(int index) {
        toTip = option[index].ToTip;
        return option[index].Setting;
    }

    // A held hand keeps its slant: another arm for it is no reason to turn the palm.
    int FirstSlant => held ? Math.Max(Array.IndexOf(Slants, setting.Slant), 0) : 0;
    // Without a plan, once both ways of a slant are done, another is only for a hand in the body or one that goes round to the far side of
    // what was asked.
    bool MoreSlants(in ArmFrame frame) => !Planned && kind == Kind.Tube && !held && slant < Slants.Length - 1 && Within(frame) &&
        !(slant % 2 == 0 && float.IsFinite(bestCost) && foundRoom >= StrokeClose &&
          !(MathF.Abs(MathF.IEEERemainder((found.Setting.Around - weighed.Around) ?? 0, 360)) > 90));

    void Relist() => (built, hands, handNext, slant, any, bestCost) = (false, -1, 0, FirstSlant, false, float.PositiveInfinity);

    // The same hands from the first again: how deep in a body they may be has changed.
    void Retry() => (searching, built, handNext) = (true, false, 0);

    // On to the next hands, the next slant, or a short slide away. False: there's nothing left.
    bool Next(in ArmFrame frame) {
        built = false;
        if (handNext < hands) return true;
        if (MoreSlants(frame)) {
            (slant, hands, handNext) = (slant + 1, -1, 0);
            return true;
        }
        // Some arms can hold here but cannot take hold here with the reserve for moving.
        // On a sliding grip, also try either side of the ask.
        if (any || kind != Kind.Tube || held || pickup >= (StrokeRange != null ? 2 : tube!.Sliding ? 3 : 1)) return false;
        pickup++;
        Relist();
        return true;
    }

    // A tube further off than the arm is long: no slant brings it nearer, so it's refused as soon as without them.
    bool Within(in ArmFrame frame) {
        var (at, _, radius) = tube!.At(along);
        return frame.ToBody(at).Length() <= frame.Shoulder.Length() + frame.Upper + frame.Fore + TubeContact(rig, frame).Length() + radius;
    }

    ArmState Search(in ArmFrame frame, IBodyClearance body, int queries) {
        if (!searching) {
            (searching, pickup, tries) = (true, 0, 0);
            Relist();
        }
        while (true) {
            int used = Queries;
            var state = ArmState.Searching;
            Place();
            if (built) state = Pick(frame, body, queries);
            else {
                // (for a planned stroke the hands of all slants are a list of their own)
                bool ready = hands >= 0 || !Planned;
                if (hands < 0) ListHands(frame);
                if (ready) ListArms(frame);
            }
            if (state != ArmState.Searching || slant == FirstSlant) return state;
            queries -= Queries - used + ListQueries;
            if (queries <= 0) return state;
        }
    }

    void Place() {
        if (StrokeRange != null) along = StrokeStart;
        else if (pickup == 1) along = .5f;
        else if (pickup >= 2) {
            float step = MathF.Min(.25f, Unit(Far));
            along = Math.Clamp(asked + (pickup == 2 ? step : -step), 0, 1);
        }
    }

    // Every hand, by its most comfortable arm with the collar at rest. No body query.
    void ListHands(in ArmFrame frame) {
        hands = 0;
        weighed = (along, Preferred(frame, along));
        // A regrip can move the elbow and palm, but mustn't turn a held hand over mid-stroke.
        bool either = kind == Kind.Tube && requestedTip == null && !held;
        int shapes = kind == Kind.Finger ? Hooks : either ? 2 : 1;
        int last = Planned && Within(frame) ? Slants.Length - 1 : slant;
        for (int l = slant; l <= last; l++)
            for (int a = 0; a < Arounds; a++)
                for (int k = 0; k < shapes; k++) {
                    if (either) toTip = k == 0;
                    Grip grip = default;
                    var s = new GraspSetting((a - Arounds / 2) * 360f / Arounds, kind == Kind.Finger ? hooks[k] : 0, 0, 0, 0, Slants[l]);
                    if (!Hand(frame, s, out var wrist, out var turn, ref grip, false)) continue;
                    // (one that needs the collar's help comes after all the others)
                    float ease = Past + hands;
                    for (int i = 0; i < Swings && Planned; i++) {
                        var pose = ArmPose.Build(rig, frame, wrist, turn, new(0, (i - Swings / 2) * 10, 0, 0));
                        if (Easy(pose)) ease = MathF.Min(ease, Cost(frame, s with { Swing = (i - Swings / 2) * 10 }, pose, along, weighed.Around));
                    }
                    hand[hands] = (s, toTip);
                    handEase[hands++] = ease;
                }
        Array.Sort(handEase, hand, 0, hands);
    }

    // Every arm the joints allow the next hands, the most comfortable first. No body query.
    void ListArms(in ArmFrame frame) {
        options = 0;
        for (int end = Planned ? Math.Min(hands, handNext + HandsBest) : hands; handNext < end; handNext++) {
            Grip grip = default;
            (var at, toTip) = hand[handNext];
            if (!Hand(frame, at, out var wrist, out var turn, ref grip, false)) continue;
            foreach (var c in collars)
                for (int i = 0; i < Swings; i++) {
                    var s = at with { Swing = (i - Swings / 2) * 10, Raise = c.X, Forward = c.Y };
                    var pose = ArmPose.Build(rig, frame, wrist, turn, new(0, s.Swing, s.Raise, s.Forward));
                    if (!Easy(pose)) continue;
                    option[options] = (s, toTip);
                    cost[options++] = Cost(frame, s, pose, along, weighed.Around);
                }
        }
        any |= options > 0;
        if (options == 0 && Next(frame)) return;
        Array.Sort(cost, option, 0, options);
        if (StrokeRange != null) RankStroke(frame);
        if (Planned) options = Math.Min(options, ArmsBest);
        Array.Fill(handCost, float.NaN);
        (next, built) = (0, true);
    }

    ArmState Pick(in ArmFrame frame, IBodyClearance body, int queries) {
        // The most comfortable clear one, or the one whose comfort and being in the body together cost least, as while it is held: once no
        // other can be better, however clear. Every choice tried counts as a query too, so that ones failing before any query still end the call.
        // A replacement has to leave a little room for sway. The old arm has already used some queries to stay held.
        float floor = StrokeRange != null ? StrokeFloor : held ? Reserve - Buried : -Buried;
        int used = Queries;
        for (int tried = 0; next < options && cost[next] < bestCost; tried++) {
            if (Queries - used + tried >= queries) return ArmState.Searching;
            var s = SelectOption(next);
            float at = cost[next++];
            // Opposite wraps at the same angle have different wrists and different clearances.
            int shape = kind == Kind.Finger ? Array.IndexOf(hooks, s.Knuckle) : toTip ? 0 : 1;
            int h = (Array.IndexOf(Slants, s.Slant) * Arounds + (int)MathF.Round(s.Around * Arounds / 360) + Arounds / 2) * Hooks + shape;
            if (handRoom[h] < floor && !float.IsNaN(handCost[h]) || at + handCost[h] >= bestCost) {
                tried--;
                continue;
            }
            var pose = Bare(frame, s, out var grip);
            if (!Easy(pose)) continue;
            if (float.IsNaN(handCost[h])) {
                // Wrapping costs more than all the rest.
                if (kind == Kind.Tube) {
                    Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
                    tried += 10;
                }
                handCost[h] = HandIn(frame, pose, grip, body, float.PositiveInfinity, floor, out handRoom[h]);
                if (handRoom[h] < floor) continue;
            }
            at += handCost[h];
            float price = ArmIn(frame, pose, body, bestCost - at, floor, out float room);
            if (held && (room < floor || !(at + price < bestCost) || !Ends(frame, body, s))) continue;
            bool clear = handCost[h] + price == 0;
            if (clear && Clear(frame, s, body)) {
                // The rest of this list is less comfortable.
                (found, bestCost, foundAt, foundRoom) = (option[next - 1], at, along, 0);
                break;
            }
            // As good as clear, but not proven.
            at += clear ? Worth : price;
            if (room >= floor && at < bestCost) (found, bestCost, foundAt, foundRoom) = (option[next - 1], at, along, MathF.Min(room, handRoom[h]));
        }
        if (float.IsFinite(bestCost) && !MoreSlants(frame)) return Begin(frame, body);
        return Next(frame) ? ArmState.Searching : Refuse();
    }

    ArmState Refuse() {
        if (held) {
            (searching, retry) = (false, AgainAfter);
            return ArmState.Held;
        }
        (searching, refused, since, refusedAt) = (false, true, 0, asked);
        return ArmState.Refused;
    }

    // A grip good here but buried at the other end would change back on every stroke.
    bool Ends(in ArmFrame frame, IBodyClearance body, in GraspSetting choice) {
        float low = MathF.Min(least, leastBefore), high = MathF.Max(most, mostBefore);
        return (low == along || Fits(frame, body, choice, low)) && (high == along || high == low || Fits(frame, body, choice, high));
    }

    bool Fits(in ArmFrame frame, IBodyClearance body, in GraspSetting choice, float at) {
        float here = along;
        along = at;
        var pose = Bare(frame, choice, out var grip);
        along = here;
        if (!Easy(pose)) return false;
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip);
        InBody(frame, pose, grip, body, float.PositiveInfinity, Reserve - Buried, out float room);
        return room >= Reserve - Buried;
    }

    // What was found may be some calls old, and the stroke has gone on: held where it is asked for, or short of that as a held hand is.
    // Where the joints allow neither any more, the choices are listed anew.
    ArmState Begin(in ArmFrame frame, IBodyClearance body) {
        toTip = this.found.ToTip;
        var found = this.found.Setting;
        var (was, to) = kind == Kind.Tube ? (foundAt, StrokeRange == null && pickup >= 2 ? foundAt : asked) : (0, 0);
        if (held) {
            if (!Fits(frame, body, found, along) || !Ends(frame, body, found)) return Refuse();
            previous = setting;
        } else if (!Nearest(frame, found, was, to, Unit(Far))) {
            Relist();
            return ++tries < 4 ? ArmState.Searching : Refuse();
        }
        if (!held) {
            previous = null;
            least = most = leastBefore = mostBefore = asked;
            (begun, restingAt, restingFor) = (0, asked, 0);
        }
        var state = Put(frame, body, float.PositiveInfinity, found);
        if (StrokeRange != null && state == ArmState.Lost && kind == Kind.Tube && Able(frame, found, foundAt))
            state = Put(frame, body, float.PositiveInfinity, found);
        if (state != ArmState.Held) return state;
        changed = true;
        (setting, aim, goal, held, searching) = (found, found, found, true, false);
        retry = 0;
        (move, half, gone) = (0, false, 0);
        return state;
    }

    // ---- holding

    // A hand stopped by the joints may follow the stroke plus a little, so it catches up without jumping.
    float StrokeStep(float seconds) => Unit(CatchUp * seconds) + (kind == Kind.Tube ? MathF.Abs(asked - before) : 0);

    // One frame of a held grasp. The hand is where it is asked to be. The choices go toward the best ones at no more than their speeds,
    // whatever moves; the body has a say in which are best, never in whether the hand is held or where.
    ArmState Hold(in ArmFrame frame, IBodyClearance body, float seconds) {
        Been(seconds);
        if (!searching) Look(frame, body);
        aim = Toward(aim, goal, seconds);
        var eased = Toward(setting, aim, seconds);
        // With a finger in it is the hand that stays back, not the finger's stroke.
        var (was, to) = kind == Kind.Tube ? (Along, asked) : (stood, 0);
        float far = Unit(Far), step = far;
        if (gone == 0) {
            step = StrokeStep(seconds);
            to = was + Math.Clamp(to - was, -step, step);
        }
        // Where the joints leave the new choices no place near, the ones before; then a place further off.
        bool goes = Nearest(frame, eased, was, to, step);
        if (!goes && !Nearest(frame, setting, was, to, step)) {
            goes = Nearest(frame, eased, was, to, far);
            if (!goes && !Nearest(frame, setting, was, to, far)) {
                // The tube may have moved since the change. Keep the old reach before giving up the hold.
                if (previous is { } old && Nearest(frame, old, was, to, far)) {
                    setting = aim = goal = old;
                    previous = null;
                    changed = true;
                    (searching, half, move, gone, retry) = (false, false, 0, 0, AgainAfter);
                    return Put(frame, body, float.PositiveInfinity, setting);
                }
                // Keep the last pose available while the choices go on to better ones.
                setting = eased;
                if (++gone >= LostMost) held = searching = false;
                return ArmState.Lost;
            }
        }
        if (goes) setting = eased;
        if (gone > 0) (gone, seconds) = (0, float.PositiveInfinity);
        return Put(frame, body, seconds, setting);
    }

    // The places of a stroke, which its choices are weighed for from one end to the other, so that they need not change within it.
    void Been(float seconds) {
        // The elbow that covers a stroke can leave a resting hand just out of reach, sliding
        // on a taper with every breath. Forget the ends after a pause, well past a reversal.
        if (kind == Kind.Tube && tube!.Sliding) {
            if (MathF.Abs(asked - restingAt) > Unit(.0005f)) (restingAt, restingFor) = (asked, 0);
            else if (restingFor < 1 && (restingFor += seconds) >= 1) {
                least = most = leastBefore = mostBefore = asked;
                half = false;
            }
        }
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
        var preferred = Preferred(frame, at);
        float now = Total(frame, goal, at, preferred, body, float.PositiveInfinity);
        // No further than to where it can't be better any more.
        float gain = now - Total(frame, tried, at, preferred, body, still ? now - Worth : half ? now + gained - 2 * Worth : float.PositiveInfinity);
        if (half) gain = (gain + gained) / 2;
        else if (!still) {
            weighed = (at, preferred);
            (gained, half) = (gain, true);
            return;
        }
        half = false;
        // Paying less at one end must not cost a sliding grip the whole middle of the stroke.
        if (gain > Worth && !still && kind == Kind.Tube && tube!.Sliding) {
            float mid = (from + to) / 2;
            if (!Able(frame, tried, mid) && Able(frame, goal, mid)) gain = 0;
        }
        if (gain > Worth) goal = tried;
        else move = (move + 1) % climbs.Length;
    }

    // Comfort and being in the body together, with the hand at a place.
    float Total(in ArmFrame frame, in GraspSetting s, float at, float? preferred, IBodyClearance body, float upTo) {
        float here = along;
        along = at;
        var pose = Bare(frame, s, out var grip);
        float sum = Cost(frame, s, pose, at, preferred);
        if (sum < Past) sum += InBody(frame, pose, kind == Kind.Tube ? Pose.Grip : grip, body, upTo - sum, float.NegativeInfinity, out _);
        along = here;
        return sum;
    }

    static GraspSetting Step(in GraspSetting s, Vector4 by) => s with {
        Around = MathF.IEEERemainder(s.Around + by.X, 360), Swing = s.Swing + by.Y,
        Raise = Math.Clamp(s.Raise + by.Z, -12, 12), Forward = Math.Clamp(s.Forward + by.W, -12, 12)
    };

    /// <summary>
    /// Told choices so many seconds on their way to newer ones, no faster than a held grasp changes its own and softly to rest: for a
    /// screen that is told only some times a second. The hook is taken at once, since the hand is told for it.
    /// </summary>
    public static GraspSetting Ease(in GraspSetting from, in GraspSetting to, float seconds) =>
        Toward(from, to, seconds > 0 ? MathF.Min(seconds, Hitch) : 0) with { Knuckle = to.Knuckle, Slant = to.Slant };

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

    // The hand at a place, or as near to it from where it was as the joints let these choices be. False: nowhere within so far of where it was.
    bool Nearest(in ArmFrame frame, in GraspSetting s, float was, float to, float within) {
        if (Able(frame, s, to)) return true;
        float good = was, bad = to;
        for (int i = 1; !Able(frame, s, good); i++) {
            if (i > 10 || within == 0) return false;
            good = was + within / 5 * ((i + 1) / 2) * (i % 2 == 0 ? -1 : 1);
            if (kind == Kind.Tube) good = Math.Clamp(good, 0, 1);
            bad = (good - was) * (to - was) > 0 ? to : was;
        }
        for (int i = 0; i < 12; i++) {
            float middle = (good + bad) / 2;
            if (Able(frame, s, middle)) good = middle;
            else bad = middle;
        }
        Stand(good);
        return true;
    }

    void Stand(float at) => (along, back) = kind == Kind.Tube ? (at, 0) : (asked, at);

    bool Able(in ArmFrame frame, in GraspSetting s, float at) {
        Stand(at);
        return (!Planned || OnStroke()) && Kept(Bare(frame, s, out _));
    }

    // The pose of the choices with the hand at along, its fingers with it, as far as they get in so many seconds.
    ArmState Put(in ArmFrame frame, IBodyClearance body, float seconds, in GraspSetting choice) {
        var pose = Bare(frame, choice, out var grip);
        bool following = float.IsFinite(seconds);
        if (kind == Kind.Tube) Wrap(rig, frame, tube!, pose.WristAt, pose.Hand, ref grip,
            tube!.Sliding && following ? Pose.Grip : null);
        else
            for (int f = 0; f < ArmRig.Fingers; f++)
                if ((inserted >> f & 1) == 0) grip[f] = Opened(frame, f, pose.WristAt, pose.Hand, body, out _);
        if (following) grip = Eased(Pose.Grip, grip, seconds, kind == Kind.Finger ? inserted : 0);
        // The winning choice may be from an earlier frame. Check the actual grip before publishing it.
        if (!held && StrokeRange == null) {
            InBody(frame, pose, grip, body, float.PositiveInfinity, -Buried, out float room, placed: true);
            if (!(room >= -Buried)) return Refuse();
        }
        // Begin places a new grip with unlimited time. Once on the tube, clipping is preferable
        // to freezing the hand or sending the arm home. Nearest already checked travel and joints.
        if (StrokeRange != null && !(following && kind == Kind.Tube)) {
            float floor = StrokeFloor - StrokeGive;
            InBody(frame, pose, grip, body, float.PositiveInfinity, floor, out float room, placed: true);
            Room = room;
            if (room < floor || !OnStroke()) return ArmState.Lost;
        }
        Pose = pose.With(grip, kind == Kind.Tube);
        (Along, stood, before, holdAt) = (along + back, back, asked, judged);
        if (StrokeRange != null) return ArmState.Held;
        Room = float.PositiveInfinity;
        for (int i = 0; i < Limbs; i++) {
            var (sweep, press) = Limb(frame, pose, i);
            Room = MathF.Min(Room, Deep(body, sweep, press));
        }
        return ArmState.Held;
    }

    // The fingers from how they were to where they lie now, so many seconds on: where a finger's end slides off what it lay on, the bend it
    // touches at jumps. A few frames in it look better than a finger that snaps. Those that are in go with the stroke.
    static Grip Eased(in Grip was, Grip to, float seconds, int inserted) {
        var most = new Vector2(FingerSpeed * seconds);
        for (int f = 0; f < ArmRig.Fingers; f++)
            if ((inserted >> f & 1) == 0) to[f] = was[f] + Vector2.Clamp(to[f] - was[f], -most, most);
        return to;
    }

    // ---- told

    /// <summary>
    /// A grasp round a tube that was told, on this body and this tube, at the share the stroke has here: nothing but bones needed.
    /// The palm touches where it was told to, so a rig without the mesh makes the same hand. The fingers bend as told, and away from
    /// where they were told for (<see cref="GraspTold.Along"/>) they close or open by as much as this rig wraps them differently
    /// here than there: its own guess of how thick a finger is cancels out, the tube's girth does not.
    /// </summary>
    public static ArmPose Build(ArmRig rig, in ArmFrame frame, GraspTube tube, float share, in GraspTold told) =>
        BuildTube(rig, frame, tube, share, told, null);

    static ArmPose BuildTube(ArmRig rig, in ArmFrame frame, GraspTube tube, float share, in GraspTold told, Grip? previous) {
        var grip = told.Grip;
        var placed = new Placed(told.Turn, told.Hold);
        if (!frame.IsValid || tube.Count < 2 || !Finite(told) ||
            !TubeHand(rig, frame, tube, share, false, told.Setting, placed, out var wrist, out var hand, ref grip, out _, false)) return default;
        if (float.IsFinite(told.Along) && MathF.Abs(told.Along - share) > 1e-4f) {
            Grip here = default, there = default;
            if (TubeHand(rig, frame, tube, told.Along, false, told.Setting, placed, out var thenWrist, out var thenHand, ref there, out _, false)) {
                Wrap(rig, frame, tube, thenWrist, thenHand, ref there);
                // Undo the difference between the two hands before testing the old bends for
                // contact here. Otherwise a changing estimate there keeps a held finger moving.
                var rest = there;
                if (previous is { } last)
                    for (int f = 0; f < ArmRig.Fingers; f++) rest[f] += last[f] - grip[f];
                Wrap(rig, frame, tube, wrist, hand, ref here, tube.Sliding ? rest : null);
                for (int f = 0; f < ArmRig.Fingers; f++) {
                    bool thumb = f == ArmRig.Fingers - 1;
                    if (tube.Sliding && here[f] == rest[f]) {
                        if (previous is { } was) grip[f] = was[f];
                        continue;
                    }
                    var moved = grip[f] + here[f] - there[f];
                    grip[f] = new(Math.Clamp(moved.X, thumb ? -ThumbOpen : -OpenMost, thumb ? ThumbFirst : FirstMost), Math.Clamp(moved.Y, 0, thumb ? ThumbSecond : SecondMost));
                }
            }
        }
        var s = told.Setting;
        return ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward)).With(grip, true);
    }

    /// <summary>
    /// The same a frame on: its fingers bend no faster than those of a held grasp.
    /// </summary>
    /// <param name="before">The pose this made the frame before; default: none, the fingers are at once where they lie.</param>
    public static ArmPose Build(ArmRig rig, in ArmFrame frame, GraspTube tube, float share, in GraspTold told, in ArmPose before, float seconds) =>
        After(before, BuildTube(rig, frame, tube, share, told,
            tube.Sliding && before.Reaches && before.Opposed ? before.Grip : null), seconds, 0);

    /// <summary>
    /// Rebuild the told grasp on this body using the local stroke depth and any curl requested by the opening.
    /// </summary>
    public static ArmPose Build(ArmRig rig, in ArmFrame frame, in GraspOpening opening, float depth, float deepest, in GraspTold told) {
        var grip = told.Grip;
        float way = opening.In.Length();
        if (!frame.IsValid || !Finite(told) || told.Inserted == 0 || !(way > 1e-6f) || !float.IsFinite(depth + deepest + (opening.Curl ?? 0)) ||
            !FingerHand(rig, frame, opening with { In = opening.In / way }, depth, deepest, 0, told.Inserted, told.Setting, new(told.Turn, told.Hold),
                out var wrist, out var hand, ref grip, out _)) return default;
        var s = told.Setting;
        return ArmPose.Build(rig, frame, wrist, hand, new(0, s.Swing, s.Raise, s.Forward)).With(grip);
    }

    /// <summary>The same a frame on: the fingers that are not in bend no faster than those of a held grasp.</summary>
    /// <param name="before">The pose this made the frame before; default: none.</param>
    public static ArmPose Build(ArmRig rig, in ArmFrame frame, in GraspOpening opening, float depth, float deepest, in GraspTold told, in ArmPose before, float seconds) =>
        After(before, Build(rig, frame, opening, depth, deepest, told), seconds, told.Inserted);

    static ArmPose After(in ArmPose before, in ArmPose made, float seconds, int inserted) =>
        !made.Reaches || !before.Reaches || made.Opposed != before.Opposed ? made
            : made.With(Eased(before.Grip, made.Grip, seconds > 0 ? MathF.Min(seconds, Hitch) : 0, inserted), made.Opposed);

    static bool Finite(in GraspTold told) {
        var s = told.Setting;
        float sum = s.Around + s.Knuckle + s.Swing + s.Raise + s.Forward + told.Hold.LengthSquared() + told.Turn.LengthSquared();
        for (int i = 0; i < ArmRig.Fingers; i++) sum += told.Grip[i].LengthSquared();
        return float.IsFinite(sum);
    }
}
