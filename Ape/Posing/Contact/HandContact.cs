using System.Collections.Immutable;
using System.Diagnostics;
using System.Numerics;

namespace Ape.Posing;

/// <summary>How close a settled palm rests on a body.</summary>
public enum ContactFit : byte
{
    Loose,
    Natural,
    Snug,
    Pressed,
}

/// <summary>The fits' names, gaps and press.</summary>
public static class ContactFits
{
    /// <summary>The fits' names, in the enum's order.</summary>
    public static readonly string[] Names = ["Loose", "Natural", "Snug", "Pressed"];

    /// <summary>
    /// The palm centre's gap off the surface, world metres: Loose 2 cm, Natural 1.2 cm, Snug 0.5 cm, Pressed -0.3 cm. The centre lies on the
    /// palm's bones, in the middle of the hand's thickness, so Natural (about half a hand thick) reads as touching.
    /// </summary>
    public static float Gap(ContactFit fit) => fit switch
    {
        ContactFit.Loose => .02f,
        ContactFit.Snug => .005f,
        ContactFit.Pressed => -.003f,
        _ => .012f,
    };

    /// <summary>How far the finger pads press into the surface, world metres: 3 mm when Pressed, else none.</summary>
    public static float Press(ContactFit fit) => fit == ContactFit.Pressed ? .003f : 0;

    /// <summary>
    /// How deep under the surface a finger's bones may lie, world metres: half a finger's thickness (deeper, its back goes under too), and as far
    /// as the palm's own are pressed in.
    /// </summary>
    public static float Sinks(ContactFit fit) => HandContactDrag.FingerRadius + MathF.Max(0, -Gap(fit));

    /// <summary>The fit a name gives (any case), or null.</summary>
    public static ContactFit? Parse(string? name) =>
        Array.FindIndex(Names, known => string.Equals(known, name, StringComparison.OrdinalIgnoreCase)) is var at and >= 0 ? (ContactFit)at : null;
}

/// <summary>
/// A hand's palm as its bones give it (so gloves and hand mods don't matter), in the hand bone's own frame: the centre, a fixed blend of
/// <c>j_te</c> (0.4) and the four finger bases (0.6); the normal out of the palm, the cross of the index-to-little base line with the
/// wrist-to-middle-base line, signed to the side the fingers curl to (<see cref="HandRig"/>); the forward line toward the middle finger, square
/// to the normal; and the points a palm lies on (the heel, then the index, little and middle bases). Also the hand's limb, its wrist helper
/// (-1 without one) and its finger chains. Pure.
/// </summary>
public sealed record PalmRig(MotionSide Side, int Hand, int Forearm, int Upper, int Helper, Vector3 Centre, Vector3 Normal, Vector3 Forward,
    ImmutableArray<Vector3> Samples, HandRig Fingers)
{
    /// <summary>The palm centre's share of the way from the wrist to the finger bases.</summary>
    public const float CentreShare = .6f;

    /// <summary>The heel's share of the way from the wrist to the finger bases.</summary>
    public const float HeelShare = .2f;

    /// <summary>
    /// The palm of <paramref name="hand"/> (<c>j_te_l</c> or <c>j_te_r</c>), or null when the skeleton lacks the limb above it, its index or little
    /// finger, or the bones give no palm. Kept for each skeleton once found.
    /// </summary>
    public static PalmRig? For(PoseRig skeleton, string hand)
    {
        if (hand is not (PinChains.HandL or PinChains.HandR))
            return null;
        return skeleton.Palms.GetOrAdd(hand, static (own, on) => Find(on, own), skeleton);
    }

    private static PalmRig? Find(PoseRig skeleton, string hand)
    {
        var side = hand == PinChains.HandL ? MotionSide.Left : MotionSide.Right;
        var index = MotionMath.Index(skeleton);
        if (!index.TryGetValue(hand, out var end) || HandRig.For(skeleton, side) is not { } fingers)
            return null;
        var (limb, _) = PinSolver.Limb(skeleton, hand);
        if (limb.Shape != PinChainShape.Limb || skeleton.Bones[end].Parent != limb.Mid)
            return null;
        var rest = skeleton.RestModel();
        HandChain? Chain(HandFinger finger) => fingers.Chains.FirstOrDefault(chain => chain.Finger == finger);
        Vector3? Base(HandFinger finger) => Chain(finger) is { } chain ? rest[chain.Bones[0]].Position : null;
        if (Base(HandFinger.Index) is not { } first || Base(HandFinger.Little) is not { } little)
            return null;
        Vector3[] bases = [.. new[] { HandFinger.Index, HandFinger.Middle, HandFinger.Ring, HandFinger.Little }.Select(Base).OfType<Vector3>()];
        var mean = bases.Aggregate(Vector3.Zero, (sum, at) => sum + at) / bases.Length;
        var wrist = rest[end].Position;
        var middle = Base(HandFinger.Middle) ?? mean;
        var normal = Vector3.Cross(little - first, middle - wrist);
        if (!(normal.Length() > 1e-6f))
            return null;
        normal = Vector3.Normalize(normal);
        // Out of the palm: toward where a finger's positive bend (its curl toward the palm) carries it.
        var curled = Chain(HandFinger.Middle) ?? Chain(HandFinger.Index)!;
        var along = rest[curled.Bones[1]].Position - rest[curled.Bones[0]].Position;
        if (Vector3.Dot(normal, Vector3.Cross(Vector3.Transform(curled.BendAxes[0], rest[curled.Bones[0]].Rotation), along)) < 0)
            normal = -normal;
        var forward = middle - wrist - Vector3.Dot(middle - wrist, normal) * normal;
        if (!(forward.Length() > 1e-6f))
            return null;
        var back = Quaternion.Inverse(Quaternion.Normalize(rest[end].Rotation));
        Vector3 Local(Vector3 offset) => Vector3.Transform(offset, back);
        var helper = index.TryGetValue("n_hte" + hand[^2..], out var h) && skeleton.Bones[h].Parent == limb.Mid ? h : -1;
        return new PalmRig(side, end, limb.Mid, limb.Root, helper, Local(CentreShare * (mean - wrist)), Vector3.Normalize(Local(normal)),
            Vector3.Normalize(Local(forward)), [Local(HeelShare * (mean - wrist)), Local(first - wrist), Local(little - wrist), Local(middle - wrist)], fingers);
    }

    /// <summary>The palm centre with the hand bone at <paramref name="hand"/> (model space).</summary>
    public Vector3 CentreOf(MotionTransform hand) => hand.Position + Vector3.Transform(Centre, Quaternion.Normalize(hand.Rotation));

    /// <summary>The palm's normal with the hand bone turned <paramref name="rotation"/> (model space).</summary>
    public Vector3 NormalOf(Quaternion rotation) => Vector3.Transform(Normal, Quaternion.Normalize(rotation));

    /// <summary>
    /// The points a finger touches with, in <paramref name="model"/>: its joints past the base and its fingertip, the last bone carried on past its
    /// joint (the thumb by its last bone's length, a finger with a tip bone by 0.8 of it, one without by 1.2 of the bone before, for the two it lacks).
    /// </summary>
    public static Vector3[] Points(HandChain chain, ReadOnlySpan<MotionTransform> model)
    {
        var points = new Vector3[chain.Bones.Length];
        Points(chain, model, points);
        return points;
    }

    internal static void Points(HandChain chain, ReadOnlySpan<MotionTransform> model, Span<Vector3> points)
    {
        var bones = chain.Bones;
        for (var i = 1; i < bones.Length; i++)
            points[i - 1] = model[bones[i]].Position;
        var (last, before) = (model[bones[^1]].Position, model[bones[^2]].Position);
        var share = chain.Finger == HandFinger.Thumb ? 1 : bones.Length == 3 ? .8f : 1.2f;
        var along = chain.Frames.IsDefaultOrEmpty ? last - before
            : Vector3.Transform(chain.Frames[^1].Along, model[bones[^1]].Rotation) * Vector3.Distance(last, before);
        points[^1] = last + along * share;
    }

    /// <summary>
    /// A whole finger in <paramref name="model"/>: <see cref="Points"/> and five places on the way to each from the joint before. Its base joint is
    /// left out: no turn of the finger moves it, and the thumb's lies so far out of the palm that it is in the skin wherever the palm rests well.
    /// </summary>
    public static Vector3[] Parts(HandChain chain, ReadOnlySpan<MotionTransform> model)
    {
        var points = Points(chain, model);
        var parts = new Vector3[6 * points.Length];
        var from = model[chain.Bones[0]].Position;
        for (var i = 0; i < points.Length; i++)
        {
            for (var k = 1; k <= 6; k++)
                parts[6 * i + k - 1] = Vector3.Lerp(from, points[i], k / 6f);
            from = points[i];
        }
        return parts;
    }
}

/// <summary>
/// What a hand-contact solve did: whether the palm snapped (a body within <see cref="HandContactDrag.SnapRadius"/>, or the palm inside one),
/// the quick or the full solve, whether it was out of reach (the hand then stays as dragged, or is backed out of a body; so is one that settled but had to be backed out by more than
/// <see cref="HandContactDrag.MaxPalmLift"/>), how far the palm centre was from the body before
/// and is after (world metres) against the gap asked for, the chosen turn about the normal and tilt (degrees), how often it slid, the spot's
/// actor and bone, the fingers that touch, how far the wrist is still past its range (degrees), how many palm placements it tried, and its time;
/// where the solve aimed the wrist, or has it on the way there (model space; null for a hand as the plain drag has it), whether the full solve's time budget cut its search short, and
/// out of reach, how far the palm centre of the pose given stops from where it was to rest on the spot (world metres); the finger with a part the full solve couldn't
/// bring out (<see cref="HandContactDrag.TipInside"/>), with how deep that still lies (world metres), null for none; how far the palm was lifted
/// off its gap to bring one out, or the hand moved to back it out of a body (world metres); and how deep the palm centre still lies in one past
/// what the fit has it (world metres; 0 for not); and whether the quick solve has the hand still on its way to where it goes (<see cref="HandContactDrag.LeastWay"/>).
/// </summary>
public sealed record HandContactResult(bool Snapped, bool Full, bool OutOfReach, float? Distance, float? Gap, float TargetGap, float? Turn, float? Tilt,
    int Slides, int Actor, string? Bone, string[] Touching, float WristExcess, int Candidates, double Milliseconds, Vector3? Aim = null, bool CutShort = false,
    float? Miss = null, string? InsideFinger = null, float InsideDepth = 0, float Lifted = 0, float PalmInside = 0, bool Going = false);

/// <summary>
/// How a dragged hand was shown, which the next frame goes on from: the drag's <paramref name="Aim"/>, the pose (kept, not to be written to), the spot on a body the palm goes for, null for none, the
/// hand's turn there, the way its fingers point along the skin before it leans, and how far it is tilted, null for a hand that isn't settling, and whether it was the plain drag's own pose.
/// </summary>
internal sealed record PalmPlace(Vector3 Aim, MotionTransform[] Pose, ContactSpot? On, (Quaternion Rotation, Vector3 Toward, float Tilt)? Turned, bool Plain);

/// <summary>
/// Hand contact for one hand drag: a dragged palm near a body settles on it.
/// <list type="bullet">
/// <item>Snap: the closest outer-layer spot to the palm centre where the plain drag leaves it (<see cref="PalmRig"/>), within
/// <see cref="SnapRadius"/>, or however deep a palm inside a body lies (<see cref="MaxBack"/>), there sliding on from the spot before until another is nearer by more than the
/// way there costs (<see cref="WayShare"/>); the palm is aimed onto it, the Fit's gap off along the patch normal, its normal opposing the surface's.</item>
/// <item>Search: the turn and tilt of the frame before, carried over the skin, the turns 15° (the full solve 30° too) either side of it, 8 palm turns about the normal, the nearest first, and palms
/// tilted 35° and 70° with the fingers lifted (the heel kept at the gap) at the best turn, the full solve's best two while its time budget (<see cref="FullBudget"/>) lasts. What turning away from the
/// kept one costs (<see cref="WayWeight"/>) counts, so what can't win any more isn't tried. The drag's own limb solves each; for a whole arm its limb does from the plain drag's pose, the body
/// left as the drag has it. Only where that doesn't get there, or takes the arm into a body, the whole arm solves the best few until one does, kept from leaning the back (<see cref="IContactArm.ArmCap"/>) for a spot
/// on the actor's own body (<see cref="OwnActor"/>) that would lean with it, as the surface stays as it was built; on the hips and legs it may. Each is scored by how far the wrist goes past its range
/// (<see cref="JointLimits"/>, taking in where the drag began), how high the elbow rises, how deep the arm and the palm sink into the surface
/// (<see cref="ContactSurface"/>), how far the hand misses its place, how near an end of its range the wrist is, how deep straight fingers would dig
/// in, a little by how far it turns from the plain drag's hand and by its tilt, the palm turned only as far as the wrist goes; the best is kept, the
/// wrist then brought into its range.</item>
/// <item>Lean: a flat palm leans off the skin under its middle, up to <see cref="MaxLean"/>°, for what lies under its heel, its knuckles and straight
/// fingers, so that in a fold or before a rise the fingers needn't bend back.</item>
/// <item>Out of reach, the full solve slides the spot along the surface toward the shoulder up to <see cref="MaxSlides"/> times while its budget
/// lasts; failing that the hand is where the plain drag left it, bit for bit, unless a part of it is inside a body.</item>
/// <item>Drawn hand: the surface is the drawn bodies, the solve's pose the bones as built. <see cref="Surface"/> carries a body gaze's turn of
/// the chest (<see cref="Gazed"/>), and <see cref="Draw"/> says where else the hand is drawn (Customize+): how far off its bones follows the pose
/// (<see cref="Shift"/>), and every query of the hand's points adds it. The palm is as large as it is drawn, the fingers as their bones are built.</item>
/// <item>Placed (Place on body): with <see cref="Placed"/> set the spot is that one, wherever the plain drag left the hand, and it never slides.</item>
/// <item>Fingers (full solve): fit each free joint from knuckle to tip, including the thumb. Keep the whole segment clear
/// while curling its pad toward the surface, then check for any part still inside.
/// The finger and thumb ranges hold, and locked bones keep their pose.</item>
/// <item>Lift-out (full solve, every time, the budget spent or not, out of reach too): a finger with any part (<see cref="PalmRig.Parts"/>) deeper
/// under the surface than the Fit allows (<see cref="ContactFits.Sinks"/>; one that touches, or out of reach, than <see cref="TipInside"/>), of any
/// body near, hair aside, as <see cref="HandDepth"/> reads it, is tried bent and lifted across its range in steps, the thumb's root across the palm
/// too, until it is out or lies least deep, and comes back to the surface from there. If a part is still past <see cref="TipInside"/> the palm
/// goes up from its gap by what is missing, at most <see cref="MaxPalmLift"/>, unless a finger then no longer touches. If that doesn't bring it
/// out either, the palm goes to a spot nearby or takes another turn that does, looked for as long as <see cref="OtherBudget"/> lasts.</item>
/// <item>Last resort (full solve): a hand that still has a finger past <see cref="TipInside"/> or its palm's centre in a body, settled or not, is backed
/// out of it to the nearest place found (<see cref="BackOut"/>), though it then may touch nothing. What nothing brings out is named in the result.</item>
/// <item>While dragged the pose shown goes toward the one wanted, on to a body, along it or off it again, and every joint of it by the same share: neither palm nor fingertip nor elbow goes farther
/// than <see cref="Pace"/> times as far as the drag's aim did (<see cref="ReachWay.Keep"/> says which pose was shown). A hand contact has no say in is the plain drag's.</item>
/// <item>The quick solve doesn't settle the fingers, it only lifts those of a settled palm that lie past <see cref="TipInside"/>, by how deep they are (<see cref="Open"/>).</item>
/// </list>
/// Pure.
/// </summary>
public sealed class HandContactDrag
{
    /// <summary>How near a body the palm centre has to come to settle on it, world metres.</summary>
    public const float SnapRadius = .06f;

    /// <summary>How near its place the hand must land to count as reached, world metres.</summary>
    public const float ReachTolerance = .002f;

    /// <summary>How often the full solve slides the spot toward the shoulder when the palm is out of reach.</summary>
    public const int MaxSlides = 4;

    /// <summary>A finger's thickness as a ball's radius, and how near the surface its depth must come to count as touching, world metres.</summary>
    public const float FingerRadius = .008f, FingerTolerance = .002f;
    private const float PadMargin = .0006f;

    /// <summary>How deep under the surface a part of a finger may stay after the full solve before the palm is lifted or backed out for it, world metres.</summary>
    public const float TipInside = .015f;

    /// <summary>
    /// How long the lift-out may take, the palm's lift with it, milliseconds: past it the fingers left are named, not moved.
    /// </summary>
    public double LiftBudget { get; set; } = 3;

    /// <summary>
    /// How much longer than <see cref="FullBudget"/> and <see cref="LiftBudget"/> the full solve may have taken for it to try one more place for a palm
    /// that leaves a finger inside, or for a hand to be backed out, milliseconds; one begun is finished. 0 for no other place.
    /// </summary>
    public double OtherBudget { get; set; } = 4;

    /// <summary>The most a finger spreads away from a neighbour it touches, degrees.</summary>
    public const float MaxSpread = 6;

    /// <summary>The palm turns both solves try about the normal first.</summary>
    public const int CoarseTurns = 8;

    /// <summary>The full solve's finer turns either side of the best coarse one, degrees.</summary>
    public static readonly ImmutableArray<float> FineTurns = [-30, -15, 15, 30];

    /// <summary>The palm tilts the full solve tries past the flat palm, degrees.</summary>
    public static readonly ImmutableArray<float> FullTilts = [35, 70];

    /// <summary>
    /// How long the full solve searches before it stops trying tilts and slides and keeps the best so far, milliseconds. The fingers still
    /// settle after it.
    /// </summary>
    public double FullBudget { get; set; } = 8;

    /// <summary>The most the palm is lifted off its gap to bring a finger out, world metres.</summary>
    public const float MaxPalmLift = .02f;

    /// <summary>How deep a palm in a body may be to go to the nearest skin, and about the farthest a hand is backed straight out of one, world metres.</summary>
    public const float MaxBack = .3f;

    /// <summary>
    /// How far back past straight a finger's base, middle and end joint bend to lie on a body, degrees: what a hand looks right with, less than <see cref="JointLimits"/> has, which lets every pose of the
    /// game be. A joint the drag began further back with stays.
    /// </summary>
    public static readonly ImmutableArray<float> FingerBack = [30, 5, 10];

    /// <summary>How far the palm, a fingertip or the elbow goes at most for each of the mouse's millimetres once contact has a say in where they are.</summary>
    public const float Pace = 8;

    /// <summary>The most a palm leans off the skin under its middle for what lies under the rest of the hand, degrees.</summary>
    public const float MaxLean = 30;

    // A finger lifts as far as FingerBack lets it, a curled one through straight.
    private const float CurlStep = 8, MaxCurl = 100, MaxLift = 100, ThumbSwing = 40, SpreadStep = 1.5f;
    // How many places a hand is backed out to at least, whatever the budgets say: after the first, whose depths help the others, one takes 1 or 2 ms on a heavy body.
    private const int Tries = 5;
    // How far the quick solve lifts a finger for each metre it is too deep, degrees, and how often it looks again.
    private const float OpenTurn = 800;
    private const int OpenRounds = 2;
    private const float ArmRadius = .03f;
    // The score's weights (a degree past the wrist's range costs one): per metre the elbow rises, per metre sunk, a miss (per metre) and its
    // flat cost, per degree turned from the plain drag's hand, and per degree tilted, so a flat palm wins unless the wrist or the arm needs a tilt.
    private const float RiseWeight = 50, SinkWeight = 1000, MissWeight = 2000, Unreached = 100, TurnWeight = .02f, TiltWeight = .2f;
    // And for how the hand looks: a wrist at the end of one of its ranges (WristStrain), and per metre a straight finger would dig in.
    private const float StrainWeight = 8, DigWeight = 300;
    // What it costs a dragged palm to turn away from how it went on last, per degree: another turn has to be better by more than the way there.
    private const float WayWeight = .2f;
    // How much the way from its last spot counts for the place of a palm in a body, against the way from the palm. In the middle of a flat body it goes over to the other side once that is half as far.
    private const float WayShare = .25f;
    private const float Rad = MathF.PI / 180;
    private static readonly float[] CurlShares = [.8f, 1, .7f];

    private readonly PoseRig skeleton;
    private readonly IContactArm drag;
    private readonly IContactArm? limb;
    private readonly Func<int, bool>? locked;
    // The straight fingers and the thumb base (which only the wrist can lift), in the hand bone's frame.
    private readonly Vector3[] straight;
    // The bones the back doesn't take along as it leans, by name: the hips, the legs and what hangs from them.
    private readonly HashSet<string> stays;

    private HandContactDrag(PoseRig skeleton, PalmRig palm, IContactArm drag, IContactArm? limb, Func<int, bool>? locked)
    {
        this.skeleton = skeleton;
        Palm = palm;
        this.drag = drag;
        this.limb = limb;
        this.locked = locked;
        var root = palm.Upper;
        for (var b = root; b >= 0; b = skeleton.Bones[b].Parent)
            if (skeleton.Bones[b].Name.StartsWith("j_sebo_"))
                root = b;
        stays = [.. skeleton.Bones.Where((_, b) => !Under(b, root)).Select(bone => bone.Name)];
        var rest = skeleton.RestModel();
        var (wrist, back) = (rest[palm.Hand].Position, Quaternion.Inverse(Quaternion.Normalize(rest[palm.Hand].Rotation)));
        straight = [.. palm.Fingers.Chains.SelectMany(chain => chain.Finger == HandFinger.Thumb
            ? new[] { rest[chain.Bones[0]].Position } : PalmRig.Points(chain, rest)).Select(point => Vector3.Transform(point - wrist, back))];
    }

    /// <summary>
    /// Contact for a drag of <paramref name="hand"/> (<c>j_te_l</c> or <c>j_te_r</c>) that <paramref name="drag"/> solves: null when the bones give no
    /// palm. For a whole arm, <paramref name="limb"/> solves the same hand by its limb alone: the placements are ranked by it, which costs a fraction
    /// of a whole-arm solve. <paramref name="locked"/> says which bones (by index) must keep their pose; null for none.
    /// </summary>
    public static HandContactDrag? For(PoseRig skeleton, string hand, IContactArm drag, IContactArm? limb = null, Func<int, bool>? locked = null) =>
        PalmRig.For(skeleton, hand) is { } palm ? new HandContactDrag(skeleton, palm, drag, limb, locked) : null;

    private bool Under(int bone, int root)
    {
        while (bone >= 0 && bone != root)
            bone = skeleton.Bones[bone].Parent;
        return bone >= 0;
    }

    public PalmRig Palm { get; private set; }

    /// <summary>The bodies near the hand, once their build is ready; nothing settles before.</summary>
    public ContactSurface? Surface { get; set; }

    public ContactFit Fit { get; set; } = ContactFit.Natural;

    /// <summary>The posed actor's object index: a spot on its own body, but for the hips and legs, keeps a whole arm from leaning the back. -1 for none.</summary>
    public int OwnActor { get; set; } = -1;

    // Where the bones are drawn, null when that is where they are built, and the way back out of a gaze's turn of the chest.
    private DrawnPose? drawn;
    private Matrix4x4 ungazed = Matrix4x4.Identity;

    /// <summary>
    /// Says where the bones are drawn (<paramref name="where"/>), once, before the first solve. <paramref name="gaze"/> is the gaze's turn of the chest in
    /// it (<see cref="Gazed"/>), which <see cref="Surface"/> already carries; null without one.
    /// </summary>
    public void Draw(DrawnPose where, Matrix4x4? gaze = null)
    {
        (drawn, ungazed) = (where, gaze is { } turn && Matrix4x4.Invert(turn, out var back) ? back : Matrix4x4.Identity);
        var size = where.Size(Palm.Hand);
        Palm = Palm with { Centre = size * Palm.Centre, Samples = [.. Palm.Samples.Select(sample => size * sample)] };
    }

    /// <summary>
    /// A spot picked on a body (Place on body), in the world as the surface has it: the palm settles there whatever lies near the plain drag's
    /// hand, and out of reach it doesn't slide. Null for a drag, which settles on the spot nearest its palm.
    /// </summary>
    public Vector3? Placed { get; set; }

    /// <summary>
    /// How far the mouse counts as having gone since the frame before at least, world metres: 0, as it begins, for its own way alone. With some for each frame a hand that is still on its way
    /// (<see cref="HandContactResult.Going"/>) gets there with the mouse at rest too, as long as the quick solve is asked.
    /// </summary>
    public float LeastWay { get; set; }

    /// <summary>The last solve's result; null before the first, and when there was no surface.</summary>
    public HandContactResult? Last { get; private set; }

    /// <summary>
    /// How far the palm of <paramref name="pose"/> is drawn from where its bones have it (model space, a gaze's turn aside); <paramref name="turned"/> is
    /// the hand's turn when the pose hasn't got it yet.
    /// </summary>
    public Vector3 Shift(ReadOnlySpan<MotionTransform> pose, Quaternion? turned = null)
    {
        if (drawn == null)
            return Vector3.Zero;
        var model = pose.ToArray();
        model[Palm.Hand] = model[Palm.Hand] with { Rotation = turned ?? model[Palm.Hand].Rotation };
        return Vector3.Transform(Palm.CentreOf(drawn.At(model, Palm.Hand)), ungazed) - Palm.CentreOf(model[Palm.Hand]);
    }

    /// <summary>
    /// A body gaze's turn of the chest as a matrix (row vectors, model space): from the chest as built (<paramref name="built"/>) to as shown
    /// (<paramref name="shown"/>). Put before the actor's world matrix, it shows the built arm, which hangs from the chest, where it is drawn.
    /// </summary>
    public static Matrix4x4 Gazed(MotionTransform built, MotionTransform shown) =>
        Matrix4x4.Invert(SkinMath.Matrix(built), out var back) ? back * SkinMath.Matrix(shown) : Matrix4x4.Identity;

    /// <summary>
    /// <paramref name="plain"/>, the drag's own solve of <paramref name="aim"/> on <paramref name="pose"/> (model space, the gesture's start) with
    /// <paramref name="bend"/>, with the palm settled on the surface: the quick solve per drag frame, the <paramref name="full"/> one on release.
    /// <paramref name="plain"/> itself without a surface, and when nothing is near or in reach, unless the full solve has a hand to bring out of a body or the quick one shows it on its way back from one;
    /// otherwise a new pose in which the arm, the hand, its wrist helper and the fingers changed. Neither is to be written to: the next frame goes on from it. After the full solve the drag's last solve is
    /// the one the pose comes from: a limb's ends in it, a whole arm's is often the plain one, whose limb then went on alone.
    /// </summary>
    public MotionTransform[] Apply(MotionTransform[] pose, MotionTransform[] plain, Vector3 aim, float bend, bool full)
    {
        var watch = Stopwatch.StartNew();
        Last = null;
        drag.Way.Settle();
        try
        {
            if (Surface is not { } surface || pose.Length != skeleton.Bones.Length || plain.Length != pose.Length)
                return plain;
            var given = Settle(surface, pose, plain, aim, bend, full, watch);
            // A drag never scales: the bones below one scaled to 0 would take its scale over with every turn written.
            for (var b = 0; b < given.Length; b++)
                given[b] = given[b] with { Scale = plain[b].Scale };
            return given;
        }
        finally
        {
            (drag.ArmCap, drag.Way.Settling) = (ArmStage.Back, false);
        }
    }

    private MotionTransform[] Settle(ContactSurface surface, MotionTransform[] pose, MotionTransform[] plain, Vector3 aim, float bend, bool full, Stopwatch watch)
    {
        var hand = Palm.Hand;
        var snap = surface.Model(SnapRadius);
        var gap = surface.Model(ContactFits.Gap(Fit));
        var palm = Palm.CentreOf(plain[hand]) + Shift(plain);
        // A drag's first frame comes from its start. Where contact had no say in the frame before that showed the plain drag's pose, and the hand goes on from there.
        var was = drag.Way.Palm ?? (drag.Way.Begun ? new PalmPlace(aim, plain, null, null, true) : new PalmPlace(pose[hand].Position, pose, null, null, true));
        var pace = Pace * MathF.Max(Vector3.Distance(aim, was.Aim), surface.Model(LeastWay));
        PalmPlace Shown(MotionTransform[] target, ContactSpot? on, (Quaternion, Vector3, float)? turned) => new(aim, target, on, turned, ReferenceEquals(target, plain));
        // Where the wrist of a hand that isn't settling is, when that isn't where the plain drag has it.
        Vector3? Wrist(MotionTransform[] target, Rested? left) => left?.Lift > 0 ? left.Aim : full || ReferenceEquals(target, plain) ? null : target[hand].Position;
        Search New() => new(this, surface, pose, plain, aim, bend, full, gap, watch, was, pace);
        if ((Placed is { } placed ? surface.At(placed) : On(surface, palm, was.On)) is not { } spot)
        {
            var search0 = New();
            var left = full ? Left(surface, search0, aim, null) : null;
            var given = left?.Target ?? search0.Leaving();
            drag.Way.PalmTried = Shown(given, null, null);
            Last = new HandContactResult(false, full, false, null, null, ContactFits.Gap(Fit), null, null, 0, -1, null, [], 0, 0, watch.Elapsed.TotalMilliseconds,
                Aim: Wrist(given, left), InsideFinger: left?.Inside?.Finger, InsideDepth: left?.Inside?.Depth ?? 0, Lifted: left?.Lift ?? 0, PalmInside: left?.Palm ?? 0,
                Going: left == null && !ReferenceEquals(given, plain));
            return given;
        }
        var search = New();
        var best = search.Best(spot);
        // A place slid to that the arm doesn't reach isn't kept: the nearest skin counts, as for a hand that comes new.
        if (!best.Reached && Placed == null && was.On != null && On(surface, palm, null) is { } nearest && nearest.Point != spot.Point)
            (spot, best) = (nearest, search.Best(nearest));
        // A picked spot may lie anywhere; the drag's own lies within the snap radius, or as far as the palm is deep.
        var distance = Placed != null ? Vector3.Distance(palm, spot.Point) : spot.Distance;
        float Missed(MotionTransform[] target) => Vector3.Distance(Palm.CentreOf(target[hand]) + Shift(target), spot.Point + spot.Normal * gap) * surface.Scale;
        var (contact, slides) = (spot, 0);
        while (full && Placed == null && !best.Reached && slides < MaxSlides && !search.Spent())
        {
            var toShoulder = pose[Palm.Upper].Position - contact.Point;
            var along = toShoulder - Vector3.Dot(toShoulder, contact.Normal) * contact.Normal;
            if (along.Length() < surface.Model(1e-3f) || surface.ClosestForDrag(contact.Point + Vector3.Normalize(along) * (best.Miss + surface.Model(.01f)), snap) is not { } next)
                break;
            (contact, slides) = (next, slides + 1);
            best = search.Best(contact);
        }
        if (!best.Reached)
        {
            // The hand stays as the plain drag left it, but for what of it the full solve brings out of the body.
            var left = full ? Left(surface, search, aim, best) : null;
            if (left == null)
                search.Solve(search.Dragged());
            var given = left?.Target ?? search.Leaving();
            drag.Way.PalmTried = Shown(given, null, null);
            Last = new HandContactResult(true, full, true, distance * surface.Scale, null, ContactFits.Gap(Fit), best.Turn, best.Tilt, slides, contact.Actor,
                contact.Bone, [], 0, search.Tried, watch.Elapsed.TotalMilliseconds, Aim: Wrist(given, left), CutShort: search.CutShort,
                Miss: Missed(given), InsideFinger: left?.Inside?.Finger, InsideDepth: left?.Inside?.Depth ?? 0,
                Lifted: left?.Lift ?? 0, PalmInside: left?.Palm ?? 0, Going: left == null && !ReferenceEquals(given, plain));
            return given;
        }
        var rested = Rest(surface, search, best, contact, full);
        if (rested.Deep > 0 && OtherBudget > 0)
            foreach (var other in search.Others(best, contact, palm))
            {
                if (Rest(surface, search, other.By, other.On, full) is { Reached: true } next && next.Deep < rested.Deep)
                    (rested, contact) = (next, other.On);
                if (rested.Deep <= 0)
                    break;
            }
        if (rested.Deep > 0)
            rested = BackOut(surface, search, [rested], contact.Hair);
        // Backed out by more than a palm is lifted, it rests on the spot no more.
        var (off, going) = (rested.Lift > MaxPalmLift, false);
        if (full)
        {
            // The drag's last solve is the pose kept, or the one its limb went on from, not one tried in vain.
            search.Solve(rested.By);
        }
        else if (search.Paced(rested.Target) is var way && !ReferenceEquals(way, rested.Target))
            (rested, going) = (rested with { Target = way, Aim = way[hand].Position }, true);
        best = rested.By;
        var (target, inside) = (rested.Target, rested.Inside);
        var settled = surface.Signed(Palm.CentreOf(target[hand]) + Shift(target), snap, out _, noHair: !contact.Hair) * surface.Scale;
        drag.Way.PalmTried = Shown(target, contact, off ? null : (best.Rotation, search.Toward(contact.Normal, best.Turn), best.Tilt));
        Last = new HandContactResult(true, full, off, distance * surface.Scale, settled, ContactFits.Gap(Fit), best.Turn, best.Tilt, slides,
            contact.Actor, contact.Bone, rested.Touching, rested.Excess, search.Tried, watch.Elapsed.TotalMilliseconds, rested.Aim, search.CutShort,
            Miss: off ? Missed(target) : null, InsideFinger: inside?.Finger, InsideDepth: inside?.Depth ?? 0, Lifted: rested.Lift, PalmInside: rested.Palm, Going: going);
        return target;
    }

    /// <summary>
    /// The spot the dragged <paramref name="palm"/> settles on, null for none: outside a body the nearest within <see cref="SnapRadius"/>. In one the way there from <paramref name="last"/>, the spot of the frame
    /// before, counts too: it is where the square of the way from the palm and that of the way from the last spot, by their shares (<see cref="WayShare"/>), add up to the least, which is the skin nearest to a
    /// place between the two. So it slides along the skin with the palm, never past where it is nearest nor to and fro, and goes over to another side of the body once that is nearer by more than the way there
    /// costs. The nearest skin of each frame alone changes sides from one to the next deep in a body.
    /// </summary>
    private static ContactSpot? On(ContactSurface surface, Vector3 palm, ContactSpot? last)
    {
        var snap = surface.Model(SnapRadius);
        if (surface.Signed(palm, surface.Model(1e-3f), out _, noHair: true) >= 0)
            return surface.ClosestForDrag(palm, snap);
        if (last is { } on && Vector3.Lerp(palm, on.Point, WayShare) is var between && surface.ClosestForDrag(between, Vector3.Distance(between, on.Point) + surface.Model(1e-3f)) is { } next)
            return next with { Distance = Vector3.Distance(palm, next.Point) };
        return surface.ClosestForDrag(palm, surface.Model(MaxBack));
    }

    /// <summary>
    /// A placement written out, with its fingers settled: the pose, what of it <see cref="Search.Write"/> tells, the fingers that touch, the one still inside, how
    /// deep the palm centre is left past what the fit allows (0 for not) and how far the palm was lifted or backed out (world metres).
    /// </summary>
    private sealed record Rested(Candidate By, MotionTransform[] Target, float Excess, Vector3 Aim, bool Reached, string[] Touching, (string Finger, float Depth)? Inside, float Palm, float Lift)
    {
        /// <summary>By how much the hand is too deep in a body, world metres; 0 for not.</summary>
        public float Deep => MathF.Max(Palm, (Inside?.Depth ?? TipInside) - TipInside);
    }

    /// <summary>
    /// A way out of a body for the hand of <paramref name="from"/>: where all that counts of it lies so far along (<paramref name="at"/>, model units; nothing of it moves farther than that),
    /// straight <paramref name="along"/>, or null for the way back to the drag's start. <paramref name="depths"/> is how much too deep each part lies to begin with, 0 or less for not. A class, as lists
    /// and sorts of structs are compiled when first used, which shows in the first release that needs them.
    /// </summary>
    private sealed class Way(Rested from, Vector3? along, Func<float, Vector3[]> at, float[] depths)
    {
        // How far along each part needn't be asked about again: as far as it was out of the body where it was asked.
        private readonly float[] free = Array.ConvertAll(depths, deep => MathF.Max(0, -deep));
        private int next, passed;

        public Rested From => from;
        public Vector3? Along => along;
        public float Far { get; private set; }
        public Vector3[] Points { get; private set; } = at(0);

        /// <summary>Whether all of it is out here.</summary>
        public bool Clear => passed >= free.Length;

        /// <summary>How deep the hand was when it was last brought here, and how far the way went on for it.</summary>
        public float Left { get; private set; } = float.MaxValue;
        private float step;

        /// <summary>On to where each part may be out: the deepest has to come that far at least.</summary>
        public Way Begin()
        {
            for (var i = 0; i < depths.Length; i++)
                if (depths[i] > depths[next])
                    next = i;
            Go(MathF.Max(0, depths[next]));
            return this;
        }

        private void Go(float more) => (Far, Points, passed) = (Far + more, at(Far + more), 0);

        /// <summary>On from a place where the hand was still <paramref name="deep"/> too deep, at least by <paramref name="more"/>; for an arm that follows less than it is asked to by twice as much each time.</summary>
        public void On(float deep, float more)
        {
            step = MathF.Max(more, along == null ? 0 : 2 * step);
            Left = deep;
            Go(step);
        }

        /// <summary>One part looked at: on by as much as <paramref name="deep"/> has it too deep, at least <paramref name="least"/>, or on to the next part.</summary>
        public void Look(Func<Vector3, bool, float> deep, float least)
        {
            if (free[next] <= Far)
            {
                var still = deep(Points[next], next == 0);
                if (still > 0)
                {
                    Go(MathF.Max(still, least));
                    return;
                }
                free[next] = Far - still + 1e-6f;
            }
            (next, passed) = ((next + 1) % free.Length, passed + 1);
        }
    }

    /// <summary>The placement <paramref name="by"/> written out and its fingers settled.</summary>
    private Rested Written(ContactSurface surface, Search search, Candidate by, Stopwatch clock, bool hair)
    {
        var (target, locals, excess, wrist, reached, from) = search.Write(by);
        var touching = Fingers(surface, search, target, locals, clock, hair, out var inside);
        return new Rested(by with { From = from }, target, excess, wrist, reached, touching, inside, PalmIn(surface, search, target), 0);
    }

    /// <summary>The placement <paramref name="best"/> on <paramref name="contact"/> written out, with the <paramref name="full"/> solve its fingers settled and the palm lifted for what is inside.</summary>
    private Rested Rest(ContactSurface surface, Search search, Candidate best, ContactSpot contact, bool full)
    {
        if (!full)
        {
            var (target, locals, excess, wrist, reached, _) = search.Write(best, true);
            Open(surface, target, locals, search.Start);
            return new Rested(best, target, excess, wrist, reached, [], null, 0, 0);
        }
        // Runs from the first lift-out on.
        var clock = new Stopwatch();
        var rested = Written(surface, search, best, clock, contact.Hair);
        // A ridge under a knuckle can cut through a pad well before the bone is deep
        // enough for emergency lift-out. Try one small normal offset and refit the fingers.
        // Snug and Pressed put the palm itself closer than a finger radius. Preserve
        // their intended compression at the roots and leave locked fingers to lift-out.
        if (rested.Deep <= 0 && !contact.Hair && ContactFits.Gap(Fit) >= FingerRadius && clock.Elapsed.TotalMilliseconds < LiftBudget)
        {
            float Overlap(MotionTransform[] pose)
            {
                var deepest = 0f;
                foreach (var chain in Palm.Fingers.Chains)
                    if (locked == null || !chain.Bones.Any(b => locked(b)))
                        deepest = MathF.Max(deepest, Pressed(surface, pose, PalmRig.Parts(chain, pose), false));
                return deepest * surface.Scale;
            }
            var overlap = Overlap(rested.Target);
            if (overlap > 0 && overlap + PadMargin <= MaxPalmLift)
            {
                var offset = overlap + PadMargin;
                var raised = Written(surface, search, best with { Centre = best.Centre + contact.Normal * surface.Model(offset) }, clock, false);
                if (raised.Reached && raised.Deep <= 0 && rested.Touching.All(raised.Touching.Contains) && Overlap(raised.Target) <= overlap * .5f)
                    return raised with { By = best with { From = raised.By.From }, Lift = offset };
            }
        }
        // What no finger's own turn brings out the palm does, lifted by what is missing. A lift that doesn't, or takes a finger off the body, isn't taken.
        var (lift, touching) = (0f, rested.Touching.Length);
        for (var more = rested.Deep; more > 0 && clock.Elapsed.TotalMilliseconds < LiftBudget;)
        {
            lift += more + .0005f;
            if (lift > MaxPalmLift)
                break;
            var raised = Written(surface, search, best with { Centre = best.Centre + contact.Normal * surface.Model(lift) }, clock, contact.Hair);
            if (!raised.Reached)
                break;
            more = raised.Deep;
            if (more <= 0 && raised.Touching.Length >= touching)
                rested = raised with { By = best with { From = raised.By.From }, Lift = lift };
        }
        return rested;
    }

    /// <summary>The hand as the plain drag left it, its fingers lifted out of a body the palm isn't in; the very pose when none is in one.</summary>
    private Rested Dragged(ContactSurface surface, Search search)
    {
        var by = search.Dragged();
        if (PalmIn(surface, search, by.Target) > 0)
            return Lying(surface, search, by, by.Target);
        var target = (MotionTransform[])by.Target.Clone();
        return LiftOut(surface, search, target, MotionMath.LocalSpace(skeleton, target), _ => TipInside, new Stopwatch(), out _).Count > 0 ? Lying(surface, search, by, target) : Lying(surface, search, by, by.Target);
    }

    /// <summary>The hand of <paramref name="by"/> as it lies in <paramref name="target"/>, touching nothing it says so of.</summary>
    private Rested Lying(ContactSurface surface, Search search, Candidate by, MotionTransform[] target) => new(by, target, 0, by.Aim, false, [], Stuck(surface, search, target), PalmIn(surface, search, target), 0);

    /// <summary>
    /// A hand that settles nowhere, as the plain drag left it, brought out of a body with the full solve: from there or from <paramref name="best"/>, the
    /// placement the arm came nearest to. The drag's last solve is the pose given.
    /// </summary>
    private Rested Left(ContactSurface surface, Search search, Vector3 aim, Candidate? best)
    {
        var left = Dragged(surface, search);
        if (left.Deep > 0)
            left = BackOut(surface, search, best == null ? [left] : [left, Lying(surface, search, best, search.Turned(best.Target, best.Turned))]);
        search.Solve(left.By);
        return left;
    }

    /// <summary>How deep the palm centre lies in a body past what the fit allows it, world metres; 0 for not.</summary>
    private float PalmIn(ContactSurface surface, Search search, MotionTransform[] target) =>
        MathF.Max(0, search.Depths.Ask(Palm.CentreOf(target[Palm.Hand]) + Shift(target)) * surface.Scale - PalmMay);

    // How deep the palm centre may lie, world metres: not at all, but where the fit presses it in, and then as exactly as a hand reaches its place.
    private float PalmMay => MathF.Max(0, ReachTolerance - ContactFits.Gap(Fit));

    /// <summary>
    /// The last resort for a hand that is still too deep in a body, at the price of not touching: the nearest place the arm holds it at with all that counts out, its turn and its fingers kept.
    /// Straight ways all round (<see cref="Fan"/>) and the one it came (<see cref="Back"/>) are followed together, always the one on which the hand is nearest to where it should stay, and the
    /// first that leads out is taken. <paramref name="from"/> are the hands to begin with, the one it should stay near first; one that is clear is taken as it is when no way out ends nearer.
    /// <see cref="Tries"/> places are tried with the limb alone if need be, more only until <see cref="Search.Late"/>; then it goes back the way it came, which takes no solve. A place that takes the arm
    /// deeper into a body doesn't count as out. The least deep when nothing leads out.
    /// </summary>
    private Rested BackOut(ContactSurface surface, Search search, Rested[] from, bool hair = false)
    {
        Vector3 Centre(Rested hand) => Palm.CentreOf(hand.Target[Palm.Hand]) + Shift(hand.Target);
        var near = Centre(from[0]);
        Rested Moved(Rested hand) => hand with { Lift = Vector3.Distance(Centre(hand), near) * surface.Scale, Touching = Touching(surface, hand.Target, hair) };
        var clear = Array.Find(from, hand => hand.Deep <= 0);
        var (most, least) = (surface.Model(MaxBack), surface.Model(.001f));
        var ways = new List<Way>();
        Way? back = null;
        foreach (var raw in from)
        {
            if (ReferenceEquals(raw, clear))
                continue;
            var hand = raw with { Target = search.Held(raw.Target) };
            var points = Counted(hand.Target);
            var depths = new float[points.Length];
            for (var i = 0; i < points.Length; i++)
                depths[i] = search.Depths.Past(points[i], i == 0);
            foreach (var along in Fan)
                ways.Add(new Way(hand, along, far => search.Within(hand.Target, along * far) is var by ? Array.ConvertAll(points, point => point + by) : points, depths).Begin());
            if (back == null)
                ways.Add(back = new Way(hand, null, far => Counted(Back(surface, search, hand.Target, far)), depths).Begin());
        }
        var (best, leastDeep, tried, length) = (from[0], from[0].Deep, 0, BackLength(surface, search, back!.From.Target));
        Rested Returned()
        {
            var target = Back(surface, search, back.From.Target, back.Far);
            return Lying(surface, search, back.From.By with { Aim = target[Palm.Hand].Position, From = limb == null ? target[Palm.Hand].Position : back.From.By.From }, target);
        }
        while (true)
        {
            var late = tried >= Tries && search.Late();
            // Back at the start and still in: the straight ways are left, those not yet too long.
            if (back.Far >= length)
            {
                ways.Remove(back);
                if (late || ways.Count == 0)
                    break;
            }
            var way = late ? back : ways.MinBy(way => Vector3.Distance(way.Points[0], near))!;
            if (clear != null && (late || Vector3.Distance(way.Points[0], near) >= Vector3.Distance(Centre(clear), near)))
                return Moved(clear);
            if (!way.Clear)
            {
                way.Look(search.Depths.Past, 5 * least);
                if (way != back && way.Far > most)
                    ways.Remove(way);
                continue;
            }
            Rested next;
            if (way.Along is { } along)
            {
                var hand = way.From;
                var by = search.Within(hand.Target, along * (way.Far + .2f * least));
                var (target, locals, excess, wrist, reached, on) = search.Write(hand.By with { Centre = Centre(hand) + by, Aim = hand.Target[Palm.Hand].Position, Target = hand.Target }, true);
                Hold(hand.Target, target, locals);
                next = new Rested(hand.By with { From = on }, target, excess, wrist, reached, [], null, limb == null ? 0 : MathF.Max(0, search.Deeper(target, hand.By)), 0);
                tried++;
            }
            else
                next = Returned();
            // The arm counts too: a whole one's limb mustn't take it deeper in.
            var deep = MathF.Max(next.Palm, search.Past(Counted(next.Target)));
            // The least deep so far, or out, is looked at once more, exactly.
            if (deep < leastDeep)
            {
                var lies = Lying(surface, search, next.By, next.Target) with { Excess = next.Excess, Aim = next.Aim, Reached = next.Reached };
                deep = MathF.Max(deep, lies.Deep);
                if (deep <= 0)
                    return Moved(lies);
                if (deep < leastDeep)
                    (best, leastDeep) = (lies, deep);
            }
            // Again a little farther where the arm brings the hand not quite there, as long as that helps.
            if (way != back && deep > .9f * way.Left)
                ways.Remove(way);
            else
                way.On(deep, surface.Model(deep) + least);
        }
        if (clear != null)
            return Moved(clear);
        // Not even where the drag began.
        if (Returned() is var began && began.Deep < best.Deep)
            best = began;
        return ReferenceEquals(best, from[0]) ? best : Moved(best);
    }

    // The straight ways a hand is backed out along: to the sides and the corners of a cube.
    private static readonly Vector3[] Fan =
    [
        Vector3.UnitX, -Vector3.UnitX, Vector3.UnitY, -Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ,
        .. Enumerable.Range(0, 8).Select(k => Vector3.Normalize(new Vector3((k & 1) * 2 - 1, (k & 2) - 1, (k & 4) / 2 - 1))),
    ];

    /// <summary>About as far as any part of the hand goes on the whole way back to where the drag began, round its bends (model units).</summary>
    private float BackLength(ContactSurface surface, Search search, MotionTransform[] target) =>
        1.5f * (Vector3.Distance(target[Palm.Hand].Position, search.Began.Position) + surface.Model(HandDepth.Reach));

    /// <summary>
    /// <paramref name="target"/> taken back toward where the drag began by <paramref name="far"/> of <see cref="BackLength"/>, every joint by the same share of its way. The arm came from there,
    /// so nothing has to be reached; the end is only as clear as the drag's start was.
    /// </summary>
    private MotionTransform[] Back(ContactSurface surface, Search search, MotionTransform[] target, float far) =>
        Between(target, search.Start, MathF.Min(1, far / BackLength(surface, search, target)));

    /// <summary>The pose <paramref name="from"/> with every joint taken by <paramref name="share"/> of its way to <paramref name="to"/> (locals); a bone that is the same in both keeps its own value.</summary>
    private MotionTransform[] Between(MotionTransform[] from, MotionTransform[] to, float share)
    {
        var (now, between, moved) = (MotionMath.LocalSpace(skeleton, from), (MotionTransform[])from.Clone(), new bool[from.Length]);
        for (var b = 0; b < between.Length; b++)
        {
            var parent = skeleton.Bones[b].Parent;
            if (!(moved[b] = now[b] != to[b] || parent >= 0 && moved[parent]))
                continue;
            var local = MotionMath.Lerp(now[b], to[b], share);
            between[b] = (parent < 0 ? local : MotionMath.Compose(between[parent], local)) with { Scale = from[b].Scale };
        }
        return between;
    }

    /// <summary>
    /// What counts of the hand in <paramref name="target"/>, where it is drawn: the palm's middle, then the fingers' parts (<see cref="PalmRig.Parts"/>).
    /// </summary>
    private Vector3[] Counted(MotionTransform[] target)
    {
        var by = Shift(target);
        var points = new List<Vector3> { Palm.CentreOf(target[Palm.Hand]) + by };
        foreach (var chain in Palm.Fingers.Chains)
            foreach (var part in PalmRig.Parts(chain, target))
                points.Add(part + by);
        return [.. points];
    }

    /// <summary>
    /// How deep the many places a hand is tried in lie in a body, hair aside. The depth changes by no more than the way from one place to another, so those asked about before tell the most and the
    /// least it can be nearby; the surface, which costs far more, is only asked where that doesn't settle it.
    /// </summary>
    private sealed class Depths(ContactSurface surface, float palmMay)
    {
        // The places asked about and their depths.
        private Vector4[] asked = new Vector4[256];
        private int count;
        private readonly float reach = surface.Model(HandDepth.Reach), step = surface.Model(.003f);

        /// <summary>
        /// How deep <paramref name="point"/> lies, model units, negative outside; when it is no deeper than <paramref name="above"/> or at least <paramref name="until"/> deep, only a depth that says so.
        /// </summary>
        public float At(Vector3 point, float above, float until)
        {
            for (var i = count - 1; i >= 0; i--)
            {
                var known = asked[i];
                var apart = Vector3.Distance(point, new(known.X, known.Y, known.Z));
                if (known.W + apart <= above)
                    return known.W + apart;
                if (known.W - apart >= until)
                    return known.W - apart;
            }
            return Ask(point);
        }

        /// <summary>
        /// How deep <paramref name="point"/> lies, model units, negative outside, by the surface itself: for the pose given in the end, as here and there, at folds, the depth changes by a few
        /// millimetres more than the way does.
        /// </summary>
        public float Ask(Vector3 point)
        {
            var deep = -surface.Signed(point, reach, out _, noHair: true);
            if (count == asked.Length)
                Array.Resize(ref asked, 2 * count);
            asked[count++] = new(point, deep);
            return deep;
        }

        /// <summary>
        /// How much deeper than it may be a finger's part at <paramref name="point"/>, or with <paramref name="palm"/> the palm's middle, lies in a body, model units; 0 or less for not. Not exact, but
        /// never too much where it is too deep and never too little where it isn't.
        /// </summary>
        public float Past(Vector3 point, bool palm)
        {
            var may = surface.Model(palm ? palmMay : TipInside);
            return At(point, may, may + step) - may;
        }
    }

    /// <summary>The fingers of <paramref name="from"/> put on the hand in <paramref name="target"/> and <paramref name="locals"/> as they are.</summary>
    private void Hold(MotionTransform[] from, MotionTransform[] target, MotionTransform[] locals)
    {
        var turns = MotionMath.LocalSpace(skeleton, from);
        foreach (var chain in Palm.Fingers.Chains)
        {
            foreach (var bone in chain.Bones)
                locals[bone] = turns[bone];
            PinSolver.Refresh(skeleton, locals, target, chain.Bones[0]);
        }
    }

    /// <summary>The finger with a part deepest past <see cref="TipInside"/> in a body, and that depth (world metres); null for none.</summary>
    private (string Finger, float Depth)? Stuck(ContactSurface surface, Search search, MotionTransform[] target)
    {
        (string Finger, float Depth)? still = null;
        var shift = Shift(target);
        foreach (var chain in Palm.Fingers.Chains)
        {
            float Deep(Vector3 part)
            {
                var deep = search.Depths.Ask(part) * surface.Scale;
                if (deep > (still?.Depth ?? TipInside))
                    still = (chain.Finger.ToString().ToLowerInvariant(), deep);
                return deep;
            }
            (Vector3 At, float Deep)? before = null;
            foreach (var part in PalmRig.Parts(chain, target))
            {
                var (at, deep) = (part + shift, Deep(part + shift));
                // Between two parts it lies no deeper than half of what the two and the way between them add up to.
                if (before is { } last && (last.Deep + deep + Vector3.Distance(last.At, at) * surface.Scale) / 2 > TipInside)
                    Deep((last.At + at) / 2);
                before = (at, deep);
            }
        }
        return still;
    }

    /// <summary>The local turn <paramref name="local"/> of <paramref name="bone"/> brought inside its range, taking in where the drag began (<paramref name="start"/>).</summary>
    private Quaternion Kept(int bone, Quaternion local, MotionTransform[] start)
    {
        if (JointLimits.For(skeleton, bone) is not { } limit)
            return local;
        foreach (var chain in Palm.Fingers.Chains)
            if (chain.Finger != HandFinger.Thumb && chain.Bones.IndexOf(bone) is var joint and >= 0)
                limit = limit with { SwingZ = limit.SwingZ with { Hi = FingerBack[joint] } };
        var rest = skeleton.Bones[bone].Reference.Rotation;
        var (angles, from) = (JointLimits.Angles(rest, local), JointLimits.Angles(rest, start[bone].Rotation));
        return JointLimits.Excess(limit, angles, from) <= .01f ? local : JointLimits.FromAngles(rest, JointLimits.Clamp(limit, angles, from));
    }

    /// <summary>How many degrees the hand's local turn <paramref name="local"/> lies past the wrist's range, taking in where the drag began.</summary>
    private float WristPast(Quaternion local, MotionTransform[] start)
    {
        if (JointLimits.For(skeleton, Palm.Hand) is not { } limit)
            return 0;
        var rest = skeleton.Bones[Palm.Hand].Reference.Rotation;
        return JointLimits.Excess(limit, JointLimits.Angles(rest, local), JointLimits.Angles(rest, start[Palm.Hand].Rotation));
    }

    /// <summary>How strained the wrist is with the hand's local turn <paramref name="local"/>: nothing within the half of each of its ranges nearest rest, from there on the squares of the shares of the other half, summed; 1 at the end of one.</summary>
    private float WristStrain(Quaternion local)
    {
        if (JointLimits.For(skeleton, Palm.Hand) is not { } limit)
            return 0;
        static float Share(JointRange range, float angle) => MathF.Max(0, 2 * angle / (angle < 0 ? range.Lo : range.Hi) - 1);
        var angles = JointLimits.Angles(skeleton.Bones[Palm.Hand].Reference.Rotation, local);
        return new Vector3(Share(limit.Twist, angles.X), Share(limit.SwingY, angles.Y), Share(limit.SwingZ, angles.Z)).LengthSquared();
    }

    /// <summary>
    /// The fingers settled on the surface, in place in <paramref name="target"/> and <paramref name="locals"/> (kept in step), as the class says; the
    /// names of the fingers that touch, after the lift-out (<see cref="LiftOut"/>, whose finger still inside is <paramref name="inside"/>).
    /// </summary>
    private string[] Fingers(ContactSurface surface, Search search, MotionTransform[] target, MotionTransform[] locals, Stopwatch clock, bool hair, out (string Finger, float Depth)? inside)
    {
        var start = search.Start;
        var (radius, tolerance, press) = (surface.Model(FingerRadius), surface.Model(FingerTolerance), surface.Model(ContactFits.Press(Fit)));
        float Depth(HandChain chain, float until) => Pressed(surface, target, PalmRig.Points(chain, target), hair, until);
        var chains = Palm.Fingers.Chains;
        foreach (var chain in chains)
            Wrap(chain, surface, target, locals, start, radius - press, hair);
        Spread(chains, target, locals, start, radius, chain => Wrap(chain, surface, target, locals, start, radius - press, hair));
        bool Touches(HandChain chain) => MathF.Abs(Depth(chain, press + tolerance) - press) <= tolerance;
        var touched = chains.Where(Touches).ToArray();
        var moved = LiftOut(surface, search, target, locals, chain => touched.Contains(chain) ? TipInside : ContactFits.Sinks(Fit), clock, out inside);
        foreach (var chain in moved)
        {
            // The root may have had to swing around a bump. Keep that escape and refit the remaining joints.
            Wrap(chain, surface, target, locals, start, radius - press, hair, first: 1);
        }
        if (moved.Count != 0)
            inside = Stuck(surface, search, target);
        return Touching(surface, target, hair);
    }

    /// <summary>The names of the fingers that touch in <paramref name="target"/>: the deepest of their joints past the base and their tip pressed in as the fit has it.</summary>
    private string[] Touching(ContactSurface surface, MotionTransform[] target, bool hair) =>
        [.. Palm.Fingers.Chains.Where(chain => MathF.Abs(Pressed(surface, target, PalmRig.Points(chain, target), hair) - surface.Model(ContactFits.Press(Fit))) <= surface.Model(FingerTolerance))
            .Select(chain => chain.Finger.ToString().ToLowerInvariant())];

    /// <summary>
    /// How deep a ball of <see cref="FingerRadius"/> at the deepest of <paramref name="points"/> on the hand in <paramref name="target"/> lies under the surface, model units; from the last one on
    /// and no further than to the first that lies deeper than <paramref name="until"/>.
    /// </summary>
    private float Pressed(ContactSurface surface, MotionTransform[] target, ReadOnlySpan<Vector3> points, bool hair, float until = float.MaxValue)
    {
        var (deepest, shift) = (float.MinValue, Shift(target));
        for (var i = points.Length - 1; i >= 0 && deepest <= until; i--)
            deepest = MathF.Max(deepest, surface.Model(FingerRadius) - surface.Signed(points[i] + shift, surface.Model(.03f), out _, noHair: !hair));
        return deepest;
    }

    /// <summary>
    /// The free joints <paramref name="joints"/> of <paramref name="chain"/> turned by <paramref name="angle"/> degrees about their bend axes from
    /// <paramref name="from"/> (their turns before), each by its share (the thumb's root wholly), inside their ranges; <paramref name="locals"/> and
    /// <paramref name="target"/> kept in step. A finger that lifts opens as one does: its joints all come straight together, and only a straight one bends back, each joint by its share of
    /// <see cref="FingerBack"/>.
    /// </summary>
    private void Bend(HandChain chain, int[] joints, Quaternion[] from, float angle, MotionTransform[] target, MotionTransform[] locals, MotionTransform[] start)
    {
        var lifts = angle < 0 && chain.Finger != HandFinger.Thumb;
        Span<float> curls = stackalloc float[joints.Length];
        var most = 0f;
        for (var k = 0; k < joints.Length && lifts; k++)
            most = MathF.Max(most, curls[k] = MathF.Max(0, -JointLimits.Angles(skeleton.Bones[chain.Bones[joints[k]]].Reference.Rotation, from[k]).Z));
        for (var k = 0; k < joints.Length; k++)
        {
            var (i, bone) = (joints[k], chain.Bones[joints[k]]);
            var share = chain.Finger == HandFinger.Thumb ? 1 : CurlShares[Math.Min(i, CurlShares.Length - 1)];
            var by = !lifts ? share * angle : -angle <= most ? curls[k] * angle / most : -curls[k] + (angle + most) * FingerBack[i] / FingerBack[0];
            var turned = Quaternion.Normalize(from[k] * Quaternion.CreateFromAxisAngle(Vector3.Normalize(chain.BendAxes[i]), by * Rad));
            locals[bone] = locals[bone] with { Rotation = Kept(bone, turned, start) };
        }
        PinSolver.Refresh(skeleton, locals, target, chain.Bones[0]);
    }

    /// <summary>
    /// The lift-out, in place in <paramref name="target"/> and <paramref name="locals"/> (kept in step): each finger with a part
    /// (<see cref="PalmRig.Parts"/>) more than its <paramref name="from"/> (world metres) under the surface (as <see cref="HandDepth"/> reads it: any
    /// body, hair aside) has its free joints tried bent and lifted across their range (<see cref="MaxLift"/> back to <see cref="MaxCurl"/>), the
    /// thumb's root <see cref="ThumbSwing"/> either way and then as far across the palm, in <see cref="CurlStep"/> steps, the nearest turns
    /// first, kept where the finger lies least deep and stopped once no part is deeper than the fit allows (<see cref="ContactFits.Sinks"/>); the
    /// deepest finger first, until <paramref name="clock"/> reaches <see cref="LiftBudget"/>. The fingers it moved, and in
    /// <paramref name="still"/> the one with a part then deepest past <see cref="TipInside"/>, with that depth (world
    /// metres), null for none.
    /// </summary>
    private List<HandChain> LiftOut(ContactSurface surface, Search search, MotionTransform[] target, MotionTransform[] locals, Func<HandChain, float> from, Stopwatch clock,
        out (string Finger, float Depth)? still)
    {
        var (start, limit) = (search.Start, surface.Model(ContactFits.Sinks(Fit)));
        var shift = Shift(target);
        // No further than to the first part that lies at least `until` deep, the one that did last time asked first.
        var last = 0;
        float Deepest(HandChain chain, float until = float.MaxValue)
        {
            var (deepest, parts) = (float.MinValue, PalmRig.Parts(chain, target));
            for (int k = 0, first = Math.Min(last, parts.Length - 1); k < parts.Length && deepest < until; k++)
                if (search.Depths.At(parts[(first + k) % parts.Length] + shift, deepest, until) is var deep && deep > deepest)
                    (deepest, last) = (deep, (first + k) % parts.Length);
            return deepest;
        }
        clock.Start();
        var moved = new List<HandChain>();
        // The deepest finger first, so a budget spent leaves the shallower ones.
        var inside = Palm.Fingers.Chains.Select(chain => (Chain: chain, Depth: Deepest(chain))).Where(item => item.Depth > surface.Model(from(item.Chain)))
            .OrderByDescending(item => item.Depth).ToArray();
        foreach (var (chain, depth) in inside)
        {
            var thumb = chain.Finger == HandFinger.Thumb;
            var joints = Enumerable.Range(0, thumb ? 1 : chain.Bones.Length).Where(i => locked?.Invoke(chain.Bones[i]) != true).ToArray();
            if (joints.Length == 0)
                continue;
            var turns = joints.Select(i => locals[chain.Bones[i]].Rotation).ToArray();
            var (best, bestDepth) = (Vector2.Zero, depth);
            void At(Vector2 angles)
            {
                var across = Quaternion.CreateFromAxisAngle(thumb && angles.Y != 0 ? Vector3.Normalize(Palm.Fingers.AcrossAxis) : Vector3.UnitX, angles.Y * Rad);
                Bend(chain, joints, [.. turns.Select(turn => turn * across)], angles.X, target, locals, start);
            }
            // The nearest turns first, either way, until the finger is out or the budget is spent.
            void Along(Vector2 way, float back, float on)
            {
                var middle = best;
                for (var step = CurlStep; step <= MathF.Max(back, on) + 1e-3f; step += CurlStep)
                    foreach (var angle in new[] { step, -step })
                    {
                        if (bestDepth <= limit || clock.Elapsed.TotalMilliseconds >= LiftBudget)
                            return;
                        if (angle < -back - 1e-3f || angle > on + 1e-3f)
                            continue;
                        At(middle + way * angle);
                        if (Deepest(chain, bestDepth - 1e-6f) is var found && found < bestDepth - 1e-6f)
                            (best, bestDepth) = (middle + way * angle, found);
                    }
            }
            Along(Vector2.UnitX, thumb ? ThumbSwing : MaxLift, thumb ? ThumbSwing : MaxCurl);
            if (thumb && Palm.Fingers.AcrossAxis != Vector3.Zero)
            {
                Along(Vector2.UnitY, ThumbSwing, ThumbSwing);
                Along(Vector2.UnitX, CurlStep * 2, CurlStep * 2);
            }
            At(best);
            if (best != Vector2.Zero)
                moved.Add(chain);
        }
        still = Stuck(surface, search, target);
        return moved;
    }

    /// <summary>
    /// The quick solve's care for the fingers, in place in <paramref name="target"/> and <paramref name="locals"/>: each one with a joint or its tip more than
    /// <see cref="TipInside"/> in a body is lifted by <see cref="OpenTurn"/> for what it is too deep, <see cref="OpenRounds"/> times over, up to <see cref="MaxLift"/>; as far as lifting it has
    /// it less deep. Each step is a steady function of where the palm is, nothing is searched for or chosen, so the fingers move as steadily as the palm does.
    /// </summary>
    private void Open(ContactSurface surface, MotionTransform[] target, MotionTransform[] locals, MotionTransform[] start)
    {
        var (reach, limit, shift) = (surface.Model(2 * TipInside), surface.Model(TipInside), Shift(target));
        foreach (var chain in Palm.Fingers.Chains)
        {
            float Depth()
            {
                var deepest = float.MinValue;
                foreach (var point in PalmRig.Points(chain, target))
                    deepest = MathF.Max(deepest, -surface.Signed(point + shift, reach, out _, noHair: true));
                return deepest;
            }
            var depth = Depth();
            if (depth <= limit)
                continue;
            var joints = Enumerable.Range(0, chain.Finger == HandFinger.Thumb ? 1 : chain.Bones.Length).Where(i => locked?.Invoke(chain.Bones[i]) != true).ToArray();
            var from = joints.Select(i => locals[chain.Bones[i]].Rotation).ToArray();
            var (angle, left) = (0f, depth);
            for (var round = 0; round < OpenRounds; round++)
            {
                angle = Math.Clamp(angle + (left - limit) * surface.Scale * OpenTurn, 0, MaxLift);
                Bend(chain, joints, from, -angle, target, locals, start);
                left = Depth();
            }
            // Where lifting doesn't help it is taken back, the more the less it does.
            if (Math.Clamp((depth - left) / (depth - limit), 0, 1) is var helps && helps < 1)
                Bend(chain, joints, from, -angle * helps, target, locals, start);
        }
    }

    // Each hinge moves its own segment without disturbing the preceding contacts. A small rotation
    // moves a point by its distance from the hinge times the angle in radians. Take the smallest
    // available turn along the link, then measure again on the curved surface in the new pose.
    private void Wrap(HandChain chain, ContactSurface surface, MotionTransform[] target, MotionTransform[] locals,
        MotionTransform[] start, float radius, bool hair, int first = 0)
    {
        var shift = Shift(target);
        var reach = surface.Model(.035f);
        var margin = surface.Model(PadMargin);
        float Gap(Vector3 at) => surface.Signed(at + shift, reach, out _, noHair: !hair) - radius - margin;
        // When the surface rises ahead, start straight so the knuckle needn't bend backwards
        // to compensate for curled tips.
        var relaxed = chain.Finger == HandFinger.Thumb ? 16f : 6f;
        Span<Vector3> points = stackalloc Vector3[chain.Bones.Length];
        PalmRig.Points(chain, target, points);
        var root = target[chain.Bones[0]];
        var direction = Vector3.Transform(chain.Frames[0].Along, root.Rotation);
        var straight = root.Position;
        for (int i = 0; i < points.Length; i++)
        {
            straight += direction * Vector3.Distance(target[chain.Bones[i]].Position, points[i]);
            if (Gap(straight) <= 0)
                relaxed = 0;
        }
        // Leave a gentle bend beyond the knuckle. A fingertip that begins folded into the palm
        // must not force the entire finger up. Preserve its other axes and any locked joints.
        for (int i = first + 1; i < chain.Bones.Length; i++)
        {
            var bone = chain.Bones[i];
            if (locked?.Invoke(bone) == true)
                continue;
            var rest = skeleton.Bones[bone].Reference.Rotation;
            var turn = Quaternion.Inverse(rest) * locals[bone].Rotation;
            var axis = chain.BendAxes[i];
            var by = (relaxed - HandShapes.Twist(turn, axis)) * Rad;
            var rotated = Quaternion.Normalize(locals[bone].Rotation * Quaternion.CreateFromAxisAngle(axis, by));
            locals[bone] = locals[bone] with { Rotation = Kept(bone, rotated, start) };
        }
        void Settle(int i, Span<Vector3> samples)
        {
            var bone = chain.Bones[i];
            if (locked?.Invoke(bone) == true)
                return;
            var pivot = target[bone].Position;
            // A fixed knuckle can start under the surface. Its own overlap tapers to zero at the next joint.
            var sunk = MathF.Min(0, Gap(pivot));
            var axis = Vector3.Normalize(chain.BendAxes[i]);
            var best = locals[bone].Rotation;
            var error = float.PositiveInfinity;
            for (var step = 0; step < 8; step++)
            {
                PalmRig.Points(chain, target, samples);
                var room = float.PositiveInfinity;
                var from = pivot;
                for (int j = i; j < samples.Length; j++)
                {
                    var end = samples[j];
                    for (int k = 1; k <= 6; k++)
                    {
                        float t = k / 6f;
                        var at = Vector3.Lerp(from, end, t);
                        var gap = Gap(at) - (j == i ? sunk * (1 - t) : 0);
                        room = MathF.Min(room, gap / MathF.Max(1e-6f, Vector3.Distance(pivot, at)));
                    }
                    from = end;
                }
                var cost = room < 0 ? -4 * room : room;
                if (cost < error)
                    (best, error) = (locals[bone].Rotation, cost);
                if (MathF.Abs(room) < .0015f || step == 7)
                    break;
                var by = Math.Clamp(room, -.5f, .5f);
                var turn = Quaternion.Normalize(locals[bone].Rotation * Quaternion.CreateFromAxisAngle(axis, by));
                var kept = Kept(bone, turn, start);
                if (MathF.Abs(Quaternion.Dot(kept, locals[bone].Rotation)) > .9999999f)
                    break;
                locals[bone] = locals[bone] with { Rotation = kept };
                PinSolver.Refresh(skeleton, locals, target, bone);
            }
            if (locals[bone].Rotation != best)
            {
                locals[bone] = locals[bone] with { Rotation = best };
                PinSolver.Refresh(skeleton, locals, target, bone);
            }
        }
        PinSolver.Refresh(skeleton, locals, target, chain.Bones[first]);
        for (var i = first; i < chain.Bones.Length; i++)
            Settle(i, points);
        if (chain.Finger == HandFinger.Thumb)
        {
            if (first == 0)
                FitThumb(chain, surface, target, locals, start, radius, hair);
            return;
        }
        // A ridge under the last joint can stop the pad short. Let the preceding link
        // lift just enough for a rounder tip, keeping the change only if the whole finger clears.
        var last = chain.Bones.Length - 1;
        var tip = chain.Bones[last];
        if (last <= first || locked?.Invoke(tip) == true || locked?.Invoke(chain.Bones[last - 1]) == true)
            return;
        PalmRig.Points(chain, target, points);
        var miss = Gap(points[last]);
        if (miss <= surface.Model(FingerTolerance) - margin)
            return;
        var previous = chain.Bones[last - 1];
        var (before, endTurn) = (locals[previous].Rotation, locals[tip].Rotation);
        var extra = Math.Clamp(2 * miss / Vector3.Distance(target[tip].Position, points[last]), 10 * Rad, 35 * Rad);
        var bent = Quaternion.Normalize(endTurn * Quaternion.CreateFromAxisAngle(chain.BendAxes[last], extra));
        locals[tip] = locals[tip] with { Rotation = Kept(tip, bent, start) };
        PinSolver.Refresh(skeleton, locals, target, tip);
        Settle(last - 1, points);
        Settle(last, points);
        var parts = PalmRig.Parts(chain, target);
        if (MathF.Abs(Gap(parts[^1])) < miss && parts.All(at => Gap(at) >= -margin))
            return;
        locals[previous] = locals[previous] with { Rotation = before };
        locals[tip] = locals[tip] with { Rotation = endTurn };
        PinSolver.Refresh(skeleton, locals, target, previous);
    }

    // On the game rig the thumb's curl axis runs into the sideways limit. Let it oppose
    // the fingers by fitting its two swings and the root's roll, retaining the best legal turn.
    private void FitThumb(HandChain chain, ContactSurface surface, MotionTransform[] target, MotionTransform[] locals,
        MotionTransform[] start, float radius, bool hair)
    {
        var shift = Shift(target);
        var margin = surface.Model(PadMargin);
        float Gap(Vector3 at) => surface.Signed(at + shift, surface.Model(.1f), out _, noHair: !hair) - radius - margin;
        float Score(out bool seated)
        {
            Span<Vector3> points = stackalloc Vector3[chain.Bones.Length];
            PalmRig.Points(chain, target, points);
            var pad = Gap(points[^1]);
            var joint = Gap(points[0]);
            var worst = MathF.Min(0, MathF.Min(pad, joint));
            var from = target[chain.Bones[0]].Position;
            for (int i = 0; i < points.Length; i++)
            {
                if (i > 0 && i < points.Length - 1)
                    worst = MathF.Min(worst, Gap(points[i]));
                for (int k = 1; k < 6; k++)
                    worst = MathF.Min(worst, Gap(Vector3.Lerp(from, points[i], k / 6f)));
                from = points[i];
            }
            seated = worst >= -margin && MathF.Abs(pad) <= surface.Model(FingerTolerance) - margin;
            // Clearance first, then pad contact, then how closely the middle follows the surface.
            return MathF.Abs(pad) + .22f * MathF.Abs(joint) - 16 * worst;
        }
        var best = Score(out var seated);
        if (seated)
            return;
        // A joint can still be approaching contact after the other axes have moved.
        // Finish a coarse step before halving it, bounded even when nothing can reach.
        for (float step = 32; step >= .5f; step *= .5f)
        for (int pass = 0; pass < 3; pass++)
        {
            var before = best;
            for (int i = chain.Bones.Length - 1; i >= 0; i--)
            {
                var bone = chain.Bones[i];
                if (locked?.Invoke(bone) == true)
                    continue;
                var rest = skeleton.Bones[bone].Reference.Rotation;
                void Set(Quaternion turn)
                {
                    locals[bone] = locals[bone] with { Rotation = turn };
                    PinSolver.Refresh(skeleton, locals, target, bone);
                }
                for (int axis = 2; axis >= (i == 0 ? 0 : 1); axis--)
                {
                    var kept = locals[bone].Rotation;
                    var angles = JointLimits.Angles(rest, kept);
                    for (int sign = -1; sign <= 1; sign += 2)
                    {
                        var trial = angles;
                        trial[axis] += sign * step;
                        var turn = Kept(bone, JointLimits.FromAngles(rest, trial), start);
                        Set(turn);
                        var score = Score(out var fits);
                        if (fits && !seated || fits == seated && score < best)
                            (best, kept, seated) = (score, turn, fits);
                    }
                    Set(kept);
                }
            }
            if (best >= before || seated)
                break;
        }
    }

    /// <summary>Each finger closer than two finger radii to its neighbour toward the middle spreads away from it, up to <see cref="MaxSpread"/>°.</summary>
    private void Spread(ImmutableArray<HandChain> chains, MotionTransform[] target, MotionTransform[] locals, MotionTransform[] start, float radius, Action<HandChain> refit)
    {
        HandChain? Of(HandFinger finger) => chains.FirstOrDefault(chain => chain.Finger == finger);
        foreach (var (inner, outer) in new[] { (HandFinger.Middle, HandFinger.Index), (HandFinger.Middle, HandFinger.Ring), (HandFinger.Ring, HandFinger.Little) })
        {
            if (Of(inner) is not { } near || Of(outer) is not { } spreading || spreading.SpreadSign == 0 || locked?.Invoke(spreading.Bones[0]) == true)
                continue;
            var root = spreading.Bones[0];
            var from = locals[root].Rotation;
            float Apart() => Vector3.Distance(PalmRig.Points(near, target)[^1], PalmRig.Points(spreading, target)[^1]);
            for (var angle = SpreadStep; angle <= MaxSpread + 1e-3f && Apart() < 2 * radius; angle += SpreadStep)
            {
                var turned = Quaternion.Normalize(from * Quaternion.CreateFromAxisAngle(Vector3.Normalize(spreading.SpreadAxis), MathF.Sign(spreading.SpreadSign) * angle * Rad));
                locals[root] = locals[root] with { Rotation = Kept(root, turned, start) };
                PinSolver.Refresh(skeleton, locals, target, root);
            }
            if (locals[root].Rotation != from)
                refit(spreading);
        }
    }

    /// <summary>
    /// One palm placement tried: its hand turn, palm centre and wrist aim, the pose it gave and the aim the drag's own solver last solved for it, how it scored, how deep the arm sinks in, and the whole
    /// arm's last stage it was solved with.
    /// </summary>
    private sealed record Candidate(Quaternion Rotation, Quaternion Turned, Vector3 Centre, Vector3 Aim, MotionTransform[] Target, Vector3 From, float Miss, bool Reached,
        float Score, float Sunk, float Turn, float Tilt, ArmStage Cap, float Dig = 0);

    /// <summary>A placement and the spot it is on. A class, as lists and sorts of structs are compiled when first used, 25 ms in the first release that needs them.</summary>
    private sealed class Other(Candidate by, ContactSpot on)
    {
        public Candidate By => by;
        public ContactSpot On => on;
        public float Inside { get; set; }
    }

    /// <summary>
    /// One <see cref="Apply"/>'s placements: the pose and its locals where the drag began, the plain drag's pose, the drag's settings, the
    /// clock the full solve's budget runs on, where the palm was shown last, and how far it may go from there while dragged (model units).
    /// </summary>
    private sealed class Search(HandContactDrag owner, ContactSurface surface, MotionTransform[] pose, MotionTransform[] plain, Vector3 dragged, float bend, bool full, float gap,
        Stopwatch watch, PalmPlace was, float pace)
    {
        // How the elbow is swung to bring a limb out of a body, degrees, the least first.
        private static readonly float[] Swings = [20, -20, 40, -40, 60, -60];

        // What the last Best tried.
        private Candidate[] ranked = [];
        // How the hand would lie on the spot in question if it went on as it did in the last frame, and if it lay down flat there; null when it didn't settle there.
        private (Quaternion On, Quaternion Flat)? kept;

        // What turning the hand to a rotation costs. To lie down flat a tilted one pays nothing: else a drag that needed the tilt once would leave the palm off the skin wherever it goes after.
        private float Way(Quaternion rotation, float tilt) => kept is { } from ? WayWeight * Angle(rotation, tilt > 0 ? from.On : from.Flat) : 0;

        public MotionTransform[] Start { get; } = MotionMath.LocalSpace(owner.skeleton, pose);

        public MotionTransform Began => pose[Palm.Hand];

        /// <summary>How deep the places looked at for another place of the hand lie.</summary>
        public Depths Depths { get; } = new(surface, owner.PalmMay);

        /// <summary><paramref name="target"/> with the wrist brought into its range, as <see cref="Write"/> does it.</summary>
        public MotionTransform[] Held(MotionTransform[] target)
        {
            var local = Quaternion.Normalize(Quaternion.Inverse(Quaternion.Normalize(target[Palm.Forearm].Rotation)) * Quaternion.Normalize(target[Palm.Hand].Rotation));
            return owner.Kept(Palm.Hand, local, Start) is var kept && kept == local ? target : Turned(target, Quaternion.Normalize(target[Palm.Forearm].Rotation) * kept);
        }

        /// <summary><paramref name="target"/> with the hand turned <paramref name="rotation"/>.</summary>
        public MotionTransform[] Turned(MotionTransform[] target, Quaternion rotation)
        {
            var turned = (MotionTransform[])target.Clone();
            PinSolver.HoldTurn(owner.skeleton, MotionMath.LocalSpace(owner.skeleton, turned), turned, Palm.Hand, Quaternion.Normalize(rotation));
            return turned;
        }

        /// <summary>
        /// The move <paramref name="by"/> of the hand in <paramref name="target"/>, kept within the arm's reach: the stretched limb's from its shoulder, or as far as the hand is already.
        /// No longer than <paramref name="by"/> itself.
        /// </summary>
        public Vector3 Within(MotionTransform[] target, Vector3 by)
        {
            var (shoulder, from) = (target[Palm.Upper].Position, target[Palm.Hand].Position);
            var reach = MathF.Max(Vector3.Distance(shoulder, target[Palm.Forearm].Position) + Vector3.Distance(target[Palm.Forearm].Position, from), Vector3.Distance(shoulder, from));
            var to = from + by - shoulder;
            return to.Length() <= reach ? by : shoulder + Vector3.Normalize(to) * reach - from;
        }

        /// <summary>How deep the deepest of <paramref name="points"/>, as <see cref="Counted"/> has them, lies past what it may, world metres; 0 for none. As exact as <see cref="Depths.Past"/>.</summary>
        public float Past(Vector3[] points)
        {
            var deepest = 0f;
            for (var i = 0; i < points.Length; i++)
                deepest = MathF.Max(deepest, Depths.Past(points[i], i == 0));
            return deepest * surface.Scale;
        }

        /// <summary>The drag's last solve: the one <paramref name="by"/> comes from, a hand's on a body or the plain drag's once more.</summary>
        public void Solve(Candidate by)
        {
            (owner.drag.ArmCap, owner.drag.Way.Settling) = (by.Cap, by.From != dragged);
            owner.drag.MoveTo(pose, by.From, bend);
        }

        /// <summary>The hand as the plain drag left it, as a placement.</summary>
        public Candidate Dragged()
        {
            var hand = plain[Palm.Hand];
            return new Candidate(Quaternion.Normalize(hand.Rotation), Quaternion.Normalize(hand.Rotation), Palm.CentreOf(hand) + owner.Shift(plain), hand.Position, plain, dragged, 0, true, 0, Sunk(plain), 0, 0, ArmStage.Back);
        }

        /// <summary>How many placements were solved.</summary>
        public int Tried { get; private set; }

        /// <summary>Whether the budget left tilts or slides untried.</summary>
        public bool CutShort { get; private set; }

        private PalmRig Palm => owner.Palm;

        /// <summary>Whether the full solve has used its budget (<see cref="FullBudget"/>); notes that it cut the search short.</summary>
        public bool Spent()
        {
            if (!full || watch.Elapsed.TotalMilliseconds <= owner.FullBudget)
                return false;
            CutShort = true;
            return true;
        }

        /// <summary>Whether the search, the lift and what is tried after them have used their budgets together.</summary>
        public bool Late() => watch.Elapsed.TotalMilliseconds >= owner.FullBudget + owner.LiftBudget + owner.OtherBudget;

        /// <summary>The best placement on <paramref name="spot"/>, as the class says.</summary>
        public Candidate Best(ContactSpot spot)
        {
            // A whole arm doesn't lean the back onto the actor's own body: its surface, built when the drag began, wouldn't lean with it.
            // The hips and legs don't lean, so on them it may.
            var cap = spot.Actor >= 0 && spot.Actor == owner.OwnActor && !owner.stays.Contains(spot.Bone) ? ArmStage.Clavicle : ArmStage.Back;
            owner.drag.ArmCap = cap;
            var tried = new List<Candidate>(16);
            Candidate? best = null;
            void Try(float turn, float tilt)
            {
                var (rotation, centre, dig) = Lying(spot, turn = (turn % 360 + 360) % 360, tilt);
                // No other can win once the way there alone costs more than the best does.
                if (best is { Reached: true } && Way(rotation, tilt) >= best.Score)
                    return;
                tried.Add(Ranked(rotation, centre, turn, tilt, cap, dig));
                if (best == null || tried[^1].Score < best.Score)
                    best = tried[^1];
            }
            // From the last frame's turn and tilt, carried over the skin, on: the nearest others first, on release too, as letting go mustn't turn the hand away.
            var carried = Carried(spot);
            var (first, tilted) = carried ?? (0, 0);
            kept = null;
            if (carried != null)
                kept = (Lying(spot, first, tilted).Rotation, Lying(spot, first, 0).Rotation);
            Try(first, tilted);
            if (carried != null)
                foreach (var step in FineTurns)
                    if (full || MathF.Abs(step) < 20)
                        Try(first + step, tilted);
            for (var k = tilted == 0 ? 1 : 0; k < CoarseTurns; k++)
                Try(first + 360f / CoarseTurns * ((k + 1) / 2) * (k % 2 == 0 ? 1 : -1), 0);
            // Finer turns about the best coarse one, then tilts at the best two while the budget lasts.
            if (full && carried == null)
                foreach (var step in FineTurns)
                    Try(best!.Turn + step, 0);
            foreach (var turn in tried.OrderBy(candidate => candidate.Score).Select(candidate => candidate.Turn).Distinct().Take(full ? 2 : 1).ToArray())
                foreach (var tilt in FullTilts)
                    if (!Spent())
                        Try(turn, tilt);
            if (owner.limb != null && !(cap == ArmStage.Back && best is { Reached: true } && best.Sunk <= surface.Model(ArmReachSolver.Sinks)))
            {
                // What the limb doesn't reach from the dragged arm, or only with that in a body, the whole arm solves: the best few, until one gets there.
                Candidate? solved = null;
                foreach (var next in full ? tried.OrderBy(candidate => candidate.Score).Take(3) : [best!])
                {
                    if (solved != null && (solved.Reached || Spent()))
                        break;
                    if (Evaluate(next.Rotation, next.Centre, next.Turn, next.Tilt, cap, next.Dig) is var given && (solved == null || given.Score < solved.Score))
                        solved = given;
                }
                // A place the limb gets to and the whole arm doesn't stays, its arm in a body as it is: given up, a hand held still would find it again every other frame.
                if (solved!.Reached || !best!.Reached)
                    best = solved;
                else
                    Solve(best);
            }
            ranked = [.. tried.OrderBy(candidate => candidate.Score)];
            return best!;
        }

        /// <summary>The turn on <paramref name="spot"/>, counted from the plain drag's hand, that the palm shown last has there, carried over the skin with it, and its tilt; null when it wasn't settling.</summary>
        private (float Turn, float Tilt)? Carried(ContactSpot spot)
        {
            if (was is not { On: { } on, Turned: { } turned })
                return null;
            var forward = Vector3.Transform(turned.Toward, PinSolver.Between(on.Normal, spot.Normal));
            var heading = Heading(spot.Normal);
            return (MathF.Atan2(Vector3.Dot(Vector3.Cross(heading, forward), spot.Normal), Vector3.Dot(heading, forward)) / Rad, turned.Tilt);
        }

        /// <summary>Where the plain drag's hand points along the skin whose normal is <paramref name="normal"/>.</summary>
        private Vector3 Heading(Vector3 normal)
        {
            var forward = Vector3.Transform(Palm.Forward, Quaternion.Normalize(plain[Palm.Hand].Rotation));
            var heading = forward - Vector3.Dot(forward, normal) * normal;
            if (heading.LengthSquared() < 1e-8f)
                heading = Vector3.Cross(normal, MathF.Abs(normal.X) < .9f ? Vector3.UnitX : Vector3.UnitY);
            return Vector3.Normalize(heading);
        }

        /// <summary>The same turned by <paramref name="turn"/> degrees about the normal.</summary>
        public Vector3 Toward(Vector3 normal, float turn) => Vector3.Transform(Heading(normal), Quaternion.CreateFromAxisAngle(normal, turn * Rad));

        /// <summary>
        /// <paramref name="wanted"/>, or a pose on the way there from the one shown last, every joint by the same share of its way: no farther than the mouse gives reason for, which is that neither the
        /// palm nor a fingertip nor the elbow ends more than <see cref="Pace"/> times as far off as the drag's aim did.
        /// </summary>
        public MotionTransform[] Paced(MotionTransform[] wanted)
        {
            var from = was.Pose;
            float Way(MotionTransform[] to)
            {
                var way = MathF.Max(Vector3.Distance(Palm.CentreOf(from[Palm.Hand]), Palm.CentreOf(to[Palm.Hand])), Vector3.Distance(from[Palm.Forearm].Position, to[Palm.Forearm].Position));
                foreach (var chain in Palm.Fingers.Chains)
                    way = MathF.Max(way, Vector3.Distance(PalmRig.Points(chain, from)[^1], PalmRig.Points(chain, to)[^1]));
                return way;
            }
            var whole = Way(wanted);
            if (whole <= pace)
                return wanted;
            var (locals, share) = (MotionMath.LocalSpace(owner.skeleton, wanted), pace / whole);
            var on = owner.Between(from, locals, share);
            // Joints turning together go round about, farther in a step than their share of the straight way.
            return Way(on) is var went && went > pace ? owner.Between(from, locals, share * pace / went) : on;
        }

        /// <summary>The plain drag's pose for a hand that settles nowhere, or one on the way there from where contact had it (<see cref="Paced"/>).</summary>
        public MotionTransform[] Leaving() => was.Plain ? plain : Paced(plain);

        /// <summary>
        /// Where else than at <paramref name="best"/> on <paramref name="spot"/> the palm could rest, solved by the drag's own solver: on the same body around
        /// the spot, as near the dragged <paramref name="palm"/> as one that settles, and with the other turns and tilts tried on it, by score. A picked spot stays.
        /// First, as they come, those where no fingertip or joint, held as it is, lies more than <see cref="TipInside"/> in a body, then the others, the least deep first; no more of
        /// them once the search, the lift and this have used their budgets together.
        /// </summary>
        public IEnumerable<Other> Others(Candidate best, ContactSpot spot, Vector3 palm)
        {
            var back = Quaternion.Inverse(Quaternion.Normalize(plain[Palm.Hand].Rotation));
            Vector3[] tips = [.. Palm.Fingers.Chains.SelectMany(chain => PalmRig.Points(chain, plain)).Select(point => Vector3.Transform(point - plain[Palm.Hand].Position, back))];
            var last = 0;
            // How deep the deepest lies past the limit, or the first that does, asked first of the next place too: what was in is mostly in again.
            float Inside(Candidate other, bool first)
            {
                var deepest = 0f;
                for (int k = 0, from = last; k < tips.Length && !(first && deepest > 0); k++)
                    if (Depths.Past(other.Centre + Vector3.Transform(tips[(from + k) % tips.Length] - Palm.Centre, other.Turned), false) is var deep && deep > deepest)
                        (deepest, last) = (deep, (from + k) % tips.Length);
                return deepest;
            }
            Other? Solved(Other other) => Near(best, other.By) is { Reached: true } solved ? new Other(solved, other.On) : null;
            var others = new List<Other>();
            foreach (var other in Around(best, spot, palm))
            {
                if (Late())
                    yield break;
                if (Inside(other.By, true) > 0)
                    others.Add(other);
                else if (Solved(other) is { } solved)
                    yield return solved;
            }
            foreach (var other in others)
                other.Inside = Late() ? float.MaxValue : Inside(other.By, false);
            others.Sort((a, b) => a.Inside.CompareTo(b.Inside) is var order and not 0 ? order : a.By.Score.CompareTo(b.By.Score));
            foreach (var other in others)
            {
                if (Late())
                    yield break;
                if (Solved(other) is { } solved)
                    yield return solved;
            }
        }

        // The spots 1.5 and 3 cm round about, then the other turns and tilts tried on this one.
        private IEnumerable<Other> Around(Candidate best, ContactSpot spot, Vector3 palm)
        {
            var across = Vector3.Normalize(Vector3.Cross(spot.Normal, MathF.Abs(spot.Normal.X) < .9f ? Vector3.UnitX : Vector3.UnitY));
            // Of a palm dragged deeper than it snaps every spot lies farther off.
            var snap = MathF.Max(surface.Model(SnapRadius), Vector3.Distance(spot.Point, palm) + surface.Model(.015f));
            for (var k = 0; k < 16 && owner.Placed == null; k++)
            {
                var way = Vector3.Transform(across, Quaternion.CreateFromAxisAngle(spot.Normal, k * 45 * Rad));
                if (surface.ClosestForDrag(spot.Point + way * surface.Model(k < 8 ? .015f : .03f), snap) is { } next && next.Actor == spot.Actor && Vector3.Distance(next.Point, palm) <= snap)
                    yield return new Other(Lying(next, best.Turn, best.Tilt) is var on ? Ranked(on.Rotation, on.Centre, best.Turn, best.Tilt, best.Cap, on.Dig) : null!, next);
            }
            foreach (var other in ranked)
                if ((other.Turn, other.Tilt) != (best.Turn, best.Tilt))
                    yield return new Other(other, spot);
        }

        /// <summary>The hand's turn with the palm on <paramref name="spot"/>, turned about its normal and tilted (degrees) or leaned (<see cref="Leaned"/>), the palm's centre, and how deep straight fingers then dig in.</summary>
        private (Quaternion Rotation, Vector3 Centre, float Dig) Lying(ContactSpot spot, float turn, float tilt)
        {
            var normal = spot.Normal;
            var toward = Toward(normal, turn);
            var rotation = Facing(-normal, toward);
            var centre = spot.Point + normal * gap;
            if (tilt > 0)
            {
                // The fingers lift off the surface about the palm's side; the heel stays at the gap.
                rotation = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(Vector3.Normalize(Vector3.Cross(toward, normal)), tilt * Rad) * rotation);
                centre += normal * Lift(rotation, normal);
            }
            (rotation, var dig) = Leaned(rotation, centre, normal, tilt > 0 ? 0 : MaxLean);
            return (rotation, centre, dig);
        }

        /// <summary>
        /// The hand turned <paramref name="rotation"/>, its palm's middle at <paramref name="centre"/> on skin that faces <paramref name="normal"/>, leaned about that middle for what lies under the whole of it: as
        /// little as brings the heel, the knuckles and straight fingers out of the surface, or most of the way where one is in the way of the other, up to <paramref name="most"/> degrees; and how deep the
        /// deepest of them then still digs in, model units. As steady as the depths under the hand: nothing is chosen.
        /// </summary>
        private (Quaternion Rotation, float Dig) Leaned(Quaternion rotation, Vector3 centre, Vector3 normal, float most)
        {
            var (knuckles, count, all) = (3, 3 + owner.straight.Length, 0f);
            Span<(Vector3 Way, float Needs)> points = stackalloc (Vector3, float)[count];
            var (palm, finger) = (gap - surface.Model(.005f), surface.Model(FingerRadius + PadMargin - ContactFits.Press(owner.Fit)));
            for (var i = 0; i < count; i++)
            {
                var way = Vector3.Transform((i < knuckles ? Palm.Samples[i] : owner.straight[i - knuckles]) - Palm.Centre, rotation);
                var clear = i < knuckles ? palm : finger;
                points[i] = (way - Vector3.Dot(way, normal) * normal, clear + Depths.At(centre + way, -clear, float.MaxValue));
                all += points[i].Way.LengthSquared();
            }
            // The slope that takes out of the squares of what is still in, summed, all it can: downhill in steps too short to overshoot.
            var slope = Vector3.Zero;
            // A single short finger can be the only constraint, with much less leverage than
            // the combined hand. Allow it to converge too, stopping once the slope settles.
            for (var round = 0; round < 64 && most > 0; round++)
            {
                var down = Vector3.Zero;
                foreach (var (way, needs) in points)
                    down += MathF.Max(0, needs - Vector3.Dot(slope, way)) * way;
                slope += down / all;
                if (down.LengthSquared() <= 1e-10f * all * all)
                    break;
            }
            if (slope.Length() is var steep && steep > MathF.Tan(most * Rad))
                slope *= MathF.Tan(most * Rad) / steep;
            var dig = 0f;
            foreach (var (way, needs) in points)
                dig = MathF.Max(dig, needs - Vector3.Dot(slope, way));
            return (slope.LengthSquared() < 1e-10f ? rotation
                : Quaternion.Normalize(Quaternion.CreateFromAxisAngle(Vector3.Normalize(Vector3.Cross(slope, normal)), MathF.Atan(slope.Length())) * rotation), dig);
        }

        /// <summary>How far the palm must lift along <paramref name="normal"/> for none of its points to dip below the centre's plane, turned <paramref name="rotation"/>.</summary>
        private float Lift(Quaternion rotation, Vector3 normal)
        {
            var lift = 0f;
            foreach (var sample in Palm.Samples)
                lift = MathF.Max(lift, -Vector3.Dot(Vector3.Transform(sample - Palm.Centre, rotation), normal));
            return lift;
        }

        /// <summary>The hand turn that faces the palm along <paramref name="facing"/> with its forward line along <paramref name="toward"/> (square to it).</summary>
        private Quaternion Facing(Vector3 facing, Vector3 toward) =>
            Quaternion.Normalize(Basis(toward, facing) * Quaternion.Inverse(Basis(Palm.Forward, Palm.Normal)));

        // The turn taking X to x and Y to y (unit and square).
        private static Quaternion Basis(Vector3 x, Vector3 y)
        {
            var z = Vector3.Cross(x, y);
            return Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(new Matrix4x4(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, 0, 0, 0, 1)));
        }

        /// <summary>
        /// The placement of the hand turned <paramref name="rotation"/> with its drawn palm centre at <paramref name="centre"/>, solved by the drag's own solver (a whole arm up to
        /// <paramref name="cap"/>) and scored.
        /// </summary>
        private Candidate Evaluate(Quaternion rotation, Vector3 centre, float turn, float tilt, ArmStage cap, float dig)
        {
            var aim = Aimed(rotation, centre);
            owner.drag.ArmCap = cap;
            return Judge(owner.drag.MoveTo(pose, aim, bend), aim, rotation, centre, aim, turn, tilt, cap, dig);
        }

        /// <summary>
        /// The same as a whole arm's limb alone gets there from the plain drag's pose, which costs a hundredth and leaves the body as the drag has it; from the drag's start where the arm mustn't lean
        /// the back as the drag did.
        /// </summary>
        private Candidate Ranked(Quaternion rotation, Vector3 centre, float turn, float tilt, ArmStage cap, float dig)
        {
            if (owner.limb is not { } limb)
                return Evaluate(rotation, centre, turn, tilt, cap, dig);
            var aim = Aimed(rotation, centre);
            return Judge(cap == ArmStage.Back ? limb.MoveTo(plain, aim, 0) : limb.MoveTo(pose, aim, bend), aim, rotation, centre, dragged, turn, tilt, cap, dig);
        }

        // Where the wrist goes for it, the drawn hand's shift taken off as the plain drag's forearm has it; the forearm the solve gives is close.
        private Vector3 Aimed(Quaternion rotation, Vector3 centre) => centre - Vector3.Transform(Palm.Centre, rotation) - owner.Shift(plain, rotation);

        /// <summary>How deep the arm of <paramref name="target"/> sinks into the surface, model units: at the same places in both solves, or letting go would turn the hand.</summary>
        private float Sunk(MotionTransform[] target)
        {
            var (shoulder, elbow, wrist) = (target[Palm.Upper].Position, target[Palm.Forearm].Position, target[Palm.Hand].Position);
            var (radius, arm) = (surface.Model(ArmRadius), 0f);
            ReadOnlySpan<Vector3> along = [Vector3.Lerp(shoulder, elbow, .5f), elbow, Vector3.Lerp(elbow, wrist, .25f), Vector3.Lerp(elbow, wrist, .5f)];
            foreach (var point in along)
                arm = MathF.Max(arm, surface.Depth(0, point, radius, target));
            return arm;
        }

        /// <summary>How much deeper than in <paramref name="near"/>, and than an arm may, that of <paramref name="target"/> sinks in, world metres; 0 or less for not.</summary>
        public float Deeper(MotionTransform[] target, Candidate near) => (Sunk(target) - near.Sunk) * surface.Scale - ArmReachSolver.Sinks;

        /// <summary>
        /// The pose <paramref name="target"/>, which the drag's own solver or the limb from one of its poses, solved for <paramref name="from"/>, gave for the wrist at <paramref name="aim"/>, as a
        /// placement, scored; straight fingers dig <paramref name="dig"/> in there (<see cref="Leaned"/>).
        /// </summary>
        private Candidate Judge(MotionTransform[] target, Vector3 aim, Quaternion rotation, Vector3 centre, Vector3 from, float turn, float tilt, ArmStage cap, float dig)
        {
            Tried++;
            var (shoulder, elbow, wrist) = (target[Palm.Upper].Position, target[Palm.Forearm].Position, target[Palm.Hand].Position);
            var miss = Vector3.Distance(wrist, aim);
            var reached = miss <= surface.Model(ReachTolerance);
            var local = Quaternion.Normalize(Quaternion.Inverse(Quaternion.Normalize(target[Palm.Forearm].Rotation)) * rotation);
            var past = owner.WristPast(local, Start);
            // The hand is judged as Write leaves it: its centre where it was aimed, turned only as far as the wrist goes.
            var kept = owner.Kept(Palm.Hand, local, Start);
            var turned = kept == local ? rotation : Quaternion.Normalize(Quaternion.Normalize(target[Palm.Forearm].Rotation) * kept);
            var rise = MathF.Max(0, elbow.Y - MathF.Min(shoulder.Y, wrist.Y));
            var arm = Sunk(target);
            // The palm's points lying deeper than the gap allows (5 mm of slack), where the hand is drawn; hair aside, whose inside no point is surely in.
            var (floor, reach, palm, middle) = (gap - surface.Model(.005f), surface.Model(.05f), 0f, wrist + Vector3.Transform(Palm.Centre, rotation) + owner.Shift(target, rotation));
            foreach (var sample in Palm.Samples)
                palm = MathF.Max(palm, floor - surface.Signed(middle + Vector3.Transform(sample - Palm.Centre, turned), reach, out _, noHair: true));
            var scale = surface.Scale;
            var score = past + rise * scale * RiseWeight + (arm + palm) * scale * SinkWeight + (reached ? 0 : Unreached + miss * scale * MissWeight) +
                        Angle(rotation, plain[Palm.Hand].Rotation) * TurnWeight + tilt * TiltWeight + Way(rotation, tilt) +
                        owner.WristStrain(local) * StrainWeight + dig * scale * DigWeight;
            return new Candidate(rotation, turned, centre, aim, target, from, miss, reached, score, arm, turn, tilt, cap, dig);
        }

        /// <summary><paramref name="other"/>, a placement ranked by the limb, solved as the drag itself would: from <paramref name="near"/>, one it has solved, where that will do.</summary>
        private Candidate Near(Candidate near, Candidate other)
        {
            var (target, from) = Moved(near, near.Target, other.Aim);
            return Judge(target, other.Aim, other.Rotation, other.Centre, from, other.Turn, other.Tilt, near.Cap, other.Dig);
        }

        /// <summary>
        /// The arm of <paramref name="near"/> with the wrist at <paramref name="aim"/>: by its limb alone from there, which takes a hundredth of a whole arm's solve, as long as that gets there and the arm
        /// sinks in no deeper, its elbow swung out if need be; else by the drag's own solver, but with <paramref name="only"/>. The pose and the aim that solver last solved for it.
        /// </summary>
        private (MotionTransform[] Target, Vector3 From) Moved(Candidate near, MotionTransform[] from, Vector3 aim, bool only = false)
        {
            if (owner.limb is { } limb && limb.MoveTo(from, aim, 0) is var moved && (only || Vector3.Distance(moved[Palm.Hand].Position, aim) <= surface.Model(ReachTolerance)))
            {
                var deeper = only && !full ? 0 : Deeper(moved, near);
                for (var i = 0; i < Swings.Length && deeper > 0; i++)
                    if (limb.MoveTo(from, aim, Swings[i]) is var swung && Deeper(swung, near) is var deep && deep < deeper)
                        (moved, deeper) = (swung, deep);
                if (only || deeper <= 0)
                    return (moved, near.From);
            }
            owner.drag.ArmCap = near.Cap;
            return (owner.drag.MoveTo(pose, aim, bend), aim);
        }

        /// <summary>
        /// The chosen placement written out: the wrist brought into its range and the drawn hand's shift taken off as the solved forearm has it, the arm moved on each time so the palm keeps its
        /// centre (not where the arm ends well off it: asked again it would too), then the hand turned and its wrist helper rolled by half the hand's roll. The pose, its locals in step, how far past its range
        /// the wrist still is, and where the last solve aimed the wrist. With <paramref name="only"/> a whole arm's limb alone does it.
        /// </summary>
        public (MotionTransform[] Target, MotionTransform[] Locals, float Excess, Vector3 Aim, bool Reached, Vector3 From) Write(Candidate best, bool only = false)
        {
            // On a copy: what is tried after it starts from the placement's own pose, not from the fingers settled here.
            var (rotation, aim, target, from) = (best.Rotation, best.Aim, (MotionTransform[])best.Target.Clone(), best.From);
            var hand = Palm.Hand;
            for (var round = 0; round < 3; round++)
            {
                var parent = Quaternion.Normalize(target[Palm.Forearm].Rotation);
                var local = Quaternion.Normalize(Quaternion.Inverse(parent) * rotation);
                var kept = owner.Kept(hand, local, Start);
                var turned = kept == local ? rotation : Quaternion.Normalize(parent * kept);
                var wanted = best.Centre - Vector3.Transform(Palm.Centre, turned) - owner.Shift(target, turned);
                if (kept == local && Vector3.DistanceSquared(wanted, aim) < 1e-10f || Vector3.Distance(target[hand].Position, aim) > surface.Model(5 * ReachTolerance))
                    break;
                (rotation, aim) = (turned, wanted);
                (target, from) = Moved(best with { From = from }, target, aim, only);
            }
            var locals = MotionMath.LocalSpace(owner.skeleton, target);
            var final = owner.Kept(hand, Quaternion.Normalize(Quaternion.Inverse(Quaternion.Normalize(target[Palm.Forearm].Rotation)) * rotation), Start);
            locals[hand] = locals[hand] with { Rotation = final };
            PinSolver.Refresh(owner.skeleton, locals, target, hand);
            if (Palm.Helper is var helper and >= 0 && owner.locked?.Invoke(helper) != true)
            {
                locals[helper] = locals[helper] with { Rotation = MotionMath.HelperTurn(owner.skeleton, hand, Start[hand].Rotation, final, Start[helper].Rotation) };
                PinSolver.Refresh(owner.skeleton, locals, target, helper);
            }
            return (target, locals, owner.WristPast(final, Start), aim, Vector3.Distance(target[hand].Position, aim) <= surface.Model(ReachTolerance), from);
        }

        /// <summary>The angle between two turns in degrees, q and -q being the same.</summary>
        private static float Angle(Quaternion a, Quaternion b) =>
            2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(Quaternion.Normalize(a), Quaternion.Normalize(b))), 0f, 1f)) / Rad;
    }
}
