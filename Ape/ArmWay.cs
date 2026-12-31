using System.Numerics;

namespace Ape;

/// <summary>
/// The way of a hand from the animated arm to a held one and back, round the body instead of through it. The wrist
/// leaves the body straight out, goes round the trunk by its front, and comes straight down onto the skin. Where the arm
/// would still go into the body, that place of the way is moved, wrist and elbow, until it does not. One instance per hand.
/// Allocates only when created.
/// </summary>
public sealed class ArmWay {
    const float Off = .06f, Wide = .05f; // metres the way goes off the skin at both ends, and off the trunk's middle in between
    const float OffOver = .3f;          // ...for a wrist that goes this far, less for one that hardly does: there it is the elbow that goes round
    // The places tested, each from where its neighbour had to go. From both ends to the middle first. Where the halves went round
    // different sides of something, they do not meet: then from one end to the other.
    static readonly float[] places = [0, .05f, .12f, .21f, .32f, .44f, .56f, .68f, .79f, .88f, .95f, 1];
    static readonly int[][] orders = [[1, 10, 2, 9, 3, 8, 4, 7, 5, 6], [10, 9, 8, 7, 6, 5, 4, 3, 2, 1], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]];
    // The elbow the short way round first.
    static readonly (int Order, bool Other)[] tries = [(0, false), (0, true), (1, false), (2, false), (1, true), (2, true)];
    const float Enough = .01f; // metres deeper than allowed that are not worth another order
    const float Long = .9f, Slow = .08f; // seconds a way should take at most, and metres deeper in the body that a second less is worth
    const int Patience = 1200;  // queries after which no other order is begun
    const int Rounds = 5;
    const float Step = .04f, Lever = .15f; // metres a place is moved at first, and the elbow's turn in metres for a radian
    const float Apart = .02f;     // what a metre between neighbours counts against a metre in the body
    const float JointsMost = 1.1f; // of the wider limits, unless the animation is past that itself
    const float Hurry = .15f;      // metres the elbow may go from one place to the next. A metre more counts as Rush metres in the body.
    const float Rush = .2f;
    const float Whirl = 45, Whip = 5e-4f; // degrees the hand may turn from one place to the next, and what a degree more counts as, metres in the body
    const float Past = .2f;        // metres in the body that a joint at twice its limit counts as
    internal const float Soft = .03f; // metres the arm may press in further on its way than one that is held clear
    const float PalmSoft = .015f;     // and the hand

    readonly ArmRig rig;
    readonly Matrix4x4[] was, meant;
    readonly int[] hanging; // what hangs on the arm's four bones, parents first
    const int AllLimbs = 6 + 2 * ArmRig.Fingers;
    readonly float[] deep = new float[AllLimbs];
    GraspTube? pendingTube;
    float tubeDepth, tubeExcess, crossing;
    int detour, checkedThrough;
    float detourDepth;
    bool grasp, sliding, close;
    int Limbs => grasp ? deep.Length : 8;
    const int Steps = 64;
    const int Even = 3;         // steps
    const float Push = 16;      // metres a second squared, along the way and across it
    const float Frame = 1 / 60f; // seconds
    readonly float[] when = new float[Steps + 1]; // each step's share of the time
    readonly float[] most = new float[Steps + 1], push = new float[Steps + 1]; // how fast the bends let it go there, steps a second squared, and how hard it may be pushed
    bool timed;
    float reached, pace, told;  // where it is, in steps, how many it goes a second, below 0 on the way back, and the share that is
    // How far each place is moved: the wrist in metres, and the elbow about the arm.
    readonly Vector4[] moved = new Vector4[places.Length], bestMoved = new Vector4[places.Length];
    readonly Vector3[] elbows = new Vector3[places.Length];
    readonly Quaternion[] hands = new Quaternion[places.Length];
    Vector4 centre, bestMove;
    Vector3 bestElbow;
    Quaternion bestHand;
    int tried, nth, round, candidate, spent;
    float excess, bestCost;
    float step, bestScore, bestDepth, joints;
    bool seeking;
    // The way not moved at all: where the wrist is from the shoulder at each step, and the side the elbow is on, carried along from the start.
    // How far that is from the side it has to be on at the end, degrees, is shared out over the way: this way round, or the other.
    readonly Vector3[] lines = new Vector3[Steps + 1], sides = new Vector3[Steps + 1];
    float turn, back;
    // Where the wrist would pass the shoulder closer than Clear, and how far aside it goes there: through the joint itself, the arm turns about at once.
    const float Clear = .14f;
    float passes;               // of the way
    Vector3 passed, aside;
    float leaves, around;       // the turn round the trunk of the wrist it comes from and of the held one, as last time: both may be moved past the seam
    bool other, bestOther;

    /// <summary>What <see cref="ArmFlow.Next"/> is to take for the way's own pace. In the first frame after it too: the hand comes to a stand there.</summary>
    const float Pushed = 3 * Push;
    /// <inheritdoc cref="Pushed"/>
    public float Pushing { get; private set; } = Pushed;
    float playback = 1;

    /// <summary>A way is there. <see cref="Write"/> goes along it.</summary>
    public bool Found { get; private set; }
    /// <summary>How much deeper than allowed the arm goes into the body or tube, metres, or what its joints and elbow's haste count.</summary>
    public float Excess { get; private set; }
    /// <summary>How long the found way takes without a jerk, from a stand to a stand.</summary>
    public float Seconds { get; private set; }
    /// <summary>The last <see cref="Go"/> left it on the move.</summary>
    public bool Moves => pace != 0;
    /// <summary>Body queries made by the last search call.</summary>
    public int Queries { get; private set; }

    public ArmWay(ArmRig rig) {
        this.rig = rig;
        was = new Matrix4x4[rig.Body.Bones.Length];
        meant = new Matrix4x4[was.Length];
        int[] arm = [rig.Collar, rig.Upper, rig.Fore, rig.Hand];
        hanging = [.. Enumerable.Range(0, was.Length).Where(b => rig.Carrier[b] >= 0 && !arm.Contains(b)).OrderBy(Depth)];

        int Depth(int bone) {
            int depth = 0;
            for (int a = bone; a >= 0; a = rig.Body.Bones[a].Parent) depth++;
            return depth;
        }
    }

    /// <summary>Forget the way. The next one is looked for from where the arm is then.</summary>
    public void Release() {
        Found = seeking = timed = grasp = sliding = close = false;
        pendingTube = null;
        turn = leaves = around = told = float.NaN;
        (pace, Pushing) = (0, Pushed);
        playback = 1;
        aside = default;
        Array.Clear(bestMoved);
        bestOther = false;
    }

    /// <summary>The same way with no body to keep out of but one's own trunk, which it goes round by the front. For an arm that was told.</summary>
    public bool Find(in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to) =>
        Find(frame, model, modelToWorld, to, Nobody.There, default);

    /// <summary>Look for the way, over as many calls as it takes. Once found it stays until <see cref="Release"/>.</summary>
    /// <param name="model">The animated pose the frame was read from.</param>
    /// <param name="to">The arm to go to, made for this frame.</param>
    /// <param name="queries">About how many body queries this call may make.</param>
    /// <param name="sliding">A transfer during a stroke. Check all fingers and follow the curve at the display's speed.</param>
    /// <returns><see cref="Found"/></returns>
    public bool Find(in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to, IBodyClearance body, ReadOnlySpan<Part> own, int queries = 120, bool sliding = false) {
        Queries = 0;
        if (Found || !frame.IsValid || !to.Reaches) return Found;
        grasp = this.sliding = sliding;
        var from = ArmPose.Of(rig, frame, model, modelToWorld);
        if (!seeking) close = sliding && ArmFlow.Straight(rig, frame, from, to);
        return Search(frame, from, to, body, own, queries, null);
    }

    /// <summary>As Find, with room for all the fingers and the palm kept out of the tube, if any.</summary>
    public bool FindGrasp(in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to, IBodyClearance body, ReadOnlySpan<Part> own, GraspTube? tube, int queries = 120) {
        Queries = 0;
        if (Found || !frame.IsValid || !to.Reaches) return Found;
        grasp = true;
        pendingTube = tube;
        var from = ArmPose.Of(rig, frame, model, modelToWorld);
        return Search(frame, from, to, body, own, queries, tube);
    }

    bool Search(in ArmFrame frame, in ArmPose from, in ArmPose to, IBodyClearance body, ReadOnlySpan<Part> own, int queries, GraspTube? tube) {
        bool first = !seeking;
        if (first) turn = leaves = around = float.NaN;
        if (first) Pass(frame, from, to);
        Lay(frame, from, to);
        if (first) {
            seeking = true;
            Array.Clear(deep);
            Array.Clear(bestMoved);
            bestOther = false;
            Excess = Seconds = bestCost = float.PositiveInfinity;
            tried = spent = checkedThrough = 0;
            detour = -1;
            (elbows[0], elbows[^1]) = (from.ElbowAt, to.ElbowAt);
            (hands[0], hands[^1]) = (from.Hand, to.Hand);
            Begin();
            // As deep in the body as the arm it comes from or the one it goes to has a limb, it may be.
            joints = MathF.Max(JointsMost, ArmLimits.Keep(from.Angles).Most);
            tubeDepth = tube == null ? 0 : MathF.Max(InTube(frame, from, tube), InTube(frame, to, tube));
            for (int i = 0; i < Limbs; i++) deep[i] = MathF.Max(0, -MathF.Min(Room(frame, from, i, body, own, true), Room(frame, to, i, body, own, true)));
        }
        while (detour < 0 && tried < tries.Length) {
            // Leave time to test the whole curve round the tube.
            if (tube != null && float.IsFinite(bestCost) && spent + Queries >= Patience) break;
            if (Queries >= queries) {
                spent += Queries;
                return false;
            }
            int place = Order[nth];
            var move = Candidate();
            // A palm can cross a whole tube between a place and its halfway check.
            float apart = 0, depth = 0;
            var pose = Along(frame, from, to, move, places[place], other);
            foreach (int next in (ReadOnlySpan<int>)[place - 1, place + 1]) {
                if (!Done(next)) continue;
                apart = MathF.Max(apart, Apart * Length(move - moved[next]));
                depth = MathF.Max(depth, Rush * (Vector3.Distance(pose.ElbowAt, elbows[next]) - Hurry));
                depth = MathF.Max(depth, Whip * (ArmEase.About(pose.Hand * Quaternion.Conjugate(hands[next])).Length() / ArmRig.Degree - Whirl));
            }
            if (depth + apart < bestScore) depth = MathF.Max(depth, Depth(frame, pose, bestScore - apart, body, own, tube));
            foreach (int next in (ReadOnlySpan<int>)[place - 1, place + 1]) {
                if (!Done(next) || !(depth + apart < bestScore)) continue;
                var between = Along(frame, from, to, (move + moved[next]) / 2, (places[place] + places[next]) / 2, other);
                depth = MathF.Max(depth, Depth(frame, between, bestScore - apart, body, own, tube));
                if (tube != null) {
                    for (float u = .25f; u < 1 && depth + apart < bestScore; u += .5f) {
                        var p = Along(frame, from, to, Vector4.Lerp(move, moved[next], u), float.Lerp(places[place], places[next], u), other);
                        depth = MathF.Max(depth, InTube(frame, p, tube) - tubeDepth);
                    }
                }
            }
            if (depth + apart < bestScore)
                (bestScore, bestDepth, bestMove, bestElbow, bestHand) = (depth + apart, depth, move, pose.ElbowAt, pose.Hand);
            // Clear: done here. Otherwise once round in every direction, then on from the best, in smaller steps when nothing was better.
            bool clear = bestDepth <= 0;
            if (!clear && ++candidate < 10) continue;
            if (!clear && ++round < Rounds) {
                if (bestMove == centre && round > 1) step /= 2;
                (centre, candidate) = (bestMove, 2);
                continue;
            }
            (moved[place], elbows[place], hands[place]) = (bestMove, bestElbow, bestHand);
            done |= 1 << place;
            excess = MathF.Max(excess, bestDepth);
            if (++nth < Order.Length && excess < bestCost) {
                Start();
                continue;
            }
            if (nth == Order.Length) Finish(frame, from, to);
            if (Excess <= Enough && Seconds <= Long || spent + Queries > Patience) break;
            tried++;
            Begin();
        }
        if (tube != null && !Around(frame, from, to, body, own, tube, queries)) return false;
        return Done(frame, from, to);
    }

    // Two neighbours can both be clear, one on either side of the tube. Measure the curve between them too.
    void CheckTube(in ArmFrame frame, in ArmPose from, in ArmPose to, GraspTube tube) {
        tubeExcess = 0;
        for (int i = 1; i < Steps; i++) {
            float t = (float)i / Steps;
            var pose = Along(frame, from, to, Moved(bestMoved, t), t, bestOther);
            Excess = MathF.Max(Excess, (ArmLimits.Keep(pose.Angles).Most - joints) * Past);
            float depth = InTube(frame, pose, tube) - tubeDepth;
            if (depth > tubeExcess) (tubeExcess, crossing) = (depth, t);
        }
    }

    // Move a whole stretch together and test the curve as it will be drawn. Try the shorter detours first.
    bool Around(in ArmFrame frame, in ArmPose from, in ArmPose to, IBodyClearance body, ReadOnlySpan<Part> own, GraspTube tube, int queries) {
        const float spare = .004f;
        if (detour < 0) {
            CheckTube(frame, from, to, tube);
            if (tubeExcess > spare) detour = 1;
            else {
                if (Excess <= spare) return true;
                // A joint near its limit can have outweighed a cut through the body. Check that way too.
                bestMoved.CopyTo(moved, 0);
                (detour, checkedThrough) = (0, 2);
            }
        }
        var along = Vector3.Transform(tube.At(.5f).Way, Quaternion.Conjugate(frame.Turn));
        ReadOnlySpan<Vector4> directions = [new(along, 0), Vector4.UnitZ, Vector4.UnitY, -Vector4.UnitY, Vector4.UnitX, -Vector4.UnitX, -Vector4.UnitZ,
            Vector4.UnitW / Lever, -Vector4.UnitW / Lever];
        const int sizes = 4;
        int triedHere = 0, usual = directions.Length * sizes;
        while (detour <= usual + (tubeExcess > spare ? sizes : 0)) {
            if (Queries >= queries || ++triedHere > directions.Length) return false;
            if (checkedThrough == 0) {
                int n = detour - 1;
                Vector4 by;
                if (n < usual) by = directions[n % directions.Length] * (.05f * (1 + n / directions.Length));
                else {
                    // Across a slanting tube, moving the wrist along an axis may only move the crossing.
                    var hit = Along(frame, from, to, Moved(bestMoved, crossing), crossing, bestOther);
                    var away = tube.Away(frame.ToWorld(hit.WristAt));
                    if (away.LengthSquared() < 1e-12f) break;
                    var radial = Vector3.Transform(Vector3.Normalize(away), Quaternion.Conjugate(frame.Turn));
                    by = new Vector4(radial, 0) * (.05f * (1 + n - usual));
                }
                for (int i = 1; i < places.Length - 1; i++)
                    moved[i] = bestMoved[i] + by * Smooth(1 - MathF.Abs(places[i] - crossing) / .35f);
                detourDepth = 0;
                for (int i = 1; i < Steps; i++) {
                    float t = (float)i / Steps;
                    var pose = Along(frame, from, to, Moved(moved, t), t, bestOther);
                    float depth = InTube(frame, pose, tube) - tubeDepth;
                    detourDepth = MathF.Max(detourDepth, MathF.Max(depth, (ArmLimits.Keep(pose.Angles).Most - joints) * Past));
                    if (depth > spare || detourDepth > MathF.Max(Excess, Enough)) break;
                    if (i == Steps - 1) checkedThrough = 2;
                }
            }
            while (checkedThrough > 0) {
                if (Queries >= queries) return false;
                float t = (float)checkedThrough / Steps, depth = 0;
                var pose = Along(frame, from, to, Moved(moved, t), t, bestOther);
                for (int limb = 0; limb < Limbs && depth <= spare; limb++) depth = MathF.Max(depth, -Room(frame, pose, limb, body, own) - deep[limb]);
                if (depth > spare) {
                    if (detour == 0) crossing = t;
                    break;
                }
                detourDepth = MathF.Max(detourDepth, depth);
                if ((checkedThrough += 2) < Steps) continue;
                if (detour == 0) return true;
                moved.CopyTo(bestMoved, 0);
                tubeExcess = 0;
                Excess = detourDepth;
                return true;
            }
            checkedThrough = 0;
            detour++;
        }
        return true;
    }

    /// <summary>Give the search up and take the best there is.</summary>
    public void Take(in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to) {
        if (Found || !seeking || !frame.IsValid || !to.Reaches) return;
        var from = ArmPose.Of(rig, frame, model, modelToWorld);
        Lay(frame, from, to);
        if (bestCost == float.PositiveInfinity) Finish(frame, from, to);
        if (pendingTube != null && detour < 0) CheckTube(frame, from, to, pendingTube);
        Done(frame, from, to);
    }

    // A whole way: the best so far, or not. One that takes longer may be a little less deep in the body and still be no better.
    void Finish(in ArmFrame frame, in ArmPose from, in ArmPose to) {
        if (!grasp) Smooth(moved);
        float takes = Time(frame, from, to, moved, other), cost = excess + Slow * takes;
        if (cost >= bestCost) return;
        (bestCost, Excess, Seconds, bestOther) = (cost, excess, takes, other);
        moved.CopyTo(bestMoved, 0);
    }

    bool Done(in ArmFrame frame, in ArmPose from, in ArmPose to) {
        seeking = false;
        if (pendingTube != null) {
            // Count a crossing even when no detour worked or Take cut the search short.
            Excess = MathF.Max(Excess, tubeExcess);
            pendingTube = null;
        }
        Seconds = Time(frame, from, to, bestMoved, bestOther);
        (told, pace) = (float.NaN, 0);
        return Found = timed = true;
    }

    // The places as they were found lie to and fro, and an arm that goes by every one of them jerks: a centimetre deeper is the better way.
    static void Smooth(Vector4[] moved) {
        for (int n = 0; n < 2; n++) {
            var last = moved[0];
            for (int i = 1; i < places.Length - 1; i++) {
                var now = moved[i];
                float before = places[i] - places[i - 1], after = places[i + 1] - places[i];
                moved[i] = now / 2 + (last * after + moved[i + 1] * before) / (2 * (before + after));
                last = now;
            }
        }
    }

    // When it gets to each step along the way: as fast as it can with neither elbow, wrist nor fingertips pushed harder than Push, which has
    // it slow down where the way bends or the elbow swings round.
    float Time(in ArmFrame frame, in ArmPose from, in ArmPose to, Vector4[] moved, bool other, Span<float> travel = default) {
        int points = grasp || !travel.IsEmpty ? 3 + ArmRig.Fingers : 3;
        Span<Vector3> at = stackalloc Vector3[points * (Steps + 1)];
        Span<float> bendSpeed = stackalloc float[Steps + 1];
        Grip previous = default;
        ArmPose lastArm = default;
        for (int i = 0; i <= Steps; i++) {
            float t = (float)i / Steps;
            var pose = Along(frame, from, to, Moved(moved, t), t, other);
            if (sliding && !travel.IsEmpty) {
                if (i > 0) travel[i] = ArmFlow.Step(lastArm, pose);
                lastArm = pose;
            }
            int b = points * i;
            (at[b], at[b + 1], at[b + 2]) = (pose.ElbowAt, pose.WristAt, pose.WristAt + Vector3.Transform(Vector3.UnitX, pose.Hand) * Lever);
            if (points == 3) continue;
            bendSpeed[i] = 0;
            for (int f = 0; f < ArmRig.Fingers; f++) {
                at[b + 3 + f] = ArmPose.FingerSweep(rig, frame, f, 1, pose.Grip[f], pose.WristAt, pose.Hand, pose.Opposed).B;
                if (i > 0) bendSpeed[i] = MathF.Max(bendSpeed[i], Vector2.Distance(previous[f], pose.Grip[f]));
            }
            previous = pose.Grip;
        }
        // No faster than the bend there lets it.
        for (int i = 1; i < Steps; i++) {
            float bend = 1e-6f, wide = 1e-6f, farthest = 0;
            for (int p = 0; p < points; p++) {
                int b = points * i + p;
                float step = Vector3.Distance(at[b + points], at[b - points]) / 2;
                // Point two stands for the hand's turn. For the speed limit we have the actual tips.
                if (!sliding && !travel.IsEmpty && p != 2) farthest = MathF.Max(farthest, step);
                if (!grasp && p >= 3) continue;
                bend = MathF.Max(bend, (at[b + points] - 2 * at[b] + at[b - points]).Length());
                wide = MathF.Max(wide, step);
            }
            // A kink is over within a frame: there it's the speed that may only change by so much.
            (most[i], push[i]) = (MathF.Min(Push / bend, Push * Push * Frame * Frame / (bend * bend)), Push / wide);
            if (grasp) {
                // Leave room for what hangs on the arm. Don't make the fingers close faster than the flow lets them.
                float hangs = .12f * (Hanging((i + 1f) / Steps) - Hanging((i - 1f) / Steps)) / 2;
                float limit = MathF.Min(1.9f / (wide + hangs), 800 / MathF.Max(bendSpeed[i], bendSpeed[i + 1]));
                most[i] = MathF.Min(most[i], limit * limit);
            }
            if (!sliding && !travel.IsEmpty) travel[i] = farthest;
        }
        (most[0], most[Steps], push[0], push[Steps]) = (most[1], most[Steps - 1], push[1], push[Steps - 1]);
        // From and to a stand.
        Span<float> fast = stackalloc float[Steps + 1];
        most.CopyTo(fast);
        Stop(fast, false);
        Stop(fast, true);
        // At an even pace: slower for a while around a bend, not just in it.
        Span<float> least = stackalloc float[Steps + 1];
        for (int i = 0; i <= Steps; i++) {
            least[i] = float.PositiveInfinity;
            for (int k = Math.Max(1, i - Even); k <= Math.Min(Steps - 1, i + Even); k++) least[i] = MathF.Min(least[i], MathF.Sqrt(fast[k]));
        }
        for (int i = 1; i < Steps; i++) {
            float even = 0;
            int first = Math.Max(0, i - Even), last = Math.Min(Steps, i + Even);
            for (int k = first; k <= last; k++) even += least[k] / (last - first + 1);
            fast[i] = MathF.Min(fast[i], even * even);
        }
        when[0] = 0;
        for (int i = 1; i <= Steps; i++) when[i] = when[i - 1] + 2 / MathF.Max(MathF.Sqrt(fast[i]) + MathF.Sqrt(fast[i - 1]), 1e-3f);
        float takes = when[Steps];
        for (int i = 1; i <= Steps; i++) when[i] /= takes;
        return takes;
    }

    // So fast at most that it can still stop at that end.
    void Stop(Span<float> fast, bool there) {
        if (there) {
            fast[Steps] = 0;
            for (int i = Steps - 1; i >= 0; i--) fast[i] = MathF.Min(fast[i], fast[i + 1] + 2 * MathF.Min(push[i], push[i + 1]));
        } else {
            fast[0] = 0;
            for (int i = 1; i <= Steps; i++) fast[i] = MathF.Min(fast[i], fast[i - 1] + 2 * MathF.Min(push[i], push[i - 1]));
        }
    }

    /// <summary>
    /// How far along the way a hand is a frame later: as fast as it can go where the way's two ends are now, from the speed it has. Turned round on
    /// its way, or called to a stand, it slows down first. For <see cref="Write"/>.
    /// </summary>
    /// <param name="share">What the last call gave. Any other: it stands there.</param>
    /// <param name="toward">1 to the held arm, -1 back, 0 to a stand.</param>
    /// <param name="shortest">Seconds the whole way takes at least, and at most: quicker than <see cref="Seconds"/> it is pushed harder.</param>
    /// <param name="hurry">How many times harder than usual it may be pushed: for a hand somebody waits for.</param>
    public float Go(float share, int toward, float seconds, in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to,
        float shortest = 0, float longest = float.PositiveInfinity, float hurry = 1) =>
        Go(share, toward, seconds, frame, model, modelToWorld, to, shortest, longest, hurry, false);

    internal float Go(float share, int toward, float seconds, in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to,
        float shortest, float longest, float hurry, bool bound) {
        if (!frame.IsValid || !to.Reaches || !(seconds > 0)) return share;
        if (share != told) (reached, pace, told) = (At(share) * Steps, 0, share);
        int way = toward == 0 ? Math.Sign(pace) : toward;
        if (way == 0) return share;
        var from = ArmPose.Of(rig, frame, model, modelToWorld);
        Lay(frame, from, to);
        Span<float> travel = bound || sliding ? stackalloc float[Steps + 1] : default;
        Seconds = Time(frame, from, to, bestMoved, bestOther, travel);
        timed = true;
        Span<float> fast = stackalloc float[Steps + 1];
        most.CopyTo(fast);
        // A short deadline compresses the whole approach. Give the display the same clock, up to
        // twice the usual pace. A long detour must still take time.
        float normal = MathF.Sqrt(hurry), runs = Seconds / Math.Clamp(Seconds / normal, shortest, longest);
        if (toward > 0) runs = MathF.Min(runs, 2 * normal);
        playback = toward > 0 ? MathF.Max(1, runs / normal) : 1;
        float end = way > 0 ? Steps : 0, goes = pace * way / runs;
        if (bound || sliding) {
            // A faster clock than the displayed arm would cut the corner of the route we just checked.
            // Ordinary bounded clicks leave room below 2.4 m/s for the fingers coming over.
            for (int i = 1; i < Steps; i++) {
                float limit = sliding ? ArmFlow.Sliding / (MathF.Max(travel[i], travel[i + 1]) * runs) : 2.2f / (travel[i] * runs);
                fast[i] = MathF.Min(fast[i], limit * limit);
            }
            (fast[0], fast[Steps]) = (fast[1], fast[Steps - 1]);
        }
        Stop(fast, way > 0);
        int parts = Math.Clamp((int)(seconds / .004f) + 1, 1, 32);
        float part = seconds / parts * runs;
        for (int n = 0; n < parts && reached != end; n++) {
            float hard = On(push, reached) * part, slow = hard / MathF.Min(1, runs * runs), may = MathF.Sqrt(On(fast, reached)), was = goes;
            goes = toward == 0 ? MathF.Max(MathF.Min(goes - slow, may), 0) : goes < 0 ? MathF.Min(goes + slow, 0) : goes < may ? MathF.Min(goes + hard, may) : MathF.Max(goes - 2 * hard, may);
            float next = reached + (was + goes) / 2 * part * way;
            // At its end, or thrown back to the other one.
            if (way > 0 ? next >= Steps : next <= 0) (next, goes) = (end, 0);
            else if (next <= 0 || next >= Steps) (next, goes) = (Steps - end, 0);
            reached = next;
        }
        pace = goes * way * runs;
        Pushing = Pushed * MathF.Max(1, runs * runs);
        return told = On(when, reached);

        static float On(ReadOnlySpan<float> of, float at) {
            int i = Math.Min((int)at, Steps - 1);
            return of[i] + (of[i + 1] - of[i]) * (at - i);
        }
    }

    /// <summary>Where on the way the arm is after a share of its time.</summary>
    public float At(float share) {
        if (!timed || !(share > 0 && share < 1)) return Smooth(share);
        int i = Array.BinarySearch(when, share);
        if (i >= 0) return (float)i / Steps;
        i = ~i;
        return (i - 1 + (share - when[i - 1]) / (when[i] - when[i - 1])) / Steps;
    }

    // An order from its first place. Both ends stay where they are.
    void Begin() {
        if (tried == tries.Length) return;
        other = tries[tried].Other;
        Array.Clear(moved);
        (nth, excess, done) = (0, 0, 1 | 1 << places.Length - 1);
        Start();
    }

    void Start() {
        (round, candidate, step) = (0, 0, Step);
        (bestScore, bestDepth) = (float.PositiveInfinity, float.PositiveInfinity);
        // Less and less of it toward the end this order goes to, where the way isn't moved.
        int place = Order[nth], order = tries[tried].Order;
        centre = bestMove = moved[Outer] * (order == 0 ? 1 : order == 1 ? places[place] / places[Outer] : (1 - places[place]) / (1 - places[Outer]));
    }

    // The neighbour done last.
    int Outer {
        get {
            int place = Order[nth], order = tries[tried].Order;
            return (order == 0 ? place >= places.Length / 2 : order == 1) ? place + 1 : place - 1;
        }
    }

    int[] Order => orders[tries[tried].Order];

    int done;
    bool Done(int place) => (done & 1 << place) != 0;

    // Where the neighbour went, not moved at all, then each way.
    Vector4 Candidate() => candidate switch {
        0 => centre,
        1 => default,
        2 => centre + new Vector4(0, 0, 0, step / Lever),
        3 => centre - new Vector4(0, 0, 0, step / Lever),
        4 => centre + new Vector4(0, 0, step, 0),
        5 => centre + new Vector4(rig.Out * step, 0, 0, 0),
        6 => centre + new Vector4(0, step, 0, 0),
        7 => centre - new Vector4(0, step, 0, 0),
        8 => centre - new Vector4(rig.Out * step, 0, 0, 0),
        _ => centre - new Vector4(0, 0, step, 0)
    };

    static float Length(Vector4 v) => (v with { W = v.W * Lever }).Length();

    // How much deeper in the body than allowed an arm on the way is, no further than it matters.
    float Depth(in ArmFrame frame, in ArmPose pose, float most, IBodyClearance body, ReadOnlySpan<Part> own, GraspTube? tube) {
        float depth = MathF.Max(0, (ArmLimits.Keep(pose.Angles).Most - joints) * Past);
        if (tube != null) depth = MathF.Max(depth, InTube(frame, pose, tube) - tubeDepth);
        for (int i = 0; i < Limbs && depth < most; i++) depth = MathF.Max(depth, -Room(frame, pose, i, body, own) - deep[i]);
        return depth;
    }

    float InTube(in ArmFrame frame, in ArmPose pose, GraspTube tube) {
        float depth = 0;
        for (int p = 0; p < ArmRig.PalmLimbs; p++)
            depth = MathF.Max(depth, -tube.Gap(ArmPose.PalmSweep(rig, frame, p, pose.WristAt, pose.Hand)));
        return depth;
    }

    // How far the way is moved at a time, a smooth line through its places.
    static Vector4 Moved(Vector4[] moved, float t) {
        int i = 0;
        while (i < places.Length - 2 && t > places[i + 1]) i++;
        float wide = places[i + 1] - places[i], u = Math.Clamp((t - places[i]) / wide, 0, 1);
        var (a, b) = (Slope(i) * wide, Slope(i + 1) * wide);
        float v = 1 - u;
        return moved[i] * (v * v * (1 + 2 * u)) + a * (u * v * v) + moved[i + 1] * (u * u * (3 - 2 * u)) - b * (u * u * v);

        Vector4 Slope(int k) => k == 0 || k == places.Length - 1 ? default : (moved[k + 1] - moved[k - 1]) / (places[k + 1] - places[k - 1]);
    }

    // The middle finger and the thumb first. A grasp checks the other fingers as well as they open.
    static (Sweep Sweep, float Press) Limb(ArmRig rig, in ArmFrame frame, in ArmPose p, int limb) {
        ReadOnlySpan<int> more = [1, 5, 7, 0, 2, 4, 6, 8];
        int part = limb < 8 ? 0 : more[limb - 8];
        return limb switch {
            0 => (ArmPose.PalmSweep(rig, frame, 0, p.WristAt, p.Hand), ArmSolver.PalmPress + PalmSoft),
            1 => (ArmPose.PalmSweep(rig, frame, 2, p.WristAt, p.Hand), ArmSolver.PalmPress + PalmSoft),
            2 => (p.ForeSweep(rig, frame), ArmSolver.ForePress + Soft),
            3 => (ArmPose.FingerSweep(rig, frame, 1, 1, p.Grip[1], p.WristAt, p.Hand), ArmSolver.HandPress + PalmSoft),
            4 => (p.UpperSweep(rig, frame), ArmSolver.UpperPress + Soft),
            5 => (p.WristSweep(rig, frame), ArmSolver.WristPress + Soft),
            6 => (ArmPose.PalmSweep(rig, frame, 1, p.WristAt, p.Hand), ArmSolver.PalmPress + PalmSoft),
            7 => (ArmPose.FingerSweep(rig, frame, 4, 1, p.Grip[4], p.WristAt, p.Hand, p.Opposed), ArmSolver.HandPress + PalmSoft),
            _ => (ArmPose.FingerSweep(rig, frame, part / 2, part % 2, p.Grip[part / 2], p.WristAt, p.Hand, p.Opposed), 0)
        };
    }

    internal static bool ClearGrasp(ArmRig rig, in ArmFrame frame, in ArmPose pose, IBodyClearance body, ReadOnlySpan<Part> own) {
        for (int i = 0; i < AllLimbs; i++) {
            var c = body.Query(Limb(rig, frame, pose, i).Sweep, own, .1f);
            if (!(c.Quality == Quality.ProvenClear && c.Gap - c.Error >= -.004f)) return false;
        }
        return true;
    }

    float Room(in ArmFrame frame, in ArmPose p, int limb, IBodyClearance body, ReadOnlySpan<Part> own, bool end = false) {
        Queries++;
        var (sweep, press) = Limb(rig, frame, p, limb);
        var c = body.Query(sweep, own, .1f);
        float room = c.Gap - c.Error + (grasp ? .002f : press);
        // A missing measurement penalizes the path but never grants extra depth from either end.
        if (c.Quality is Quality.Unknown or Quality.Unavailable || !float.IsFinite(room))
            return end ? 0 : -deep[limb] - .1f;
        return room;
    }

    // Carried along step by step and not from either end at once, which has no answer where the arm points the other way than there.
    void Lay(in ArmFrame frame, in ArmPose from, in ArmPose to) {
        (leaves, around) = (On(leaves, Round(from.WristAt).Z), On(around, Round(to.WristAt).Z));
        passed = Raw(from, to, passes);
        for (int i = 0; i <= Steps; i++) {
            float t = (float)i / Steps;
            lines[i] = Vector3.Normalize(Wrist(from, to, t) - Vector3.Transform(frame.Shoulder, Quaternion.Slerp(from.Collar, to.Collar, Smooth(t))));
            sides[i] = i == 0 ? ArmPose.Side(from, lines[0]) : ArmPose.Carried(sides[i - 1], lines[i - 1], lines[i]);
        }
        var end = ArmPose.Side(to, lines[Steps]);
        float now = MathF.Atan2(Vector3.Dot(lines[Steps], Vector3.Cross(sides[Steps], end)), Vector3.Dot(sides[Steps], end)) / ArmRig.Degree;
        if (float.IsNaN(turn)) (turn, back) = (now, now > 0 ? -360 : 360);
        turn = now + 360 * MathF.Round((turn - now) / 360);

        static float On(float was, float now) => float.IsNaN(was) ? now : now + 2 * MathF.PI * MathF.Round((was - now) / (2 * MathF.PI));
    }

    void Pass(in ArmFrame frame, in ArmPose from, in ArmPose to) {
        aside = default;
        (leaves, around) = (Round(from.WristAt).Z, Round(to.WristAt).Z);
        float most = 0, near = Vector3.Distance(from.WristAt, from.ShoulderAt), far = Vector3.Distance(to.WristAt, to.ShoulderAt);
        var shoulder = Vector3.Transform(frame.Shoulder, Quaternion.Slerp(from.Collar, to.Collar, .5f));
        for (int i = 1; i < Steps; i++) {
            float t = (float)i / Steps, lacks = MathF.Min(Clear, near + (far - near) * t) - Vector3.Distance(Raw(from, to, t), shoulder);
            if (lacks > most) (most, passes) = (lacks, t);
        }
        if (most == 0) return;
        var off = Raw(from, to, passes) - shoulder;
        var way = Vector3.Normalize(Raw(from, to, passes + .01f) - Raw(from, to, passes - .01f));
        off -= way * Vector3.Dot(off, way);
        // Rather outside and in front, where there is no body.
        var to_ = off + new Vector3(rig.Out * .5f, .3f, 1) * Clear;
        to_ = Vector3.Normalize(to_ - way * Vector3.Dot(to_, way));
        float by = Vector3.Dot(off, to_);
        aside = to_ * (MathF.Sqrt(MathF.Max(by * by + Clear * Clear - off.LengthSquared(), 0)) - by);
    }

    Vector3 Wrist(in ArmPose from, in ArmPose to, float t) {
        var at = Raw(from, to, t);
        float far = Vector3.DistanceSquared(at, passed) / (4 * Clear * Clear);
        return aside == default || far >= 1 ? at : at + aside * ((1 - far) * (1 - far) * Smooth(t / .2f) * Smooth((1 - t) / .2f));
    }

    // Round the middle of the trunk, which stands below the pivot. Off the skin first and onto it last: the round itself starts and ends at rest.
    Vector3 Raw(in ArmPose from, in ArmPose to, float t) {
        float round = Smooth(t);
        // A near change of pose already follows the same patch. Let clearance decide
        // how far the wrist must lift off it without taking the way around the torso.
        if (close) return Vector3.Lerp(from.WristAt, to.WristAt, round);
        var (a, b) = (Round(from.WristAt) with { Z = leaves }, Round(to.WristAt) with { Z = around });
        var at = Vector3.Lerp(a, b, round);
        float goes = MathF.Min(1, Vector3.Distance(from.WristAt, to.WristAt) / OffOver);
        at.X += Wide * goes * 4 * round * (1 - round);
        var (sin, cos) = MathF.SinCos(at.Z);
        float leave = 6.75f * t * (1 - t) * (1 - t), land = 6.75f * t * t * (1 - t);
        return new Vector3(rig.Out * sin * at.X, at.Y, cos * at.X) +
            (new Vector3(rig.Out * MathF.Sin(a.Z), 0, MathF.Cos(a.Z)) * leave - Vector3.Transform(rig.PalmSide, to.Hand) * land) * Off * goes;
    }

    ArmPose Along(in ArmFrame frame, in ArmPose from, in ArmPose to, Vector4 move, float t, bool otherWay) {
        float round = Smooth(t), turned = Smooth((t - .15f) / .6f);
        int i = Math.Min((int)(t * Steps), Steps - 1);
        float part = t * Steps - i;
        var line = Vector3.Normalize(Vector3.Lerp(lines[i], lines[i + 1], part));
        var side = ArmPose.Carried(sides[i], lines[i], line);
        side = Vector3.Transform(side, Quaternion.CreateFromAxisAngle(line, (otherWay ? turn + back : turn) * round * ArmRig.Degree));
        return ArmPose.Between(rig, frame, from, to, Wrist(from, to, t) + new Vector3(move.X, move.Y, move.Z), move.W, round, (line, side))
            .Wristed(rig, from, to, turned).With(Fingers(to.Grip, Smooth((t - .7f) / .3f)), to.Opposed);
    }

    // Distance from the trunk's middle, height, and the turn from the front to the arm's own side. An arm goes from its own back to the
    // far side by the front, so the turn has its seam on the far side's back.
    Vector3 Round(Vector3 p) {
        float turn = MathF.Atan2(p.X * rig.Out, p.Z);
        return new(MathF.Sqrt(p.X * p.X + p.Z * p.Z), p.Y, turn < -.75f * MathF.PI ? turn + 2 * MathF.PI : turn);
    }

    // Open on the way, closing at its end.
    static Grip Fingers(in Grip to, float share) {
        var grip = to;
        for (int i = 0; i < ArmRig.Fingers; i++) grip[i] = Vector2.Lerp(new(MathF.Min(to[i].X, 0), 0), to[i], share);
        return grip;
    }

    static float Smooth(float t) {
        t = Math.Clamp(t, 0, 1);
        return t * t * (3 - 2 * t);
    }

    ArmPose On(float at, in ArmFrame frame, in ArmPose from, in ArmPose to) {
        Lay(frame, from, to);
        return Along(frame, from, to, Moved(bestMoved, at), at, bestOther);
    }

    /// <summary>
    /// Write the arm as it is after a share of the way's time into the animated pose the frame was read from: 0 leaves it as it is, 1 is the
    /// held arm. What hangs on the arm's bones goes over from the animation's turn to its own. Before the way is found it goes the
    /// best one so far.
    /// </summary>
    /// <param name="flow">The last step, for an arm that is shown: what hangs on it goes over by the share all the same.</param>
    /// <param name="most">As in <see cref="ArmFlow.Next"/>.</param>
    /// <returns>The arm as written, for going on to another one from there. Does not reach when nothing was written.</returns>
    public ArmPose Write(float share, in ArmFrame frame, in ArmPose to, Span<Matrix4x4> model, in Matrix4x4 modelToWorld, ArmFlow? flow = null, float seconds = 0, float most = 1) {
        if (!(share > 0) || !frame.IsValid || !to.Reaches) {
            flow?.Release();
            return default;
        }
        if (share >= 1) {
            var there = flow?.Next(frame, to, seconds, most, Pushing, null, playback) ?? to;
            there.Write(rig, frame, model, modelToWorld);
            return there;
        }
        share = At(share);
        var from = ArmPose.Of(rig, frame, model, modelToWorld);
        Keep(model);
        var arm = On(share, frame, from, to);
        if (flow != null) arm = flow.Next(frame, arm, seconds, most, Pushing, null, playback);
        arm.Write(rig, frame, model, modelToWorld);
        Hang(Hanging(share), model);
        return arm;
    }

    /// <summary>How far what hangs on the arm's bones has gone over at a share of the way.</summary>
    public static float Hanging(float share) => Smooth(share / .6f);

    /// <summary>Remembers the animated pose, for <see cref="Hang"/> after an arm was written into it by other means.</summary>
    public void Keep(ReadOnlySpan<Matrix4x4> model) => model.CopyTo(was);

    /// <summary>Takes what hangs on the written arm's bones, fingers and helpers, back to how the animation has it there: 0 all the way, 1 not at all.</summary>
    public void Hang(float over, Span<Matrix4x4> model) {
        model.CopyTo(meant);
        foreach (int b in hanging) {
            int parent = rig.Body.Bones[b].Parent;
            var (at, turn) = Against(was[parent], was[b]);
            var (toAt, toTurn) = Against(meant[parent], meant[b]);
            var up = ArmRig.Turn(model[parent]);
            var now = Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(up * Quaternion.Slerp(turn, toTurn, over)));
            now.Translation = model[parent].Translation + Vector3.Transform(Vector3.Lerp(at, toAt, over), up);
            model[b] = Matrix4x4.CreateScale(new Vector3(was[b].M11, was[b].M12, was[b].M13).Length(), new Vector3(was[b].M21, was[b].M22, was[b].M23).Length(),
                new Vector3(was[b].M31, was[b].M32, was[b].M33).Length()) * now;
        }

        static (Vector3 At, Quaternion Turn) Against(in Matrix4x4 parent, in Matrix4x4 bone) {
            var back = Quaternion.Conjugate(ArmRig.Turn(parent));
            return (Vector3.Transform(bone.Translation - parent.Translation, back), back * ArmRig.Turn(bone));
        }
    }
}

public readonly partial struct ArmPose {
    /// <summary>The arm as a pose has it, the one the frame was read from. Its fingers count as flat.</summary>
    internal static ArmPose Of(ArmRig rig, in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld) {
        var back = Quaternion.Conjugate(frame.Turn) * ArmRig.Turn(modelToWorld);
        var collar = Quaternion.Normalize(back * ArmRig.Turn(model[rig.Collar]));
        var upper = Quaternion.Normalize(back * ArmRig.Turn(model[rig.Upper]));
        var fore = Quaternion.Normalize(back * ArmRig.Turn(model[rig.Fore]));
        var hand = Quaternion.Normalize(back * ArmRig.Turn(model[rig.Hand]));
        return new(default, Read(rig, upper, fore, hand), Vector3.Transform(frame.Shoulder, collar),
            frame.ToBody(Vector3.Transform(model[rig.Fore].Translation, modelToWorld)), frame.ToBody(Vector3.Transform(model[rig.Hand].Translation, modelToWorld)),
            collar, upper, fore, hand);
    }

    /// <summary>An arm between two, its wrist at a given place and its hand turned as the first one's.</summary>
    /// <param name="aside">How far the elbow stands off its side, radians.</param>
    /// <param name="side">The side the elbow is on, for a wrist in a direction near by. None: the first arm's.</param>
    /// <param name="flatter">Than the two are, for a wrist as <see cref="Loose"/> has it. None: it is given as it is.</param>
    internal static ArmPose Between(ArmRig rig, in ArmFrame frame, in ArmPose from, in ArmPose to, Vector3 wrist, float aside, float share, (Vector3 Line, Vector3 Side)? side = null, float? flatter = null) {
        var collar = Quaternion.Slerp(from.Collar, to.Collar, share);
        var shoulder = Vector3.Transform(frame.Shoulder, collar);
        var line = wrist - shoulder;
        // No closer to the shoulder than an elbow bends, about 150 degrees, unless one of the two is: past it the elbow whips round. Nor
        // all at once: from Soon away on it comes closer by less and less.
        const float Soon = .02f;
        float close = MathF.Sqrt(frame.Upper * frame.Upper + frame.Fore * frame.Fore - 1.73f * frame.Upper * frame.Fore), off = line.Length();
        close = MathF.Min(close, MathF.Min(Vector3.Distance(from.WristAt, from.ShoulderAt), Vector3.Distance(to.WristAt, to.ShoulderAt)) - Soon);
        if (off < close + Soon) off = off < close - Soon ? close : close + (off - close + Soon) * (off - close + Soon) / (4 * Soon);
        // Nor straight all at once, where a millimetre more or less moves the elbow by a centimetre: the last Slack it stretches by less and
        // less. How far it would be out without that goes over from the one arm's to the other's, so either is met as it is.
        float most = frame.Upper + frame.Fore - Hair;
        var (a, b) = (from.Eager(frame), to.Eager(frame));
        if (flatter == null) off += a.Out + (b.Out - a.Out) * share;
        if (off > most - Slack) {
            float left = MathF.Max(0, (most + 3 * Slack - off) / (4 * Slack)), near = MathF.Min(1, (1 - left) / (1 - MathF.Sqrt(MathF.Sqrt(Taut / Slack))));
            float high = High(Slack * left * left * left * left) * (1 - Math.Clamp(a.Flat + (b.Flat - a.Flat) * share + (flatter ?? 0), 0, 1) * near * near * (3 - 2 * near));
            off = most - high * (high + 2 * MathF.Sqrt(Hair));
        }
        float far = Math.Clamp(off, MathF.Abs(frame.Upper - frame.Fore) + 1e-3f, most);
        var way = Vector3.Normalize(line);
        wrist = shoulder + way * far;

        var pole = side is { } given ? Carried(given.Side, given.Line, way) : Side(from, way);
        pole = Vector3.Transform(pole, Quaternion.CreateFromAxisAngle(way, aside));
        float cos = Math.Clamp((frame.Upper * frame.Upper + far * far - frame.Fore * frame.Fore) / (2 * frame.Upper * far), -1, 1);
        var at = shoulder + (way * cos + pole * MathF.Sqrt(1 - cos * cos)) * frame.Upper;

        // What each arm's bones are turned about themselves besides the hinge goes over too: all of it at either end.
        var (upper, fore) = Hinged(shoulder, at, wrist, pole);
        var (fromUpper, fromFore) = Hinged(from.ShoulderAt, from.ElbowAt, from.WristAt, Side(from, Vector3.Normalize(from.WristAt - from.ShoulderAt)));
        var (toUpper, toFore) = Hinged(to.ShoulderAt, to.ElbowAt, to.WristAt, Side(to, Vector3.Normalize(to.WristAt - to.ShoulderAt)));
        upper = Quaternion.Normalize(upper * Quaternion.Slerp(Quaternion.Conjugate(fromUpper) * from.Upper, Quaternion.Conjugate(toUpper) * to.Upper, share));
        fore = Quaternion.Normalize(fore * Quaternion.Slerp(Quaternion.Conjugate(fromFore) * from.Fore, Quaternion.Conjugate(toFore) * to.Fore, share));
        return new(to.Setting, Read(rig, upper, fore, from.Hand), shoulder, at, wrist, collar, upper, fore, from.Hand);
    }

    const float Slack = .04f; // metres short of straight from which an arm stretches by less than it is asked to
    const float Taut = .002f; // and from which it counts as no straighter
    const float Hair = 1e-4f; // what is left of that at most

    // How much further out than it is the wrist would be if the arm stretched evenly all the way. Up to Taut only: on from there half a tenth of a millimetre would
    // be three centimetres, and an arm on its way to one that breathes would jump with it. How much flatter than there it is, 0 to 1, goes over by itself.
    (float Out, float Flat) Eager(in ArmFrame frame) {
        float most = frame.Upper + frame.Fore - Hair, reach = Vector3.Distance(WristAt, ShoulderAt), off = MathF.Max(most - reach, 0);
        return off >= Slack ? default : (most + 3 * Slack - 4 * Slack * MathF.Sqrt(MathF.Sqrt(MathF.Max(off, Taut) / Slack)) - reach, 1 - MathF.Min(High(off) / High(Taut), 1));
    }

    // How far the elbow stands off its line, but for a factor, in an arm so much short of Hair.
    static float High(float off) => MathF.Sqrt(off + Hair) - MathF.Sqrt(Hair);

    internal Vector3 Loose(in ArmFrame frame, out float flat) {
        (float by, flat) = Eager(frame);
        return WristAt + Vector3.Normalize(WristAt - ShoulderAt) * by;
    }

    // The side of one line, off it at a right angle, taken over to another.
    internal static Vector3 Carried(Vector3 side, Vector3 from, Vector3 to) {
        side = Vector3.Transform(side, Shortest(from, to));
        return Vector3.Normalize(side - to * Vector3.Dot(side, to));
    }

    // The same arm with its hand on the forearm as between two others, joint by joint: turned in space it goes past the wrist's limits
    // between two arms that are well within them.
    internal ArmPose Wristed(ArmRig rig, in ArmPose from, in ArmPose to, float share) {
        var hand = Jointed(rig, Fore, Vector3.Lerp(Wrist(rig, from.Fore, from.Hand), Wrist(rig, to.Fore, to.Hand), share));
        return new(Setting, Read(rig, Upper, Fore, hand), ShoulderAt, ElbowAt, WristAt, Collar, Upper, Fore, hand);
    }

    // Which side of the line from shoulder to wrist an arm's elbow is on, carried over to another line. A straight arm's says its hinge,
    // and so does one bent a little backward.
    internal static Vector3 Side(in ArmPose arm, Vector3 way) {
        var own = Vector3.Normalize(arm.WristAt - arm.ShoulderAt);
        var off = arm.ElbowAt - arm.ShoulderAt;
        off -= own * Vector3.Dot(off, own);
        var side = Vector3.Cross(Vector3.Transform(Vector3.UnitZ, arm.Upper), own);
        float bent = Vector3.Dot(side, off) > 0 ? Math.Clamp((off.Length() - .01f) / .02f, 0, 1) : 0;
        side = bent > 0 ? Vector3.Lerp(Vector3.Normalize(side), Vector3.Normalize(off), bent) : side;
        return Carried(side, own, way);
    }

    static (Quaternion Upper, Quaternion Fore) Hinged(Vector3 shoulder, Vector3 elbow, Vector3 wrist, Vector3 pole) {
        var hinge = Vector3.Cross(Vector3.Normalize(wrist - shoulder), pole);
        var x = Vector3.Normalize(elbow - shoulder);
        var upper = ArmRig.Axes(x, Vector3.Normalize(Vector3.Cross(hinge, x)), hinge);
        x = Vector3.Normalize(wrist - elbow);
        return (upper, ArmRig.Axes(x, Vector3.Normalize(Vector3.Cross(hinge, x)), hinge));
    }
}
