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
    // The places tested, each from where its neighbour had to go. From both ends to the middle first. Where the halves went round
    // different sides of something, they do not meet: then from one end to the other.
    static readonly float[] places = [0, .05f, .12f, .21f, .32f, .44f, .56f, .68f, .79f, .88f, .95f, 1];
    static readonly int[][] orders = [[1, 10, 2, 9, 3, 8, 4, 7, 5, 6], [10, 9, 8, 7, 6, 5, 4, 3, 2, 1], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]];
    const float Enough = .01f; // metres deeper than allowed that are not worth another order
    const int Patience = 1200;  // queries after which no other order is begun
    const int Rounds = 5;
    const float Step = .04f, Lever = .15f; // metres a place is moved at first, and the elbow's turn in metres for a radian
    const float Apart = .02f;     // what a metre between neighbours counts against a metre in the body
    const float JointsMost = 1.1f; // of the wider limits, unless the animation is past that itself
    const float Hurry = .15f;      // metres the elbow may go from one place to the next. A metre more counts as Rush metres in the body.
    const float Rush = .2f;
    internal const float Soft = .009f; // metres the arm may press in further on its way than one that is held clear

    readonly ArmRig rig;
    readonly Matrix4x4[] was, meant;
    readonly int[] hanging; // what hangs on the arm's four bones, parents first
    readonly float[] deep = new float[Limbs];
    const int Limbs = 8;
    // How far each place is moved: the wrist in metres, and the elbow about the arm.
    readonly Vector4[] moved = new Vector4[places.Length], bestMoved = new Vector4[places.Length];
    // How far the elbow has turned about the arm there, in degrees that go on past half a turn, and where it is. Near half a turn both
    // ways round would do: what is written has to go the one that was tested.
    readonly float[] turns = new float[places.Length], bestTurns = new float[places.Length];
    readonly Vector3[] elbows = new Vector3[places.Length];
    Vector4 centre, bestMove;
    float bestTurn;
    Vector3 bestElbow;
    int tried, nth, round, candidate, spent;
    float excess;
    float step, bestScore, bestDepth, joints;
    bool seeking;
    Quaternion handTurn; // which way round the hand turns

    /// <summary>A way is there. <see cref="Write"/> goes along it.</summary>
    public bool Found { get; private set; }
    /// <summary>How much deeper than allowed the arm goes on it, metres, or what its elbow's haste counts. Zero unless no good way was found.</summary>
    public float Excess { get; private set; }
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
        Found = seeking = false;
        handTurn = default;
    }

    /// <summary>The same way with no body to keep out of but one's own trunk, which it goes round by the front. For an arm that was told.</summary>
    public bool Find(in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to) =>
        Find(frame, model, modelToWorld, to, Nobody.There, default);

    /// <summary>Look for the way, over as many calls as it takes. Once found it stays until <see cref="Release"/>.</summary>
    /// <param name="model">The animated pose the frame was read from.</param>
    /// <param name="to">The arm to go to, made for this frame.</param>
    /// <param name="queries">About how many body queries this call may make.</param>
    /// <returns><see cref="Found"/></returns>
    public bool Find(in ArmFrame frame, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld, in ArmPose to, IBodyClearance body, ReadOnlySpan<Part> own, int queries = 120) {
        Queries = 0;
        if (Found || !frame.IsValid || !to.Reaches) return Found;
        var from = ArmPose.Of(rig, frame, model, modelToWorld);
        if (!seeking) {
            seeking = true;
            Array.Clear(deep);
            Array.Clear(bestMoved);
            Array.Clear(bestTurns);
            Excess = float.PositiveInfinity;
            tried = spent = 0;
            (elbows[0], elbows[^1]) = (from.ElbowAt, to.ElbowAt);
            float none = 0;
            Along(frame, from, to, default, 0, ref none, ref handTurn);
            Begin();
            // As deep in the body as the arm it comes from or the one it goes to has a limb, it may be.
            joints = MathF.Max(JointsMost, ArmLimits.Keep(from.Angles).Most);
            for (int i = 0; i < Limbs; i++) deep[i] = MathF.Max(0, -MathF.Min(Room(frame, from, i, body, own), Room(frame, to, i, body, own)));
        }
        while (tried < orders.Length) {
            if (Queries >= queries) {
                spent += Queries;
                return false;
            }
            int place = orders[tried][nth];
            var move = Candidate();
            // The place itself, and halfway to each neighbour already done.
            float turn = turns[Outer], apart = 0, depth = 0;
            var pose = Along(frame, from, to, move, places[place], ref turn, ref handTurn);
            foreach (int next in (ReadOnlySpan<int>)[place - 1, place + 1]) {
                if (!Done(next)) continue;
                apart = MathF.Max(apart, Apart * Length(move - moved[next]));
                depth = MathF.Max(depth, Rush * (Vector3.Distance(pose.ElbowAt, elbows[next]) - Hurry));
                // The halves came round different sides.
                if (MathF.Abs(turn - TurnOf(next, turn)) > 180) depth = MathF.Max(depth, .1f);
            }
            if (depth + apart < bestScore) depth = MathF.Max(depth, Depth(frame, pose, bestScore - apart, body, own));
            foreach (int next in (ReadOnlySpan<int>)[place - 1, place + 1]) {
                if (!Done(next) || !(depth + apart < bestScore)) continue;
                float half = (turn + TurnOf(next, turn)) / 2;
                var between = Along(frame, from, to, (move + moved[next]) / 2, (places[place] + places[next]) / 2, ref half, ref handTurn);
                depth = MathF.Max(depth, Depth(frame, between, bestScore - apart, body, own));
            }
            if (depth + apart < bestScore) (bestScore, bestDepth, bestMove, bestTurn, bestElbow) = (depth + apart, depth, move, turn, pose.ElbowAt);
            // Clear: done here. Otherwise once round in every direction, then on from the best, in smaller steps when nothing was better.
            bool clear = bestDepth <= 0;
            if (!clear && ++candidate < 10) continue;
            if (!clear && ++round < Rounds) {
                if (bestMove == centre && round > 1) step /= 2;
                (centre, candidate) = (bestMove, 2);
                continue;
            }
            (moved[place], turns[place], elbows[place]) = (bestMove, bestTurn, bestElbow);
            if (place == 1) turns[0] = TurnOf(0, bestTurn);
            if (place == places.Length - 2) turns[^1] = TurnOf(place + 1, bestTurn);
            done |= 1 << place;
            excess = MathF.Max(excess, bestDepth);
            if (++nth < orders[tried].Length && excess < Excess) {
                Start();
                continue;
            }
            if (excess < Excess) {
                Excess = excess;
                moved.CopyTo(bestMoved, 0);
                turns.CopyTo(bestTurns, 0);
            }
            if (Excess <= Enough || spent + Queries > Patience) break;
            tried++;
            Begin();
        }
        seeking = false;
        return Found = true;
    }

    // An order from its first place. Both ends stay where they are.
    void Begin() {
        if (tried == orders.Length) return;
        Array.Clear(moved);
        Array.Clear(turns);
        (nth, excess, done) = (0, 0, 1 | 1 << places.Length - 1);
        Start();
    }

    void Start() {
        (round, candidate, step) = (0, 0, Step);
        (bestScore, bestDepth) = (float.PositiveInfinity, float.PositiveInfinity);
        centre = bestMove = moved[Outer];
    }

    // The neighbour done last.
    int Outer {
        get {
            int place = orders[tried][nth];
            return (tried == 0 ? place >= places.Length / 2 : tried == 1) ? place + 1 : place - 1;
        }
    }

    // At either end of the way the arm is the same however often its elbow went round.
    float TurnOf(int place, float near) =>
        place == 0 || place == places.Length - 1 ? turns[place] + 360 * MathF.Round((near - turns[place]) / 360) : turns[place];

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
    float Depth(in ArmFrame frame, in ArmPose pose, float most, IBodyClearance body, ReadOnlySpan<Part> own) {
        float depth = MathF.Max(0, (ArmLimits.Keep(pose.Angles).Most - joints) * .05f);
        for (int i = 0; i < Limbs && depth < most; i++) depth = MathF.Max(depth, -Room(frame, pose, i, body, own) - deep[i]);
        return depth;
    }

    // How far the way is moved at a time, a smooth line through its places, and about how far the elbow has turned.
    Vector4 Moved(float t, out float turn) {
        var moved = bestMoved;
        int i = 0;
        while (i < places.Length - 2 && t > places[i + 1]) i++;
        float wide = places[i + 1] - places[i], u = Math.Clamp((t - places[i]) / wide, 0, 1);
        var (a, b) = (Slope(i) * wide, Slope(i + 1) * wide);
        float v = 1 - u;
        turn = bestTurns[i] * v + bestTurns[i + 1] * u;
        return moved[i] * (v * v * (1 + 2 * u)) + a * (u * v * v) + moved[i + 1] * (u * u * (3 - 2 * u)) - b * (u * u * v);

        Vector4 Slope(int k) => k == 0 || k == places.Length - 1 ? default : (moved[k + 1] - moved[k - 1]) / (places[k + 1] - places[k - 1]);
    }

    // The limbs that matter on the way: the arm, the palm, the middle finger and the thumb.
    float Room(in ArmFrame frame, in ArmPose p, int limb, IBodyClearance body, ReadOnlySpan<Part> own) {
        Queries++;
        var (sweep, press) = limb switch {
            0 => (ArmPose.PalmSweep(rig, frame, 0, p.WristAt, p.Hand), ArmSolver.PalmPress),
            1 => (ArmPose.PalmSweep(rig, frame, 2, p.WristAt, p.Hand), ArmSolver.PalmPress),
            2 => (p.ForeSweep(rig, frame), ArmSolver.ForePress + Soft),
            3 => (ArmPose.FingerSweep(rig, frame, 1, 1, p.Grip[1], p.WristAt, p.Hand), ArmSolver.HandPress),
            4 => (p.UpperSweep(rig, frame), ArmSolver.UpperPress + Soft),
            5 => (p.WristSweep(rig, frame), ArmSolver.WristPress + Soft),
            6 => (ArmPose.PalmSweep(rig, frame, 1, p.WristAt, p.Hand), ArmSolver.PalmPress),
            _ => (ArmPose.FingerSweep(rig, frame, 4, 1, p.Grip[4], p.WristAt, p.Hand, p.Opposed), ArmSolver.HandPress)
        };
        var c = body.Query(sweep, own, .1f);
        float room = c.Gap - c.Error + press;
        return float.IsNaN(room) ? -.1f : room;
    }

    ArmPose Along(in ArmFrame frame, in ArmPose from, in ArmPose to, Vector4 move, float t, ref float elbow, ref Quaternion hand) {
        // Round the middle of the trunk, which stands below the pivot. Off the skin first and onto it last: the round itself starts and
        // ends at rest, and so does the hand's turn.
        float round = Smooth(t), turn = Smooth((t - .15f) / .6f);
        var (a, b) = (Round(from.WristAt), Round(to.WristAt));
        var at = Vector3.Lerp(a, b, round);
        at.X += Wide * 4 * round * (1 - round);
        var (sin, cos) = MathF.SinCos(at.Z);
        float leave = 6.75f * t * (1 - t) * (1 - t), land = 6.75f * t * t * (1 - t);
        var wrist = new Vector3(rig.Out * sin * at.X, at.Y, cos * at.X) +
            (new Vector3(rig.Out * MathF.Sin(a.Z), 0, MathF.Cos(a.Z)) * leave - Vector3.Transform(rig.PalmSide, to.Hand) * land) * Off + new Vector3(move.X, move.Y, move.Z);
        return ArmPose.Between(rig, frame, from, to, wrist, move.W, round, turn, ref elbow, ref hand).With(Fingers(to.Grip, Smooth((t - .7f) / .3f)), to.Opposed);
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

    /// <summary>
    /// Write the arm a share of the way along into the animated pose the frame was read from: 0 leaves it as it is, 1 is the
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
            var there = flow?.Next(frame, to, seconds, most) ?? to;
            there.Write(rig, frame, model, modelToWorld);
            return there;
        }
        var from = ArmPose.Of(rig, frame, model, modelToWorld);
        Keep(model);
        var move = Moved(share, out float elbow);
        var arm = Along(frame, from, to, move, share, ref elbow, ref handTurn);
        if (flow != null) arm = flow.Next(frame, arm, seconds, most);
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

    /// <summary>An arm between two, its wrist at a given place.</summary>
    /// <param name="aside">How far the elbow stands off its way from one to the other, radians.</param>
    /// <param name="elbow">How far the elbow turns about the arm from one to the other, degrees, as last time.</param>
    /// <param name="turned">The hand's turn from one to the other, as last time: it keeps to its way round.</param>
    internal static ArmPose Between(ArmRig rig, in ArmFrame frame, in ArmPose from, in ArmPose to, Vector3 wrist, float aside, float share, float handShare, ref float elbow, ref Quaternion turned) {
        var collar = Quaternion.Slerp(from.Collar, to.Collar, share);
        var shoulder = Vector3.Transform(frame.Shoulder, collar);
        var line = wrist - shoulder;
        // No closer to the shoulder than an elbow bends, about 150 degrees, unless one of the two is: past it the elbow whips round.
        float close = MathF.Sqrt(frame.Upper * frame.Upper + frame.Fore * frame.Fore - 1.73f * frame.Upper * frame.Fore);
        close = MathF.Min(close, MathF.Min(Vector3.Distance(from.WristAt, from.ShoulderAt), Vector3.Distance(to.WristAt, to.ShoulderAt)));
        float far = Math.Clamp(line.Length(), MathF.Max(close, MathF.Abs(frame.Upper - frame.Fore) + 1e-3f), frame.Upper + frame.Fore - 1e-4f);
        var way = Vector3.Normalize(line);
        wrist = shoulder + way * far;

        var (a, b) = (Side(from, way), Side(to, way));
        float turn = MathF.Atan2(Vector3.Dot(way, Vector3.Cross(a, b)), Vector3.Dot(a, b)) / ArmRig.Degree;
        elbow = turn + 360 * MathF.Round((elbow - turn) / 360);
        var pole = Vector3.Transform(a, Quaternion.CreateFromAxisAngle(way, elbow * share * ArmRig.Degree + aside));
        float cos = Math.Clamp((frame.Upper * frame.Upper + far * far - frame.Fore * frame.Fore) / (2 * frame.Upper * far), -1, 1);
        var at = shoulder + (way * cos + pole * MathF.Sqrt(1 - cos * cos)) * frame.Upper;

        // What each arm's bones are turned about themselves besides the hinge goes over too: all of it at either end.
        var (upper, fore) = Hinged(shoulder, at, wrist, pole);
        var (fromUpper, fromFore) = Hinged(from.ShoulderAt, from.ElbowAt, from.WristAt, Side(from, Vector3.Normalize(from.WristAt - from.ShoulderAt)));
        var (toUpper, toFore) = Hinged(to.ShoulderAt, to.ElbowAt, to.WristAt, Side(to, Vector3.Normalize(to.WristAt - to.ShoulderAt)));
        upper = Quaternion.Normalize(upper * Quaternion.Slerp(Quaternion.Conjugate(fromUpper) * from.Upper, Quaternion.Conjugate(toUpper) * to.Upper, share));
        fore = Quaternion.Normalize(fore * Quaternion.Slerp(Quaternion.Conjugate(fromFore) * from.Fore, Quaternion.Conjugate(toFore) * to.Fore, share));
        var by = Quaternion.Conjugate(from.Hand) * to.Hand;
        turned = turned.LengthSquared() < .5f ? by.W < 0 ? -by : by : Quaternion.Dot(by, turned) < 0 ? -by : by;
        var hand = Quaternion.Normalize(from.Hand * Part(turned, handShare));
        return new(to.Setting, Read(rig, upper, fore, hand), shoulder, at, wrist, collar, upper, fore, hand);

        static Quaternion Part(Quaternion q, float share) {
            var axis = new Vector3(q.X, q.Y, q.Z);
            float sin = axis.Length();
            return sin < 1e-6f ? Quaternion.Identity : Quaternion.CreateFromAxisAngle(axis / sin, 2 * MathF.Atan2(sin, q.W) * share);
        }
    }

    // Which side of the line from shoulder to wrist an arm's elbow is on, carried over to another line. A straight arm's says its hinge,
    // and so does one bent a little backward.
    static Vector3 Side(in ArmPose arm, Vector3 way) {
        var own = Vector3.Normalize(arm.WristAt - arm.ShoulderAt);
        var off = arm.ElbowAt - arm.ShoulderAt;
        off -= own * Vector3.Dot(off, own);
        var side = Vector3.Cross(Vector3.Transform(Vector3.UnitZ, arm.Upper), own);
        float bent = Vector3.Dot(side, off) > 0 ? Math.Clamp((off.Length() - .01f) / .02f, 0, 1) : 0;
        side = bent > 0 ? Vector3.Lerp(Vector3.Normalize(side), Vector3.Normalize(off), bent) : side;
        side = Vector3.Transform(side, Shortest(own, way));
        return Vector3.Normalize(side - way * Vector3.Dot(side, way));
    }

    static (Quaternion Upper, Quaternion Fore) Hinged(Vector3 shoulder, Vector3 elbow, Vector3 wrist, Vector3 pole) {
        var hinge = Vector3.Cross(Vector3.Normalize(wrist - shoulder), pole);
        var x = Vector3.Normalize(elbow - shoulder);
        var upper = ArmRig.Axes(x, Vector3.Normalize(Vector3.Cross(hinge, x)), hinge);
        x = Vector3.Normalize(wrist - elbow);
        return (upper, ArmRig.Axes(x, Vector3.Normalize(Vector3.Cross(hinge, x)), hinge));
    }
}
