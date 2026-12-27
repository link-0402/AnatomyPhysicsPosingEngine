using Ape.Posing;
using System.Numerics;

/// <summary>Arms with something in the hand, jumps eased over and shapes blended by their joints: against the sums written out, on arms that
/// move, at 30, 60 and 144 frames a second.</summary>
static class ArmCarryTests
{
    const float D = MathF.PI / 180;
    const int N = ArmGuide.Joints;
    static readonly Vector3 X = Vector3.UnitX, Y = Vector3.UnitY, Z = Vector3.UnitZ;
    static readonly Vector3 Shoulder = new(.1177f, 1.2934f, -.0137f);
    static readonly float[] None = new float[N];
    static readonly int[] Rates = [30, 60, 144];

    private delegate void Test(string name, bool pass, string found = "");

    public static void Run(Action<string, bool, string> check)
    {
        Test test = (name, pass, found) => check("arm carries: " + name, pass, found);
        var guide = ArmGuideDriverTests.Guide();
        Turns(guide, test);
        Holds(guide, test);
        Transfers(guide, test);
        Jumps(test);
        Shapes(test);
        Nothing(guide, test);
    }

    // ---- made up arms, hands and things held

    /// <summary>A goal in reach that wanders, the hand with it. Seeded, so every rate sees the same way.</summary>
    private sealed class Wander(int seed)
    {
        private readonly float a = seed * .7f, b = seed * 1.3f, c = seed * .37f;

        public ArmGuideGoal At(float t)
        {
            var grip = Shoulder + new Vector3(.02f + .14f * MathF.Sin(t * 1.1f + a), -.10f + .17f * MathF.Sin(t * .8f + b), .27f + .08f * MathF.Sin(t * 1.4f + c));
            var by = Quaternion.CreateFromYawPitchRoll(.7f * MathF.Sin(t * .9f + c), .5f * MathF.Sin(t * 1.2f + a), .9f * MathF.Sin(t * .6f + b));
            return new(grip, Vector3.Transform(Z, by), Vector3.Transform(-X, by));
        }
    }

    private static float Off(in ArmGuidePose a, in ArmGuidePose b) =>
        Vector3.Distance(a.Wrist, b.Wrist) + Vector3.Distance(a.Elbow, b.Elbow) + Vector3.Distance(a.Fingers, b.Fingers) + Vector3.Distance(a.Palm, b.Palm);

    private static Quaternion Frame(Vector3 fingers, Vector3 palm) => InHand.Frame(fingers, palm);

    private static float Between(Quaternion a, Quaternion b) => MotionMath.RotationVector(Quaternion.Normalize(Quaternion.Inverse(a) * b)).Length();

    // ---- the hand round what it holds

    private static void Turns(ArmGuide guide, Test test)
    {
        float worst = 0;
        int turned = 0, refits = 0;
        foreach (var rate in Rates)
            for (int seed = 0; seed < 6; seed++)
            {
                var wander = new Wander(seed);
                float was = 0, now = 0, wasFit = 0, nowFit = 0;
                var seedArm = new float[N];
                guide.Fit(wander.At(0), None, 0, false, MathF.PI, seedArm);
                for (int i = 0; i < rate * 4; i++)
                {
                    var goal = wander.At(i / (float)rate);
                    var point = goal.Grip + goal.Fingers * .02f + goal.Palm * .015f;
                    var axis = Vector3.Normalize(Vector3.Cross(goal.Palm, goal.Fingers) + .2f * Y);
                    var round = i % 8 == 0 ? 12 : 0;
                    was = Written(guide, goal, point, axis, was, round > 0);
                    now = guide.EaseTurn(goal, point, axis, now, 0, new(10 * D, 1, 1, .15f), round);
                    if (now != 0) turned++;
                    worst = MathF.Max(worst, MathF.Abs(was - now));
                    if (i % 10 != 0) continue;
                    var all = i % 40 == 0;
                    wasFit = WrittenFit(guide, goal, point, axis, seedArm, all ? 0 : wasFit, all);
                    nowFit = guide.RefitTurn(goal, point, axis, all ? 0 : nowFit, seedArm, 40 * D,
                        all ? new(15 * D, 11, 12, .1f, .02f) : new(6 * D, 1, 1, .1f, .02f));
                    if (nowFit != 0) refits++;
                    worst = MathF.Max(worst, MathF.Abs(wasFit - nowFit));
                }
            }
        test("the hand turns round what it holds as written out", worst < 1e-5f && turned > 200 && refits > 40, $"{worst / D:F4} degrees, {turned} and {refits} turned");
    }

    private static ArmGuideGoal Round(in ArmGuideGoal goal, Vector3 point, Vector3 axis, float by)
    {
        var q = Quaternion.CreateFromAxisAngle(axis, by);
        return new(point + Vector3.Transform(goal.Grip - point, q), Vector3.Transform(goal.Fingers, q), Vector3.Transform(goal.Palm, q));
    }

    private static float Written(ArmGuide guide, ArmGuideGoal goal, Vector3 point, Vector3 axis, float roll, bool allRound)
    {
        float Cost(float r, float atMost = 1e30f) => guide.Estimate(Round(goal, point, axis, r), 0, atMost);
        var best = roll;
        var least = Cost(roll);
        if (allRound) for (var k = -5; k <= 6; k++) { var r = k * MathF.PI / 6; var c = Cost(r, least * .75f - 1); if (c < least * .75f - 1) { least = c; best = r; } }
        for (var way = -1; way <= 1; way += 2) { var c = Cost(best + way * 10 * D, least - .15f); if (c < least - .15f) { best += way * 10 * D; break; } }
        return best;
    }

    private static float WrittenFit(ArmGuide guide, ArmGuideGoal goal, Vector3 point, Vector3 axis, float[] seed, float now, bool all)
    {
        float Cost(float by)
        {
            var to = Round(goal, point, axis, by);
            var q = new float[N];
            if (!guide.Refit(to, seed, 40 * D, q).Found) seed.CopyTo(q, 0);
            return guide.Score(q, to).Cost + .02f * MathF.Abs(by) / D;
        }
        var best = now;
        var least = Cost(now);
        for (var k = all ? -11 : -1; k <= (all ? 12 : 1); k++)
        {
            var by = all ? k * 15 * D : now + k * 6 * D;
            var cost = Cost(by);
            if (cost < least - .1f) (least, best) = (cost, by);
        }
        return best;
    }

    // ---- one hold: brought onto a point, turned, its elbow between two, followed

    /// <summary>A point of something in the hand, by the hand's own axes.</summary>
    private readonly record struct Tip(Vector3 InHand, Vector3 Goal) : IArmMiss
    {
        public Vector3 At(in ArmGuidePose p) => p.Wrist + p.Fingers * InHand.X + p.Palm * InHand.Y + Vector3.Cross(p.Palm, p.Fingers) * InHand.Z;
        public Vector3 Miss(in ArmGuidePose p) => Goal - At(p);
    }

    private static void Holds(ArmGuide guide, Test test)
    {
        float land = 0, left = 0, plain = 0, turn = 0, swung = 0, elbow = 0, follow = 0;
        var landed = 0;
        foreach (var rate in Rates)
            for (int seed = 0; seed < 6; seed++)
            {
                var wander = new Wander(seed + 10);
                float[] arm = new float[N], other = new float[N], a = new float[N], b = new float[N], now = new float[N], speeds = new float[N],
                    wasNow = new float[N], wasSpeeds = new float[N];
                guide.Fit(wander.At(0), None, 0, false, MathF.PI, arm);
                guide.Fit(wander.At(2), None, 0, false, MathF.PI, other);
                arm.CopyTo(now, 0);
                arm.CopyTo(wasNow, 0);
                for (int i = 0; i < rate * 3; i++)
                {
                    var t = i / (float)rate;
                    var goal = wander.At(t);
                    // Bent past what a wrist gives now and then, so there's something to make up for.
                    var harder = Round(goal, goal.Grip, Vector3.Normalize(Vector3.Cross(goal.Palm, goal.Fingers)), 1.1f * MathF.Sin(t * 1.7f + seed));
                    var tip = new Tip(new(.09f, .03f, -.05f), default);
                    var wrist = guide.WristOf(harder);
                    tip = tip with { Goal = wrist + harder.Fingers * .09f + harder.Palm * .03f - Vector3.Cross(harder.Palm, harder.Fingers) * .05f };

                    var fit = guide.Land(tip, harder, arm, 6 * D, a, out var off);
                    var written = WrittenLand(guide, tip, harder, arm, 6 * D, b);
                    if (fit.Found)
                    {
                        land = MathF.Max(land, Off(guide.Pose(a), guide.Pose(b)) + MathF.Abs(off - written));
                        if (guide.Refit(harder, arm, 6 * D, b).Found && tip.Miss(guide.Pose(b)).Length() is > .002f and < .1f and var first)
                        {
                            landed++;
                            plain += first;
                            left += off;
                        }
                    }

                    // Turned about a point and moved, the elbow where it is.
                    var p = guide.Pose(arm);
                    var by = Quaternion.CreateFromYawPitchRoll(.2f * MathF.Sin(t * 2), .15f, .1f * MathF.Cos(t));
                    Vector3 about = p.Grip + .03f * Y, move = new(.01f * MathF.Sin(t), .006f, 0);
                    guide.TurnHand(arm, about, by, move, a, out var made);
                    Vector3 f = Vector3.Transform(p.Fingers, by), n = Vector3.Transform(p.Palm, by);
                    var to = new ArmGuideGoal(about + Vector3.Transform(p.Wrist - about, by) + move + f * .060f + n * .028f, f, n);
                    if (!guide.Refit(to, arm, 0, b).Found) arm.CopyTo(b, 0);
                    turn = MathF.Max(turn, Off(guide.Pose(a), guide.Pose(b)) + Vector3.Distance(to.Grip, made.Grip));

                    // The arm hanging the way a lean leaves it.
                    guide.AboutShoulder(arm, by, a);
                    guide.Refit(new(p.Shoulder + Vector3.Transform(p.Wrist - p.Shoulder, by) + f * .060f + n * .028f, f, n), arm.AsSpan(0, 5),
                        Vector3.Transform(p.Elbow - p.Shoulder, by), 0, b);
                    swung = MathF.Max(swung, Off(guide.Pose(a), guide.Pose(b)));

                    // Its elbow part of the way to another arm's.
                    var share = .5f + .5f * MathF.Sin(t * 2.3f);
                    guide.ElbowBetween(goal, arm, other, share, a);
                    if (!guide.Refit(goal, arm, 0, b).Found) arm.CopyTo(b, 0);
                    ArmGuidePose own = guide.Pose(b), solved = guide.Pose(other);
                    var way = ArmPlacer.BetweenPoles(Vector3.Normalize(own.Elbow - own.Shoulder), Vector3.Normalize(solved.Elbow - solved.Shoulder),
                        guide.WristOf(goal) - Shoulder, share);
                    float Mix(int joint) => arm[joint] + (other[joint] - arm[joint]) * share;
                    guide.Refit(goal, [0, 0, 0, Mix(ArmGuide.Lift), Mix(ArmGuide.Forward)], way, 0, b);
                    elbow = MathF.Max(elbow, Off(guide.Pose(a), guide.Pose(b)));

                    // Joints after a goal that jumps now and then.
                    var next = i / (rate / 2) % 2 == 0 ? arm : other;
                    float dt = 1f / rate, k = 1 - MathF.Exp(-dt / .03f), pick = seed % 2 == 0 ? 45 : 0;
                    ArmGuide.Follow(next, k, 6, pick, dt, now, speeds);
                    for (int j = 0; j < N; j++)
                    {
                        var step = (next[j] - wasNow[j]) * k;
                        var most = 6 * dt;
                        if (pick > 0) most = MathF.Min(most, (MathF.Max(0, wasSpeeds[j] * MathF.Sign(step)) + 45 * dt) * dt);
                        step = Math.Clamp(step, -most, most);
                        wasSpeeds[j] = step / dt;
                        wasNow[j] += step;
                        follow = MathF.Max(follow, MathF.Abs(wasNow[j] - now[j]));
                    }
                }
            }
        test("a point of what's held is brought onto its place as written out", land < 1e-4f, $"{land * 1000:F4}");
        test("and nearer than one fit has it", landed > 50 && left < plain * .5f, $"{plain / landed * 1000:F1} mm, then {left / landed * 1000:F1} mm, {landed} times");
        test("a hand turned about a point", turn < 1e-4f, $"{turn * 1000:F4}");
        test("an arm turned about its shoulder", swung < 1e-4f, $"{swung * 1000:F4}");
        test("an elbow between two", elbow < 1e-4f, $"{elbow * 1000:F4}");
        test("joints after a goal", follow < 1e-6f, $"{follow:E1}");

        var kept = new float[N];
        Array.Fill(kept, 9);
        test("nonsense leaves the joints alone", !guide.TurnHand(new float[3], default, Quaternion.Identity, default, kept, out _).Found &&
            !guide.AboutShoulder(new float[3], Quaternion.Identity, kept).Found && !guide.ElbowBetween(default, None, new float[3], .5f, kept).Found &&
            !guide.Land(new Tip(), new(new(float.NaN), Z, Y), None, 0, kept, out _).Found && kept.All(x => x == 9));
        var goalHere = new Wander(3).At(1);
        test("a goal from its wrist", Vector3.Distance(guide.GoalOf(guide.WristOf(goalHere), goalHere.Fingers, goalHere.Palm).Grip, goalHere.Grip) < 1e-6f);
    }

    private static float WrittenLand(ArmGuide guide, in Tip tip, ArmGuideGoal goal, float[] seed, float swing, float[] q)
    {
        var least = float.MaxValue;
        var tried = new float[N];
        for (var round = 0; round < 5; round++)
        {
            if (!guide.Refit(goal, seed, round == 0 ? swing : 0, tried).Found) seed.CopyTo(tried, 0);
            var miss = tip.Miss(guide.Pose(tried));
            var off = miss.Length();
            if (off >= least * .97f) break;
            least = off;
            tried.CopyTo(q, 0);
            if (off < .0004f || off > .12f) break;
            goal = goal with { Grip = goal.Grip + miss };
        }
        return least;
    }

    // ---- something taken from one hold to another

    private static void Transfers(ArmGuide guide, Test test)
    {
        float wrist = 0, hand = 0, held = 0, ends = 0;
        int straights = 0, ways = 0;
        foreach (var rate in Rates)
            for (int seed = 0; seed < 24; seed++)
            {
                var from = new Wander(seed).At(.3f * seed);
                // Some with the hand nearly all the way over, which the joints take a long way round for.
                if (seed % 3 == 0) from = Round(from, from.Grip, from.Fingers, 2.8f);
                var wander = new Wander(seed + 40);
                var mirrored = seed % 2 == 1;
                var follow = seed % 6 == 5;
                var nowhere = seed % 8 == 7;
                // The hand it comes from is itself still moving, so where it sets out from is told each step.
                var stirs = !nowhere && seed % 4 == 1;
                var spin = Quaternion.CreateFromAxisAngle(Vector3.Normalize(new(1, .3f * seed % 1, .2f)), seed * .41f % 3.1f);
                InHand first = new(new(.01f, .03f, .06f), Quaternion.CreateFromYawPitchRoll(.2f, .1f, -.3f)), last = new(new(-.01f, .035f, .05f), Quaternion.Normalize(first.Turn * spin));
                var joints = new float[N];
                guide.Fit(from, None, 0, false, MathF.PI, joints);
                var now = new ArmTransfer(guide);
                var was = new WrittenTransfer(guide) { Follows = follow };
                if (nowhere) { now.FromNowhere(); was.Nowhere(); }
                else
                {
                    now.From(joints, from, first);
                    was.From(joints, guide.WristOf(from), from.Fingers, from.Palm, first);
                }
                var there = wander.At(0);
                now.Toward(there);
                was.Sets(there);
                // There, half way back and there again: the clock turns round without the arm jumping.
                for (int i = 0; i <= rate * 3; i++)
                {
                    var t = i / (float)rate;
                    var u = t < 1 ? t : t < 1.5f ? 2 - t : MathF.Min(1, t - 1);
                    u = u * u * (3 - 2 * u);
                    var goal = wander.At(follow ? t * .5f : t * .05f);
                    if (stirs)
                    {
                        var moved = new Wander(seed).At(.3f * seed + t * .3f);
                        if (seed % 3 == 0) moved = Round(moved, moved.Grip, moved.Fingers, 2.8f);
                        var holds = first with { Turn = Quaternion.Normalize(first.Turn * Quaternion.CreateFromAxisAngle(Y, .5f * MathF.Sin(3 * t))) };
                        var bent = new float[N];
                        if (!guide.Refit(moved, joints, 0, bent).Found) joints.CopyTo(bent, 0);
                        now.From(bent, moved, holds);
                        was.From(bent, guide.WristOf(moved), moved.Fingers, moved.Palm, holds);
                    }
                    var a = now.Step(goal, last, u, 1f / rate, mirrored, follow);
                    var b = was.There(goal, u, 1f / rate, mirrored ? -1 : 1, last);
                    wrist = MathF.Max(wrist, Vector3.Distance(a.Wrist, b.Wrist) + Vector3.Distance(now.Elbow, was.Elbow));
                    hand = MathF.Max(hand, Vector3.Distance(a.Fingers, b.Fingers) + Vector3.Distance(a.Palm, b.Palm));
                    held = MathF.Max(held, Vector3.Distance(a.Held.At, b.In.At) + Between(a.Held.Turn, b.In.Turn));
                    if (i == 0 && !nowhere)
                        ends = MathF.Max(ends, Vector3.Distance(a.Wrist, guide.WristOf(from)) + Vector3.Distance(a.Fingers, from.Fingers) + Between(a.Held.Turn, first.Turn));
                    if (i == rate * 3 && !follow)
                        ends = MathF.Max(ends, Vector3.Distance(a.Wrist, guide.WristOf(goal)) + Vector3.Distance(a.Fingers, goal.Fingers) + Between(a.Held.Turn, last.Turn));
                }
                ways++;
                if (was.WentStraight) straights++;
            }
        test("something taken elsewhere goes as written out", wrist < 2e-4f && hand < 2e-3f && held < 2e-3f, $"{wrist * 1000:F3} mm, {hand:F5}, {held:F5}");
        test("exactly there at either end", ends < 3e-3f, $"{ends:F5}");
        test("some of them the short way, some by the joints", straights > 3 && straights < ways - 3, $"{straights} of {ways}");

        // Chosen near the arm it sets out with.
        var easy = new ArmTransfer(guide);
        var start = new Wander(2).At(0);
        var arm = new float[N];
        guide.Fit(start, None, 0, false, MathF.PI, arm);
        easy.From(arm, start, default);
        Span<ArmGuideGoal> round = stackalloc ArmGuideGoal[24];
        for (int k = 0; k < 24; k++) round[k] = Round(new Wander(4).At(1), new Wander(4).At(1).Grip, Y, (k - 11) * 15 * D);
        Span<float> into = stackalloc float[N];
        var best = guide.Easiest(round, arm, .12f, 2, into, out var fit);
        test("the easiest way to have it there", easy.Easiest(round, 2, out var cost) == best && cost == fit.Cost && best >= 0);
        var kept = easy.Start;
        var set = guide.Pose(arm);
        var off = Vector3.Distance(kept.Upper, Vector3.Normalize(set.Elbow - set.Shoulder)) + Vector3.Distance(kept.Fore, Vector3.Normalize(guide.WristOf(start) - set.Elbow)) +
            Vector3.Distance(kept.Fingers, start.Fingers) + Vector3.Distance(kept.Palm, start.Palm);
        test("the arm it set out with", off < 1e-5f, $"{off:E1}");
    }

    private sealed class WrittenTransfer(ArmGuide guide)
    {
        private readonly float[] from = new float[N], there = new float[N], first = new float[N], going = new float[N];
        private Vector3 wrist, fingers = Z, palm = -X, round, handWay, heldWay;
        private InHand inHand;
        private bool nowhere;
        private bool? straight;
        internal bool Follows;
        internal Vector3 Elbow;
        internal bool WentStraight => straight == true;

        internal void From(float[] joints, Vector3 w, Vector3 f, Vector3 p, InHand held)
        {
            (wrist, fingers, palm, inHand, nowhere) = (w, f, p, held, false);
            joints.CopyTo(from, 0);
        }

        internal void Nowhere() { nowhere = true; Array.Clear(from); }

        internal void Sets(in ArmGuideGoal goal)
        {
            if (!guide.Fit(goal, from, nowhere ? 0 : .12f, false, MathF.PI, there).Found) Array.Clear(there);
            there.CopyTo(first, 0);
            round = handWay = heldWay = default;
            straight = null;
        }

        private static Vector3 Log(Quaternion q)
        {
            if (q.W < 0) q = -q;
            var v = new Vector3(q.X, q.Y, q.Z);
            var l = v.Length();
            return l < 1e-7f ? v * 2 : v * (2 * MathF.Atan2(l, q.W) / l);
        }

        private static Quaternion Exp(Vector3 r)
        {
            var l = r.Length();
            return l < 1e-7f ? Quaternion.Identity : Quaternion.CreateFromAxisAngle(r / l, l);
        }

        private static Quaternion Over(Quaternion a, Quaternion b, float much, ref Vector3 way)
        {
            var by = Log(Quaternion.Normalize(Quaternion.Inverse(a) * b));
            var far = by.Length();
            if (far > 1.5f && way != default && Vector3.Dot(by, way) < 0) by *= 1 - MathF.Tau / far;
            way = by;
            return Quaternion.Normalize(a * Exp(by * much));
        }

        private InHand Held(InHand to, float much)
        {
            var by = Log(Quaternion.Normalize(Quaternion.Inverse(inHand.Turn) * to.Turn));
            var far = by.Length();
            if (far > 1.5f && round != default && Vector3.Dot(by, round) < 0) by *= 1 - MathF.Tau / far;
            if (far > 1.5f) round = by;
            return new(Vector3.Lerp(inHand.At, to.At, much), Quaternion.Normalize(inHand.Turn * Exp(by * much)));
        }

        private static Vector3 Own(Vector3 v, float outward) => v with { X = v.X * outward };

        private bool Straight(Quaternion offA, Quaternion offB, Quaternion had, Quaternion has, InHand inThere, float outward)
        {
            var (sum, was, kept) = (0f, had, round);
            var mid = new float[N];
            for (var k = 1; k <= 10; k++)
            {
                for (var i = 0; i < N; i++) mid[i] = from[i] + (there[i] - from[i]) * k * .1f;
                var at = guide.Pose(mid);
                var hand = Frame(at.Fingers, at.Palm) * Quaternion.Slerp(offA, offB, k * .1f);
                var now = Quaternion.Normalize(Frame(Own(Vector3.Transform(Z, hand), outward), Own(Vector3.Transform(Y, hand), outward)) * Held(inThere, k * .1f).Turn);
                sum += 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(was, now)), 0, 1));
                was = now;
            }
            round = kept;
            return sum - 2 * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(had, has)), 0, 1)) > .8f;
        }

        internal (Vector3 Wrist, Vector3 Fingers, Vector3 Palm, InHand In) There(in ArmGuideGoal goal, float much, float dt, float outward, InHand inThere)
        {
            var next = new float[N];
            if (Follows) { if (!guide.Fit(goal, there, .12f, false, MathF.PI, next, rough: true).Found) Array.Clear(next); }
            else if (!guide.Refit(goal, there, 0, next).Found) there.CopyTo(next, 0);
            var (room, rate) = Follows ? (9f, 3.5f) : (.45f, 9f);
            for (var i = 0; i < N; i++) there[i] += Math.Clamp(Math.Clamp(next[i], first[i] - room, first[i] + room) - there[i], -rate * dt, rate * dt);
            if (nowhere) much = 1;
            for (var i = 0; i < N; i++) going[i] = from[i] + (there[i] - from[i]) * much;
            ArmGuidePose at = guide.Pose(going), a = guide.Pose(from), b = guide.Pose(there);
            var offA = Quaternion.Normalize(Quaternion.Inverse(Frame(a.Fingers, a.Palm)) * Frame(fingers, palm));
            var offB = Quaternion.Normalize(Quaternion.Inverse(Frame(b.Fingers, b.Palm)) * Frame(goal.Fingers, goal.Palm));
            var hand = Quaternion.Normalize(Frame(at.Fingers, at.Palm) * Quaternion.Slerp(offA, offB, much));
            var w = at.Wrist + Vector3.Lerp(wrist - a.Wrist, guide.WristOf(goal) - b.Wrist, much);
            Elbow = Vector3.Normalize(at.Elbow - at.Shoulder);
            var held = nowhere ? inThere : Held(inThere, much);
            if (!nowhere)
            {
                Quaternion one = Frame(Own(fingers, outward), Own(palm, outward)), two = Frame(Own(goal.Fingers, outward), Own(goal.Palm, outward));
                Quaternion had = Quaternion.Normalize(one * inHand.Turn), has = Quaternion.Normalize(two * inThere.Turn);
                if (straight ??= Straight(offA, offB, had, has, inThere, outward))
                {
                    hand = Over(one, two, much, ref handWay);
                    held = held with { Turn = Quaternion.Normalize(Quaternion.Inverse(hand) * Over(had, has, much, ref heldWay)) };
                    return (w, Own(Vector3.Transform(Z, hand), outward), Own(Vector3.Transform(Y, hand), outward), held);
                }
            }
            return (w, Vector3.Transform(Z, hand), Vector3.Transform(Y, hand), held);
        }
    }

    // ---- jumps

    private static readonly JumpRule Way = new(.3f, 9, .045f, .20f, .80f, 3.2f), Angles = new(1.5f, 42, .35f, .20f, .80f, 20);

    private static void Jumps(Test test)
    {
        float worst = 0, worstTurn = 0, late = 0, hop = 0;
        foreach (var rate in Rates)
            for (int seed = 0; seed < 10; seed++)
            {
                var random = new Random(seed);
                float dt = 1f / rate;
                JumpRule at = Way with { Change = .08f + 26 * dt }, by = Angles with { Change = .8f + 90 * dt };
                JumpEase ease = new(3);
                TurnEase turn = new();
                WrittenEase was = new(3);
                WrittenTurn wasTurn = new();
                Vector3 base_ = default, shown = default;
                var spin = Quaternion.Identity;
                // Three jumps, two of them close together, then nothing for long enough to catch up.
                int one = rate / 2, two = one + rate / 6, three = rate * 2;
                for (int i = 0; i < rate * 4; i++)
                {
                    if (i == one || i == two || i == three)
                    {
                        base_ += new Vector3(random.NextSingle() - .5f, random.NextSingle() - .5f, random.NextSingle() - .5f) * .5f;
                        spin = Quaternion.CreateFromYawPitchRoll(random.NextSingle() * 2, random.NextSingle(), random.NextSingle() * 2);
                    }
                    var t = i * dt;
                    var told = base_ + new Vector3(.05f * MathF.Sin(t * 2), .04f * MathF.Sin(t * 1.5f + 1), .03f * MathF.Cos(t));
                    var toldTurn = Quaternion.Normalize(spin * Quaternion.CreateFromYawPitchRoll(.2f * MathF.Sin(t), .1f * MathF.Cos(t * 1.4f), 0));
                    var got = ease.Step(told, dt, at);
                    float[] wasAt = [told.X, told.Y, told.Z];
                    was.Step(wasAt, dt, at);
                    worst = MathF.Max(worst, Vector3.Distance(got, new(wasAt[0], wasAt[1], wasAt[2])));
                    var gotTurn = turn.Step(toldTurn, dt, by);
                    worstTurn = MathF.Max(worstTurn, Between(gotTurn, wasTurn.Step(toldTurn, dt, by)));
                    if (i < one || i == rate * 4 - 1) late = MathF.Max(late, Vector3.Distance(got, told) + Between(gotTurn, toldTurn));
                    if (i > 0) hop = MathF.Max(hop, Vector3.Distance(got, shown) / dt);
                    shown = got;
                }
            }
        test("a jump of a place is closed as written out", worst < 1e-5f, $"{worst * 1000:F4} mm");
        test("and of a turn", worstTurn < 2e-3f, $"{worstTurn / D:F4} degrees");
        test("nothing late while nothing jumps, and there in the end", late < 1e-3f, $"{late:E1}");
        test("no hop on the way", hop < 3.2f, $"{hop:F2} m/s");

        // Told to be somewhere first, then somewhere else: from there.
        JumpEase set = new(3);
        TurnEase setTurn = new();
        set.From(X);
        setTurn.From(Quaternion.Identity);
        var next = set.Step(X + .1f * Y, .016f, Way);
        var nextTurn = setTurn.Step(Quaternion.CreateFromAxisAngle(X, 1), .016f, Angles);
        test("from where it's put", Vector3.Distance(next, X) < .01f && Between(nextTurn, Quaternion.Identity) < .05f && set.Easing && setTurn.Easing);
        set.Reset();
        setTurn.Reset();
        test("a reset takes the next as it is", set.Step(Y, .016f, Way) == Y && setTurn.Step(Quaternion.CreateFromAxisAngle(X, 1), .016f, Angles) == Quaternion.Normalize(Quaternion.CreateFromAxisAngle(X, 1)) &&
            !set.Easing && !setTurn.Easing);
    }

    private static float At(float t, float over) { if (t >= over) return 0; float u = t / over, w = 1 - u; return w * w * w * (1 + 3 * u + 6 * u * u); }
    private static float AtGo(float t, float over) { if (t >= over) return 0; float u = t / over, w = 1 - u; return -30 * u * u * w * w / over; }
    private static float By(float t, float over) { if (t >= over) return 0; float u = t / over, w = 1 - u; return over * u * w * w * w * (1 + 3 * u); }
    private static float ByGo(float t, float over) { if (t >= over) return 0; float u = t / over, w = 1 - u; return w * w * (1 + 2 * u - 15 * u * u); }
    private static (float Takes, float Fades) For(float far, float fast, in JumpRule r)
    {
        var fades = Math.Clamp(MathF.Min(2.6f * fast / r.Braking, r.Overshoot / MathF.Max(.17f * fast, 1e-6f)), .06f, r.Longest);
        return (MathF.Max(Math.Clamp(MathF.Sqrt(5.8f * far / r.Braking), r.Shortest, r.Longest), fades), fades);
    }

    private sealed class WrittenEase(int n)
    {
        private readonly float[] was = new float[n], go = new float[n], off = new float[n], by = new float[n];
        private float age, takes, fades;
        private bool seen, fresh, just;

        public void Step(float[] to, float dt, in JumpRule r)
        {
            if (!seen) { to.CopyTo(was, 0); Array.Clear(go); (seen, fresh, just, takes) = (true, true, false, 0); return; }
            if (fresh) { for (var i = 0; i < n; i++) go[i] = (to[i] - was[i]) / dt; to.CopyTo(was, 0); fresh = false; return; }
            float change = 0, speed = 0;
            for (var i = 0; i < n; i++) { var g = (to[i] - was[i]) / dt; change += (g - go[i]) * (g - go[i]); speed += g * g; }
            var jump = just ? speed > r.Fastest * r.Fastest : change > r.Change * r.Change;
            if (takes > 0 && (age += dt) >= takes) takes = 0;
            if (jump || just && speed > 1e-6f)
            {
                float far = 0, fast = 0, xx = At(age, takes), xv = By(age, fades), vx = AtGo(age, takes), vv = ByGo(age, fades);
                for (var i = 0; i < n; i++)
                {
                    var (x, v) = takes > 0 ? (off[i] * xx + by[i] * xv, off[i] * vx + by[i] * vv) : (0, 0);
                    var g = (to[i] - was[i]) / dt;
                    if (jump) { x += was[i] + go[i] * dt - to[i]; v += go[i]; go[i] = 0; }
                    else { x -= g * dt; v -= g; go[i] = g; }
                    (off[i], by[i]) = (x, v);
                    far += x * x;
                    fast += v * v;
                }
                (takes, fades) = For(MathF.Sqrt(far), MathF.Sqrt(fast), r);
                age = 0;
            }
            else for (var i = 0; i < n; i++) go[i] = (to[i] - was[i]) / dt;
            just = jump;
            to.CopyTo(was, 0);
            if (takes <= 0) return;
            float a = At(age, takes), b = By(age, fades);
            for (var i = 0; i < n; i++) to[i] += off[i] * a + by[i] * b;
        }
    }

    private sealed class WrittenTurn
    {
        private Quaternion was = Quaternion.Identity;
        private Vector3 go, off, by;
        private float age, takes, fades;
        private bool seen, fresh, just;

        private static Vector3 Log(Quaternion q) => MotionMath.RotationVector(Quaternion.Normalize(q));
        private static Quaternion Exp(Vector3 r) => MotionMath.FromRotationVector(r);

        public Quaternion Step(Quaternion to, float dt, in JumpRule r)
        {
            to = Quaternion.Normalize(to);
            if (!seen) { (was, go, seen, fresh, just, takes) = (to, default, true, true, false, 0); return to; }
            var g = Log(to * Quaternion.Inverse(was)) / dt;
            if (fresh) { (was, go, fresh) = (to, g, false); return to; }
            var jump = just ? g.LengthSquared() > r.Fastest * r.Fastest : Vector3.DistanceSquared(g, go) > r.Change * r.Change;
            if (takes > 0 && (age += dt) >= takes) takes = 0;
            if (jump || just && g.LengthSquared() > 1e-6f)
            {
                var (x, v) = takes > 0 ? (off * At(age, takes) + by * By(age, fades), off * AtGo(age, takes) + by * ByGo(age, fades)) : default;
                if (jump) { x = Log(Exp(x) * Exp(go * dt) * was * Quaternion.Inverse(to)); v += go; go = default; }
                else { x = Log(Exp(x) * was * Quaternion.Inverse(to)); v -= g; go = g; }
                (off, by, age) = (x, v, 0);
                (takes, fades) = For(x.Length(), v.Length(), r);
            }
            else go = g;
            just = jump;
            was = to;
            return takes > 0 ? Quaternion.Normalize(Exp(off * At(age, takes) + by * By(age, fades)) * to) : to;
        }
    }

    // ---- shapes

    /// <summary>A made up hand: every finger straight, then curled by so much a joint.</summary>
    private static float[] Curled(float curl, float thumb, float spread)
    {
        var shape = new float[84];
        for (int i = 0; i < 14; i++)
        {
            var finger = i < 2 ? -1 : (i - 2) / 3;
            var bend = i < 2 ? thumb * (i + 1) : curl * ((i - 2) % 3 + 1);
            var turn = Quaternion.CreateFromAxisAngle(Y, i < 2 ? -.6f : spread * (finger - 1.5f)) * Quaternion.CreateFromAxisAngle(Z, bend);
            Vector3.Transform(X, turn).CopyTo(shape, i * 6);
            Vector3.Transform(Z, turn).CopyTo(shape, i * 6 + 3);
        }
        return shape;
    }

    private static float Apart(ReadOnlySpan<float> a, ReadOnlySpan<float> b)
    {
        float most = 0;
        for (int i = 0; i < 84; i++) most = MathF.Max(most, MathF.Abs(a[i] - b[i]));
        return most;
    }

    private static void Shapes(Test test)
    {
        float[] open = Curled(.05f, .1f, .12f), shut = Curled(1.45f, .7f, .02f), now = new float[84], back = new float[84];
        var links = new Quaternion[14];
        HandShapes.JointTurns(shut, links);
        HandShapes.FromJointTurns(links, back);
        test("a shape there and back", Apart(shut, back) < 1e-5f, $"{Apart(shut, back):E1}");
        HandShapes.Between(open, shut, 0, 0, now);
        var ends = Apart(now, open);
        HandShapes.Between(open, shut, 1, 1, now);
        ends = MathF.Max(ends, Apart(now, shut));
        float worst = 0;
        for (float t = 0; t <= 1; t += .05f)
        {
            HandShapes.Between(open, shut, t, t * .5f, now);
            worst = MathF.Max(worst, Apart(now, WrittenFingers(open, shut, t, t * .5f)));
        }
        test("a finger curls on its way", ends < 1e-5f && worst < 1e-5f, $"{worst:E1}");
        HandShapes.Between(open, shut, .5f, .5f, now);
        // Straight across, the last part of a finger that's open here and closed there shrinks to nothing. By the joints it's half curled.
        test("half way it's half curled", MathF.Abs(MathF.Atan2(now[2 * 6 + 1], new Vector2(now[2 * 6], now[2 * 6 + 2]).Length()) - .75f) < .01f, $"{MathF.Atan2(now[13], new Vector2(now[12], now[14]).Length()):F3}");

        var ease = new HandShapeEase();
        var rule = new JumpRule(3, 170, .6f, .14f, .36f, 45);
        var parts = Enumerable.Range(0, 14).Select(_ => new WrittenTurn()).ToArray();
        float off = 0, hop = 0;
        var told = 0;
        var last = (float[])open.Clone();
        for (int i = 0; i < 90; i++)
        {
            var shape = i < 30 ? open : shut;
            var got = ease.Step(shape, 1 / 60f, rule with { Change = 3 + 330 / 60f });
            if (got == null) told++;
            HandShapes.JointTurns(shape, links);
            for (int k = 0; k < 14; k++) links[k] = parts[k].Step(links[k], 1 / 60f, rule with { Change = 3 + 330 / 60f });
            HandShapes.FromJointTurns(links, back);
            off = MathF.Max(off, Apart(got ?? shape, back));
            hop = MathF.Max(hop, Apart(got ?? shape, last));
            (got ?? shape).CopyTo(last, 0);
        }
        test("a shape that jumps is gone over to", off < 1e-3f && hop < .4f * Apart(open, shut) && told > 50 && told < 88, $"{off:E1}, {hop:F2} a frame, {told} as told");
    }

    private static float[] WrittenFingers(float[] from, float[] to, float share, float thumb)
    {
        Quaternion[] a = Parts(from), b = Parts(to), all = new Quaternion[14];
        var shape = new float[84];
        for (var i = 0; i < 14; i++)
        {
            var part = Quaternion.Slerp(a[i], b[i], i < 2 ? thumb : share);
            all[i] = Before(i) < 0 ? part : Quaternion.Normalize(all[Before(i)] * part);
            Vector3.Transform(X, all[i]).CopyTo(shape, i * 6);
            Vector3.Transform(Z, all[i]).CopyTo(shape, i * 6 + 3);
        }
        return shape;
        static int Before(int part) => part == 0 || part >= 2 && (part - 2) % 3 == 0 ? -1 : part - 1;
        static Quaternion[] Parts(float[] shape)
        {
            Quaternion[] all = new Quaternion[14], parts = new Quaternion[14];
            for (var i = 0; i < 14; i++)
            {
                var x = Vector3.Normalize(new Vector3(shape[i * 6], shape[i * 6 + 1], shape[i * 6 + 2]));
                var z = new Vector3(shape[i * 6 + 3], shape[i * 6 + 4], shape[i * 6 + 5]);
                z = Vector3.Normalize(z - x * Vector3.Dot(z, x));
                var y = Vector3.Cross(z, x);
                all[i] = Quaternion.CreateFromRotationMatrix(new(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, 0, 0, 0, 1));
                parts[i] = Before(i) < 0 ? all[i] : Quaternion.Normalize(Quaternion.Inverse(all[Before(i)]) * all[i]);
            }
            return parts;
        }
    }

    // ---- nothing thrown away in a frame

    private static void Nothing(ArmGuide guide, Test test)
    {
        var wander = new Wander(1);
        float[] arm = new float[N], result = new float[N], speeds = new float[N], open = Curled(.05f, .1f, .1f), shut = Curled(1.4f, .7f, .02f), now = new float[84];
        guide.Fit(wander.At(0), None, 0, false, MathF.PI, arm);
        var transfer = new ArmTransfer(guide);
        JumpEase ease = new(3);
        TurnEase turn = new();
        HandShapeEase fingers = new();
        void Frames()
        {
            transfer.From(arm, wander.At(0), default(InHand) with { Turn = Quaternion.Identity });
            transfer.Toward(wander.At(1));
            for (int i = 0; i < 40; i++)
            {
                var goal = wander.At(i * .02f);
                guide.EaseTurn(goal, goal.Grip, goal.Fingers, 0, 0, new(10 * D, 1, 1, .15f), 12);
                guide.RefitTurn(goal, goal.Grip, goal.Fingers, 0, arm, 0, new(6 * D, 1, 1, .1f));
                guide.Land(new Tip(new(.1f, .02f, 0), goal.Grip), goal, arm, 0, result, out _);
                guide.ElbowBetween(goal, arm, result, .5f, speeds);
                Array.Clear(speeds);
                ArmGuide.Follow(arm, .5f, 6, 45, .016f, result, speeds);
                transfer.Step(goal, new(default, Quaternion.CreateFromAxisAngle(Y, 1)), i / 40f, .016f, i % 2 == 0, i % 4 == 0);
                ease.Step(i < 20 ? X : Y, .016f, Way);
                turn.Step(i < 20 ? Quaternion.Identity : Quaternion.CreateFromAxisAngle(X, 1), .016f, Angles);
                fingers.Step(i < 20 ? open : shut, .016f, Angles);
                HandShapes.Between(open, shut, .3f, .2f, now);
            }
        }
        Frames();
        var bytes = GC.GetAllocatedBytesForCurrentThread();
        Frames();
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        test("nothing allocated", bytes == 0, $"{bytes} bytes");
    }
}
