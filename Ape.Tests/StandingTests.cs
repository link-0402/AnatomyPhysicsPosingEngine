using Ape.Posing;
using System.Numerics;

// Where to stand, which foot goes and how the hips follow. The sums below are copies of what the solvers replaced, in degrees as they
// were. They stay here, in no library, to hold the look.
static class StandingTests
{
    const float Degree = MathF.PI / 180;

    public static void Run(Action<string, bool, string> check)
    {
        var random = new Random(17);
        float R(float a, float b) => a + (b - a) * random.NextSingle();
        Places(check, R);
        Around(check, R);
        Walks(check, R);
        Heels(check, R);
        Holding(check, R);
        Reaches(check, R);
        Leans(check, R);
        Refused(check);
    }

    record struct Stance(Vector2 Step, float Yaw)
    {
        public readonly float To(Stance other) => Vector2.Distance(Step, other.Step) + MathF.Abs(MathF.IEEERemainder(Yaw - other.Yaw, 360)) / 200;
        public static Stance Between(Stance a, Stance b, float t) => new(Vector2.Lerp(a.Step, b.Step, t), MathF.IEEERemainder(a.Yaw + MathF.IEEERemainder(b.Yaw - a.Yaw, 360) * t, 360));
        public readonly StandPlace Place => new(Step, Yaw * Degree);
        // The larger of the way in millimetres and the turn in degrees.
        public readonly float Off(StandPlace other) => MathF.Max(1000 * Vector2.Distance(Step, other.Step), MathF.Abs(MathF.IEEERemainder(Yaw - other.Yaw / Degree, 360)));
    }

    static StandBody Body(float size, Func<float, float, float> r) => new(new Vector3(r(-.03f, .03f), .95f, r(-.03f, .03f)) * size,
        new Vector3(r(.11f, .17f), r(1.28f, 1.4f), r(-.06f, .03f)) * size, new Vector3(-r(.11f, .17f), r(1.28f, 1.4f), r(-.06f, .03f)) * size,
        r(.44f, .56f) * size, r(.44f, .56f) * size, size);

    // ---- where to stand

    static Stance OldPlace(StandBody from, Vector3? left, Vector3? right, float crouch, float? faces, float ease)
    {
        if (left == null && right == null) return default;
        Vector3 Shoulder(int side) => side == 0 ? from.Left : from.Right;
        float yaw = faces ?? 0;
        var step = Vector2.Zero;
        for (int again = 0; again < 3; again++)
        {
            var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, yaw * MathF.PI / 180);
            var sum = Vector2.Zero;
            int n = 0;
            for (int side = 0; side < 2; side++)
            {
                if ((side == 0 ? left : right) is not { } wrist) continue;
                var off = Vector3.Transform(Shoulder(side) - from.Pivot, turn);
                Vector2 shoulder = new(from.Pivot.X + off.X, from.Pivot.Z + off.Z), at = new(wrist.X, wrist.Z);
                float arm = (side == 0 ? from.LeftArm : from.RightArm) * ease, up = Shoulder(side).Y - crouch * from.Unit - wrist.Y;
                float easy = MathF.Max(MathF.Sqrt(MathF.Max(0, arm * arm - up * up)), .24f * from.Unit);
                var line = shoulder - at;
                float far = line.Length();
                if (far < .02f) continue;
                sum += at + line * (easy / far) - shoulder;
                n++;
            }
            if (n == 0) return new(default, yaw);
            step = sum / (n * from.Unit);
            if (faces != null) break;
            var ways = Vector2.Zero;
            for (int side = 0; side < 2; side++)
                if ((side == 0 ? left : right) is { } wrist && Vector3.Transform(Shoulder(side) - from.Pivot, turn) is var off)
                    ways += new Vector2(wrist.X, wrist.Z) - new Vector2(from.Pivot.X + off.X, from.Pivot.Z + off.Z) - step * from.Unit;
            float toward = ways.Length() < .02f ? 0 : MathF.Atan2(ways.X, ways.Y) * 180 / MathF.PI;
            bool walks = step.Length() > .15f;
            yaw = MathF.Abs(toward) <= (walks ? 12 : 38) ? 0 : toward - MathF.Sign(toward) * (walks ? 8 : 24);
        }
        if (step.Length() > 1.05f) step *= 1.05f / step.Length();
        return new(step.Length() < .05f ? default : step, yaw);
    }

    static void Places(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0;
        int edge = 0, near = 0, turned = 0;
        for (int i = 0; i < 40000; i++)
        {
            float size = r(.4f, 1.4f);
            var body = Body(size, r);
            Vector3 Wrist() => new Vector3(r(-1, 1), r(0, 2.1f), r(-1, 2)) * size;
            Vector3? left = i % 3 != 1 ? Wrist() : null, right = i % 3 != 0 ? (left is { } l && i % 2 == 0 ? l + new Vector3(r(-.4f, .4f), r(-.1f, .1f), r(-.2f, .2f)) * size : Wrist()) : null;
            // On its own shoulder, and right where the turn begins.
            if (i % 50 == 0 && left != null) left = body.Left - Vector3.UnitY * r(0, .8f) * size;
            float drop = i % 4 == 0 ? r(0, .55f) : 0, ease = i % 5 == 0 ? .64f : .86f;
            float? yaw = i % 7 == 0 ? r(-180, 180) : null;
            var old = OldPlace(body, left, right, drop, yaw, ease);
            var now = BodyReach.StandFor(body, left, right, ease, drop, yaw * Degree);
            float off = old.Off(now);
            // A sum on the very edge of a turn may fall on its other side. The next frame's idle does as much.
            if (off > .5f && Edge(body, left, right, drop, yaw, ease)) { edge++; continue; }
            worst = MathF.Max(worst, float.IsFinite(off) ? off : 1e9f);
            if (now.Step == default) near++;
            if (now.Yaw != 0) turned++;
        }
        check("standing: the same place for one hand or both", worst < .1f && edge < 10 && near > 50 && turned > 5000, $"{worst:F4} mm or degrees at most, {edge} on an edge, {turned} turned, {near} stay");

        static bool Edge(StandBody b, Vector3? l, Vector3? right, float drop, float? yaw, float ease)
        {
            var at = OldPlace(b, l, right, drop, yaw, ease);
            foreach (float by in new[] { -1e-5f, 1e-5f })
                if (OldPlace(b with { Pivot = b.Pivot + new Vector3(by, 0, by) }, l, right, drop, yaw, ease).Off(at.Place) > .5f) return true;
            return false;
        }
    }

    // ---- how far round a hand stays

    static float OldPast(StandBody from, int side, Vector3 its)
    {
        static float Smooth(float t) => t * t * (3 - 2 * t);
        its -= side == 0 ? from.Left : from.Right;
        var flat = new Vector2(its.X, its.Z);
        float much = Smooth(Math.Clamp((flat.Length() / from.Unit - .07f) / .12f, 0, 1)), outward = side == 0 ? 1f : -1f;
        float round = MathF.Atan2(flat.X * outward, flat.Y) * 180 / MathF.PI;
        if (round < -120) round += 360;
        return round > 105 ? (round - 105) * outward * much : round < -55 ? (round + 55) * outward * much : 0;
    }

    static void Around(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0;
        int past = 0;
        for (int i = 0; i < 20000; i++)
        {
            float size = r(.4f, 1.4f);
            var body = Body(size, r);
            var side = i % 2 == 0 ? MotionSide.Left : MotionSide.Right;
            var shoulder = side == MotionSide.Left ? body.Left : body.Right;
            float round = r(-180, 180), far = r(0, .6f) * size;
            var target = shoulder + new Vector3(far * MathF.Sin(round * Degree), r(-.6f, .6f), far * MathF.Cos(round * Degree));
            float old = OldPast(body, i % 2, target), now = BodyReach.RoundPastArm(shoulder, target, side, size) / Degree;
            worst = MathF.Max(worst, MathF.Abs(old - now));
            if (now != 0) past++;
        }
        check("standing: a hand left behind says how far to turn back", worst < .01f && past is > 5000 and < 15000, $"{worst:F4} degrees at most, {past} past");
    }

    // ---- walking there

    sealed class Foot
    {
        public Stance At, From, To;
        public float Done = 1, Lift, Seconds;
        public void Go(Stance to) => (From, To, Done, Seconds) = (At, to, 0, MathF.Max(.36f, 1.5f * At.To(to) / 1.65f));
        public void OldStep(float dt)
        {
            if (Done >= 1) { Lift = 0; return; }
            Done = MathF.Min(1, Done + dt / Seconds);
            At = Done >= 1 ? To : Stance.Between(From, To, Done * Done * (3 - 2 * Done));
            float arc = 4 * Done * (1 - Done);
            Lift = arc * arc * arc * Math.Clamp(.025f + .10f * From.To(To), 0, .07f);
        }
        public void NewStep(float dt)
        {
            if (Done >= 1) { Lift = 0; return; }
            Done = MathF.Min(1, Done + dt / Seconds);
            var at = BodyReach.Step(From.Place, To.Place, Done, out Lift);
            At = new(at.Step, at.Yaw / Degree);
        }
    }

    static (int Which, Stance To) OldNext(Stance one, Stance two, Stance goal, float full, int last)
    {
        const float lastStep = .02f;
        float a = one.To(goal), b = two.To(goal);
        int which = MathF.Abs(a - b) > .02f ? a > b ? 0 : 1 : last >= 0 && MathF.Max(a, b) > .1f ? 1 - last : MathF.IEEERemainder(goal.Yaw - one.Yaw, 360) + (goal.Step.X - one.Step.X) * 60 >= 0 ? 0 : 1;
        var stays = which == 0 ? two : one;
        var way = goal.Step - stays.Step;
        float length = way.Length(), rest = MathF.IEEERemainder(goal.Yaw - stays.Yaw, 360);
        float stride = full * Math.Clamp(1.5f - MathF.Abs(rest) / 90, .12f, 1);
        if (length > stride && length - stride <= lastStep) stride = length * .5f;
        return (which, new(length > stride ? stays.Step + way * (stride / length) : goal.Step, MathF.IEEERemainder(stays.Yaw + Math.Clamp(rest, -55, 55), 360)));
    }

    // Whole walks to goals that move on the way, at three frame rates, hips and all.
    static void Walks(Action<string, bool, string> check, Func<float, float, float> r)
    {
        foreach (int fps in new[] { 30, 60, 144 })
        {
            float worst = 0, lift = 0, hips = 0, jump = 0;
            int steps = 0, arrived = 0;
            for (int walk = 0; walk < 200; walk++)
            {
                Foot[] old = [new(), new()], now = [new(), new()];
                int last = -1, lastNow = -1;
                float dt = 1f / fps, yaw = 0, turns = 0;
                Vector3 yawNow = default, turnsNow = default;
                var goal = new Stance(new(r(-1, 1), r(-.5f, 1)), r(-180, 180));
                for (int i = 0; i < 8 * fps; i++)
                {
                    if (i == fps && walk % 2 == 0) goal = new(goal.Step + new Vector2(r(-.2f, .2f), r(-.2f, .2f)), MathF.IEEERemainder(goal.Yaw + r(-60, 60), 360));
                    foreach (var foot in old) foot.OldStep(dt);
                    foreach (var foot in now) foot.NewStep(dt);
                    if (old[0].Done >= 1 && old[1].Done >= 1 && MathF.Max(old[0].At.To(goal), old[1].At.To(goal)) > .021f)
                    {
                        (last, var to) = OldNext(old[0].At, old[1].At, goal, .33f, last);
                        old[last].Go(to);
                        var next = BodyReach.NextStep(now[0].At.Place, now[1].At.Place, goal.Place, .33f, lastNow < 0 ? null : (MotionSide)lastNow);
                        lastNow = (int)next.Foot;
                        now[lastNow].Go(new(next.To.Step, next.To.Yaw / Degree));
                        steps++;
                    }
                    for (int f = 0; f < 2; f++)
                    {
                        worst = MathF.Max(worst, old[f].At.Off(now[f].At.Place));
                        lift = MathF.Max(lift, 1000 * MathF.Abs(old[f].Lift - now[f].Lift));
                    }
                    // The hips between them, round toward the goal on a spring.
                    var between = Stance.Between(old[0].At, old[1].At, .5f);
                    float aim = between.Yaw + Math.Clamp(MathF.IEEERemainder(goal.Yaw - between.Yaw, 360), -45, 45), gap = MathF.IEEERemainder(yaw - aim, 360);
                    float push = (turns + gap * 7.5f) * dt, fades = MathF.Exp(-7.5f * dt);
                    turns = (turns - push * 7.5f) * fades;
                    yaw = MathF.IEEERemainder(aim + (gap + push) * fades, 360);
                    var over = BodyReach.HipsBetween(now[0].At.Place, now[1].At.Place, goal.Yaw * Degree);
                    float to2 = over.Yaw / Degree;
                    var left = new Vector3(MathF.IEEERemainder(yawNow.X - to2, 360), 0, 0);
                    MotionMath.Spring(ref left, ref turnsNow, default, 7.5f, dt);
                    float was = yawNow.X;
                    yawNow.X = MathF.IEEERemainder(to2 + left.X, 360);
                    if (i > 0) jump = MathF.Max(jump, MathF.Abs(MathF.IEEERemainder(yawNow.X - was, 360)));
                    hips = MathF.Max(hips, MathF.Max(1000 * Vector2.Distance(between.Step, over.Step), MathF.Abs(MathF.IEEERemainder(yaw - yawNow.X, 360))));
                }
                if (MathF.Max(now[0].At.To(goal), now[1].At.To(goal)) < .022f) arrived++;
            }
            check($"standing: {steps} steps at {fps} frames a second are the ones there were", worst < .1f && lift < .01f && steps > 800 && arrived == 200,
                $"{worst:F4} mm or degrees, lift {lift:F4} mm, {arrived} of 200 there");
            check("...and the hips go round over them as they did", hips < .1f, $"{hips:F4} mm or degrees, at most {jump * fps:F0} degrees a second");
        }
    }

    // ---- one heel

    static void Heels(Action<string, bool, string> check, Func<float, float, float> r)
    {
        static Vector3 Normal(Vector3 v, Vector3 other) => v.LengthSquared() > 1e-10f ? Vector3.Normalize(v) : other;
        float worst = 0, turned = 0;
        int up = 0;
        for (int i = 0; i < 20000; i++)
        {
            float unit = r(.4f, 1.4f), much = r(0, 1);
            Vector3 ankle = new Vector3(r(-.15f, .15f), r(.04f, .1f), r(-.1f, .1f)) * unit, ball = ankle + new Vector3(r(-.05f, .05f), r(-.1f, .01f), r(-.05f, .14f)) * unit;
            var knee = ankle + new Vector3(r(-.05f, .05f), i % 5 == 0 ? r(-.1f, .3f) : .4f, r(-.05f, .2f)) * unit;
            var hip = i % 3 == 0 ? knee + (knee - ankle) * r(.9f, 1.1f) + new Vector3(0, 0, r(0, .02f)) : knee + new Vector3(r(-.1f, .1f), .4f, r(-.3f, .1f)) * unit;
            var (by, turn) = Old(hip, knee, ankle, ball, unit, much);
            var now = BodyReach.LiftHeel(hip, knee, ankle, ball, much, unit);
            worst = MathF.Max(worst, 1000 * Vector3.Distance(by, now.By));
            turned = MathF.Max(turned, Apart(turn, now.Turn) / Degree);
            if (now.By.Y > .005f) up++;
        }
        check("standing: one heel lifted as it was", worst < .01f && turned < .01f && up > 3000, $"{worst:F4} mm, {turned:F4} degrees, {up} up");

        static (Vector3, Quaternion) Old(Vector3 hip, Vector3 knee, Vector3 ankle, Vector3 ball, float unit, float much)
        {
            if (much <= 0) return (default, Quaternion.Identity);
            var foot = ball - ankle; var level = new Vector3(foot.X, 0, foot.Z);
            float flat = Math.Clamp((level.Length() - .8f * MathF.Abs(foot.Y + .05f * unit)) / (.03f * unit), 0, 1) * Math.Clamp(((knee.Y - ankle.Y) / unit - .18f) / .08f, 0, 1);
            if (flat <= 0) return (default, Quaternion.Identity);
            float cosine = Vector3.Dot(Normal(knee - hip, default), Normal(ankle - knee, default)), straight = Math.Clamp((cosine - .99f) * 100, 0, 1);
            much *= 1 - .3f * straight * straight * (1 - much * much);
            var turn = Quaternion.CreateFromAxisAngle(Normal(Vector3.Cross(Vector3.UnitY, level), Vector3.UnitX), much * flat * 25 * MathF.PI / 180);
            return (ball + Vector3.Transform(-foot, turn) - ankle, turn);
        }
    }

    static float Apart(Quaternion a, Quaternion b) => 2 * MathF.Asin(MathF.Min(1, .5f * MathF.Min((a - b).Length(), (a + b).Length()))) * 2;

    // ---- two people, a hand in a hand

    static void Holding(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0;
        int limited = 0;
        bool same = true;
        for (int i = 0; i < 20000; i++)
        {
            float floor = r(-2, 2);
            HoldingArm One() { float s = r(.4f, 1.5f); var at = new Vector3(r(-50, 50), floor, r(-50, 50)); return new(at + new Vector3(r(.1f, .2f), 1.34f, r(-.05f, .05f)) * s, at + new Vector3(0, .95f, 0) * s, r(.44f, .56f) * s); }
            HoldingArm one = One(), other = One();
            float width(HoldingArm a) => new Vector2(a.Shoulder.X - a.Middle.X, a.Shoulder.Z - a.Middle.Z).Length();
            float easy = width(one) + width(other) + .42f * (one.Length + other.Length);
            worst = MathF.Max(worst, MathF.Abs(easy - BodyReach.ApartFor(one, other)));
            var (a, b) = one.Length <= other.Length ? (one, other) : (other, one);
            float lowest = b.Shoulder.Y - .96f * b.Length, most = float.MaxValue;
            if (lowest > a.Shoulder.Y - .55f * a.Length)
            {
                float reach = .92f * a.Length, rise = Math.Clamp(lowest - a.Shoulder.Y, -reach, reach), outSmall = MathF.Sqrt(MathF.Max(reach * reach - rise * rise, 0)) * .6f;
                most = width(a) + outSmall + .12f * b.Length + width(b);
            }
            float? now = BodyReach.ApartAtMost(one, other);
            same &= now == null == (most == float.MaxValue) && BodyReach.ApartAtMost(other, one) == now;
            if (now is { } m) { limited++; worst = MathF.Max(worst, MathF.Abs(m - most)); }
        }
        check("standing: two people as far apart as they were", worst < 1e-5f && same && limited is > 1000 and < 19000, $"{worst * 1000:F4} mm, {limited} with a limit");
    }

    static void Reaches(Action<string, bool, string> check, Func<float, float, float> r)
    {
        int wrong = 0, byArm = 0, byLegs = 0;
        for (int i = 0; i < 40000; i++)
        {
            float size = i % 100 == 0 ? .05f : r(.4f, 1.5f), reach = .47f * size, stretch = r(1, 1.4f);
            Vector3 shoulder = new Vector3(i % 2 == 0 ? .14f : -.14f, 1.34f, -.03f) * size, local = new Vector3(r(-1, 1), r(-.4f, 2.2f), r(-1, 1)) * size;
            float distance = Vector3.Distance(shoulder, local);
            bool arm = distance <= reach * stretch + .06f, old = arm;
            if (!old)
            {
                float tall = shoulder.Y / 1.29f, flat = MathF.Sqrt(local.X * local.X + local.Z * local.Z);
                old = tall > .1f && local.Y > -.15f * tall && local.Y < shoulder.Y + reach && flat <= reach * .9f + .35f * tall;
            }
            if (BodyReach.InReach(shoulder, reach, local, stretch, .06f, legs: true) != old || BodyReach.InReach(shoulder, reach, local, stretch, .06f) != arm) wrong++;
            if (arm) byArm++; else if (old) byLegs++;
        }
        check("standing: in reach of a hand, by its arm or with the legs", wrong == 0 && byArm > 3000 && byLegs > 3000, $"{wrong} differ, {byArm} by the arm, {byLegs} with the legs");
    }

    // ---- the whole reach: from feet put back, wide or on the knees

    static void Leans(Action<string, bool, string> check, Func<float, float, float> r)
    {
        var skeleton = PosingTests.Read.Value.Idle.Rig;
        var rig = ReachRig.Prepare(skeleton);
        float far = 0, turned = 0, missed = 0, tipped = 0, kept = 0, most = 0;
        int refused = 0, second = 0, wrong = 0, knelt = 0;
        var moves = new ReachMove[BodyReach.MaxMoves];
        var misses = new ReachMiss[2];
        var oldMoves = new ReachMove[BodyReach.MaxMoves];
        var oldMisses = new ReachMiss[2];
        for (int i = 0; i < 3000; i++)
        {
            float size = new[] { .5f, .84f, 1, 1.3f }[i % 4];
            var model = rig.Rest.ToArray();
            for (int b = 0; b < model.Length; b++) model[b] = model[b] with { Position = model[b].Position * size };
            Vector3 left = model[rig.LeftShoulder].Position, right = model[rig.RightShoulder].Position, hips = model[rig.Body].Position;
            var goals = new List<ReachGoal>();
            if (i % 3 != 1) goals.Add(new(ReachPoint.LeftHand, left + new Vector3(r(-.2f, .3f), r(-.9f, .3f), r(.1f, .8f)) * size, Radius: .45f * size));
            if (i % 3 != 0) goals.Add(new(ReachPoint.RightHand, right + new Vector3(r(-.3f, .2f), r(-.9f, .3f), r(.1f, .8f)) * size, Radius: .45f * size));
            // Feet put by hand: back, apart, one up.
            Vector3 Put() => i % 2 == 0 ? default : new Vector3(r(-.8f, .8f), i % 5 == 0 ? r(0, .1f) : 0, r(-.35f, .1f));
            Vector3 l = Put(), rr = Put();
            var shift = new Vector2(l.X + rr.X, l.Z + rr.Z) / 2;
            FootTarget Pin(int bone, Vector3 off) => new(model[bone].Position + off * size, model[bone].Rotation);
            float drop = i % 4 == 1 ? r(0, .28f) : 0;
            bool kneel = i % 8 == 3, choose = drop == 0 && !kneel;
            float give = i % 6 < 3 ? .07f : .22f;
            var joints = new BackJoint[5];
            joints.AsSpan(0, 3).Fill(new((i % 7 == 0 ? 11 : 22) * Degree));
            joints[4] = new(55 * Degree);
            var toward = goals.Count == 1 ? goals[0].Target : (goals[0].Target + goals[1].Target) / 2;

            // As it was: the tilt, the legs, then the back once more.
            var root = MotionTransform.Identity with { Position = new Vector3(shift.X, 0, shift.Y) * size };
            float ankles = (model[rig.Left.Ankle].Position.Y + model[rig.Right.Ankle].Position.Y) / 2;
            if (shift != default)
            {
                var way = Vector2.Normalize(new(toward.X - hips.X, toward.Z - hips.Z));
                var tilt = Quaternion.CreateFromAxisAngle(new(way.Y, 0, -way.X), MathF.Min(38 * MathF.PI / 180, MathF.Atan2(MathF.Max(0, -Vector2.Dot(shift, way)) * size, MathF.Max(.1f, hips.Y - ankles))));
                var about = hips with { Y = ankles };
                root = root with { Position = root.Position + about - Vector3.Transform(about, tilt), Rotation = tilt };
            }
            var still = new ReachFrame(rig, model, MotionTransform.Identity, size);
            var tip = BodyReach.TipFromAnkles(still, shift, toward, hips);
            tipped = MathF.Max(tipped, MathF.Max(1000 * Vector3.Distance(tip.Position, root.Position), Apart(tip.Rotation, root.Rotation) / Degree));

            var frame = new ReachFrame(rig, model, root, size) { Left = Pin(rig.Left.Ankle, l), Right = Pin(rig.Right.Ankle, rr) };
            ReachResult Legs(ReachMove[] into, ReachMiss[] miss) => choose ? BodyReach.Solve(F(), goals.ToArray(), new(0, Drop: .55f, Sit: null), into, miss, joints: joints)
                : kneel ? BodyReach.Kneel(F(), new(0, 0, Drop: .28f), into) : BodyReach.Squat(F(), drop, true, into);
            ReachFrame F() => new(rig, model, root, size) { Left = Pin(rig.Left.Ankle, l), Right = Pin(rig.Right.Ankle, rr) };
            var result = Legs(oldMoves, oldMisses);
            float down = result.Next.Posture?.Drop ?? drop;
            var asked = root.Position + Vector3.Transform(hips - Vector3.UnitY * (down * size), root.Rotation);
            float extra = kneel ? 0 : MathF.Max(0, (asked.Y - result.Hips.Y) / size), sunk = MathF.Min(extra, give);
            var at = result.Hips + Vector3.UnitY * ((extra - sunk) * size);
            if (choose) most = MathF.Max(most, extra);
            int turns = choose ? result.MoveCount - BodyReach.LegMoves : 0;
            if (result.Found && (!choose || extra > sunk))
            {
                if (choose) second++;
                turns = BodyReach.BendBack(new(rig, model, root with { Position = at - Vector3.Transform(hips, root.Rotation) }, size), goals.ToArray(), oldMoves.AsSpan(BodyReach.LegMoves), oldMisses, joints);
            }

            var now = BodyReach.FinishReach(frame, Legs(moves, misses), kneel ? null : drop, give, goals.ToArray(), moves, misses, out float gave, joints);
            if (now.Found != (result.Found && turns > 0)) wrong++;
            if (!now.Found) { refused++; continue; }
            if (kneel) knelt++;
            far = MathF.Max(far, 1000 * Vector3.Distance(at, now.Hips));
            kept = MathF.Max(kept, 1000 * MathF.Abs(gave - sunk));
            if (now.MoveCount != BodyReach.LegMoves + turns) wrong++;
            for (int m = BodyReach.LegMoves; m < now.MoveCount; m++) turned = MathF.Max(turned, Apart(moves[m].Rotation, oldMoves[m].Rotation) / Degree);
            for (int m = 0; m < goals.Count; m++) missed = MathF.Max(missed, 1000 * Vector3.Distance(misses[m].Remaining, oldMisses[m].Remaining));
        }
        check("standing: tipped from the ankles as it was", tipped < .01f, $"{tipped:F4} mm or degrees");
        check("standing: what the back adds to the legs is what it was", wrong == 0 && far < .01f && kept < .01f && turned < .01f && missed < .01f && second > 50 && knelt > 100 && refused < 300,
            $"hips {far:F4} mm, turns {turned:F4} degrees, misses {missed:F4} mm, {second} with a second pass (up to {most * 1000:F0} mm lower than asked), {knelt} knelt, {refused} refused, {wrong} otherwise");
    }

    static void Refused(Action<string, bool, string> check)
    {
        var body = new StandBody(new(0, .95f, 0), new(.14f, 1.34f, 0), new(-.14f, 1.34f, 0), .47f, .47f);
        var nan = new Vector3(float.NaN, 1, 1);
        var moves = new ReachMove[BodyReach.MaxMoves];
        var misses = new ReachMiss[2];
        var a = new StandPlace(new(.1f, .2f), .3f);
        var b = new StandPlace(new(.3f, .1f), 3f);
        bool ok = BodyReach.StandFor(body, null, null) == default && BodyReach.StandFor(body, nan, null) == default && BodyReach.StandFor(body with { Unit = 0 }, Vector3.One, null) == default &&
            BodyReach.Step(a, b, 0, out float before) == a && BodyReach.Step(a, b, 1, out float after) == b && before == 0 && after == 0 && BodyReach.Step(a, b, float.NaN, out _) == a &&
            BodyReach.TipFromAnkles(default, new(.1f, .1f), Vector3.One, default).Rotation == Quaternion.Identity &&
            !BodyReach.FinishReach(default, default, 0, .1f, [], moves, misses, out _).Found;
        check("standing: nothing to go by, a step not begun or done, a frame that can't be read", ok, "");
        long had = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++)
        {
            var at = BodyReach.StandFor(body, new Vector3(.2f, 1, .6f + .001f * i), null);
            var next = BodyReach.NextStep(default, default, at, .33f, null);
            BodyReach.HipsBetween(next.To, default, at.Yaw);
            BodyReach.Step(default, next.To, .001f * i, out _);
        }
        had = GC.GetAllocatedBytesForCurrentThread() - had;
        check("standing: nothing allocated", had == 0, $"{had} bytes");
    }
}
