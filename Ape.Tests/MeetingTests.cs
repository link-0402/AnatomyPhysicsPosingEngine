using Ape.Posing;
using System.Numerics;

// Where two heads meet, a stance that's kept, hips that come down to both feet, a neck that stays. The sums below are copies of what the
// solvers replaced. They stay here, in no library, to hold the look.
static class MeetingTests
{
    const float Degree = MathF.PI / 180;
    static readonly ReachRig rig = ReachRig.Prepare(PosingTests.Read.Value.Idle.Rig);

    public static void Run(Action<string, bool, string> check)
    {
        var random = new Random(23);
        float R(float a, float b) => a + (b - a) * random.NextSingle();
        Meets(check, R);
        Stays(check, R);
        Settles(check, R);
        Necks(check, R);
        Seats(check, R);
        Refused(check);
    }

    static MotionTransform[] Body(float size)
    {
        var model = rig.Rest.ToArray();
        for (int b = 0; b < model.Length; b++) model[b] = model[b] with { Position = model[b].Position * size };
        return model;
    }

    static FootTarget Foot(MotionTransform[] model, int bone, Vector3 off = default) => new(model[bone].Position + off, model[bone].Rotation);
    static ReachFrame Stood(MotionTransform[] model, float size) => new(rig, model, MotionTransform.Identity, size) { Left = Foot(model, rig.Left.Ankle), Right = Foot(model, rig.Right.Ankle) };
    static float Apart(Quaternion a, Quaternion b) => 4 * MathF.Asin(MathF.Min(1, .5f * MathF.Min((a - b).Length(), (a + b).Length()))) / Degree;

    // ---- two heads

    static ReachFrame OldFaced(MotionTransform[] model, float size, Vector3 at, bool legs, float drop)
    {
        float yaw = legs && new Vector2(at.X, at.Z).LengthSquared() > .0025f * size * size ? Math.Clamp(MathF.Atan2(at.X, at.Z), -1.22f, 1.22f) : 0;
        var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, yaw);
        var hara = model[rig.Body].Position;
        return BodyReach.KneesAhead(new(rig, model, new(hara - Vector3.Transform(hara, turn), turn, Vector3.One), size) { Left = Foot(model, rig.Left.Ankle), Right = Foot(model, rig.Right.Ankle) }, drop);
    }

    static ReachBounds OldBounds(bool legs, bool tiptoe) => legs ? new(0, Rise: tiptoe ? .055f : 0, LevelHips: 1) : new(0, Drop: 0, Sit: null);

    record struct One(MotionTransform[] Model, float Size, Vector3 Lips, MotionTransform Root, bool Legs)
    {
        public readonly ReachResult Try(Vector3 meet, Vector3 faces, bool tiptoe, out Vector3 shortBy)
        {
            var inverse = Quaternion.Inverse(Root.Rotation);
            var at = Vector3.Transform(meet - Root.Position, inverse) / Root.Scale;
            var bounds = OldBounds(Legs, tiptoe);
            var result = BodyReach.Solve(OldFaced(Model, Size, at, Legs, bounds.Drop), [new(ReachPoint.HeadPoint, at, Lips, Vector3.Transform(faces, inverse))], bounds,
                new ReachMove[BodyReach.MaxMoves], new ReachMiss[2]);
            shortBy = Vector3.Transform(result.Remaining * Root.Scale, Root.Rotation);
            return result.Remaining.Length() <= .25f * Size ? result : default;
        }
        public readonly MeetingBody Now => new(Stood(Model, Size), Legs ? new(0, Rise: .055f, LevelHips: 1) : new(0, Drop: 0, Sit: null), Lips, Root, Legs ? 1.22f : 0);
        public readonly Vector3 Mouth => Root.Position + Vector3.Transform((Model[rig.Back[4]].Position + Vector3.Transform(Lips, Model[rig.Back[4]].Rotation)) * Root.Scale, Root.Rotation);
    }

    static MeetingSpot? OldMeet(One one, One other, Vector3 from, Vector3 to)
    {
        float heightA = one.Mouth.Y, heightB = other.Mouth.Y;
        var across = (to - from) with { Y = 0 };
        float gap = MathF.Max(across.Length(), .02f), difference = heightA - heightB, low = MathF.Min(heightA, heightB);
        var along = across.LengthSquared() > 1e-10f ? Vector3.Normalize(across) : Vector3.UnitZ;
        int tiptoe = difference < -.03f ? 1 : difference > .03f ? 2 : 0, count = MathF.Abs(difference) < .01f ? 3 : 21, next = 0;
        float slope = Math.Clamp(.8f * MathF.Atan2(difference, gap), -32f * MathF.PI / 180f, 32f * MathF.PI / 180f);
        var faces = along * MathF.Cos(slope) - Vector3.UnitY * MathF.Sin(slope);
        float shortBest = float.PositiveInfinity, least = float.PositiveInfinity;
        MeetingSpot best = default;
        Vector3 correction = default;
        while (next < count + 2)
        {
            int i = next++;
            float fx = .3f + .2f * (i % 3), height = low + MathF.Abs(difference) * (i / 3) / 6f;
            if (i >= count)
            {
                fx = Math.Clamp(best.Share - Vector3.Dot(correction, along) / gap, .3f, .7f);
                height = best.Height - correction.Y;
                correction = default;
            }
            var meet = Vector3.Lerp(from, to, fx) with { Y = height };
            var a = one.Try(meet, faces, tiptoe == 1, out var missA);
            var b = other.Try(meet, -faces, tiptoe == 2, out var missB);
            if (a.Found && b.Found)
            {
                float shortfall = MathF.Max(0f, Vector3.Distance(missA, missB) - .02f), cost = a.Cost + b.Cost;
                if (shortfall < shortBest || shortfall == shortBest && cost < least)
                {
                    (shortBest, least, correction) = (shortfall, cost, (missA + missB) * .5f);
                    best = new(fx, height, slope, tiptoe, a.Next, b.Next);
                }
            }
            if (next >= count && (!float.IsFinite(least) || correction.LengthSquared() < .001f * .001f)) break;
        }
        return float.IsFinite(least) ? best : null;
    }

    static void Meets(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0;
        int wrong = 0, met = 0, down = 0, up = 0, longest = 0, none = 0;
        for (int i = 0; i < 150; i++)
        {
            float a = r(.7f, 1.25f), b = i % 5 == 0 ? a : r(.7f, 1.25f), turn = r(-3, 3);
            var at = new Vector3(r(-90, 90), r(-3, 3), r(-90, 90));
            var facing = Quaternion.CreateFromAxisAngle(Vector3.UnitY, turn);
            var one = new One(Body(a), a, new(0, .02f * a, .1f * a), new(at, facing, new(r(.95f, 1.05f))), i % 7 != 3);
            var other = new One(Body(b), b, new(0, .02f * b, .1f * b), new(at + Vector3.Transform(new Vector3(r(-.2f, .2f), 0, i % 10 == 9 ? r(1.2f, 2.2f) : r(.3f, .8f)), facing),
                facing * Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI + r(-.5f, .5f)), Vector3.One), i % 7 != 5);
            var was = OldMeet(one, other, one.Mouth, other.Mouth);
            var search = MeetingSearch.Between(one.Mouth, other.Mouth, one.Mouth.Y, other.Mouth.Y);
            int calls = 1;
            // With no time left it takes one spot a call.
            while (!BodyReach.Meet(one.Now, other.Now, ref search, i % 2 == 0 ? 0 : float.PositiveInfinity)) calls++;
            longest = Math.Max(longest, calls);
            if (search.Found != (was != null) || i % 2 == 1 && calls != 1) { wrong++; continue; }
            if (was is not { } old) { none++; continue; }
            met++;
            var now = search.Best;
            worst = MathF.Max(worst, MathF.Max(1000 * MathF.Abs(old.Height - now.Height), MathF.Max(100 * MathF.Abs(old.Share - now.Share), MathF.Abs(old.Slope - now.Slope) / Degree)));
            if (old.Rising != now.Rising || !Same(old.First.Posture, now.First.Posture) || !Same(old.Second.Posture, now.Second.Posture)) wrong++;
            if (now.First.Posture is { } p && (p.Drop > 0 || p.Sit != null) || now.Second.Posture is { } q && (q.Drop > 0 || q.Sit != null)) down++;
            if (now.First.Posture is { Rise: > 0 } || now.Second.Posture is { Rise: > 0 }) up++;
        }
        check("meeting: two heads meet where they did", wrong == 0 && worst < .01f && met > 100 && none > 3 && down > 15 && up > 10 && longest is > 3 and <= 23,
            $"{worst:F4} mm, percent or degrees, {met} met, {down} went down, {up} up on the toes, {none} too far, {wrong} otherwise, {longest} calls at most");

        static bool Same(ReachPosture? a, ReachPosture? b) => a is { } x && b is { } y && x.Sit.HasValue == y.Sit.HasValue &&
            MathF.Abs(x.Drop - y.Drop) + MathF.Abs(x.Rise - y.Rise) + MathF.Abs((x.Sit ?? 0) - (y.Sit ?? 0)) + MathF.Abs(x.KneeAhead - y.KneeAhead) < 1e-4f;
    }

    // ---- a stance that's kept

    static ReachPosture OldKnees(in ReachPosture p) => p.Sit is { } sit ? p with { KneeWidth = Width(sit, p.Spread), LevelHips = 1 } : p;
    static float Width(float sit, float spread) => spread > 0 ? 2 * spread : float.Lerp(.16f, .24f, Math.Clamp(sit, 0, 1));

    static ReachResult OldChoose(MotionTransform[] model, float size, ReachGoal[] goals, in ReachBounds bounds, ReachState previous, float room, bool touching, out ReachState choice)
    {
        var moves = new ReachMove[BodyReach.MaxMoves];
        var misses = new ReachMiss[2];
        ReachResult trial = default;
        var search = previous;
        float GoalAhead() { float ahead = float.PositiveInfinity; foreach (var goal in goals) ahead = MathF.Min(ahead, goal.Target.Z / size); return ahead; }
        if (previous.Posture is { } kept && (kept.Sit == null || kept.Spread == bounds.Spread && (kept.Spread > 0f || kept.KneeAhead <= MathF.Max(0f, GoalAhead() - .02f) + .03f)))
        {
            var trialBounds = kept.Spread > 0f && kept.KneeAhead <= bounds.KneeAhead + .06f ? bounds with { KneeAhead = kept.KneeAhead } : bounds;
            trial = Furthest(BodyReach.SolvePosture(Stood(model, size), goals, trialBounds, OldKnees(kept), moves, misses, previous));
            if (trial.Found && trial.Remaining.Length() <= room * size) { choice = previous; return trial; }
            if (touching) search = new(previous.LeftPole, previous.RightPole);
        }
        var result = Furthest(BodyReach.Solve(Stood(model, size), goals, bounds, moves, misses, search));
        if (trial.Found && previous.Posture is { } was && result.Next.Posture is { } next && next != was && was.Sit.HasValue == next.Sit.HasValue && (was.Rise > 0) == (next.Rise > 0) &&
            MathF.Abs(was.KneeAhead - next.KneeAhead) <= .03f && Vector3.Distance(trial.Hips, result.Hips) <= .03f * size && trial.Remaining.Length() <= result.Remaining.Length() + .02f * size)
        {
            choice = previous;
            return trial;
        }
        choice = result.Next;
        return result;

        ReachResult Furthest(in ReachResult result)
        {
            if (!result.Found || goals.Length < 2) return result;
            return result with { Remaining = misses[misses[0].Remaining.Length() >= misses[1].Remaining.Length() ? 0 : 1].Remaining };
        }
    }

    static void Stays(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0;
        int wrong = 0, kept = 0, changed = 0, moved = 0, knelt = 0;
        var moves = new ReachMove[BodyReach.MaxMoves];
        var misses = new ReachMiss[2];
        for (int run = 0; run < 120; run++)
        {
            float size = r(.6f, 1.3f);
            var model = Body(size);
            bool hands = run % 3 == 0, lick = run % 4 == 1 && !hands;
            var spot = new Vector3(r(-.2f, .2f), r(.3f, 1.6f), r(.3f, .7f)) * size;
            ReachState was = default, now = default;
            bool touching = false;
            for (int step = 0; step < 30; step++)
            {
                spot += new Vector3(r(-.01f, .01f), r(-.05f, .05f), r(-.02f, .02f)) * size;
                ReachGoal[] goals = hands ? [new(ReachPoint.LeftHand, spot + new Vector3(.15f, 0, 0) * size, Radius: .45f * size), new(ReachPoint.RightHand, spot - new Vector3(.15f, .1f, 0) * size, Radius: .45f * size)]
                    : [new(ReachPoint.HeadPoint, spot, new(0, .02f * size, .1f * size))];
                var bounds = lick ? new ReachBounds(0, KneeAhead: Math.Clamp(spot.Z / size + .11f, 0, .7f), Spread: .27f, PreferredSit: 58 * Degree, FromBelow: true, LevelHips: 1) : new ReachBounds(0, Rise: hands ? 0 : .055f, LevelHips: 1);
                float room = (hands ? .002f : .03f) + (touching ? .02f : 0);
                var before = now.Posture;
                var old = OldChoose(model, size, goals, bounds, was, room, touching, out was);
                var result = BodyReach.Solve(Stood(model, size), goals, bounds, new ReachStay(now.Posture is { } p ? OldKnees(p) : default, room, Lost: touching), moves, misses, now);
                now = result.Next;
                if (result.Found != old.Found || was != now) { wrong++; break; }
                if (!result.Found) break;
                worst = MathF.Max(worst, 1000 * MathF.Max(Vector3.Distance(old.Hips, result.Hips), Vector3.Distance(old.Remaining, result.Remaining)));
                // The moves are the ones of the stance it says.
                Span<ReachMove> again = new ReachMove[BodyReach.MaxMoves];
                var bones = OldKnees(now.Posture!.Value);
                float hips = 1000 * Vector3.Distance(model[rig.Body].Position + moves[0].Translation, result.Hips);
                worst = MathF.Max(worst, hips);
                if (step > 0) { if (before == now.Posture) kept++; else changed++; }
                if (bones.Sit != null) knelt++;
                touching = result.Remaining.Length() <= room * size;
                moved++;
            }
        }
        check("meeting: a stance is kept and left as it was", wrong == 0 && worst < .01f && kept > 500 && changed > 50 && knelt > 200,
            $"{worst:F4} mm, {kept} kept, {changed} changed, {knelt} knelt, of {moved}, {wrong} otherwise");
    }

    // ---- down till both feet are reached

    static void Settles(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0;
        int lowered = 0, drawn = 0, given = 0, wrong = 0;
        for (int i = 0; i < 40000; i++)
        {
            float size = r(.6f, 1.3f), was = i % 3 == 0 ? 0 : r(0, .2f) * size, dt = i % 50 == 0 ? .2f : r(.004f, .04f), most = i % 11 == 0 ? 0 : r(0, .25f) * size;
            bool full = i % 2 == 0, stepping = full && i % 4 == 0;
            var model = Body(size);
            var turn = Quaternion.CreateFromYawPitchRoll(r(-.3f, .3f), r(-.3f, .3f), r(-.1f, .1f));
            float far = i % 5 == 0 ? .9f : .3f;
            Vector3 Off() => new Vector3(r(-far, far), r(-.05f, .05f), r(-far, far)) * size;
            Vector3 l = model[rig.Left.Ankle].Position + Off(), rr = model[rig.Right.Ankle].Position + Off(), hips = model[rig.Body].Position + new Vector3(r(-.1f, .1f), r(-.1f, .06f), r(-.1f, .1f)) * size;
            bool put = i % 6 == 0;
            float stride = stepping ? r(0, .5f) * size : 0, liftL = stepping ? r(0, .07f) * size : 0, liftR = stepping ? r(0, .07f) * size : 0;
            var at = new[] { l, rr };
            var oldHips = hips;
            float old = OldLetDown(model, size, was, most, full, put, stepping ? [liftL, liftR] : null, .25f * stride * stride, dt, turn, ref oldHips, at);
            SettleFoot left = new(l, liftL, put), right = new(rr, liftR);
            var newHips = hips;
            float now = BodyReach.Settle(new(rig, model, MotionTransform.Identity, size), turn, most, full, stepping ? stride : null, ref newHips, ref left, ref right, was, dt);
            worst = MathF.Max(worst, 1000 * MathF.Max(MathF.Abs(old - now), MathF.Max(Vector3.Distance(oldHips, newHips), MathF.Max(Vector3.Distance(at[0], left.At), Vector3.Distance(at[1], right.At)))));
            if (now > 0) lowered++;
            if (newHips != hips) drawn++;
            if (left.At != l) given++;
            if (now > most || !float.IsFinite(now)) wrong++;
        }
        check("meeting: hips come down to both feet as they did", worst < .01f && wrong == 0 && lowered > 10000 && drawn > 1000 && given > 200, $"{worst:F4} mm, {lowered} lowered, {drawn} drawn over, {given} feet left behind, {wrong} too low");
    }

    static float OldLetDown(MotionTransform[] model, float unit, float was, float limit, bool leant, bool putLeft, float[]? lifts, float halfStrideSquared, float dt, Quaternion turn, ref Vector3 hips, Vector3[] at)
    {
        float down = 0;
        for (int side = 0; side < 2; side++)
        {
            var leg = side == 0 ? rig.Left : rig.Right;
            Vector3 hipAt = model[leg.Thigh].Position, kneeAt = model[leg.Knee].Position, footAt = model[leg.Ankle].Position;
            var hip = hips + Vector3.Transform(hipAt - model[rig.Body].Position, turn);
            var line = at[side] - hip;
            float length = Vector3.Distance(hipAt, kneeAt) + Vector3.Distance(kneeAt, footAt), most = leant ? length : MathF.Max(length * .995f, Vector3.Distance(hipAt, footAt));
            float flat = line.X * line.X + line.Z * line.Z, high = MathF.Max(0, -line.Y - limit);
            if (leant && flat > 0 && flat + high * high > length * length)
            {
                float part = MathF.Sqrt(MathF.Max(0, length * length - high * high) / flat);
                var past = new Vector3(line.X, 0, line.Z) * (1 - part);
                if (putLeft && side == 0) at[side] -= past; else hips += past;
            }
            down = MathF.Max(down, -line.Y + (lifts?[side] ?? 0) - MathF.Sqrt(MathF.Max(0, most * most - flat - halfStrideSquared)));
        }
        down = MathF.Min(down, limit);
        if (lifts != null && down > was) return down;
        float low = float.Lerp(was, down, 1 - MathF.Exp(-Math.Clamp(dt, 0, .1f) * (down > was ? 20 : 10)));
        if (!leant && low <= down + .002f * unit || MathF.Abs(low - down) < 1e-4f * unit) return down;
        return MathF.Min(low, limit);
    }

    // ---- the neck, and the control's level

    static void Necks(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0, turned = 0;
        for (int i = 0; i < 5000; i++)
        {
            var model = Body(1);
            var neck = model[rig.Back[3]];
            var was = neck with { Position = neck.Position + new Vector3(r(-.05f, .05f), r(-.05f, .05f), r(-.05f, .05f)), Rotation = Quaternion.CreateFromYawPitchRoll(r(-.4f, .4f), r(-.4f, .4f), r(-.4f, .4f)) * neck.Rotation };
            float weight = r(0, 1);
            var moves = new ReachMove[1];
            int count = BodyReach.RestoreNeck(new(rig, model, MotionTransform.Identity, 1), was, weight, moves);
            var by = Quaternion.Slerp(Quaternion.Identity, Quaternion.Normalize(was.Rotation * Quaternion.Inverse(neck.Rotation)), weight);
            worst = MathF.Max(worst, count == 1 && moves[0].Bone == rig.Back[3] ? 1000 * Vector3.Distance(moves[0].Translation, (was.Position - neck.Position) * weight) : 1000);
            turned = MathF.Max(turned, Apart(by, moves[0].Rotation));
        }
        check("meeting: a neck goes back as it did", worst < .001f && turned < .01f, $"{worst:F4} mm, {turned:F4} degrees");
    }

    static void Seats(Action<string, bool, string> check, Func<float, float, float> r)
    {
        float worst = 0, back = 0;
        for (int i = 0; i < 5000; i++)
        {
            float size = r(.6f, 1.3f), most = 68 * Degree, thigh = .42f * size, knee = .055f * size, stood = r(.8f, .95f) * size, squat = stood - .55f * size, height = r(squat - .3f * size, stood);
            float Sit(float hip) => MathF.Min(most, MathF.Acos(Math.Clamp((hip - knee) / thigh, -1, 1)));
            float old = Math.Clamp((Sit(height) - Sit(squat)) / MathF.Max(most - Sit(squat), .01f), 0, 1), now = BodyReach.SeatForHeight(height, squat, knee, thigh, most);
            worst = MathF.Max(worst, MathF.Abs(old - now));
            // And the way there: a seat gives the height that gives the seat.
            float seat = r(0, 1), angle = float.Lerp(Sit(squat), most, seat);
            back = MathF.Max(back, MathF.Abs(BodyReach.SeatForHeight(knee + thigh * MathF.Cos(angle), squat, knee, thigh, most) - seat));
        }
        check("meeting: how far down a kneel has sat is what it was", worst < 1e-5f && back < 2e-3f, $"{worst:F6} of the way, back {back:F5}");
    }

    static void Refused(Action<string, bool, string> check)
    {
        var model = Body(1);
        var moves = new ReachMove[BodyReach.MaxMoves];
        var misses = new ReachMiss[2];
        var hips = new Vector3(0, 1, 0);
        SettleFoot left = default, right = default;
        var search = MeetingSearch.Between(new(0, 1.4f, 0), new(0, 1.4f, .3f), 1.4f, 1.4f);
        bool over = BodyReach.Meet(default, default, ref search, float.PositiveInfinity);
        bool ok = over && !search.Found && BodyReach.Settle(default, Quaternion.Identity, .1f, true, null, ref hips, ref left, ref right, .1f, .01f) == 0 && hips == new Vector3(0, 1, 0) &&
            BodyReach.RestoreNeck(default, MotionTransform.Identity, 1, moves) == 0 && BodyReach.RestoreNeck(Stood(model, 1), MotionTransform.Identity, 0, moves) == 0 &&
            !BodyReach.Solve(default, [new(ReachPoint.HeadPoint, Vector3.One)], new(0), new ReachStay(default, .01f), moves, misses, default).Found;
        check("meeting: nothing to go by, nothing done", ok, "");
        var a = new One(model, 1, new(0, .02f, .1f), MotionTransform.Identity, true);
        var b = a with { Root = new(new(0, 0, .5f), Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI), Vector3.One) };
        ReachGoal[] goal = [new(ReachPoint.HeadPoint, new(0, 1.1f, .4f), new(0, .02f, .1f))];
        ReachState kept = default;
        long had = 0;
        for (int i = 0; i < 40; i++)
        {
            if (i == 20) had = GC.GetAllocatedBytesForCurrentThread();
            search = MeetingSearch.Between(a.Mouth, b.Mouth, a.Mouth.Y, b.Mouth.Y + .1f);
            while (!BodyReach.Meet(a.Now, b.Now, ref search)) { }
            kept = BodyReach.Solve(Stood(model, 1), goal, new(0), new ReachStay(kept.Posture ?? default, .03f), moves, misses, kept).Next;
            BodyReach.Settle(Stood(model, 1), Quaternion.Identity, .1f, true, null, ref hips, ref left, ref right, .1f, .01f);
            BodyReach.RestoreNeck(Stood(model, 1), MotionTransform.Identity, 1, moves);
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - had;
        check("meeting: nothing allocated", bytes == 0, $"{bytes} bytes");
    }
}
