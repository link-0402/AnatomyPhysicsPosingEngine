using Ape.Posing;
using System.Numerics;

static partial class BodyReachTests
{
    static float ApartDegrees(Quaternion a, Quaternion b)
    {
        var q = a * Quaternion.Conjugate(b);
        return (360 / MathF.PI) * MathF.Atan2(new Vector3(q.X, q.Y, q.Z).Length(), MathF.Abs(q.W));
    }

    static void Contacts(Action<string, bool, string> check, PoseRig skeleton, ReachRig rig, Vector3 lips)
    {
        var frame = new ReachFrame(rig, rig.Rest, MotionTransform.Identity);
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.BackMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        var held = new ReachGoal(ReachPoint.HeadPoint, new(.03f, 1.32f, .34f), lips, Vector3.UnitZ)
            { Travel = Vector3.Zero, Bow = 0, Tilt = new(.04f, -.06f, .12f) };
        bool valid = true;
        float miss = 0, nod = 0, angle = 0, step = 0;
        var last = new Quaternion[5];
        foreach (var root in new[] { MotionTransform.Identity, new MotionTransform(new(1, 2, 3),
            Quaternion.CreateFromYawPitchRoll(.4f, -.2f, .1f), new(.8f, 1.6f, 1.1f)) })
        {
            var scaled = new ReachFrame(rig, rig.Rest, root);
            var fixedTurn = Quaternion.Identity;
            for (int i = 0; i <= 120; i++)
            {
                var shift = .04f * MathF.Sin(i * MathF.Tau / 60) * new Vector3(.1f, 0, 1);
                var target = scaled.ToWorld(held.Target + shift);
                var goal = held with { Target = target, Travel = target - scaled.ToWorld(held.Target),
                    Facing = Vector3.Transform(Vector3.UnitZ, root.Rotation) };
                int n = BodyReach.BendBack(scaled, [goal], moves, misses);
                var pose = Apply(skeleton, rig.Rest, moves[..n]);
                var head = pose[rig.Back[4]];
                var at = scaled.ToWorld(head.Position + Vector3.Transform(lips, head.Rotation));
                valid &= n == 5 && Near(at, misses[0].At) && Near(target - at, misses[0].Remaining) &&
                    Planted(rig.Left, rig.Rest, pose) && Planted(rig.Right, rig.Rest, pose);
                if (i == 0) fixedTurn = head.Rotation;
                nod = MathF.Max(nod, ApartDegrees(head.Rotation, fixedTurn));
                miss = MathF.Max(miss, Vector3.Distance(target, at));
                for (int j = 0; j < n; j++)
                {
                    if (i > 0) step = MathF.Max(step, ApartDegrees(last[j], moves[j].Rotation));
                    last[j] = moves[j].Rotation;
                    angle = MathF.Max(angle, ApartDegrees(Quaternion.Identity, last[j]));
                }
            }
        }
        check("contact follows a tilted point in world space with the face steady and feet planted",
            valid && miss < .003f && nod < .1f && angle < 42.01f && step < 4,
            $"miss {1000 * miss:F2} mm, nod {nod:F2}, most {angle:F2}, step {step:F2} degrees");

        float jump = 0, neck = 0, headStep = 0;
        string why = "";
        foreach (float y in new[] { 1.15f, 1.25f, 1.35f, 1.42f, 1.48f })
        foreach (float x in new[] { 0f, .08f, .25f })
        {
            var previous = Quaternion.Identity;
            for (int i = 0; i <= 320; i++)
            {
                var goal = held with { Target = new Vector3(x, y, .12f + i * .002f), Tilt = default };
                int n = BodyReach.BendBack(frame, [goal], moves, misses);
                valid &= n == 5 && float.IsFinite(misses[0].Remaining.LengthSquared());
                var now = Quaternion.Identity;
                for (int j = 0; j < n; j++)
                {
                    if (i > 0)
                    {
                        float delta = ApartDegrees(last[j], moves[j].Rotation);
                        if (delta > jump) { jump = delta; why = $"{goal.Target} joint {j}"; }
                    }
                    last[j] = moves[j].Rotation;
                    now = last[j] * now;
                }
                if (i > 0) headStep = MathF.Max(headStep, ApartDegrees(previous, now));
                previous = now;
                neck = MathF.Max(neck, ApartDegrees(Quaternion.Identity, last[4] * last[3]));
            }
        }
        check("moving contact through full extension stays bounded and continuous",
            valid && neck <= 76.01f && jump < 5 && headStep < 5,
            $"neck {neck:F2}, step {jump:F2} at {why}, head {headStep:F2}");

        var follow = new ContactMotion();
        var lastChest = Quaternion.Identity;
        float bent = 0, drift = 0, moved = 0;
        valid = true;
        for (int i = 0; i < 180; i++)
        {
            float phase = i * MathF.Tau / 60;
            var travel = new Vector3(0, 0, .04f * MathF.Sin(phase));
            var goal = held with { Target = new Vector3(.001f * MathF.Cos(phase), 1.35f, .33f) + travel, Travel = travel };
            int n = follow.Follow(frame, goal, moves, misses);
            valid &= n == BodyReach.BackMoves;
            var chest = moves[2].Rotation * moves[1].Rotation * moves[0].Rotation;
            if (i > 0) moved = MathF.Max(moved, ApartDegrees(lastChest, chest));
            lastChest = chest;
            bent = MathF.Max(bent, ApartDegrees(moves[4].Rotation * moves[3].Rotation, Quaternion.Identity));
            drift = MathF.Max(drift, misses[0].Remaining.Length());
        }
        check("the back continues through repeated strokes near the body's centre line",
            valid && moved < 8 && bent <= 76.01f && drift < .005f,
            $"miss {1000 * drift:F2} mm, step {moved:F2}, neck {bent:F2} degrees");

        foreach (int fps in new[] { 30, 60, 144 })
        {
            var change = new ContactMotion();
            float perSecond = 0, landed = 0;
            bool followed = true;
            for (int i = 0; i <= fps; i++)
            {
                var goal = i == 0 ? held with { Target = new(-.20f, 1.24f, .32f) } : held;
                int n = change.Follow(frame, goal, moves, misses, seconds: 1f / fps);
                followed &= n == BodyReach.BackMoves;
                var turn = Quaternion.Identity;
                for (int j = 0; j < n; j++)
                {
                    turn = moves[j].Rotation * turn;
                    if (i > 0) perSecond = MathF.Max(perSecond, fps * ApartDegrees(last[j], turn));
                    last[j] = turn;
                }
                if (i * 2 >= fps) landed = MathF.Max(landed, misses[0].Remaining.Length());
            }
            check($"moving to a new contact at {fps} fps shares the turn and arrives",
                followed && perSecond <= 361 && landed < .003f,
                $"{perSecond:F2} degrees/s, {1000 * landed:F2} mm");
        }

        long start = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++) follow.Follow(frame, held, moves, misses);
        long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
        check("following a moving contact allocates nothing", bytes == 0, $"{bytes} bytes");
        var invalid = held with { Travel = new Vector3(float.NaN) };
        bool failed = BodyReach.BendBack(frame, [invalid], moves, misses) == 0 && follow.Follow(frame, invalid, moves, misses) == 0;
        Span<ReachMove> fresh = stackalloc ReachMove[BodyReach.BackMoves];
        check("a bad contact clears the bend before the next request", failed &&
            follow.Follow(frame, held, moves, misses) == 5 && BodyReach.BendBack(frame, [held], fresh, misses) == 5 &&
            moves.SequenceEqual(fresh), "");

        var pivot = new Vector3(0, 1.1f, .45f);
        var waist = new Vector3(0, .65f, 0);
        var headAt = new Vector3(0, 1.08f, .05f);
        var entry = headAt + new Vector3(0, -.03f, .08f);
        var line = BodyReach.ContactLine(waist, headAt, entry, pivot, .1f);
        var straight = Vector3.Normalize(entry - pivot);
        float Reach(Vector3 way) => Vector3.Distance(waist, pivot + way * .1f - (entry - headAt));
        check("the line pivots towards a fixed crouch without changing the requested depth",
            MathF.Abs(line.Length() - 1) < 1e-5f && Reach(line) < Reach(straight) &&
            Near(BodyReach.ContactLine(waist, headAt, entry, pivot, Vector3.Distance(entry, pivot)), straight),
            $"reach {Reach(straight):F3} to {Reach(line):F3}");
        var level = BodyReach.KneelingLine(Vector3.UnitX, .3f, .15f, .45f, .1f, new(.08f, -.02f));
        var down = BodyReach.KneelingLine(Vector3.UnitX, .65f, .15f, .45f, .1f, new(.08f, -.02f));
        check("a level approach up close inclines for a high pivot from the knees",
            level == Vector3.UnitX && down.X > .49f && down.Y < -.5f && MathF.Abs(down.Length() - 1) < 1e-5f, $"{level} to {down}");
        var nearby = BodyReach.KneelingLine(Vector3.UnitX, .3f, .15f, .45f, .1f, new(.08f, -.02f), alreadyLow: true);
        check("already on the knees the nearer pivot also inclines without a new stance",
            nearby.Y < -.5f && nearby.X > .49f && MathF.Abs(nearby.Length() - 1) < 1e-5f, $"{nearby}");
        var mouth = new Vector2(.062f, -.032f);
        check("a higher pivot outside the pitch limit leaves room to squat instead",
            BodyReach.FitsKneeling(.081f, .125f, mouth) && !BodyReach.FitsKneeling(.127f, .1f, mouth), $"{mouth}");
        var meet = BodyReach.MeetLow(entry, pivot);
        check("with fixed legs the lower head need not reach up",
            Near(meet, BodyReach.MeetLow(pivot, entry)) && meet.Y == entry.Y && MathF.Abs(meet.Z - .29f) < 1e-5f, $"{meet}");
    }

    static void CloserKnees(Action<string, bool, string> check, in ReachFrame frame, Vector3 lips)
    {
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        var goal = new ReachGoal(ReachPoint.HeadPoint, new(0, 1f, .62f), lips, Vector3.UnitZ);
        var back = BodyReach.Solve(frame, [goal], new ReachBounds(0), moves, misses);
        var allowed = new ReachBounds(0, KneeAhead: .6f);
        var near = BodyReach.Solve(frame, [goal], allowed, moves, misses);
        var limit = BodyReach.Solve(frame, [goal], allowed with { KneeStop = .2f }, moves, misses);
        check("room ahead lets the knees come closer without forcing them apart",
            back.Found && near.Found && limit.Found && near.Next.Posture is { KneeAhead: > .12f and <= .6f, Spread: 0 } &&
            limit.Next.Posture?.KneeAhead <= .2f && near.Remaining.Length() < back.Remaining.Length(),
            $"miss {back.Remaining.Length():F3} to {near.Remaining.Length():F3}, {near.Next.Posture}");
        var joints = new BackJoint[5];
        int i = 0;
        foreach (var (tilt, room) in new[] { (14, 25), (-16, 5), (19, 5), (-16, 15), (-46, 15) })
            joints[i++] = new(room * MathF.PI / 180, Quaternion.CreateFromAxisAngle(Vector3.UnitX, tilt * MathF.PI / 180));
        var spread = new ReachBounds(0, Spread: .27f, KneeAhead: .56f, PreferredSit: 58 * MathF.PI / 180, FromBelow: true);
        var high = goal with { Target = new Vector3(0, 1.10f, .45f), Bow = 0, Travel = Vector3.Zero };
        var upright = BodyReach.Solve(frame, [high], spread, moves, misses, joints: joints);
        var settled = upright.Next.Posture.GetValueOrDefault();
        var sway = high with { Target = high.Target + Vector3.UnitZ * .005f };
        var kept = BodyReach.Solve(frame, [sway], spread, new ReachStay(settled, .02f), moves, misses, upright.Next, joints);
        check("a high contact needs the height of knees under the hips, kept through sway",
            upright.Found && settled.Sit == 0 && MathF.Abs(settled.Spread - .085f) < .001f &&
            kept.Found && kept.Next == upright.Next && kept.Remaining.Length() < .001f,
            $"{settled}, remaining {kept.Remaining.Length() * 1000:F2} mm");
        OnTheWayDown(check, frame);
    }

    static void OnTheWayDown(Action<string, bool, string> check, in ReachFrame frame)
    {
        Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        ReadOnlySpan<ReachGoal> hips = [new(ReachPoint.Hips, default)];
        var bounds = new ReachBounds(0, Spread: .27f, KneeAhead: .5f);
        var kneel = new ReachPosture(Sit: .85f, KneeAhead: .37f, Spread: .27f, LevelHips: 1);
        var going = new ReachPosture(Sit: .1f, KneeAhead: .1f, LevelHips: 1);
        foreach (var start in new[] { default, new ReachPosture(Drop: .24f), going })
        {
            var glide = default(ReachGlide);
            var at = BodyReach.Glide(frame, hips, bounds, start, start == going ? .38f : .91f, moves, misses, ref glide);
            glide.LowerTo(kneel);
            var same = BodyReach.Glide(frame, hips, bounds, kneel, 0, moves, misses, ref glide);
            bool good = at.Found && same.Found && glide.Posture == kneel && !glide.Releasing &&
                Vector3.Distance(at.Hips, same.Hips) < .001f;
            var stop = glide;
            float step = 0;
            for (int i = 0; i < 120; i++)
            {
                var now = BodyReach.Glide(frame, hips, bounds, kneel, .01f, moves, misses, ref glide);
                step = MathF.Max(step, Vector3.Distance(now.Hips, at.Hips));
                good &= now.Found && now.Hips.Y <= same.Hips.Y + .001f;
                at = now;
            }
            glide.LowerTo(going);
            check($"a hip reach continues down without standing from {start}", good && step < .035f &&
                glide.Progress == 1 && glide.Posture == kneel, $"initial {same.Hips}, step {1000 * step:F2} mm");

            var last = same;
            for (int i = 0; i < 120; i++)
            {
                var now = BodyReach.Glide(frame, i < 5 ? hips : [], bounds, kneel, .01f, moves, misses, ref stop);
                good &= now.Found && Vector3.Distance(now.Hips, last.Hips) < .035f;
                last = now;
                if (stop.Progress == 0) break;
            }
            check($"an early release on the way down from {start} returns to the animation",
                good && stop.Progress == 0 && Near(last.Hips, frame.Model[frame.Rig.Body].Position), $"{last.Hips}");
        }
    }
}
