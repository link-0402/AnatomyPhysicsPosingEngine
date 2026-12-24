using Ape;
using System.Diagnostics;
using System.Numerics;

// A hand round a tube and fingers into an opening, on the made-up body of ArmTests.
static partial class ArmTests
{
    /// <summary>The grasp's checks alone, for a quick loop.</summary>
    public static void RunGrasp(Action<string, bool, string> check)
    {
        var body = Body();
        foreach (bool left in new[] { false, true })
            Grasp(check, new Scene(body, left, Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(3, 0, -2)));
    }

    static void Grasp(Action<string, bool, string> check, Scene s)
    {
        // Your own, out of the front of the hips; somebody's, pointing back at you from 40 cm ahead.
        GraspOn(check, s, "own shaft", new(0, .86f, .1f), new(0, .9f, .28f));
        GraspOn(check, s, "a shaft ahead", new(0, .95f, .36f), new(0, .95f, .16f));
        GraspOn(check, s, "own shaft, the thumb to its root", new(0, .86f, .1f), new(0, .9f, .28f), false);
        GraspOn(check, s, "a thin shaft ahead", new(0, .95f, .36f), new(0, .95f, .16f), true, -.006f);
        GraspOn(check, s, "a thick shaft ahead", new(0, .95f, .36f), new(0, .95f, .16f), true, .017f);
        GraspOn(check, s, "own thick shaft, the thumb to its root", new(0, .86f, .1f), new(0, .9f, .28f), false, .008f);
        // The belly in the way at the root end only.
        GraspOn(check, s, "own thick shaft up the belly", new(0, .86f, .1f), new(0, .98f, .24f), true, .017f);
        GraspOn(check, s, "own thick shaft", new(0, .86f, .1f), new(0, .9f, .28f), true, .017f);
        FingerIn(check, s);
        if (!s.Rig.Left) GameHand(check);
        ShaftRegion(check, s);
    }

    // The shaft is a region of its own only when asked for, with every bone below its first.
    static void ShaftRegion(Action<string, bool, string> check, Scene s)
    {
        var bones = s.Body.Bones.ToArray().ToList();
        int hips = bones.FindIndex(b => b.Name == "j_kosi");
        if (hips < 0) hips = 0;
        bones.Add(new("iv_ochinko_a", hips, Matrix4x4.Identity));
        bones.Add(new("iv_ochinko_b", bones.Count - 1, Matrix4x4.Identity));
        bones.Add(new("n_tip", bones.Count - 1, Matrix4x4.Identity));
        bones.Add(new("iv_funyachin_phy_a", hips, Matrix4x4.Identity));
        var plain = BodyData.ArmRegions(bones.ToArray());
        var with = BodyData.ArmRegions(bones.ToArray(), shaft: true);
        int n = s.Body.Bones.Length;
        bool same = plain.AsSpan(0, n).SequenceEqual(with.AsSpan(0, n));
        check($"{s} the shaft as a region of its own when asked", same && plain[n..].All(r => r == BodyData.Trunk) && with[n..].All(r => r == BodyData.Shaft),
            $"{string.Join(",", with[n..])}");
    }

    static GraspTube TubeOf(Scene s, Vector3 root, Vector3 tip, float more)
    {
        var tube = new GraspTube();
        Fill(tube, s, root, tip, default, more);
        return tube;
    }

    // Thicker at the root, a little wider again before the tip, and all of it by more; moved by offset, in the body's space.
    static void Fill(GraspTube tube, Scene s, Vector3 root, Vector3 tip, Vector3 offset, float more)
    {
        tube.Clear();
        for (int i = 0; i <= 8; i++)
        {
            float t = i / 8f;
            tube.Add(Vector3.Transform(Vector3.Lerp(root, tip, t) + offset, s.World), .02f - .005f * t + .002f * MathF.Max(0, t - .75f) * 4 + more);
        }
    }

    // How a held grasp goes: every frame against the same choices as a frame before, made again on what is held as it is now. What is
    // left over is the choices' own doing, not the stroke's or the body's.
    sealed class Motion(Scene s, ArmGrasp grasp, float dt, float settles = 4)
    {
        const float Around = 90, Swing = 120, Collar = 30; // degrees a second, as ArmGrasp has them
        GraspSetting set = grasp.Setting;
        GraspTold told = grasp.Tell();
        Vector3 wristAt = s.Frame.ToWorld(grasp.Pose.WristAt), elbowAt = s.Frame.ToWorld(grasp.Pose.ElbowAt);
        Grip grip = grasp.Pose.Grip;
        readonly float[] way = new float[4], since = new float[4];
        float share; // of what the choices may change in a frame, the most used
        float most, wrist, elbow, wristRaw, elbowRaw, over, finger;
        int frames, changes, back, lost, behind, stopped;
        float cleared, settledAt;
        float deepArm, deepHand, settled; // settled: the arm after the first seconds
        public string Why = "";

        public int Lost => lost;
        public bool Kept => share <= 1.01f && over <= .0002f;
        public bool Arrived => lost == 0 && behind == 0;
        public float Settled => settled;

        public void Gone(string why)
        {
            if (lost++ == 0) Why = why;
        }

        /// <param name="made">The grasp these numbers make on what is held as it is now, at a place.</param>
        /// <param name="unit">Metres to one of the place.</param>
        public void Frame(float asked, Func<GraspTold, float, ArmPose> made, float unit, IBodyClearance? truth, int inserted = 0)
        {
            var now = grasp.Setting;
            var by = new Vector4(MathF.IEEERemainder(now.Around - set.Around, 360), now.Swing - set.Swing, now.Raise - set.Raise, now.Forward - set.Forward);
            var size = Vector4.Abs(by);
            frames++;
            if (MathF.Max(MathF.Max(size.X, size.Y), MathF.Max(size.Z, size.W)) > .5f) changes++;
            most = MathF.Max(most, MathF.Max(MathF.Max(size.X, size.Y), MathF.Max(size.Z, size.W)));
            share = MathF.Max(share, MathF.Max(MathF.Max(size.X / Around, size.Y / Swing), MathF.Max(size.Z, size.W) / Collar) / dt);
            // A choice that turns back after a degree or more.
            for (int i = 0; i < 4; i++)
            {
                if (by[i] * way[i] < 0)
                {
                    if (MathF.Abs(since[i]) >= 1) back++;
                    since[i] = 0;
                }
                if (by[i] != 0) way[i] = by[i];
                since[i] += by[i];
            }
            // At the ask, wherever the joints let these choices be.
            if (MathF.Abs(grasp.Along - asked) * unit > .0005f)
            {
                var there = made(grasp.Tell(), asked);
                _ = there.Reaches && ArmLimits.Keep(there.Angles).Most <= .999f ? behind++ : stopped++;
            }
            var kept = made(told with { Along = float.NaN }, grasp.Along);
            var (w, e) = (s.Frame.ToWorld(grasp.Pose.WristAt), s.Frame.ToWorld(grasp.Pose.ElbowAt));
            if (kept.Reaches)
            {
                float own = Vector3.Distance(w, s.Frame.ToWorld(kept.WristAt));
                wrist = MathF.Max(wrist, own);
                elbow = MathF.Max(elbow, Vector3.Distance(e, s.Frame.ToWorld(kept.ElbowAt)));
                over = MathF.Max(over, own - size.X * .0174533f * .16f); // the wrist is no further than that from what it goes round
            }
            wristRaw = MathF.Max(wristRaw, Vector3.Distance(w, wristAt));
            elbowRaw = MathF.Max(elbowRaw, Vector3.Distance(e, elbowAt));
            for (int f = 0; f < ArmRig.Fingers; f++) finger = MathF.Max(finger, Vector2.Distance(grip[f], grasp.Pose.Grip[f]));
            if (truth != null)
            {
                var (arm, hand) = Depth(s, grasp.Pose, truth, inserted);
                (deepArm, deepHand) = (MathF.Max(deepArm, arm), MathF.Max(deepHand, hand));
                if (arm > .001f) cleared = frames * dt;
                if (frames * dt > settles && arm > settled) (settled, settledAt) = (arm, asked);
            }
            (set, told, wristAt, elbowAt, grip) = (now, grasp.Tell(), w, e, grasp.Pose.Grip);
        }

        public override string ToString() =>
            $"lost {lost}{Why}, short of the ask {behind}, past the joints {stopped} of {frames}; choices jump {changes} times, {most:F1} degrees at most, turn back {back} times; " +
            $"by themselves they move the wrist {wrist * 1000:F1} mm a frame, the elbow {elbow * 1000:F1}; in all {wristRaw * 1000:F1} and {elbowRaw * 1000:F1}; fingers {finger:F1} degrees; " +
            $"deepest arm {deepArm * 1000:F1} mm, {settled * 1000:F1} once settled, at {settledAt:F2}, last in it after {cleared:F1} s, hand {deepHand * 1000:F1}";
    }

    // How deep the arm and the hand are in the body's mesh, metres past what may press in.
    static (float Arm, float Hand) Depth(Scene s, ArmPose p, IBodyClearance truth, int inserted = 0)
    {
        float arm = 0, hand = 0;
        int k = 0;
        foreach (var (sweep, press) in s.Limbs(p, 0))
        {
            int finger = k - 3 - ArmRig.PalmLimbs;
            if (finger < 0 || (inserted >> (finger / 2) & 1) == 0)
            {
                float deep = -truth.Query(sweep, s.Own, 1).Gap - press;
                if (k < 3) arm = MathF.Max(arm, deep);
                else hand = MathF.Max(hand, deep);
            }
            k++;
        }
        return (arm, hand);
    }

    // The body, moved against the arm.
    sealed class Shifted(IBodyClearance inner) : IBodyClearance
    {
        public Vector3 By;
        public BodySnapshot Snapshot => inner.Snapshot;
        public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) =>
            inner.Query(new Sweep(sweep.A - By, sweep.B - By, sweep.RadiusA, sweep.RadiusB), exclude, compression);
    }

    // What moves while a stroke goes on, in the body's space: what is held, and the body by the arm. Which way the tube runs and the arm lies.
    static readonly (string Name, float Hertz, Func<float, Vector3, Vector3> Held, Func<float, Vector3, Vector3> Body)[] motions =
    [
        ("nothing else moves", 2, (_, _) => default, (_, _) => default),
        ("slow, nothing else moves", 1 / 6f, (_, _) => default, (_, _) => default),
        ("the tube sways 2 mm", 2, (t, _) => Sway(t), (_, _) => default),
        ("the tube thrusts 3 cm", 2, (t, way) => way * (.015f * MathF.Sin(t * MathF.Tau * 2 + 1)), (_, _) => default),
        ("the body comes in 2 cm", 2, (_, _) => default, (t, arm) => arm * (.01f - .01f * MathF.Cos(t * MathF.Tau * .5f))),
        ("all of it", 2, (t, way) => Sway(t) + way * (.015f * MathF.Sin(t * MathF.Tau * 1.7f)), (t, arm) => arm * (.01f - .01f * MathF.Cos(t * MathF.Tau * .8f))),
    ];

    static Vector3 Sway(float t) => new(.002f * MathF.Sin(t * MathF.Tau), .002f * MathF.Sin(t * MathF.Tau * 1.3f), .001f * MathF.Sin(t * MathF.Tau * .7f));

    static Vector3 ArmWards(Scene s) => Vector3.Normalize(new Vector3(s.Rig.Left ? 1 : -1, 0, 1));

    // Low on a shaft, and round one 4 cm thicker, an arm may be clear nowhere: it takes hold a little in the body rather than not at all.
    static void GraspDeep(Action<string, bool, string> check, Scene s, string what, Vector3 root, Vector3 tip, bool toTip, float more)
    {
        foreach (var (share, thicker) in new[] { (.45f, 0f), (.1f, 0f), (.45f, .04f), (.1f, .04f) })
        {
            var tube = TubeOf(s, root, tip, more + thicker);
            var grasp = new ArmGrasp(s.Rig);
            ArmState state;
            int calls = 0;
            do state = grasp.Tube(s.Frame, tube, share, toTip, s.Points, s.Own, default, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 5000);
            var (arm, hand) = state == ArmState.Held ? Depth(s, grasp.Pose, s.Mesh) : (float.NaN, float.NaN);
            var text = new ArmGrasp(s.Rig) is var other && other.Tube(s.Frame, tube, share, toTip, s.Points, s.Own, default, 1 / 60f) == ArmState.Searching ? other.Choices(s.Frame, s.Points, 0, out float least) : throw new InvalidOperationException();
            check($"{s} {what}{(thicker > 0 ? ", 4 cm thicker" : "")}, taken at {share}", state == ArmState.Held == least >= -.03f,
                $"{state} after {calls} calls, arm {arm * 1000:F1} mm deep, hand {hand * 1000:F1}; {text}");
        }
    }

    static void GraspOn(Action<string, bool, string> check, Scene s, string what, Vector3 root, Vector3 tip, bool toTip = true, float more = 0)
    {
        GraspDeep(check, s, what, root, tip, toTip, more);
        var tube = TubeOf(s, root, tip, more);
        var grasp = new ArmGrasp(s.Rig);
        ArmState state;
        int calls = 0;
        do state = grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        while (state == ArmState.Searching && ++calls < 2000);
        check($"{s} {what}: a hand round it", state == ArmState.Held, $"{state} after {calls} calls{(state == ArmState.Held ? "" : ", " + grasp.Choices(s.Frame, s.Points, 2, out _))}");
        if (state != ArmState.Held) return;

        // The palm on the tube's skin, the fingers round it, nothing in it.
        var p = grasp.Pose;
        var contact = s.Frame.ToWorld(p.WristAt + Vector3.Transform(ArmGrasp.TubeContact(s.Rig, s.Frame), p.Hand));
        float palm = tube.Gap(contact);
        // The thumb too: none of the five in the tube. It may stay off it, where it closes as far as it goes.
        int touching = 0;
        float deepest = 0, furthest = 0, thumb = 0;
        for (int f = 0; f < ArmRig.Fingers; f++)
        {
            float tipGap = tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 1, p.Grip[f], p.WristAt, p.Hand, p.Opposed));
            float rootGap = tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 0, p.Grip[f], p.WristAt, p.Hand, p.Opposed));
            float least = MathF.Min(tipGap, rootGap);
            deepest = MathF.Min(deepest, least);
            if (f == ArmRig.Fingers - 1)
            {
                thumb = least;
                continue;
            }
            if (least <= .002f) touching++;
            furthest = MathF.Max(furthest, least);
        }
        // The thumb's side of the hand toward the tip or the root, as asked.
        var (middle, way, radius) = tube.At(grasp.Along);
        var thumbRoot = ArmPose.FingerSweep(s.Rig, s.Frame, ArmRig.Fingers - 1, 0, p.Grip[ArmRig.Fingers - 1], p.WristAt, p.Hand, p.Opposed).A;
        var littleRoot = ArmPose.FingerSweep(s.Rig, s.Frame, ArmRig.Fingers - 2, 0, p.Grip[ArmRig.Fingers - 2], p.WristAt, p.Hand).A;
        bool thumbWay = Vector3.Dot(thumbRoot - littleRoot, way) > 0 == toTip;
        float hand = float.PositiveInfinity;
        for (int i = 0; i < ArmRig.PalmLimbs; i++) hand = MathF.Min(hand, tube.Gap(ArmPose.PalmSweep(s.Rig, s.Frame, i, p.WristAt, p.Hand)));
        check($"{s} {what}: the palm on it, the fingers round it", MathF.Abs(palm + .001f) < .0015f && touching >= 3 && deepest > -.003f && hand > -.006f && thumbWay,
            $"palm {palm * 1000:F1} mm, {touching} of 4 fingers touch, deepest {deepest * 1000:F1}, furthest {furthest * 1000:F1}, thumb {thumb * 1000:F1}, " +
            $"thumb the way asked {thumbWay}, palm limbs {hand * 1000:F1} mm, {p.Grip[0]} {p.Grip[1]} {p.Grip[4]}");
        // The thumb round it the other way than the fingers, and on it or on them: how far round each one's end is from the palm's contact,
        // along the finger, and which way round its first part goes.
        var round = new float[ArmRig.Fingers];
        var begins = new float[ArmRig.Fingers];
        var limbs = Enumerable.Range(0, ArmRig.Fingers * 2).Select(i => ArmPose.FingerSweep(s.Rig, s.Frame, i / 2, i % 2, p.Grip[i / 2], p.WristAt, p.Hand, p.Opposed)).ToArray();
        for (int f = 0; f < ArmRig.Fingers; f++)
        {
            var (one, two) = (limbs[f * 2], limbs[f * 2 + 1]);
            begins[f] = Vector3.Dot(way, Vector3.Cross(one.A - middle, one.B - one.A));
            var from = contact;
            foreach (var to in new[] { one.A, one.B, two.B })
            {
                var (a, b) = (from - middle, to - middle);
                round[f] += MathF.Atan2(Vector3.Dot(way, Vector3.Cross(a, b)), Vector3.Dot(a - way * Vector3.Dot(a, way), b - way * Vector3.Dot(b, way))) * 57.29578f;
                from = to;
            }
        }
        float slant = MathF.Abs(Vector3.Dot(Vector3.Normalize(limbs[^2].B - limbs[^2].A), way)); // not along the tube
        bool opposite = slant < .35f && round[..^1].All(r => r * round[^1] < 0) && begins[..^1].All(b => b * begins[^1] < 0);
        float onFingers = limbs[^2..].Min(t => limbs[..^2].Min(l => GraspTube.Gap(t, l)));
        check($"{s} {what}: the thumb round it against the fingers", opposite && (radius < .02f || MathF.Abs(round[^1]) >= 45) && MathF.Min(thumb, onFingers) <= .002f && onFingers >= -.0015f,
            $"radius {radius * 1000:F1} mm, thumb {round[^1]:F0} degrees round, fingers {string.Join(" ", round[..^1].Select(r => $"{r:F0}"))}, bends {p.Grip[^1]:F0}, gap {thumb * 1000:F1} mm, to the fingers {onFingers * 1000:F1} mm, slant {slant:F2}");
        GraspThumb(check, s, what, tube, toTip);
        float clear = Clear(s, p);
        check($"{s} {what}: the arm stays out of the body", clear >= 0, $"{clear * 1000:F1} mm");


        // Strokes of 10 cm twice a second, and what else may move meanwhile.
        var along = Vector3.Normalize(tip - root);
        ArmPose Made(GraspTold t, float at) => ArmGrasp.Build(s.Rig, s.Frame, tube, at, t);
        var moved = new Shifted(s.Points);
        var truth = new Shifted(s.Mesh);
        // Whether any arm the joints take easily is clear all along the stroke, by a search of the test's own.
        bool clearOne = false;
        for (int a = 0; a < 24 && !clearOne; a++)
            for (int w = -12; w <= 12 && !clearOne; w++)
                for (int c = 0; c < 9 && !clearOne; c++)
                {
                    var set = grasp.Tell() with { Setting = new(a * 15 - 180, 0, w * 10, (c / 3 - 1) * 10, (c % 3 - 1) * 10) };
                    clearOne = new[] { .17f, .45f, .73f }.All(at => Made(set with { Along = float.NaN }, at) is { Reaches: true } p && ArmLimits.Take(p.Angles).Most <= 1 && Depth(s, p, s.Points) is { Arm: <= 0, Hand: <= 0 });
                }
        Console.WriteLine($"     {s} {what}: a clear arm all along {(clearOne ? "exists" : "does not exist")}");
        foreach (var (name, hertz, held, bodyAt) in motions)
        {
            // The left arm is the right one mirrored: the first and the last will do.
            if (s.Rig.Left && !ends(name)) continue;
            foreach (int fps in name == "all of it" && !s.Rig.Left ? new[] { 60, 24, 144 } : [60])
            {
                int count = hertz < 1 ? 36 * fps : fps > 60 ? 4 * fps : 12 * fps;
                float dt = 1f / fps, wide = name == "all of it" ? .4f : .28f;
                var motion = new Motion(s, grasp, dt, hertz < 1 ? 14 : 4);
                var times = new List<double>(count);
                long bytes = 0;
                int asks = 0;
                for (int i = 1; i <= count; i++)
                {
                    float t = i * dt, share = .45f + wide * MathF.Sin(t * MathF.Tau * hertz);
                    Fill(tube, s, root, tip, held(t, along), more);
                    moved.By = truth.By = Vector3.TransformNormal(bodyAt(t, ArmWards(s)), s.World);
                    long had = GC.GetAllocatedBytesForCurrentThread();
                    long start = Stopwatch.GetTimestamp();
                    var now = grasp.Tube(s.Frame, tube, share, toTip, moved, s.Own, default, dt);
                    times.Add(Stopwatch.GetElapsedTime(start).TotalMilliseconds);
                    asks = Math.Max(asks, grasp.Queries);
                    bytes += GC.GetAllocatedBytesForCurrentThread() - had;
                    if (now != ArmState.Held)
                    {
                        motion.Gone($" (at {t:F2} s, {share:F2}, {now})");
                        grasp.Release();
                        continue;
                    }
                    motion.Frame(share, Made, tube.Length, i % 97 == 0 ? truth : i % 4 == 0 ? moved : null);
                }
                times.Sort();
                string title = $"{s} {what}, strokes, {name}{(fps == 60 ? "" : $", {fps} fps")}";
                check($"{title}: at the ask, the arm smooth", motion.Arrived && motion.Kept && (!still(name) || motion.Settled <= .001f || !clearOne), $"{motion}");
                check($"{title}: costs little and allocates nothing", times[times.Count / 2] < .3 && bytes == 0 && (asks <= 60 || motion.Lost > 0),
                    $"{asks} questions at most, median {times[times.Count / 2]:F3} ms, 99th {times[times.Count * 99 / 100]:F3} ms, {bytes} B");
            }
        }
        static bool ends(string name) => name == motions[0].Name || name == motions[^1].Name;
        static bool still(string name) => name.EndsWith("nothing else moves");
        Fill(tube, s, root, tip, default, more);
        for (int i = 0; i < 120 && (i == 0 || grasp.State != ArmState.Held); i++) grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        if (grasp.State != ArmState.Held) return;

        // Told, and made again from bones alone on the same tube.
        var told = grasp.Tell();
        var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
        var frame = bare.Read(s.Model, s.World);
        var made = ArmGrasp.Build(bare, frame, tube, grasp.Along, told);
        float wrist = made.Reaches ? Vector3.Distance(frame.ToWorld(made.WristAt), s.Frame.ToWorld(grasp.Pose.WristAt)) : float.PositiveInfinity;
        float fingers = 0;
        for (int f = 0; f < ArmRig.Fingers; f++) fingers = MathF.Max(fingers, Vector2.Distance(made.Grip[f], grasp.Pose.Grip[f]));
        check($"{s} {what}: told, the same from bones alone", wrist < 1e-4f && fingers < 1, $"wrist {wrist * 1000:F3} mm, fingers {fingers:F2} degrees");

        // Told at one place, made where the stroke has gone since: the fingers follow the tube's girth there.
        foreach (float to in new[] { .65f, .3f })
        {
            for (int i = 0; i < 30; i++) grasp.Tube(s.Frame, tube, to, toTip, s.Points, s.Own, default, 1 / 60f);
            var mine = grasp.Pose;
            var follows = ArmGrasp.Build(bare, frame, tube, grasp.Along, told);
            var stays = ArmGrasp.Build(bare, frame, tube, grasp.Along, told with { Along = float.NaN });
            float off = 0, offStaying = 0, deep = 0, far = 0;
            for (int f = 0; f < ArmRig.Fingers; f++)
            {
                off = MathF.Max(off, Vector2.Distance(follows.Grip[f], mine.Grip[f]));
                offStaying = MathF.Max(offStaying, Vector2.Distance(stays.Grip[f], mine.Grip[f]));
                // On the mesh's own fingers, as the other screen draws them.
                float gap = MathF.Min(tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 0, follows.Grip[f], follows.WristAt, follows.Hand, follows.Opposed)),
                    tube.Gap(ArmPose.FingerSweep(s.Rig, s.Frame, f, 1, follows.Grip[f], follows.WristAt, follows.Hand, follows.Opposed)));
                deep = MathF.Min(deep, gap);
                if (f < ArmRig.Fingers - 1) far = MathF.Max(far, gap);
            }
            check($"{s} {what}: told at {told.Along:F2}, made at {grasp.Along:F2}, the fingers follow the girth", follows.Reaches && off < 2 && deep > -.002f && far < .002f,
                $"{off:F2} degrees off the held hand ({offStaying:F2} as told), deepest {deep * 1000:F1} mm, furthest {far * 1000:F1} mm");
        }

        // A tube moved 6 cm aside and ahead: other choices are best, and they are gone to no faster for it. A frame that took no time, or less,
        // changes none, and one that took seconds no more than a tenth of one would.
        float fastest = 0, stopped = 0, hitch = 0;
        Fill(tube, s, root, tip, new((s.Rig.Left ? 1 : -1) * .04f, 0, .045f), more);
        for (int i = 0; i < 240; i++)
        {
            float seconds = i % 60 == 59 ? 3 : i % 60 == 29 ? 0 : i % 60 == 30 ? -1 : i % 60 == 31 ? float.NaN : 1 / 60f;
            var was = grasp.Setting;
            if (grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, seconds) != ArmState.Held) break;
            float by = MathF.Max(MathF.Abs(MathF.IEEERemainder(grasp.Setting.Around - was.Around, 360)) / 90, MathF.Max(MathF.Abs(grasp.Setting.Swing - was.Swing) / 120,
                MathF.Max(MathF.Abs(grasp.Setting.Raise - was.Raise), MathF.Abs(grasp.Setting.Forward - was.Forward)) / 30));
            if (seconds == 3) hitch = MathF.Max(hitch, by);
            else if (seconds == 1 / 60f) fastest = MathF.Max(fastest, by * 60);
            else stopped = MathF.Max(stopped, by);
        }
        check($"{s} {what}: no faster after a jump of the tube or a long frame", grasp.State == ArmState.Held && fastest <= 1.01f && stopped == 0 && hitch <= .101f,
            $"{grasp.State}, {fastest:F2} of its speed at most, {stopped:F3} s in a frame of none, {hitch:F3} s in one of three");
        Fill(tube, s, root, tip, new(0, 0, 1), more);
        var away = grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        Fill(tube, s, root, tip, default, more);
        for (int i = 0; i < 300; i++) grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        check($"{s} {what}: lets go of a tube a metre away, not before", away == ArmState.Lost && grasp.State == ArmState.Held, $"{away}, then {grasp.State}");
        if (grasp.State != ArmState.Held) return;

        // The hand asked to stay, in the middle and at the root, while the tube sways.
        foreach (float at in new[] { .5f, 0f })
        {
            grasp.Tube(s.Frame, tube, at, toTip, s.Points, s.Own, default, 1 / 60f);
            var motion = new Motion(s, grasp, 1 / 60f);
            for (int i = 1; i <= 480; i++)
            {
                Fill(tube, s, root, tip, Sway(i / 60f), more);
                if (grasp.Tube(s.Frame, tube, at, toTip, s.Points, s.Own, default, 1 / 60f) == ArmState.Held) motion.Frame(at, Made, tube.Length, i % 97 == 0 ? s.Mesh : i % 4 == 0 ? s.Points : null);
                else motion.Gone(" ");
            }
            Fill(tube, s, root, tip, default, more);
            check($"{s} {what}: held at {at} while the tube sways 2 mm", motion.Arrived && motion.Kept, $"{motion}");
            if (motion.Lost > 0) return;
        }
    }

    // How far the arm and hand are from the body's mesh, less what may press in; fingers an opening takes are left out.
    static float Clear(Scene s, ArmPose p, int inserted = 0)
    {
        float least = float.PositiveInfinity;
        int k = 0;
        foreach (var (sweep, press) in s.Limbs(p))
        {
            int finger = k - 3 - ArmRig.PalmLimbs;
            k++;
            if (finger >= 0 && (inserted >> (finger / 2) & 1) != 0) continue;
            var c = s.Mesh.Query(sweep, s.Own, press);
            least = MathF.Min(least, c.Quality == Quality.ProvenClear ? c.Gap + press : -1);
        }
        return least;
    }

    static void FingerIn(Action<string, bool, string> check, Scene s)
    {
        // Low on the front of the hips (-.55) this body reaches no opening without leaning: the arm lies in it.
        var ask = s.On(Hips, new(0, -.3f, 1));
        var opening = new GraspOpening(ask.Spot, -ask.Outward, .006f);
        foreach (int inserted in new[] { 0b10, 0b11, 0b111 })
        {
            string what = inserted == 0b10 ? "a finger" : inserted == 0b11 ? "two fingers" : "three fingers";
            var grasp = new ArmGrasp(s.Rig);
            ArmState state;
            int calls = 0;
            do state = grasp.Finger(s.Frame, opening, .02f, inserted, s.Points, s.Own, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 3000);
            check($"{s} {what} in: held", state == ArmState.Held, $"{state} after {calls} calls{(state == ArmState.Held ? "" : ", " + grasp.Choices(s.Frame, s.Points, 2, out _))}");
            if (state != ArmState.Held) continue;
            var p = grasp.Pose;
            // The inserted fingers' tips where they were asked to be, the rest of the hand outside.
            var tip = Vector3.Zero;
            int n = 0;
            for (int f = 0; f < 4; f++)
            {
                if ((inserted >> f & 1) == 0) continue;
                var end = ArmPose.FingerSweep(s.Rig, s.Frame, f, 1, p.Grip[f], p.WristAt, p.Hand);
                tip += end.B + Vector3.Normalize(end.B - end.A) * end.RadiusB;
                n++;
            }
            float off = Vector3.Distance(tip / n, opening.Entry + opening.In * .02f);
            float clear = Clear(s, p, inserted);
            check($"{s} {what} in: the tip where asked, the rest outside", off < .001f && clear >= 0, $"off by {off * 1000:F2} mm, clear by {clear * 1000:F1} mm, {grasp.Setting}");

            // In and out from 1 to 3 cm, and what else may move meanwhile.
            var steps = Vector3.Normalize(Vector3.TransformNormal(opening.In, Matrix4x4.Transpose(s.World)));
            var moved = new Shifted(s.Points);
            var truth = new Shifted(s.Mesh);
            foreach (var (name, hertz, held, bodyAt) in motions)
            {
                if (s.Rig.Left && name != motions[0].Name && name != motions[^1].Name) continue;
                var here = opening;
                ArmPose Made(GraspTold t, float at) => ArmGrasp.Build(s.Rig, s.Frame, here, at, t);
                var motion = new Motion(s, grasp, 1 / 60f, hertz < 1 ? 14 : 4);
                for (int i = 1; i <= (hertz < 1 ? 1800 : 720); i++)
                {
                    float t = i / 60f, depth = .02f + .01f * MathF.Sin(t * MathF.Tau * (hertz < 1 ? hertz : 1.5f));
                    // The opening goes with the body it is in.
                    var by = Vector3.TransformNormal(held(t, steps) + bodyAt(t, ArmWards(s)), s.World);
                    here = opening with { Entry = opening.Entry + by };
                    moved.By = truth.By = by;
                    if (grasp.Finger(s.Frame, here, depth, inserted, moved, s.Own, 1 / 60f) != ArmState.Held)
                    {
                        motion.Gone($" (at {t:F2} s)");
                        grasp.Release();
                        continue;
                    }
                    motion.Frame(depth, Made, 1, i % 97 == 0 ? truth : i % 4 == 0 ? moved : null, inserted);
                }
                check($"{s} {what} in, in and out, {name.Replace("tube", "opening")}: at the ask, the arm smooth",
                    motion.Arrived && motion.Kept && (!name.EndsWith("nothing else moves") || motion.Settled <= .001f), $"{motion}");
            }

            for (int i = 0; i < 120 && (i == 0 || grasp.State != ArmState.Held); i++) grasp.Finger(s.Frame, opening, .02f, inserted, s.Points, s.Own, 1 / 60f);
            var told = grasp.Tell();
            var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
            var frame = bare.Read(s.Model, s.World);
            var made = ArmGrasp.Build(bare, frame, opening, grasp.Along, told);
            float wrist = made.Reaches ? Vector3.Distance(frame.ToWorld(made.WristAt), s.Frame.ToWorld(grasp.Pose.WristAt)) : float.PositiveInfinity;
            check($"{s} {what} in: told, the same from bones alone", wrist < 1e-4f, $"wrist {wrist * 1000:F3} mm");
        }
    }
}
