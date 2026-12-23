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
        FingerIn(check, s);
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

    static void GraspOn(Action<string, bool, string> check, Scene s, string what, Vector3 root, Vector3 tip, bool toTip = true, float more = 0)
    {
        var tube = TubeOf(s, root, tip, more);
        var grasp = new ArmGrasp(s.Rig);
        ArmState state;
        int calls = 0;
        do state = grasp.Tube(s.Frame, tube, .45f, toTip, s.Points, s.Own, default, 1 / 60f);
        while (state == ArmState.Searching && ++calls < 2000);
        check($"{s} {what}: a hand round it", state == ArmState.Held, $"{state} after {calls} calls{(state == ArmState.Held ? "" : ", " + grasp.Choices(s.Frame, s.Points, 4))}");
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
        bool opposite = round[..^1].All(r => r * round[^1] < 0) && begins[..^1].All(b => b * begins[^1] < 0);
        float onFingers = limbs[^2..].Min(t => limbs[..^2].Min(l => GraspTube.Gap(t, l)));
        check($"{s} {what}: the thumb round it against the fingers", opposite && (radius < .02f || MathF.Abs(round[^1]) >= 45) && MathF.Min(thumb, onFingers) <= .002f && onFingers >= -.0015f,
            $"radius {radius * 1000:F1} mm, thumb {round[^1]:F0} degrees round, fingers {string.Join(" ", round[..^1].Select(r => $"{r:F0}"))}, bends {p.Grip[^1]:F0}, gap {thumb * 1000:F1} mm, to the fingers {onFingers * 1000:F1} mm");
        float clear = Clear(s, p);
        check($"{s} {what}: the arm stays out of the body", clear >= 0, $"{clear * 1000:F1} mm");

        // A stroke: 10 cm, twice a second, for 5 s.
        int lost = 0, behind = 0;
        float lowest = 1;
        string why = "";
        float jump = 0, deepestNow = 0;
        var times = new List<double>();
        long bytes = 0;
        var before = grasp.Setting;
        for (int i = 1; i <= 300; i++)
        {
            float share = .45f + .28f * MathF.Sin(i / 60f * MathF.Tau * 2);
            long had = GC.GetAllocatedBytesForCurrentThread();
            long start = Stopwatch.GetTimestamp();
            var now = grasp.Tube(s.Frame, tube, share, toTip, s.Points, s.Own, default, 1 / 60f);
            var took = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            bytes += GC.GetAllocatedBytesForCurrentThread() - had;
            times.Add(took);
            if (now != ArmState.Held)
            {
                if (lost++ == 0) why = $" at {share:F2}, {now}: {grasp.Why(s.Frame, s.Points)}";
                grasp.Release();
                continue;
            }
            // Where a fresh search finds a hand (from .3 on), the hand is where it was asked to be; nearer the root it waits.
            if (share >= .3f && MathF.Abs(grasp.Along - share) > .01f) behind++;
            lowest = MathF.Min(lowest, grasp.Along);
            var set = grasp.Setting;
            jump = MathF.Max(jump, MathF.Max(MathF.Abs(MathF.IEEERemainder(set.Around - before.Around, 360)), MathF.Abs(set.Swing - before.Swing)));
            before = set;
            if (i % 15 == 0) deepestNow = MathF.Min(deepestNow, Clear(s, grasp.Pose));
        }
        times.Sort();
        if (lost > 0)
            foreach (float at in new[] { .17f, .3f, .45f, .6f, .73f })
            {
                var fresh = new ArmGrasp(s.Rig);
                int n = 0;
                ArmState got;
                do got = fresh.Tube(s.Frame, tube, at, toTip, s.Points, s.Own, default, 1 / 60f);
                while (got == ArmState.Searching && ++n < 3000);
                Console.WriteLine($"     at {at}: {got} after {n} calls{(got == ArmState.Held ? $", {fresh.Setting}" : "")}");
            }
        check($"{s} {what}: holds a stroke of 10 cm twice a second", lost == 0 && behind == 0 && jump <= 10 && deepestNow >= 0,
            $"lost {lost}{why}, behind {behind}, down to {lowest:F2}, choices jump {jump:F1} degrees at most, clear by {deepestNow * 1000:F1} mm");
        check($"{s} {what}: a stroke costs little and allocates nothing", times[times.Count / 2] < .3 && bytes == 0,
            $"median {times[times.Count / 2]:F3} ms, 99th {times[times.Count * 99 / 100]:F3} ms, {bytes} B");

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

        // The tube sways 2 mm while held, and while the hand waits where it can go no further (asked for the root).
        foreach (float at in new[] { .5f, 0f })
        {
            int gone = 0;
            float wrists = 0;
            var last = s.Frame.ToWorld(grasp.Pose.WristAt);
            for (int i = 1; i <= 240; i++)
            {
                float t = i / 60f;
                Fill(tube, s, root, tip, new Vector3(.002f * MathF.Sin(t * MathF.Tau), .002f * MathF.Sin(t * MathF.Tau * 1.3f), .001f * MathF.Sin(t * MathF.Tau * .7f)), more);
                var now = grasp.Tube(s.Frame, tube, at, toTip, s.Points, s.Own, default, 1 / 60f);
                if (now != ArmState.Held)
                {
                    gone++;
                    continue;
                }
                var w = s.Frame.ToWorld(grasp.Pose.WristAt);
                if (i > 30) wrists = MathF.Max(wrists, Vector3.Distance(w, last));
                last = w;
            }
            Fill(tube, s, root, tip, default, more);
            check($"{s} {what}: held at {at} while the tube sways 2 mm", gone == 0 && wrists < .01f,
                $"not held {gone} of 240, at {grasp.Along:F2}, the wrist moved {wrists * 1000:F1} mm a frame at most");
            if (gone > 0) return;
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
            check($"{s} {what} in: held", state == ArmState.Held, $"{state} after {calls} calls{(state == ArmState.Held ? "" : ", " + grasp.Choices(s.Frame, s.Points, 4))}");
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

            int lost = 0;
            float worst = float.PositiveInfinity;
            for (int i = 1; i <= 180; i++)
            {
                float depth = .02f + .01f * MathF.Sin(i / 60f * MathF.Tau * 1.5f);
                if (grasp.Finger(s.Frame, opening, depth, inserted, s.Points, s.Own, 1 / 60f) != ArmState.Held)
                {
                    lost++;
                    grasp.Release();
                    continue;
                }
                if (i % 10 == 0) worst = MathF.Min(worst, Clear(s, grasp.Pose, inserted));
            }
            check($"{s} {what} in: in and out 1 to 3 cm", lost == 0 && worst >= 0, $"lost {lost}, clear by {worst * 1000:F1} mm");

            var told = grasp.Tell();
            var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
            var frame = bare.Read(s.Model, s.World);
            var made = ArmGrasp.Build(bare, frame, opening, grasp.Along, told);
            float wrist = made.Reaches ? Vector3.Distance(frame.ToWorld(made.WristAt), s.Frame.ToWorld(grasp.Pose.WristAt)) : float.PositiveInfinity;
            check($"{s} {what} in: told, the same from bones alone", wrist < 1e-4f, $"wrist {wrist * 1000:F3} mm");
        }
    }
}
