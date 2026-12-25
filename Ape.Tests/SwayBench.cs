using Ape;
using Ape.Fixtures;
using System.Numerics;

// `-- sway <recording> [cm] [frames]`: hands left where they are on somebody who stands before the one whose hands they are, once with both only
// breathing and once with them shifting about too. How often a hand goes over to another arm or is lost, how much it moves without anybody moving
// it, and how it lies: how far off its spot, and how far over the skin.
static class SwayBench
{
    const float Tick = 1 / 30f;

    /// <summary>Of all hands together. Times are a minute for each hand, ways millimetres.</summary>
    /// <param name="On">The share of the time a hand is within a centimetre of its spot, and within five.</param>
    /// <param name="Aloft">Of the hands that are off their spot, on average, and the share of them more than a centimetre over the skin.</param>
    internal readonly record struct Rested(int Spots, int Held, float Over, float Lost, float Jumps, float Elbow, float Off, (float One, float Five) On, float Aloft, float High);

    public static void Table(string folder, string only, string frames)
    {
        using var f = Fixture.Load(folder);
        foreach (int cm in only.Length > 0 ? [int.Parse(only)] : new[] { 45, 65 })
            foreach (float sway in new[] { 0f, 1 })
                foreach (bool left in new[] { false, true })
                {
                    var r = Rest(f, cm, left, sway, frames.Length > 0 ? int.Parse(frames) : 300);
                    Console.WriteLine($"{cm} cm, {(left ? "left" : "right"),-5} arm, {(sway > 0 ? "swaying  " : "breathing")}: {r.Held} of {r.Spots} held; a minute: over to another arm {r.Over:F1}, lost {r.Lost:F2}, moved more than " +
                        $"12 mm in a frame {r.Jumps:F1}; elbow {r.Elbow:F0} mm/s; off the spot {r.Off:F0} mm, within 1 cm {r.On.One * 100:F0} %, 5 cm {r.On.Five * 100:F0} %; of those off it, over the skin {r.Aloft:F1} mm, over 10 mm {r.High * 100:F0} %");
                }
    }

    /// <param name="sway">How much they shift about, 1 as in <see cref="PairBench.At(Fixture, FixtureBody, BodyData, Matrix4x4, int, float)"/>.</param>
    internal static Rested Rest(Fixture f, int cm, bool left, float sway, int frames, float apart = .05f)
    {
        var (holder, data) = ArmBench.Holder(f);
        var stand = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, cm / 100f);
        PoseInput[] At(int t) => PairBench.At(f, holder, data, stand, t * 2, sway);
        var first = At(0);
        var live = new ClearanceFrame(new BodySnapshot(PairBench.Posed(data, first[0]), PairBench.Posed(data, first[1])));
        var s = ArmBench.Make("rest", live.Snapshot, data, left, touched: 1, reach: 1);
        var asks = TowardBench.Clicks(s, apart);
        var hands = asks.Select(a => new Hand(s.Points.Anchor(a.Spot, a.Outward), new ArmSlide(s.Rig) { Reach = .3f })).ToArray();
        Parallel.For(0, asks.Length, i =>
        {
            var slide = hands[i].Slide;
            ArmState state;
            do state = slide.Update(s.Frame, asks[i], s.Points, s.Own, Tick); while (state == ArmState.Searching);
            if (hands[i].Took = state == ArmState.Held) slide.Settle(s.Frame, asks[i], s.Points, s.Own, 1, 3000);
        });
        int held = hands.Count(h => h.Took);
        for (int t = 1; t < frames; t++)
        {
            live.Bind(At(t));
            s.Points.Rebind(s.Own);
            var frame = s.Frame = s.Rig.Read(s.Pose.Model, s.Pose.ModelToWorld);
            Parallel.ForEach(hands, h => h.On(frame, s));
        }
        float seconds = hands.Sum(h => h.Frames) * Tick, minutes = seconds / 60;
        int off = hands.Sum(h => h.Away);
        return new(asks.Length, held, hands.Sum(h => h.Over) / minutes, hands.Sum(h => h.Lost) / minutes, hands.Sum(h => h.Jumps) / minutes, hands.Sum(h => h.Path) / seconds * 1000,
            hands.Sum(h => h.Off) / hands.Sum(h => h.Frames) * 1000, (hands.Sum(h => h.One) / (float)hands.Sum(h => h.Frames), hands.Sum(h => h.Five) / (float)hands.Sum(h => h.Frames)),
            hands.Sum(h => h.Aloft) / Math.Max(off, 1) * 1000, hands.Sum(h => h.High) / (float)Math.Max(off, 1));
    }

    sealed class Hand(SkinAnchor at, ArmSlide slide)
    {
        public readonly ArmSlide Slide = slide;
        public bool Took;
        public int Frames, Over, Lost, Jumps, Away, High, One, Five;
        public float Path, Off, Aloft;
        (Vector3 Elbow, Vector3 Wrist)? was;

        public void On(in ArmFrame frame, ArmBench.Scene s)
        {
            if (!Took || s.Points.Where(at) is not { } now) return;
            var state = Slide.Update(frame, new ArmAsk(now.At, now.Facing), s.Points, s.Own, Tick);
            if (state != ArmState.Held)
            {
                if (state == ArmState.Lost) { Lost++; Slide.Release(); }
                if (state == ArmState.Refused) Took = false;
                was = null;
                return;
            }
            Frames++;
            if (Slide.Switched) Over++;
            var pose = Slide.Solver.Pose;
            if (was is { } last)
            {
                float elbow = Vector3.Distance(last.Elbow, pose.ElbowAt);
                Path += elbow;
                if (MathF.Max(elbow, Vector3.Distance(last.Wrist, pose.WristAt)) > .012f) Jumps++;
            }
            was = (pose.ElbowAt, pose.WristAt);
            float off = Vector3.Distance(Slide.Spot, now.At), aloft = Slide.Leading.Aloft;
            Off += off;
            if (off < .01f) One++;
            if (off < .05f) Five++;
            if (off < .02f) return;
            Away++;
            Aloft += aloft;
            if (aloft > .01f) High++;
        }
    }
}
