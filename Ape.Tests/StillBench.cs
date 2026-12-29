using Ape;
using Ape.Fixtures;
using System.Numerics;

// `-- still <recording> [right|left]`: hands left where they are on the own body while an emote sways its hips, legs and spine. How much each hand
// moves on the skin that carries it: the fingers, the palm's lift and tips, the elbow round the arm, and how often it goes over to another arm.
static class StillBench
{
    const float Tick = 1 / 60f, Loop = 1.8f; // seconds, the emote's
    const int Warm = 240, Frames = 900;

    /// <summary>What a hand that is left alone does, on average over all of them and for the worst in ten. Times are seconds, angles degrees, lengths millimetres.</summary>
    /// <param name="Fingers">The way each finger bends in a second.</param>
    /// <param name="Turns">How often in a second a finger goes back by more than 2 degrees.</param>
    /// <param name="Range">Between the most and the least a finger is bent.</param>
    /// <param name="Lift">Between the most and the least the palm is lifted.</param>
    /// <param name="Wander">The hand's way over the skin in a second, its turn on it as at the fingertips.</param>
    /// <param name="Swing">The way the elbow goes in a second, as seen from the shoulders.</param>
    internal sealed record Moves(int Hands, (float Mean, float Ninth) Fingers, float Turns, (float Mean, float Ninth) Range, (float Mean, float Ninth) Lift, (float Mean, float Ninth) Wander,
        (float Mean, float Ninth) Swing, int Over, int Lost, float Jump, (float Mean, float Ninth) Deep, (float Mean, float Ninth) Aloft, float Queries);

    public static bool Table(string folder, string only)
    {
        using var f = Fixture.Load(folder);
        bool ok = true;
        foreach (float much in new[] { 0, .5f, 1 })
            foreach (bool left in new[] { false, true })
            {
                if (only == (left ? "right" : "left")) continue;
                var m = Leave(f, left, much);
                string Two((float Mean, float Ninth) of) => $"{of.Mean:F1} ({of.Ninth:F1})";
                bool fine = m.Lost == 0;
                Console.WriteLine($"  {(fine ? "ok  " : "FAIL")} {(left ? "left " : "right")} {(much == 0 ? "breathing" : much < 1 ? "swaying  " : "dancing  ")} {m.Hands} hands: fingers {Two(m.Fingers)} deg/s, back and forth {m.Turns:F2}/s, range {Two(m.Range)} deg; palm lift range {Two(m.Lift)} mm; " +
                    $"over the skin {Two(m.Wander)} mm/s; elbow {Two(m.Swing)} mm/s; over to another arm {m.Over}, lost {m.Lost}, most in a frame {m.Jump:F1} mm; deepest {Two(m.Deep)} mm, palm off the skin {Two(m.Aloft)} mm; queries {m.Queries:F0}");
                ok &= fine;
            }
        return ok;
    }

    /// <summary>A pose with the emote on top: the hips roll and turn, the thighs go to and fro against each other, the spine against the hips.</summary>
    static PoseInput Dance(FixtureBody holder, PoseInput from, float seconds, float much)
    {
        var model = from.Model;
        float a = seconds / Loop * MathF.Tau;
        Turn("j_kosi", new(.03f * MathF.Sin(2 * a), .12f * MathF.Sin(a), .14f * MathF.Cos(a)));
        Turn("j_sebo_a", new(.05f * MathF.Sin(2 * a), -.06f * MathF.Sin(a), -.08f * MathF.Cos(a)));
        Turn("j_asi_a_l", new(.22f * MathF.Sin(a), 0, .08f * MathF.Cos(a)));
        Turn("j_asi_a_r", new(-.22f * MathF.Sin(a), 0, .08f * MathF.Cos(a)));
        return from;

        void Turn(string name, Vector3 by)
        {
            by *= much;
            if (by == default) return;
            int root = Enumerable.Range(0, holder.Bones.Count).First(b => holder.Bones[b].Name == name);
            var at = model[root].Translation;
            var turn = Matrix4x4.CreateTranslation(-at) * Matrix4x4.CreateFromAxisAngle(Vector3.Normalize(by), by.Length()) * Matrix4x4.CreateTranslation(at);
            for (int b = 0; b < holder.Bones.Count; b++)
                for (int up = b, n = 0; up >= 0 && n < 200; up = holder.Bones[up].Parent, n++)
                    if (up == root) { model[b] *= turn; break; }
        }
    }

    internal static Moves Leave(Fixture f, bool left, float much)
    {
        var (holder, data) = ArmBench.Holder(f);
        PoseInput At(int t) => Dance(holder, PairBench.At(f, holder, data, Matrix4x4.Identity, t)[0], t * Tick, much);
        var live = new ClearanceFrame(new BodySnapshot(PairBench.Posed(data, At(0))));
        var s = ArmBench.Make("still", live.Snapshot, data, left);
        var asks = ArmBench.Spots(s, .06f).Where(a => ArmBench.Place(s, a) is not ("lower leg" or "other arm" or "head, neck")).ToArray();
        var hands = asks.Select(a => new Hand(s.Points.Anchor(a.Spot, a.Outward), new ArmSlide(s.Rig) { Reach = .3f })).ToArray();
        Parallel.For(0, asks.Length, i =>
        {
            var slide = hands[i].Slide;
            ArmState state;
            do state = slide.Update(s.Frame, asks[i], s.Points, s.Own, Tick); while (state == ArmState.Searching);
            if (hands[i].Took = state == ArmState.Held && Vector3.Distance(slide.Spot, asks[i].Spot) < .02f) slide.Settle(s.Frame, asks[i], s.Points, s.Own, 1, 3000);
        });
        var skin = Enumerable.Range(0, data.Positions.Length).AsParallel().AsOrdered().Select(s.Pose.Blend).ToArray();
        for (int i = 0; i < hands.Length; i++) hands[i].Nearest = Enumerable.Range(0, skin.Length).MinBy(v => Vector3.DistanceSquared(skin[v], asks[i].Spot));
        hands = [.. hands.Where(h => h.Took)];
        for (int t = 1; t < Warm + Frames; t++)
        {
            live.Bind([At(t)]);
            s.Points.Rebind(s.Own);
            var frame = s.Frame = s.Rig.Read(s.Pose.Model, s.Pose.ModelToWorld);
            Parallel.ForEach(hands, h => h.On(frame, s, t >= Warm));
        }
        const float time = Frames * Tick;
        static (float, float) Both(IEnumerable<float> of) => (of.Average(), ArmBench.Pick(of, .9f));
        return new(hands.Length, Both(hands.Select(h => h.Bent / ArmRig.Fingers / time)), hands.Average(h => h.Turns / (float)ArmRig.Fingers / time), Both(hands.Select(h => h.Range)),
            Both(hands.Select(h => (h.Lift.Most - h.Lift.Least) * 1000)), Both(hands.Select(h => h.Wander / time * 1000)), Both(hands.Select(h => h.Swing / time)), hands.Sum(h => h.Over), hands.Sum(h => h.Lost),
            hands.Max(h => h.Jump) * 1000, Both(hands.Select(h => h.Deep * 1000)), Both(hands.Select(h => h.Aloft / Frames * 1000)), hands.Average(h => h.Queries / (float)Frames));
    }

    sealed class Hand(SkinAnchor at, ArmSlide slide)
    {
        /// <summary>The vertex nearest to the spot.</summary>
        public int Nearest;
        Vector3 pointing; // as the caller gives them: along with the limb
        public readonly ArmSlide Slide = slide;
        public bool Took;
        public int Over, Lost, Turns, Queries;
        public float Bent, Wander, Swing, Jump, Deep, Aloft;
        public (float Least, float Most) Lift = (1, 0);
        readonly (float Least, float Most, float Turned, int Way)[] fingers = [.. Enumerable.Repeat((999f, -999f, 0f, 0), ArmRig.Fingers)];
        (Vector3 At, Quaternion Hand, Vector3 Elbow, Grip Grip)? was;
        public float Range => fingers.Average(f => f.Most - f.Least);

        public void On(in ArmFrame frame, ArmBench.Scene s, bool counts)
        {
            if (s.Points.Where(at) is not { } now) return;
            // The caller goes by a vertex of its own, which flesh carries a little otherwise than the samples round it.
            var spot = s.Pose.Blend(Nearest);
            var blend = default(Matrix4x4);
            foreach (var w in s.Pose.Body.Weights(Nearest)) blend += s.Pose.Skin[w.Bone] * w.Weight;
            var limb = ArmRig.Turn(blend);
            var back = Quaternion.Conjugate(limb);
            if (pointing == default) pointing = Vector3.Transform(Vector3.Transform(Slide.Solver.Fingers, frame.Turn), back);
            var state = Slide.Update(frame, new ArmAsk(spot, now.Facing, Vector3.Transform(pointing, limb), 180), s.Points, s.Own, Tick);
            if (state != ArmState.Held)
            {
                if (state == ArmState.Lost && counts) Lost++;
                if (state == ArmState.Lost) Slide.Release();
                was = null;
                return;
            }
            // The hand as seen from the limb it was put on.
            var pose = Slide.Solver.Pose;
            var hand = Quaternion.Normalize(back * frame.Turn * pose.Hand);
            var wrist = Vector3.Transform(frame.ToWorld(pose.WristAt) - now.At, back);
            var last = was;
            was = (wrist, hand, pose.ElbowAt, pose.Grip);
            if (!counts) return;
            Queries += Slide.Queries;
            if (Slide.Switched) Over++;
            Lift = (MathF.Min(Lift.Least, pose.Setting.Lift), MathF.Max(Lift.Most, pose.Setting.Lift));
            Aloft += Slide.Leading.Aloft;
            foreach (var sweep in ArmBench.HandSweeps(s, pose.WristAt, pose.Hand, pose.Grip, frame))
            {
                var c = s.Points.Query(sweep, s.Own, .03f);
                Deep = MathF.Max(Deep, c.Error - c.Gap);
            }
            for (int i = 0; i < ArmRig.Fingers; i++)
            {
                float bend = pose.Grip[i].X + pose.Grip[i].Y;
                ref var f = ref fingers[i];
                (f.Least, f.Most) = (MathF.Min(f.Least, bend), MathF.Max(f.Most, bend));
                if (f.Way == 0) (f.Turned, f.Way) = (bend, 1);
                if ((bend - f.Turned) * f.Way > 0) f.Turned = bend;
                else if (MathF.Abs(bend - f.Turned) > 2) (f.Turned, f.Way, Turns) = (bend, -f.Way, Turns + 1);
            }
            if (last is not { } l) return;
            for (int i = 0; i < ArmRig.Fingers; i++) Bent += MathF.Abs(pose.Grip[i].X + pose.Grip[i].Y - l.Grip[i].X - l.Grip[i].Y);
            float moved = MathF.Max(Vector3.Distance(l.At, wrist), ArmEase.About(hand * Quaternion.Conjugate(l.Hand)).Length() * .15f);
            Wander += moved;
            Swing += Vector3.Distance(pose.ElbowAt, l.Elbow) * 1000;
            Jump = MathF.Max(Jump, moved);
        }
    }
}
