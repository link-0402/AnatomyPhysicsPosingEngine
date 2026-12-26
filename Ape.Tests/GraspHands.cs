using Ape;
using System.Numerics;

// The fingers of a grasp on hands with the game's own bones: a Miqo'te's in the suite, and with "grasphands <folder> [name]" those of
// the reader's characters, with the skin that says how thick palm and fingers are.
static partial class ArmTests
{
    /// <summary>A hand to try tubes with: the arm alone, nobody by it.</summary>
    sealed record Bare(string Name, ArmRig Rig, ArmFrame Frame)
    {
        public static Bare Of(string name, BodyData body, Matrix4x4[] model, bool left)
        {
            var rig = new ArmRig(body, left);
            return new($"{name} {(left ? "left" : "right")}", rig, rig.Read(model, Matrix4x4.Identity));
        }

        /// <summary>A straight tube where this arm holds it with ease: before the hips, up and out of them.</summary>
        public GraspTube Tube(float rootRadius, float tipRadius)
        {
            float arm = Frame.Upper + Frame.Fore;
            var root = Frame.Pivot with { X = 0 } + new Vector3(0, -.95f, .25f) * arm;
            var tube = new GraspTube();
            for (int i = 0; i <= 8; i++) tube.Add(root + new Vector3(0, .04f, .18f) * (i / 8f), float.Lerp(rootRadius, tipRadius, i / 8f));
            return tube;
        }
    }

    /// <summary>The thumb round a held tube, against the fingers: how it lies, and what is wrong with it.</summary>
    static (string Wrong, string Said, float Second) Thumb(Bare b, GraspTube tube, ArmGrasp grasp)
    {
        var p = grasp.Pose;
        const int thumb = ArmRig.Fingers - 1;
        var (middle, way, radius) = tube.At(grasp.Along);
        Sweep Limb(int f, int part) => ArmPose.FingerSweep(b.Rig, b.Frame, f, part, p.Grip[f], p.WristAt, p.Hand, p.Opposed);
        float Round(int f) => Vector3.Dot(way, Vector3.Cross(Limb(f, 0).A - middle, Limb(f, 0).B - Limb(f, 0).A));
        float end = tube.Gap(Limb(thumb, 1)), all = MathF.Min(end, tube.Gap(Limb(thumb, 0)));
        float slant = MathF.Abs(Vector3.Dot(Vector3.Normalize(Limb(thumb, 0).B - Limb(thumb, 0).A), way));
        int touching = 0;
        float onFingers = float.PositiveInfinity;
        for (int f = 0; f < thumb; f++)
        {
            if (MathF.Min(tube.Gap(Limb(f, 0)), tube.Gap(Limb(f, 1))) < .002f) touching++;
            for (int k = 0; k < 4; k++) onFingers = MathF.Min(onFingers, GraspTube.Gap(Limb(thumb, k / 2), Limb(f, k % 2)));
        }
        var wrong = new List<string>();
        if (!Enumerable.Range(0, thumb).All(f => Round(f) * Round(thumb) < 0)) wrong.Add("not against the fingers");
        if (touching < 3) wrong.Add("fingers off it");
        if (slant > .35f) wrong.Add("along the tube");
        if (all < -.003f || onFingers < -.0015f) wrong.Add("in it");
        if (MathF.Min(end, onFingers) > .003f) wrong.Add("its end off it");
        return (string.Join(", ", wrong), $"bends {p.Grip[thumb].X:F0} {p.Grip[thumb].Y:F0}, slant {slant:F2}, end {end * 1000:F1} mm off, to the fingers {onFingers * 1000:F1}, {touching} fingers on it", p.Grip[thumb].Y);
    }

    static ArmState Take(Bare b, GraspTube tube, bool toTip, out ArmGrasp grasp)
    {
        grasp = new ArmGrasp(b.Rig);
        ArmState state;
        int calls = 0;
        do state = grasp.Tube(b.Frame, tube, .5f, toTip, Nobody.There, default, default, 1 / 60f);
        while (state == ArmState.Searching && ++calls < 3000);
        return state;
    }

    /// <summary>How far a finger's end goes at most in a frame, in the hand's own frame, along strokes twice a second, how much a joint closes
    /// at most, and how deep a finger gets into the tube.</summary>
    static (float Millimetres, float Closes, float InTube) Fingertips(Bare b, GraspTube tube, bool toTip, ArmGrasp grasp)
    {
        float step = 0, closes = 0, deep = 0;
        var was = grasp.Pose.Grip;
        for (int i = 1; i <= 600; i++)
        {
            grasp.Tube(b.Frame, tube, .5f + .32f * MathF.Sin(i / 60f * MathF.Tau * 2), toTip, Nobody.There, default, default, 1 / 60f);
            var p = grasp.Pose;
            for (int f = 0; f < ArmRig.Fingers; f++)
            {
                Vector3 End(Vector2 bend) => ArmPose.FingerSweep(b.Rig, b.Frame, f, 1, bend, default, Quaternion.Identity, true).B;
                step = MathF.Max(step, Vector3.Distance(End(p.Grip[f]), End(was[f])));
                closes = MathF.Max(closes, MathF.Max(p.Grip[f].X - was[f].X, p.Grip[f].Y - was[f].Y));
                for (int part = 0; part < 2; part++) deep = MathF.Max(deep, -tube.Gap(ArmPose.FingerSweep(b.Rig, b.Frame, f, part, p.Grip[f], p.WristAt, p.Hand, p.Opposed)));
            }
            was = p.Grip;
        }
        return (step * 1000, closes, deep * 1000);
    }

    static void GameHand(Action<string, bool, string> check)
    {
        var idle = PosingTests.Read.Value.Idle;
        static Matrix4x4 Placed(Ape.Posing.MotionTransform t) => Matrix4x4.CreateScale(t.Scale) * Matrix4x4.CreateFromQuaternion(t.Rotation) * Matrix4x4.CreateTranslation(t.Position);
        var rest = Ape.Posing.MotionMath.ModelSpace(idle.Rig, [.. idle.Rig.Bones.Select(r => r.Reference)]);
        var body = new BodyData([.. idle.Rig.Bones.Select((r, i) => new Bone(r.Name, r.Parent, Placed(rest[i])))], [], [], [], []);
        foreach (bool left in new[] { false, true })
        {
            var b = Bare.Of("a Miqo'te's", body, [.. idle.Pose.Select(Placed)], left);
            var hands = new List<object>();
            void Keep(ArmGrasp grasp, GraspTube tube)
            {
                var told = grasp.Tell();
                hands.Add(GraspFrame(grasp, told, ArmGrasp.Build(b.Rig, b.Frame, tube, grasp.Along, told)));
            }
            foreach (float radius in new[] { .02f, .027f, .034f })
            {
                var tube = b.Tube(radius, radius);
                var state = Take(b, tube, true, out var grasp);
                if (state == ArmState.Held) Keep(grasp, tube);
                var (wrong, said, second) = state == ArmState.Held ? Thumb(b, tube, grasp) : ("not held", $"{state}", 0);
                check($"{b.Name} hand round {radius * 1000:F0} mm: the thumb against the fingers, its end bent on", wrong == "" && second > 10, $"{wrong} {said}");
            }
            // Round a thin one the thumb's end lies on the fingers, and slides off their edges along the stroke.
            var thin = b.Tube(.014f, .009f);
            var held = Take(b, thin, true, out var going);
            var (step, closes, deep) = held == ArmState.Held ? Fingertips(b, thin, true, going) : default;
            if (held == ArmState.Held) Keep(going, thin);
            var bits = CrowdBench.Digest(hands.ToArray());
            check($"{b.Name} grasps unchanged on the recorded rig", bits == (left ? 0x9051219679F31F65UL : 0x0CD61D3B48A7931AUL), $"{bits:X16}");
            check($"{b.Name} hand round a thin shaft: no finger jumps along strokes", held == ArmState.Held && step < 5 && closes <= 4.01f && deep < 1.6f, $"{held}, an end {step:F1} mm a frame at most, a joint closes {closes:F1} degrees, {deep:F1} mm in the tube");
        }
    }

    public static bool HandsTable(string folder, string only)
    {
        bool good = true;
        foreach (string file in Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)))
        {
            var character = ReaderCases.Reader(folder).Read(ReaderCases.Load(file));
            var body = character.Clearance(character.Surface())!;
            foreach (bool left in new[] { false, true })
            {
                var b = Bare.Of(Path.GetFileNameWithoutExtension(file), body, Array.ConvertAll(body.Bones.ToArray(), x => x.Reference), left);
                foreach (var (root, tip) in new[] { (.014f, .014f), (.018f, .018f), (.024f, .024f), (.02f, .015f), (.014f, .009f) })
                    foreach (bool toTip in new[] { true, false })
                    {
                        var tube = b.Tube(root, tip);
                        var state = Take(b, tube, toTip, out var grasp);
                        var (wrong, said, _) = state == ArmState.Held ? Thumb(b, tube, grasp) : ("not held", $"{state}", 0);
                        var (step, closes, deep) = state == ArmState.Held ? Fingertips(b, tube, toTip, grasp) : default;
                        if (closes > 4.01f) wrong += " a finger snaps shut";
                        good &= wrong == "";
                        Console.WriteLine($"{(wrong == "" ? "ok  " : "FAIL")} {b.Name,-20} {root * 1000:F0}>{tip * 1000:F0} thumb to the {(toTip ? "tip " : "root")} {said}; an end {step:F1} mm a frame, closing {closes:F1} degrees, {deep:F1} mm in{(wrong == "" ? "" : ": " + wrong)}");
                    }
            }
        }
        return good;
    }

    /// <summary>How far a pose written into the bones is from the finger limbs that were tested, millimetres or degrees.</summary>
    static float FingersOff(Scene s, ReadOnlySpan<Matrix4x4> model, in ArmPose p, bool opposed)
    {
        float finger = 0;
        for (int i = 0; i < ArmRig.Fingers; i++)
        {
            int bone = s.Rig.FingerBones[i];
            for (int part = 0; part < 2; part++)
            {
                var limb = ArmPose.FingerSweep(s.Rig, s.Frame, i, part, p.Grip[i], p.WristAt, p.Hand, opposed);
                var along = Vector3.TransformNormal(Vector3.Normalize(new(model[bone].M11, model[bone].M12, model[bone].M13)), s.World);
                finger = MathF.Max(finger, Angle(along, limb.B - limb.A));
                var root = Vector3.Transform(model[bone].Translation, s.World);
                var line = Vector3.Normalize(limb.B - limb.A);
                finger = MathF.Max(finger, (root + line * Vector3.Dot(limb.A - root, line) - limb.A).Length() * 1000);
                for (int b = 0; b < model.Length; b++) if (part == 0 && s.Body.Bones[b].Parent == s.Rig.FingerBones[i]) bone = b;
            }
        }
        return finger;
    }

    // The thumb that is asked about, and the one that is written, is the opposed one: while a hand is looked for and held, and on the way to it.
    static void GraspThumb(Action<string, bool, string> check, Scene s, string what, GraspTube tube, bool toTip)
    {
        var asked = new List<Sweep>();
        var listens = new Says(s.Points, (sweep, c) =>
        {
            asked.Add(sweep);
            return c;
        });
        bool Asked(in ArmPose p, int part) => Off(p, part, true) < 1e-5f;
        float Off(in ArmPose p, int part, bool opposed)
        {
            var limb = ArmPose.FingerSweep(s.Rig, s.Frame, ArmRig.Fingers - 1, part, p.Grip[ArmRig.Fingers - 1], p.WristAt, p.Hand, opposed);
            return asked.Min(a => Vector3.Distance(a.A, limb.A) + Vector3.Distance(a.B, limb.B));
        }
        var grasp = new ArmGrasp(s.Rig);
        ArmState state;
        int calls = 0;
        do state = grasp.Tube(s.Frame, tube, .45f, toTip, listens, s.Own, default, 1 / 60f);
        while (state == ArmState.Searching && ++calls < 2000);
        var p = grasp.Pose;
        bool found = state == ArmState.Held && Asked(p, 0) && Asked(p, 1);
        // Held still until the choices have settled: the ones held are then what others are compared with.
        for (int i = 0; i < 300; i++) grasp.Tube(s.Frame, tube, .45f, toTip, listens, s.Own, default, 1 / 60f);
        asked.Clear();
        for (int i = 0; i < 4; i++) grasp.Tube(s.Frame, tube, .45f, toTip, listens, s.Own, default, 1 / 60f);
        p = grasp.Pose;
        bool holding = asked.Count > 0 && Asked(p, 0) && Asked(p, 1);
        check($"{s} {what}: the opposed thumb is the one asked about", found && holding, $"found {found}, holding {holding}");

        var model = s.Model.ToArray();
        p.Write(s.Rig, s.Frame, model, s.World);
        float written = FingersOff(s, model, p, true);
        asked.Clear();
        var way = new ArmWay(s.Rig);
        for (int i = 0; i < 2000 && !way.Find(s.Frame, s.Model, s.World, p, listens, s.Own); i++) { }
        // Along the end of the way it goes by the last places as they were asked about, but for what evens the way out. The other thumb does not.
        float near = 0, there = 1, other = 1;
        for (float at = .7f; at < 1; at += .005f)
        {
            if (way.At(at) < .8f) continue; // (its fingers are not all its own yet)
            model = [.. s.Model];
            var arm = way.Write(at, s.Frame, p, model, s.World);
            (there, other) = (MathF.Min(there, Off(arm, 1, true)), MathF.Min(other, Off(arm, 1, false)));
            near = MathF.Max(near, FingersOff(s, model, arm, true));
        }
        check($"{s} {what}: the opposed thumb is the one written, held and on the way", written < .1f && near < .1f && there < .004f && other > 2 * there, $"off by {written:F3} and {near:F3} mm or degrees, {there * 1000:F1} mm from one asked about, the other {other * 1000:F1}");
    }
}
