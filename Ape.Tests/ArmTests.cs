using Ape;
using System.Numerics;

// The arm on a made-up body with the game's bone names. The recorded bodies and outfits are in ArmBench.
static partial class ArmTests
{
    static readonly (Vector3 At, Vector3 Size) Torso = (new(0, 1.1f, 0), new(.135f, .36f, .095f)), Hips = (new(0, .9f, 0), new(.16f, .17f, .11f)),
        Head = (new(0, 1.58f, 0), new(.08f, .12f, .1f));

    public static void RunStill(Action<string, bool, string> check)
    {
        var body = Body();
        foreach (bool left in new[] { false, true }) Still(check, new Scene(body, left, Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(3, 0, -2)));
    }

    public static void Run(Action<string, bool, string> check)
    {
        var body = Body();
        Sleeves(check, body);
        foreach (bool left in new[] { false, true })
        {
            var s = new Scene(body, left, Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(3, 0, -2));
            Pose(check, s);
            Writing(check, s);
            Holding(check, s);
            Pressing(check, s);
            Helper(check, s);
            Resized(check, body, left);
            Changing(check, s);
            Easing(check, s);
            Way(check, s);
            Sliding(check, s);
            Eased(check, s);
            Reaching(check, s);
            Searching(check, s);
            Flowing(check, s);
            GoingOver(check, s);
            ThereAndBack(check, s);
            Arriving(check, s);
            Stretched(check, s);
            FrameBehind(check, s);
            Settling(check, s);
            Onward(check, s);
            Turning(check, s);
            TakingOver(check, s);
            SomebodyElse(check, s);
            Resting(check, s);
            Still(check, s);
            Paying(check, s);
            Lying(check, s);
            Leaning(check, s);
            Outstretched(check, s);
            Told(check, s);
            Grasp(check, s);
        }
        Mirror(check, body);
        Limits(check, body);
        Refusing(check, body);
        Placement(check, body);
    }

    static void Sleeves(Action<string, bool, string> check, BodyData bare)
    {
        // A wide, off-centre sleeve, including a cuff weighted entirely to the hand and fabric on the index.
        var bones = bare.Bones.ToArray();
        var positions = bare.Positions.ToArray().ToList();
        var weights = Enumerable.Range(0, positions.Count).Select(v => bare.Weights(v).ToArray()).ToList();
        var faces = Enumerable.Range(0, bare.Pieces.Length).Select(p => bare.Faces(p).ToArray()).ToList();
        var pieces = bare.Pieces.ToArray().ToList();
        foreach (var side in new[] { "_l", "_r" })
        {
            var rig = new ArmRig(bare, side == "_l");
            var cloth = Synthetic.Globes((new(.18f, -.06f, 0), new(.08f, .05f, .08f)),
                (new(.05f, 0, 0), new(.08f, .06f, .06f)), (new(.02f, 0, 0), new(.024f, .02f, .02f)));
            int[] on = [rig.Fore, rig.Hand, rig.FingerBones[0]];
            int start = positions.Count;
            for (int v = 0; v < cloth.Positions.Length; v++)
            {
                int bone = on[cloth.Weights(v)[0].Bone];
                positions.Add(Vector3.Transform(cloth.Positions[v], bones[bone].Reference));
                weights.Add([new(bone, 1)]);
            }
            for (int p = 0; p < on.Length; p++)
            {
                pieces.Add(new("sleeve" + side, Layer: Layer.Clothing));
                faces.Add([.. cloth.Faces(p).ToArray().Select(t => new Triangle(t.A + start, t.B + start, t.C + start))]);
            }
        }
        var dressed = new BodyData(bones, [.. positions], [.. weights], [.. pieces], [.. faces], BodyData.ArmRegions(bones)).Joined();
        var mixedPiece = new BodyData(bones, [.. positions], [.. weights], [new("glove", PieceMode.Barrier, Layer.Clothing)], [dressed.Faces(0).ToArray()]);
        var skin = new bool[positions.Count];
        Array.Fill(skin, true, 0, bare.Positions.Length);
        var skeleton = new BodyData(bones, [], [], [], []);
        bool Same(ArmRig a, ArmRig b) => a.PalmPoint == b.PalmPoint && a.HandLimbs.SequenceEqual(b.HandLimbs) &&
            a.FingerLimbs.SequenceEqual(b.FingerLimbs) && a.UpperLimb == b.UpperLimb && a.ForeLimb == b.ForeLimb && a.WristLimb == b.WristLimb;
        foreach (bool left in new[] { false, true })
        {
            var s = new Scene(bare, left, Matrix4x4.Identity);
            var rig = new ArmRig(dressed, left);
            var ask = s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f));
            var (held, state) = s.Find(ask);
            var (clad, wearing) = s.Find(ask, new ArmSolver(rig));
            check($"{s} a sleeve leaves the same wrist and fingers on the same spot",
                state == ArmState.Held && wearing == state && held.Pose.WristAt == clad.Pose.WristAt && Same(rig, s.Rig),
                $"{wearing}, palm offset changed by {Vector3.Distance(rig.PalmPoint, s.Rig.PalmPoint) * 1000:F2} mm");
            var mixed = new ArmRig(dressed, left, skin);
            check($"{s} skin flags on a single piece keep the sleeve on the target only",
                Same(mixed, s.Rig) && Same(new ArmRig(mixedPiece, left, skin), s.Rig) && mixed.Body.Faces(0).Length > bare.Joined().Faces(0).Length, "");
            check($"{s} clothes without underlying skin use the bare bone estimates",
                Same(new ArmRig(dressed, left, new bool[skin.Length]), new ArmRig(skeleton, left)), "");
        }
    }

    // ---- one pose

    static void Pose(Action<string, bool, string> check, Scene s)
    {
        var random = new Random(3);
        float Any(float most) => (random.NextSingle() * 2 - 1) * most;
        int built = 0;
        float place = 0, face = 0, turn = 0, length = 0, bend = 0, aside = 0, way = 0;
        for (int i = 0; i < 3000; i++)
        {
            var ask = s.On(i % 2 == 0 ? Torso : Hips, new(Any(1), Any(.8f), Any(1)));
            var seat = s.Seat(ask);
            var setting = new ArmSetting(Any(180), Any(120), Any(10), Any(10), random.NextSingle() * .02f, Any(15), Any(15));
            var p = ArmPose.Build(s.Rig, s.Frame, seat, setting);
            if (!p.Reaches) continue;
            built++;
            var (shoulder, elbow, wrist) = (p.ShoulderAt, p.ElbowAt, p.WristAt);
            length = MathF.Max(length, MathF.Abs(Vector3.Distance(shoulder, elbow) - s.Frame.Upper) + MathF.Abs(Vector3.Distance(elbow, wrist) - s.Frame.Fore));
            // The palm lies on the spot, faces the skin, and the fingers are turned by what was asked.
            var palm = wrist + Vector3.Transform(s.Rig.PalmPoint, p.Hand);
            place = MathF.Max(place, Vector3.Distance(palm, seat.Spot + seat.Outward * setting.Lift));
            // Tipped by what was asked: heel and thumb side each by their own angle.
            var side = Vector3.Transform(Vector3.Cross(Vector3.Transform(Vector3.UnitX, Quaternion.Inverse(s.Rig.PalmTurn)), s.Rig.PalmSide), p.Hand);
            var ahead = Vector3.Transform(Vector3.Transform(Vector3.UnitX, Quaternion.Inverse(s.Rig.PalmTurn)), p.Hand);
            face = MathF.Max(face, MathF.Abs(MathF.Asin(-Vector3.Dot(ahead, seat.Outward)) * 57.29578f - setting.Pitch));
            face = MathF.Max(face, MathF.Abs(MathF.Asin(-Vector3.Dot(side, seat.Outward) / MathF.Cos(setting.Pitch / 57.29578f)) * 57.29578f - setting.Rock * s.Rig.ThumbSide));
            var fingers = ahead;
            fingers = Vector3.Normalize(fingers - seat.Outward * Vector3.Dot(fingers, seat.Outward));
            turn = MathF.Max(turn, MathF.Abs(Angle(fingers, seat.Fingers) - MathF.Abs(setting.Turn)));
            // The joints by plain geometry, without the bones' turns.
            var u = Vector3.Normalize(elbow - shoulder);
            bend = MathF.Max(bend, MathF.Abs(Angle(u, wrist - elbow) - p.Angles.Bend));
            aside = MathF.Max(aside, p.Angles.Aside);
            float height = MathF.Asin(u.Y) * 57.29578f;
            way = MathF.Max(way, MathF.Abs(height - p.Angles.Height));
        }
        check($"{s} pose: the palm lies on the spot and is tipped as asked, whatever the arm does", built > 1000 && place < 1e-4f && face < .1f && turn < 1.5f,
            $"{built} poses, off by {place * 1000:F3} mm, {face:F2} and {turn:F2} degrees");
        check($"{s} pose: bones keep their length, the elbow only bends", length < 1e-5f && bend < .1f && aside < .1f && way < .1f,
            $"{length * 1000:F4} mm, bend {bend:F3}, aside {aside:F3}, height {way:F3} degrees");
    }

    static void Writing(Action<string, bool, string> check, Scene s)
    {
        var (solver, state) = s.Find(s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f)));
        check($"{s} finds an arm for the belly", state == ArmState.Held, $"{state}, {solver.Pose.Setting}");
        if (state != ArmState.Held) return;
        var p = solver.Pose;
        var model = s.Model.ToArray();
        // An animated pose with sizes of its own, to be left alone.
        for (int b = 0; b < model.Length; b++) if (s.Rig.Carrier[b] >= 0) model[b] = Matrix4x4.CreateScale(1.1f, 1.2f, .9f) * model[b];
        var before = model.ToArray();
        var bends = new Grip();
        for (int i = 0; i < ArmRig.Fingers; i++) bends[i] = new(i * 9 - 10, i * 12);
        p = p.With(bends);
        p.Write(s.Rig, s.Frame, model, s.World);
        var (shoulder, elbow, wrist) = p.Joints(s.Frame);
        Vector3 At(int bone) => Vector3.Transform(model[bone].Translation, s.World);
        float off = Vector3.Distance(At(s.Rig.Upper), shoulder) + Vector3.Distance(At(s.Rig.Fore), elbow) + Vector3.Distance(At(s.Rig.Hand), wrist);
        var back = Quaternion.Conjugate(s.Frame.Turn) * ArmRig.Turn(s.World);
        var read = ArmPose.Read(s.Rig, back * ArmRig.Turn(model[s.Rig.Upper]), back * ArmRig.Turn(model[s.Rig.Fore]), back * ArmRig.Turn(model[s.Rig.Hand]));
        check($"{s} writes the arm it tested", off < 1e-4f && Same(read, p.Angles, .05f), $"off by {off * 1000:F3} mm, {read} for {p.Angles}");

        // Each finger where its tested limb lies.
        float finger = FingersOff(s, model, p, p.Opposed);
        check($"{s} writes the bent fingers it tested", finger < .1f, $"off by {finger:F3} mm or degrees");

        float others = 0, sizes = 0, link = 0;
        for (int b = 0; b < model.Length; b++)
        {
            if (s.Rig.Carrier[b] < 0) others = MathF.Max(others, Apart(model[b], before[b]));
            for (int row = 0; row < 3; row++) sizes = MathF.Max(sizes, MathF.Abs(Row(model[b], row).Length() - Row(before[b], row).Length()));
            int parent = s.Body.Bones[b].Parent;
            if (s.Rig.Carrier[b] >= 0 && parent >= 0)
                link = MathF.Max(link, MathF.Abs(Vector3.Distance(model[b].Translation, model[parent].Translation) - Vector3.Distance(before[b].Translation, before[parent].Translation)));
        }
        check($"{s} writes nothing but the arm, keeps sizes and lengths", others == 0 && sizes < 1e-5f && link < 1e-5f, $"{others}, {sizes}, {link * 1000:F4} mm");
    }

    /// <summary>A held arm made again from what is told of it, by a rig that has only the bones.</summary>
    static void Told(Action<string, bool, string> check, Scene s)
    {
        var (solver, state) = s.Find(s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f)));
        if (state != ArmState.Held)
        {
            check($"{s} told arm: there is one", false, state.ToString());
            return;
        }
        var told = solver.Pose.Tell(s.Frame);
        var bare = new ArmRig(new BodyData(s.Body.Bones.ToArray(), [], [], [], []), s.Rig.Left);
        var frame = bare.Read(s.Model, s.World);
        var pose = bare.Build(frame, told, out float shortBy);
        var (meant, made) = (s.Model.ToArray(), s.Model.ToArray());
        solver.Pose.Write(s.Rig, s.Frame, meant, s.World);
        pose.Write(bare, frame, made, s.World);
        float arm = 0, fingers = 0;
        for (int b = 0; b < made.Length; b++)
        {
            bool finger = Array.IndexOf(s.Rig.FingerBones, s.Rig.Carrier[b]) >= 0;
            float off = Apart(made[b], meant[b]);
            if (finger) fingers = MathF.Max(fingers, Vector3.Distance(made[b].Translation, meant[b].Translation));
            else arm = MathF.Max(arm, off);
        }
        check($"{s} told arm: the same without a mesh", pose.Reaches && shortBy == 0 && arm < 1e-4f && fingers < .005f, $"bones {arm}, fingers {fingers * 1000:F1} mm");
        var ask = s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f));
        check($"{s} told arm: says which way its palm lies", Vector3.Dot(told.Outward(bare), ask.Outward) > .9f, $"{told.Outward(bare)} for {ask.Outward}");

        // Too far away: pulled in on its line, as long as the arm is.
        var far = told with { Wrist = told.Wrist + Vector3.Normalize(told.Wrist - s.Frame.ToWorld(solver.Pose.ShoulderAt)) * 1.5f };
        pose = bare.Build(frame, far, out shortBy);
        float reach = Vector3.Distance(pose.WristAt, pose.ShoulderAt);
        check($"{s} told arm: one too far is pulled in", pose.Reaches && shortBy > .8f && MathF.Abs(reach - frame.Upper - frame.Fore) < .001f &&
            MathF.Abs(Vector3.Distance(frame.ToWorld(pose.WristAt), far.Wrist) - shortBy) < 1e-4f, $"{shortBy * 1000:F0} mm short, {reach * 1000:F0} mm long");
        var grip = told.Grip;
        grip[2] = new(float.NaN, 0);
        ArmTold[] wrong = [told with { Wrist = new(float.NaN) }, told with { Wrist = new(float.PositiveInfinity) }, told with { Hand = default }, told with { Swing = float.NaN }, told with { Grip = grip }];
        check($"{s} told arm: nonsense gives none", wrong.All(w => !bare.Build(frame, w, out _).Reaches), "");

        var way = new ArmWay(bare);
        pose = bare.Build(frame, told, out _);
        long bytes = long.MaxValue;
        int calls = 0;
        for (int round = 0; round < 4; round++)
        {
            way.Release();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (calls = 1; calls < 100 && !way.Find(frame, s.Model, s.World, pose); calls++) { }
            s.Model.CopyTo(made, 0);
            way.Write(.5f, frame, bare.Build(frame, told, out _), made, s.World);
            bytes = Math.Min(bytes, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        check($"{s} told arm: a way there without a body, without allocating", way.Found && way.Excess < .01f && bytes == 0, $"{calls} calls, {way.Excess * 1000:F1} mm, {bytes} B");
    }

    /// <summary>The shoulder's helper turns with the arm: never far in one small step.</summary>
    static void Helper(Action<string, bool, string> check, Scene s)
    {
        var random = new Random(11);
        float Any(float most) => (random.NextSingle() * 2 - 1) * most;
        float worst = 0;
        int pairs = 0;
        string at = "";
        Quaternion Helped(in ArmPose p)
        {
            var model = s.Model.ToArray();
            p.Write(s.Rig, s.Frame, model, s.World);
            return ArmRig.Turn(model[s.Rig.ShoulderHelp]);
        }
        for (int i = 0; i < 400_000; i++)
        {
            var seat = new Seat(new(s.Rig.Out * (.1f + Any(.45f)), Any(.5f), Any(.5f)), Vector3.Normalize(new(Any(1), Any(1), Any(1))), default);
            seat = seat with { Fingers = ArmBench.Square(seat.Outward) };
            var setting = new ArmSetting(Any(180), Any(120), Any(10), Any(10), 0, 0);
            var a = ArmPose.Build(s.Rig, s.Frame, seat, setting);
            // Straight up, any roll is an arm somebody makes, and one of them has to be the seam.
            if (!a.Reaches || !(ArmLimits.Take(a.Angles).Most <= 1) || a.Angles.Height > 75) continue;
            var b = ArmPose.Build(s.Rig, s.Frame, seat, setting with { Swing = setting.Swing + 1 });
            if (!b.Reaches || !(ArmLimits.Take(b.Angles).Most <= 1)) continue;
            pairs++;
            float turned = 2 * MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(Helped(a), Helped(b))))) * 57.29578f;
            if (turned > worst) (worst, at) = (turned, a.Angles.ToString());
        }
        check($"{s} shoulder helper: a degree of the elbow never flips it", pairs > 3000 && worst < 15, $"{pairs} pairs, at most {worst:F1} degrees, {at}");
    }

    /// <summary>Bones scaled with all that hangs on them, as Customize+ does: the limbs reach as far as the bones.</summary>
    static void Resized(Action<string, bool, string> check, BodyData body, bool left)
    {
        foreach (string bone in new[] { "j_ude_a", "j_ude_b", "j_te", "fingers" })
            foreach (float by in new[] { .75f, 1.3f })
            {
                var s = new Scene(body, left, Matrix4x4.CreateRotationY(1) * Matrix4x4.CreateTranslation(3, 0, -2), 1, (rig, model) =>
                {
                    foreach (int top in bone == "fingers" ? rig.FingerBones : [bone == "j_ude_a" ? rig.Upper : bone == "j_ude_b" ? rig.Fore : rig.Hand])
                    {
                        var scale = Matrix4x4.CreateScale(by, model[top].Translation);
                        for (int b = 0; b < model.Length; b++)
                            for (int a = b; a >= 0; a = body.Bones[a].Parent) if (a == top) model[b] *= scale;
                    }
                });
                // Near enough for the shortest arm.
                var seat = s.Seat(s.On(Torso, new(s.Rig.Out, .1f, .4f)));
                var p = ArmPose.Build(s.Rig, s.Frame, seat, default);
                if (!p.Reaches)
                {
                    seat = s.Seat(s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f)));
                    p = ArmPose.Build(s.Rig, s.Frame, seat, default);
                }
                if (!p.Reaches) check($"{s} {bone} x{by}: reaches", false, "");
                var (shoulder, elbow, wrist) = p.Joints(s.Frame);
                var (upper, fore) = (Vector3.Normalize(elbow - shoulder), Vector3.Normalize(wrist - elbow));
                var (u, f, w) = (p.UpperSweep(s.Rig, s.Frame), p.ForeSweep(s.Rig, s.Frame), p.WristSweep(s.Rig, s.Frame));
                float ends = MathF.Max(MathF.Abs(Vector3.Dot(u.B - elbow, upper)), MathF.Abs(Vector3.Dot(w.B - wrist, fore)));
                ends = MathF.Max(ends, MathF.Abs(Vector3.Dot(u.A - shoulder, upper) - .42f * s.Frame.Upper));
                ends = MathF.Max(ends, MathF.Abs(Vector3.Dot(f.B - elbow, fore) - .85f * s.Frame.Fore));

                var model = s.Model.ToArray();
                p.Write(s.Rig, s.Frame, model, s.World);
                float link = 0, knuckle = 0;
                Vector3 middle = default;
                for (int b = 0; b < model.Length; b++)
                    if (s.Rig.Carrier[b] >= 0 && body.Bones[b].Parent is >= 0 and var parent)
                        link = MathF.Max(link, MathF.Abs(Vector3.Distance(model[b].Translation, model[parent].Translation) - Vector3.Distance(s.Model[b].Translation, s.Model[parent].Translation)));
                for (int i = 0; i < 4; i++)
                {
                    var at = Vector3.Transform(model[s.Rig.FingerBones[i]].Translation, s.World);
                    middle += (at - wrist) / 4;
                    knuckle = MathF.Max(knuckle, Vector3.Distance(at, ArmPose.FingerSweep(s.Rig, s.Frame, i, 0, default, p.WristAt, p.Hand).A));
                }
                // A finger's limb is as long and as thick as the finger is now.
                var limb = ArmPose.FingerSweep(s.Rig, s.Frame, 0, 1, default, p.WristAt, p.Hand);
                knuckle = MathF.Max(knuckle, MathF.Abs(limb.RadiusA - s.Rig.FingerLimbs[1].RadiusA * by) +
                    MathF.Abs(Vector3.Distance(limb.A, limb.B) - Vector3.Distance(s.Rig.FingerLimbs[1].A, s.Rig.FingerLimbs[1].B) * by));
                // The palm's point is six tenths of the way to the knuckles that were written.
                var side = -Vector3.Transform(seat.Outward, s.Frame.Turn);
                float palm = Vector3.Distance(wrist + middle * .6f + side * Vector3.Dot(s.Rig.PalmPoint, s.Rig.PalmSide) * s.Frame.ThickHand, s.Frame.ToWorld(seat.Spot));
                check($"{s} {bone} x{by}: the limbs end where the bones do, the hand keeps its size", ends < 1e-4f && link < 1e-5f && knuckle < 1e-4f && palm < 1e-3f,
                    $"ends {ends * 1000:F1}, links {link * 1000:F2}, knuckles {knuckle * 1000:F1}, palm {palm * 1000:F1} mm");
            }
    }

    // ---- the solver over time

    /// <summary>What is asked for changes in the middle of a search or a hold.</summary>
    static void Changing(Action<string, bool, string> check, Scene s)
    {
        ArmState Step(ArmSolver solver, in ArmAsk ask, int queries = 60) => solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f, queries);
        ArmSolver Until(ArmSolver solver, in ArmAsk ask, int queries = 60)
        {
            for (int i = 0; i < 1000 && Step(solver, ask, queries) == ArmState.Searching; i++) { }
            return solver;
        }
        ArmAsk[] good = [s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f)), s.On(Hips, new(s.Rig.Out, .1f, .1f)), s.On(Torso, new(s.Rig.Out * .35f, .3f, .9f)), s.On(Hips, new(s.Rig.Out, .1f, .6f))];
        good = [.. good.Where(a => Until(new(s.Rig), a).State == ArmState.Held)];
        var away = new ArmAsk(s.World.Translation + new Vector3(0, 1, 5), Vector3.UnitX);

        int late = 0, tries = 0;
        foreach (var ask in good)
            for (int calls = 1; calls < 8; calls++)
                foreach (var first in good.Append(away).Where(a => a != ask))
                {
                    var solver = new ArmSolver(s.Rig);
                    for (int i = 0; i < calls && Step(solver, first) == ArmState.Searching; i++) { }
                    if (solver.State != ArmState.Searching) continue;
                    tries++;
                    if (Until(solver, ask).State != ArmState.Held) late++;
                }
        check($"{s} finds the arm for a spot that changed during the search", tries >= 8 && late == 0, $"{late} of {tries} refused");

        int refused = 0;
        foreach (var ask in good)
            for (int k = 0; k < 8; k++)
            {
                var solver = new ArmSolver(s.Rig);
                var way = Vector3.Transform(ArmBench.Square(ask.Outward), Quaternion.CreateFromAxisAngle(ask.Outward, k * MathF.PI / 4));
                // From off the skin, where no turn of the hand can lie.
                for (int i = 14; i > 0 && solver.State != ArmState.Held; i--) Step(solver, ask with { Spot = ask.Spot + (way - ask.Outward) * i * .005f });
                if (solver.State != ArmState.Held && Until(solver, ask).State == ArmState.Refused) refused++;
            }
        check($"{s} does not refuse a spot that drifted while it searched", refused == 0, $"{refused} of {good.Length * 8} refused");

        // First any way for the fingers, then a given one.
        int wide = 0, dropped = 0, moved = 0, holds = 0;
        foreach (var ask in good)
            for (int k = 0; k < 8; k++)
            {
                var given = ask with { Fingers = Vector3.Transform(ArmBench.Square(ask.Outward), Quaternion.CreateFromAxisAngle(ask.Outward, k * MathF.PI / 4)), TurnMost = 40 };
                var solver = new ArmSolver(s.Rig);
                for (int i = 0; i < 3; i++) Step(solver, ask, 20);
                if (solver.State == ArmState.Searching && Until(solver, given, 20).State == ArmState.Held && MathF.Abs(solver.Pose.Setting.Turn) > 40.01f) wide++;

                // A held hand stays where it is when its way is no longer given, or is given as it lies.
                solver = Until(new ArmSolver(s.Rig), given);
                if (solver.State != ArmState.Held) continue;
                holds++;
                var before = solver.Pose;
                if (Step(solver, ask) != ArmState.Held) dropped++;
                else if (Vector3.Distance(before.WristAt, solver.Pose.WristAt) > .01f) moved++;
                for (int i = 0; i < 60; i++) Step(solver, ask);
                if (solver.State != ArmState.Held) continue;
                before = solver.Pose;
                var lies = Vector3.Transform(Vector3.Transform(Vector3.Normalize(s.Rig.PalmPoint - s.Rig.PalmSide * Vector3.Dot(s.Rig.PalmPoint, s.Rig.PalmSide)), before.Hand), s.Frame.Turn);
                if (Step(solver, ask with { Fingers = lies, TurnMost = 40 }) != ArmState.Held) dropped++;
                else if (Vector3.Distance(before.WristAt, solver.Pose.WristAt) > .01f) moved++;
            }
        check($"{s} keeps to a way given during the search", wide == 0, $"{wide} held outside it");
        check($"{s} keeps a held hand when its way is given or no longer given", holds > 4 && dropped == 0 && moved == 0, $"{holds} holds, {dropped} let go, {moved} jumped");

        // The way for the fingers jumps, further than a hand may turn off it: it turns there as far as it can, and never lets go over it.
        int asks = 0, lets = 0, hops = 0;
        foreach (var ask in good)
            for (int k = 0; k < 8; k++)
                foreach (float by in new[] { 80, -110, 150 })
                {
                    ArmAsk Way(float turn) => ask with { Fingers = Vector3.Transform(ArmBench.Square(ask.Outward), Quaternion.CreateFromAxisAngle(ask.Outward, k * MathF.PI / 4 + turn * ArmRig.Degree)) };
                    var solver = Until(new ArmSolver(s.Rig), Way(0));
                    if (solver.State != ArmState.Held) continue;
                    asks++;
                    for (int i = 0; i < 60; i++) Step(solver, Way(0));
                    for (int i = 0; i < 120 && solver.State == ArmState.Held; i++)
                    {
                        var before = solver.Pose;
                        if (Step(solver, Way(by)) != ArmState.Held) lets++;
                        else if (Vector3.Distance(before.WristAt, solver.Pose.WristAt) > .01f || Vector3.Distance(before.ElbowAt, solver.Pose.ElbowAt) > .02f) hops++;
                    }
                }
        check($"{s} keeps a held hand when its way jumps far", asks > 20 && lets == 0 && hops == 0, $"{asks} holds, {lets} let go, {hops} jumped");

        // One unusable frame in the middle.
        int gone = 0;
        foreach (var ask in good)
        {
            var solver = Until(new ArmSolver(s.Rig), ask);
            for (int i = 0; i < 300; i++) Step(solver, ask);
            var before = solver.Pose;
            bool none = solver.Update(default, ask, s.Points, s.Own, 1 / 60f) == ArmState.None && Step(solver, ask with { Outward = default }) == ArmState.None;
            if (!none || Step(solver, ask) != ArmState.Held || Vector3.Distance(before.ElbowAt, solver.Pose.ElbowAt) > .002f) gone++;
        }
        check($"{s} holds on over an unusable frame", good.Length > 2 && gone == 0, $"{gone} of {good.Length} let go or moved");
    }

    /// <summary>What a hold comes back to, on a body that answers as it is told.</summary>
    static void Easing(Action<string, bool, string> check, Scene s)
    {
        var ask = s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f));
        static bool Finger(in Sweep l) => l.RadiusA < .0095f;
        static bool Hand(in Sweep l) => l.RadiusA < .017f;
        var natural = s.Find(ask, null, new Says(s.Points, (_, _) => new(.05f, 0, default, Quality.ProvenClear))).Solver.Pose.Joints(s.Frame).Elbow;
        float started = 0;
        ArmSetting Rest(float hand)
        {
            var solver = new ArmSolver(s.Rig);
            // The elbow has to start away from where it wants to be.
            var says = new Says(s.Points, (l, _) => new(Hand(l) ? hand : Vector3.Distance(l.A, natural) < .05f ? -.05f : .05f, 0, default, Quality.ProvenClear));
            s.Find(ask, solver, says);
            started = MathF.Max(started, MathF.Abs(solver.Pose.Setting.Swing));
            var free = new Says(s.Points, (l, _) => new(Hand(l) ? hand : .05f, 0, default, Quality.ProvenClear));
            for (int i = 0; i < 600; i++) solver.Update(s.Frame, ask, free, s.Own, 1 / 60f);
            return solver.Pose.Setting;
        }
        var (open, tight) = (Rest(.05f), Rest(-ArmSolver.HandPress + .001f));
        check($"{s} the elbow comes to rest in the same place however close the hand lies", started > 9 && MathF.Abs(open.Swing - tight.Swing) < 2, $"from {started}: {open} / {tight}");

        bool bump = true;
        var body = new Says(s.Points, (l, _) => new(bump && Finger(l) && Vector3.Dot(Vector3.Normalize(l.B - l.A), ask.Outward) is < .15f ? -.02f : .05f, 0, default, Quality.ProvenClear));
        var (held, state) = s.Find(ask, null, body);
        float bent = held.Pose.Grip[1].X;
        bump = false;
        for (int i = 0; i < 180; i++) held.Update(s.Frame, ask, body, s.Own, 1 / 60f);
        check($"{s} fingers bent back lie down again", state == ArmState.Held && bent < 0 && held.State == ArmState.Held && held.Pose.Grip[1].X > 0, $"{state}, {bent} then {held.Pose.Grip[1].X} degrees");
    }

    /// <summary>From the arm hanging at the side to a held one and back.</summary>
    static void Way(Action<string, bool, string> check, Scene s)
    {
        foreach (var (name, unit) in new[] { ("belly", new Vector3(.5f, -.3f, .8f)), ("far side", new Vector3(-.5f, .1f, .8f)) })
        {
            var (solver, state) = s.Find(s.On(Torso, unit with { X = unit.X * s.Rig.Out }));
            if (state != ArmState.Held)
            {
                check($"{s} way to the {name}: it is held", false, state.ToString());
                continue;
            }
            var to = solver.Pose;
            var (whole, parts) = (new ArmWay(s.Rig), new ArmWay(s.Rig));
            bool found = whole.Find(s.Frame, s.Model, s.World, to, s.Points, s.Own, 1_000_000);
            var now = s.Model.ToArray();
            long bytes = long.MaxValue;
            int calls = 0;
            for (int round = 0; round < 4; round++)
            {
                parts.Release();
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (calls = 1; calls < 1000 && !parts.Find(s.Frame, s.Model, s.World, to, s.Points, s.Own, 20); calls++) { }
                s.Model.CopyTo(now, 0);
                parts.Write(.5f, s.Frame, to, now, s.World);
                bytes = Math.Min(bytes, GC.GetAllocatedBytesForCurrentThread() - before);
            }
            check($"{s} way to the {name}: found over many calls without allocating", found && parts.Found && calls > 1 && bytes == 0, $"{calls} calls, {bytes} B");

            // The mesh as the judge, all along the way.
            float worst = float.PositiveInfinity, step = 0, link = 0, same = 0;
            var last = ArmPose.Of(s.Rig, s.Frame, s.Model, s.World);
            var least = Gaps(last).Zip(Gaps(to), MathF.Min).ToArray(); // as deep as either end has it, it may be
            // The other one goes the way back.
            var back = new Matrix4x4[201][];
            for (int k = 200; k > 0; k--) parts.Write(k / 200f, s.Frame, to, back[k] = s.Model.ToArray(), s.World);
            for (int k = 1; k <= 200; k++)
            {
                s.Model.CopyTo(now, 0);
                whole.Write(k / 200f, s.Frame, to, now, s.World);
                var other = back[k];
                var pose = ArmPose.Of(s.Rig, s.Frame, now, s.World);
                step = MathF.Max(step, MathF.Max(Vector3.Distance(pose.ElbowAt, last.ElbowAt), Vector3.Distance(pose.WristAt, last.WristAt)));
                last = pose;
                worst = MathF.Min(worst, Gaps(pose).Zip(least, (g, was) => g - MathF.Min(0, was)).Min());
                for (int b = 0; b < now.Length; b++)
                {
                    int parent = s.Body.Bones[b].Parent;
                    same = MathF.Max(same, Apart(now[b], other[b]));
                    if (s.Rig.Carrier[b] >= 0 && parent >= 0)
                        link = MathF.Max(link, MathF.Abs(Vector3.Distance(now[b].Translation, now[parent].Translation) - Vector3.Distance(s.Model[b].Translation, s.Model[parent].Translation)));
                }
            }
            check($"{s} way to the {name}: no deeper in the mesh than allowed", whole.Excess == 0 && worst > -.003f, $"{worst * 1000:F1} mm, told {whole.Excess * 1000:F1}");
            check($"{s} way to the {name}: smooth, bones keep their length, the same back, and however it was looked for", step < .03f && link < 1e-4f && same < 1e-4f, $"{step * 1000:F1} mm in a 200th, {link * 1000:F3} mm, {same}");

            float ends = 0;
            var (near, far, held) = (s.Model.ToArray(), s.Model.ToArray(), s.Model.ToArray());
            whole.Write(1e-4f, s.Frame, to, near, s.World);
            whole.Write(1 - 1e-4f, s.Frame, to, far, s.World);
            to.Write(s.Rig, s.Frame, held, s.World);
            for (int b = 0; b < near.Length; b++) ends = MathF.Max(ends, MathF.Max(Apart(near[b], s.Model[b]), Apart(far[b], held[b])));
            check($"{s} way to the {name}: begins at the animated arm and ends at the held one", ends < .01f, $"off by {ends}");
        }

        // The fingers are left out: a pose read from bones counts them as flat.
        float[] Gaps(ArmPose p) => [.. s.Limbs(p, ArmWay.Soft).Take(3 + ArmRig.PalmLimbs).Select(l => s.Mesh.Query(l.Sweep, s.Own, .1f).Gap + l.Press)];
    }

    const float Up = .45f; // on the torso: high enough that no arm gets to the middle of the back
    /// <summary>A hand dragged past what an arm can follow, a jump, and clicks no arm can hold.</summary>
    static void Sliding(Action<string, bool, string> check, Scene s)
    {
        ArmAsk Round(float t) => s.On(Torso, new(MathF.Sin(t) * s.Rig.Out, Up, MathF.Cos(t)));
        ArmState Take(ArmSlide slide, ArmAsk ask)
        {
            ArmState state;
            int calls = 0;
            do state = slide.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 2000);
            return state;
        }

        // Round the side to the middle of the back, where no arm gets, a while there, and back again.
        var slide = new ArmSlide(s.Rig);
        var start = Take(slide, Round(.3f));
        for (int i = 0; i < 60; i++) slide.Update(s.Frame, Round(.3f), s.Points, s.Own, 1 / 60f);
        float lift = slide.Solver.Pose.Setting.Lift;
        int lost = 0;
        float deep = 1, off = 0, stood = 0, moved = 0;
        // It may still find a place nearer the hand in the first seconds there.
        const int Turn = 390;
        for (int i = 0; i < Turn + 210 && start == ArmState.Held; i++)
        {
            float t = .3f + (i < 150 ? i : i < Turn ? 150 : Math.Max(0, Turn + 150 - i)) * .019f;
            var before = slide.Spot;
            if (slide.Update(s.Frame, Round(t), s.Points, s.Own, 1 / 60f) != ArmState.Held) lost++;
            if (i % 5 == 0) deep = MathF.Min(deep, s.Limbs(slide.Solver.Pose).Min(l => s.Mesh.Query(l.Sweep, s.Own, l.Press) is var c && c.Quality == Quality.ProvenClear ? c.Gap + l.Press : -1));
            if (i == Turn - 1) stood = Vector3.Distance(slide.Spot, Round(t).Spot);
            if (i is >= Turn - 30 and < Turn) moved += Vector3.Distance(before, slide.Spot);
            off = Vector3.Distance(slide.Spot, Round(t).Spot);
        }
        check($"{s} dragged to the back: stays on the skin at the edge, clear of the body, and never lets go", start == ArmState.Held && lost == 0 && deep >= 0 && stood > .02f && moved < .002f,
            $"{start}, lost {lost}, {deep * 1000:F1} mm, stands {stood * 100:F1} cm off, moves {moved * 1000:F1} mm there");
        check($"{s} comes back with the mouse", off < .004f, $"off by {off * 1000:F1} mm");
        float after = slide.Solver.Pose.Setting.Lift;
        check($"{s} lies as low as before when it is back", after < lift + .003f, $"palm {after * 1000:F1} mm up, {lift * 1000:F1} before");

        // The first spot on that way that no arm can hold: the hand goes beside it. The middle of the back stays refused.
        float edge = .3f;
        while (edge < 3 && s.Find(Round(edge)).State == ArmState.Held) edge += .04f;
        var near = new ArmSlide(s.Rig);
        var state = Take(near, Round(edge));
        float beside = Vector3.Distance(near.Spot, Round(edge).Spot);
        check($"{s} a click just past the edge is held beside it", edge is > .5f and < 3 && state == ArmState.Held && beside < .055f, $"at {edge:F2}, {state}, {beside * 100:F1} cm off");
        var none = new ArmSlide(s.Rig);
        state = Take(none, s.On(Torso, new(0, .3f, -1)));
        var stays = none.Update(s.Frame, s.On(Torso, new(0, .3f, -1)), s.Points, s.Own, 1 / 60f);
        check($"{s} the middle of the back is declined and costs nothing after", state == ArmState.Refused && stays == ArmState.Refused && none.Queries == 0, $"{state}, {stays}, {none.Queries}");

        // To another place at once: held where it is until there is an arm there. And nothing allocated in all of it.
        var hip = s.On(Hips, new(s.Rig.Out, .1f, .3f));
        long bytes = long.MaxValue;
        int calls = 0, switches = 0, gone = 0;
        float there = 0;
        for (int round = 0; round < 4; round++)
        {
            slide.Release();
            long had = GC.GetAllocatedBytesForCurrentThread();
            while (slide.Update(s.Frame, Round(.3f), s.Points, s.Own, 1 / 60f) == ArmState.Searching) { }
            (calls, switches, gone) = (0, 0, 0);
            for (int i = 0; i < 200; i++)
            {
                if (slide.Update(s.Frame, hip, s.Points, s.Own, 1 / 60f) != ArmState.Held) gone++;
                if (slide.Switched) (switches, calls) = (switches + 1, i);
            }
            for (int i = 0; i < 60; i++) slide.Update(s.Frame, Round(2 + i * .02f), s.Points, s.Own, 1 / 60f);
            bytes = Math.Min(bytes, GC.GetAllocatedBytesForCurrentThread() - had);
            for (int i = 0; i < 200; i++) slide.Update(s.Frame, hip, s.Points, s.Own, 1 / 60f);
            there = Vector3.Distance(slide.Spot, hip.Spot);
        }
        check($"{s} goes over to a spot that jumped", switches == 1 && gone == 0 && there < .004f, $"{switches} times, after {calls} calls, lost {gone}, off by {there * 1000:F1} mm");
        check($"{s} slides without allocating", bytes == 0, $"{bytes} B");

        // A stroke on the same body, with a pause past the limit and a return. A deliberate jump
        // is still a new placement, even with a shown arm supplied for the whole drag.
        slide.Release();
        start = Take(slide, Round(.3f));
        lost = switches = 0;
        float gain = 0;
        for (int i = 0; i <= 420; i++)
        {
            var ask = Round(.3f + Math.Clamp(Math.Min(i, 360 - i), 0, 130) * .019f);
            var held = slide.Following = slide.Solver.Pose;
            var lastSpot = slide.Spot;
            if (Take(slide, ask) != ArmState.Held) lost++;
            if (i == 130) gain = Vector3.Distance(Round(.3f).Spot, lastSpot);
            if (i > 160 && i < 230 && slide.Switched && Vector3.Distance(slide.Solver.Pose.ElbowAt, held.ElbowAt) > .1f) switches++;
        }
        off = Vector3.Distance(slide.Spot, Round(.3f).Spot);
        check($"{s} pausing a stroke at the edge keeps the arm there until the mouse comes back",
            start == ArmState.Held && gain > .1f && lost == 0 && switches == 0 && off < .01f,
            $"went {gain * 100:F1} cm, lost {lost}, changed {switches}, back within {off * 1000:F1} mm");
        for (int i = 0; i < 120; i++)
        {
            slide.Following = slide.Solver.Pose;
            Take(slide, hip);
        }
        there = Vector3.Distance(slide.Spot, hip.Spot);
        slide.Release();
        check($"{s} a deliberate jump still reaches the hip and release forgets the stroke",
            there < .004f && !slide.Following.Reaches, $"off by {there * 1000:F1} mm");

        // A spot on the skin goes with it.
        var turned = Matrix4x4.CreateRotationZ(.4f) * Matrix4x4.CreateTranslation(.2f, .1f, 0);
        var live = new ClearanceFrame(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, Matrix4x4.Identity)));
        var skin = new PointSurface(live.Snapshot);
        skin.Rebind(s.Own);
        Matrix4x4.Invert(s.World, out var home);
        var at = new ArmAsk(Vector3.Transform(hip.Spot, home), Vector3.Normalize(Vector3.TransformNormal(hip.Outward, home)));
        var anchor = skin.Anchor(at.Spot, at.Outward);
        live.Bind([new(1, s.Model, Vector3.One, turned)]);
        skin.Rebind(s.Own);
        var now = skin.Where(anchor);
        float apart = now is { } n ? Vector3.Distance(n.At, Vector3.Transform(at.Spot, turned)) + .1f * Vector3.Distance(n.Facing, Vector3.TransformNormal(at.Outward, turned)) : 1;
        check($"{s} a spot on the skin goes with it", apart < 1e-4f, $"off by {apart * 1000:F3} mm");

        // The body comes into the arm and goes out again, the asked spot stays on its skin: the hand has to be back there.
        ArmFrame Lean(float forward, float aside, float twist)
        {
            var model = Leant(s, forward, aside, twist);
            live.Bind([new(1, model, Vector3.One, Matrix4x4.Identity)]);
            skin.Rebind(s.Own);
            return s.Rig.Read(model, Matrix4x4.Identity);
        }
        ArmState Ask(ArmSlide of, ArmFrame frame, ArmAsk ask, int times)
        {
            for (int i = 0; i < times; i++) of.Update(frame, ask, skin, s.Own, 1 / 60f);
            return of.Update(frame, ask, skin, s.Own, 1 / 60f);
        }
        var random = new Random(4);
        float Any(float least, float most) => least + random.NextSingle() * (most - least);
        int pushed = 0, away = 0, straight = 0;
        for (int k = 0; k < 120; k++)
        {
            var frame = Lean(0, 0, 0);
            var ask = At(k % 2 == 0 ? Hips : Torso, new(s.Rig.Out * Any(-.2f, 1), Any(-.7f, .7f), Any(-.2f, 1)));
            var hand = new ArmSlide(s.Rig);
            if (Ask(hand, frame, ask, 200) != ArmState.Held || Vector3.Distance(hand.Spot, ask.Spot) > .004f) continue;
            var on = skin.Anchor(ask.Spot, ask.Outward);
            float far = 0;
            var (f, a, t) = (Any(0, .5f), Any(-.35f, .35f), Any(-.3f, .3f));
            for (int i = 0; i <= 120; i++)
            {
                float w = MathF.Sin(i / 120f * MathF.PI);
                frame = Lean(f * w, a * w, t * w);
                var (place, facing) = skin.Where(on)!.Value;
                hand.Update(frame, new(place, facing), skin, s.Own, 1 / 60f);
                far = MathF.Max(far, Vector3.Distance(hand.Spot, place));
            }
            if (hand.Solver.State != ArmState.Held || far < .005f) continue;
            pushed++;
            Ask(hand, Lean(0, 0, 0), ask, 600);
            // Along the skin: where two pieces lie over each other it may be on the other one. An arm all but straight is at the end of its reach, where
            // it may find no way back that is worth another arm.
            var rest = hand.Spot - ask.Spot;
            if ((rest - hand.Outward * Vector3.Dot(rest, hand.Outward)).Length() <= .006f) continue;
            if (hand.Leading.Pose.Angles.Bend < 10) straight++;
            else away++;
        }
        check($"{s} is back on its spot after the body pushed it off", pushed > 2 && away == 0 && straight <= 1, $"{away} of {pushed} stayed away, {straight} more with the arm all but straight");

        // Refused as the body stands, looked for again once it has turned.
        int freed = 0, still = 0;
        for (int k = 0; k < 400 && freed < 4; k++)
        {
            var ask = At(Hips, new(Any(-1, 1), Any(-1, 1), Any(-1, 1)));
            var (f, a, t) = (Any(0, .5f), Any(-.4f, .4f), Any(-.8f, .8f));
            if (Ask(new ArmSlide(s.Rig), Lean(f, a, t), ask, 200) != ArmState.Held) continue;
            var hand = new ArmSlide(s.Rig);
            if (Ask(hand, Lean(0, 0, 0), ask, 200) != ArmState.Refused) continue;
            freed++;
            if (Ask(hand, Lean(f, a, t), ask, 400) != ArmState.Held) still++;
        }
        check($"{s} takes a refused spot once the body has turned", freed > 1 && still == 0, $"{still} of {freed} stay refused");

        // Released, then another surface: nothing of the old one is left.
        var upright = Lean(0, 0, 0);
        var near2 = At(Torso, new(.3f * s.Rig.Out, .3f, 1));
        var other = new ArmSlide(s.Rig);
        Ask(other, upright, near2, 60);
        other.Release();
        skin = new PointSurface(live.Snapshot, .03f);
        skin.Rebind(s.Own);
        check($"{s} takes another surface after a release", Ask(other, upright, near2, 60) == ArmState.Held, other.Solver.State.ToString());
        Ask(other, upright, near2 with { Spot = near2.Spot + near2.Outward * .001f }, 200);
        check($"{s} is not at an edge once it is there", !other.AtEdge, $"{other.AtEdge}");
    }

    /// <summary>Hands that are left alone while the body sways as in an emote. Each stays as it lies once it has been through a few rounds. The mouse takes it along as ever.</summary>
    static void Still(Action<string, bool, string> check, Scene s)
    {
        const float tick = 1 / 60f, loop = 1.8f;
        const int still = 540, watched = 216; // two rounds of the emote
        var live = new ClearanceFrame(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, Matrix4x4.Identity)));
        var skin = new PointSurface(live.Snapshot);
        skin.Rebind(s.Own);
        ArmFrame Sway(float a)
        {
            var model = Leant(s, .1f * MathF.Sin(a), .12f * MathF.Cos(a), .1f * MathF.Sin(a));
            live.Bind([new(1, model, Vector3.One, Matrix4x4.Identity)]);
            skin.Rebind(s.Own);
            return s.Rig.Read(model, Matrix4x4.Identity);
        }
        List<(SkinAnchor On, ArmSlide Slide)> hands = [];
        var frame = Sway(0);
        // The least room of the palm and the fingers, with what a moving hand may press in.
        float Room(in ArmPose pose)
        {
            float least = 1;
            for (int i = -ArmRig.PalmLimbs; i < ArmRig.Fingers * 2; i++)
            {
                var sweep = i < 0 ? ArmPose.PalmSweep(s.Rig, frame, ~i, pose.WristAt, pose.Hand) : ArmPose.FingerSweep(s.Rig, frame, i / 2, i % 2, pose.Grip[i / 2], pose.WristAt, pose.Hand);
                var c = skin.Query(sweep, s.Own, .03f);
                least = MathF.Min(least, c.Gap - c.Error + (i < 0 ? ArmSolver.PalmPress : ArmSolver.HandPress));
            }
            return least;
        }
        foreach (var part in new[] { Torso, Hips })
            for (int k = 0; k < 16; k++)
            {
                var ask = At(part, new(s.Rig.Out * (k % 4 - 1) * .5f, (k / 4 - 1.5f) * .5f, 1));
                var slide = new ArmSlide(s.Rig);
                ArmState state;
                do state = slide.Update(frame, ask, skin, s.Own, tick); while (state == ArmState.Searching);
                if (state == ArmState.Held && Vector3.Distance(slide.Spot, ask.Spot) < .003f) hands.Add((skin.Anchor(ask.Spot, ask.Outward), slide));
            }
        int lost = 0, over = 0, restless = 0;
        float bent = 0, lifted = 0, deep = 1;
        var from = new ArmPose[hands.Count];
        for (int i = 1; i <= still + watched; i++)
        {
            frame = Sway(i * tick / loop * MathF.Tau);
            for (int h = 0; h < hands.Count; h++)
            {
                var (on, slide) = hands[h];
                var now = skin.Where(on)!.Value;
                if (slide.Update(frame, new(now.At, now.Facing), skin, s.Own, tick) != ArmState.Held)
                {
                    lost++;
                    slide.Release();
                    continue;
                }
                var pose = slide.Solver.Pose;
                if (i == still) from[h] = pose;
                if (i <= still) continue;
                if (slide.Switched) over++;
                float most = 0;
                for (int f = 0; f < ArmRig.Fingers; f++) most = MathF.Max(most, Vector2.Distance(pose.Grip[f], from[h].Grip[f]));
                if (most > 2 || MathF.Abs(pose.Setting.Lift - from[h].Setting.Lift) > .001f) restless++;
                (bent, lifted) = (MathF.Max(bent, most), MathF.Max(lifted, MathF.Abs(pose.Setting.Lift - from[h].Setting.Lift)));
                deep = MathF.Min(deep, Room(pose));
            }
        }
        check($"{s} hands left on a body that sways lie still", hands.Count > 10 && lost == 0 && over == 0 && restless <= hands.Count * watched * .02f && deep > -.0065f,
            $"{hands.Count} hands, lost {lost}, over to another arm {over} times, not still in {restless} of {hands.Count * watched} frames, a finger by {bent:F1} degrees at most, the palm by {lifted * 1000:F1} mm, {-deep * 1000:F1} mm deeper than a moving one");
        // And on again with the mouse: as firm as ever.
        int stuck = 0;
        float left = 1;
        foreach (var (on, slide) in hands)
        {
            var now = skin.Where(on)!.Value;
            var to = Vector3.Normalize(Vector3.Cross(now.Facing, Vector3.UnitX));
            var was = slide.Spot;
            for (int i = 1; i <= 30; i++)
            {
                var at = now.At + to * MathF.Min(i * .004f, .06f);
                if (skin.Skin(at, now.Facing, .008f) is { } near) at = near.At;
                slide.Update(frame, new(at, now.Facing), skin, s.Own, tick);
            }
            if (slide.Solver.State != ArmState.Held || Vector3.Distance(slide.Spot, was) < .02f) stuck++;
            else left = MathF.Min(left, Room(slide.Solver.Pose));
        }
        check($"{s} and go with the mouse again, no deeper than one that never rested", stuck <= hands.Count / 4 && left > -.001f, $"{stuck} of {hands.Count} stayed behind, {-left * 1000:F1} mm too deep");
    }

    /// <summary>The body with its trunk, and all that hangs on it, turned about the waist.</summary>
    static Matrix4x4[] Leant(Scene s, float forward, float aside, float twist)
    {
        int chest = Array.FindIndex(s.Body.Bones.ToArray(), b => b.Name == "j_sebo_c");
        var waist = new Vector3(0, 1, 0);
        var turn = Matrix4x4.CreateTranslation(-waist) * Matrix4x4.CreateRotationX(forward) * Matrix4x4.CreateRotationZ(aside) * Matrix4x4.CreateRotationY(twist) * Matrix4x4.CreateTranslation(waist);
        var model = (Matrix4x4[])s.Model.Clone();
        for (int b = 0; b < model.Length; b++)
            for (int a = b; a >= 0; a = s.Body.Bones[a].Parent)
                if (a == chest)
                {
                    model[b] *= turn;
                    break;
                }
        return model;
    }

    /// <summary>A spot on one of the globes of a body that stands in the common space's middle.</summary>
    static ArmAsk At((Vector3 At, Vector3 Size) globe, Vector3 unit)
    {
        unit = Vector3.Normalize(unit);
        return new(globe.At + globe.Size * unit, Vector3.Normalize(unit / globe.Size));
    }

    /// <summary>The held arm goes after the one that leads it.</summary>
    static void Eased(Action<string, bool, string> check, Scene s)
    {
        const float speed = .3f, around = .12f; // metres a second, and metres of skin for a radian
        // From the belly to the side in half a second and back, then a rest.
        ArmAsk Round(float seconds) => s.On(Torso, new(MathF.Sin(At(seconds)) * s.Rig.Out, -.3f, MathF.Cos(At(seconds))));
        float At(float seconds) => .3f + speed / around * MathF.Max(0, MathF.Min(seconds, .96f - seconds));
        ArmSlide Hold(ArmAsk ask)
        {
            var slide = new ArmSlide(s.Rig);
            for (int i = 0; i < 2000 && slide.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f) != ArmState.Held; i++) { }
            for (int i = 0; i < 120; i++) slide.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
            return slide;
        }

        (Vector3 Spot, Vector3 Elbow, Vector3 Wrist)[] Drag(int rate, out string bad)
        {
            var slide = Hold(Round(0));
            List<(Vector3, Vector3, Vector3)> at = [];
            int lost = 0, joints = 0, inside = 0, over = 0, hitches = 0;
            float most = 0;
            var (last, before) = (slide.Solver.Pose, slide.Solver.Pose);
            for (int i = 1; i <= 4 * rate; i++)
            {
                if (slide.Update(s.Frame, Round((float)i / rate), s.Points, s.Own, 1f / rate) != ArmState.Held) lost++;
                var pose = slide.Solver.Pose;
                // At rest it may go over to an arm that lies better: that way is the caller's.
                if (slide.Switched) (last, before, over) = (pose, pose, over + (i < rate ? 1 : 0));
                if (!pose.Reaches || ArmLimits.Keep(pose.Angles).Most > 1) joints++;
                if (i % 5 == 0 && s.Limbs(pose).Any(l => s.Mesh.Query(l.Sweep, s.Own, l.Press).Quality != Quality.ProvenClear)) inside++;
                most = MathF.Max(most, MathF.Max(Vector3.Distance(last.ElbowAt, pose.ElbowAt), Vector3.Distance(last.WristAt, pose.WristAt)));
                if ((pose.ElbowAt - 2 * last.ElbowAt + before.ElbowAt).Length() > .005f) hitches++;
                (before, last) = (last, pose);
                if (i % (rate / 6) == 0) at.Add((slide.Spot, pose.ElbowAt, pose.WristAt));
            }
            var end = slide.Solver.Pose;
            slide.Update(s.Frame, Round(9), s.Points, s.Own, 1f / rate);
            bool rests = slide.Arrived && end.ElbowAt == slide.Solver.Pose.ElbowAt && slide.Solver.Pose.ElbowAt == slide.Leading.Pose.ElbowAt && slide.Solver.Pose.Hand == slide.Leading.Pose.Hand;
            float off = Vector3.Distance(slide.Spot, Round(9).Spot);
            bad = lost + joints + inside + over == 0 && rests && off < .002f && most < .0351f && (rate < 60 || hitches < 5) ? "" :
                $"{rate} a second: lost {lost}, past a joint {joints}, in the body {inside}, over {over}, rests {rests}, {off * 1000:F1} mm off, at most {most * 1000:F1} mm a frame, {hitches} hitches; ";
            return [.. at];
        }

        var drags = new[] { 30, 60, 144 }.Select(rate => (At: Drag(rate, out var bad), Bad: bad)).ToArray();
        check($"{s} the held arm of a dragged hand: joints in range, out of the body, evenly, and in the end the one that leads, still", drags.All(d => d.Bad == ""), string.Concat(drags.Select(d => d.Bad)));
        float spots = 0, wrists = 0;
        // On its way, and not the elbow: which arm it goes over to and comes to rest in depends on the steps the leading one made.
        for (int i = 0; i < 5; i++)
            foreach (var other in new[] { drags[0].At, drags[2].At })
                (spots, wrists) = (MathF.Max(spots, Vector3.Distance(drags[1].At[i].Spot, other[i].Spot)), MathF.Max(wrists, Vector3.Distance(drags[1].At[i].Wrist, other[i].Wrist)));
        check($"{s} the same way at 30, 60 and 144 frames a second", spots < .012f && wrists < .03f, $"spot {spots * 1000:F1} mm apart at most, wrist {wrists * 1000:F1}");

        // Another start in the middle of it: from the arm as it was shown, with no speed left.
        ArmSlide Under()
        {
            var slide = Hold(Round(0));
            for (int i = 1; i <= 30; i++) slide.Update(s.Frame, Round(i / 60f), s.Points, s.Own, 1 / 60f);
            return slide;
        }
        var moving = Under();
        bool under = !moving.Arrived;
        var (shown, spot, from) = (moving.Solver.Pose, moving.Spot, moving.Start!.Value);
        var next = new ArmSlide(s.Rig);
        bool began = next.Begin(from, s.Frame, Round(.5f), s.Points, s.Own, 1 / 60f);
        float apart = Vector3.Distance(next.Solver.Pose.ElbowAt, shown.ElbowAt), beside = Vector3.Distance(next.Spot, spot);
        check($"{s} an arm handed over on its way is the one that was shown", under && began && next.Arrived && apart < .012f && beside < .002f, $"{under}, {began}, elbow {apart * 1000:F1} mm off, spot {beside * 1000:F1}");
        moving.Release();
        while (moving.Update(s.Frame, Round(0), s.Points, s.Own, 1 / 60f) == ArmState.Searching) { }
        check($"{s} nothing is left of the way after a release", moving.Arrived && moving.Solver.Pose.ElbowAt == moving.Leading.Pose.ElbowAt, "");
        moving = Under();
        var hip = s.On(Hips, new(s.Rig.Out, .1f, .3f));
        bool switched = false, left = false;
        for (int i = 0; i < 200 && !switched; i++)
        {
            shown = moving.Solver.Pose;
            moving.Update(s.Frame, hip, s.Points, s.Own, 1 / 60f);
            (switched, left) = (moving.Switched, moving.Left.ElbowAt == shown.ElbowAt);
        }
        check($"{s} over to another arm at once, from the one that was shown", switched && left && moving.Arrived && moving.Solver.Pose.ElbowAt == moving.Leading.Pose.ElbowAt, $"{switched}, {left}");
    }

    /// <summary>Clicks with nothing to hold within the usual 5 cm.</summary>
    static void Reaching(Action<string, bool, string> check, Scene s)
    {
        ArmAsk Round(float t) => s.On(Torso, new(MathF.Sin(t) * s.Rig.Out, Up, MathF.Cos(t)));
        ArmState Take(ArmSlide slide, ArmAsk ask)
        {
            ArmState state;
            do state = slide.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
            while (state == ArmState.Searching);
            return state;
        }

        // Round the side toward the back until 5 cm don't do any more.
        float t = 1, moved = 0;
        ArmSlide close = new(s.Rig), wide = new(s.Rig) { Reach = .15f };
        while (t < 3 && Take(close = new(s.Rig), Round(t)) == ArmState.Held) t += .04f;
        var ask = Round(t);
        var state = Take(wide, ask);
        float first = Vector3.Distance(wide.Spot, ask.Spot);
        float clear = s.Limbs(wide.Solver.Pose).Min(l => s.Mesh.Query(l.Sweep, s.Own, l.Press) is var c && c.Quality == Quality.ProvenClear ? c.Gap + l.Press : -1);
        int over = 0, lost = 0;
        for (int i = 0; i < 600; i++)
        {
            var before = wide.Spot;
            if (wide.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f) != ArmState.Held) lost++;
            if (wide.Switched) over++;
            if (i >= 480) moved += Vector3.Distance(before, wide.Spot);
        }
        float off = Vector3.Distance(wide.Spot, ask.Spot);
        check($"{s} a spot with no arm within 5 cm is held within 15, and the hand comes to rest", close.Solver.State != ArmState.Held && state == ArmState.Held && first is > .045f and < .155f
            && clear >= 0 && lost == 0 && over < 2 && moved < .001f && off <= first + .001f,
            $"at {t:F2}, {state} {first * 100:F1} cm off, {clear * 1000:F1} mm clear, then {off * 100:F1} cm off, over {over} times, lost {lost}, moves {moved * 1000:F1} mm there");
        close.Reach = .15f;
        state = Take(close, ask);
        off = Vector3.Distance(close.Spot, ask.Spot);
        check($"{s} looks on further off after a refusal", state == ArmState.Held && off is > .045f and < .155f, $"{state}, {off * 100:F1} cm off");

        close.Reach = 1;
        float most = close.Reach;
        close.Reach = 0;
        int held = 0, worse = 0;
        for (t = .3f; t < 3; t += .15f)
        {
            ArmSlide usual = new(s.Rig), further = new(s.Rig) { Reach = .15f };
            if (Take(usual, Round(t)) != ArmState.Held) continue;
            held++;
            // Another place of the same ring is as good.
            if (Take(further, Round(t)) != ArmState.Held || Vector3.Distance(further.Spot, Round(t).Spot) > Vector3.Distance(usual.Spot, Round(t).Spot) + .005f) worse++;
        }
        check($"{s} looks 5 cm far unless told, 60 at most, and takes what is near first", (new ArmSlide(s.Rig).Reach, close.Reach, most) == (.05f, .05f, .6f) && held > 3 && worse == 0, $"{worse} of {held} further off");
    }

    // What a search costs, found or not, and that it is the same one however it is cut into calls.
    static void Searching(Action<string, bool, string> check, Scene s)
    {
        int spots = 0, refused = 0, unlike = 0, wrong = 0, most = 0;
        float past = 0, collar = 0;
        long bytes = 0;
        var solver = new ArmSolver(s.Rig);
        for (float x = -.9f; x <= .91f; x += .15f)
            for (float y = -.9f; y <= .91f; y += .3f)
                foreach (float z in new[] { 1f, -1 })
                {
                    spots++;
                    var ask = s.On(Torso, new(s.Rig.Out * x, y, z));
                    ArmState state = default;
                    int asked = 0;
                    long least = long.MaxValue;
                    // What the search allocates it allocates every time. The runtime now and then adds some of its own.
                    for (int round = 0; round < 3 && least > 0; round++)
                    {
                        solver.Release();
                        asked = 0;
                        long before = GC.GetAllocatedBytesForCurrentThread();
                        do
                        {
                            state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
                            asked += solver.Queries;
                        } while (state == ArmState.Searching);
                        least = Math.Min(least, GC.GetAllocatedBytesForCurrentThread() - before);
                    }
                    bytes += least;
                    most = Math.Max(most, asked);
                    var pose = solver.Pose;
                    solver.Release();
                    ArmState again;
                    do again = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f, 2000);
                    while (again == ArmState.Searching);
                    if (again != state || state == ArmState.Held && Vector3.Distance(solver.Pose.ElbowAt, pose.ElbowAt) > 1e-5f) unlike++;
                    if (state != ArmState.Held)
                    {
                        refused++;
                        continue;
                    }
                    past = MathF.Max(past, ArmLimits.Enter(pose.Angles).Most);
                    collar = MathF.Max(collar, MathF.Max(MathF.Abs(pose.Setting.Raise), MathF.Abs(pose.Setting.Forward)));
                    foreach (var (sweep, press) in s.Limbs(pose)) if (s.Points.Query(sweep, s.Own, press).Quality != Quality.ProvenClear) wrong++;
                }
        check($"{s} a search holds inside the joints' limits and no deeper in the body than an arm may be", spots - refused > 20 && past <= 1 && wrong == 0, $"{spots - refused} of {spots}, joints at most {past:F2}, {wrong} limbs too deep");
        check($"{s} a search finds the same arm in one call or in many, without allocating, and ends", unlike == 0 && bytes == 0 && most < 4000, $"{unlike} others, {bytes} B, {most} queries at most");
        check($"{s} the collarbone goes as far as it may and no further", collar > 9 && collar <= ArmSolver.CollarMost, $"{collar:F1} degrees");
    }

    // The shown arm where the one that comes jumps: on as it went, then over to it.
    static void Flowing(Action<string, bool, string> check, Scene s)
    {
        ArmPose? from = null, to = null;
        for (float x = .1f; x <= .7f && to == null; x += .1f)
            if (s.Find(s.On(Torso, new(s.Rig.Out * x, .1f, 1))) is { State: ArmState.Held } found)
                if (from is not { } first) from = found.Solver.Pose;
                else if (Vector3.Distance(first.ElbowAt, found.Solver.Pose.ElbowAt) > .04f) to = found.Solver.Pose;
        if (from is not { } a || to is not { } b)
        {
            check($"{s} two arms to go over between", false, "");
            return;
        }
        // Feed the last step a chord that goes inside the torso before coming out again. The checked
        // arm must improve the actual shown palm, keep moving and settle at the far end without a jump.
        var chord = ArmPose.Beside(s.Rig, s.Frame, a, Vector3.Transform(s.Rig.PalmSide, a.Hand) * .028f, default, default, 0, 0);
        float Gap(ArmPose pose) {
            float gap = 1;
            for (int p = 0; p < ArmRig.PalmLimbs; p++) {
                var sweep = ArmPose.PalmSweep(s.Rig, s.Frame, p, pose.WristAt, pose.Hand);
                gap = MathF.Min(gap, s.Points.Query(sweep, s.Own, .1f).Gap);
            }
            return gap;
        }
        var stroke = new ArmFlow(s.Rig);
        var beforeStroke = stroke.Next(s.Frame, a, 1 / 60f);
        stroke.Stroke = s.Points;
        float room = 1, stepMost = 0;
        long allocated = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 180; i++) {
            var shown = stroke.Next(s.Frame, i < 30 ? chord : b, 1 / 60f);
            room = MathF.Min(room, Gap(shown));
            stepMost = MathF.Max(stepMost, Vector3.Distance(beforeStroke.WristAt, shown.WristAt));
            beforeStroke = shown;
        }
        allocated = GC.GetAllocatedBytesForCurrentThread() - allocated;
        check($"{s} a smoothed stroke rides over the torso and comes down on the next spot",
            Gap(chord) < -.015f && room >= -ArmSolver.PalmPress - ArmEase.Give && stepMost < .03f &&
            Vector3.Distance(beforeStroke.WristAt, b.WristAt) < .001f && allocated == 0,
            $"chord {Gap(chord) * 1000:F1}, shown {room * 1000:F1}, step {stepMost * 1000:F1} mm, {allocated} B");
        // The skin steps away just as the first drag sample arrives. Starting a stroke
        // changes how the wrist clears the surface, but the arm still rides on the same spot.
        var starting = new ArmFlow(s.Rig);
        for (int i = 0; i < 3; i++) starting.Next(s.Frame, a, 1 / 60f, heldAt: s.Frame.ToWorld(a.WristAt));
        var moved = ArmPose.Beside(s.Rig, s.Frame, a, Vector3.Transform(s.Rig.PalmSide, a.Hand) * -.014f, default, default, 0, 0);
        starting.Stroke = s.Points;
        var firstStep = starting.Next(s.Frame, moved, 1 / 60f, heldAt: s.Frame.ToWorld(moved.WristAt));
        float firstSlip = Vector3.Distance(firstStep.WristAt, moved.WristAt);
        check($"{s} a stroke starts on the moving grip", firstSlip < .001f, $"{firstSlip * 1000:F3} mm");

        var edge = ArmPose.PalmSweep(s.Rig, s.Frame, 0, a.WristAt, a.Hand);
        var close = new Says(s.Points, (sweep, c) => Vector3.Distance(sweep.A, edge.A) < .001f ? c with { Gap = -.025f } : c);
        check($"{s} switching to the fingertips checks the outer palm too", ArmFlow.Straight(s.Rig, s.Frame, a, a, close, s.Own)
            && !ArmFlow.Slides(s.Rig, s.Frame, a, a, close, s.Own, out _), "");
        var tip = ArmPose.FingerSweep(s.Rig, s.Frame, 3, 1, a.Grip[3], a.WristAt, a.Hand);
        var caught = new Says(s.Points, (sweep, c) => Vector3.Distance(sweep.B, tip.B) < .001f ? c with { Gap = -.04f } : c);
        check($"{s} a free palm cannot take a shortcut when the little finger catches",
            ArmFlow.Straight(s.Rig, s.Frame, a, a, caught, s.Own) && !ArmFlow.Slides(s.Rig, s.Frame, a, a, caught, s.Own, out _), "");
        foreach (int fps in new[] { 30, 60, 144 })
        {
            var flow = new ArmFlow(s.Rig);
            float tick = 1f / fps, change = 0, past = 0, still = 0, left = 0, fastest = 0;
            Vector3 was = a.ElbowAt, before = a.ElbowAt;
            for (int i = 0; i < fps; i++) still = MathF.Max(still, Vector3.Distance(flow.Next(s.Frame, a, tick).ElbowAt, a.ElbowAt));
            bool idle = !flow.Eases;
            long bytes = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 2 * fps; i++)
            {
                var shown = flow.Next(s.Frame, b, tick);
                var at = shown.ElbowAt;
                change = MathF.Max(change, (at - 2 * was + before).Length() / tick);
                fastest = MathF.Max(fastest, Vector3.Distance(at, was) / tick);
                past = MathF.Max(past, ArmLimits.Keep(shown.Angles).Most);
                (before, was, left) = (was, at, Vector3.Distance(at, b.ElbowAt));
            }
            bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
            float far = Vector3.Distance(a.ElbowAt, b.ElbowAt);
            check($"{s} {fps} fps: the shown arm goes over to another without a jerk and gets there", still == 0 && idle && left < 1e-4f && !flow.Eases && change < 20 * tick * 1.5f + .05f && fastest < 12 * far && bytes == 0,
                $"{far * 100:F1} cm, speed changes by {change:F2} m/s a frame at most, {fastest:F1} m/s, {left * 1000:F2} mm left, {bytes} B");
            check($"{s} {fps} fps: and hardly past the joints' limits on its way", past <= 1.3f, $"{past:F3}");
            // The target animates at half the draw rate. The held hand must go with the skin,
            // even though its velocity alternates between moving and stopped on successive frames.
            var carried = new ArmFlow(s.Rig);
            var paired = new ArmFlow(s.Rig);
            float slip = 0, pairedSlip = 0;
            var offset = Vector3.Zero;
            long fromBytes = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < fps * 3; i++)
            {
                float t = (i - i % 2) * tick * MathF.Tau;
                var shift = new Vector3(.012f * MathF.Sin(t), .02f * MathF.Sin(2 * t), 0);
                var held = ArmPose.Beside(s.Rig, s.Frame, a, shift, default, default, 0, 0);
                var shown = carried.Next(s.Frame, held, tick, heldAt: s.Frame.ToWorld(held.WristAt + s.Rig.PalmPoint));
                slip = MathF.Max(slip, Vector3.Distance(shown.WristAt, held.WristAt));
                // A 10 Hz message moves the reference point without moving the wrist relative to the skin.
                var spot = held.WristAt + s.Rig.PalmPoint;
                var seen = paired.Next(s.Frame, held, tick, heldAt: s.Frame.ToWorld(spot + offset));
                if (i * 10 / fps != (i - 1) * 10 / fps)
                {
                    offset = offset == default ? new Vector3(.024f, .013f, -.007f) : default;
                    paired.FollowFrom(s.Frame, s.Frame.ToWorld(spot + offset));
                }
                pairedSlip = MathF.Max(pairedSlip, Vector3.Distance(seen.WristAt, shown.WristAt));
            }
            long used = GC.GetAllocatedBytesForCurrentThread() - fromBytes;
            check($"{s} {fps} fps: a fixed grip stays on dancing skin", slip < .003f && used == 0, $"{slip * 1000:F2} mm, {used} B");
            check($"{s} {fps} fps: changing a grip's reference follows the same dance without adding motion", pairedSlip < .0001f, $"{pairedSlip * 1000:F3} mm");
        }
        // Another jump while the first is still made up for, and one after a frame that took too long to say how fast it went.
        foreach (bool late in new[] { false, true })
        {
            var flow = new ArmFlow(s.Rig);
            for (int i = 0; i < 5; i++) flow.Next(s.Frame, a, 1 / 60f);
            if (late) flow.Next(s.Frame, a, .12f);
            float step = 0;
            var was = a;
            for (int i = 0; i < 120; i++)
            {
                var shown = flow.Next(s.Frame, !late && i == 1 ? a : b, 1 / 60f);
                step = MathF.Max(step, MathF.Max(Vector3.Distance(shown.ElbowAt, was.ElbowAt), Vector3.Distance(shown.WristAt, was.WristAt)));
                was = shown;
            }
            check($"{s} a jump {(late ? "after a long frame" : "there, back and there again")} makes no leap", step < 5.5f / 60 && !flow.Eases, $"{step * 1000:F0} mm in a frame at most");
        }
        // The one it jumps to goes on from there, all the way to one far off within .15 s.
        var arms = new Vector3[] { new(.5f, -.6f, .8f), new(-.6f, .1f, .8f), new(.2f, .8f, .8f), new(-.3f, -.8f, .7f), new(.8f, .3f, .4f), new(.1f, .1f, 1) }
            .Select(u => s.Find(s.On(Torso, u with { X = u.X * s.Rig.Out }))).Where(f => f.State == ArmState.Held).Select(f => f.Solver.Pose).ToArray();
        (a, b) = arms.SelectMany(x => arms.Select(y => (x, y))).Where(p => ArmFlow.Straight(s.Rig, s.Frame, p.x, p.y)).MaxBy(p => Vector3.Distance(p.x.WristAt, p.y.WristAt));
        // Check the route itself. Limiting only the displayed hand lets it cut across the curve.
        {
            var way = new ArmWay(s.Rig);
            var (model, now) = (s.Model.ToArray(), s.Model.ToArray());
            a.Write(s.Rig, s.Frame, model, s.World);
            var start = s.Rig.Read(model, s.World);
            way.Find(start, model, s.World, b, s.Points, s.Own, 1_000_000, sliding: true);
            foreach (int fps in new[] { 30, 60, 144 })
            {
                float tick = 1f / fps, peak = 0, share = 0;
                var was = a;
                for (int i = 0; i < fps * 2 && share < 1; i++)
                {
                    model.CopyTo(now, 0);
                    share = way.Go(share, 1, tick, start, model, s.World, b, longest: .1f);
                    var shown = way.Write(share, start, b, now, s.World);
                    peak = MathF.Max(peak, ArmFlow.Step(was, shown) / tick);
                    was = shown;
                }
                check($"{s} {fps} fps: a stroke transfer keeps pace with the display",
                    share == 1 && peak <= ArmFlow.Sliding * 1.05f && Vector3.Distance(was.WristAt, b.WristAt) < .001f,
                    $"share {share:F3}, peak {peak:F3} m/s");
            }
        }
        foreach (int fps in new[] { 20, 60 })
        {
            var flow = new ArmFlow(s.Rig);
            float tick = 1f / fps, push = 0, left = 0;
            for (int i = 0; i < 5; i++) flow.Next(s.Frame, a, tick);
            var (was, before) = (a, a);
            for (int i = 0; i < 2 * fps; i++)
            {
                float t = MathF.Min(1, (i + 1) * tick / .15f);
                var goes = ArmPose.Between(s.Rig, s.Frame, a, b, Vector3.Lerp(a.WristAt, b.WristAt, t), 0, t);
                var shown = flow.Next(s.Frame, goes, tick);
                push = MathF.Max(push, MathF.Max((shown.ElbowAt - 2 * was.ElbowAt + before.ElbowAt).Length(), (shown.WristAt - 2 * was.WristAt + before.WristAt).Length()) / (tick * tick));
                (before, was, left) = (was, shown, Vector3.Distance(shown.WristAt, b.WristAt));
            }
            check($"{s} {fps} fps: a jump to an arm that goes on: no harder", push < 30 && left < 1e-3f, $"{Vector3.Distance(a.WristAt, b.WristAt) * 100:F0} cm, pushed by {push:F1} m/s2 at most, {left * 1000:F2} mm left");
        }
        // Sent elsewhere while it is still on its way to the one it jumped to: from where it is shown.
        foreach (int fps in new[] { 20, 60 })
        {
            float tick = 1f / fps, push = 0, left = 0;
            foreach (float after in new[] { .05f, .1f, .15f, .2f, .3f, .4f })
            {
                var flow = new ArmFlow(s.Rig);
                for (int i = 0; i < 5; i++) flow.Next(s.Frame, a, tick);
                var (was, before) = (a, a);
                for (int i = 0; i < after * fps; i++) (before, was) = (was, flow.Next(s.Frame, b, tick));
                var model = s.Model.ToArray();
                was.Write(s.Rig, s.Frame, model, s.World);
                var (begin, start, way) = (model.ToArray(), s.Rig.Read(model, s.World), new ArmWay(s.Rig));
                way.Find(start, begin, s.World, a, s.Points, s.Own, 1_000_000);
                flow.Anew();
                float share = 0;
                for (int i = 0; i < 2 * fps; i++)
                {
                    begin.CopyTo(model, 0);
                    bool lies = share >= 1;
                    var shown = lies ? flow.Next(start, a, tick) : way.Write(share = way.Go(share, 1, tick, start, begin, s.World, a), start, a, model, s.World, flow, tick);
                    push = MathF.Max(push, MathF.Max((shown.ElbowAt - 2 * was.ElbowAt + before.ElbowAt).Length(), (shown.WristAt - 2 * was.WristAt + before.WristAt).Length()) / (tick * tick));
                    (before, was, left) = (was, shown, Vector3.Distance(shown.WristAt, a.WristAt));
                }
            }
            check($"{s} {fps} fps: sent elsewhere from where it is shown: no jump", push < 28 && left < 1e-3f, $"pushed by {push:F1} m/s2 at most, {left * 1000:F2} mm left");
        }
        // There and back with the arm still eased: what hangs on it leaves the animation and is back in it bit by bit.
        {
            var (way, flow) = (new ArmWay(s.Rig), new ArmFlow(s.Rig));
            way.Find(s.Frame, s.Model, s.World, a, s.Points, s.Own, 1_000_000);
            var (now, was) = (s.Model.ToArray(), s.Model.ToArray());
            float turn = 0, end = 0;
            for (int i = 1; i < 100; i++)
            {
                float w = i < 25 ? i / 24f : i < 64 ? 1 : (100 - i) / 36f;
                s.Model.CopyTo(now, 0);
                way.Write(w, s.Frame, a, now, s.World, flow, 1 / 60f, MathF.Min(1, w * 4));
                turn = MathF.Max(turn, Turned(now, was));
                if (i == 99) end = Turned(now, s.Model);
                now.CopyTo(was, 0);
            }
            check($"{s} the fingers go there and back with the hand", turn < 45 && end < 3, $"{turn:F0} degrees in a frame at most, {end:F1} off the animation at the end");

            float Turned(Matrix4x4[] x, Matrix4x4[] y)
            {
                float most = 0;
                foreach (var (b, _, _, _) in s.Rig.FingerParts)
                {
                    var by = Quaternion.Conjugate(On(x, b)) * On(y, b);
                    most = MathF.Max(most, 2 * MathF.Atan2(new Vector3(by.X, by.Y, by.Z).Length(), MathF.Abs(by.W)) * 57.29578f);
                }
                return most;
            }
            Quaternion On(Matrix4x4[] m, int b) => Quaternion.Conjugate(ArmRig.Turn(m[s.Rig.Hand])) * ArmRig.Turn(m[b]);
        }
        var gone = new ArmFlow(s.Rig);
        gone.Next(s.Frame, a, 1 / 60f);
        gone.Next(s.Frame, default, 1 / 60f);
        check($"{s} after no arm the next one is shown as it comes", Vector3.Distance(gone.Next(s.Frame, b, 1 / 60f).ElbowAt, b.ElbowAt) == 0, "");
    }

    /// <summary>From one held arm to another, in the time the way asks for.</summary>
    static void GoingOver(Action<string, bool, string> check, Scene s)
    {
        var arms = new List<ArmPose>();
        foreach (var unit in new Vector3[] { new(.5f, -.6f, .8f), new(-.6f, .1f, .8f), new(.2f, .8f, .8f), new(-.3f, -.8f, .7f), new(.8f, .3f, .4f) })
            if (s.Find(s.On(Torso, unit with { X = unit.X * s.Rig.Out })) is { State: ArmState.Held } f) arms.Add(f.Solver.Pose);
        const float tick = 1 / 60f;
        float joints = 0, jerk = 0, off = 0, longest = 0, shortest = 9;
        int ways = 0, notTaken = 0;
        long bytes = 0;
        var model = s.Model.ToArray();
        var now = s.Model.ToArray();
        foreach (var from in arms)
            foreach (var to in arms)
                foreach (bool taken in new[] { false, true })
                {
                    if (from.ElbowAt == to.ElbowAt) continue;
                    s.Model.CopyTo(model, 0);
                    from.Write(s.Rig, s.Frame, model, s.World);
                    var start = s.Rig.Read(model, s.World);
                    var (way, flow) = (new ArmWay(s.Rig), new ArmFlow(s.Rig));
                    if (!taken) way.Find(start, model, s.World, to, s.Points, s.Own, 1_000_000);
                    else
                    {
                        way.Find(start, model, s.World, to, s.Points, s.Own, 10);
                        way.Take(start, model, s.World, to);
                    }
                    if (!way.Found) notTaken++;
                    ways++;
                    (longest, shortest) = (MathF.Max(longest, way.Seconds), MathF.Min(shortest, way.Seconds));
                    for (int i = 0; i < 5; i++) flow.Next(start, from, tick);
                    var (was, before) = (from, from);
                    int last = (int)MathF.Ceiling(way.Seconds / tick);
                    long had = GC.GetAllocatedBytesForCurrentThread();
                    for (int i = 1; i <= last + 5 || flow.Eases && i < last + 120; i++)
                    {
                        model.CopyTo(now, 0);
                        var arm = way.Write(MathF.Min(1, i * tick / way.Seconds), start, to, now, s.World, flow, tick);
                        jerk = MathF.Max(jerk, MathF.Max((arm.ElbowAt - 2 * was.ElbowAt + before.ElbowAt).Length(), (arm.WristAt - 2 * was.WristAt + before.WristAt).Length()));
                        if (!taken) joints = MathF.Max(joints, ArmLimits.Keep(arm.Angles).Most);
                        (before, was) = (was, arm);
                    }
                    bytes += GC.GetAllocatedBytesForCurrentThread() - had;
                    off = MathF.Max(off, MathF.Max(Vector3.Distance(was.ElbowAt, to.ElbowAt), Vector3.Distance(was.WristAt, to.WristAt)));
                }
        check($"{s} from arm to arm: a way is there, found or taken as it is", ways >= 24 && notTaken == 0, $"{ways} ways, {notTaken} without");
        check($"{s} from arm to arm: no jerk in the time it asks for, and it gets there", jerk < .012f && off < 1e-3f && shortest > .1f && longest < 2.5f && bytes == 0,
            $"steps change by {jerk * 1000:F1} mm in a frame at most, {off * 1000:F2} mm off, {shortest:F2} to {longest:F2} s, {bytes} B");
        check($"{s} from arm to arm: hardly past the joints' limits", joints < 1.5f, $"{joints:F2}");
    }

    /// <summary>On its way to one arm, it's sent to another: from where it is.</summary>
    static void Turning(Action<string, bool, string> check, Scene s)
    {
        var arms = new List<ArmPose>();
        foreach (var unit in new Vector3[] { new(.5f, -.6f, .8f), new(-.6f, .1f, .8f), new(.2f, .8f, .8f), new(.8f, .3f, .4f) })
            if (s.Find(s.On(Torso, unit with { X = unit.X * s.Rig.Out })) is { State: ArmState.Held } f) arms.Add(f.Solver.Pose);
        const float tick = 1 / 60f;
        float jerk = 0, off = 0;
        int ways = 0;
        string worst = "";
        var model = s.Model.ToArray();
        foreach (var first in arms)
            foreach (var then in arms)
                foreach (float turns in new[] { .3f, .5f, .7f })
                {
                    if (first.ElbowAt == then.ElbowAt) continue;
                    ways++;
                    var (there, over, flow) = (new ArmWay(s.Rig), new ArmWay(s.Rig), new ArmFlow(s.Rig));
                    there.Find(s.Frame, s.Model, s.World, first, s.Points, s.Own, 1_000_000);
                    float share = 0, goes = 0;
                    ArmPose shown = default, left = default;
                    Vector3 elbow = default, wrist = default, elbowPace = default, wristPace = default;
                    var trace = new System.Text.StringBuilder();
                    float mine = 0;
                    for (int i = 0; i < 300 && (goes < 1 || flow.Eases); i++)
                    {
                        s.Model.CopyTo(model, 0);
                        if (share < turns)
                        {
                            share += tick / there.Seconds;
                            shown = there.Write(share, s.Frame, first, model, s.World, flow, tick);
                            left = shown;
                        }
                        else
                        {
                            left.Write(s.Rig, s.Frame, model, s.World);
                            var start = s.Rig.Read(model, s.World);
                            if (over.Found) goes += tick / over.Seconds;
                            else over.Find(start, model, s.World, then, s.Points, s.Own, 250);
                            shown = goes > 0 ? over.Write(MathF.Min(goes, 1), start, then, model, s.World, flow, tick) : flow.Next(s.Frame, left, tick);
                        }
                        if (i > 0)
                        {
                            var (e, w) = (shown.ElbowAt - elbow, shown.WristAt - wrist);
                            if (i > 1) mine = MathF.Max(mine, MathF.Max((e - elbowPace).Length(), (w - wristPace).Length()));
                            trace.Append($" {(goes > 0 ? "o" : share >= turns ? "w" : "")}{e.Length() * 1000:F0}/{w.Length() * 1000:F0}");
                            (elbowPace, wristPace) = (e, w);
                        }
                        (elbow, wrist) = (shown.ElbowAt, shown.WristAt);
                    }
                    if (mine > jerk) (jerk, worst) = (mine, trace.ToString());
                    off = MathF.Max(off, Vector3.Distance(shown.WristAt, then.WristAt));
                }
        check($"{s} sent to another arm half way there: no jerk", ways >= 18 && jerk < .009f && off < 1e-3f, $"{ways} ways, steps change by {jerk * 1000:F1} mm in a frame at most, {off * 1000:F1} mm off at the end;{worst}");
    }

    /// <summary>An all but straight arm that breathes: on the way to it, or from it, the arm goes along by about as much and not by centimetres.</summary>
    static void Stretched(Action<string, bool, string> check, Scene s)
    {
        float[] shorts = [.1f, .12f, .15f, .2f, .3f, .5f, .8f, 1, 1.2f, 1.6f, 2.5f, 4]; // millimetres
        float length = s.Frame.Upper + s.Frame.Fore, most = 0, ends = 0;
        float fastest = 0, slipped = 0, turned = 0, rebuilt = 0, excess = 0;
        int arms = 0;
        string where = "";
        foreach (var unit in new Vector3[] { new(.5f, -.6f, .8f), new(-.6f, .1f, .8f), new(.2f, .8f, .8f), new(.8f, .3f, .4f) })
        {
            if (s.Find(s.On(Torso, unit with { X = unit.X * s.Rig.Out })) is not { State: ArmState.Held } f) continue;
            var goals = shorts.Select(far => Out(f.Solver.Pose, far / 1000)).ToArray();
            if (goals.Any(g => !g.Reaches)) continue;
            arms++;
            Follow(goals[0]);
            foreach (bool back in new[] { false, true })
                for (int k = 1; k < goals.Length; k++)
                {
                    // To it from the animated arm, or from it to one that is bent.
                    var way = new ArmWay(s.Rig);
                    var model = s.Model.ToArray();
                    if (back) goals[k].Write(s.Rig, s.Frame, model, s.World);
                    way.Find(s.Rig.Read(model, s.World), model, s.World, back ? f.Solver.Pose : goals[k]);
                    float apart = Off(goals[k], goals[k - 1]);
                    for (float t = .02f; t < 1; t += .02f)
                    {
                        float by = Off(On(way, goals[k], t), On(way, goals[k - 1], t));
                        if (by / (apart + 5e-4f) is var times && times > most) (most, where) = (times, $"{shorts[k]} mm short, {(back ? "from it" : "to it")}, at {t:F2}: {by * 1000:F1} mm for {apart * 1000:F1}");
                    }
                    ends = MathF.Max(ends, Off(On(way, goals[k], back ? 1e-4f : 1 - 1e-4f), goals[k]));

                    ArmPose On(ArmWay way, in ArmPose goal, float t)
                    {
                        s.Model.CopyTo(model, 0);
                        if (back) goal.Write(s.Rig, s.Frame, model, s.World);
                        return way.Write(t, s.Rig.Read(model, s.World), back ? f.Solver.Pose : goal, model, s.World);
                    }
                }
        }
        check($"{s} an all but straight arm breathes: no more than that on the way", arms > 2 && most < 2 && ends < 1e-3f, $"{arms} arms, {most:F1} times at most ({where}); at its end {ends * 1000:F2} mm off");
        check($"{s} moving skin takes the elbow through full extension without a jump or wrist lag", arms > 2 && fastest < 1 && slipped < .0001f && turned is > 0 and <= 1.001f,
            $"elbow {fastest:F2} m/s, wrist {slipped * 1000:F3} mm off, collar {turned:F2} degrees");
        check($"{s} the eased reach can be told", turned > 0 && rebuilt < .0001f, $"elbow and wrist within {rebuilt * 1000:F3} mm");
        check($"{s} easing a straight arm respects the wrist at its limit", arms > 2 && excess <= 0, $"extra strain {excess:F4}");

        void Follow(ArmPose held)
        {
            foreach (float side in new[] { -35f, 42f })
            {
                var hand = ArmPose.Jointed(s.Rig.HandRest, held.Fore, Vector3.UnitZ * (side * ArmRig.Degree));
                var edge = ArmPose.Build(s.Rig, s.Frame, held.WristAt, hand, held.Setting, true);
                var eased = edge.EaseReach(s.Rig, s.Frame);
                float limit = MathF.Max(1, ArmLimits.Keep(edge.Angles).Most);
                excess = eased.Reaches ? MathF.Max(excess, ArmLimits.Keep(eased.Angles).Most - limit) : float.PositiveInfinity;
            }
            var skin = new ClearanceFrame(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, Matrix4x4.Identity)));
            var points = new PointSurface(skin.Snapshot);
            points.Rebind(s.Own);
            var ask = At(Torso, new(.5f, -.5f, .8f));
            var laid = new ArmLaid(held, s.Frame, points.Anchor(ask.Spot, ask.Outward), ask.Spot, ask.Outward);
            var along = Vector3.Transform(Vector3.Normalize(held.WristAt - held.ShoulderAt), s.Frame.Turn);
            var flow = new ArmFlow(s.Rig);
            ArmPose previous = default;
            // A 36 mm sweep along the arm, in and out of reach twice a second.
            const float tick = 1 / 120f;
            for (int i = 0; i <= 120; i++) {
                var shift = along * (-.004f - .018f * MathF.Cos(i * tick * MathF.Tau * 2));
                skin.Bind([new(1, s.Model, Vector3.One, Matrix4x4.CreateTranslation(shift))]);
                var original = laid.On(s.Rig, s.Frame, points, out _, out _);
                var arm = laid.On(s.Rig, s.Frame, points, out var spot, out _, easeReach: true);
                var shown = flow.Next(s.Frame, arm, tick, heldAt: spot);
                if (!original.Reaches || !shown.Reaches || Vector3.Distance(spot, ask.Spot + shift) > 1e-5f) slipped = float.PositiveInfinity;
                var told = s.Rig.Build(s.Frame, arm.Tell(s.Frame), out _);
                rebuilt = told.Reaches ? MathF.Max(rebuilt, Off(told, arm)) : float.PositiveInfinity;
                if (previous.Reaches) fastest = MathF.Max(fastest, Vector3.Distance(shown.ElbowAt, previous.ElbowAt) / tick);
                slipped = MathF.Max(slipped, Vector3.Distance(shown.WristAt, original.WristAt));
                turned = MathF.Max(turned, new Vector2(arm.Setting.Raise - held.Setting.Raise, arm.Setting.Forward - held.Setting.Forward).Length());
                previous = shown;
            }
        }

        static float Off(in ArmPose a, in ArmPose b) => MathF.Max(Vector3.Distance(a.ElbowAt, b.ElbowAt), Vector3.Distance(a.WristAt, b.WristAt));

        // The same arm with its hand further out, so much short of straight.
        ArmPose Out(ArmPose arm, float far)
        {
            var way = Vector3.Normalize(arm.WristAt - arm.ShoulderAt);
            for (int i = 0; i < 20 && arm.Reaches; i++) arm = ArmPose.Build(s.Rig, s.Frame, arm.ShoulderAt + way * (length - far), arm.Hand, arm.Setting, true);
            return arm;
        }
    }

    /// <summary>A way gone frame by frame: there, turned round on it, called to a stand, and to an arm that is changed for one near by meanwhile.</summary>
    static void ThereAndBack(Action<string, bool, string> check, Scene s)
    {
        const float tick = 1 / 60f, backTakes = .6f;
        var arms = new List<(ArmPose Arm, ArmPose Near)>();
        foreach (var unit in new Vector3[] { new(.5f, -.6f, .8f), new(-.6f, .1f, .8f), new(.2f, .8f, .8f), new(.8f, .3f, .4f) })
            if (s.Find(s.On(Torso, unit with { X = unit.X * s.Rig.Out })) is { State: ArmState.Held } f &&
                s.Find(s.On(Torso, (unit + new Vector3(.25f, .1f, 0)) with { X = (unit.X + .25f) * s.Rig.Out })) is { State: ArmState.Held } near)
                arms.Add((f.Solver.Pose, near.Solver.Pose));
        var model = s.Model.ToArray();
        float there = 0, turned = 0, moved = 0, stopped = 0, stops = 0, slow = 0, quick = 9, off = 0, home = 0;
        int runs = 0, aside = 0, stuck = 0, steps = 0;
        long bytes = long.MaxValue;
        var clock = new System.Diagnostics.Stopwatch();
        const int On = 1, Back = -1, Stand = 0;
        foreach (var (arm, near) in arms)
        {
            Run(arm, near, 2, On, 0);
            foreach (float at in new[] { .1f, .2f, .3f, .4f, .5f, .6f, .7f, .8f, .9f }) Run(arm, near, at, Back, 999);
            Run(arm, near, .5f, Back, 6);
            Run(arm, near, .6f, Back, 15);
            foreach (float at in new[] { .2f, .4f, .6f, .8f }) Run(arm, near, at, Stand, 999);
            Run(arm, near, .4f, Stand, 4);
            if (ArmFlow.Straight(s.Rig, s.Frame, arm, near, s.Points, s.Own)) Run(arm, near, 2, On, 0, other: true);
        }

        // At a share of the way it is told to go back or to stand, and after so many frames to go on.
        void Run(ArmPose arm, ArmPose near, float at, int then, int again, bool other = false)
        {
            runs++;
            var (way, flow, aim) = (new ArmWay(s.Rig), new ArmFlow(s.Rig), new ArmFlow(s.Rig));
            way.Find(s.Frame, s.Model, s.World, arm, s.Points, s.Own, 1_000_000);
            float share = 0, asks = way.Seconds, jerk = 0;
            int frames = 0, since = 0, took = 0, stood = 0;
            (ArmPose Was, ArmPose Before) shown = default;
            long had = GC.GetAllocatedBytesForCurrentThread();
            for (; frames < 400 && (frames == 0 || share > 0 && (share < 1 || then == Back && since <= again) || flow.Eases || aim.Eases); frames++)
            {
                if (since > 0 || share >= at) since++;
                int toward = since == 0 || since > again ? On : then;
                var to = aim.Next(s.Frame, other && share > .4f ? near : arm, tick);
                s.Model.CopyTo(model, 0);
                clock.Start();
                share = way.Go(share, toward, tick, s.Frame, model, s.World, to, toward == Back ? backTakes : 0);
                clock.Stop();
                steps++;
                if (share < 1) took = frames + 2;
                if (toward == Stand && way.Moves) stood++;
                var now = way.Write(share, s.Frame, to, model, s.World, flow, tick);
                if (!now.Reaches) now = ArmPose.Of(s.Rig, s.Frame, s.Model, s.World);
                if (frames > 1) jerk = MathF.Max(jerk, MathF.Max((now.ElbowAt - 2 * shown.Was.ElbowAt + shown.Before.ElbowAt).Length(), (now.WristAt - 2 * shown.Was.WristAt + shown.Before.WristAt).Length()));
                shown = (now, shown.Was);
                if (toward == Stand && !way.Moves && since > 60) break;
            }
            bytes = Math.Min(bytes, GC.GetAllocatedBytesForCurrentThread() - had);
            if (frames == 400) stuck++;
            if (other) (moved, off, aside) = (MathF.Max(moved, jerk), MathF.Max(off, Vector3.Distance(shown.Was.WristAt, near.WristAt)), aside + 1);
            else if (then == On) (there, slow, quick, off) = (MathF.Max(there, jerk), MathF.Max(slow, took * tick / asks), MathF.Min(quick, took * tick / asks), MathF.Max(off, Vector3.Distance(shown.Was.WristAt, arm.WristAt)));
            else if (then == Stand) (stopped, stops) = (MathF.Max(stopped, jerk), MathF.Max(stops, stood * tick));
            else (turned, home) = (MathF.Max(turned, jerk), again == 999 ? MathF.Max(home, share) : home);
        }
        check($"{s} a way gone frame by frame: no slower than it asks for, without a jerk, and it gets there", runs >= 60 && stuck == 0 && there < .0065f && slow < 1.05f && quick > .7f && off < 1e-3f && bytes == 0,
            $"{runs} runs, {stuck} never ended, steps change by {there * 1000:F1} mm in a frame at most, {quick:F2} to {slow:F2} of the time, {off * 1000:F2} mm off, {bytes} B, {clock.Elapsed.TotalMicroseconds / steps:F0} us a frame");
        check($"{s} turned round on its way: slows down first, and is back", turned < .0085f && home == 0, $"steps change by {turned * 1000:F1} mm in a frame at most, {home:F2} left");
        check($"{s} called to a stand on its way: soon, without a jerk", stopped < .0085f && stops > 0 && stops < .25f, $"steps change by {stopped * 1000:F1} mm in a frame at most, {stops:F2} s at most");
        check($"{s} its arm changed for one near by on the way there: no jerk", aside > 0 && moved < .0085f, $"{aside} ways, steps change by {moved * 1000:F1} mm in a frame at most");
    }

    /// <summary>However long the frames are, a hand comes to a stand where it is held: not past it and back. In a hurry too, only sooner.</summary>
    static void Arriving(Action<string, bool, string> check, Scene s)
    {
        var arms = new List<ArmPose>();
        foreach (var unit in new Vector3[] { new(.5f, -.6f, .8f), new(-.6f, .1f, .8f), new(.2f, .8f, .8f), new(.8f, .3f, .4f), new(-.3f, -.8f, .7f) })
            if (s.Find(s.On(Torso, unit with { X = unit.X * s.Rig.Out })) is { State: ArmState.Held } f) arms.Add(f.Solver.Pose);
        // A scheduled reach across the body must not look like a new jump at every frame.
        var startPose = ArmPose.Of(s.Rig, s.Frame, s.Model, s.World);
        var far = arms.MaxBy(arm => Vector3.DistanceSquared(startPose.WristAt, arm.WristAt));
        foreach (int fps in new[] { 30, 60, 144 })
        {
            var (way, flow) = (new ArmWay(s.Rig), new ArmFlow(s.Rig));
            way.Find(s.Frame, s.Model, s.World, far, s.Points, s.Own, 1_000_000);
            float tick = 1f / fps, share = 0, speed = 0;
            var shown = startPose;
            var pose = s.Model.ToArray();
            for (int i = 0; i < fps && share < 1; i++)
            {
                s.Model.CopyTo(pose, 0);
                share = way.Go(share, 1, tick, s.Frame, pose, s.World, far, .15f, .20f, 3);
                var next = way.Write(share, s.Frame, far, pose, s.World, flow, tick);
                speed = MathF.Max(speed, Vector3.Distance(next.WristAt, shown.WristAt) / tick);
                shown = next;
            }
            float miss = Vector3.Distance(shown.WristAt, far.WristAt);
            check($"{s} {fps} fps: a short pat lands with its way", way.Found && share == 1 && miss < .01f && speed <= 10.5f,
                $"{miss * 1000:F1} mm off, at most {speed:F2} m/s");
        }
        var model = s.Model.ToArray();
        float calm = 0;
        foreach (var (fps, hurry) in new[] { (144, 1), (60, 1), (30, 1), (20, 1), (144, 3), (60, 3), (30, 3), (20, 3) })
        {
            float tick = 1f / fps, past = 0, push = 0, late = 0, takes = 0;
            foreach (var from in arms.Prepend(default))
                foreach (var to in arms)
                {
                    if (from.WristAt == to.WristAt) continue;
                    // From the animation, or from another arm.
                    s.Model.CopyTo(model, 0);
                    if (from.Reaches) from.Write(s.Rig, s.Frame, model, s.World);
                    var (begin, start) = (model.ToArray(), s.Rig.Read(model, s.World));
                    var (way, flow) = (new ArmWay(s.Rig), new ArmFlow(s.Rig));
                    way.Find(start, begin, s.World, to, s.Points, s.Own, 1_000_000);
                    float share = 0, near = float.PositiveInfinity;
                    int frames = 0, there = 0;
                    (ArmPose Was, ArmPose Before) shown = default;
                    for (; frames < 5 * fps && !(share >= 1 && !flow.Eases && frames > there + 3); frames++)
                    {
                        begin.CopyTo(model, 0);
                        bool lies = share >= 1;
                        if (!lies && (share = way.Go(share, 1, tick, start, model, s.World, to, hurry: hurry)) >= 1) takes += ((there = frames) + 1) * tick;
                        var now = lies ? flow.Next(start, to, tick, pushed: frames == there + 1 ? way.Pushing : 0) : way.Write(share, start, to, model, s.World, flow, tick);
                        float off = MathF.Max(Vector3.Distance(now.WristAt, to.WristAt), Vector3.Distance(now.ElbowAt, to.ElbowAt));
                        if (off < .01f || near < 1) near = MathF.Min(near, off);
                        if (near < 1) past = MathF.Max(past, off - near);
                        if (frames > 1) push = MathF.Max(push, MathF.Max((now.ElbowAt - 2 * shown.Was.ElbowAt + shown.Before.ElbowAt).Length(), (now.WristAt - 2 * shown.Was.WristAt + shown.Before.WristAt).Length()) / (tick * tick));
                        shown = (now, shown.Was);
                    }
                    late = MathF.Max(late, (frames - 1) * tick - way.Seconds);
                }
            // Three times the push: there in 1 / 1.7 of the time.
            if (hurry == 1) calm = takes;
            check($"{s} {fps} fps{(hurry > 1 ? ", in a hurry" : "")}: a hand comes to a stand where it is held, not past it", past < .01f && push < 32 * hurry && late < .25f && (hurry == 1 || takes < calm * .7f),
                $"{past * 1000:F1} mm past it, pushed by {push:F0} m/s2, still {late:F2} s after its way's time, there after {takes / arms.Count / arms.Count:F2} s");
        }
    }

    /// <summary>An arm worked out on the body as it was a frame ago and shown on it as it is now, beside one that is worked out for now.</summary>
    static void FrameBehind(Action<string, bool, string> check, Scene s)
    {
        const float tick = 1 / 60f;
        BodySnapshot Alone() => new(new BodyPose(1, s.Body, s.Model, Vector3.One, Matrix4x4.Identity));
        var (live, here) = (new ClearanceFrame(Alone()), new ClearanceFrame(Alone()));
        var (points, bare) = (new PointSurface(live.Snapshot), new PointSurface(here.Snapshot));
        // Rests on the skin, then goes over it at 25 cm a second and rests again, on a body that sways and turns with up to 15 cm a second.
        SkinAnchor from = default, to = default;
        var slide = new ArmSlide(s.Rig);
        ArmLaid laid = default;
        float rest = 0, drag = 0, place = 0, bumps = 0, own = 0, turned = 0, sway = 0;
        int held = 0, frames = 0, since = 0, switched = 0, anchors = 0;
        long bytes = 0;
        (Vector3 Elbow, Vector3 Wrist) was = default, before = default, ownWas = default, ownBefore = default;
        var spotWas = Vector3.Zero;
        for (int i = 0; i < 420; i++)
        {
            float t = i * tick;
            var model = Leant(s, .06f * MathF.Sin(t * 5), .04f * MathF.Sin(t * 3.1f), .08f * MathF.Sin(t * 4));
            live.Bind([new(1, model, Vector3.One, Matrix4x4.Identity)]);
            points.Rebind(s.Own);
            here.Bind([new(1, model, Vector3.One, Matrix4x4.Identity)]);
            var frame = s.Rig.Read(model, Matrix4x4.Identity);
            if (i == 0)
            {
                var (a, b) = (At(Torso, new(s.Rig.Out * .5f, -.4f, .8f)), At(Torso, new(-s.Rig.Out * .3f, .1f, .9f)));
                (from, to) = (points.Anchor(a.Spot, a.Outward), points.Anchor(b.Spot, b.Outward));
            }
            var (one, other) = (points.Where(from)!.Value, points.Where(to)!.Value);
            float over = Math.Clamp((t - 3) * .25f / Vector3.Distance(one.At, other.At), 0, 1);
            var spot = Vector3.Lerp(one.At, other.At, over);
            var facing = Vector3.Normalize(Vector3.Lerp(one.Facing, other.Facing, over));
            if (points.Skin(spot, facing, .008f) is { } near) spot += near.Facing * Vector3.Dot(near.At - spot, near.Facing);

            long had = GC.GetAllocatedBytesForCurrentThread();
            var support = laid.SpotOn(bare);
            var shown = laid.On(s.Rig, frame, bare, out var at, out _);
            var state = slide.Update(frame, new(spot, facing), points, s.Own, tick);
            laid = slide.Laid(frame);
            if (i > 60) bytes += GC.GetAllocatedBytesForCurrentThread() - had;
            // Taken over to another arm it is another one: that is what an ArmWay is for.
            if (slide.Switched) (since, switched) = (0, switched + 1);
            if (state != ArmState.Held || !shown.Reaches || i < 60) continue;
            frames++;
            if (support == at) anchors++;
            if (Vector3.Distance(slide.Spot, spot) < .02f) held++;
            if (since++ == 0) continue;
            var now = slide.Solver.Pose;
            float off = MathF.Max(Vector3.Distance(shown.ElbowAt, now.ElbowAt), Vector3.Distance(shown.WristAt, now.WristAt));
            // Its hand where the slide has it, or a frame of the drag behind.
            if (t is > 2 and < 3) (rest, place) = (MathF.Max(rest, off), MathF.Max(place, Vector3.Distance(at, slide.Spot)));
            else drag = MathF.Max(drag, off);
            turned = MathF.Max(turned, MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(shown.Hand, now.Hand)))) * 2 * 57.29578f);
            if (since > 3)
            {
                bumps = MathF.Max(bumps, MathF.Max((shown.ElbowAt - 2 * was.Elbow + before.Elbow).Length(), (shown.WristAt - 2 * was.Wrist + before.Wrist).Length()));
                own = MathF.Max(own, MathF.Max((now.ElbowAt - 2 * ownWas.Elbow + ownBefore.Elbow).Length(), (now.WristAt - 2 * ownWas.Wrist + ownBefore.Wrist).Length()));
                sway = MathF.Max(sway, Vector3.Distance(one.At, spotWas) / tick);
            }
            spotWas = one.At;
            (before, was, ownBefore, ownWas) = (was, (shown.ElbowAt, shown.WristAt), ownWas, (now.ElbowAt, now.WristAt));
        }
        check($"{s} the previous landing follows the skin through a slide", anchors == frames && frames > 300 && default(ArmLaid).SpotOn(bare) == null, $"{anchors} of {frames}");
        check($"{s} shown a frame later: where it is held now, on a body that sways", frames > 300 && held > frames * .8f && sway > .03f && rest < .002f && place < .0005f && drag < .009f && turned < 3,
            $"{frames} frames, {held} on the spot, {switched} times another arm, the skin at up to {sway * 100:F0} cm a second; elbow and wrist {rest * 1000:F2} mm off at rest, {drag * 1000:F1} on the move, the spot {place * 1000:F2}, the hand turned by {turned:F1} degrees");
        check($"{s} shown a frame later: as smooth, without allocating", bumps < own + .001f && bytes == 0, $"steps change by {bumps * 1000:F1} mm in a frame at most, by {own * 1000:F1} without, {bytes} B");
        check($"{s} shown a frame later: no arm where none was held", !default(ArmLaid).On(s.Rig, s.Frame, bare, out _, out _).Reaches && !new ArmSlide(s.Rig).Laid(s.Frame).On(s.Rig, s.Frame, bare, out _, out _).Reaches, "");
    }

    /// <summary>A hand that isn't shown yet goes to where it will be a second later at once.</summary>
    static void Settling(Action<string, bool, string> check, Scene s)
    {
        const float tick = 1 / 60f;
        List<float> plain = [], settled = [], took = [];
        List<int> asked = [];
        int lost = 0, other = 0;
        foreach (var part in new[] { Hips, Torso })
            for (int k = 0; k < 24; k++)
            {
                float round = (k % 8 - 3.5f) * .35f, up = (k / 8 - 1) * .5f;
                var ask = s.On(part, new(s.Rig.Out * MathF.Sin(round), up, MathF.Cos(round)));
                foreach (bool first in new[] { false, true })
                {
                    var slide = new ArmSlide(s.Rig) { Reach = .6f };
                    var state = ArmState.Searching;
                    for (int i = 0; i < 400 && state == ArmState.Searching; i++) state = slide.Update(s.Frame, ask, s.Points, s.Own, tick);
                    if (state != ArmState.Held) break;
                    if (first)
                    {
                        long began = System.Diagnostics.Stopwatch.GetTimestamp();
                        if (slide.Settle(s.Frame, ask, s.Points, s.Own, 1, 4000) != ArmState.Held) lost++;
                        took.Add((float)System.Diagnostics.Stopwatch.GetElapsedTime(began).TotalMilliseconds);
                        asked.Add(slide.Queries);
                    }
                    var was = slide.Solver.Pose;
                    for (int i = 0; i < 90; i++)
                    {
                        slide.Update(s.Frame, ask, s.Points, s.Own, tick);
                        if (first && slide.Switched) other++;
                    }
                    var now = slide.Solver.Pose;
                    (first ? settled : plain).Add(MathF.Max(Vector3.Distance(was.ElbowAt, now.ElbowAt), Vector3.Distance(was.WristAt, now.WristAt)) * 1000);
                }
            }
        foreach (var list in new[] { plain, settled, took }) list.Sort();
        asked.Sort();
        string Of(List<float> v) => $"{v[v.Count / 2]:F1}/{v[v.Count * 9 / 10]:F1}/{v[^1]:F1}";
        check($"{s} settled before it is shown", lost == 0 && settled.Count > 30 && settled[settled.Count * 9 / 10] < 10 && settled[settled.Count / 2] < plain[plain.Count / 2] / 3,
            $"{settled.Count} spots: in the next 1.5 s it goes {Of(settled)} mm, {Of(plain)} without (half of them/90 %/most), {other} times over to another arm; {asked[asked.Count / 2]}/{asked[^1]} questions, {Of(took)} ms");
    }

    /// <summary>The search for another arm goes on within the frame it was begun in: the same arm, sooner, and nothing moves till then.</summary>
    static void Onward(Action<string, bool, string> check, Scene s)
    {
        const float tick = 1 / 60f;
        List<int> plain = [], onward = [];
        int moved = 0, later = 0;
        float apart = 0;
        foreach (var part in new[] { Torso, Hips })
            for (int k = 0; k < 12; k++)
            {
                float round = (k % 4 - 1) * .45f, up = (k / 4 - 1) * .5f;
                ArmAsk At(float round) => s.On(part, new(s.Rig.Out * MathF.Sin(round), up, MathF.Cos(round)));
                var (from, to) = (At(round), At(round - 1.3f));
                (int Frames, ArmPose Arm)? first = null;
                foreach (bool on in new[] { false, true })
                {
                    var slide = new ArmSlide(s.Rig) { Reach = .6f };
                    var state = ArmState.Searching;
                    for (int i = 0; i < 400 && state == ArmState.Searching; i++) state = slide.Update(s.Frame, from, s.Points, s.Own, tick);
                    if (state != ArmState.Held) break;
                    for (int i = 0; i < 60; i++) slide.Update(s.Frame, from, s.Points, s.Own, tick);
                    var rests = slide.Solver.Pose;
                    slide.Further(s.Frame, from, s.Points, s.Own);
                    if (!slide.Switched && rests.ElbowAt != slide.Solver.Pose.ElbowAt) moved++;
                    int frames = 0;
                    bool there = false;
                    while (!there && frames++ < 120)
                    {
                        slide.Update(s.Frame, to, s.Points, s.Own, tick);
                        there = slide.Switched;
                        for (int i = 0; on && !there && i < 60; i++)
                        {
                            var was = slide.Solver.Pose;
                            bool more = slide.Further(s.Frame, to, s.Points, s.Own);
                            there = slide.Switched;
                            if (!there && (was.ElbowAt != slide.Solver.Pose.ElbowAt || was.WristAt != slide.Solver.Pose.WristAt)) moved++;
                            if (!more) break;
                        }
                    }
                    if (!there) break;
                    if (!on) { first = (frames, slide.Solver.Pose); continue; }
                    plain.Add(first!.Value.Frames);
                    onward.Add(frames);
                    if (frames > first.Value.Frames) later++;
                    apart = MathF.Max(apart, Vector3.Distance(first.Value.Arm.WristAt, slide.Solver.Pose.WristAt));
                }
            }
        plain.Sort();
        onward.Sort();
        check($"{s} goes on with a search within the frame", onward.Count > 5 && moved == 0 && later == 0 && apart < .001f && onward.Sum() < plain.Sum() * .8f,
            $"{onward.Count} times over to another arm: {onward[onward.Count / 2]}/{onward[^1]} frames after the jump (half of them/most), {plain[plain.Count / 2]}/{plain[^1]} without, {onward.Sum()} against {plain.Sum()} in all; moved before that {moved} times, the hand {apart * 1000:F1} mm elsewhere at most");
    }

    /// <summary>An arm found by one slide, on a surface and a thread of its own, and handed to another.</summary>
    static void TakingOver(Action<string, bool, string> check, Scene s)
    {
        var ask = At(Hips, new(s.Rig.Out, .1f, .3f));
        var (start, pose) = Task.Run(() =>
        {
            var skin = new PointSurface(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, Matrix4x4.Identity)));
            skin.Rebind(s.Own);
            var frame = s.Rig.Read(s.Model, Matrix4x4.Identity);
            var hand = new ArmSlide(s.Rig);
            while (hand.Update(frame, ask, skin, s.Own, 1 / 60f) == ArmState.Searching) { }
            for (int i = 0; i < 60; i++) hand.Update(frame, ask, skin, s.Own, 1 / 60f);
            return (hand.Start, hand.Solver.Pose);
        }).Result;
        check($"{s} has an arm to hand over", start != null, "");
        if (start is not { } from) return;

        // The body a little later: it has breathed by a few millimetres.
        var live = new ClearanceFrame(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, Matrix4x4.Identity)));
        var points = new PointSurface(live.Snapshot);
        ArmFrame Lean(float forward, float aside, float twist)
        {
            var model = Leant(s, forward, aside, twist);
            live.Bind([new(1, model, Vector3.One, Matrix4x4.Identity)]);
            points.Rebind(s.Own);
            return s.Rig.Read(model, Matrix4x4.Identity);
        }
        var now = Lean(.012f, .008f, .01f);
        var hand = new ArmSlide(s.Rig);
        bool began = hand.Begin(from, now, ask, points, s.Own, 1 / 60f);
        int queries = hand.Queries, lost = 0;
        float elbow = Vector3.Distance(hand.Solver.Pose.ElbowAt, pose.ElbowAt), off = Vector3.Distance(hand.Spot, ask.Spot), clear = 1;
        var mesh = new MeshReference(live.Snapshot);
        for (int i = 0; i < 120 && began; i++)
        {
            if (i % 10 == 0) clear = MathF.Min(clear, s.Limbs(hand.Solver.Pose, now).Min(l => mesh.Query(l.Sweep, s.Own, l.Press) is var c && c.Quality == Quality.ProvenClear ? c.Gap + l.Press : -1));
            if (hand.Update(now, ask, points, s.Own, 1 / 60f) != ArmState.Held) lost++;
        }
        check($"{s} takes over an arm found on another surface, the body moved a few millimetres", began && lost == 0 && clear >= 0 && elbow < .025f && off < .004f && queries < 300,
            $"{began}, elbow {elbow * 1000:F1} mm from where it was, {off * 1000:F1} mm off the spot, clear by {clear * 1000:F1} mm, {queries} queries, lost {lost}");
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        began = hand.Begin(hand.Start!.Value, now, ask, points, s.Own, 1 / 60f);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        check($"{s} takes over without allocating", began && bytes == 0, $"{began}, {bytes} B");

        // Hands at an edge on somebody else, beside spots out of reach. They sway by a centimetre: a hand gives way, also from where the arm just
        // doesn't get to any more. And what the other slide has searched in vain isn't searched again.
        PoseInput[] Two(Vector3 by) => [new(1, s.Model, Vector3.One, Matrix4x4.Identity),
            new(2, s.Model, Vector3.One, Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(new Vector3(0, 0, .55f) + by))];
        BodySnapshot Both() => new([.. Two(default).Select(i => new BodyPose(i.Actor, s.Body, i.Model, i.RootScale, i.Root))]);
        var calm = new PointSurface(Both());
        calm.Rebind(s.Own);
        live = new(Both());
        points = new(live.Snapshot);
        now = s.Rig.Read(s.Model, Matrix4x4.Identity);
        int edge = 0, passed = 0, gave = 0, clean = 0;
        float furthest = 0, more = 0;
        for (int n = 0; n < 12; n++)
        {
            var unit = Vector3.Normalize(new Vector3(s.Rig.Out * (n % 4 - 2) * .3f, n / 4 * .3f - .7f, 1));
            var there = new ArmAsk(Vector3.Transform(Torso.At + Torso.Size * unit, Two(default)[1].Root), Vector3.Normalize(Vector3.TransformNormal(unit / Torso.Size, Two(default)[1].Root)));
            var finder = new ArmSlide(s.Rig) { Reach = .15f };
            while (finder.Update(now, there, calm, s.Own, 1 / 60f) == ArmState.Searching) { }
            for (int i = 0; i < 300; i++) finder.Update(now, there, calm, s.Own, 1 / 60f);
            if (!finder.AtEdge || finder.Start is not { } at) continue;
            edge++;
            pose = finder.Solver.Pose;
            foreach (var by in new Vector3[] { new(0, 0, .01f), new(0, 0, -.01f), new(.01f, 0, 0), new(-.01f, 0, 0) })
            {
                live.Bind(Two(by));
                points.Rebind(s.Own);
                if (!hand.Begin(at, now, there with { Spot = there.Spot + by }, points, s.Own, 1 / 60f)) continue;
                passed++;
                if (Vector3.Distance(hand.Spot, points.Where(at.At)!.Value.At) > 1e-4f) gave++;
                mesh = new(live.Snapshot);
                // One that rests may press in a little more.
                if (s.Limbs(hand.Solver.Pose, now).Select((l, i) => (l.Sweep, Press: l.Press + (i < 3 ? 0 : hand.Solver.Soft))).All(l => mesh.Query(l.Sweep, s.Own, l.Press) is var c && c.Quality == Quality.ProvenClear)) clean++;
                furthest = MathF.Max(furthest, MathF.Max(Vector3.Distance(hand.Solver.Pose.ElbowAt, pose.ElbowAt), Vector3.Distance(hand.Solver.Pose.WristAt, pose.WristAt)));
            }
            live.Bind(Two(default));
            points.Rebind(s.Own);
            hand.Begin(at, now, there, points, s.Own, 1 / 60f);
            float spent = 0;
            for (int i = 0; i < 120; i++)
            {
                hand.Update(now, there, points, s.Own, 1 / 60f);
                finder.Update(now, there, calm, s.Own, 1 / 60f);
                spent += hand.Queries - finder.Queries;
            }
            more = MathF.Max(more, spent);
        }
        check($"{s} a hand at an edge is taken over where the body has moved a little, near where it was", edge > 2 && gave > 0 && passed == edge * 4 && clean == passed && furthest < .03f,
            $"{edge} hands, {passed} of {edge * 4} taken, {gave} by giving way, {clean} clear, {furthest * 1000:F1} mm off at most");
        check($"{s} no search follows for a hand taken over at rest", edge > 2 && more < 2500, $"{more:F0} queries more in two seconds than the slide that found it");

        // Turned too far for that arm: not taken, and a search as after a click.
        live = new(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, Matrix4x4.Identity)));
        points = new(live.Snapshot);
        int refused = 0, kept = 0, unlike = 0;
        for (int i = -8; i <= 8; i++)
        {
            now = Lean(0, 0, i * .2f);
            if (hand.Begin(from, now, ask, points, s.Own, 1 / 60f)) continue;
            refused++;
            if (hand.Start != null || hand.Solver.State != ArmState.None) kept++;
            var anew = new ArmSlide(s.Rig);
            ArmState a, b;
            do
            {
                a = hand.Update(now, ask, points, s.Own, 1 / 60f);
                b = anew.Update(now, ask, points, s.Own, 1 / 60f);
            } while (a == b && a == ArmState.Searching);
            if (a != b || a == ArmState.Held && Vector3.Distance(hand.Spot, anew.Spot) > .001f) unlike++;
        }
        check($"{s} an arm that no longer fits isn't taken, and a search follows as ever", refused > 0 && kept == 0 && unlike == 0, $"{refused} of 17 not taken, {kept} held all the same, {unlike} unlike a new search");
        // The same body dressed anew has other samples, nothing has none.
        var other = new PointSurface(new BodySnapshot(new BodyPose(1, Body(), s.Model, Vector3.One, Matrix4x4.Identity)));
        other.Rebind(s.Own);
        now = s.Rig.Read(s.Model, Matrix4x4.Identity);
        check($"{s} an arm from a body that was made anew isn't taken", !hand.Begin(from, now, ask, other, s.Own, 1 / 60f) && !hand.Begin(default, now, ask, other, s.Own, 1 / 60f), "");
    }

    /// <summary>A hand on another body, and another body in the way of a hand on its own.</summary>
    static void SomebodyElse(Action<string, bool, string> check, Scene s)
    {
        // Face to face.
        Matrix4x4 Ahead(float far) => Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, far) * s.World;
        PoseInput[] At(Matrix4x4 there) => [new(1, s.Model, Vector3.One, s.World), new(2, s.Model, Vector3.One, there)];
        BodySnapshot Both(Matrix4x4 there) => new([.. At(there).Select(i => new BodyPose(i.Actor, s.Body, i.Model, i.RootScale, i.Root))]);
        float Clear(MeshReference mesh, ArmPose p) => s.Limbs(p).Min(l => mesh.Query(l.Sweep, s.Own, l.Press) is var c && c.Quality == Quality.ProvenClear ? c.Gap + l.Press : -1);

        var there = Ahead(.42f);
        // They sway and turn a little.
        Matrix4x4 Swayed(float a) => Matrix4x4.CreateRotationY(.06f * MathF.Sin(a)) * there * Matrix4x4.CreateTranslation(0, .01f * MathF.Sin(a), .015f * MathF.Sin(a));
        ArmAsk On(Vector3 unit, Matrix4x4 at) => new(Vector3.Transform(Torso.At + Torso.Size * unit, at), Vector3.Normalize(Vector3.TransformNormal(unit / Torso.Size, at)));
        var live = new ClearanceFrame(Both(there));
        var points = new PointSurface(live.Snapshot);
        points.Rebind(s.Own);
        // A spot that an arm hardly in the body can hold wherever they sway to: at the edge of its reach the hand rightly stays behind.
        PointSurface[] ends = [points, new(Both(Swayed(MathF.PI / 2))), new(Both(Swayed(-MathF.PI / 2)))];
        foreach (var end in ends) end.Rebind(s.Own);
        var units = Enumerable.Range(0, 60).Select(i => Vector3.Normalize(new Vector3(-s.Rig.Out * (i % 10 - 2) * .15f, i / 10 * .15f - .5f, 1)));
        var unit = units.FirstOrDefault(u => Enumerable.Range(0, 3).All(k => s.Find(On(u, k == 0 ? there : Swayed(k == 1 ? MathF.PI / 2 : -MathF.PI / 2)), null, ends[k]) is var f && f.State == ArmState.Held && f.Solver.Room >= -ArmWay.Soft));
        check($"{s} has a spot on somebody else to hold while they sway", unit != default, unit.ToString());
        if (unit == default) return;
        var ask = On(unit, there);
        var slide = new ArmSlide(s.Rig);
        ArmState state;
        int calls = 0, lost = 0;
        do state = slide.Update(s.Frame, ask, points, s.Own, 1 / 60f);
        while (state == ArmState.Searching && ++calls < 2000);
        float clear = state == ArmState.Held ? Clear(new MeshReference(live.Snapshot), slide.Solver.Pose) : -1, off = 0, moved = 0;
        check($"{s} holds a spot on somebody else, clear of both", state == ArmState.Held && clear >= 0, $"{state}, {clear * 1000:F1} mm");

        // Only they move.
        var anchor = points.Anchor(ask.Spot, ask.Outward);
        for (int i = 1; i <= 120 && state == ArmState.Held; i++)
        {
            var now = Swayed(i / 60f * MathF.PI);
            live.Bind(At(now));
            points.Rebind(s.Own);
            var spot = points.Where(anchor)!.Value;
            if (slide.Update(s.Frame, new(spot.At, spot.Facing), points, s.Own, 1 / 60f) != ArmState.Held) lost++;
            else if (i % 10 == 0) clear = MathF.Min(clear, Clear(new MeshReference(Both(now)), slide.Solver.Pose));
            off = MathF.Max(off, Vector3.Distance(slide.Spot, spot.At));
            moved = MathF.Max(moved, Vector3.Distance(spot.At, ask.Spot));
        }
        check($"{s} goes with the other body when only that one moves", moved > .01f && lost == 0 && clear >= 0 && off < .004f,
            $"moved {moved * 1000:F0} mm, lost {lost}, clear by {clear * 1000:F1}, off by {off * 1000:F1}");

        // The arm for a spot on its own belly, with somebody ever nearer.
        var belly = s.On(Torso, new(s.Rig.Out * .3f, -.3f, 1));
        var (alone, _) = s.Find(belly);
        int blocked = 0, held = 0, through = 0;
        for (float far = .2f; far < .6f; far += .02f)
        {
            var both = Both(Ahead(far));
            var mesh = new MeshReference(both);
            var near = new PointSurface(both);
            near.Rebind(s.Own);
            if (Clear(mesh, alone.Pose) < 0) blocked++;
            var (with, found) = s.Find(belly, null, near);
            if (found != ArmState.Held) continue;
            held++;
            if (Clear(mesh, with.Pose) < 0) through++;
        }
        check($"{s} keeps out of somebody standing in the way", blocked > 0 && held > 0 && through == 0, $"in the way {blocked} times, held {held}, through them {through}");
    }

    /// <summary>
    /// Hands left on somebody who shifts about, most of them short of their spot: they keep their arm, lie on the skin rather than hang over it, their elbows don't leap, and
    /// all is still again soon after the body is.
    /// </summary>
    static void Resting(Action<string, bool, string> check, Scene s)
    {
        const float tick = 1 / 60f;
        const int sways = 480, rests = 180;
        var there = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .5f) * s.World;
        Matrix4x4 Swayed(float a) => Matrix4x4.CreateRotationY(.08f * MathF.Sin(a)) * there * Matrix4x4.CreateTranslation(.015f * MathF.Sin(a * .7f), 0, .02f * MathF.Sin(a));
        PoseInput[] At(Matrix4x4 at) => [new(1, s.Model, Vector3.One, s.World), new(2, s.Model, Vector3.One, at)];
        var live = new ClearanceFrame(new BodySnapshot([.. At(there).Select(i => new BodyPose(i.Actor, s.Body, i.Model, i.RootScale, i.Root))]));
        var points = new PointSurface(live.Snapshot);
        points.Rebind(s.Own);
        List<(SkinAnchor On, ArmSlide Slide)> hands = [];
        foreach (var part in new[] { Torso, Hips })
            for (int k = 0; k < 24; k++)
            {
                var unit = Vector3.Normalize(new Vector3(-s.Rig.Out * (k % 6 - 1.5f) * .4f, (k / 6 - 1.5f) * .4f, 1));
                var ask = new ArmAsk(Vector3.Transform(part.At + part.Size * unit, there), Vector3.Normalize(Vector3.TransformNormal(unit / part.Size, there)));
                var slide = new ArmSlide(s.Rig) { Reach = .3f };
                ArmState state;
                do state = slide.Update(s.Frame, ask, points, s.Own, tick); while (state == ArmState.Searching);
                if (state != ArmState.Held) continue;
                slide.Settle(s.Frame, ask, points, s.Own, 1, 3000);
                hands.Add((points.Anchor(ask.Spot, ask.Outward), slide));
            }
        int lost = 0, over = 0, leaps = 0, off = 0;
        float aloft = 0, path = 0, straight = 0;
        var last = hands.Select(h => h.Slide.Solver.Pose).ToArray();
        var from = new (Vector3 At, float Path)[hands.Count]; // in the last second
        for (int i = 1; i <= sways + rests; i++)
        {
            live.Bind(At(Swayed(MathF.Min(i, sways) * tick * MathF.PI)));
            points.Rebind(s.Own);
            for (int h = 0; h < hands.Count; h++)
            {
                var (on, slide) = hands[h];
                var now = points.Where(on)!.Value;
                var state = slide.Update(s.Frame, new(now.At, now.Facing), points, s.Own, tick);
                if (state != ArmState.Held)
                {
                    lost++;
                    if (state != ArmState.Searching) slide.Release();
                    continue;
                }
                if (slide.Switched) over++;
                var pose = slide.Solver.Pose;
                float elbow = Vector3.Distance(last[h].ElbowAt, pose.ElbowAt), wrist = Vector3.Distance(last[h].WristAt, pose.WristAt);
                last[h] = pose;
                path += elbow;
                if (!slide.Switched && MathF.Max(elbow, wrist) > .012f) leaps++;
                if (i == sways + rests - 60 || slide.Switched) from[h] = (pose.ElbowAt, 0);
                else if (i > sways + rests - 60) from[h].Path += elbow;
                if (Vector3.Distance(slide.Spot, now.At) < .06f) continue;
                off++;
                aloft += slide.Leading.Aloft;
                straight += MathF.Max(20 - slide.Leading.Pose.Angles.Bend, 0);
            }
        }
        // Going to and fro, not on its way back to its spot.
        int trembling = Enumerable.Range(0, hands.Count).Count(h => from[h].Path > .003f && Vector3.Distance(from[h].At, last[h].ElbowAt) < from[h].Path / 2);
        aloft = aloft / Math.Max(off, 1) * 1000;
        straight /= Math.Max(off, 1);
        check($"{s} hands left on somebody who shifts about keep their arm, lie on the skin and come to rest",
            hands.Count > 40 && off > 5000 && lost == 0 && over <= 20 && leaps <= 2 && aloft < 1 && straight < 4 && trembling == 0,
            $"{hands.Count} hands, {off} frames off the spot; not held in {lost}, over to another arm {over} times, {leaps} leaps, {aloft:F1} mm over the skin, {straight:F1} degrees short of 20 of bend, elbow {path / hands.Count / (sways + rests) / tick * 1000:F0} mm/s, trembling at the end {trembling}");
    }

    /// <summary>The trunk leaned for a spot on somebody else that no arm holds without.</summary>
    // Dragged to and fro over places that not every arm gets to: the hand goes over to another arm on the way only where that takes it a good deal nearer,
    // and once the mouse rests it gets as near as after a click there.
    static void Paying(Action<string, bool, string> check, Scene s)
    {
        const float tick = 1 / 60f;
        const int drag = 180, rest = 150;
        int over = 0, dear = 0, drags = 0, behind = 0, lost = 0;
        float least = 1;
        foreach (var part in new[] { Torso, Hips })
            for (int k = 0; k < 10; k++)
            {
                float height = (k % 5 - 2) * .35f, from = k < 5 ? .2f : 2.4f, to = k < 5 ? 2.4f : -.6f;
                ArmAsk At(int i) => s.On(part, new(MathF.Sin(from + (to - from) * i / drag) * s.Rig.Out, height + .25f * MathF.Sin(i * .07f), MathF.Cos(from + (to - from) * i / drag)));
                var slide = new ArmSlide(s.Rig) { Reach = .3f };
                ArmState state;
                do state = slide.Update(s.Frame, At(0), s.Points, s.Own, tick); while (state == ArmState.Searching);
                if (state != ArmState.Held) continue;
                for (int i = 0; i < 60; i++) slide.Update(s.Frame, At(0), s.Points, s.Own, tick);
                drags++;
                for (int i = 1; i <= drag + rest; i++)
                {
                    var ask = At(Math.Min(i, drag));
                    var (was, spot) = (slide.Leading.Pose, slide.Spot);
                    if (slide.Update(s.Frame, ask, s.Points, s.Own, tick) != ArmState.Held) lost++;
                    if (!slide.Switched || i > drag) continue;
                    over++;
                    var now = slide.Leading.Pose;
                    // The shown hand is a little behind the leading one, by which it is decided.
                    float way = MathF.Max(Vector3.Distance(was.ElbowAt, now.ElbowAt), Vector3.Distance(was.WristAt, now.WristAt));
                    float gain = Vector3.Distance(spot, ask.Spot) - Vector3.Distance(slide.Spot, ask.Spot);
                    least = MathF.Min(least, gain / way);
                    if (gain < .25f * way - .01f) dear++;
                }
                var click = new ArmSlide(s.Rig) { Reach = .6f };
                do state = click.Update(s.Frame, At(drag), s.Points, s.Own, tick); while (state == ArmState.Searching);
                if (state == ArmState.Held && Vector3.Distance(slide.Spot, At(drag).Spot) > Vector3.Distance(click.Spot, At(drag).Spot) + .03f) behind++;
            }
        check($"{s} goes over to another arm on the way only where that pays, and to the spot once the mouse rests", drags >= 12 && over > 0 && dear == 0 && behind <= 2 && lost == 0,
            $"{drags} drags, over {over} times, {dear} of them for too little, the least {least:F2} m nearer for each metre; {behind} end more than 3 cm short of a click, lost {lost}");
    }

    // Round the neck and the waist, where one globe of the body meets the next, a palm only fits lifted, and tipped otherwise than level it needs less of that.
    static void Lying(Action<string, bool, string> check, Scene s)
    {
        List<float> lift = [];
        int lower = 0;
        foreach (var (part, up) in new[] { (Torso, -.6f), (Torso, -.45f), (Hips, .75f), (Hips, .55f), (Head, -.7f), (Head, -.5f) })
            for (int k = 0; k < 10; k++)
            {
                float round = (k - 3) * .3f;
                var ask = s.On(part, new(s.Rig.Out * MathF.Sin(round), up, MathF.Cos(round)));
                var (solver, state) = s.Find(ask);
                for (int i = 0; i < 90 && state == ArmState.Held; i++) state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
                if (state != ArmState.Held) continue;
                var lies = solver.Pose.Setting;
                lift.Add(lies.Lift * 1000);
                if (lies.Lift < .005f) continue;
                var other = new ArmSolver(s.Rig, false);
                var seat = s.Seat(ask);
                lower += Enumerable.Range(0, 4).Any(way =>
                {
                    float by = way % 2 == 0 ? 8 : -8;
                    var tried = lies with { Lift = lies.Lift - .004f, Pitch = lies.Pitch + (way < 2 ? by : 0), Rock = lies.Rock + (way < 2 ? 0 : by) };
                    if (MathF.Max(MathF.Abs(tried.Pitch), MathF.Abs(tried.Rock)) > 20) return false;
                    other.As(solver);
                    return other.Fits(s.Frame, seat.Spot, seat.Outward, tried, s.Points, s.Own) && !other.Reseated;
                }) ? 1 : 0;
            }
        check($"{s} palm that has to be lifted is tipped so that it lies lowest", lift.Count > 20 && lift.Count(l => l > 5) > 5 && lower == 0,
            $"{lift.Count} hands, {lift.Count(l => l > 5)} more than 5 mm up, {lift.Average():F1} in the mean; {lower} would lie 4 mm lower by another tip");
    }

    static void Leaning(Action<string, bool, string> check, Scene s)
    {
        var b = s.Body;
        var body = new BodyData(b.Bones.ToArray(), b.Positions.ToArray(), [.. Enumerable.Range(0, b.Positions.Length).Select(v => b.Weights(v).ToArray())], b.Pieces.ToArray(),
            [.. Enumerable.Range(0, b.Pieces.Length).Select(p => b.Faces(p).ToArray())], BodyData.ArmRegions(b.Bones)).Joined();
        var there = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .55f) * s.World;
        PoseInput[] upright = [new(1, s.Model, Vector3.One, s.World), new(2, s.Model, Vector3.One, there)];
        BodySnapshot Both(BodyData of, Matrix4x4[] model) => new(new BodyPose(1, of, model, Vector3.One, s.World), new BodyPose(2, of, s.Model, Vector3.One, there));
        var rig = new ArmRig(body, s.Rig.Left);
        Part[] own = [new(1, 0, rig.Left ? BodyData.LeftArm : BodyData.RightArm)];
        (ArmSolver Solver, ArmFrame Frame, ArmState State) Find(Matrix4x4[] model, ArmAsk ask)
        {
            var points = new PointSurface(Both(body, model));
            points.Rebind(own);
            var (solver, frame) = (new ArmSolver(rig), rig.Read(model, s.World));
            ArmState state;
            int calls = 0;
            do state = solver.Update(frame, ask, points, own, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 1000);
            return (solver, frame, state);
        }

        var lean = new ArmLean(Both(body, s.Model), rig);
        var by = new TrunkLean(20, -30, 10);
        var turned = s.Model.ToArray();
        lean.Apply(by, turned);
        float moved = Enumerable.Range(0, turned.Length).Max(i => Vector3.Distance(turned[i].Translation, s.Model[i].Translation));
        lean.Undo(by, turned);
        float back = Enumerable.Range(0, turned.Length).Max(i => Apart(turned[i], s.Model[i]));
        check($"{s} a lean taken off again leaves the pose as it was", moved > .1f && back < 1e-4f, $"moved {moved * 1000:F0} mm, off by {back:E1}");

        ArmAsk On(Vector3 unit) => new(Vector3.Transform(Torso.At + Torso.Size * unit, there), Vector3.Normalize(Vector3.TransformNormal(unit / Torso.Size, there)));
        var before = s.Model.ToArray();
        int refused = 0, found = 0, held = 0, through = 0;
        foreach (var unit in Enumerable.Range(0, 12).Select(i => Vector3.Normalize(new Vector3(s.Rig.Out * (i % 4 - 2) * .3f, i / 4 * .3f - .7f, 1))))
        {
            var ask = On(unit);
            if (Find(s.Model, ask).State != ArmState.Refused) continue;
            refused++;
            if (lean.Find(upright, [new(0, ask)]) is not { } to) continue;
            found++;
            var model = s.Model.ToArray();
            lean.Apply(to, model);
            var (solver, frame, state) = Find(model, ask);
            if (state != ArmState.Held || to.Size == 0) continue;
            held++;
            // Against the mesh of the body in its pieces: the arm is out of both.
            var mesh = new MeshReference(Both(b, model));
            foreach (var sweep in new[] { solver.Pose.UpperSweep(rig, frame), solver.Pose.ForeSweep(rig, frame) })
                if (mesh.Query(sweep, s.Own, ArmSolver.Buried).Quality != Quality.ProvenClear) through++;
        }
        check($"{s} leans to spots on somebody that it can't hold upright, and holds them", refused > 0 && found > 0 && held == found && through == 0,
            $"{refused} refused upright, {found} with a lean, {held} held, through a body {through}");
        check($"{s} a search for a lean leaves the pose it was given alone", before.AsSpan().SequenceEqual(s.Model), "");
        // Stopped, and used again; from a lean there is already; and with the other hand to be held as well.
        var far = On(Vector3.Normalize(new Vector3(-s.Rig.Out * .4f, -.4f, 1)));
        var first = lean.Find(upright, [new(0, far)]);
        bool stopped = false;
        try
        {
            lean.Find(upright, [new(0, far)], stop: new CancellationToken(true));
        }
        catch (OperationCanceledException)
        {
            stopped = true;
        }
        var again = lean.Find(upright, [new(0, far)]);
        check($"{s} a search for a lean can be stopped, and the next one is as good", stopped && first != null && first == again, $"{first}, then {again}");
        var two = new ArmLean(Both(body, s.Model), new ArmRig(body, true), new ArmRig(body, false));
        // One on each side of their front, low enough to need it. Rig 0 is the left arm, which faces their right side.
        var both = Enumerable.Range(0, 11).Select(i => two.Find(upright, [new(0, On(new(-.3f, -.2f - .02f * i, .8f))), new(1, On(new(.3f, -.2f - .02f * i, .8f)))], by)).FirstOrDefault(l => l is { Size: > 0 });
        check($"{s} finds a lean for both hands", both != null, both.ToString()!);
        check($"{s} finds no lean for a spot on somebody's back", lean.Find(upright, [new(0, On(-Vector3.UnitZ))]) == null, "");
    }

    /// <summary>Hands that reach out for spots no palm gets to, on somebody who stands off.</summary>
    static void Outstretched(Action<string, bool, string> check, Scene s)
    {
        var b = s.Body;
        var body = new BodyData(b.Bones.ToArray(), b.Positions.ToArray(), [.. Enumerable.Range(0, b.Positions.Length).Select(v => b.Weights(v).ToArray())], b.Pieces.ToArray(),
            [.. Enumerable.Range(0, b.Pieces.Length).Select(p => b.Faces(p).ToArray())], BodyData.ArmRegions(b.Bones)).Joined();
        var rig = new ArmRig(body, s.Rig.Left);
        Part[] own = [new(1, 0, rig.Left ? BodyData.LeftArm : BodyData.RightArm)];
        Matrix4x4 At(float off) => Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, off) * s.World;
        BodySnapshot Both(float off, Matrix4x4[] model) => new(new BodyPose(1, body, model, Vector3.One, s.World), new BodyPose(2, body, s.Model, Vector3.One, At(off)));
        ArmAsk On(float off, Vector3 unit) => new(Vector3.Transform(Torso.At + Torso.Size * unit, At(off)), Vector3.Normalize(Vector3.TransformNormal(unit / Torso.Size, At(off))));
        var units = Enumerable.Range(0, 25).Select(i => Vector3.Normalize(new Vector3((i % 5 - 2) * .35f, (i / 5 - 2) * .35f, 1))).ToArray();
        float Off(in ArmFrame f, in ArmPose arm, in ArmAsk ask, float lift)
        {
            var tip = ArmPose.FingerSweep(rig, f, 1, 1, arm.Grip[1], arm.WristAt, arm.Hand);
            return Vector3.Distance(tip.B, ask.Spot + ask.Outward * (tip.RadiusB + lift));
        }

        // The arm alone: there, or as near as it is long, and as evenly as what it is asked.
        float length = s.Frame.Upper + s.Frame.Fore, strained = 0, told = 0, over = 0, lifted = 0, jump = 0, turn = 0;
        int asked = 0, none = 0, there = 0;
        foreach (float off in new[] { .5f, .65f, .8f, 1 })
            foreach (var unit in units)
            {
                var ask = On(off, unit);
                asked++;
                var arm = rig.Toward(s.Frame, ask, default, out float by);
                if (!arm.Reaches)
                {
                    none++;
                    continue;
                }
                strained = MathF.Max(strained, ArmLimits.Take(arm.Angles).Most);
                told = MathF.Max(told, MathF.Abs(Off(s.Frame, arm, ask, 0) - by));
                if (by < .01f) there++;
                var end = ArmPose.FingerSweep(rig, s.Frame, 1, 1, arm.Grip[1], default, Quaternion.Identity);
                float far = Vector3.Distance(s.Frame.ToBody(ask.Spot + ask.Outward * end.RadiusB), arm.ShoulderAt);
                over = MathF.Max(over, by - MathF.Max(0, far - length - s.Frame.ToBody(end.B).Length()));
                if (by < .01f && rig.Toward(s.Frame, ask, new(0, .03f), out _) is { Reaches: true } up && Off(s.Frame, up, ask, .03f) is var higher && higher > .01f) lifted++;
                for (int k = 0; k < 6; k++)
                {
                    var axis = (k % 3) switch { 0 => Vector3.UnitX, 1 => Vector3.UnitY, _ => Vector3.UnitZ };
                    var other = k < 3 ? ask with { Spot = ask.Spot + axis * .001f } : ask with { Outward = Vector3.Transform(ask.Outward, Quaternion.CreateFromAxisAngle(axis, ArmRig.Degree)) };
                    var next = rig.Toward(s.Frame, other, default, out _);
                    float moved = !next.Reaches ? 1 : MathF.Max(Vector3.Distance(arm.ElbowAt, next.ElbowAt), Vector3.Distance(arm.WristAt, next.WristAt));
                    if (k < 3) jump = MathF.Max(jump, moved);
                    else turn = MathF.Max(turn, moved);
                }
            }
        check($"{s} reaches out for any spot ahead, within the joints", none == 0 && strained <= 1 && there > 10, $"{asked} spots, no arm for {none}, on {there} of them, joints {strained:F2}");
        check($"{s} reaching out is as far off as it says, and no further than it has to be", told < 1e-4f && over < .03f && lifted == 0, $"{told * 1000:F2} mm other than told, {over * 1000:F0} mm more than the arm is short, not kept off the skin {lifted}");
        check($"{s} reaching out goes as evenly as its spot", jump < .006f && turn < .015f, $"a millimetre on {jump * 1000:F1} mm, the skin a degree round {turn * 1000:F1} mm");
        // The hand turned: further down, or with the thumb up.
        Vector3 Palm(float roll) => Vector3.Transform(Vector3.UnitY, rig.Toward(s.Frame, On(1, Vector3.UnitZ), new(roll, 0), out _).Hand * Quaternion.Inverse(rig.PalmTurn));
        var (down, plain, up_) = (Palm(40), Palm(0), Palm(-40));
        check($"{s} a hand that reaches out faces down and in, and turns either way", plain.Y < -.3f && plain.X * rig.Out < -.3f && down.Y < plain.Y && up_.Y > plain.Y && up_.X * rig.Out < down.X * rig.Out,
            $"{plain}, {down}, {up_}");

        // Out of the bodies, or not.
        var points = new PointSurface(Both(.65f, s.Model));
        points.Rebind(own);
        int free = units.Count(u => rig.Toward(s.Frame, On(.65f, u), points, own, .05f, out _) != null);
        var behind = rig.Toward(s.Frame, On(.4f, -Vector3.UnitZ), default, out _);
        var close = new PointSurface(Both(.4f, s.Model));
        close.Rebind(own);
        check($"{s} reaches out past nobody", free > 10 && behind.Reaches && !rig.Free(s.Frame, behind, close, own) && rig.Toward(s.Frame, On(.4f, -Vector3.UnitZ), close, own, 1, out _) == null, $"{free} of {units.Length} free, one on their back {behind.Reaches}");

        // And with the trunk leaned.
        var lean = new ArmLean(Both(.75f, s.Model), rig);
        PoseInput[] upright = [new(1, s.Model, Vector3.One, s.World), new(2, s.Model, Vector3.One, At(.75f))];
        int far_ = 0, gets = 0, wrong = 0, stays = 0;
        foreach (var unit in units)
        {
            var ask = On(.75f, unit);
            rig.Toward(s.Frame, ask, default, out float before);
            if (before < .05f) continue;
            far_++;
            if (lean.Toward(upright, new(0, ask)) is not { } to) continue;
            if (to.Short <= .05f && to.Lean.Size > 0) gets++;
            var model = s.Model.ToArray();
            lean.Apply(to.Lean, model);
            var frame = rig.Read(model, s.World);
            var arm = rig.Toward(frame, ask, to.How, out float by);
            var skin = new PointSurface(Both(.75f, model));
            skin.Rebind(own);
            if (!arm.Reaches || MathF.Abs(by - to.Short) > 1e-3f || !rig.Free(frame, arm, skin, own)) wrong++;
            if (lean.Toward(upright, new(0, ask), to.Lean, true) is { } again && again.Lean == to.Lean && MathF.Abs(again.Short - to.Short) < .02f) stays++;
        }
        check($"{s} leans to reach out for what is further off", far_ > 5 && gets > far_ * .8f && wrong == 0 && stays >= gets, $"{far_} out of reach upright, {gets} with a lean, {wrong} of them not so, {stays} from that lean alone");

        // Alone: a lean for one's own legs, which stay where they are.
        var alone = new ArmLean(new BodySnapshot(new BodyPose(1, body, s.Model, Vector3.One, s.World)), rig);
        int refused = 0, leant = 0, held = 0;
        foreach (float round in new[] { -.6f, -.2f, .2f, .6f, 1 })
            foreach (float low in new[] { -.95f, -.8f, -.6f })
            {
                var ask = s.On(Hips, new(rig.Out * MathF.Sin(round), low, MathF.Cos(round)));
                if (Try(s.Model, ask) != ArmState.Refused) continue;
                refused++;
                if (alone.Find([upright[0]], [new(0, ask)]) is not { Size: > 0 } to) continue;
                leant++;
                var model = s.Model.ToArray();
                alone.Apply(to, model);
                if (Try(model, ask) == ArmState.Held) held++;
            }
        check($"{s} leans for its own hips", refused == 0 || leant > 0 && held == leant, $"{refused} refused upright, {leant} with a lean, {held} held");

        ArmState Try(Matrix4x4[] model, ArmAsk ask)
        {
            var skin = new PointSurface(new BodySnapshot(new BodyPose(1, body, model, Vector3.One, s.World)));
            skin.Rebind(own);
            var (solver, frame) = (new ArmSolver(rig), rig.Read(model, s.World));
            ArmState state;
            int calls = 0;
            do state = solver.Update(frame, ask, skin, own, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 1000);
            return state;
        }
    }

    static void Holding(Action<string, bool, string> check, Scene s)
    {
        foreach (var (name, at, unit) in new[] { ("belly", Torso, new Vector3(.5f, -.3f, .8f)), ("own hip", Hips, new(1, .1f, .1f)), ("chest", Torso, new(.35f, .3f, .9f)) })
        {
            var ask = s.On(at, unit with { X = unit.X * s.Rig.Out });
            var (solver, state) = s.Find(ask);
            if (state != ArmState.Held)
            {
                check($"{s} {name} is held", false, state.ToString());
                continue;
            }
            float jump = 0, last = 0;
            var before = solver.Pose;
            bool held = true;
            for (int i = 0; i < 400; i++)
            {
                held &= solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f) == ArmState.Held;
                float step = MathF.Max(Vector3.Distance(before.ElbowAt, solver.Pose.ElbowAt), Vector3.Distance(before.WristAt, solver.Pose.WristAt));
                jump = MathF.Max(jump, step);
                if (i >= 340) last = MathF.Max(last, step);
                before = solver.Pose;
            }
            check($"{s} {name}: comes to rest and stays", held && jump <= .0251f && last < 1e-5f, $"moves at most {jump * 1000:F1} mm a frame, in the last second {last * 1000:F3}");
            // The mesh itself as the judge, not the points the solver asked.
            float worst = s.Limbs(solver.Pose, 0).Min(l => s.Mesh.Query(l.Sweep, s.Own, l.Press) is var c && c.Quality == Quality.ProvenClear ? c.Gap + l.Press : -1);
            check($"{s} {name}: every limb clear of the mesh and every joint in its range", worst >= 0 && ArmLimits.Keep(solver.Pose.Angles).Most <= 1, $"{worst * 1000:F1} mm, {solver.Pose.Angles}");
        }

        // A body that breathes: the arm goes along and does not go back and forth.
        int flickers = 0, gone = 0;
        foreach (var (at, unit) in new[] { (Torso, new Vector3(.5f, -.3f, .8f)), (Hips, new(1, .1f, .1f)), (Torso, new(.35f, .3f, .9f)), (Hips, new(1, .1f, .6f)) })
        {
            var ask = s.On(at, unit with { X = unit.X * s.Rig.Out });
            var solver = s.Find(ask).Solver;
            for (int i = 0; i < 300; i++) solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
            List<Vector3> elbow = [], wrist = [];
            for (int i = 0; i < 720; i++)
            {
                var sway = (ArmBench.Square(ask.Outward) - ask.Outward) * .003f * MathF.Sin(i * MathF.Tau / 240);
                if (solver.Update(s.Frame, ask with { Spot = ask.Spot + sway }, s.Points, s.Own, 1 / 60f) != ArmState.Held) gone++;
                elbow.Add(solver.Pose.ElbowAt);
                wrist.Add(solver.Pose.WristAt);
            }
            flickers += ArmBench.Flickers(elbow) + ArmBench.Flickers(wrist);
        }
        check($"{s} holds still on a body that breathes", flickers == 0 && gone == 0, $"{flickers} moves there and back, let go in {gone} frames");

        // From the belly round to the side and back, 5 mm a frame.
        var (slide, start) = s.Find(s.On(Torso, new(.3f * s.Rig.Out, -.3f, 1)));
        var old = slide.Pose;
        float most = 0;
        int lost = 0;
        for (int i = 0; i < 60 && start == ArmState.Held; i++)
        {
            float t = .3f + (i < 30 ? i : 60 - i) * .04f;
            if (slide.Update(s.Frame, s.On(Torso, new(MathF.Sin(t) * s.Rig.Out, -.3f, MathF.Cos(t))), s.Points, s.Own, 1 / 60f) != ArmState.Held) lost++;
            most = MathF.Max(most, Vector3.Distance(old.ElbowAt, slide.Pose.ElbowAt));
            old = slide.Pose;
        }
        check($"{s} slides from the belly to the side and back without letting go", start == ArmState.Held && lost == 0 && most <= .0251f, $"{start}, lost {lost}, elbow at most {most * 1000:F1} mm a frame");

        // The same arm however the search is cut up, and nothing allocated on the way.
        var spot = s.On(Hips, new(s.Rig.Out, .1f, .3f));
        var whole = new ArmSolver(s.Rig);
        whole.Update(s.Frame, spot, s.Points, s.Own, 1 / 60f, 1_000_000);
        var parts = new ArmSolver(s.Rig);
        int calls = 1;
        s.Find(spot, parts);
        parts.Release();
        // What the solver allocates it allocates every time. The runtime now and then adds some of its own.
        long bytes = long.MaxValue;
        for (int round = 0; round < 4; round++)
        {
            parts.Release();
            long before = GC.GetAllocatedBytesForCurrentThread();
            while (parts.Update(s.Frame, spot, s.Points, s.Own, 1 / 60f, 20) == ArmState.Searching) calls++;
            // Back and forth over the hip, so that it has to give way too.
            for (int i = 0; i < 60; i++) parts.Update(s.Frame, spot with { Spot = spot.Spot + spot.Outward * -.012f * MathF.Sin(i * .3f) }, s.Points, s.Own, 1 / 60f);
            bytes = Math.Min(bytes, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        var again = new ArmSolver(s.Rig);
        while (again.Update(s.Frame, spot, s.Points, s.Own, 1 / 60f, 20) == ArmState.Searching) { }
        check($"{s} finds the same arm in one call or in many", calls > 1 && whole.State == ArmState.Held && again.Pose.Setting == whole.Pose.Setting, $"{calls} calls, {whole.Pose.Setting} / {again.Pose.Setting}");
        check($"{s} searches and holds without allocating", bytes == 0, $"{bytes} B");

        // A given way for the fingers is kept to within its limit.
        var up = s.On(Torso, new(s.Rig.Out * .5f, -.2f, .8f));
        var along = Vector3.Normalize(Vector3.UnitY - up.Outward * up.Outward.Y);
        float turned = 0;
        int found = 0;
        for (int i = 0; i < 12; i++)
        {
            var given = Vector3.Transform(along, Quaternion.CreateFromAxisAngle(up.Outward, i * MathF.PI / 6));
            var (solver, state) = s.Find(up with { Fingers = given, TurnMost = 40 });
            if (state != ArmState.Held) continue;
            found++;
            for (int k = 0; k < 120; k++)
            {
                if (solver.Update(s.Frame, up with { Fingers = given, TurnMost = 40 }, s.Points, s.Own, 1 / 60f) != ArmState.Held) break;
                turned = MathF.Max(turned, MathF.Abs(solver.Pose.Setting.Turn));
            }
        }
        check($"{s} keeps the hand to the given way", found is > 0 and < 12 && turned <= 40.001f, $"{found} of 12 ways held, turned at most {turned:F1} degrees");
    }

    /// <summary>The body as a price: how deep the arm may be in it, how it gets out again, and what stays as strict as ever.</summary>
    static void Pressing(Action<string, bool, string> check, Scene s)
    {
        static bool Hand(in Sweep l) => l.RadiusA < .017f;
        static Clearance Gap(Clearance c, float gap) => c with { Gap = gap, Error = 0, Quality = gap >= -ArmSolver.Buried - ArmSolver.Deeper ? Quality.ProvenClear : Quality.ProvenInside };
        var ask = s.On(Torso, new(s.Rig.Out * .5f, -.3f, .8f));

        // Every arm so deep: taken up to the cap with nothing clear, and not past it.
        ArmState All(float gap) => s.Find(ask, null, new Says(s.Points, (l, c) => Gap(c, Hand(l) ? .05f : gap))).State;
        var (inside, past) = (All(-ArmSolver.Buried + .004f), All(-ArmSolver.Buried - .001f));
        check($"{s} an arm may be in the body where none is clear, down to the cap", inside == ArmState.Held && past == ArmState.Refused, $"{inside}, past it {past}");

        // One found close to the cap on a body that breathes: it stays where it is, and goes only far past it.
        float breath = 0;
        var (deepest, _) = s.Find(ask, null, new Says(s.Points, (l, c) => Gap(c, Hand(l) ? .05f : -ArmSolver.Buried + .004f - breath)));
        var laid = deepest.Pose;
        int kept = 0;
        for (int i = 0; i < 300; i++)
        {
            breath = .0095f * (1 - MathF.Cos(i * MathF.PI / 60));
            if (deepest.Update(s.Frame, ask, new Says(s.Points, (l, c) => Gap(c, Hand(l) ? .05f : -ArmSolver.Buried + .004f - breath)), s.Own, 1 / 60f) == ArmState.Held) kept++;
        }
        float strayed = Vector3.Distance(laid.WristAt, deepest.Pose.WristAt);
        // The arm that goes after it is held as deep. Else it was over to the leading one every other frame of such a breath.
        bool Follows(float by)
        {
            breath = by;
            var body = new Says(s.Points, (l, c) => Gap(c, Hand(l) ? .05f : -ArmSolver.Buried + .004f - breath));
            var held = new ArmSolver(s.Rig);
            held.As(deepest);
            return held.Between(deepest, s.Frame, s.Frame.ToBody(ask.Spot), deepest.Pose.Hand, default, deepest.Pose, 1, body, s.Own, out _);
        }
        var (at, close, far) = (Follows(0), Follows(ArmSolver.Deeper - .003f), Follows(ArmSolver.Deeper + .005f));
        check($"{s} the arm that follows is held as deep as the one that leads", at && close && !far, $"at the cap {at}, a breath deeper {close}, further {far}");
        breath = ArmSolver.Deeper + .005f;
        var over = deepest.Update(s.Frame, ask, new Says(s.Points, (l, c) => Gap(c, Hand(l) ? .05f : -ArmSolver.Buried + .004f - breath)), s.Own, 1 / 60f);
        check($"{s} a held arm at the cap outlasts a breath of 2 cm, not more", kept == 300 && strayed < .01f && over == ArmState.Lost, $"held {kept} of 300 frames, its wrist {strayed * 1000:F1} mm from where it was; deeper: {over}");

        // A ball comes 2 cm into the elbow of a held arm. It leans out at its own pace, and stays out.
        var (solver, _) = s.Find(ask);
        for (int i = 0; i < 300; i++) solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
        var elbow = solver.Pose.ElbowAt;
        var ball = s.Frame.ToWorld(elbow with { X = elbow.X - s.Rig.Out * .06f });
        float size = .02f + s.Limbs(solver.Pose).Take(3).Min(l => Off(l.Sweep));
        var body = new Says(s.Points, (l, c) => Hand(l) ? c : Gap(c, MathF.Min(c.Gap - c.Error, Off(l) - size)));
        int lost = 0;
        float step = 0, joints = 0, room = 0, still = 0;
        for (int i = 0; i < 300; i++)
        {
            var before = solver.Pose;
            if (solver.Update(s.Frame, ask, body, s.Own, 1 / 60f) != ArmState.Held) lost++;
            if (i == 0) room = solver.Room;
            float moved = Vector3.Distance(before.ElbowAt, solver.Pose.ElbowAt);
            (step, joints) = (MathF.Max(step, moved), MathF.Max(joints, ArmLimits.Keep(solver.Pose.Angles).Most));
            if (i >= 240) still = MathF.Max(still, moved);
        }
        check($"{s} an arm that something comes into leans out of it, without a jump, and comes to rest", lost == 0 && room < -.005f && solver.Room >= -.003f && step < .012f && still < 1e-5f && joints <= 1,
            $"lost {lost}, {room * 1000:F1} mm at first, {solver.Room * 1000:F1} in the end, at most {step * 1000:F1} mm a frame, {still * 1000:F3} in the last second, joints {joints:F2}");

        // Somebody comes into the elbow from the side and goes away again, as the mesh has it.
        PoseInput[] At(float far) => [new(1, s.Model, Vector3.One, s.World), new(2, s.Model, Vector3.One, Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(s.Rig.Out * far, 0, 0) * s.World)];
        var live = new ClearanceFrame(new BodySnapshot([.. At(.8f).Select(i => new BodyPose(i.Actor, s.Body, i.Model, i.RootScale, i.Root))]));
        var points = new PointSurface(live.Snapshot);
        points.Rebind(s.Own);
        var chest = s.On(Torso, new(s.Rig.Out * .7f, .1f, 1));
        s.Find(chest, solver = new ArmSolver(s.Rig), points);
        int held = 0;
        float deep = 0;
        joints = 0;
        for (int i = 0; i <= 600; i++)
        {
            live.Bind(At(.8f - .3f * MathF.Max(0, MathF.Sin(MathF.Min(i / 300f, 1) * MathF.PI))));
            points.Rebind(s.Own);
            if (solver.Update(s.Frame, chest, points, s.Own, 1 / 60f) != ArmState.Held) continue;
            held++;
            joints = MathF.Max(joints, ArmLimits.Keep(solver.Pose.Angles).Most);
            if (i % 5 == 0) deep = MathF.Max(deep, -s.Limbs(solver.Pose).Take(3).Min(l => new MeshReference(live.Snapshot).Query(l.Sweep, s.Own, .1f).Gap));
        }
        check($"{s} somebody comes into the arm and goes again: held all along, never deeper than the cap, joints in range, clear in the end", held == 601 && deep > .012f && deep <= ArmSolver.Buried + ArmSolver.Deeper && joints <= 1 && solver.Room >= 0,
            $"held {held} of 601 frames, {deep * 1000:F1} mm deep at most, joints {joints:F2}, {solver.Room * 1000:F1} mm in the end");

        // From the ball's middle to a limb's skin.
        float Off(in Sweep l)
        {
            var along = l.B - l.A;
            float t = Math.Clamp(Vector3.Dot(ball - l.A, along) / along.LengthSquared(), 0, 1);
            return Vector3.Distance(ball, l.A + along * t) - float.Lerp(l.RadiusA, l.RadiusB, t);
        }
    }

    static void Mirror(Action<string, bool, string> check, BodyData body)    {
        var right = new Scene(body, false, Matrix4x4.Identity);
        var left = new Scene(body, true, Matrix4x4.Identity);
        var random = new Random(5);
        float worst = 0, angles = 0;
        for (int i = 0; i < 500; i++)
        {
            var unit = new Vector3(random.NextSingle() - .5f, random.NextSingle() - .5f, random.NextSingle());
            var (a, b) = (right.On(Torso, unit), left.On(Torso, unit with { X = -unit.X }));
            var setting = new ArmSetting(random.Next(-90, 90), random.Next(-90, 90), random.Next(-9, 9), random.Next(-9, 9), 0, 0);
            var (p, q) = (ArmPose.Build(right.Rig, right.Frame, right.Seat(a), setting), ArmPose.Build(left.Rig, left.Frame, left.Seat(b), setting));
            if (p.Reaches != q.Reaches) worst = 1;
            if (!p.Reaches || !q.Reaches) continue;
            var flip = new Vector3(-1, 1, 1);
            worst = MathF.Max(worst, Vector3.Distance(p.ElbowAt, q.ElbowAt * flip) + Vector3.Distance(p.WristAt, q.WristAt * flip));
            if (!Same(p.Angles, q.Angles, .1f)) angles++;
            var how = new ArmReach(random.Next(-1, 2) * 40, random.Next(3) * .02f);
            var ahead = new Vector3(0, 0, .55f);
            (a, b) = (new(right.Frame.ToBody(a.Spot) + ahead, -a.Outward), new(left.Frame.ToBody(b.Spot) + ahead, -b.Outward));
            (a, b) = (a with { Spot = right.Frame.ToWorld(a.Spot) }, b with { Spot = left.Frame.ToWorld(b.Spot) });
            (p, q) = (right.Rig.Toward(right.Frame, a, how, out float shortA), left.Rig.Toward(left.Frame, b, how, out float shortB));
            if (p.Reaches != q.Reaches) worst = 1;
            else if (p.Reaches) worst = MathF.Max(worst, Vector3.Distance(p.ElbowAt, q.ElbowAt * flip) + Vector3.Distance(p.WristAt, q.WristAt * flip) + MathF.Abs(shortA - shortB));
        }
        check("arm: the left arm mirrors the right", worst < 1e-5f && angles == 0, $"{worst * 1000:F4} mm, {angles} with other joints");
    }

    static void Limits(Action<string, bool, string> check, BodyData body)
    {
        var easy = new ArmAngles(-40, 30, 0, 60, 0, 0, 0, 0);
        bool kept = ArmLimits.Take(easy).Most < 1 && ArmLimits.Keep(easy).Most < 1;
        ArmAngles[] broken = [easy with { Aside = 5 }, easy with { Bend = -5 }, easy with { Bend = 165 }, easy with { Flex = 95 }, easy with { Flex = -95 },
            easy with { Side = 50 }, easy with { Side = -45 }, easy with { HandRoll = 120 }, easy with { HandRoll = -120 }, easy with { Roll = 120 },
            easy with { Around = -140 }, easy with { Flex = 70, Side = 38 }, easy with { Flex = float.NaN }, easy with { Height = float.NaN }];
        check("arm limits: an easy arm passes, a broken one never", kept && broken.All(a => !(ArmLimits.Keep(a).Most <= 1)), $"{kept}, passed: {string.Join("; ", broken.Where(a => ArmLimits.Keep(a).Most <= 1))}");
        // Whatever may be taken may be kept, or a held arm would let go at once.
        var random = new Random(9);
        float Any(float low, float high) => low + random.NextSingle() * (high - low);
        int taken = 0, dropped = 0;
        for (int i = 0; i < 200_000; i++)
        {
            var a = new ArmAngles(Any(-90, 90), Any(-180, 180), Any(-180, 180), Any(0, 160), 0, Any(-100, 100), Any(-90, 90), Any(-45, 45));
            if (ArmLimits.Take(a).Most > 1) continue;
            taken++;
            if (ArmLimits.Keep(a).Most > 1) dropped++;
        }
        check("arm limits: what may be taken may be kept", taken > 1000 && dropped == 0, $"{dropped} of {taken}");
        // A full turn further is the same arm.
        var high = easy with { Height = 84, Roll = -179.9f };
        float one = ArmLimits.Keep(high).Most, other = ArmLimits.Keep(high with { Roll = 179.9f }).Most;
        check("arm limits: the shoulder's roll has no seam", one <= 1 && MathF.Abs(one - other) < .01f, $"{one:F3} and {other:F3}");
    }

    static void Refusing(Action<string, bool, string> check, BodyData body)
    {
        var s = new Scene(body, false, Matrix4x4.Identity);
        var belly = s.On(Torso, new(-.5f, -.3f, .8f));
        foreach (var (name, at, unit) in new[] { ("the middle of the back", Torso, new Vector3(0, .3f, -1)), ("the far hip", Hips, new(1, 0, -.2f)) })
        {
            var (_, state) = s.Find(s.On(at, unit));
            check($"arm: {name} is refused, not reached through the body", state == ArmState.Refused, state.ToString());
        }
        var (_, far) = s.Find(new ArmAsk(new(-1.5f, 1, 0), Vector3.UnitX));
        check("arm: a spot out of reach is refused", far == ArmState.Refused, far.ToString());

        // What cannot be used is no answer, and does no harm to the next.
        var solver = new ArmSolver(s.Rig);
        bool none = true;
        foreach (var bad in new[] { belly with { Spot = new(float.NaN) }, belly with { Outward = default }, belly with { Fingers = new(0, float.PositiveInfinity, 0) } })
            none &= solver.Update(s.Frame, bad, s.Points, s.Own, 1 / 60f) == ArmState.None;
        none &= solver.Update(default, belly, s.Points, s.Own, 1 / 60f) == ArmState.None;
        var flat = s.Model.ToArray();
        flat[s.Rig.Fore] = flat[s.Rig.Upper];
        none &= !s.Rig.Read(flat, s.World).IsValid;
        // Neither is a body or a bone turned inside out: no turn describes it.
        flat = s.Model.ToArray();
        flat[s.Rig.Hand] = Matrix4x4.CreateScale(1, 1, -1) * flat[s.Rig.Hand];
        none &= !s.Rig.Read(flat, s.World).IsValid && !s.Rig.Read(s.Model, Matrix4x4.CreateScale(-1, 1, 1)).IsValid;
        flat = s.Model.ToArray();
        flat[s.Rig.WristHelp] = Matrix4x4.CreateScale(-1, 1, 1) * flat[s.Rig.WristHelp];
        none &= !s.Rig.Read(flat, s.World).IsValid;
        // Hiding a helper by a size of nothing is common and harmless.
        flat[s.Rig.WristHelp] = Matrix4x4.CreateScale(0) * s.Model[s.Rig.WristHelp];
        none &= s.Rig.Read(flat, s.World).IsValid;
        check("arm: a broken spot or frame gives no arm, the next good one does", none && s.Find(belly, solver).State == ArmState.Held, $"{none}, {solver.State}");

        // Only a proven answer lets the arm pass.
        foreach (var answer in new[] { Clearance.Unknown, Clearance.Unavailable, new(1, 0, default, Quality.Unknown), new(float.NaN, 0, default, Quality.ProvenClear) })
        {
            var (_, state) = s.Find(belly, null, new Says(s.Points, (_, _) => answer));
            check($"arm: refused while the body answers {answer.Quality} {answer.Gap}", state == ArmState.Refused, state.ToString());
        }

        // Something in the way of the held arm: it lets go in that frame and says so.
        var (held, _) = s.Find(belly);
        var wall = held.Update(s.Frame, belly, new Says(s.Points, (_, c) => c with { Gap = -.05f, Quality = Quality.ProvenInside }), s.Own, 1 / 60f);
        check("arm: lets go in the frame the body moves in", wall == ArmState.Lost, wall.ToString());
        // A refusal is for one spot: it stays until another is asked for.
        var other = new ArmSolver(s.Rig);
        s.Find(s.On(Torso, new(0, .3f, -1)), other);
        var stays = other.Update(s.Frame, s.On(Torso, new(0, .3f, -1)), s.Points, s.Own, 1 / 60f);
        int asked = other.Queries;
        check("arm: a refusal stays, and costs nothing, until another spot is asked for", stays == ArmState.Refused && asked == 0 && s.Find(belly, other).State == ArmState.Held, $"{stays}, {asked} queries, {other.State}");
        // On a moving body it is looked at again now and then, and stays refused all the while.
        var back = s.On(Torso, new(0, .3f, -1));
        s.Find(back, other = new ArmSolver(s.Rig));
        int searched = 0, flips = 0;
        for (int i = 0; i < 600; i++)
        {
            if (other.Update(s.Frame, back with { Spot = back.Spot + new Vector3(0, .01f * MathF.Sin(i * .05f), 0) }, s.Points, s.Own, 1 / 60f) != ArmState.Refused) flips++;
            if (other.Queries > 0) searched++;
        }
        check("arm: a refused spot on a moving body stays refused and is seldom searched", flips == 0 && searched is > 0 and < 200, $"{flips} other answers, {searched} of 600 frames searched");
        // It moves from the start: the search ends all the same, the solver's own and the one for the nearest spot around.
        var never = new ArmSolver(s.Rig);
        var slide = new ArmSlide(s.Rig);
        int alone = 0, around = 0;
        for (int i = 0; i < 1500 && (alone == 0 || around == 0); i++)
        {
            // Too far up and out for any arm, and drifting.
            var beyond = back with { Spot = back.Spot + back.Outward * .3f + new Vector3(0, .012f * MathF.Sin(i * .4f), .012f * MathF.Cos(i * .4f)) };
            if (alone == 0 && never.Update(s.Frame, beyond, s.Points, s.Own, 1 / 60f) == ArmState.Refused) alone = i + 1;
            var drifting = back with { Spot = back.Spot + new Vector3(0, .008f * MathF.Sin(i * .4f), .008f * MathF.Cos(i * .4f)) };
            if (around == 0 && slide.Update(s.Frame, drifting, s.Points, s.Own, 1 / 60f) is ArmState.Refused or ArmState.Held) around = i + 1;
        }
        check("arm: the search for a spot that never stops moving ends", alone > 0 && around > 0, $"alone after {alone} calls, with the spots around after {around}");
        // Searched again from where the body is clear, it holds.
        held.Release();
        check("arm: holds again after letting go", s.Find(belly, held).State == ArmState.Held, held.State.ToString());
        // The spot leaves the arm's reach.
        var gone = held.Update(s.Frame, belly with { Spot = belly.Spot + new Vector3(0, 0, 1) }, s.Points, s.Own, 1 / 60f);
        check("arm: lets go of a spot that jumps away", gone == ArmState.Lost, gone.ToString());
    }

    static void Placement(Action<string, bool, string> check, BodyData body)
    {
        var a = new Scene(body, false, Matrix4x4.Identity);
        var b = new Scene(body, false, Matrix4x4.CreateRotationY(2.2f) * Matrix4x4.CreateTranslation(40, 5, -60));
        var small = new Scene(body, false, Matrix4x4.CreateRotationY(-.7f), .6f);
        var unit = new Vector3(-.5f, -.2f, .8f);
        float worst = 0;
        bool reach = true;
        for (int i = 0; i < 200; i++)
        {
            var setting = new ArmSetting(i * 7 % 180 - 90, i * 11 % 180 - 90, 0, 0, 0, 0);
            var way = Vector3.UnitY;
            ArmPose Built(Scene s) => ArmPose.Build(s.Rig, s.Frame, s.Seat(s.On(Torso, unit)), setting);
            var (p, q, r) = (Built(a), Built(b), Built(small));
            reach &= p.Reaches == q.Reaches && p.Reaches == r.Reaches;
            if (!p.Reaches || !q.Reaches || !r.Reaches) continue;
            worst = MathF.Max(worst, Vector3.Distance(p.ElbowAt, q.ElbowAt) + Vector3.Distance(p.ElbowAt, r.ElbowAt / .6f));
            reach &= Same(p.Angles, q.Angles, .1f) && Same(p.Angles, r.Angles, .1f);
        }
        check("arm: the same arm wherever the body stands and whatever its size", reach && worst < 1e-4f, $"{reach}, {worst * 1000:F3} mm");
    }

    // ---- the body

    /// <summary>Answers the way it is told to.</summary>
    sealed class Says(IBodyClearance inner, Func<Sweep, Clearance, Clearance> say) : IBodyClearance
    {
        public BodySnapshot Snapshot => inner.Snapshot;
        public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) => say(sweep, inner.Query(sweep, exclude, compression));
    }

    sealed class Scene
    {
        public readonly BodyData Body;
        public readonly ArmRig Rig;
        public readonly ArmFrame Frame;
        public readonly Matrix4x4 World;
        public readonly Matrix4x4[] Model;
        public readonly PointSurface Points;
        public readonly MeshReference Mesh;
        public readonly Part[] Own;

        public Scene(BodyData body, bool left, Matrix4x4 root, float size = 1, Action<ArmRig, Matrix4x4[]>? reshape = null)
        {
            Body = body;
            Rig = new ArmRig(body, left);
            Model = Array.ConvertAll(body.Bones.ToArray(), b => b.Reference);
            reshape?.Invoke(Rig, Model);
            var pose = new BodyPose(1, body, Model, new(size), root);
            World = pose.ModelToWorld;
            Frame = Rig.Read(Model, World);
            Own = [.. Enumerable.Range(0, body.Pieces.Length).Where(p => body.Pieces[p].Label.EndsWith(left ? "_l" : "_r")).Select(p => new Part(1, p))];
            var snap = new BodySnapshot(pose);
            Points = new PointSurface(snap);
            Points.Rebind(Own);
            Mesh = new MeshReference(snap);
        }

        /// <summary>A spot on one of the body's globes, by its direction from the middle.</summary>
        public ArmAsk On((Vector3 At, Vector3 Size) globe, Vector3 unit)
        {
            unit = Vector3.Normalize(unit);
            return new(Vector3.Transform(globe.At + globe.Size * unit, World), Vector3.Normalize(Vector3.TransformNormal(unit / globe.Size, World)));
        }

        public Seat Seat(in ArmAsk ask)
        {
            var back = Quaternion.Conjugate(Frame.Turn);
            var outward = Vector3.Transform(ask.Outward, back);
            return new(Frame.ToBody(ask.Spot), outward, Vector3.Normalize(Vector3.UnitY - outward * outward.Y));
        }

        public (ArmSolver Solver, ArmState State) Find(in ArmAsk ask, ArmSolver? solver = null, IBodyClearance? body = null)
        {
            solver ??= new ArmSolver(Rig);
            ArmState state;
            int calls = 0;
            do state = solver.Update(Frame, ask, body ?? Points, Own, 1 / 60f);
            while (state == ArmState.Searching && ++calls < 1000);
            return (solver, state);
        }

        public IEnumerable<(Sweep Sweep, float Press)> Limbs(ArmPose p, float? give = null) => Limbs(p, Frame, give);

        /// <param name="give">How much further than a clear one the arm may press in; null: as deep as any may be.</param>
        public IEnumerable<(Sweep Sweep, float Press)> Limbs(ArmPose p, ArmFrame frame, float? give = null)
        {
            yield return (p.UpperSweep(Rig, frame), ArmSolver.UpperPress + give ?? ArmSolver.Buried);
            yield return (p.ForeSweep(Rig, frame), ArmSolver.ForePress + give ?? ArmSolver.Buried);
            yield return (p.WristSweep(Rig, frame), ArmSolver.WristPress + give ?? ArmSolver.Buried);
            for (int i = 0; i < ArmRig.PalmLimbs; i++) yield return (ArmPose.PalmSweep(Rig, frame, i, p.WristAt, p.Hand), ArmSolver.PalmPress);
            for (int i = 0; i < ArmRig.Fingers * 2; i++) yield return (ArmPose.FingerSweep(Rig, frame, i / 2, i % 2, p.Grip[i / 2], p.WristAt, p.Hand, p.Opposed), ArmSolver.HandPress);
        }

        public override string ToString() => Rig.Left ? "left arm" : "right arm";
    }

    // A trunk, hips and a head, arms hanging out at 45 degrees with the palms toward the body, as the game rests.
    static BodyData Body()
    {
        const float upper = .26f, fore = .23f, hand = .08f;
        List<Bone> bones = [new("n_root", -1, Matrix4x4.Identity)];
        int Add(string name, int parent, Vector3 at, Vector3 x, Vector3 y)
        {
            x = Vector3.Normalize(x);
            y = Vector3.Normalize(y - x * Vector3.Dot(x, y));
            var z = Vector3.Cross(x, y);
            bones.Add(new(name, parent, new(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, at.X, at.Y, at.Z, 1)));
            return bones.Count - 1;
        }
        int low = Add("j_sebo_a", 0, new(0, 1, 0), Vector3.UnitY, Vector3.UnitZ);
        int waist = Add("j_sebo_b", low, new(0, 1.1f, 0), Vector3.UnitY, Vector3.UnitZ);
        int chest = Add("j_sebo_c", waist, new(0, 1.2f, 0), Vector3.UnitY, Vector3.UnitZ);
        int head = Add("j_kao", chest, new(0, 1.5f, 0), Vector3.UnitY, Vector3.UnitZ);
        List<(string Name, int Bone, Vector3 At, Vector3 Size, Quaternion Turn)> globes =
            [("trunk", chest, Torso.At, Torso.Size, Quaternion.Identity), ("hips", 0, Hips.At, Hips.Size, Quaternion.Identity), ("head", head, Head.At, Head.Size, Quaternion.Identity)];
        foreach (var (side, sign) in new[] { ("_r", -1f), ("_l", 1f) })
        {
            float slant = MathF.Sqrt(.5f);
            var way = new Vector3(sign * slant, -slant, 0);
            var palm = new Vector3(-sign * slant, -slant, 0);
            var front = Vector3.UnitZ;
            var shoulder = new Vector3(sign * .125f, 1.33f, -.01f);
            int collar = Add("j_sako" + side, chest, new(sign * .02f, 1.33f, 0), new(sign, 0, -.1f), Vector3.UnitY);
            int a = Add("j_ude_a" + side, collar, shoulder, way, -front);
            var elbow = shoulder + way * upper;
            // The forearm rests a little bent, forward.
            var bent = Vector3.Normalize(way * MathF.Cos(.219f) + front * MathF.Sin(.219f));
            int b = Add("j_ude_b" + side, a, elbow, bent, -front);
            var wrist = elbow + bent * fore;
            int te = Add("j_te" + side, b, wrist, bent, -front);
            Add("n_hkata" + side, a, shoulder, way, -front);
            Add("n_hhiji" + side, b, elbow, bent, -front);
            Add("n_hte" + side, b, wrist, bent, -front);
            Add("n_buki" + side, te, wrist + bent * .05f, bent, -front);
            string[] names = ["hito", "naka", "kusu", "ko"];
            var across = Vector3.Cross(palm, bent) * sign;
            for (int f = 0; f < 4; f++)
            {
                var at = wrist + bent * (hand - MathF.Abs(f - 1) * .003f) + across * (.024f - f * .016f);
                int first = Add($"j_{names[f]}_a{side}", te, at, bent, -palm);
                Add($"j_{names[f]}_b{side}", first, at + bent * .035f, bent, -palm);
            }
            var thumb = Vector3.Normalize(bent * .6f + across * .5f + palm * .6f);
            var ball = wrist + bent * .02f + across * .02f + palm * .008f;
            int oya = Add("j_oya_a" + side, te, ball, thumb, -palm);
            Add("j_oya_b" + side, oya, ball + thumb * .035f, thumb, -palm);
            globes.Add(("upper" + side, a, shoulder + way * upper / 2, new(upper * .55f, .036f, .036f), ArmRig.Turn(bones[a].Reference)));
            globes.Add(("fore" + side, b, elbow + bent * fore / 2, new(fore * .55f, .03f, .03f), ArmRig.Turn(bones[b].Reference)));
            globes.Add(("hand" + side, te, wrist + bent * .05f, new(.06f, .035f, .013f), ArmRig.Basis(bent, across)));
        }
        var shape = Synthetic.Globes([.. globes.Select(g => (Vector3.Zero, g.Size))]);
        var positions = shape.Positions.ToArray();
        var weights = new Influence[positions.Length][];
        for (int v = 0; v < positions.Length; v++)
        {
            var g = globes[shape.Weights(v)[0].Bone];
            positions[v] = g.At + Vector3.Transform(positions[v], g.Turn);
            weights[v] = [new(g.Bone, 1)];
        }
        return new([.. bones], positions, weights, [.. globes.Select(g => new Piece(g.Name))], [.. Enumerable.Range(0, globes.Count).Select(p => shape.Faces(p).ToArray())]);
    }

    static float Angle(Vector3 a, Vector3 b) => MathF.Atan2(Vector3.Cross(a, b).Length(), Vector3.Dot(a, b)) * 57.29578f;

    static bool Same(in ArmAngles a, in ArmAngles b, float by)
    {
        ReadOnlySpan<float> d = [a.Height - b.Height, a.Around - b.Around, a.Roll - b.Roll, a.Bend - b.Bend, a.Aside - b.Aside, a.HandRoll - b.HandRoll, a.Flex - b.Flex, a.Side - b.Side];
        foreach (float v in d) if (!(MathF.Abs(MathF.IEEERemainder(v, 360)) < by)) return false;
        return true;
    }

    static Vector3 Row(in Matrix4x4 m, int row) => new(m[row, 0], m[row, 1], m[row, 2]);

    static float Apart(in Matrix4x4 a, in Matrix4x4 b)
    {
        float most = 0;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) most = MathF.Max(most, MathF.Abs(a[i, j] - b[i, j]));
        return most;
    }
}
