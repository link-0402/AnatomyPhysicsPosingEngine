using LinkIk;
using LinkIk.Posing;
using System.Diagnostics;
using System.Numerics;

/// <summary>
/// A Customize+ profile put on a pose as the plugin does it (2.2.1.3, ModelBone.ApplyModelTransform and PropagateChildren), bone by bone from the top in
/// model space: the scale is multiplied, the turn made in the bone's own frame, the shift along its axes. With one of the three handed on, the way of
/// everything that hangs from the bone is measured from its new place, spread along the character's axes, then turned, and put there with its shift on
/// top; what a matrix then holds of shear Havok drops.
/// </summary>
sealed record Profile(string Name, params Profile.Edit[] Edits)
{
    /// <summary>
    /// One bone's change; a name that ends in "_*" is both sides', given for the left. The turn is in degrees. <paramref name="Children"/> is the scale
    /// handed on when that isn't the bone's own.
    /// </summary>
    public sealed record Edit(string Bone, Vector3 Scale, Vector3 Shift = default, Vector3 Turn = default, bool HandsScale = false, bool HandsTurn = false, bool HandsShift = false, Vector3? Children = null);

    static readonly Vector3 One = Vector3.One;

    static Edit Skin(string bone, float scale) => new(bone, new(scale));
    static Edit Whole(string bone, Vector3 scale) => new(bone, scale, HandsScale: true);
    static Edit All3(string bone, Vector3 scale, Vector3 shift, Vector3 turn) => new(bone, scale, shift, turn, true, true, true);

    /// <summary>The first two are like the one this was found with: thighs 3 cm off, by the hips' scale or moved alone, and thicker, as the knees are.</summary>
    public static readonly Profile[] All =
    [
        new("hips, thigh 1.3, knee 1.25", Whole("j_kosi", new(1, 1.12f, 1.15f)), Skin("j_asi_a_*", 1.3f), Skin("j_asi_b_*", 1.25f)),
        new("thigh moved alone", new("j_kosi", new(1, 1.12f, 1.15f)), Skin("j_asi_a_*", 1.3f) with { Shift = new(0, 0, .03f) }, Skin("j_asi_b_*", 1.25f)),
        new("both handed on", Whole("j_asi_a_*", new(1.3f)), Whole("j_asi_b_*", new(1.25f))),
        new("small", Whole("j_kosi", new(.85f)), Whole("j_asi_a_*", new(.85f)), Whole("j_ude_a_*", new(.8f))),
        new("large", Whole("j_kosi", new(1.2f)), Whole("j_asi_a_*", new(1.4f)), Whole("j_ude_a_*", new(1.4f)), Whole("j_sebo_a", new(1.2f))),
        new("uneven, handed on", Whole("j_asi_a_*", new(1.3f, 1.1f, .95f)), Whole("j_ude_a_*", new(1.2f, .9f, 1.3f))),
        new("shifted", new("j_asi_a_*", One, new(0, .01f, .03f), HandsShift: true), new("j_asi_b_*", One, new(.02f, .015f, 0), HandsShift: true),
            new("j_ude_a_*", One, new(.02f, 0, .02f), HandsShift: true), new("j_ude_b_*", One, new(.03f, 0, 0))),
        new("turned", new("j_asi_a_*", One, Turn: new(0, 6, 8), HandsTurn: true), new("j_asi_b_*", One, Turn: new(0, 0, -10), HandsTurn: true),
            new("j_sebo_b", One, Turn: new(0, 0, 6), HandsTurn: true), new("j_ude_a_*", One, Turn: new(0, 10, -8), HandsTurn: true)),
        new("another scale handed on", Whole("j_asi_a_*", new(1.3f)) with { Children = new(1.1f) }, Whole("j_ude_a_*", new(1.1f)) with { Children = new(1.25f) }),
        new("longer thigh", Skin("j_asi_a_*", 1.1f), new("j_asi_b_*", One, new(.03f, 0, 0), HandsShift: true)),
        new("uneven thigh, turned", All3("j_asi_a_*", new(1, 1.3f, 1.3f), default, new(0, 0, 10))),
        new("thigh to the front", All3("j_asi_a_*", new(1.3f), new(0, .03f, 0), default)),
        new("arms", Whole("j_ude_a_*", new(1.25f)), Whole("j_ude_b_*", new(1.1f))),
        new("everything", Whole("j_kosi", new(1.05f, 1.1f, 1.1f)), new("j_asi_a_*", new(1.15f, 1.25f, 1.2f), new(0, 0, .02f), new(0, 4, 0), true, true, true), Skin("j_asi_b_*", 1.2f),
            Whole("j_sebo_a", new(1.1f, 1, 1.05f)), new("j_sako_*", One, new(.02f, 0, 0), HandsShift: true), Whole("j_ude_a_*", new(1.1f, 1.25f, 1.25f)), Skin("j_ude_b_*", 1.2f)),
    ];

    public MotionTransform[] On(PoseRig rig, MotionTransform[] built)
    {
        var (pose, index) = ((MotionTransform[])built.Clone(), MotionMath.Index(rig));
        var edits = Edits.SelectMany(e => !e.Bone.EndsWith("_*") ? [e] : new[]
            {
                e with { Bone = e.Bone[..^1] + "l" },
                e with { Bone = e.Bone[..^1] + "r", Shift = e.Shift * new Vector3(1, 1, -1), Turn = e.Turn * new Vector3(-1, -1, 1) },
            }).Where(e => index.ContainsKey(e.Bone)).OrderBy(e => index[e.Bone]);
        foreach (var edit in edits)
        {
            var (at, was) = (index[edit.Bone], pose[index[edit.Bone]]);
            var (turn, from) = (edit.Turn * (MathF.PI / 180), Quaternion.Normalize(was.Rotation));
            var rotation = Quaternion.Normalize(from * Quaternion.CreateFromYawPitchRoll(turn.X, turn.Y, turn.Z));
            var place = was.Position + Vector3.Transform(edit.Shift, rotation);
            pose[at] = new(place, rotation, was.Scale * edit.Scale);
            if (!edit.HandsScale && !edit.HandsTurn && !edit.HandsShift) continue;
            var by = edit.HandsTurn ? Quaternion.Normalize(rotation * Quaternion.Inverse(from)) : Quaternion.Identity;
            var spread = edit.HandsScale ? edit.Children ?? edit.Scale : One;
            for (int b = at + 1; b < pose.Length; b++)
                if (PinChains.IsBelow(rig, b, at))
                {
                    var (kept, size) = Kept(Matrix4x4.CreateScale(pose[b].Scale) * Matrix4x4.CreateFromQuaternion(pose[b].Rotation) * Matrix4x4.CreateScale(spread) * Matrix4x4.CreateFromQuaternion(by));
                    pose[b] = new(place - was.Position + place + Vector3.Transform(spread * (pose[b].Position - place), by), kept, size);
                }
        }
        return pose;
    }

    /// <summary>The turn nearest to a matrix, and how much it stretches along the bone's own axes.</summary>
    static (Quaternion Turn, Vector3 Scale) Kept(Matrix4x4 m)
    {
        var turn = m;
        for (int i = 0; i < 20 && Matrix4x4.Invert(turn, out var back); i++) turn = (turn + Matrix4x4.Transpose(back)) * .5f;
        var own = m * Matrix4x4.Transpose(turn);
        return (Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(turn)), new(own.M11, own.M22, own.M33));
    }
}

// "drawn <folder> [name]": feet, hips, hands and whole arms dragged on characters with a Customize+ profile, how deep the limb as drawn sinks into the bodies as
// drawn (docs/posing.md).
static class DrawnBench
{
    static readonly Vector3[] Kicks = [new(-.40f, .20f, -.15f), new(-.30f, .25f, .15f), new(-.35f, .10f, .20f), new(-.20f, .45f, .05f), new(.05f, .55f, .20f)];
    static readonly Vector3[] Hips = [new(.25f, 0, 0), new(-.25f, 0, 0), new(0, -.25f, 0), new(0, -.18f, .18f)];
    static readonly Vector3[] Hands = [new(-.30f, .15f, .10f), new(-.25f, .20f, -.15f), new(-.45f, .35f, .20f), new(-.15f, .30f, .05f)];

    // Without the box (a whole arm: with its capsules), kept out by the bones as built, and by the bones as drawn.
    enum Way { Off, Built, Drawn }

    sealed record Result(string Profile, string Kind, bool Refused, float[] Deep, float[] Silent, float[] Step, int[] Jumps, float End, float Slides, float Told, float Palm, float Made, List<double> Times);

    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        Profile[] profiles = [new("none"), .. Profile.All];
        string[] kinds = ["foot", "hips", "hand", "arm"];
        var people = files.Select(f => new Lazy<LimbBench.Person>(() => new(folder, f))).ToArray();
        var results = new List<Result>[files.Length * profiles.Length * kinds.Length];
        Parallel.For(0, results.Length, new() { MaxDegreeOfParallelism = 8 }, i =>
            results[i] = [.. Drags(people[i / (profiles.Length * kinds.Length)].Value, profiles[i / kinds.Length % profiles.Length], kinds[i % kinds.Length])]);
        Console.WriteLine($"{files.Length} characters. In mm: how much deeper than at the start the limb as drawn sinks into the bodies as drawn, off (a whole arm: by its capsules) / on by the built bones / on by the drawn ones; the same where the box says that it is out, and in how many drags by over 10 mm; the drawn knee's or elbow's largest step in 1 mm, and steps over 20 mm, off / drawn; how far the swing takes the drawn end from where the drag has it, and how far the drag itself takes it from the built one; how far off a drawn bone is told, and a drawn palm by HandContactDrag.Shift; ms to work out how it is drawn, then a touching step's");
        foreach (var some in results.SelectMany(r => r).GroupBy(r => (r.Profile, r.Kind)))
        {
            string Of(Func<Result, float[]> what, Func<IEnumerable<float>, float> how) => string.Join(" / ", Enum.GetValues<Way>().Select(w => $"{how(some.Select(r => what(r)[(int)w])) * 1000,5:F1}"));
            var times = some.SelectMany(r => r.Times).Order().ToArray();
            Console.WriteLine($"  {some.Key.Profile,-27} {some.Key.Kind}  {some.Count(),4} drags, {some.Count(r => r.Refused),4} over 2 cm off | worst {Of(r => r.Deep, v => v.Max())} | mean {Of(r => r.Deep, v => v.Average())} | " +
                $"over 10 mm {string.Join(" / ", Enum.GetValues<Way>().Select(w => $"{some.Count(r => r.Deep[(int)w] > .01f),3}"))} | said out {Of(r => r.Silent, v => v.Max())}, {some.Count(r => r.Silent[1] > .01f)} / {some.Count(r => r.Silent[2] > .01f)} | " +
                $"step {Of(r => r.Step, v => v.Max())}, {some.Sum(r => r.Jumps[0])} / {some.Sum(r => r.Jumps[2])} | end {some.Max(r => r.End) * 1000,4:F1}, {some.Max(r => r.Slides) * 1000,4:F1} | told {some.Max(r => r.Told) * 1000,4:F1}, {some.Max(r => r.Palm) * 1000,4:F1} | " +
                $"{some.Max(r => r.Made):F2} | {(times.Length == 0 ? 0 : times[times.Length / 2]):F2} ms, {(times.Length == 0 ? 0 : times[times.Length * 95 / 100]):F2} of 95 %");
        }
        return files.Length > 0;
    }

    static IEnumerable<Result> Drags(LimbBench.Person who, Profile profile, string kind)
    {
        var rig = who.Rig;
        float tall = who.At("j_kao").Y / 1.5f;
        MotionTransform[][] Named(params string[] names) => [.. who.Poses().Where(p => names.Contains(p.Name)).Select(p => p.Pose)];
        var (starts, ends, moves) = kind switch
        {
            "foot" => (Named("standing", "seated"), new[] { "j_asi_d_l" }, Kicks),
            "hips" => (Named("knees up", "seated"), ["j_asi_d_l", "j_asi_d_r"], Hips),
            _ => ([Hanging(who)], ["j_te_l"], Hands),
        };
        var (hips, anchors, turned) = LimbBench.Hold(who);
        bool hand = kind is "hand" or "arm";
        foreach (var start in starts)
        {
            var seen = profile.On(rig, start);
            var surface = new ContactSurface(who.Body(seen), Matrix4x4.Identity);
            var made = Stopwatch.StartNew();
            var drawn = DrawnPose.For(rig, start, seen);
            float making = (float)made.Elapsed.TotalMilliseconds;
            foreach (string end in ends)
            {
                var (chain, line) = PinSolver.Limb(rig, end);
                var limb = LimbBones.Of(rig, end);
                var names = limb.Select(b => rig.Bones[b].Name).ToHashSet();
                // What the limb grows out of: its own hips, or the shoulder.
                var near = !hand ? who.Hips : rig.Bones.Where((b, i) => !limb.Contains(i) && (i == rig.Bones[chain.Root].Parent || b.Parent == rig.Bones[chain.Root].Parent)).Select(b => b.Name);
                var whole = kind == "arm" ? ArmReachSolver.Chain(rig, end)! : null;
                IEnumerable<int> carried = whole != null ? whole.Touched(true) : kind == "hips" ? turned : chain.Bones;
                var balls = Balls(who, profile, chain, names, hand);
                bool refused = new[] { chain.Root, chain.Mid, chain.End }.Any(b => Vector3.Distance(start[b].Position, seen[b].Position) > .02f);
                var (still, stillFar) = (who.Body(seen, names), who.Body(seen, names.Concat(near)));
                float[] Real(MotionTransform[] pose, bool moved) => LimbBench.Real(chain, balls, pose, moved ? who.Body(pose, names) : still, moved ? who.Body(pose, names.Concat(near)) : stillFar, true);
                var begun = Real(seen, false);
                var contact = kind == "hand" ? HandContactDrag.For(rig, end, ContactArm.Limb(rig, end)!) : null;
                if (drawn != null) contact?.Draw(drawn);
                foreach (var move in moves)
                {
                    var (deep, silent, step, jumps, off, slides, told, palmOff, times) = (new float[3], new float[3], new float[3], new int[3], 0f, 0f, 0f, 0f, new List<double>());
                    LimbClear?[] guards =
                    [
                        null,
                        whole != null ? null : LimbClear.For(rig, end, start, new PosedSurface(surface, rig, start, carried, 1, triangles: true, limb: limb), who.Shape),
                        whole != null ? null : LimbClear.For(rig, end, start, new PosedSurface(surface, rig, start, carried, 1, triangles: true, limb: limb, drawn: drawn), who.Shape),
                    ];
                    ContactArm Whole(IArmObstacle? body)
                    {
                        var arm = ContactArm.Whole(rig, end)!;
                        arm.Obstacle = body;
                        return arm;
                    }
                    ContactArm[] arms = whole == null ? [] :
                        [Whole(null), Whole(new PosedSurface(surface, rig, start, carried, 1, limb: limb)), Whole(new PosedSurface(surface, rig, start, carried, 1, limb: limb, drawn: drawn))];
                    var knees = new Vector3?[3];
                    int steps = (int)(move.Length() * tall * 1000);
                    for (int i = 0; i <= steps; i++)
                    {
                        MotionTransform[] plain;
                        if (kind == "hips") plain = LimbBench.Dragged(who, start, hips, anchors, move * tall * i / steps);
                        else
                        {
                            (var local, plain) = (MotionMath.LocalSpace(rig, start), (MotionTransform[])start.Clone());
                            PinSolver.Reach(rig, local, plain, chain, start[chain.End].Position + move * tall * i / steps, line);
                        }
                        Vector3 foot = default;
                        for (int w = 0; w < 3; w++)
                        {
                            var clock = Stopwatch.StartNew();
                            var pose = whole != null ? arms[w].MoveTo(start, start[chain.End].Position + move * tall * i / steps, 0) : guards[w]?.Apply(plain) ?? plain;
                            if (w == 2 && (whole != null || guards[w]!.Last.Before > LimbClear.Sinks)) times.Add(clock.Elapsed.TotalMilliseconds);
                            if (whole != null) arms[w].Keep();
                            var shown = profile.On(rig, pose);
                            if (w == 0)
                            {
                                foot = shown[chain.End].Position;
                                slides = MathF.Max(slides, Vector3.Distance(foot - pose[chain.End].Position, seen[chain.End].Position - start[chain.End].Position));
                            }
                            if (w == 0 && contact?.Palm is { } palm)
                                palmOff = MathF.Max(palmOff, Vector3.Distance(palm.CentreOf(shown[palm.Hand]), palm.CentreOf(pose[palm.Hand]) + contact.Shift(pose)));
                            if (knees[w] is { } was && Vector3.Distance(was, shown[chain.Mid].Position) is var moved)
                                (step[w], jumps[w]) = (MathF.Max(step[w], moved), jumps[w] + (moved > .02f ? 1 : 0));
                            knees[w] = shown[chain.Mid].Position;
                            if (w == 2)
                            {
                                off = MathF.Max(off, Vector3.Distance(foot, shown[chain.End].Position));
                                var as_ = drawn?.Of(pose) ?? pose;
                                foreach (int b in new[] { chain.Root, chain.Mid, chain.End }) told = MathF.Max(told, Vector3.Distance(shown[b].Position, as_[b].Position));
                            }
                            if (i % (kind == "hips" ? 40 : 20) != 0) continue;
                            float sunk = Real(shown, kind is "hips" or "arm").Zip(begun).Max(d => d.First - d.Second);
                            deep[w] = MathF.Max(deep[w], sunk);
                            if (guards[w]?.Last.After <= 2 * LimbClear.Sinks) silent[w] = MathF.Max(silent[w], sunk);
                        }
                    }
                    yield return new(profile.Name, kind, refused, deep, silent, step, jumps, off, slides, told, palmOff, making, times);
                }
            }
        }
    }

    /// <summary>Standing, the arms at the sides.</summary>
    static MotionTransform[] Hanging(LimbBench.Person who)
    {
        var (local, model) = (MotionMath.LocalSpace(who.Rig, who.Rest), (MotionTransform[])who.Rest.Clone());
        foreach (string hand in new[] { "j_te_l", "j_te_r" })
        {
            var (chain, line) = PinSolver.Limb(who.Rig, hand);
            float reach = Vector3.Distance(model[chain.Root].Position, model[chain.Mid].Position) + Vector3.Distance(model[chain.Mid].Position, model[chain.End].Position);
            PinSolver.Reach(who.Rig, local, model, chain, model[chain.Root].Position + Vector3.Normalize(new(hand == "j_te_l" ? .25f : -.25f, -1, .03f)) * reach * .95f, line);
        }
        return model;
    }

    /// <summary>The balls along a limb as thick as its skin is drawn: at rest by the body's shape, times how much farther from its middle the profile draws the skin, by rays.</summary>
    static (int From, int To, float T, float Radius)[] Balls(LimbBench.Person who, Profile profile, PinChain chain, HashSet<string> names, bool arm)
    {
        var others = who.Skin.Bones.Where(n => !names.Contains(n)).ToHashSet();
        var seen = profile.On(who.Rig, who.Rest);
        var (rest, drawn) = (who.Body(who.Rest, others), who.Body(seen, others));
        float? Thick(BodySurface body, MotionTransform[] pose, int from, int to, float t)
        {
            var along = Vector3.Normalize(pose[to].Position - pose[from].Position);
            var side = Vector3.Normalize(Vector3.Cross(along, MathF.Abs(along.X) < .7f ? Vector3.UnitX : Vector3.UnitZ));
            var hits = Enumerable.Range(0, 24).Select(i => body.Raycast(Vector3.Lerp(pose[from].Position, pose[to].Position, t), Vector3.Transform(side, Quaternion.CreateFromAxisAngle(along, i * MathF.Tau / 24)), .3f)?.Distance).OfType<float>().ToArray();
            return hits.Length < 12 ? null : hits.Average();
        }
        return [.. who.Balls(who.Rig.Bones[chain.End].Name, arm ? BodyArea.UpperArm : BodyArea.Thigh, arm ? BodyArea.Forearm : BodyArea.Shin)
            .Select(b => b with { Radius = b.Radius * (Thick(rest, who.Rest, b.From, b.To, b.T) is { } was && Thick(drawn, seen, b.From, b.To, b.T) is { } now ? now / was : 1) })];
    }
}
