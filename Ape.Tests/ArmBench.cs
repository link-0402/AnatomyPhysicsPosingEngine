using Ape;
using Ape.Fixtures;
using System.Diagnostics;
using System.Numerics;
using System.Text;

// `-- arm <recording> [frame]` and `-- armoutfits <folder> [name]`: the arm solver on spots all over a body, next to
// an exhaustive search, then sliding. `-- armclips <file>`: the joint limits against the game's own clips.
// The data are the game's, so they stay out of the repository.
static class ArmBench
{
    internal const int LeftArm = 1, RightArm = 2;
    const float Reach = .75f; // metres from the shoulder: what lies further off on another body is no question

    /// <summary>
    /// The truth, by brute force: every triangle of the body but the arm's own, the distance to the nearest one
    /// and the winding number for the side. The hole where the arm was is left open, far from any limb tested.
    /// </summary>
    internal sealed class Bare
    {
        readonly (Vector3 A, Vector3 B, Vector3 C)[] faces;

        /// <param name="other">Another body, all of it.</param>
        public Bare(BodyPose pose, int region, BodyPose? other = null)
        {
            var body = pose.Body;
            var own = new bool[body.Positions.Length];
            var at = new Vector3[own.Length];
            Parallel.For(0, own.Length, v =>
            {
                at[v] = pose.Blend(v);
                float most = 0;
                foreach (var w in body.Weights(v)) if (w.Weight > most) (own[v], most) = (body.BoneRegions[w.Bone] == region, w.Weight);
            });
            faces = [.. body.Faces(0).ToArray().Where(t => !(own[t.A] || own[t.B] || own[t.C])).Select(t => (at[t.A], at[t.B], at[t.C]))];
            if (other == null) return;
            var there = new Vector3[other.Body.Positions.Length];
            Parallel.For(0, there.Length, v => there[v] = other.Blend(v));
            faces = [.. faces, .. other.Body.Faces(0).ToArray().Select(t => (there[t.A], there[t.B], there[t.C]))];
        }

        /// <summary>The least gap along a limb, every 5 mm. A distance changes no faster than the point moves, so what
        /// a gap above the press rules out is skipped: a result above it may miss a smaller one that is still above.</summary>
        /// <param name="sure">Only what is inside for certain: at an open edge, as in the mouth of a cuff, the winding number passes
        /// through a half and tells no side.</param>
        public float Gap(in Sweep s, float press, bool sure = false)
        {
            float length = Vector3.Distance(s.A, s.B), taper = 1 + MathF.Abs(s.RadiusA - s.RadiusB) / MathF.Max(length, 1e-4f), least = float.PositiveInfinity;
            for (float x = 0; ;)
            {
                float t = length > 0 ? x / length : 0;
                float gap = Signed(Vector3.Lerp(s.A, s.B, t), sure ? .6f : .5f) - float.Lerp(s.RadiusA, s.RadiusB, t);
                least = MathF.Min(least, gap);
                if (x >= length) return least;
                x = MathF.Min(length, x + MathF.Max(.005f, (gap + press) / taper));
            }
        }

        public float Signed(Vector3 p, float full = .5f)
        {
            double wind = 0;
            float near = float.PositiveInfinity;
            foreach (var (fa, fb, fc) in faces)
            {
                Vector3 a = fa - p, b = fb - p, c = fc - p;
                float la = a.Length(), lb = b.Length(), lc = c.Length();
                wind += Math.Atan2(Vector3.Dot(a, Vector3.Cross(b, c)), la * lb * lc + Vector3.Dot(a, b) * lc + Vector3.Dot(b, c) * la + Vector3.Dot(c, a) * lb);
                float reach = MathF.Max(Vector3.Distance(fa, fb), Vector3.Distance(fa, fc));
                if (la - reach < near) near = MathF.Min(near, Distance(a, b, c));
            }
            return wind > Math.Tau * full ? -near : near;
        }

        // From the origin to a triangle.
        static float Distance(Vector3 a, Vector3 b, Vector3 c)
        {
            Vector3 ab = b - a, ac = c - a;
            var n = Vector3.Cross(ab, ac);
            float area = n.LengthSquared();
            if (area > 1e-20f)
            {
                float v = Vector3.Dot(Vector3.Cross(-a, ac), n) / area, w = Vector3.Dot(Vector3.Cross(ab, -a), n) / area;
                if (v >= 0 && w >= 0 && v + w <= 1) return MathF.Abs(Vector3.Dot(a, n)) / MathF.Sqrt(area);
            }
            return MathF.Sqrt(MathF.Min(Edge(a, b), MathF.Min(Edge(b, c), Edge(c, a))));
            static float Edge(Vector3 a, Vector3 b)
            {
                var ab = b - a;
                float l = ab.LengthSquared();
                return (a + ab * (l > 0 ? Math.Clamp(-Vector3.Dot(a, ab) / l, 0, 1) : 0)).LengthSquared();
            }
        }
    }

    /// <summary>One body in one pose, as one arm meets it.</summary>
    internal sealed class Scene
    {
        public required string Name;
        public required BodyPose Pose;
        public BodyPose? Touched; // whose skin it is, when that is somebody else
        public required ArmRig Rig;
        public required ArmFrame Frame;
        public required PointSurface Points;
        public required Bare Truth;
        public required Part[] Own;
        public required Vector3[] At, Way; // the skin a hand could touch, and nothing under it
        readonly Dictionary<(int, int, int), List<int>> cells = [];
        const float Cell = .03f;

        public void Index()
        {
            for (int i = 0; i < At.Length; i++)
            {
                var k = Key(At[i]);
                if (!cells.TryGetValue(k, out var l)) cells[k] = l = [];
                l.Add(i);
            }
        }

        static (int, int, int) Key(Vector3 p) => ((int)MathF.Floor(p.X / Cell), (int)MathF.Floor(p.Y / Cell), (int)MathF.Floor(p.Z / Cell));

        /// <summary>The smoothed skin near a point: its middle and the way it faces, over about sigma.</summary>
        public (Vector3 Middle, Vector3 Way, float Weight) Skin(Vector3 p, float sigma, Vector3 facing)
        {
            var (x, y, z) = Key(p);
            int r = (int)MathF.Ceiling(2.5f * sigma / Cell);
            Vector3 at = default, way = default;
            float sum = 0;
            for (int i = -r; i <= r; i++)
                for (int j = -r; j <= r; j++)
                    for (int k = -r; k <= r; k++)
                        if (cells.TryGetValue((x + i, y + j, z + k), out var l))
                            foreach (int v in l)
                            {
                                float d = Vector3.DistanceSquared(At[v], p), side = Vector3.Dot(Way[v], facing);
                                if (d > 6.25f * sigma * sigma || side < .2f) continue;
                                float w = MathF.Exp(-d / (2 * sigma * sigma));
                                at += At[v] * w;
                                way += Way[v] * w;
                                sum += w;
                            }
            return sum > 0 && way.LengthSquared() > 1e-8f ? (at / sum, Vector3.Normalize(way), sum) : (p, facing, 0);
        }

        /// <summary>The spot on the smoothed skin nearest to a point, and the way a palm lies there.</summary>
        public ArmAsk Spot(Vector3 p, Vector3 facing)
        {
            for (int i = 0; i < 3; i++)
            {
                var (middle, way, weight) = Skin(p, .008f, facing);
                if (weight == 0) break;
                p -= way * Vector3.Dot(p - middle, way);
                facing = way;
            }
            return new(p, Skin(p, .02f, facing).Way);
        }
    }

    /// <param name="touched">The actor whose skin the hand goes on, when it is not the arm's own.</param>
    internal static Scene Make(string name, BodySnapshot snap, BodyData data, bool left, int? touched = null, float reach = Reach)
    {
        var pose = snap.Bodies.ToArray().First(b => b.Body == data);
        var other = touched is { } actor ? snap.Bodies.ToArray().First(b => b.Actor == actor) : null;
        int region = left ? LeftArm : RightArm;
        Part[] own = [new(pose.Actor, 0, region)];
        var points = new PointSurface(snap);
        points.Rebind(own);
        var rig = new ArmRig(data, left);
        var (at, way) = other == null ? RealPoints.Skin(pose, data, region) : RealPoints.Skin(other, other.Body);
        var frame = rig.Read(pose.Model, pose.ModelToWorld);
        // Skin under clothes is inside the body. Only what lies open can be touched.
        var open = Enumerable.Range(0, at.Length).AsParallel().AsOrdered()
            .Where(i => way[i].LengthSquared() > .5f && (other == null || Vector3.Distance(at[i], frame.ToWorld(default)) < reach) && points.Query(Sweep.Ball(at[i] + way[i] * .008f), own).Gap > .004f).ToArray();
        var scene = new Scene
        {
            Name = name, Pose = pose, Touched = other, Rig = rig, Frame = frame, Points = points,
            Truth = new Bare(pose, region, other), Own = own, At = [.. open.Select(i => at[i])], Way = [.. open.Select(i => way[i])]
        };
        scene.Index();
        return scene;
    }

    /// <summary>The recorded body with its skin, as one piece.</summary>
    internal static (FixtureBody Holder, BodyData Data) Holder(Fixture f)
    {
        var holder = f.Bodies.First(b => b.Skin != null);
        var regions = RealBody.Regions(holder.Bones);
        var byName = new Dictionary<string, int>();
        for (int b = 0; b < holder.Bones.Count; b++) byName.TryAdd(holder.Bones[b].Name, regions[b]);
        return (holder, holder.ToBodyData(n => byName.GetValueOrDefault(n)).Joined());
    }

    internal static Scene Recorded(Fixture f, int frame, bool left)
    {
        var (holder, data) = Holder(f);
        var origin = f.Record(frame, holder.Gen)!.Root("in").T;
        return Make($"recording, frame {frame}", f.Snapshot(frame, "in", b => b == holder ? data : b.ToBodyData(), origin), data, left);
    }

    /// <summary>Spots all over the open skin, evenly spread.</summary>
    internal static ArmAsk[] Spots(Scene s, float apart)
    {
        var spots = new List<int>();
        foreach (int v in Enumerable.Range(0, s.At.Length).OrderBy(v => (uint)(v * 2654435761L)))
            if (spots.TrueForAll(o => Vector3.DistanceSquared(s.At[o], s.At[v]) > apart * apart)) spots.Add(v);
        return [.. spots.Select(v => s.Spot(s.At[v], s.Way[v]))];
    }

    internal static string Place(Scene s, in ArmAsk ask)
    {
        var body = s.Touched ?? s.Pose;
        Matrix4x4.Invert(body.ModelToWorld, out var back);
        var p = Vector3.Transform(ask.Spot, back);
        var n = Vector3.TransformNormal(ask.Outward, back) * body.RootScale.X;
        float height = Bone("j_kao").Y / 1.363f;
        string side = p.X * s.Rig.Out < -.03f ? "far" : p.X * s.Rig.Out > .03f ? "own" : "mid";
        string way = n.Z > .5f ? "front" : n.Z < -.5f ? "back" : "side";
        float y = p.Y / height;
        if (y > 1.33f) return "head, neck";
        if (y < .55f) return "lower leg";
        // The other arm hangs beside the body.
        foreach (string bone in new[] { "j_ude_a", "j_ude_b", "j_te" })
            if (Vector3.Distance(p, Bone(bone + (s.Rig.Left ? "_r" : "_l"))) < .09f) return "other arm";
        return $"{(y > 1.12f ? "chest" : y > .95f ? "waist" : y > .78f ? "hip" : "thigh")} {way} {side}";

        Vector3 Bone(string name)
        {
            for (int b = 0; b < body.Body.Bones.Length; b++)
                if (body.Body.Bones[b].Name == name) return body.Model[b].Translation;
            return default;
        }
    }

    /// <summary>Every limb of a pose with how deep it may be: the arm's three may press in more than they do where it is clear, the hand's not.</summary>
    internal static IEnumerable<(Sweep Sweep, float Press, string Name)> Limbs(Scene s, ArmPose p) => Limbs(s, p, s.Frame);

    /// <param name="soft">What a hand at rest may press in more.</param>
    internal static IEnumerable<(Sweep Sweep, float Press, string Name)> Limbs(Scene s, ArmPose p, ArmFrame frame, float soft = 0)
    {
        yield return (p.UpperSweep(s.Rig, frame), ArmSolver.Buried, "upper arm");
        yield return (p.ForeSweep(s.Rig, frame), ArmSolver.Buried, "forearm");
        yield return (p.WristSweep(s.Rig, frame), ArmSolver.Buried, "wrist");
        int n = 0;
        foreach (var sweep in HandSweeps(s, p.WristAt, p.Hand, p.Grip, frame)) yield return (sweep, (n++ < ArmRig.PalmLimbs ? ArmSolver.PalmPress : ArmSolver.HandPress) + soft, "hand");
    }

    /// <summary>The palm, then each finger's two parts.</summary>
    internal static IEnumerable<Sweep> HandSweeps(Scene s, Vector3 wrist, Quaternion hand, Grip grip) => HandSweeps(s, wrist, hand, grip, s.Frame);

    internal static IEnumerable<Sweep> HandSweeps(Scene s, Vector3 wrist, Quaternion hand, Grip grip, ArmFrame frame)
    {
        for (int i = 0; i < ArmRig.PalmLimbs; i++) yield return ArmPose.PalmSweep(s.Rig, frame, i, wrist, hand);
        for (int i = 0; i < ArmRig.Fingers * 2; i++) yield return ArmPose.FingerSweep(s.Rig, frame, i / 2, i % 2, grip[i / 2], wrist, hand);
    }

    // The most room a flat palm has with each finger bent back as far as suits it best.
    static float FlatRoom(Scene s, Vector3 wrist, Quaternion hand)
    {
        float room = float.PositiveInfinity;
        for (int i = 0; i < ArmRig.PalmLimbs && room > 0; i++) room = MathF.Min(room, Room(s, ArmPose.PalmSweep(s.Rig, s.Frame, i, wrist, hand), ArmSolver.PalmPress));
        for (int i = 0; i < ArmRig.Fingers && room > 0; i++)
        {
            float best = float.NegativeInfinity;
            foreach (float back in new[] { 0f, 12, 24 })
                best = MathF.Max(best, MathF.Min(Room(s, ArmPose.FingerSweep(s.Rig, s.Frame, i, 0, new(-back, 0), wrist, hand), ArmSolver.HandPress),
                    Room(s, ArmPose.FingerSweep(s.Rig, s.Frame, i, 1, new(-back, 0), wrist, hand), ArmSolver.HandPress)));
            room = MathF.Min(room, best);
        }
        return room;
    }

    // Can this spot be held at all? A far finer grid than the solver's, the same bounds, its own body test. Gives
    // the most room any arm has. The hand and the wrist lie on the skin: theirs only has to be there.
    static readonly string[] stages = ["the hand itself", "the arm's length", "the joints", "the forearm in the body", "the upper arm in the body", "nothing"];

    /// <summary>Stage: the furthest any candidate came. Least: the arm closest to its joints' limits.</summary>
    internal record struct Truth(float Room, ArmPose Best, int Stage, ArmStrain Least, ArmAngles LeastAt);

    // The game's own arms under the same test: what an arm nobody minds looks like.
    internal static void Animated(Scene s, string name)
    {
        var rig = s.Rig;
        var model = s.Pose.Model;
        var back = Quaternion.Conjugate(s.Frame.Turn) * ArmRig.Turn(s.Pose.ModelToWorld);
        var (upper, fore, hand) = (back * ArmRig.Turn(model[rig.Upper]), back * ArmRig.Turn(model[rig.Fore]), back * ArmRig.Turn(model[rig.Hand]));
        Vector3 At(int bone) => s.Frame.ToBody(Vector3.Transform(s.Pose.Model[bone].Translation, s.Pose.ModelToWorld));
        var a = ArmPose.Read(rig, upper, fore, hand);
        var u = ArmPose.Place(rig.UpperLimb, s.Frame, At(rig.Upper), upper, s.Frame.AlongUpper, s.Frame.ThickUpper);
        var f = ArmPose.Place(rig.ForeLimb, s.Frame, At(rig.Fore), fore, s.Frame.AlongFore, s.Frame.ThickFore);
        string Parts(Sweep w) => string.Join(" ", Enumerable.Range(0, 5).Select(i => $"{s.Points.Query(Sweep.Ball(Vector3.Lerp(w.A, w.B, i / 4f), float.Lerp(w.RadiusA, w.RadiusB, i / 4f)), s.Own, 1).Gap * 1000:F0}"));
        Console.WriteLine($"  {name}: upper arm gaps {Parts(u)}, forearm {Parts(f)} mm; {a}; keep {ArmLimits.Keep(a)}");
    }

    internal static Truth Exhaustive(Scene s, in ArmAsk ask, Vector3 fingers, float most)
    {
        var rig = s.Rig;
        var back = Quaternion.Conjugate(s.Frame.Turn);
        var outward = Vector3.Transform(ask.Outward, back);
        var way = Vector3.Transform(fingers, back);
        way = Vector3.Normalize(way - outward * Vector3.Dot(way, outward));
        var seat = new Seat(s.Frame.ToBody(ask.Spot), outward, way);
        var found = new Truth(float.NegativeInfinity, default, 0, new(99, 99, 99), default);
        for (float turn = -most; turn <= most && turn < 180; turn += 7.5f)
            foreach (float lift in new[] { 0, .005f, .01f, .015f, .02f })
            {
                var setting = new ArmSetting(turn, 0, 0, 0, lift);
                var t = ArmPose.HandTurn(rig, seat, setting);
                if (FlatRoom(s, ArmPose.WristOf(rig, s.Frame, seat, setting, t), t) < 0) continue;
                found.Stage = Math.Max(found.Stage, 1);
                for (float raise = -10; raise <= 10; raise += 5)
                    for (float forward = -10; forward <= 10; forward += 5)
                        for (float swing = -125; swing <= 125; swing += 5)
                        {
                            var pose = ArmPose.Build(rig, s.Frame, seat, new(turn, swing, raise, forward, lift));
                            if (!pose.Reaches) continue;
                            found.Stage = Math.Max(found.Stage, 2);
                            var strain = ArmLimits.Take(pose.Angles);
                            if (strain.Most < found.Least.Most) (found.Least, found.LeastAt) = (strain, pose.Angles);
                            if (!(strain.Most <= 1)) continue;
                            found.Stage = Math.Max(found.Stage, 3);
                            float room = Room(s, pose.ForeSweep(rig, s.Frame), ArmSolver.ForePress), wrist = Room(s, pose.WristSweep(rig, s.Frame), ArmSolver.WristPress);
                            if (wrist < 0) room = MathF.Min(room, wrist);
                            if (room >= 0) found.Stage = Math.Max(found.Stage, 4);
                            if (room <= found.Room) continue;
                            room = MathF.Min(room, Room(s, pose.UpperSweep(rig, s.Frame), ArmSolver.UpperPress));
                            if (room >= 0) found.Stage = 5;
                            if (room > found.Room) (found.Room, found.Best) = (room, pose);
                            if (room > .012f) return found;
                        }
                break; // a higher palm only helps when this one had no room
            }
        return found;
    }

    internal static float Room(Scene s, in Sweep sweep, float press)
    {
        var c = s.Points.Query(sweep, s.Own, press);
        float room = c.Gap - c.Error + press;
        return float.IsNaN(room) ? float.NegativeInfinity : room;
    }

    internal static (ArmSolver Solver, ArmState State, int Calls) Find(Scene s, in ArmAsk ask)
    {
        var solver = new ArmSolver(s.Rig);
        for (int call = 1; ; call++)
        {
            var state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
            if (state != ArmState.Searching || call > 3000) return (solver, state, call);
        }
    }

    // Over a whole run: one arm of one body has too few spots for a share of three in a hundred. It is only told then.
    static int couldAll, missedAll;

    internal static bool Missed(bool judged)
    {
        bool ok = !judged || missedAll <= couldAll * .03f;
        Console.WriteLine($"{(!judged ? "    " : ok ? "ok  " : "FAIL")} over all of them the solver missed {missedAll} of {couldAll} that the exhaustive search holds with 5 mm room ({100f * missedAll / Math.Max(1, couldAll):F1} %)");
        return ok;
    }

    internal static bool Coverage(Scene s, float apart, bool detail)
    {
        bool ok = true;
        var clock = Stopwatch.StartNew();
        var spots = Spots(s, apart);
        var places = spots.Select(a => Place(s, a)).ToArray();
        var r = s.Rig;
        Console.WriteLine($"{s.Name}, {(r.Left ? "left" : "right")} arm {s.Frame.Upper * 100:F1} + {s.Frame.Fore * 100:F1} cm, limbs " +
            $"{r.UpperLimb.RadiusA * 1000:F0}/{r.UpperLimb.RadiusB * 1000:F0}, {r.ForeLimb.RadiusA * 1000:F0}/{r.ForeLimb.RadiusB * 1000:F0} mm, palm {r.HandLimbs[0].RadiusA * 1000:F0} mm; {spots.Length} spots {apart * 100:F0} cm apart");
        // Any turn of the hand, then four given ways with the hand held to 60 degrees of them.
        var found = new (ArmState State, ArmPose Pose, int Calls)[spots.Length];
        var truth = new Truth[spots.Length];
        Parallel.For(0, spots.Length, i =>
        {
            var (solver, state, calls) = Find(s, spots[i]);
            found[i] = (state, solver.Pose, calls);
            truth[i] = Exhaustive(s, spots[i], Square(spots[i].Outward), 180);
        });
        double any = clock.Elapsed.TotalSeconds;
        int held = found.Count(f => f.State == ArmState.Held), could = truth.Count(t => t.Room >= .005f);
        int extra = Enumerable.Range(0, spots.Length).Count(i => truth[i].Room < .003f && found[i].State == ArmState.Held);
        var misses = Enumerable.Range(0, spots.Length).Where(i => truth[i].Room >= .005f && found[i].State != ArmState.Held).ToArray();
        int missed = misses.Length;
        (couldAll, missedAll) = (couldAll + could, missedAll + missed);
        Say(missed <= could * .1f, $"any hand turn: held {held} of {spots.Length} ({100f * held / spots.Length:F0} %), exhaustive {could} with 5 mm room; " +
            $"missed {missed}, held though the exhaustive grid has no 3 mm {extra}; calls to find p50 {Pick(found.Where(f => f.State == ArmState.Held).Select(f => (float)f.Calls), .5f)}, " +
            $"to refuse p50 {Pick(found.Where(f => f.State == ArmState.Refused).Select(f => (float)f.Calls), .5f)} max {found.Max(f => f.Calls)}");
        foreach (int i in misses)
            Console.WriteLine($"       missed: {places[i]}, room {truth[i].Room * 1000:F0} mm, {truth[i].Best.Setting}, take {ArmLimits.Take(truth[i].Best.Angles).Most:F2}");
        Console.WriteLine("       stopped by: " + string.Join(", ", truth.Select(t => t.Stage).GroupBy(x => x).OrderBy(g => g.Key).Select(g => $"{stages[g.Key]} {g.Count()}")));
        var tight = Enumerable.Range(0, spots.Length).Where(i => truth[i].Stage == 2).ToArray();
        Console.WriteLine($"       of {tight.Length} stopped by the joints, within 1.1 of the limit {tight.Count(i => truth[i].Least.Most < 1.1f)}, 1.3 {tight.Count(i => truth[i].Least.Most < 1.3f)}, 2 {tight.Count(i => truth[i].Least.Most < 2)}");
        if (detail)
            foreach (int i in tight.OrderBy(i => places[i]))
            {
                var a = truth[i].LeastAt;
                Console.WriteLine($"    {places[i],-18} up {a.Height:F0} around {a.Around:F0} roll {a.Roll:F0}, elbow {a.Bend:F0}, hand roll {a.HandRoll:F0} flex {a.Flex:F0} side {a.Side:F0}: shoulder {truth[i].Least.Shoulder:F2} elbow {truth[i].Least.Elbow:F2} wrist {truth[i].Least.Wrist:F2}");
            }
        int gHeld = 0, gCould = 0, gMissed = 0;
        var given = new (ArmState State, ArmPose Pose)[spots.Length * 4];
        Parallel.For(0, spots.Length * 4, k =>
        {
            var ask = spots[k / 4];
            var way = Vector3.Transform(Square(ask.Outward), Quaternion.CreateFromAxisAngle(ask.Outward, k % 4 * MathF.PI / 2));
            var (solver, state, _) = Find(s, ask with { Fingers = way });
            given[k] = (state, solver.Pose);
            // The same grid as for any turn, a part of it: where that found nothing there is nothing.
            var best = truth[k / 4].Room < 0 ? truth[k / 4] : Exhaustive(s, ask, way, 60);
            float most = best.Room;
            if (state == ArmState.Held) Interlocked.Increment(ref gHeld);
            if (most < .005f) return;
            Interlocked.Increment(ref gCould);
            if (state == ArmState.Held) return;
            Interlocked.Increment(ref gMissed);
            lock (places) Console.WriteLine($"       missed: {places[k / 4]}, given way {k % 4}, room {most * 1000:F0} mm, {best.Best.Setting}, take {ArmLimits.Take(best.Best.Angles).Most:F2}");
        });
        (couldAll, missedAll) = (couldAll + gCould, missedAll + gMissed);
        Say(gMissed <= gCould * .1f, $"hand within 60 degrees of a given way: held {gHeld} of {spots.Length * 4} ({25f * gHeld / spots.Length:F0} %), exhaustive {gCould}, missed {gMissed}");
        double ways = clock.Elapsed.TotalSeconds;
        // What was asked for: joints inside take, the hand within its 60 degrees.
        float strained = 0, turned = 0;
        for (int i = 0; i < spots.Length; i++)
            if (found[i].State == ArmState.Held) strained = MathF.Max(strained, ArmLimits.Enter(found[i].Pose.Angles).Most);
        for (int k = 0; k < given.Length; k++)
        {
            if (given[k].State != ArmState.Held) continue;
            var n = spots[k / 4].Outward;
            var way = Vector3.Transform(Square(n), Quaternion.CreateFromAxisAngle(n, k % 4 * MathF.PI / 2));
            // The palm's way, which is what turns: the bones slope against it, and a rocked hand swings them aside.
            var lies = Vector3.Transform(Vector3.Transform(Vector3.UnitX, Quaternion.Inverse(s.Rig.PalmTurn)), s.Frame.Turn * given[k].Pose.Hand);
            strained = MathF.Max(strained, ArmLimits.Enter(given[k].Pose.Angles).Most);
            turned = MathF.Max(turned, MathF.Abs(MathF.Atan2(Vector3.Dot(n, Vector3.Cross(way, lies)), Vector3.Dot(way, lies))) / ArmRig.Degree);
        }
        Say(strained <= 1.0001f && turned < 60.5f, $"joints of the arms found at most {strained:F2} of what one may begin with, hands at most {turned:F1} degrees off the given way");
        // The mesh itself on every limb of every held pose.
        ArmPose[] all = [.. found.Where(f => f.State == ArmState.Held).Select(f => f.Pose), .. given.Where(f => f.State == ArmState.Held).Select(f => f.Pose)];
        var (inside, worst) = Meshed(s, all);
        Say(worst > -.002f, $"the mesh against every limb of {all.Length} arms held: {inside} press in further than allowed, by at most {-worst * 1000:F1} mm");
        double mesh = clock.Elapsed.TotalSeconds;
        ok &= Flesh(s, [.. Enumerable.Range(0, spots.Length).Where(i => found[i].State == ArmState.Held).Select(i => (found[i].Pose, spots[i]))]);
        if (detail)
            foreach (var g in Enumerable.Range(0, spots.Length).GroupBy(i => places[i]).OrderBy(g => g.Key))
                Console.WriteLine($"    {g.Key,-18}{g.Count(i => found[i].State == ArmState.Held),4} of {g.Count(),3}   exhaustive {g.Count(i => truth[i].Room >= .005f),3}   stopped by {string.Join(", ", g.GroupBy(i => truth[i].Stage).OrderByDescending(x => x.Count()).Select(x => $"{stages[x.Key]} {x.Count()}"))}");
        Console.WriteLine($"  {clock.Elapsed.TotalSeconds:F0} s: any turn {any:F1}, given ways {ways - any:F1}, mesh {mesh - ways:F1}, skinned arm {clock.Elapsed.TotalSeconds - mesh:F1}");
        return ok;

        void Say(bool good, string text)
        {
            ok &= good;
            Console.WriteLine($"  {(good ? "ok  " : "FAIL")} {text}");
        }
    }

    /// <summary>How many limbs of these arms press into the mesh further than allowed, and by how much at most.</summary>
    static (int Inside, float Worst) Meshed(Scene s, ArmPose[] poses)
    {
        int inside = 0;
        float worst = 0;
        Parallel.For(0, poses.Length, i =>
        {
            foreach (var (sweep, press, _) in Limbs(s, poses[i]))
            {
                float past = s.Truth.Gap(sweep, press) + press;
                if (past >= 0) continue;
                if (past < -.001f && s.Truth.Gap(sweep, press, true) + press is >= 0 and var other)
                {
                    Console.WriteLine($"       at an open edge a limb is {-past * 1000:F1} mm in or has {other * 1000:F1} mm of room, whichever side it is on");
                    continue;
                }
                lock (poses)
                {
                    inside++;
                    worst = MathF.Min(worst, past);
                }
            }
        });
        return (inside, worst);
    }

    // The real arm, skinned with the bones as written: its joints must be where the solver tested them and its
    // palm on the spot. How deep it goes is only told: flesh is not a limb.
    static bool Flesh(Scene s, (ArmPose Pose, ArmAsk Ask)[] poses)
    {
        var body = s.Pose.Body;
        var arm = Enumerable.Range(0, body.Positions.Length).Where(v =>
        {
            int main = 0;
            float most = 0;
            foreach (var w in body.Weights(v)) if (w.Weight > most) (main, most) = (w.Bone, w.Weight);
            return s.Rig.Carrier[main] >= 0 && s.Rig.Carrier[main] != s.Rig.Collar;
        }).ToArray();
        var armDepth = new List<float>();
        var handDepth = new List<float>();
        var palm = new List<float>();
        float apart = 0;
        if (poses.Length == 0) return true;
        // A recorded body may lack the hands: another model covers them.
        var hands = arm.Where(v =>
        {
            foreach (var w in body.Weights(v)) if (w.Weight > .5f && s.Rig.Carrier[w.Bone] == s.Rig.Hand) return true;
            return false;
        }).ToArray();
        Parallel.For(0, Math.Min(poses.Length, 48), k =>
        {
            var (pose, ask) = poses[k * poses.Length / Math.Min(poses.Length, 48)];
            var model = s.Pose.Model.ToArray();
            pose.Write(s.Rig, s.Frame, model, s.Pose.ModelToWorld);
            var bent = new BodyPose(0, body, model, s.Pose.RootScale, Root(s.Pose));
            if (!bent.IsComplete) throw new InvalidOperationException("The written pose is not a pose.");
            float deepArm = 0, deepHand = 0;
            var (shoulder, elbow, wrist) = pose.Joints(s.Frame);
            for (int i = 0; i < 250; i++)
            {
                int v = arm[(int)((long)i * arm.Length / 250)];
                var p = bent.Blend(v);
                // The flesh of the shoulder belongs to both.
                if (Vector3.Distance(p, shoulder) < s.Frame.Upper * .45f) continue;
                float gap = s.Truth.Signed(p);
                if (Vector3.Dot(p - wrist, wrist - elbow) > 0) deepHand = MathF.Min(deepHand, gap);
                else deepArm = MathF.Min(deepArm, gap);
            }
            // From the lifted spot to the nearest skin of the hand.
            var lifted = ask.Spot + ask.Outward * pose.Setting.Lift;
            float off = hands.Length == 0 ? 0 : hands.Min(v => Vector3.Distance(bent.Blend(v), lifted));
            float At(int bone, Vector3 joint) => Vector3.Distance(Vector3.Transform(bent.Model[bone].Translation, bent.ModelToWorld), joint);
            float joints = MathF.Max(At(s.Rig.Upper, shoulder), MathF.Max(At(s.Rig.Fore, elbow), At(s.Rig.Hand, wrist)));
            lock (armDepth)
            {
                palm.Add(off * 1000);
                apart = MathF.Max(apart, joints * 1000);
                armDepth.Add(-deepArm * 1000);
                handDepth.Add(-deepHand * 1000);
            }
        });
        Console.WriteLine($"       the skinned arm's deepest spot over {armDepth.Count} poses: arm p50 {Pick(armDepth, .5f):F1} p90 {Pick(armDepth, .9f):F1} max {Pick(armDepth, 1):F1} mm, " +
            $"hand p50 {Pick(handDepth, .5f):F1} p90 {Pick(handDepth, .9f):F1} max {Pick(handDepth, 1):F1} mm");
        bool ok = Pick(palm, 1) < 15 && apart < .1f;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} the written joints are at most {apart:F2} mm from the tested ones; " + (hands.Length == 0 ? "this body has no skin on its hands"
            : $"the skinned palm's nearest vertex is p50 {Pick(palm, .5f):F1} max {Pick(palm, 1):F1} mm from the spot"));
        return ok;
    }

    static Matrix4x4 Root(BodyPose p) =>
        Matrix4x4.CreateFromQuaternion(ArmRig.Turn(p.ModelToWorld)) * Matrix4x4.CreateTranslation(p.ModelToWorld.Translation);

    internal static Vector3 Square(Vector3 n)
    {
        var any = MathF.Abs(n.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ;
        return Vector3.Normalize(any - n * Vector3.Dot(any, n));
    }

    internal static float Pick(IEnumerable<float> values, float share)
    {
        var v = values.Order().ToArray();
        return v.Length == 0 ? 0 : v[(int)((v.Length - 1) * share)];
    }

    // The way the fingers point, in the common space.
    static Vector3 Pointing(Scene s, in ArmPose p) => Vector3.Transform(Vector3.Transform(
        Vector3.Normalize(s.Rig.PalmPoint - s.Rig.PalmSide * Vector3.Dot(s.Rig.PalmPoint, s.Rig.PalmSide)), p.Hand), s.Frame.Turn);

    /// <summary>After letting go: is there an arm within a step of the last one after all? A dense look around it.</summary>
    internal static bool Beside(Scene s, in ArmAsk ask, in ArmPose last, Vector3 fingers)
    {
        var back = Quaternion.Conjugate(s.Frame.Turn);
        var seat = new Seat(s.Frame.ToBody(ask.Spot), Vector3.Transform(ask.Outward, back), fingers);
        var from = last.Setting;
        for (float turn = -14; turn <= 14; turn += 3.5f)
            for (float lift = 0; lift <= .0201f; lift += .0025f)
                {
                    var hand = last.Setting with { Turn = from.Turn + turn, Lift = lift };
                    var t = ArmPose.HandTurn(s.Rig, seat, hand);
                    if (FlatRoom(s, ArmPose.WristOf(s.Rig, s.Frame, seat, hand, t), t) < 0) continue;
                    for (float swing = -14; swing <= 14; swing += 3.5f)
                        for (float raise = -4; raise <= 4; raise += 4)
                            for (float forward = -4; forward <= 4; forward += 4)
                            {
                                var p = ArmPose.Build(s.Rig, s.Frame, seat, hand with { Swing = from.Swing + swing,
                                    Raise = Math.Clamp(from.Raise + raise, -ArmSolver.CollarMost, ArmSolver.CollarMost), Forward = Math.Clamp(from.Forward + forward, -ArmSolver.CollarMost, ArmSolver.CollarMost) });
                                if (ArmSolver.Near(last, p) && ArmLimits.Keep(p.Angles).Most <= 1 && Room(s, p.ForeSweep(s.Rig, s.Frame), ArmSolver.Buried) >= 0 &&
                                    Room(s, p.WristSweep(s.Rig, s.Frame), ArmSolver.Buried) >= 0 && Room(s, p.UpperSweep(s.Rig, s.Frame), ArmSolver.Buried) >= 0) return true;
                            }
                }
        return false;
    }

    /// <summary>Moves of more than 2 mm in a frame that are taken back within 15.</summary>
    internal static int Flickers(List<Vector3> at)
    {
        int count = 0;
        for (int i = 1; i < at.Count; i++)
        {
            var move = at[i] - at[i - 1];
            if (!(move.Length() >= .002f)) continue;
            for (int j = i + 1; j < Math.Min(at.Count, i + 16); j++)
            {
                var other = at[j] - at[j - 1];
                if (!(other.Length() >= .002f) || Vector3.Dot(move, other) >= 0) continue;
                count++;
                break;
            }
        }
        return count;
    }

    /// <summary>Holds while the spot sways gently: the arm must not flicker, pop or let go.</summary>
    internal static bool Sways(Scene s, int count, float by)
    {
        var spots = Spots(s, .06f).Where(a => Find(s, a).State == ArmState.Held).Take(count).ToArray();
        int flickers = 0, places = 0, pops = 0, lost = 0, faults = 0, frames = 0, twitches = 0, restless = 0;
        string worst = "";
        float most = 0;
        Parallel.For(0, spots.Length, n =>
        {
            var spot = spots[n];
            var (solver, _, _) = Find(s, spot);
            // Settled first: what it does on the way to comfort is no flicker.
            for (int i = 0; i < 300; i++) solver.Update(s.Frame, spot, s.Points, s.Own, 1 / 60f);
            List<Vector3> elbow = [], tips = [];
            int gone = 0, jumped = 0, avoidable = 0, twitch = 0;
            float far = 0;
            var grip = solver.Pose.Grip;
            Span<int> opened = stackalloc int[ArmRig.Fingers];
            opened.Fill(-100);
            var way = Vector3.Normalize(Square(spot.Outward) + spot.Outward * (n % 3 - 1));
            for (int i = 0; i < 960; i++)
            {
                var ask = spot with { Spot = spot.Spot + way * by * MathF.Sin(i * MathF.Tau / 240) };
                if (solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f) != ArmState.Held)
                {
                    gone++;
                    if (Beside(s, ask, solver.Pose, solver.Fingers)) avoidable++;
                    // No arm here: what comes after is a new hold, not a move of this one.
                    elbow.Add(new(float.NaN));
                    tips.Add(new(float.NaN));
                    // As a caller does: let go and look again.
                    solver.Release();
                    ArmState state;
                    do state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
                    while (state == ArmState.Searching);
                    if (state != ArmState.Held) break;
                    continue;
                }
                // A finger that snaps open and closes again.
                for (int f = 0; f < ArmRig.Fingers; f++)
                {
                    float bent = solver.Pose.Grip[f].X + solver.Pose.Grip[f].Y - grip[f].X - grip[f].Y;
                    if (bent < -2) opened[f] = i;
                    else if (bent > .2f && i - opened[f] < 15) (twitch, opened[f]) = (twitch + 1, -100);
                }
                grip = solver.Pose.Grip;
                var (_, e, w) = solver.Pose.Joints(s.Frame);
                elbow.Add(e);
                tips.Add(w + Pointing(s, solver.Pose) * .17f);
                if (i == 0) continue;
                float moved = MathF.Max(Vector3.Distance(elbow[i], elbow[i - 1]), Vector3.Distance(tips[i], tips[i - 1]));
                if (moved > .005f) jumped++;
                far = MathF.Max(far, moved);
            }
            int flicker = Flickers(elbow) + Flickers(tips);
            lock (spots)
            {
                (flickers, pops, lost, faults, frames) = (flickers + flicker, pops + jumped, lost + gone, faults + avoidable, frames + elbow.Count);
                twitches += twitch;
                if (twitch > 4) restless++; // more than once a breath
                if (flicker + avoidable > 0) places++;
                if (far > most) (most, worst) = (far, Place(s, spot));
            }
        });
        // Nearly every spot has to be calm. A few lie where the arm has to give way on every breath.
        bool ok = places <= MathF.Ceiling(spots.Length * .125f) && pops <= frames * .002f && restless <= MathF.Ceiling(spots.Length * .125f);
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {spots.Length} spots swaying {by * 1000:F1} mm for 16 s: {places} spots not calm, {flickers} moves there and back, {pops} moves over 5 mm in a frame, at most {most * 1000:F1} mm ({worst}), fingers snap open and shut {twitches} times, often at {restless} spots, let go {lost} times in {frames} frames, {faults} with an arm within a step");
        return ok;
    }

    /// <summary>A way along the skin from a spot, 5 mm a step, up to an edge.</summary>
    internal static ArmAsk[] Along(Scene s, ArmAsk ask, int seed, int steps)
    {
        var way = Vector3.Transform(Square(ask.Outward), Quaternion.CreateFromAxisAngle(ask.Outward, new Random(seed).NextSingle() * MathF.Tau));
        List<ArmAsk> path = [];
        for (int step = 0; step < steps; step++)
        {
            way = Vector3.Normalize(way - ask.Outward * Vector3.Dot(way, ask.Outward));
            var to = s.Spot(ask.Spot + way * .005f, ask.Outward);
            if (Vector3.Distance(to.Spot, ask.Spot) > .012f) break;
            path.Add(ask = to);
        }
        return [.. path];
    }

    /// <summary>Slides along the skin from spots that can be held, 5 mm a frame.</summary>
    internal static bool Slides(Scene s, int count, int steps)
    {
        var spots = Spots(s, .06f).Where(a => Find(s, a).State == ArmState.Held).ToArray();
        if (spots.Length == 0) return true;
        var lines = new (float Jump, float JumpWrist, int Held, int Lost, int Bad, float Joints, string Worst)[count];
        var sampled = new List<ArmPose>();
        // After letting go: how far a new search then puts the elbow. Infinite when no arm holds the spot.
        var after = new List<float>();
        int near = 0;
        Parallel.For(0, count, k =>
        {
            var (solver, state, _) = Find(s, spots[k * 7 % spots.Length]);
            var last = solver.Pose;
            ref var line = ref lines[k];
            line.Worst = "";
            int step = 0;
            foreach (var ask in Along(s, spots[k * 7 % spots.Length], k, steps))
            {
                step++;
                state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
                if (state == ArmState.Lost)
                {
                    line.Lost++;
                    if (Beside(s, ask, last, solver.Fingers)) Interlocked.Increment(ref near);
                    solver.Release();
                    do state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
                    while (state == ArmState.Searching);
                    float away = state == ArmState.Held ? Vector3.Distance(solver.Pose.ElbowAt, last.ElbowAt) : float.PositiveInfinity;
                    lock (after) after.Add(away);
                    if (state != ArmState.Held) break;
                    last = solver.Pose;
                    continue;
                }
                line.Held++;
                float jump = Vector3.Distance(solver.Pose.ElbowAt, last.ElbowAt);
                if (jump > line.Jump) (line.Jump, line.Worst) = (jump, $"slide {k} step {step}: {last.Setting} -> {solver.Pose.Setting}");
                line.JumpWrist = MathF.Max(line.JumpWrist, Vector3.Distance(solver.Pose.WristAt, last.WristAt));
                last = solver.Pose;
                line.Joints = MathF.Max(line.Joints, ArmLimits.Keep(last.Angles).Most);
                foreach (var (sweep, press, _) in Limbs(s, last))
                    // Near the hole where the arm was the points now and then take free space for body: the mesh has the last word.
                    if (Room(s, sweep, press) < 0 && s.Truth.Gap(sweep, press) + press < 0) line.Bad++;
                if (step % 8 == 0) lock (sampled) sampled.Add(last);
            }
        });
        int held = lines.Sum(l => l.Held), lost = lines.Sum(l => l.Lost), bad = lines.Sum(l => l.Bad);
        float most = lines.Max(l => l.Jump), wrist = lines.Max(l => l.JumpWrist), joints = lines.Max(l => l.Joints);
        var (inside, worst) = Meshed(s, [.. sampled]);
        // Letting go is the answer when no arm is near. With one within a step it is the solver's fault.
        bool ok = most <= .0251f && wrist <= .0251f && joints <= 1 && bad == 0 && worst > -.002f && held > 0 && lost <= .1f * (held + lost) && near <= .03f * (held + lost);
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {count} slides of up to {steps} steps of 5 mm: {held} steps held, let go {lost} times; the elbow moves at most {most * 1000:F1} mm a step " +
            $"(p50 of the slides' most {Pick(lines.Select(l => l.Jump * 1000), .5f):F1}), the wrist {wrist * 1000:F1} mm; joints at most {joints:F2} of keep; limbs in the body {bad}, against the mesh in {sampled.Count} of them {inside}, by at most {-worst * 1000:F1} mm; "
            + $"after letting go: {near} had an arm within a step after all; a new search lands {after.Count(a => a <= .025f)} within a step, {after.Count(a => a is > .025f and < .08f)} within 8 cm, {after.Count(a => a is >= .08f and < 9)} further, {after.Count(a => a > 9)} cannot be held");
        if (!ok) Console.WriteLine("       " + lines.MaxBy(l => l.Jump).Worst);
        return ok;
    }

    /// <summary>What a frame costs: holding, and one call of a search.</summary>
    internal static bool Costs(Scene s)
    {
        var spots = Spots(s, .08f).Where(a => Find(s, a).State == ArmState.Held).Take(40).ToArray();
        List<float> hold = [], queries = [];
        long bytes = 0;
        // Every frame is the same work each round: its quickest round is what it costs without the rest of the PC.
        Dictionary<(int, int), float> quickest = [], quickestSearch = [];
        // Likewise what the solver allocates it allocates every round. The runtime rarely adds some of its own.
        var leastBytes = new Dictionary<(int, int), long>();
        const int Rounds = 4;
        for (int round = 0; round < Rounds; round++)
        for (int n = 0; n < spots.Length; n++)
        {
            var spot = spots[n];
            var solver = new ArmSolver(s.Rig);
            ArmState state;
            int call = 0;
            do
            {
                long t = Stopwatch.GetTimestamp();
                state = solver.Update(s.Frame, spot, s.Points, s.Own, 1 / 60f);
                quickestSearch[(n, call)] = MathF.Min((float)Stopwatch.GetElapsedTime(t).TotalMilliseconds, quickestSearch.GetValueOrDefault((n, call), 1000));
                call++;
            } while (state == ArmState.Searching);
            var way = Square(spot.Outward);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 120; i++)
            {
                // The body breathes: the spot sways by 4 mm.
                var ask = spot with { Spot = spot.Spot + way * .004f * MathF.Sin(i * .1f) };
                long t = Stopwatch.GetTimestamp();
                state = solver.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f);
                float ms = (float)Stopwatch.GetElapsedTime(t).TotalMilliseconds;
                long got = GC.GetAllocatedBytesForCurrentThread() - before;
                bytes += got;
                leastBytes[(n, i)] = Math.Min(got, leastBytes.GetValueOrDefault((n, i), long.MaxValue));
                if (state == ArmState.Held)
                {
                    quickest[(n, i)] = MathF.Min(ms, quickest.GetValueOrDefault((n, i), 1000));
                    queries.Add(solver.Queries);
                }
                before = GC.GetAllocatedBytesForCurrentThread();
            }
        }
        hold.AddRange(quickest.Values);
        // A hand that slides 5 mm a frame has more to look for, most of all in the frame that lets go.
        Dictionary<(int, int), float> quickestSlide = [];
        List<float> slideQueries = [];
        int lost = 0;
        var paths = spots.Select((a, n) => Along(s, a, n, 40)).ToArray();
        for (int round = 0; round < Rounds; round++)
            for (int n = 0; n < spots.Length; n++)
            {
                var (solver, _, _) = Find(s, spots[n]);
                for (int i = 0; i < paths[n].Length; i++)
                {
                    long t = Stopwatch.GetTimestamp();
                    var state = solver.Update(s.Frame, paths[n][i], s.Points, s.Own, 1 / 60f);
                    quickestSlide[(n, i)] = MathF.Min((float)Stopwatch.GetElapsedTime(t).TotalMilliseconds, quickestSlide.GetValueOrDefault((n, i), 1000));
                    if (round == 0) slideQueries.Add(solver.Queries);
                    if (state == ArmState.Held) continue;
                    if (round == 0) lost++;
                    solver.Release();
                    do state = solver.Update(s.Frame, paths[n][i], s.Points, s.Own, 1 / 60f);
                    while (state == ArmState.Searching);
                    if (state != ArmState.Held) break;
                }
            }
        var slide = quickestSlide.Values;
        var search = quickestSearch.Values;
        float mid = Pick(hold, .5f), high = Pick(hold, .99f);
        bool ok = hold.Count >= .98f * spots.Length * 120 && spots.Length > 0 && mid <= .18f && high <= .24f && leastBytes.Values.Sum() == 0 && Pick(search, 1) < 4 && Pick(slide, .5f) <= .24f && Pick(slide, 1) < 4;
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} holding costs p50 {mid:F3} p99 {high:F3} max {Pick(hold, 1):F2} ms a frame over {hold.Count} frames ({Pick(queries, .5f):F0} queries, p99 {Pick(queries, .99f):F0}), " +
            $"{leastBytes.Values.Sum()} bytes allocated every round, {bytes} in all; a search call p50 {Pick(search, .5f):F3} p99 {Pick(search, .99f):F3} max {Pick(search, 1):F2} ms");
        Console.WriteLine($"       sliding 5 mm a frame: p50 {Pick(slide, .5f):F3} p90 {Pick(slide, .9f):F3} p99 {Pick(slide, .99f):F3} max {Pick(slide, 1):F2} ms over {slideQueries.Count} frames, {lost} of them let go " +
            $"({Pick(slideQueries, .5f):F0} queries, p90 {Pick(slideQueries, .9f):F0}, p99 {Pick(slideQueries, .99f):F0}, max {Pick(slideQueries, 1):F0})");
        return ok;
    }

    /// <param name="only">"right" or "left" for one arm's spots and slides, "cost" for the times alone, empty for all.</param>
    public static bool Table(string folder, int frame, string only)
    {
        using var f = Fixture.Load(folder);
        bool ok = true;
        foreach (bool left in new[] { false, true })
        {
            if (only == (left ? "right" : "left")) continue;
            var s = Recorded(f, frame, left);
            if (only != "cost")
            {
                Animated(s, "the animation's own arm");
                ok &= Coverage(s, .04f, true);
                ok &= Slides(s, 60, 60);
                ok &= Sways(s, 40, .003f);
            }
            if (only is "" or "cost") ok &= Costs(s);
        }
        if (only != "cost") ok &= Missed(only.Length == 0);
        Console.WriteLine(ok ? "arm: all checks passed" : "arm: FAILED");
        return ok;
    }

    /// <param name="only">Parts of the names to run, with commas between them. Empty for all.</param>
    public static bool OutfitTable(string folder, string only)
    {
        bool ok = true, left = false;
        foreach (var s in Outfitted(folder, only, () => left = !left))
        {
            Animated(s, "the rest pose's own arm");
            ok &= Coverage(s, .06f, only.Length > 0);
            ok &= Slides(s, 30, 40);
            ok &= Sways(s, 40, .003f);
        }
        ok &= Missed(only.Length == 0);
        Console.WriteLine(ok ? "arm on outfits: all checks passed" : "arm on outfits: FAILED");
        return ok;
    }

    /// <summary>The outfits one by one, each in its rest pose.</summary>
    /// <param name="left">Told once for each: which arm.</param>
    internal static IEnumerable<Scene> Outfitted(string folder, string only, Func<bool> left)
    {
        foreach (string file in Directory.GetFiles(folder, "*.gear").Order())
        {
            string name = Path.GetFileNameWithoutExtension(file);
            if (!only.Split(',').Any(name.Contains) || name.StartsWith("bare_") && !name.Contains("solid")) continue;
            var plain = Outfits.Load(file);
            var regions = new int[plain.Bones.Length];
            for (int b = 0; b < regions.Length; b++)
                for (int a = b; a >= 0; a = plain.Bones[a].Parent)
                    if (plain.Bones[a].Name is "j_ude_a_l") regions[b] = LeftArm;
                    else if (plain.Bones[a].Name is "j_ude_a_r") regions[b] = RightArm;
            var data = new BodyData(plain.Bones.ToArray(), plain.Positions.ToArray(), [.. Enumerable.Range(0, plain.Positions.Length).Select(v => plain.Weights(v).ToArray())],
                plain.Pieces.ToArray(), [.. Enumerable.Range(0, plain.Pieces.Length).Select(p => plain.Faces(p).ToArray())], regions).Joined();
            // Every second one with the other arm.
            yield return Make(name, Outfits.Rest(data), data, !left());
        }
    }

    /// <summary>How many samples of the game's own clips lie inside the limits.</summary>
    public static bool Clips(string file, BodyData body)
    {
        ArmRig[] rigs = [new(body, false), new(body, true)];
        using var r = new BinaryReader(File.OpenRead(file));
        if (Encoding.ASCII.GetString(r.ReadBytes(8)) != "ARMCLIP1") throw new InvalidDataException(file + ": not a clip file");
        int tracks = r.ReadInt32(), samples = r.ReadInt32();
        var names = Enumerable.Range(0, tracks).Select(_ => Encoding.UTF8.GetString(r.ReadBytes(r.ReadUInt16()))).ToArray();
        var track = Enumerable.Range(0, samples).Select(_ => r.ReadInt32()).ToArray();
        int[] keep = new int[4], take = new int[4];
        var past = new Dictionary<string, (int Count, int Of)>();
        float aside = 0;
        for (int i = 0; i < samples; i++)
        {
            var rig = rigs[names[track[i]].EndsWith("_l") ? 1 : 0];
            Quaternion Next() => new(r.ReadSingle(), r.ReadSingle(), r.ReadSingle(), r.ReadSingle());
            var upper = rig.ChestRest * Next() * Next();
            var fore = upper * Next();
            var a = ArmPose.Read(rig, Quaternion.Normalize(upper), Quaternion.Normalize(fore), Quaternion.Normalize(fore * Next()));
            aside = MathF.Max(aside, a.Aside);
            // Not every race's forearm rests in exactly the same turn, so its hinge is off by a hair here.
            Count(keep, ArmLimits.Keep(a with { Aside = 0 }));
            Count(take, ArmLimits.Take(a with { Aside = 0 }));
            var (count, of) = past.GetValueOrDefault(names[track[i]]);
            past[names[track[i]]] = (count + (ArmLimits.Keep(a with { Aside = 0 }).Most > 1 ? 1 : 0), of + 1);
        }
        string Line(int[] n) => $"shoulder {100f * n[0] / samples:F1}, elbow {100f * n[1] / samples:F1}, wrist {100f * n[2] / samples:F1}, all {100f * n[3] / samples:F1} %";
        bool ok = keep[3] >= samples * .93f;
        Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {samples} samples of {tracks} arm tracks: inside keep: {Line(keep)}; inside take: {Line(take)}; elbow aside at most {aside:F2} degrees");
        Console.WriteLine("  most often past keep: " + string.Join(", ", past.Where(p => p.Value.Count > p.Value.Of / 2).Select(p => p.Key).Take(24)));
        return ok;

        static void Count(int[] n, ArmStrain s)
        {
            if (s.Shoulder <= 1) n[0]++;
            if (s.Elbow <= 1) n[1]++;
            if (s.Wrist <= 1) n[2]++;
            if (s.Most <= 1) n[3]++;
        }
    }
}
