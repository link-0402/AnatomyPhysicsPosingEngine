using Ape;
using Ape.Fixtures;
using System.Diagnostics;
using System.Numerics;

// `-- fixture <folder>`: the providers on a recorded body against MeshReference, with the arms as regions.
static class RealBody
{
    const int Trunk = 0, LeftArm = 1, RightArm = 2;

    /// <summary>False when a real-body check failed.</summary>
    public static bool Table(Fixture f)
    {
        if (f.Frames.Count == 0) return true;
        var holder = f.Bodies.FirstOrDefault(b => b.Skin != null);
        if (holder == null) return true;
        var skin = holder.Skin!;
        var regionOf = Regions(holder.Bones);
        var byName = new Dictionary<string, int>();
        for (int b = 0; b < holder.Bones.Count; b++) byName.TryAdd(holder.Bones[b].Name, regionOf[b]);
        foreach (int r in new[] { LeftArm, RightArm })
            Console.WriteLine($"region {r}: {string.Join(" ", Enumerable.Range(0, holder.Bones.Count).Where(b => regionOf[b] == r).Select(b => holder.Bones[b].Name))}");
        var clock = Stopwatch.StartNew();
        var data = holder.ToBodyData(name => byName.GetValueOrDefault(name));
        Console.WriteLine($"BodyData with regions {clock.ElapsedMilliseconds} ms");
        Console.WriteLine("pieces made Barrier for an edge two faces run the same way: " + string.Join(", ",
            Enumerable.Range(0, skin.Pieces).Where(p => data.Pieces[p].Mode == PieceMode.Barrier && skin.PieceSheet[p] == 0)));
        int closed = 0, open = 0;
        for (int p = 0; p < skin.Pieces; p++)
        {
            if (data.Pieces[p].Mode != PieceMode.Closed || !data.Reliable(p)) continue;
            bool holes = BodyData.Edges(data.Faces(p)).Entries.ToArray().Any(e => e.Value.Balance != 0 || e.Value.Count != 2);
            if (holes) open++; else closed++;
            var split = data.Split(p);
            if (split.Pairs.Length > 0)
                Console.WriteLine($"piece {p} regions {string.Join(",", split.Regions.ToArray().Select(r => $"{r.Id}:{r.Faces.Length}"))} cuts " +
                    string.Join(", ", split.Pairs.Select(c => $"{split.Regions[c.Owner].Id}-{split.Regions[c.Neighbour].Id} " +
                        $"{(c.Valid ? "valid" : "INVALID")} cap {c.Cap.Length}")));
        }
        Console.WriteLine($"reliable Closed pieces: {closed} watertight, {open} open or non-manifold");
        Cuts(data, 0);

        var rims = Rims(data, 0);
        foreach (int frame in new[] { 0, f.Frames.Count - 1 }.Distinct())
            Frame(f, holder, data, frame, rims);
        Costs(f, holder, data);
        Console.WriteLine(failed ? "real body: FAILED" : "real body: all checks passed");
        return !failed;
    }

    // The arms: j_ude_a_* and every bone under it, and the shoulder helpers by name. Collarbones stay trunk.
    internal static int[] Regions(IReadOnlyList<FixtureBone> bones)
    {
        var region = new int[bones.Count];
        for (int b = 0; b < bones.Count; b++)
        {
            string name = bones[b].Name;
            if (name is "n_hkata_l" or "n_hte_l" or "n_hhiji_l") region[b] = LeftArm;
            if (name is "n_hkata_r" or "n_hte_r" or "n_hhiji_r") region[b] = RightArm;
            for (int a = b, depth = 0; a >= 0 && depth < bones.Count; a = bones[a].Parent, depth++)
            {
                if (bones[a].Name == "j_ude_a_l") region[b] = LeftArm;
                if (bones[a].Name == "j_ude_a_r") region[b] = RightArm;
            }
        }
        return region;
    }

    readonly record struct Loop(string Place, int[] Vertices);

    // Piece 0's holes, by connected open edges at rest, named by where they are.
    static Loop[] Rims(BodyData data, int piece)
    {
        var rest = data.Positions.ToArray();
        var edges = BodyData.Edges(data.Faces(piece)).Entries.ToArray().Where(e => e.Value.Count == 1 || e.Value.Balance != 0).Select(e => e.Key).ToList();
        var adjacent = new Dictionary<int, List<int>>();
        foreach (var (a, b) in edges)
        {
            (adjacent.TryGetValue(a, out var la) ? la : adjacent[a] = []).Add(b);
            (adjacent.TryGetValue(b, out var lb) ? lb : adjacent[b] = []).Add(a);
        }
        var seen = new HashSet<int>();
        var loops = new List<Loop>();
        foreach (int start in adjacent.Keys)
        {
            if (!seen.Add(start)) continue;
            var list = new List<int> { start };
            var stack = new Stack<int>([start]);
            while (stack.Count > 0)
                foreach (int next in adjacent[stack.Pop()])
                    if (seen.Add(next))
                    {
                        stack.Push(next);
                        list.Add(next);
                    }
            var c = list.Aggregate(Vector3.Zero, (s, v) => s + rest[v]) / list.Count;
            string place = c.Y > 1.3f ? "neck" : MathF.Abs(c.X) > .3f ? "wrists" : c.Y < .1f ? "toes" : "other";
            loops.Add(new(place, [.. list]));
        }
        return [.. loops];
    }

    static void Frame(Fixture f, FixtureBody holder, BodyData data, int frame, Loop[] rims)
    {
        var record = f.Record(frame, holder.Gen)!;
        var origin = record.Root(FixtureStage.Out).T;
        var snap = f.Snapshot(frame, FixtureStage.Out, b => b == holder ? data : b.ToBodyData(), origin);
        if (!snap.IsComplete)
        {
            Console.WriteLine($"frame {frame}: snapshot incomplete");
            return;
        }
        var pose = snap.Bodies.ToArray().First(p => p.Body == data);
        int actor = pose.Actor;
        var clock = Stopwatch.StartNew();
        var rigid = new RigidSurface(snap);
        long rigidMs = clock.ElapsedMilliseconds;
        clock.Restart();
        var mesh = new MeshReference(snap);
        Console.WriteLine($"frame {frame}: rigid build {rigidMs} ms, reference build {clock.ElapsedMilliseconds} ms");

        // Spread spots on the own-skin pieces, with area-weighted posed normals.
        var skin = holder.Skin!;
        var world = new Vector3[data.Positions.Length];
        for (int v = 0; v < world.Length; v++) world[v] = pose.Blend(v);
        var normal = new Vector3[world.Length];
        var spots = new List<int>();
        for (int p = 0; p < data.Pieces.Length; p++)
        {
            var faces = data.Faces(p);
            if (faces.IsEmpty || skin.OwnSkin[faces[0].A] == 0 || data.Pieces[p].Mode != PieceMode.Closed) continue;
            foreach (var t in faces)
            {
                var n = Vector3.Cross(world[t.B] - world[t.A], world[t.C] - world[t.A]);
                normal[t.A] += n;
                normal[t.B] += n;
                normal[t.C] += n;
            }
            spots.AddRange(faces.ToArray().SelectMany(t => new[] { t.A, t.B, t.C }));
        }
        var unique = spots.Distinct().Order().Where(v => normal[v].LengthSquared() > 0).ToArray();
        int[] chosen = Enumerable.Range(0, 300).Select(i => unique[(int)((long)i * unique.Length / 300)]).ToArray();
        var rimPoints = rims.Select(l => (l.Place, Points: l.Vertices.Select(v => world[v]).ToArray())).ToArray();
        float[] offsets = [-.02f, -.01f, 0, .01f, .02f, .05f];

        var decidedBy = new Dictionary<int, int>();
        foreach (var (maskName, region) in new[] { ("nothing excluded", -1), ("left arm excluded", LeftArm), ("right arm excluded", RightArm) })
        {
            Part[] exclude = region < 0 ? [] : Enumerable.Range(0, data.Pieces.Length).Select(p => new Part(actor, p, region)).ToArray();
            var probes = chosen.SelectMany(v => offsets.Select(o => world[v] + o * Vector3.Normalize(normal[v]))).ToArray();
            var lives = new Clearance[probes.Length];
            var exacts = new Clearance[probes.Length];
            var broken = new int[probes.Length];
            var excess = new string?[probes.Length];
            // A cut that must be capped but is invalid makes every answer unknown; its winding means nothing.
            bool capped = region < 0 || data.Split(0).Pairs.All(c => c.Valid || data.Split(0).Regions[c.Neighbour].Id != region);
            // Piece 0's skin and caps: on them the winding number jumps, and the live and reference
            // posings differ by rounding, so only off them is the bound a claim.
            var surface = data.Faces(0).ToArray().Concat(data.Split(0).Pairs.SelectMany(c => c.Cap)).ToArray();
            var onSurface = new int[1];
            var farthest = new float[1];
            var gate = new object();
            string? Wound(Vector3 at)
            {
                foreach (bool whole in region < 0 ? new[] { false } : new[] { false, true })
                {
                    float w = rigid.WindingAt(actor, 0, at, exclude, whole, out float bound);
                    double turns = mesh.Turns(actor, 0, at, exclude, whole);
                    if (!capped || Math.Abs(w - turns) <= bound + 1e-4) continue;
                    float near = Near(at, world, surface);
                    if (near < 1e-4f)
                    {
                        lock (gate) farthest[0] = MathF.Max(farthest[0], near);
                        Interlocked.Increment(ref onSurface[0]);
                        continue;
                    }
                    float brute = rigid.WindBrute(actor, 0, at, exclude, whole);
                    return $"w {w:F5} brute {brute:F5} bound {bound:G3} exact {turns:F5} at ({at.X:R} {at.Y:R} {at.Z:R}) {(whole ? "skin" : "in play")}";
                }
                return null;
            }
            Parallel.For(0, probes.Length, i =>
            {
                lives[i] = rigid.Query(Sweep.Ball(probes[i]), exclude);
                exacts[i] = mesh.Query(Sweep.Ball(probes[i]), exclude);
                excess[i] = Wound(probes[i]);
                if (excess[i] != null) broken[i]++;
            });
            // Probes whose +Z ray runs exactly through a posed vertex, or nearly along an edge: 2 cm
            // below vertices of piece 0's faces, rim vertices among them, and below edge midpoints.
            var piece0 = data.Faces(0).ToArray();
            var degenerate = Enumerable.Range(0, 400).SelectMany(k =>
            {
                var t = piece0[(int)((long)k * piece0.Length / 400)];
                return new[] { world[t.A] - new Vector3(0, 0, .02f), (world[t.A] + world[t.B]) * .5f - new Vector3(0, 0, .01f) };
            }).Concat(rims.SelectMany(l => l.Vertices.Where((_, k) => k % 4 == 0)).Select(v => world[v] - new Vector3(0, 0, .015f))).ToArray();
            var degenerateExcess = new string?[degenerate.Length];
            Parallel.For(0, degenerate.Length, i => degenerateExcess[i] = Wound(degenerate[i]));
            int degenerateBroken = degenerateExcess.Count(e => e != null);
            int decidedIn = 0, decidedOut = 0, ambiguous = 0, falseClear = 0, falseInside = 0, refAmbiguous = 0, signOnlyWrong = 0;
            float worst = 0;
            var places = new Dictionary<string, int>();
            var byOffset = new int[offsets.Length];
            for (int i = 0; i < probes.Length; i++)
            {
                var (a, b) = (lives[i], exacts[i]);
                if (b.Quality == Quality.Unknown) refAmbiguous++;
                if (a.Quality == Quality.ProvenInside) decidedIn++;
                else if (a.Quality == Quality.ProvenClear) decidedOut++;
                else
                {
                    ambiguous++;
                    byOffset[i % offsets.Length]++;
                    string place = "other";
                    float nearest = .1f;
                    foreach (var (name, points) in rimPoints)
                        foreach (var q in points)
                            if (Vector3.Distance(q, probes[i]) < nearest) (nearest, place) = (Vector3.Distance(q, probes[i]), name);
                    places[place] = places.GetValueOrDefault(place) + 1;
                }
                if (a.Quality == Quality.ProvenClear && b.Quality != Quality.ProvenClear) falseClear++;
                if (a.Quality == Quality.ProvenInside && b.Quality != Quality.ProvenInside) falseInside++;
                if (a.Quality is Quality.ProvenClear or Quality.ProvenInside && b.Quality is Quality.ProvenClear or Quality.ProvenInside)
                    worst = MathF.Max(worst, MathF.Abs(a.Gap - b.Gap));
                if (broken[i] > 0) signOnlyWrong++;
            }
            Console.WriteLine($"frame {frame} {maskName}: {probes.Length} balls at {string.Join("/", offsets.Select(o => o * 100))} cm; " +
                $"live inside {decidedIn}, clear {decidedOut}, undecided {ambiguous}; false clear {falseClear}, false inside {falseInside}; " +
                $"reference undecided {refAmbiguous}; worst gap error {worst * 1000:F3} mm; piece 0 winding outside the live bound {signOnlyWrong}, " +
                $"and of {degenerate.Length} probes on degenerate rays {degenerateBroken} (off piece 0's surface; {onSurface[0]} disagreements within 0.1 mm of it, the farthest {farthest[0] * 1e6:F2} um)");
            int openPlay = rigid.OpenEdges(actor, 0, exclude, false), openSkin = rigid.OpenEdges(actor, 0, exclude, true);
            Console.WriteLine($"  open edges of the crossing chain, piece 0: in play {openPlay}, skin {openSkin}");
            foreach (var line in excess.Concat(degenerateExcess).Where(e => e != null).Take(6)) Console.WriteLine($"  outside the bound: {line}");
            decidedBy[region] = decidedIn + decidedOut;
            Fail(signOnlyWrong + degenerateBroken + falseClear + falseInside + openSkin + (capped ? openPlay : 0),
                $"frame {frame} {maskName}: bound, false sign or chain closure");
            Console.WriteLine($"  undecided by offset: {string.Join(", ", offsets.Select((o, k) => $"{o * 100} cm {byOffset[k]}"))}");
            Console.WriteLine($"  undecided by nearest piece 0 rim: {string.Join(", ", places.OrderBy(p => p.Key).Select(p => $"{p.Key} {p.Value}"))}");

            // One 30 cm tapered sweep per spot, from outside toward the body, on 100 of the spots.
            var sweeps = chosen.Where((_, k) => k % 3 == 0).Select(v =>
            {
                var n = Vector3.Normalize(normal[v]);
                return new Sweep(world[v] + .31f * n, world[v] + .01f * n, .02f, .005f);
            }).ToArray();
            var live = new Clearance[sweeps.Length];
            var exact = new Clearance[sweeps.Length];
            var dense = new (bool AllClear, bool AnyInside)[sweeps.Length];
            Parallel.For(0, sweeps.Length, i =>
            {
                var s = sweeps[i];
                live[i] = rigid.Query(s, exclude);
                exact[i] = mesh.Query(s, exclude);
                bool allClear = true, anyInside = false;
                for (int k = 0; k <= 120; k++)
                {
                    float t = k / 120f;
                    var q = mesh.Query(Sweep.Ball(Vector3.Lerp(s.A, s.B, t), float.Lerp(s.RadiusA, s.RadiusB, t)), exclude);
                    allClear &= q.Quality == Quality.ProvenClear;
                    anyInside |= q.Quality == Quality.ProvenInside;
                }
                dense[i] = (allClear, anyInside);
            });
            int clear = live.Count(c => c.Quality == Quality.ProvenClear), inside = live.Count(c => c.Quality == Quality.ProvenInside);
            int sweepFalseClear = Enumerable.Range(0, sweeps.Length).Count(i => live[i].Quality == Quality.ProvenClear && exact[i].Quality != Quality.ProvenClear);
            int sweepFalseInside = Enumerable.Range(0, sweeps.Length).Count(i => live[i].Quality == Quality.ProvenInside && exact[i].Quality != Quality.ProvenInside);
            int denseFalse = Enumerable.Range(0, sweeps.Length).Count(i => live[i].Quality == Quality.ProvenClear && !dense[i].AllClear);
            int denseRef = Enumerable.Range(0, sweeps.Length).Count(i => exact[i].Quality == Quality.ProvenClear && !dense[i].AllClear);
            float sweepWorst = Enumerable.Range(0, sweeps.Length).Where(i => live[i].Quality != Quality.Unknown && exact[i].Quality != Quality.Unknown)
                .Select(i => MathF.Abs(live[i].Gap - exact[i].Gap)).DefaultIfEmpty(0).Max();
            Console.WriteLine($"  {sweeps.Length} sweeps: live clear {clear}, inside {inside}, undecided {sweeps.Length - clear - inside} " +
                $"(reference {exact.Count(c => c.Quality == Quality.Unknown)}); false clear {sweepFalseClear}, false inside {sweepFalseInside}; " +
                $"live clear with a dense sample not clear {denseFalse} (reference {denseRef}); worst gap error {sweepWorst * 1000:F3} mm");
            Fail(sweepFalseClear + sweepFalseInside + denseFalse, $"frame {frame} {maskName}: sweeps");
        }
        // Both arms' cuts are capped, so excluding either arm decides about as much.
        Fail(data.Split(0).Pairs.Count(c => !c.Valid), $"frame {frame}: invalid cuts on piece 0");
        Fail(decidedBy[RightArm] < .9 * decidedBy[LeftArm] || decidedBy[LeftArm] < .9 * decidedBy[RightArm] ? 1 : 0,
            $"frame {frame}: decided with the right arm excluded {decidedBy[RightArm]}, with the left {decidedBy[LeftArm]}");
    }

    static bool failed;

    static void Fail(int count, string what)
    {
        if (count == 0) return;
        failed = true;
        Console.WriteLine($"FAIL real body {what}: {count}");
    }

    // The distance from p to the nearest of the faces, brute force.
    static float Near(Vector3 p, Vector3[] world, Triangle[] faces)
    {
        float best = float.PositiveInfinity;
        foreach (var t in faces)
        {
            Vector3 a = world[t.A], b = world[t.B], c = world[t.C];
            var n = Vector3.Cross(b - a, c - a);
            float d;
            if (Vector3.Dot(Vector3.Cross(b - a, p - a), n) >= 0 && Vector3.Dot(Vector3.Cross(c - b, p - b), n) >= 0 &&
                Vector3.Dot(Vector3.Cross(a - c, p - c), n) >= 0 && n.LengthSquared() > 0)
                d = MathF.Abs(Vector3.Dot(p - a, n)) / n.Length();
            else
                d = MathF.Min(Segment(p, a, b), MathF.Min(Segment(p, b, c), Segment(p, c, a)));
            best = MathF.Min(best, d);
        }
        return best;

        static float Segment(Vector3 p, Vector3 a, Vector3 b)
        {
            var ab = b - a;
            float s = ab.LengthSquared();
            float t = s > 0 ? Math.Clamp(Vector3.Dot(p - a, ab) / s, 0, 1) : 0;
            return Vector3.Distance(p, a + t * ab);
        }
    }

    static void Costs(Fixture f, FixtureBody holder, BodyData data)
    {
        int last = f.Frames.Count - 1;
        var origin = f.Record(0, holder.Gen)!.Root(FixtureStage.Out).T;
        var cache = new Dictionary<FixtureBody, BodyData> { [holder] = data };
        BodyData Data(FixtureBody b) => cache.TryGetValue(b, out var d) ? d : cache[b] = b.ToBodyData();
        PoseInput[] Inputs(int frame) => f.Frames[frame].Bodies.Select(r => f.Body(r.Gen)).Where(b => b.Skin != null).Select(b =>
        {
            var record = f.Record(frame, b.Gen)!;
            var pose = b.Pose(record, FixtureStage.Out, Data(b), origin);
            var root = record.Root(FixtureStage.Out);
            var placement = Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(root.R)) * Matrix4x4.CreateTranslation(root.T - origin);
            return new PoseInput(pose.Actor, pose.Model.ToArray(), pose.RootScale, placement);
        }).ToArray();
        var first = Inputs(0);
        var end = Inputs(last);
        var frame = new ClearanceFrame(f.Snapshot(0, FixtureStage.Out, Data, origin));
        var rigid = new RigidSurface(frame.Snapshot);
        var times = new List<double>();
        for (int i = 0; i < 201; i++)
        {
            long start = Stopwatch.GetTimestamp();
            frame.Bind(i % 2 == 0 ? end : first);
            rigid.Rebind();
            times.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds);
        }
        frame.Bind(first);
        rigid.Rebind();
        var pose = frame.Snapshot.Bodies.ToArray().First(p => p.Body == data);
        int actor = pose.Actor;
        // The arm of the body skin only: one part, as a caller masking its own reaching arm would pass.
        Part[] left = [new(actor, 0, LeftArm)];
        // Spots on piece 0 by vertex normal.
        var faces = data.Faces(0);
        var normal = new Vector3[data.Positions.Length];
        foreach (var t in faces)
        {
            Vector3 a = pose.Blend(t.A), b = pose.Blend(t.B), c = pose.Blend(t.C);
            var n = Vector3.Cross(b - a, c - a);
            normal[t.A] += n;
            normal[t.B] += n;
            normal[t.C] += n;
        }
        var vertices = faces.ToArray().Select(t => t.A).Distinct().Where(v => normal[v].LengthSquared() > 0).ToArray();
        var spots = Enumerable.Range(0, 100).Select(i => vertices[i * vertices.Length / 100]).ToArray();
        var trunk = spots.Where(v => data.BoneRegions[Dominant(data, v)] == Trunk).ToArray();
        double Time(Func<Clearance> query)
        {
            for (int i = 0; i < 3; i++) query();
            var batch = new double[3];
            for (int k = 0; k < 3; k++)
            {
                long start = Stopwatch.GetTimestamp();
                for (int i = 0; i < 20; i++) query();
                batch[k] = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 20;
            }
            return batch.Order().ElementAt(1);
        }
        Vector3 At(int v, float offset) => pose.Blend(v) + offset * Vector3.Normalize(normal[v]);
        var balls = spots.SelectMany(v => new[] { .01f, .02f, .05f }.Select(o => Time(() => rigid.Query(Sweep.Ball(At(v, o), .01f))))).Order().ToArray();
        var inside = trunk.Select(v => Time(() => rigid.Query(Sweep.Ball(At(v, -.02f), .01f), left))).Order().ToArray();
        var sweeps = spots.Select(v =>
        {
            var n = Vector3.Normalize(normal[v]);
            var p = pose.Blend(v);
            return Time(() => rigid.Query(new Sweep(p + .31f * n, p + .01f * n, .02f, .005f)));
        }).Order().ToArray();
        var bind = times.Skip(1).Order().ToArray();
        var winding =spots.SelectMany(v => new[] { -.02f, .02f }.Select(o => Time(() => new(rigid.WindingAt(actor, 0, At(v, o), default, false, out _), 0, default, Quality.Unknown)))).Order().ToArray();
        Console.WriteLine($"groups {rigid.Size.Groups}, explicit after the last bind {rigid.ExplicitGroups}, rim points {rigid.Size.RimPoints}");
        Console.WriteLine($"costs on frames 0/{last} alternating: bind with every bone moving median {bind[bind.Length / 2]:F1} us, " +
            $"max {bind[^1]:F1} us; ball median {balls[balls.Length / 2]:F2} us, p90 {balls[balls.Length * 9 / 10]:F2}, max {balls[^1]:F1}; " +
            $"inside the trunk, left arm excluded, median {inside[inside.Length / 2]:F1} us, max {inside[^1]:F1}; " +
            $"30 cm sweep median {sweeps[sweeps.Length / 2]:F1} us, p90 {sweeps[sweeps.Length * 9 / 10]:F1}, max {sweeps[^1]:F1}; " +
            $"piece 0 winding number alone median {winding[winding.Length / 2]:F2} us, max {winding[^1]:F1}");
    }

    // Why a cut of a piece is invalid: its two-face edges between the two regions, the degrees of
    // their vertices, edges of more faces across them, and open edges at the cut's vertices.
    static void Cuts(BodyData data, int piece)
    {
        var split = data.Split(piece);
        var uses = new Dictionary<(int, int), List<int>>();
        for (int r = 0; r < split.Regions.Length; r++)
            foreach (var t in split.Regions[r].Faces)
                foreach (var (a, b) in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                {
                    var key = (Math.Min(a, b), Math.Max(a, b));
                    (uses.TryGetValue(key, out var l) ? l : uses[key] = []).Add(r);
                }
        foreach (var pair in split.Pairs)
        {
            var degree = new Dictionary<int, int>();
            int cut = 0, shared = 0, open = 0;
            foreach (var ((a, b), list) in uses)
            {
                bool both = list.Contains(pair.Owner) && list.Contains(pair.Neighbour);
                if (list.Count == 2 && both)
                {
                    cut++;
                    degree[a] = degree.GetValueOrDefault(a) + 1;
                    degree[b] = degree.GetValueOrDefault(b) + 1;
                }
                else if (list.Count > 2 && both) shared++;
            }
            foreach (var ((a, b), list) in uses)
                if (list.Count == 1 && (list[0] == pair.Owner || list[0] == pair.Neighbour) && (degree.ContainsKey(a) || degree.ContainsKey(b)))
                    open++;
            var rest = data.Positions.ToArray();
            var odd = degree.Where(d => d.Value != 2).Select(d => $"{d.Key}:{d.Value}@({rest[d.Key].X:F3} {rest[d.Key].Y:F3} {rest[d.Key].Z:F3})").Take(6);
            Console.WriteLine($"  cut {split.Regions[pair.Owner].Id}-{split.Regions[pair.Neighbour].Id}: {cut} cut edges, " +
                $"{degree.Count(d => d.Value != 2)} vertices of degree other than 2 [{string.Join(" ", odd)}], " +
                $"{shared} edges of 3+ faces across it, {open} open edges at its vertices, {(pair.Valid ? "valid" : "invalid")}");
            CutLoop(data, split, pair);
        }
    }

    // The cut loop as RegionSplit's Close sees it: its projection, and where the projected polygon
    // stops being simple or the ear clipping finds no ear.
    static void CutLoop(BodyData data, PieceSplit split, CutPair pair)
    {
        var rest = data.Positions.ToArray();
        var neighbour = new HashSet<(int, int)>();
        foreach (var t in split.Regions[pair.Neighbour].Faces)
            foreach (var e in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }) neighbour.Add(e);
        var rim = new Dictionary<int, int>();
        foreach (var t in split.Regions[pair.Owner].Faces)
            foreach (var (a, b) in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                if (neighbour.Contains((b, a))) rim[b] = a;
        var loop = new List<int>();
        int first = rim.Keys.First(), current = first;
        do { loop.Add(current); } while (rim.TryGetValue(current, out current) && current != first && loop.Count <= rim.Count);
        double x = 0, y = 0, z = 0;
        var p = rest[loop[^1]];
        foreach (int index in loop)
        {
            var q = rest[index];
            x += (double)p.Y * q.Z - (double)p.Z * q.Y;
            y += (double)p.Z * q.X - (double)p.X * q.Z;
            z += (double)p.X * q.Y - (double)p.Y * q.X;
            p = q;
        }
        int axis = Math.Abs(x) >= Math.Max(Math.Abs(y), Math.Abs(z)) ? 0 : Math.Abs(y) >= Math.Abs(z) ? 1 : 2;
        var ring = loop.Select(i => new RegionSplit.Corner(i, rest[i][(axis + 1) % 3], rest[i][(axis + 2) % 3])).ToList();
        var problems = new List<string>();
        for (int i = 0; i < ring.Count; i++)
        {
            RegionSplit.Corner a = ring[i], b = ring[(i + 1) % ring.Count];
            if (a.U == b.U && a.V == b.V) problems.Add($"edge {a.Index}-{b.Index} projects to a point");
            for (int j = i + 2; j < ring.Count; j++)
            {
                if (i == 0 && j == ring.Count - 1) continue;
                RegionSplit.Corner c = ring[j], d = ring[(j + 1) % ring.Count];
                bool boxes = Math.Max(a.U, b.U) >= Math.Min(c.U, d.U) && Math.Max(c.U, d.U) >= Math.Min(a.U, b.U) &&
                    Math.Max(a.V, b.V) >= Math.Min(c.V, d.V) && Math.Max(c.V, d.V) >= Math.Min(a.V, b.V);
                if (boxes && RegionSplit.Turn(a, b, c) * RegionSplit.Turn(a, b, d) <= 0 && RegionSplit.Turn(c, d, a) * RegionSplit.Turn(c, d, b) <= 0)
                    problems.Add($"projected edges {i} ({a.Index}-{b.Index}) and {j} ({c.Index}-{d.Index}) meet: " +
                        $"({rest[a.Index].X:F4} {rest[a.Index].Y:F4} {rest[a.Index].Z:F4})-({rest[b.Index].X:F4} {rest[b.Index].Y:F4} {rest[b.Index].Z:F4}) " +
                        $"({rest[c.Index].X:F4} {rest[c.Index].Y:F4} {rest[c.Index].Z:F4})-({rest[d.Index].X:F4} {rest[d.Index].Y:F4} {rest[d.Index].Z:F4})");
            }
        }
        // How far from planar, and the smallest gap between non-adjacent projected corners.
        double norm = Math.Sqrt(x * x + y * y + z * z);
        Console.WriteLine($"    loop of {loop.Count} of {rim.Count} rim vertices, area vector ({x / 2:F5} {y / 2:F5} {z / 2:F5}), " +
            $"dropped axis {"XYZ"[axis]} carries {Math.Abs(axis == 0 ? x : axis == 1 ? y : z) / norm:F3} of it; {problems.Count} problems");
        foreach (var line in problems.Take(4)) Console.WriteLine($"    {line}");
        // The proposal: project onto the plane across the area vector instead of the strongest axis.
        var normal = Vector3.Normalize(new Vector3((float)x, (float)y, (float)z));
        var e1 = Vector3.Normalize(Vector3.Cross(normal, MathF.Abs(normal.X) < .9f ? Vector3.UnitX : Vector3.UnitY));
        var e2 = Vector3.Cross(normal, e1);
        var plane = loop.Select(i => new RegionSplit.Corner(i, Vector3.Dot(rest[i], e1), Vector3.Dot(rest[i], e2))).ToList();
        int crossings = 0;
        for (int i = 0; i < plane.Count; i++)
            for (int j = i + 2; j < plane.Count; j++)
            {
                if (i == 0 && j == plane.Count - 1) continue;
                RegionSplit.Corner a = plane[i], b = plane[(i + 1) % plane.Count], c = plane[j], d = plane[(j + 1) % plane.Count];
                if (RegionSplit.Turn(a, b, c) * RegionSplit.Turn(a, b, d) <= 0 && RegionSplit.Turn(c, d, a) * RegionSplit.Turn(c, d, b) <= 0) crossings++;
            }
        Console.WriteLine($"    projected across the area vector instead: {crossings} crossing edge pairs");
    }

    static int Dominant(BodyData data, int vertex)
    {
        var list = data.Weights(vertex);
        var best = list[0];
        foreach (var w in list)
            if (w.Weight > best.Weight) best = w;
        return best.Bone;
    }
}
