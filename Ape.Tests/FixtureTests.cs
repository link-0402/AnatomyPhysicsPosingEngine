using Ape;
using Ape.Fixtures;
using System.Diagnostics;
using System.Numerics;

// The fixture loader against a recording FixtureWriter makes from the spec: loaded and compared field
// by field, verified, turned into the library's types, and broken in the ways a real folder can be.
static class FixtureTests
{
    static bool Same(float a, float b) => BitConverter.SingleToInt32Bits(a) == BitConverter.SingleToInt32Bits(b);
    static bool Same((Vector3 T, Quaternion R, Vector3 S) a, FixtureTransform? b) =>
        b is { } x && x.T == a.T && x.R == a.R && x.S == a.S;

    public static void Run(Action<string, bool, string> check)
    {
        string root = Path.Combine(Path.GetTempPath(), "ape-fixtures-" + Guid.NewGuid().ToString("N")[..8]);
        Directory.CreateDirectory(root);
        try
        {
            Good(check, root);
            Broken(check, root);
        }
        finally
        {
            Directory.Delete(root, true);
        }
    }

    static void Good(Action<string, bool, string> check, string root)
    {
        var w = FixtureWriter.Write(Path.Combine(root, "good"));
        var m = w.Mesh;
        using var f = Fixture.Load(w.Folder);
        var h = f.Header;
        check("fixture header", h.Format == "linkik-fixture" && h.Version == 1 && h.Label == "loader test" &&
            h.WriterName == "Ape.Tests" && h.WriterVersion == "1.0" && h.StartedUtc == "2026-12-21T10:00:00Z" &&
            h.Frames == 4 && h.Seconds == 3 / 60.0 && h.StopReason == "stopped" && h.CapsSeconds == 90 &&
            double.IsNaN(h.CapsMegabytes) && !h.CapsHit && h.Files.Count == 8 && h.Bodies.Select(b => b.Gen).SequenceEqual([0, 2]) &&
            h.Bodies[1].Mesh == null && h.Settings.GetProperty("reach").GetDouble() == .9 && f.Truncation == null, f.Truncation ?? "");

        var b0 = f.Body(0);
        var skin = b0.Skin!;
        bool bones = b0.Bones.Count == 4 && b0.MainBones == 3 && b0.Race == 1 && b0.Stages.SequenceEqual(FixtureWriter.Stages[0]);
        for (int b = 0; b < 4; b++)
            bones &= b0.Bones[b].Name == FixtureWriter.Names[b] && b0.Bones[b].Parent == FixtureWriter.Parents[b] &&
                b0.Bones[b].Skeleton == (b < 3 ? 0 : 1) && Same(FixtureWriter.Bind(b), b0.Bones[b].Bind) &&
                (b < 3) == (b0.Bones[b].Local != null) && b0.Bones[b].BindFrom == "skin";
        bones &= b0.Bones[3].ParentName == "spine";
        bool slots = skin.Slots.Count == 5;
        for (int s = 0; s < 5; s++)
            slots &= skin.Slots[s].Name == FixtureWriter.Slots[s].Name && skin.Slots[s].Bone == FixtureWriter.Slots[s].Bone &&
                (FixtureWriter.SlotBind(s) is { } bind ? Same(bind, skin.Slots[s].Bind) : skin.Slots[s].Bind == null);
        check("fixture bones and slots", bones && slots, "");

        bool arrays = skin.Vertices == m.Rest.Length && skin.Triangles == m.Triangles.Length / 3 && skin.Pieces == 2 &&
            skin.Rest.SequenceEqual(m.Rest) && skin.Normal.SequenceEqual(m.Normal) && skin.SlotIndices.SequenceEqual(m.Slot) &&
            skin.Weights.SequenceEqual(m.Weight) && skin.Kind.SequenceEqual(m.Kind) && skin.Area.SequenceEqual(m.Area) &&
            skin.ArmSide.SequenceEqual(m.ArmSide) && skin.OwnSkin.SequenceEqual(m.OwnSkin) && skin.Model.SequenceEqual(m.Model) &&
            skin.Point.SequenceEqual(m.Point) && skin.Weld.SequenceEqual(m.Weld) && skin.Piece.SequenceEqual(m.Piece) &&
            skin.TriangleCorners.SequenceEqual(m.Triangles) && skin.PieceSign.SequenceEqual(m.PieceSign) &&
            skin.PieceSheet.SequenceEqual(m.PieceSheet) && skin.ChecksumVertices.SequenceEqual(m.Checksum) &&
            skin.KindNames[2] == "cloak" && skin.Capsules.Count == 4 && skin.Capsules[1].Fit is { Y: .002f } &&
            skin.Capsules[0].Fit == null && skin.Capsules[1].A == new Vector3(0, -.15f, 0);
        check("fixture mesh arrays", arrays, $"{skin.Vertices} vertices, {skin.Triangles} triangles");

        var b2 = f.Body(2);
        bool records = b2.Skin == null && b2.Stages.Count == 3 && b0.Loaded == 4 && b2.Loaded == 3 && b2.ObjectIndex == 12;
        foreach (var (gen, list) in w.Records)
            for (int k = 0; k < list.Count; k++)
            {
                var floats = f.Body(gen).Record(k).Floats;
                records &= floats.Length == list[k].Length;
                for (int i = 0; records && i < floats.Length; i++) records &= Same(floats[i], list[k][i]);
                records &= f.Body(gen).Flags(k) == (FixtureFlags)FixtureWriter.FlagsAt(gen, gen == 0 ? k : k + 1);
            }
        var r1 = b0.Record(1);
        records &= r1.Frame == 1 && Same(FixtureWriter.RootAt(0, 1, "drawn"), r1.Root("drawn")) &&
            Same(FixtureWriter.BoneAt(0, 1, "out", 2), r1.Bone(b0.SlotOf("out"), 2)) && r1.Delta(2).M11 == 1.01f &&
            r1.Delta(2).M41 == .002f && r1.Delta(3) == Matrix4x4.Identity && r1.Has("solve") && !b0.Record(2).Has("solve") &&
            !b0.Record(2).InSync("drawn") && b0.Record(2).InSync("out") && b2.Record(0).Frame == 1 && !b2.Record(0).Has("solve");
        check("fixture records bit for bit", records, "");

        bool frames = f.Frames.Count == 4;
        for (int i = 0; frames && i < 4; i++)
        {
            var fr = f.Frames[i];
            frames &= fr.Frame == i && fr.RenderFrame == 1000 + i && fr.T == i / 60.0 && fr.Dt == 1 / 60f && fr.DtReal == .017f &&
                fr.Solve == FixtureWriter.Solve[i] && fr.Hands.SequenceEqual(FixtureWriter.HandSides[i]) &&
                fr.Bodies.SequenceEqual(i == 0 ? [new(0, 0)] : [new FixtureBodyRef(0, i), new(2, i - 1)]);
        }
        check("fixture frames", frames, "");

        var both = f.Hand(0, 1)!;
        var left = f.Hand(0, 0)!;
        var bare = f.Hand(1, 0)!;
        bool hands = f.Hands.Count == 4 && f.Hand(2, 0) == null && left.Hold == "7" && both.Hold == "8" && left.Zone == "3" &&
            left.ZoneName == "waist" && left.ZoneKind == "body" && left.Target == "self" && left.TargetGen == 0 &&
            left.Start!.Hit("asked.hit") == new FixtureHit(0, 3, new(.2f, .3f, .5f), 1) && left.Start.Hit("asked.slideHit") == null &&
            left.Start.Vertex("asked.vertex") == new FixtureVertexRef(0, 12) && left.Start.Float("weight") == .5f &&
            float.IsNaN(both.Aim!.Vector("surface").X) && left.Aim!.Vector("surface") == new Vector3(.05f, .3f, 0) &&
            left.Aim.Section("judged") == null && left.Seat!.Affine("handDelta").M42 == .02f &&
            left.Seat.Vector2("slope") == new Vector2(.1f, -.2f) &&
            left.Collar!.Quaternion("applied") == Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .05f) &&
            left.Written!.Transform("joints.collar")!.Value.T == new Vector3(.05f, 1.4f, 0) &&
            left.Written.Transform("joints.upper") == null && left.Rounds.Count == 2 && left.Rounds[1].Int("round") == 1 &&
            left.Swing!.Items("ask.capsules").Count == 1 && bare.Swing == null && bare.Written == null && bare.Rounds.Count == 0 &&
            left.End!.Hit("accepted.anchor")!.Sign == 1 && left.End.String("notes") == "landed";
        check("fixture hand records", hands, "");

        // The writer's skinned section against the loader's skinning of the same vertex at the pass stage.
        float pass = 0;
        foreach (var hand in f.Hands)
        {
            var record = b0.Record(hand.Frame);
            b0.TrySkin(b0.SkinMatrices(record, b0.SlotOf("solve")), 12, out var at, out var normal);
            var mine = hand.Skinned!.Section("atPass.askedVertex")!;
            pass = MathF.Max(pass, Vector3.Distance(at, mine.Vector("at")) + Vector3.Distance(normal, mine.Vector("normal")));
        }
        check("fixture skinned section matches the loader's skinning", pass <= 1e-5f, $"{pass:G3}");

        var sum = f.Verify();
        check("fixture checksum passes", sum.Passed && sum.Records == 4 && sum.Vertices == 4 * m.Checksum.Length, sum.ToString());

        // Into the library's types.
        var data = b0.ToBodyData();
        var origin = b0.Record(0).Root("out").T;
        var r0 = b0.Record(0);
        var pose = b0.Pose(r0, "out", data, origin);
        var mats = b0.SkinMatrices(r0, b0.SlotOf("out"));
        var placement = r0.Root("out");
        float blend = 0;
        for (int v = 0; v < skin.Vertices - 1; v++)
            if (b0.TrySkin(mats, v, out var p, out _))
                blend = MathF.Max(blend, Vector3.Distance(pose.Blend(v), placement.Apply(p) - origin));
        check("fixture BodyData pose skins like the spec", pose.IsComplete && data.Pieces[1].Mode == PieceMode.Barrier &&
            data.Pieces[1].Layer == Layer.Clothing && data.Reliable(0) && blend <= 2e-5f, $"{blend:G3}");

        // The cloak as hair: it stays out of the body, and of the solid made from it.
        for (int v = 0; v < skin.Vertices; v++)
            if (skin.Piece[v] == 1) skin.area[v] = 1;
        var bald = b0.ToBodyData();
        Array.Copy(m.Area, skin.area, skin.area.Length);
        check("fixture hair is left out of the body", bald.Pieces[1].Mode == PieceMode.Ignore && bald.Pieces[0].Mode == data.Pieces[0].Mode &&
            bald.Joined().Faces(0).Length == data.Joined().Faces(0).Length - data.Faces(1).Length, "");

        var snap = f.Snapshot(0, "out", _ => data, origin);
        var capsules = b0.Capsules(0);
        var caps = new CapsuleBody(snap, capsules);
        var rigid = new RigidSurface(snap);
        var mesh = new MeshReference(snap);
        b0.TrySkin(mats, m.Checksum[3], out var surface, out var outward);
        var ball = Sweep.Ball(placement.Apply(surface + .02f * outward) - origin);
        Part[] sheet = [new(0, 1, 0)];
        var exact = mesh.Query(ball);
        var capsule = caps.Query(ball, sheet);
        check("fixture snapshot serves the providers", snap.IsComplete && capsules.Length == 3 && exact.Gap > .012f &&
            exact.Gap < .021f && MathF.Abs(rigid.Query(ball).Gap - exact.Gap) < 1e-3f && capsule.Quality != Quality.Unavailable &&
            float.IsFinite(capsule.Gap), $"{exact} / {capsule}");
        check("fixture snapshot incomplete on stale or unread stages", !f.Snapshot(2, "drawn", _ => data, origin).IsComplete &&
            !f.Snapshot(2, "solve", _ => data, origin).IsComplete && f.Snapshot(1, "solve", _ => data, origin).IsComplete &&
            f.Snapshot(2, "drawn", _ => data, origin, allowStale: true).Bodies[0].IsComplete == false, "");
    }

    static void Broken(Action<string, bool, string> check, string root)
    {
        string good = Path.Combine(root, "good");
        string Copy(string name)
        {
            string to = Path.Combine(root, name);
            Directory.CreateDirectory(to);
            foreach (var file in Directory.GetFiles(good)) File.Copy(file, Path.Combine(to, Path.GetFileName(file)));
            return to;
        }
        string? Error(string folder)
        {
            try
            {
                using var f = Fixture.Load(folder);
                return null;
            }
            catch (FixtureException e)
            {
                return e.Message;
            }
        }
        void Edit(string folder, string file, string from, string to)
        {
            string path = Path.Combine(folder, file), text = File.ReadAllText(path);
            if (!text.Contains(from)) throw new InvalidOperationException($"{file} has no '{from}'");
            File.WriteAllText(path, text.Replace(from, to));
        }

        // One bone of one frame changed: the checksum must name that frame.
        string bone = Copy("bone");
        using (var f = Fixture.Load(bone))
        {
            var b0 = f.Body(0);
            long at = (long)b0.Layout.Bytes + (b0.Layout.BonesOffset + (b0.SlotOf("out") * 4 + 1) * 10) * 4;
            f.Dispose();
            using var stream = new FileStream(Path.Combine(bone, "pose-0.bin"), FileMode.Open, FileAccess.ReadWrite);
            stream.Position = at;
            var x = new byte[4];
            stream.ReadExactly(x);
            stream.Position = at;
            stream.Write(BitConverter.GetBytes(BitConverter.ToSingle(x) + .01f));
        }
        using (var f = Fixture.Load(bone))
        {
            var sum = f.Verify();
            check("fixture checksum fails on one changed bone", !sum.Passed && sum.Gen == 0 && sum.Frame == 1 && sum.Worst > 1e-3f,
                sum.ToString());
        }

        // A recording cut short: the pose file inside its last record, frames.jsonl inside its last line.
        string cut = Copy("cut");
        using (var stream = new FileStream(Path.Combine(cut, "pose-0.bin"), FileMode.Open)) stream.SetLength(stream.Length - 10);
        string framesPath = Path.Combine(cut, "frames.jsonl"), text = File.ReadAllText(framesPath);
        File.WriteAllText(framesPath, text[..(text.TrimEnd('\n').LastIndexOf('\n') + 20)]);
        using (var f = Fixture.Load(cut))
            check("fixture truncated last frame loads the rest", f.Frames.Count == 3 && f.Truncation != null &&
                f.Hands.Count == 3 && f.Body(0).Loaded == 3 && f.Body(2).Loaded == 2 && f.Verify() is { Passed: true, Records: 3 },
                f.Truncation ?? "not truncated");
        string poseCut = Copy("posecut");
        using (var stream = new FileStream(Path.Combine(poseCut, "pose-2.bin"), FileMode.Open)) stream.SetLength(stream.Length - 4);
        using (var f = Fixture.Load(poseCut))
            check("fixture short pose file cuts the frame", f.Frames.Count == 3 && f.Truncation!.Contains("pose-2.bin"), f.Truncation ?? "");

        string version = Copy("version");
        Edit(version, "header.json", "\"version\": 1", "\"version\": 2");
        var error = Error(version);
        check("fixture wrong version fails", error != null && error.Contains("header.json") && error.Contains("version"), error ?? "");

        string missing = Copy("missing");
        File.Delete(Path.Combine(missing, "body-0.bin"));
        error = Error(missing);
        check("fixture missing file fails", error != null && error.Contains("body-0.bin") && error.Contains("missing"), error ?? "");
        string noHeader = Copy("noheader");
        File.Delete(Path.Combine(noHeader, "header.json"));
        error = Error(noHeader);
        check("fixture without header fails", error != null && error.StartsWith("header.json"), error ?? "");

        string count = Copy("count");
        Edit(count, "body-0.json", "\"count\": 4", "\"count\": 5");
        error = Error(count);
        check("fixture bad bone count fails", error != null && error.Contains("body-0.json") && error.Contains("bones.list"), error ?? "");
        string extra = Copy("extra");
        File.AppendAllText(Path.Combine(extra, "pose-2.bin"), new string('x', 8));
        error = Error(extra);
        check("fixture oversized pose file fails", error != null && error.StartsWith("pose-2.bin"), error ?? "");
        string records = Copy("records");
        Edit(records, "header.json", "\"records\": 4", "\"records\": 5");
        error = Error(records);
        check("fixture records count mismatch fails", error != null && error.StartsWith("body-0.json") && error.Contains("records"), error ?? "");
        string vertices = Copy("vertices");
        Edit(vertices, "body-0.json", "\"vertices\": 63", "\"vertices\": 64");
        error = Error(vertices);
        check("fixture bad vertex count fails", error != null && error.Contains("body-0.json") && error.Contains("count"), error ?? "");
        string record = Copy("record");
        Edit(record, "frames.jsonl", "\"gen\":0,\"record\":2", "\"gen\":0,\"record\":3");
        error = Error(record);
        check("fixture out-of-order record fails", error != null && error.Contains("frames.jsonl line 3"), error ?? "");
        string hand = Copy("negative-hand");
        Edit(hand, "hands.jsonl", "\"frame\":0,\"side\":1", "\"frame\":-1,\"side\":1");
        error = Error(hand);
        check("fixture negative hand frame names its line and field", error != null &&
            error.Contains("hands.jsonl line 2") && error.Contains("frame"), error ?? "");
    }

    // ---- `-- fixture <folder>`: what a real recording holds and whether it is usable ----

    public static int Describe(string folder)
    {
        using var f = Fixture.Load(folder);
        var h = f.Header;
        Console.WriteLine($"{h.Format} v{h.Version} \"{h.Label}\" by {h.WriterName} {h.WriterVersion}, started {h.StartedUtc}");
        Console.WriteLine($"frames {h.Frames} ({f.Frames.Count} loaded), seconds {h.Seconds:F3}, stop: {h.StopReason}; " +
            $"caps {h.CapsSeconds} s / {h.CapsMegabytes} MB, hit {h.CapsHit}; {h.Files.Count} files");
        Console.WriteLine(f.Truncation ?? "complete");
        foreach (var b in f.Bodies)
        {
            Console.WriteLine($"gen {b.Gen} {b.Role} object {b.ObjectIndex} race {b.Race}: {b.Bones.Count} bones ({b.MainBones} main), " +
                $"stages {string.Join(",", b.Stages)}, records {b.Loaded} loaded / {b.Complete} whole / {b.Entry.Records} listed, " +
                $"record {b.Layout.Floats} floats");
            if (b.Skin is { } s)
                Console.WriteLine($"  skin: {s.Vertices} vertices, {s.Triangles} triangles, {s.Pieces} pieces, {s.Slots.Count} slots " +
                    $"({s.Slots.Count(x => x.Bone < 0)} unrecorded), {s.Capsules.Count} capsules, {s.ChecksumVertices.Count} checksum vertices");
            else Console.WriteLine("  no skin");
            var perStage = b.Stages.Select(stage => $"{stage} {Enumerable.Range(0, b.Loaded).Count(k => (b.Flags(k) & FixtureStage.Read(stage)) != 0)}");
            Console.WriteLine($"  stages read: {string.Join(", ", perStage)}");
            var flags = Enum.GetValues<FixtureFlags>().Where(x => x != 0)
                .Select(x => $"{x} {Enumerable.Range(0, b.Loaded).Count(k => (b.Flags(k) & x) != 0)}");
            Console.WriteLine($"  flags: {string.Join(", ", flags)}");
        }
        var sections = new (string Name, Func<FixtureHand, bool> Has)[] {
            ("start", x => x.Start != null), ("aim", x => x.Aim != null), ("seat", x => x.Seat != null),
            ("collar", x => x.Collar != null), ("swing", x => x.Swing != null), ("rounds", x => x.Rounds.Count > 0),
            ("written", x => x.Written != null), ("end", x => x.End != null), ("skinned", x => x.Skinned != null) };
        Console.WriteLine($"hands: {f.Hands.Count} records, left {f.Hands.Count(x => x.Side == 0)}, right {f.Hands.Count(x => x.Side == 1)}, " +
            $"targets {string.Join(", ", f.Hands.GroupBy(x => x.Target).Select(g => $"{g.Key} {g.Count()}"))}; sections " +
            string.Join(", ", sections.Select(s => $"{s.Name} {f.Hands.Count(s.Has)}")));
        var clock = Stopwatch.StartNew();
        var sum = f.Verify();
        Console.WriteLine($"checksum {sum} ({clock.ElapsedMilliseconds} ms)");

        var cache = new Dictionary<int, BodyData>();
        foreach (int frame in f.Frames.Count == 0 ? Array.Empty<int>() : new[] { 0, f.Frames.Count - 1 }.Distinct().ToArray())
        {
            clock.Restart();
            var holder = f.Frames[frame].Bodies.Select(b => f.Body(b.Gen)).FirstOrDefault(b => b.Skin != null);
            if (holder == null)
            {
                Console.WriteLine($"frame {frame}: no body with a mesh");
                continue;
            }
            BodyData Data(FixtureBody body) => cache.TryGetValue(body.Gen, out var d) ? d : cache[body.Gen] = body.ToBodyData();
            var record = f.Record(frame, holder.Gen)!;
            var origin = record.Root(FixtureStage.Out).T;
            var snap = f.Snapshot(frame, FixtureStage.Out, Data, origin);
            long body = clock.ElapsedMilliseconds;
            var skin = holder.Skin!;
            int piece = Enumerable.Range(0, skin.Pieces).MaxBy(p => Enumerable.Range(0, skin.Triangles).Count(t => skin.TrianglePiece(t) == p));
            var data = Data(holder);
            Part[] others = [.. snap.Bodies.ToArray().SelectMany(pose => Enumerable.Range(0, pose.Body.Pieces.Length)
                .Where(p => pose.Actor != holder.ObjectIndex || p != piece)
                .SelectMany(p => pose.Body.BoneRegions.ToArray().Distinct().Select(r => new Part(pose.Actor, p, r))))];
            clock.Restart();
            var rigid = new RigidSurface(snap);
            long rigidMs = clock.ElapsedMilliseconds;
            clock.Restart();
            var caps = new CapsuleBody(snap, holder.Capsules(piece));
            long capsMs = clock.ElapsedMilliseconds;
            clock.Restart();
            var mesh = new MeshReference(snap);
            long meshMs = clock.ElapsedMilliseconds;
            var mats = holder.SkinMatrices(record, holder.SlotOf(FixtureStage.Out));
            int vertex = skin.ChecksumVertices.Count > 0 ? skin.ChecksumVertices[0] : skin.Triangle(0).A;
            holder.TrySkin(mats, vertex, out var at, out var normal);
            var root = record.Root(FixtureStage.Out);
            var ball = Sweep.Ball(root.Apply(at + .02f * normal) - origin);
            Console.WriteLine($"frame {frame} out: snapshot {(snap.IsComplete ? "complete" : "INCOMPLETE")}, {snap.Bodies.Length} bodies " +
                $"({body} ms with BodyData); builds: rigid {rigidMs} ms, capsules {capsMs} ms, mesh reference {meshMs} ms");
            Console.WriteLine($"  2 cm out from vertex {vertex}: rigid {rigid.Query(ball)}; mesh {mesh.Query(ball)}; " +
                $"capsules on piece {piece} {caps.Query(ball, others)}");
        }
        bool real = RealBody.Table(f) & RealPoints.Table(f, own: true, every: false);
        return sum.Passed && real ? 0 : 1;
    }
}
