using Ape;
using System.Numerics;

// Open skins against truths the providers never compute. A closed polyhedron winds once inside, and
// the faces cut out for a hole wind like the flat disc on the same rim (outside the lens between
// them), so an open sphere's winding number is [inside, below the rim] - disc solid angle / 4 pi.
// The disc's solid angle is integrated numerically in double, apart from any mesh.
static class OpenSurface
{
    const float R = .1f;
    static readonly Matrix4x4 I = Matrix4x4.Identity;

    public static void Run(Action<string, bool, string> check)
    {
        // The integrator against the closed form on the axis.
        double axis = Disc(new(0, .02f, 0), .07, .05), closed = 2 * Math.PI * (1 - .05 / Math.Sqrt(.05 * .05 + .05 * .05));
        check("open: disc solid angle integrates to the closed form on the axis", Math.Abs(axis - closed) < 1e-5,
            $"{axis:F7} / {closed:F7}");

        // A sphere with the cap above 45 degrees cut away, and a capsule with a hole at its top.
        var (sphere, sphereRim) = Holed(0, 18);
        Score(check, "sphere with a hole", sphere, p => (p.Length() < R ? 1 : 0), sphereRim);
        var (capsule, capsuleRim) = Holed(.08f, 18);
        Score(check, "capsule with a hole", capsule,
            p => Vector3.Distance(p, new(0, Math.Clamp(p.Y, -.08f, .08f), 0)) < R ? 1 : 0, capsuleRim);

        Slit(check);
        Overlap(check);
        Sweeps(check, sphere, sphereRim);
        Masked(check);
        Fold(check);
        Seam(check);
    }

    // A cut loop like the right shoulder's: tilted 8 degrees off X, with a slot whose two walls lie
    // 0.4 mm apart in the loop's plane and 10 mm apart across it, the walls' sides swapped as seen
    // along X. Two cones over the loop make the solid, one per region; loop vertices alternate bones
    // so that the cut runs exactly along the loop.
    static void Fold(Action<string, bool, string> check)
    {
        var tilt = 8 * MathF.PI / 180;
        var n = new Vector3(MathF.Cos(tilt), MathF.Sin(tilt), 0);
        var e = Vector3.UnitZ;
        var g = new Vector3(n.Y, -n.X, 0);
        var centre = new Vector3(0, 1, 0);
        Vector3 At(float s, float t, float h) => centre + s * e + t * g + h * n;
        const float r = .05f, d = .0002f, h = .005f;
        var loop = new List<Vector3>();
        for (int k = 0; k < 48; k++)
        {
            if (k == 24)
            {
                // The slot, at angle pi: in along the upper wall, round the tip, out along the lower one.
                loop.AddRange([At(-r, d, 0), At(-.03f, d, h), At(-.01f, d, h), At(-.008f, 0, 0), At(-.01f, -d, -h), At(-.03f, -d, -h),
                    At(-r, -d, 0)]);
                continue;
            }
            var (sin, cos) = MathF.SinCos(k * MathF.Tau / 48);
            loop.Add(At(r * cos, r * sin, 0));
        }
        int m = loop.Count, low = m, high = m + 1;
        var vertices = loop.Concat([centre - .06f * n, centre + .06f * n]).ToArray();
        var faces = new List<Triangle>();
        for (int i = 0; i < m; i++)
        {
            int a = i, b = (i + 1) % m;
            // Rotations that give each face the region of its cone under the dominant-bone rule.
            faces.Add(i % 2 == 0 ? new(a, low, b) : new(b, a, low));
            faces.Add(i % 2 == 0 ? new(b, high, a) : new(a, b, high));
        }
        var body = new BodyData([new("lower", -1, I), new("upper", -1, I)], vertices,
            Enumerable.Range(0, vertices.Length).Select(i => new Influence[] { new(i == low ? 0 : i == high ? 1 : i % 2, 1) }).ToArray(),
            [new("fold")], [faces.ToArray()], [0, 1]);

        // Seen along X the slot's walls cross; across the area vector they do not.
        int Crossings(Func<Vector3, (double, double)> project)
        {
            var ring = Enumerable.Range(0, m).Select(i => { var (u, v) = project(loop[i]); return new RegionSplit.Corner(i, u, v); }).ToList();
            int count = 0;
            for (int i = 0; i < m; i++)
                for (int j = i + 2; j < m; j++)
                {
                    if (i == 0 && j == m - 1) continue;
                    RegionSplit.Corner a = ring[i], b = ring[(i + 1) % m], c = ring[j], q = ring[(j + 1) % m];
                    if (RegionSplit.Turn(a, b, c) * RegionSplit.Turn(a, b, q) <= 0 && RegionSplit.Turn(c, q, a) * RegionSplit.Turn(c, q, b) <= 0)
                        count++;
                }
            return count;
        }
        int alongX = Crossings(p => (p.Y, p.Z)), across = Crossings(p => (Vector3.Dot(p, e), Vector3.Dot(p, g)));

        var split = body.Split(0);
        var reference = ReferenceSplit.Build(body, 0);
        static string[] Key(IEnumerable<Triangle> cap) => cap.Select(t =>
        {
            int[] c = [t.A, t.B, t.C];
            int k = Array.IndexOf(c, c.Min());
            return $"{c[k]},{c[(k + 1) % 3]},{c[(k + 2) % 3]}";
        }).Order().ToArray();
        bool caps = split.Pairs.Length == 1 && split.Pairs[0].Valid && reference.Cuts.Count == 1 && reference.Cuts[0].Valid &&
            Key(split.Pairs[0].Cap).SequenceEqual(Key(reference.Cuts[0].Cap)) && split.Pairs[0].Cap.Length == m - 2;
        check("open: a cut loop folded as seen along its axis is capped across its area vector, live and reference alike",
            body.Reliable(0) && alongX > 0 && across == 0 && caps,
            $"crossings along X {alongX}, across the area vector {across}; live {split.Pairs.Select(p => $"{p.Valid} cap {p.Cap.Length}").FirstOrDefault()}, " +
            $"reference {reference.Cuts.Select(c => $"{c.Valid} cap {c.Cap.Count()}").FirstOrDefault()}");

        // With either cone excluded, the providers agree near the cap.
        var scene = Scene(body);
        var mesh = new MeshReference(scene);
        var rigid = new RigidSurface(scene);
        bool ok = true;
        string detail = "";
        foreach (var region in new[] { 0, 1 })
            foreach (var p in new[] { centre + .01f * n, centre - .01f * n, centre + .03f * e, centre + .1f * n })
            {
                Part[] exclude = [new(1, 0, region)];
                var a = rigid.Query(Sweep.Ball(p), exclude);
                var b = mesh.Query(Sweep.Ball(p), exclude);
                // Live may stay undecided where the reference decides; it may never contradict it.
                ok &= a.Quality == Quality.Unknown || (a.Quality == b.Quality && MathF.Abs(a.Gap - b.Gap) <= a.Error + b.Error + 1e-6f);
                ok &= rigid.OpenEdges(1, 0, exclude, false) == 0;
                detail += $"{a.Quality}/{b.Quality} ";
            }
        check("open: the folded cut's caps give the same answers live and offline", ok, detail);
    }

    // A patch with vertices of its own along its border, as rendering seams have. Turned over, it
    // makes the winding number lie on both sides of it, so the skin must not pass for a solid.
    static void Seam(Action<string, bool, string> check)
    {
        var globe = Synthetic.Globes((default, new(.12f, .30f, .11f)));
        BodyData Patched(bool turned)
        {
            var at = globe.Positions.ToArray().ToList();
            var twin = new Dictionary<int, int>();
            int Twin(int v)
            {
                if (twin.TryGetValue(v, out int t)) return t;
                at.Add(at[v]);
                return twin[v] = at.Count - 1;
            }
            var faces = globe.Faces(0).ToArray().Select(t =>
            {
                if (at[t.A].Z + at[t.B].Z + at[t.C].Z < .18f) return t;
                var (a, b, c) = (Twin(t.A), Twin(t.B), Twin(t.C));
                return turned ? new Triangle(a, c, b) : new Triangle(a, b, c);
            }).ToArray();
            return new BodyData(globe.Bones.ToArray(), at.ToArray(), [.. at.Select(_ => new Influence[] { new(0, 1) })], [new("patched")], [faces]);
        }
        var limb = new Sweep(new(-.1f, 0, .06f), new(.1f, 0, .06f), .022f, .03f);
        var sound = Patched(false);
        var turned = Patched(true);
        IBodyClearance[] All(BodyData body) => [new RigidSurface(Scene(body)), new MeshReference(Scene(body)), new PointSurface(Scene(body))];
        var good = All(sound).Select(p => p.Query(limb).Quality).ToArray();
        var bad = All(turned).Select(p => p.Query(limb).Quality).ToArray();
        check("open: a patch turned over behind a rendering seam makes the skin unreliable, a sound seam does not", sound.Reliable(0) &&
            !turned.Reliable(0) && good.All(q => q == Quality.ProvenInside) && bad.All(q => q == Quality.Unknown),
            $"sound {string.Join(" ", good)}, turned {string.Join(" ", bad)}");
    }

    // ---- Meshes ----

    // A sphere of radius R, or a capsule with straight half length `half`, along Y. Faces wind outward.
    // Rings run up the body; a face's indices run up the meridian, then around Y.
    static (List<Vector3> V, List<Triangle> F, List<int> Rings) Round(float half, int rings = 24, int sides = 48)
    {
        var v = new List<Vector3> { new(0, -half - R, 0) };
        var f = new List<Triangle>();
        var starts = new List<int>();
        void Ring(float y, float r)
        {
            int row = v.Count;
            starts.Add(row);
            for (int j = 0; j < sides; j++)
            {
                var (sin, cos) = MathF.SinCos(j * MathF.Tau / sides);
                v.Add(new(r * cos, y, r * sin));
                int a = row + j, b = row + (j + 1) % sides;
                if (row == 1) f.Add(new(0, a, b));
                else
                {
                    f.Add(new(a - sides, a, b - sides));
                    f.Add(new(a, b, b - sides));
                }
            }
        }
        for (int i = 1; i < rings; i++)
        {
            float theta = -MathF.PI / 2 + i * MathF.PI / rings;
            var (sin, cos) = MathF.SinCos(theta);
            if (i == rings / 2 && half > 0) Ring(-half, R);
            Ring((theta < 0 ? -half : half) + R * sin, R * cos);
        }
        int top = v.Count;
        v.Add(new(0, half + R, 0));
        for (int j = 0; j < sides; j++) f.Add(new(top - sides + j, top, top - sides + (j + 1) % sides));
        return (v, f, starts);
    }

    readonly record struct RimCircle(float Y, float Radius);

    // Cut away every face above ring `ring` (counted from the bottom).
    static (BodyData Body, RimCircle Rim) Holed(float half, int ring, Func<Vector3, Influence[]>? weights = null,
        Bone[]? bones = null, int[]? regions = null)
    {
        var (v, f, rings) = Round(half);
        var at = v[rings[ring]];
        float y = at.Y;
        var kept = f.Where(t => MathF.Min(v[t.A].Y, MathF.Min(v[t.B].Y, v[t.C].Y)) < y - 1e-6f).ToArray();
        var body = new BodyData(bones ?? [new("root", -1, I)], [.. v], v.Select(weights ?? (_ => [new(0, 1)])).ToArray(),
            [new("open")], [kept], regions);
        return (body, new(y, new Vector2(at.X, at.Z).Length()));
    }

    static BodySnapshot Scene(BodyData body) =>
        new(new BodyPose(1, body, body.Bones.ToArray().Select(b => b.Reference).ToArray(), Vector3.One, I));

    // ---- Truth ----

    // The signed solid angle of the disc of radius a in the plane y = h, normal +Y, seen from p.
    static double Disc(Vector3 p, double h, double a)
    {
        const int radial = 240, around = 192;
        double dy = h - p.Y, qx = p.X, qz = p.Z, q2 = qx * qx + qz * qz, sum = 0;
        for (int i = 0; i < radial; i++)
        {
            double rho = (i + .5) * a / radial;
            for (int j = 0; j < around; j++)
            {
                var (sin, cos) = Math.SinCos((j + .5) * 2 * Math.PI / around);
                double d2 = rho * rho + q2 - 2 * rho * (qx * cos + qz * sin) + dy * dy;
                sum += rho / (d2 * Math.Sqrt(d2));
            }
        }
        return dy * sum * (a / radial) * (2 * Math.PI / around);
    }

    static double Truth(Vector3 p, Func<Vector3, int> inside, RimCircle rim) =>
        (p.Y < rim.Y ? inside(p) : 0) - Disc(p, rim.Y, rim.Radius) / (4 * Math.PI);

    // Points well away from the surface and the disc, where the faceted mesh and the circle agree.
    static IEnumerable<Vector3> Grid(float half, RimCircle rim)
    {
        for (float x = -.14f; x <= .141f; x += .02f)
            for (float y = -.14f - half; y <= .141f + half; y += .02f)
                for (float z = -.13f; z <= .131f; z += .026f)
                {
                    var p = new Vector3(x, y, z);
                    float surface = Vector3.Distance(p, new(0, Math.Clamp(p.Y, -half, half), 0)) - R;
                    float rho = new Vector2(x, z).Length();
                    if (MathF.Abs(surface) < .012f) continue;
                    if (MathF.Abs(y - rim.Y) < .015f && rho < rim.Radius + .015f) continue;
                    yield return p;
                }
    }

    enum Truthy { Outside, Inside, Ambiguous, Edge }

    static Truthy Class(double w) => Math.Abs(w) >= .76 ? Truthy.Inside : Math.Abs(w) <= .24 ? Truthy.Outside :
        Math.Abs(w) >= .26 && Math.Abs(w) <= .74 ? Truthy.Ambiguous : Truthy.Edge;

    // ---- Checks ----

    static void Score(Action<string, bool, string> check, string name, BodyData body, Func<Vector3, int> inside,
        RimCircle rim)
    {
        var scene = Scene(body);
        var mesh = new MeshReference(scene);
        var rigid = new RigidSurface(scene);
        float half = body.Positions.ToArray().Max(p => p.Y) - R;
        int points = 0, truthOff = 0, refWrong = 0, falseInside = 0, falseClear = 0, decidable = 0, decided = 0,
            ambiguous = 0, boundBroken = 0;
        double worstTruth = 0, worstBound = 0;
        foreach (var p in Grid(MathF.Max(0, half), rim))
        {
            points++;
            double truth = Truth(p, inside, rim), turns = mesh.Turns(1, 0, p, default, false);
            worstTruth = Math.Max(worstTruth, Math.Abs(truth - turns));
            if (Math.Abs(truth - turns) > .004) truthOff++;
            float w = rigid.WindingAt(1, 0, p, default, false, out float bound);
            worstBound = Math.Max(worstBound, Math.Abs(w - turns) - bound);
            if (!(Math.Abs(w - turns) <= bound + 1e-4)) boundBroken++;
            var side = Class(truth);
            var exact = mesh.Query(Sweep.Ball(p));
            var live = rigid.Query(Sweep.Ball(p));
            var want = side switch { Truthy.Inside => Quality.ProvenInside, Truthy.Outside => Quality.ProvenClear, _ => Quality.Unknown };
            if (side != Truthy.Edge && exact.Quality != want) refWrong++;
            if (side == Truthy.Ambiguous) ambiguous++;
            if (live.Quality == Quality.ProvenInside && side is not (Truthy.Inside or Truthy.Edge)) falseInside++;
            if (live.Quality == Quality.ProvenClear && side is not (Truthy.Outside or Truthy.Edge)) falseClear++;
            if (side is Truthy.Inside or Truthy.Outside)
            {
                decidable++;
                if (live.Quality == want) decided++;
            }
        }
        check($"open {name}: the reference winding number matches the disc truth", truthOff == 0 && points > 500,
            $"{points} points, worst {worstTruth:G3}");
        check($"open {name}: the reference decides by the band", refWrong == 0 && ambiguous > 10,
            $"{refWrong} wrong, {ambiguous} ambiguous by truth");
        int open = rigid.OpenEdges(1, 0, default, false) + rigid.OpenEdges(1, 0, default, true);
        check($"open {name}: the faces and rim cones the crossings count form a closed chain", open == 0, $"{open} uncancelled edges");
        check($"open {name}: the live bound holds against the exact sums", boundBroken == 0,
            $"{boundBroken} broken, worst excess {worstBound:G3}");
        check($"open {name}: live gives no false sign and decides what is clear", falseInside == 0 && falseClear == 0 &&
            decided >= decidable * .98, $"false inside {falseInside}, false clear {falseClear}, decided {decided}/{decidable}");
    }

    // A slit: the faces on one side of a meridian arc take duplicate vertices with their own bone, so
    // the live provider cannot merge them and keeps the slit as a rim whose two sides cancel.
    static void Slit(Action<string, bool, string> check)
    {
        var (v, f, rings) = Round(0);
        const int sides = 48;
        int count = v.Count;
        var twin = new Dictionary<int, int>();
        for (int r = 6; r <= 17; r++)
        {
            twin[rings[r]] = v.Count;
            v.Add(v[rings[r]]);
        }
        // Faces in the column between meridian sides-1 and meridian 0 take the twins of meridian 0.
        bool On(int i, int meridian) => i > 0 && i < count - 1 && (i - 1) % sides == meridian;
        var faces = f.Select(t =>
        {
            int[] c = [t.A, t.B, t.C];
            if (!c.Any(i => On(i, sides - 1)) || !c.Any(i => On(i, 0))) return t;
            int Map(int i) => twin.TryGetValue(i, out int j) ? j : i;
            return new Triangle(Map(t.A), Map(t.B), Map(t.C));
        }).ToArray();
        var body = new BodyData([new("a", -1, I), new("b", -1, I)], [.. v],
            Enumerable.Range(0, v.Count).Select(i => i >= v.Count - twin.Count ? new Influence[] { new(1, 1) } : [new(0, 1)]).ToArray(),
            [new("slit")], [faces]);
        var scene = Scene(body);
        var mesh = new MeshReference(scene);
        var rigid = new RigidSurface(scene);
        // Near the slit, on meridian 0 (+X): inside and outside by 5 mm.
        var probes = new[] { new Vector3(R - .005f, 0, 0), new Vector3(R - .005f, .03f, 0), new Vector3(R + .005f, 0, 0),
            new Vector3(0, 0, 0), new Vector3(.2f, 0, 0) };
        var want = new[] { Quality.ProvenInside, Quality.ProvenInside, Quality.ProvenClear, Quality.ProvenInside, Quality.ProvenClear };
        bool ok = body.Reliable(0) && !BodyData.Edges(faces).Entries.ToArray().All(e => e.Value.Count == 2);
        string detail = "";
        for (int i = 0; i < probes.Length; i++)
        {
            var a = rigid.Query(Sweep.Ball(probes[i]));
            var b = mesh.Query(Sweep.Ball(probes[i]));
            ok &= a.Quality == want[i] && b.Quality == want[i] && MathF.Abs(a.Gap - b.Gap) <= a.Error + b.Error + 1e-6f;
            detail += $"{a.Quality}/{b.Quality} ";
        }
        ok &= rigid.OpenEdges(1, 0, default, false) == 0;
        check("open: a slit sphere still winds once inside, by both providers, its chain closed", ok, detail);
    }

    // Two closed spheres overlapping in one piece and sharing no edge wind twice in the overlap.
    static void Overlap(Action<string, bool, string> check)
    {
        var (v, f, _) = Round(0);
        int n = v.Count;
        var vertices = v.Select(p => p + new Vector3(-.05f, 0, 0)).Concat(v.Select(p => p + new Vector3(.05f, 0, 0))).ToArray();
        var faces = f.Concat(f.Select(t => new Triangle(t.A + n, t.B + n, t.C + n))).ToArray();
        var body = new BodyData([new("root", -1, I)], vertices, vertices.Select(_ => new Influence[] { new(0, 1) }).ToArray(),
            [new("pair")], [faces]);
        var scene = Scene(body);
        var mesh = new MeshReference(scene);
        var rigid = new RigidSurface(scene);
        bool ok = body.Reliable(0) && Math.Abs(mesh.Turns(1, 0, default, default, false) - 2) < 1e-9 &&
            rigid.WindingAt(1, 0, default, default, false, out float bound) == 2 && bound == 0;
        string detail = "";
        foreach (var (p, want) in new[] { (Vector3.Zero, Quality.ProvenInside), (new Vector3(-.1f, 0, 0), Quality.ProvenInside),
            (new Vector3(.2f, 0, 0), Quality.ProvenClear) })
        {
            var a = rigid.Query(Sweep.Ball(p));
            var b = mesh.Query(Sweep.Ball(p));
            ok &= a.Quality == want && b.Quality == want && MathF.Abs(a.Gap - b.Gap) <= a.Error + b.Error + 1e-6f;
            detail += $"{a} / {b}; ";
        }
        check("open: two overlapping closed spheres wind twice and stay inside", ok, detail);
    }

    // Tapered sweeps around and through the hole, against dense reference balls: a live clear must
    // see every dense sample clear.
    static void Sweeps(Action<string, bool, string> check, BodyData body, RimCircle rim)
    {
        var scene = Scene(body);
        var mesh = new MeshReference(scene);
        var rigid = new RigidSurface(scene);
        var caps = new CapsuleBody(scene, [new(new(1, 0), 0, default, R, 0, default, R, .003f)]);
        var sweeps = new List<Sweep>();
        for (int k = 0; k < 24; k++)
        {
            var (s, c) = MathF.SinCos(k * MathF.Tau / 24);
            var side = new Vector3(c, 0, s);
            // From high above toward the rim, through the hole, past the sphere, and just over the rim.
            sweeps.Add(new(new Vector3(0, .3f, 0) + side * .05f, side * rim.Radius * (k % 3) * .5f + Vector3.UnitY * rim.Y, .002f, .006f));
            sweeps.Add(new(side * .25f + Vector3.UnitY * .12f, -side * .25f + Vector3.UnitY * .12f, .004f, .004f));
            sweeps.Add(new(side * .2f, side * .13f, .003f, .01f));
            sweeps.Add(new(side * (rim.Radius + .02f) + Vector3.UnitY * (rim.Y + .02f + .01f * (k % 4)), side * .2f, .005f, .002f));
        }
        int clear = 0, falseClear = 0, falseInside = 0, refFalse = 0;
        foreach (var sweep in sweeps)
        {
            var live = rigid.Query(sweep);
            var exact = mesh.Query(sweep);
            bool allClear = true, anyInside = false;
            for (int i = 0; i <= 300; i++)
            {
                float t = i / 300f;
                var q = mesh.Query(Sweep.Ball(Vector3.Lerp(sweep.A, sweep.B, t), float.Lerp(sweep.RadiusA, sweep.RadiusB, t)));
                allClear &= q.Quality == Quality.ProvenClear;
                anyInside |= q.Quality == Quality.ProvenInside;
            }
            if (live.Quality == Quality.ProvenClear) clear++;
            if (live.Quality == Quality.ProvenClear && !allClear) falseClear++;
            if (live.Quality == Quality.ProvenInside && !anyInside && exact.Quality != Quality.ProvenInside) falseInside++;
            if (exact.Quality == Quality.ProvenClear && !allClear) refFalse++;
        }
        check("open sweeps: no false clear against dense samples, live or reference", falseClear == 0 && falseInside == 0 &&
            refFalse == 0 && clear >= 24, $"{sweeps.Count} sweeps, {clear} live clear, false clear {falseClear}, " +
            $"false inside {falseInside}, reference false clear {refFalse}");

        var hole = Sweep.Ball(new(0, rim.Y, 0));
        var refined = new RefinedClearance(caps, rigid).Query(hole);
        check("open: an ambiguous finer answer flows through the composite unchanged",
            refined == rigid.Query(hole) && refined.Quality == Quality.Unknown, refined.ToString());
    }

    // The capsule split near its top into two regions, the hole in the upper one.
    static void Masked(Action<string, bool, string> check)
    {
        Bone[] bones = [new("lower", -1, I), new("upper", -1, I)];
        // The cut runs between two rings of different radii, so its zigzag projects to a simple polygon.
        var (body, rim) = Holed(.08f, 20, p => p.Y < .12f ? [new(0, 1)] : [new(1, 1)], bones, [0, 1]);
        var scene = Scene(body);
        var mesh = new MeshReference(scene);
        var rigid = new RigidSurface(scene);
        int points = 0, disagree = 0, missed = 0, boundBroken = 0, ambiguous = 0, open = 0;
        foreach (var exclude in new Part[][] { [new(1, 0, 0)], [new(1, 0, 1)] })
        {
            open += rigid.OpenEdges(1, 0, exclude, false) + rigid.OpenEdges(1, 0, exclude, true);
            foreach (var p in Grid(.08f, rim))
            {
                points++;
                var a = rigid.Query(Sweep.Ball(p), exclude);
                var b = mesh.Query(Sweep.Ball(p), exclude);
                if (b.Quality == Quality.Unknown) ambiguous++;
                if ((a.Quality is Quality.ProvenClear or Quality.ProvenInside) && a.Quality != b.Quality) disagree++;
                if ((b.Quality is Quality.ProvenClear or Quality.ProvenInside) && a.Quality != b.Quality) missed++;
                foreach (bool skin in new[] { false, true })
                {
                    float w = rigid.WindingAt(1, 0, p, exclude, skin, out float bound);
                    if (!(Math.Abs(w - mesh.Turns(1, 0, p, exclude, skin)) <= bound + 1e-4)) boundBroken++;
                }
            }
        }
        check("open masked capsule: live never contradicts the reference, bound holds",
            body.Split(0).Pairs.Length == 1 && body.Split(0).Pairs[0].Valid && disagree == 0 && boundBroken == 0 && open == 0 &&
            missed <= points / 50, $"{points} probes, {disagree} contradictions, {missed} decided by the reference only, " +
            $"{ambiguous} ambiguous, bound broken {boundBroken}, uncancelled chain edges {open}");
    }
}
