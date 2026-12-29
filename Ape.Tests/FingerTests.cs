using Ape;
using Ape.Posing;
using System.Numerics;

static class FingerTests
{
    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok) => check("fingers: " + name, ok, "");
        float[] widths = [.1f, .4f, 1.2f], rows = [1, 4, 3, -2, 8, 10], row = [0, 0];
        foreach (float width in new[] { .03f, .2f, .4f, .63f, 2f })
        {
            var i = width <= widths[1] ? 0 : 1;
            var a = MathF.Log(widths[i]);
            var t = Math.Clamp((MathF.Log(width) - a) / (MathF.Log(widths[i + 1]) - a), 0, 1);
            HandShapes.Sample(widths, rows, 2, width, true, row);
            Check($"log width {width}", Enumerable.Range(0, 2).All(k =>
                MathF.Abs(row[k] - (rows[i * 2 + k] + (rows[i * 2 + k + 2] - rows[i * 2 + k]) * t)) < 1e-6f));
        }
        HandShapes.Sample(widths, rows, 2, .25f, false, row);
        Check("linear width", MathF.Abs(row[0] - 2) < 1e-6f && MathF.Abs(row[1] - 1) < 1e-6f);
        foreach (var side in new[] { MotionSide.Left, MotionSide.Right })
            Check($"direction and roll on the posed {side} hand", Apply(side));
        Wrap(Check);
        Patch(Check);
    }

    // The old frame used the joint's direction first, then as much of the across vector as was square to it.
    static Matrix4x4 Basis(Vector3 across, Vector3 along)
    {
        var n = Vector3.Normalize(along);
        var f = Vector3.Normalize(across - n * Vector3.Dot(across, n));
        var s = Vector3.Cross(f, n);
        return new(f.X, f.Y, f.Z, 0, n.X, n.Y, n.Z, 0, s.X, s.Y, s.Z, 0, 0, 0, 0, 1);
    }

    static bool Apply(MotionSide side)
    {
        var idle = PosingTests.Read.Value.Idle;
        var hand = HandRig.For(idle.Rig, side)!;
        var rest = idle.Rig.RestModel();
        var start = idle.Pose;
        var way = new Vector3[start.Length];
        var across = new Vector3[start.Length];
        foreach (var chain in hand.Chains)
            foreach (var b in chain.Bones)
            {
                way[b] = new(1, .2f * (b % 4), .3f);
                across[b] = new(.1f, -.3f, side == MotionSide.Left ? -1 : 1);
            }
        var moves = new ReachMove[15];
        int count = HandShapes.Apply(hand, start, way, across, moves);
        if (count != hand.Chains.Sum(c => c.Bones.Length)) return false;
        var line = rest[hand.Chains[1].Bones[0]].Position - rest[hand.Chains[^1].Bones[0]].Position;
        var k = 0;
        foreach (var chain in hand.Chains)
        {
            var bones = chain.Bones;
            var carried = Quaternion.Identity;
            for (int i = 0; i < bones.Length; i++)
            {
                int b = bones[i];
                var now = Quaternion.Normalize(carried * start[b].Rotation * Quaternion.Inverse(rest[b].Rotation));
                var axis = i + 1 < bones.Length ? rest[bones[i + 1]].Position - rest[b].Position : rest[b].Position - rest[bones[i - 1]].Position;
                var along = i + 1 < bones.Length ? Vector3.Transform(start[bones[i + 1]].Position - start[b].Position, carried) : Vector3.Transform(axis, now);
                var unit = Vector3.Normalize(axis);
                var roll = Vector3.Transform(line - unit * Vector3.Dot(line, unit), now);
                var matrix = Matrix4x4.Transpose(Basis(roll, along)) * Basis(across[b], way[b]);
                var turn = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(matrix));
                if (moves[k].Bone != b || moves[k].Translation != default || !(MathF.Abs(Quaternion.Dot(moves[k++].Rotation, turn)) > .999999f))
                    return false;
                carried = Quaternion.Normalize(turn * carried);
            }
        }
        moves[0] = new(-1, default, default);
        return HandShapes.Apply(hand, start, way, across, moves.AsSpan(0, count - 1)) == 0 && moves[0].Bone == -1;
    }

    static void Wrap(Action<string, bool> check)
    {
        var a = new Vector3(.01f, .02f, .03f);
        var b = a + new Vector3(.04f, 0, 0);
        var c = b + new Vector3(.025f, .008f, 0);
        MotionTransform[] joints = [MotionTransform.Identity with { Position = a }, MotionTransform.Identity with { Position = b },
            MotionTransform.Identity with { Position = c }];
        var hinge = Vector3.UnitZ;
        var distal = Vector3.Normalize(new(.1f, .6f, .8f));
        FingerConstraint[] bends = [new(0, hinge, -1, 1, 45 * MathF.PI / 180), new(1, distal, -1, 1, 55 * MathF.PI / 180)];
        var drawn = Matrix4x4.CreateScale(1.05f, .9f, 1.1f) * Matrix4x4.CreateTranslation(.004f, .002f, -.01f);
        var samples = new FingerSample[6];
        int n = HandShapes.Samples(joints, 0, 1, 2, .004f, missing: .8f, extension: .9f, midpoints: false, samples);
        samples[n++] = new(0, Vector3.Zero, .2f); // The knuckle would block every turn.
        foreach (float y in new[] { .055f, .019f, .18f })
        {
            var plane = new Below(y);
            float Gap(float t)
            {
                var ra = Quaternion.CreateFromAxisAngle(hinge, t * 45 * MathF.PI / 180);
                var rb = Quaternion.CreateFromAxisAngle(Vector3.Normalize(Vector3.Transform(distal, ra)), (t < 0 ? t * .25f : t) * 55 * MathF.PI / 180);
                var pivot = a + Vector3.Transform(b - a, ra);
                float At(Vector3 p) => plane.Gap(Vector3.Transform(pivot + Vector3.Transform(a + Vector3.Transform(p - a, ra) - pivot, rb), drawn)) - .004f;
                return MathF.Min(At(b), MathF.Min(At(c), At(c + Vector3.Normalize(c - b) * Vector3.Distance(b, c) * .9f)));
            }
            float target = OldWrap(Gap);
            foreach (int fps in new[] { 30, 60, 144 })
            {
                var actual = HandShapes.Curl(samples.AsSpan(0, n), joints, bends, drawn, plane, -.35f, 1, 12, 6, .1f, 1f / fps);
                float expected = .1f + (target - .1f) * (1 - MathF.Exp(-1f / fps * (target < .1f ? 22 : 10)));
                check($"drawn curl at {y} m and {fps} fps", n == 4 && MathF.Abs(actual - expected) < 1e-5f);
            }
        }
        float Held(float height, float previous = float.NaN) => HandShapes.CurlTarget(samples.AsSpan(0, n), joints, bends, drawn,
            new Below(height), -.35f, 1, 12, 6, resting: previous);
        var atRest = Held(.055f);
        check("a finger stays put as contact measurements fluctuate", Held(.056f, atRest) == atRest && Held(.054f, atRest) == atRest);
        check("the same grip opens when pressed and closes on a retreating surface",
            Held(.045f, atRest) < atRest && Held(.065f, atRest) > atRest);
        check("a new grip searches without its old seat", Held(.056f) > atRest);
        // A trapped pad near the hinge barely moves as the finger turns.
        FingerSample[] trapped = [new(0, new(.003f, 0, 0), .014f)];
        float Pinned(float previous) => HandShapes.CurlTarget(trapped, joints, bends, Matrix4x4.Identity,
            new Below(.025f), -.35f, 1, 12, 6, resting: previous);
        check("a blocked finger keeps the better resting curl instead of the search's first angle",
            Pinned(-.125f) == -.125f && Pinned(float.NaN) > -.125f);
        check("a blocked finger ignores changes within the contact tolerance", Pinned(.65f) == .65f);
        check("a blocked finger still opens to relieve pressure", Pinned(1) < 0 && Held(-.01f, atRest) < -.1f);
        Span<ReachMove> moves = stackalloc ReachMove[2];
        var first = Quaternion.CreateFromAxisAngle(hinge, -.2f * bends[0].Share);
        var last = Quaternion.CreateFromAxisAngle(Vector3.Normalize(Vector3.Transform(distal, first)), -.05f * bends[1].Share);
        check("replay the carried tip at a quarter bend when opening", HandShapes.CurlMoves(bends, -.2f, moves) == 2 &&
            moves[0].Bone == 0 && moves[1].Bone == 1 && Quaternion.Dot(first, moves[0].Rotation) > .999999f && Quaternion.Dot(last, moves[1].Rotation) > .999999f);
        var patch = new HandPatch([a, b, c], [Vector3.UnitY, Vector3.UnitY, Vector3.UnitY], .04f, stackalloc int[6]);
        var shown = HandShapes.Curl(samples.AsSpan(0, n), joints, bends, drawn, patch, -.35f, 1, 12, 6, 0, .02f);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 10; i++)
            shown = HandShapes.Curl(samples.AsSpan(0, n), joints, bends, drawn, patch, -.35f, 1, 12, 6, shown, .02f);
        check("a finger on a prepared patch allocates nothing", float.IsFinite(shown) && GC.GetAllocatedBytesForCurrentThread() == before);
        bends[0] = new(0, hinge, -2, 2, .45f);
        bends[1] = new(1, hinge, -2, 2, .55f);
        check("reverse the hinge without posing the hand", HandShapes.CurlAxis(-hinge, b - a, Vector3.UnitY) == hinge);
        foreach (var tip in new[] { -1, 2 })
        {
            n = HandShapes.Samples(joints, 0, 1, tip, .0075f, missing: .6f, extension: .8f, midpoints: true, samples, straightMissing: true);
            var tube = new AxialSurface(a + new Vector3(.052f, .051f, 0), Vector3.UnitZ, .02f, 0, 0, 0, -.01f, float.PositiveInfinity);
            float Clear(float angle)
            {
                var p = a + Vector3.Transform(b - a, Quaternion.CreateFromAxisAngle(hinge, angle * .45f));
                var q = tip < 0 ? p + (p - a) * .6f : p + Vector3.Transform(c - b, Quaternion.CreateFromAxisAngle(hinge, angle));
                var end = q + (q - p) * .8f;
                float least = 1;
                foreach (var v in new[] { (a + p) / 2, p, (p + q) / 2, q, (q + end) / 2, end })
                {
                    var off = v - tube.At;
                    var along = Vector3.Dot(off, tube.Axis);
                    if (along >= tube.From) least = MathF.Min(least, (off - tube.Axis * along).Length() - tube.Radius - .0075f);
                }
                return least;
            }
            float lo = -.5f, hi = 1.9f;
            if (Clear(lo) >= 0)
            {
                if (Clear(hi) >= 0) lo = hi;
                else for (int i = 0; i < 7; i++)
                {
                    float mid = (lo + hi) / 2;
                    if (Clear(mid) >= 0) lo = mid; else hi = mid;
                }
            }
            var curl = HandShapes.Curl(samples, joints, bends, Matrix4x4.Identity, tube, -.5f, 1.9f, 0, 7, .2f, .02f, linearRate: 16);
            check($"six samples with {(tip < 0 ? "two" : "three")} joints", n == 6 && MathF.Abs(curl - (.2f + (lo - .2f) * .32f)) < 1e-5f);
        }
    }

    readonly record struct Below(float Height) : IPointGap
    {
        public float Gap(Vector3 point) => Height - point.Y;
    }

    static float OldWrap(Func<float, float> gap)
    {
        static float At(int i) => -.35f + (1f - -.35f) * i / 12;
        static float Refine(Func<float, float> gap, float clear, float blocked)
        {
            for (int i = 0; i < 6; i++)
            {
                float mid = (clear + blocked) / 2;
                if (gap(mid) >= 0) clear = mid; else blocked = mid;
            }
            return clear;
        }
        int start = (int)MathF.Round(12 * .35f / 1.35f);
        float target = At(start), best = gap(target);
        if (best >= 0)
        {
            for (int k = start + 1; k <= 12; k++)
            {
                float next = At(k), d = gap(next);
                if (d < 0) return Refine(gap, At(k - 1), next);
                if (d < best) (target, best) = (next, d);
            }
        }
        else for (int k = start - 1; k >= 0; k--)
        {
            float next = At(k), d = gap(next);
            if (d >= 0) return Refine(gap, next, At(k + 1));
            if (d > best + .001f) (target, best) = (next, d);
        }
        return target;
    }

    static void Patch(Action<string, bool> check)
    {
        var tube = new AxialSurface(Vector3.Zero, Vector3.UnitZ, .02f, .2f, .019f, .01f, -.3f, .3f) { MinimumRadius = .002f };
        foreach (float z in new[] { -.25f, -.04f, .02f, .29f })
        {
            float r = MathF.Max(.002f, Math.Clamp(.02f + .2f * z, .02f - .019f, .02f + .01f));
            check($"taper at {z} m", MathF.Abs(tube.Gap(new(.03f, 0, z)) - (.03f - r)) < 1e-6f);
        }
        check("outside the axial cut", float.IsPositiveInfinity(tube.Gap(Vector3.UnitZ)));

        var points = Enumerable.Range(-4, 9).Select(i => new Vector3(i * .004f, 0, 0)).ToArray();
        var normals = points.Select(p => Vector3.Normalize(new Vector3(p.X * 80, 1, 0))).ToArray();
        var patch = new HandPatch(points, normals, .04f, new int[64]);
        foreach (var p in new[] { new Vector3(.007f, -.008f, 0), new(.007f, .01f, 0), new(.007f, .045f, 0) })
        {
            var nearest = Enumerable.Range(0, points.Length).OrderBy(i => Vector3.DistanceSquared(points[i], p)).Take(5).ToArray();
            var off = p - nearest.Aggregate(Vector3.Zero, (sum, i) => sum + points[i]) / 5;
            var normal = Vector3.Normalize(nearest.Aggregate(Vector3.Zero, (sum, i) => sum + normals[i]));
            float old = off.LengthSquared() > .04f * .04f ? off.Length() : Vector3.Dot(off, normal);
            check($"nearest five at {p.Y} m", MathF.Abs(HandSeat.Gap(points, normals, p, .04f) - old) < 1e-6f && MathF.Abs(patch.Gap(p) - old) < 1e-6f);
        }
        check("ignore the reverse side at an edge", HandSeat.Principal([.. points, default], [.. normals, -Vector3.UnitY],
            default, Vector3.UnitY, .03f, out var face, out var along, out var round) &&
            face.Y > .99f && MathF.Abs(along.X) > .99f && round > .3f);
        float[] scratch = new float[points.Length];
        check("lower fifth in a band", HandSeat.Band(points, default, Vector3.UnitY, .03f, .07f, .2f, scratch, out var width) && MathF.Abs(width - .004f) < 1e-6f);
        check("a sparse side gives no width", !HandSeat.Band(points, default, Vector3.UnitY, .03f, .005f, .2f, scratch, out _));
        float want = .003f, have = .002f;
        var fit = Math.Clamp(1.4f * Math.Clamp(1 + .45f * ((want - have) / MathF.Max(want, .004f)), .88f, 1.15f), .5f, 2.2f);
        check("width feedback", HandSeat.CorrectWidth(1.4f, have, want, .45f, new(.88f, 1.15f), new(.5f, 2.2f), minimum: .004f) == fit);
        var section = Enumerable.Range(0, 8).Select(i => new Vector3(.01f + (i % 2 == 0 ? .02f : -.02f), i < 4 ? .01f : 0, 0)).ToArray();
        check("weighted section", HandSeat.Ring(section, default, Vector3.UnitY, .02f, out var centre, out var radius) &&
            Vector3.Distance(centre, new(.01f, .002f, 0)) < 1e-6f && MathF.Abs(radius - .02f) < 1e-6f);
    }
}
