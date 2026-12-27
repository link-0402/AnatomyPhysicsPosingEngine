using Ape;
using Ape.Posing;
using System.Numerics;

/// <summary>A hand's palm frame and the ways its joints are set on a moving pose, on the recorded rig.</summary>
static class HandPoseTests
{
    static readonly PoseRig Rig = PosingTests.Read.Value.Idle.Rig;
    static readonly MotionTransform[] Rest = Rig.RestModel();
    const float Rad = MathF.PI / 180;

    public static void Run(Action<string, bool, string> check)
    {
        foreach (var side in new[] { MotionSide.Left, MotionSide.Right })
        {
            void Check(string name, float off, float most) => check($"hand pose: {name}, {side}", off <= most, $"{off:G3}");
            var hand = HandRig.For(Rig, side)!;
            float frame = 0, pads = 0, turns = 0, local = 0, loosened = 0, aimed = 0, hinges = 0;
            for (int i = 0; i < 90; i++)
            {
                var pose = Swayed(hand, i);
                frame = MathF.Max(frame, Frame(side, pose));
                pads = MathF.Max(pads, Pads(hand, pose, i));
                turns = MathF.Max(turns, Turns(hand, pose, i));
                local = MathF.Max(local, Local(hand, pose, i));
                loosened = MathF.Max(loosened, Loosened(hand, i));
                aimed = MathF.Max(aimed, Aimed(hand, pose, i));
                hinges = MathF.Max(hinges, Hinges(side, i));
            }
            Check("the palm's axes and a point there and back", frame, 1e-5f);
            Check("a joint's way and pad in degrees", pads, .05f);
            Check("turns from rest relative to the wrist in degrees", turns, .05f);
            Check("absolute local rotations in degrees", local, .05f);
            Check("a loosened shape", loosened, 1e-5f);
            Check("each joint and the tip on the line to its point in degrees", aimed, .05f);
            Check("a thumb's turn, level and hinges", hinges, 1e-4f);
        }
        check("hand pose: nothing written for a buffer that is too short or a wrong count", Refuses(), "");
        check("hand pose: a missing palm gives none", PalmFrame.From(MotionSide.Left, default, Vector3.UnitX, Vector3.UnitX, 2 * Vector3.UnitX) == default &&
            PalmFrame.Facing(MotionSide.Left, Vector3.UnitX, Vector3.UnitX, .1f) == default && PalmFrame.Across(MotionSide.Right, default, Vector3.UnitX, 0, .1f) == default, "");
        var measured = FingerMeasure.From(HandFinger.Index, new(.9f, 0, .2f), new(1.3f, 0, .2f), new(1.5f, 0, .2f));
        var bend = new FingerBend(new(20, 50, 80), 6);
        check("hand pose: a fingertip by its links' ways as by their bends", Vector3.Distance(measured.At(bend, 3),
            measured.Tip(FingerBend.Way(20, 6), FingerBend.Way(50, 6), FingerBend.Way(80, 6))) < 1e-6f, "");
        var at = new Vector3(.1f, 1.2f, 0);
        check("hand pose: a wrist kept within reach", ArmPlacer.Within(at, at + new Vector3(0, -.4f, .3f), .25f) is var near &&
            Vector3.Distance(near, at + new Vector3(0, -.2f, .15f)) < 1e-6f && ArmPlacer.Within(at, near, .3f) == near && ArmPlacer.Within(at, at, 0) == at, "");
        check("hand pose: no garbage", Garbage() == 0, "");
    }

    /// <summary>The whole arm turned and every finger bent and rolled some way, different each time.</summary>
    static MotionTransform[] Swayed(HandRig hand, int i)
    {
        var local = Rig.Bones.Select(b => b.Reference).ToArray();
        void Turn(int bone, Quaternion by) => local[bone] = local[bone] with { Rotation = Quaternion.Normalize(local[bone].Rotation * by) };
        Turn(hand.Wrist, Quaternion.CreateFromYawPitchRoll(MathF.Sin(i * .2f), .6f * MathF.Cos(i * .13f), 1.2f * MathF.Sin(i * .07f)));
        foreach (var chain in hand.Chains)
            for (int k = 0; k < chain.Bones.Length; k++)
                Turn(chain.Bones[k], Quaternion.CreateFromAxisAngle(chain.BendAxes[k], .7f + .5f * MathF.Sin(i * .3f + k + (int)chain.Finger)) *
                    Quaternion.CreateFromYawPitchRoll(.1f * MathF.Sin(i * .11f), 0, .15f * MathF.Cos(i * .17f)));
        return MotionMath.ModelSpace(Rig, local);
    }

    static MotionTransform[] Replayed(MotionTransform[] start, ReadOnlySpan<ReachMove> moves)
    {
        var model = (MotionTransform[])start.Clone();
        foreach (var move in moves)
        {
            var pivot = model[move.Bone].Position;
            for (int b = move.Bone; b < model.Length; b++)
                if (b == move.Bone || PinChains.IsBelow(Rig, b, move.Bone))
                    model[b] = model[b] with { Position = pivot + Vector3.Transform(model[b].Position - pivot, move.Rotation), Rotation = Quaternion.Normalize(move.Rotation * model[b].Rotation) };
        }
        return model;
    }

    static float Degrees(Quaternion a, Quaternion b)
    {
        var q = Quaternion.Inverse(a) * b;
        return 2 * MathF.Atan2(new Vector3(q.X, q.Y, q.Z).Length(), MathF.Abs(q.W)) / Rad;
    }

    static float Degrees(Vector3 a, Vector3 b) => MathF.Atan2(Vector3.Cross(a, b).Length(), Vector3.Dot(a, b)) / Rad;

    static int Of(string name, MotionSide side) => MotionMath.Index(Rig)[name + (side == MotionSide.Left ? "_l" : "_r")];

    static PalmFrame Palm(MotionSide side, MotionTransform[] pose) => PalmFrame.From(side, pose[Of("j_te", side)].Position, pose[Of("j_naka_a", side)].Position,
        pose[Of("j_hito_a", side)].Position, pose[Of("j_ko_a", side)].Position);

    static float Frame(MotionSide side, MotionTransform[] pose)
    {
        var palm = Palm(side, pose);
        var rest = PalmRest.From(side, pose[Of("j_te", side)].Position, pose[Of("j_naka_a", side)].Position, pose[Of("j_hito_a", side)].Position, pose[Of("j_ko_a", side)].Position);
        float off = Vector3.Distance(palm.Y, rest.Normal) + Vector3.Distance(palm.X * palm.Length, rest.Along) + MathF.Max(0, -palm.Point(pose[Of("j_hito_a", side)].Position).Z);
        var p = new Vector3(.8f, .3f, -.2f);
        off += Vector3.Distance(palm.Point(palm.ModelPoint(p)), p) + Vector3.Distance(palm.Direction(palm.ModelDirection(p)), p);
        var same = PalmFrame.Facing(side, palm.X, palm.Y, palm.Length).Reaching(p, palm.ModelPoint(p));
        off += Vector3.Distance(same.Wrist, palm.Wrist) + Vector3.Distance(same.Z, palm.Z);
        // Across an axis the fingers lean toward its end by the slant, the end on the index side.
        var across = PalmFrame.Across(side, palm.Z, palm.Y, 15, palm.Length);
        return off + Vector3.Distance(across.X, palm.X * MathF.Cos(15 * Rad) + palm.Z * MathF.Sin(15 * Rad)) + Vector3.Distance(across.Y, palm.Y);
    }

    static (Vector3[] Ways, Vector3[] Pads) Shape(HandRig hand, PalmFrame palm, int i)
    {
        var (ways, pads) = (new Vector3[Rest.Length], new Vector3[Rest.Length]);
        foreach (var chain in hand.Chains)
            for (int k = 0; k < chain.Bones.Length; k++)
            {
                var way = Vector3.Normalize(new Vector3(1, .3f + .5f * k + .2f * MathF.Sin(i * .1f), .1f * MathF.Cos(i * .2f + (int)chain.Finger)));
                var pad = new Vector3(-.6f, 1, chain.Finger == HandFinger.Thumb ? -.7f : .05f);
                ways[chain.Bones[k]] = palm.ModelDirection(way);
                pads[chain.Bones[k]] = palm.ModelDirection(pad - way * Vector3.Dot(way, pad));
            }
        return (ways, pads);
    }

    static Matrix4x4 Basis(Vector3 f, Vector3 n)
    {
        n = Vector3.Normalize(n);
        f = Vector3.Normalize(f - n * Vector3.Dot(f, n));
        var s = Vector3.Cross(f, n);
        return new(f.X, f.Y, f.Z, 0, n.X, n.Y, n.Z, 0, s.X, s.Y, s.Z, 0, 0, 0, 0, 1);
    }

    static float Pads(HandRig hand, MotionTransform[] pose, int i)
    {
        var (ways, pads) = Shape(hand, Palm(hand.Side, pose), i);
        var moves = new ReachMove[15];
        int count = HandShapes.ApplyPads(hand, pose, ways, pads, moves);
        if (count != hand.Chains.Sum(c => c.Bones.Length)) return float.NaN;
        var now = Replayed(pose, moves.AsSpan(0, count));
        // Each bone's own way and pad, straight from the resting skeleton.
        var rest = Palm(hand.Side, Rest);
        float off = 0;
        foreach (var chain in hand.Chains)
            for (int k = 0; k < chain.Bones.Length; k++)
            {
                int b = chain.Bones[k];
                var way = Vector3.Normalize(k + 1 < chain.Bones.Length ? Rest[chain.Bones[k + 1]].Position - Rest[b].Position : Rest[b].Position - Rest[chain.Bones[k - 1]].Position);
                var pad = chain.Finger == HandFinger.Thumb ? rest.Y * .25f - rest.Z : rest.Y;
                pad = Vector3.Normalize(pad - way * Vector3.Dot(way, pad));
                var turn = Quaternion.CreateFromRotationMatrix(Matrix4x4.Transpose(Basis(way, pad)) * Basis(ways[b], pads[b]));
                off = MathF.Max(off, Degrees(now[b].Rotation, Quaternion.Normalize(turn) * Rest[b].Rotation));
            }
        return off;
    }

    static float Turns(HandRig hand, MotionTransform[] pose, int i)
    {
        var turns = new Quaternion[Rest.Length];
        int skipped = hand.Chains[2].Bones[1];
        foreach (var chain in hand.Chains)
            foreach (int b in chain.Bones)
                if (b != skipped) turns[b] = Quaternion.CreateFromYawPitchRoll(.3f * MathF.Sin(i + b), .2f, 1.1f * MathF.Cos(i * .1f + b));
        var moves = new ReachMove[15];
        int count = HandShapes.ApplyTurns(hand, Rest, pose, turns, moves);
        if (count != hand.Chains.Sum(c => c.Bones.Length) - 1) return float.NaN;
        var now = Replayed(pose, moves.AsSpan(0, count));
        var carry = pose[hand.Wrist].Rotation * Quaternion.Inverse(Rest[hand.Wrist].Rotation);
        float off = 0;
        foreach (var chain in hand.Chains)
            for (int k = 0; k < chain.Bones.Length; k++)
            {
                int b = chain.Bones[k];
                // The joint left out keeps its own local turn.
                var want = b == skipped ? now[chain.Bones[0]].Rotation * Quaternion.Inverse(pose[chain.Bones[0]].Rotation) * pose[b].Rotation : carry * turns[b] * Rest[b].Rotation;
                off = MathF.Max(off, Degrees(now[b].Rotation, want));
            }
        return off;
    }

    static float Local(HandRig hand, MotionTransform[] pose, int i)
    {
        var shape = HandShapes.Targets(Rig, hand, new("fist", .3f * MathF.Sin(i)), tips: true);
        var local = new Quaternion[Rest.Length];
        foreach (var (bone, turn) in shape) local[bone] = turn;
        var moves = new ReachMove[15];
        var now = Replayed(pose, moves.AsSpan(0, HandShapes.ApplyLocal(hand, pose, local, moves)));
        return shape.Max(t => Degrees(Quaternion.Inverse(now[Rig.Bones[t.Key].Parent].Rotation) * now[t.Key].Rotation, t.Value));
    }

    static float Loosened(HandRig hand, int i)
    {
        var palm = Palm(hand.Side, Rest);
        var (ways, _) = Shape(hand, palm, i);
        var was = (Vector3[])ways.Clone();
        HandShapes.Loosen(hand, ways, palm.X, .45f);
        float off = 0;
        foreach (var chain in hand.Chains)
        {
            if (chain.Finger == HandFinger.Thumb) { off += chain.Bones.Sum(b => Vector3.Distance(was[b], ways[b])); continue; }
            // Every bend that is left is the same share of the one before.
            off = MathF.Max(off, MathF.Abs(Degrees(palm.X, ways[chain.Bones[0]]) - .45f * Degrees(palm.X, was[chain.Bones[0]])) * Rad * .01f);
            for (int k = 1; k < chain.Bones.Length; k++)
                off = MathF.Max(off, MathF.Abs(Degrees(ways[chain.Bones[k - 1]], ways[chain.Bones[k]]) - .45f * Degrees(was[chain.Bones[k - 1]], was[chain.Bones[k]])) * Rad * .01f);
        }
        return off;
    }

    static float Aimed(HandRig hand, MotionTransform[] pose, int i)
    {
        var palm = Palm(hand.Side, pose);
        float off = 0;
        foreach (var chain in hand.Chains)
        {
            var points = new Vector3[chain.Bones.Length];
            for (int k = 0; k < points.Length; k++) points[k] = palm.ModelPoint(new(1.4f + .3f * k, .3f + .25f * k * k + .1f * MathF.Sin(i * .2f), .1f));
            var moves = new ReachMove[15];
            int count = HandShapes.AimAt(hand, pose, chain.Finger, points, moves);
            if (count != points.Length) return float.NaN;
            var now = Replayed(pose, moves.AsSpan(0, count));
            for (int k = 0; k < points.Length; k++)
            {
                int b = chain.Bones[k];
                var way = k + 1 < points.Length ? now[chain.Bones[k + 1]].Position - now[b].Position
                    : Vector3.Transform(Vector3.Transform(Rest[b].Position - Rest[chain.Bones[k - 1]].Position, Quaternion.Inverse(Rest[b].Rotation)), now[b].Rotation);
                off = MathF.Max(off, Degrees(way, points[k] - now[b].Position));
            }
        }
        return off;
    }

    static float Hinges(MotionSide side, int i)
    {
        Vector3 U(Vector3 v) => Vector3.Normalize(v);
        Quaternion R(Vector3 axis, float degrees) => Quaternion.CreateFromAxisAngle(axis, degrees * Rad);
        var n = U(new Vector3(.2f * MathF.Sin(i * .3f), 1, .1f));
        var f = U(Vector3.Cross(n, U(new Vector3(.3f, .2f * MathF.Cos(i * .2f), 1))));
        var thumb = U(new Vector3(.7f, .3f * MathF.Sin(i * .1f), -.6f));
        var tip = U(thumb + new Vector3(.1f, .3f, .1f));
        var mirror = side == MotionSide.Left ? -1f : 1f;

        var lift = U(Vector3.Cross(thumb, n));
        var turn = R(n, 12 * mirror) * R(lift, -7) * R(thumb, 20 * mirror);
        float off = MathF.Abs(1 - MathF.Abs(Quaternion.Dot(turn, HandShapes.ThumbTurn(side, thumb, n, 12, -7, 20))));

        var level = thumb - n * Vector3.Dot(thumb, n);
        var outward = U(level - f * Vector3.Dot(level, f));
        off += Vector3.Distance(U(f * MathF.Cos(40 * Rad) + outward * MathF.Sin(40 * Rad)), HandShapes.ThumbLevel(thumb, n, f, 40));

        var towards = U(n - thumb * Vector3.Dot(n, thumb));
        var second = U(-(towards * .79f + Vector3.Cross(thumb, towards) * .61f * -mirror));
        if (Vector3.Dot(Vector3.Transform(tip, Quaternion.CreateFromAxisAngle(second, .3f)) - tip, n) < 0) second = -second;
        var hinges = HandShapes.ThumbHinges(side, thumb, tip, n, new(.79f, .61f), 25);
        off += Vector3.Distance(hinges.First, Vector3.Transform(lift, R(thumb, 25 * mirror))) + Vector3.Distance(hinges.Second, second);

        // Turned about its hinge the link passes through the axis' line.
        Vector3 root = new(.01f, .02f, 0), joint = root + thumb * .05f, at = new(.03f, .08f * MathF.Cos(i * .05f), -.05f);
        var hinge = HandShapes.HingeOnto(root, joint, at, f, .9f);
        var end = joint + (joint - root) * .9f;
        var before = end - at - f * Vector3.Dot(end - at, f);
        var after = root + Vector3.Transform(end - root, Quaternion.CreateFromAxisAngle(hinge, .02f)) - at;
        after -= f * Vector3.Dot(after, f);
        return off + MathF.Abs(Vector3.Dot(hinge, thumb)) + MathF.Max(0, after.Length() - before.Length()) + (HandShapes.HingeOnto(root, joint, end, f, .9f) == default ? 0 : 1);
    }

    static bool Refuses()
    {
        var hand = HandRig.For(Rig, MotionSide.Left)!;
        var pose = Swayed(hand, 3);
        var turns = Enumerable.Repeat(Quaternion.Identity, Rest.Length).ToArray();
        var moves = new ReachMove[3];
        moves[0] = new(-1, default, default);
        var points = new Vector3[4];
        return HandShapes.ApplyTurns(hand, Rest, pose, turns, moves) == 0 && HandShapes.ApplyLocal(hand, pose, turns, moves) == 0 &&
            HandShapes.ApplyTurns(hand, Rest, pose, turns.AsSpan(0, 5), new ReachMove[15]) == 0 &&
            HandShapes.AimAt(hand, pose, HandFinger.Middle, points, moves) == 0 && moves[0].Bone == -1;
    }

    static long Garbage()
    {
        var hand = HandRig.For(Rig, MotionSide.Right)!;
        var pose = Swayed(hand, 1);
        var palm = Palm(MotionSide.Right, pose);
        var (ways, pads) = Shape(hand, palm, 1);
        var turns = new Quaternion[Rest.Length];
        foreach (var chain in hand.Chains) foreach (int b in chain.Bones) turns[b] = Quaternion.Identity;
        var moves = new ReachMove[15];
        var points = new Vector3[hand.Chains[1].Bones.Length];
        long bytes = 0;
        for (int i = 0; i < 20; i++)
        {
            if (i == 10) bytes = GC.GetAllocatedBytesForCurrentThread();
            HandShapes.ApplyPads(hand, pose, ways, pads, moves);
            HandShapes.ApplyTurns(hand, Rest, pose, turns, moves);
            HandShapes.ApplyLocal(hand, pose, turns, moves);
            HandShapes.Loosen(hand, ways, palm.X, .5f);
            HandShapes.AimAt(hand, pose, HandFinger.Index, points, moves);
            HandShapes.ThumbHinges(MotionSide.Right, Vector3.UnitX, Vector3.UnitX, Vector3.UnitY, Vector2.One);
        }
        return GC.GetAllocatedBytesForCurrentThread() - bytes;
    }
}
