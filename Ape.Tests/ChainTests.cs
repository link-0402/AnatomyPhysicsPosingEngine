using Ape;
using Ape.Posing;
using System.Numerics;

static class ChainTests
{
    static readonly Vector3 X = Vector3.UnitX, Y = Vector3.UnitY, Z = Vector3.UnitZ;
    static bool Near(Vector3 a, Vector3 b) => Vector3.Distance(a, b) < 1e-5f;

    public static void Run(Action<string, bool, string> check)
    {
        var a = new Sweep(default, Y, .1f, .1f);
        var b = new Sweep(.15f * X + .25f * Y, .15f * X + 2 * Y, .1f, .1f);
        check("separation: parallel overlap, coincident points and finite ends",
            Near(Clearance.Separate(a, b, Z, .1f), .05f * X) &&
            Near(Clearance.Separate(Sweep.Ball(Y, .1f), Sweep.Ball(Y, .1f), Z, .03f), .03f * Z) &&
            Near(Clearance.Separate(a, Sweep.Ball(Y * 1.15f, .1f), Z, 1), .05f * Y), "");
        Vector3[] radii = [.01f * Z, .18f * Z, .07f * Y], errors = [.05f * Y, .02f * Y, -.012f * Z];
        float[] weights = [1, .7f, .25f];
        float torque = 0, leverage = 0, soft = .24f * .21f;
        for (int i = 0; i < radii.Length; i++)
        {
            var tangent = Vector3.Cross(-X, radii[i]);
            torque += Vector3.Dot(tangent, errors[i]) * weights[i];
            leverage += tangent.LengthSquared();
        }
        float expected = Math.Clamp(.8f * torque / (leverage + soft * soft), 0, 16 * MathF.PI / 180);
        check("chain: only torque is weighted", MathF.Abs(PinSolver.FitAxis(-X, radii, errors, weights, soft, .8f,
            16 * MathF.PI / 180) - expected) < 1e-6f, "");

        Vector3[] line = [default, .5f * Z, Z];
        Span<Quaternion> turns = stackalloc Quaternion[2];
        bool ok = PinSolver.BendAt(line, .75f, Y, .75f * Z, .1f, [.08f, .2f], turns);
        var end = Vector3.Transform(line[1], turns[0]) + Vector3.Transform(.25f * Z, turns[1] * turns[0]);
        check("chain: a held point between joints observes reach and joint limits", ok && end.Y > 0 &&
            Vector3.Distance(end, .75f * Z) <= .1001f && turns[0].W >= MathF.Cos(.04f) - 1e-6f &&
            turns[1].W >= MathF.Cos(.1f) - 1e-6f, "");
        check("chain: the first link can be pinned", PinSolver.BendAt(line, 1, Y, default, 0, [0, .3f], turns)
            && turns[0] == Quaternion.Identity && turns[1] != Quaternion.Identity, "");
        var pull = -.04f * X;
        var part = Quaternion.CreateFromAxisAngle(-X, .1f);
        var joint = Vector3.Transform(line[1], part);
        var tip = joint + Vector3.Transform(Vector3.Transform(line[2], part) - joint, part);
        var spot = Vector3.Lerp(joint, tip, .5f) + .01f * Y;
        float missing = MathF.Acos(Vector3.Dot(Vector3.Normalize(spot), Y));
        check("chain: a single pull uses the already bent line and its offset",
            PinSolver.BendAt(line, .75f, Y, default, 0, -.2f * X, .01f * Y, .14f, 1, ref pull) &&
            Near(pull, -X * (.04f + .14f * missing)), "");
        Vector3[] path = [default, .5f * X, .5f * X + .5f * Y];
        var corner = .5f * X;
        var radius = .45f * .5f;
        var middle = Vector3.Lerp(Vector3.Lerp(corner - X * radius, corner, .5f), Vector3.Lerp(corner, corner + Y * radius, .5f), .5f);
        check("chain: quadratic corner capped by its neighbours, then straight on",
            Near(PinSolver.PathPoint(path, 1, .5f), middle) && Near(PinSolver.PathPoint(path, 1, 1.25f), corner + .75f * Y), "");
        turns.Fill(Quaternion.Identity);
        Span<float> kept = stackalloc float[2];
        ok = PinSolver.FollowPath(path, 0, [0, .5f, 1], [0, .5f, .65f], 1, line, turns, kept);
        check("chain: carry the tip around each pivot before shortening", ok && Near(line[1], corner) &&
            Near(line[2], corner + .15f * Y) && Near(Vector3.Transform(Z, turns[1]), Y) &&
            kept[0] == 1 && MathF.Abs(kept[1] - .3f) < 1e-6f, "");
        var saved = line[1];
        check("chain: invalid mapping writes nothing", !PinSolver.FollowPath(path, 0, [0, .5f, 1],
            [0, .5f, float.NaN], 1, line, turns, kept) && saved == line[1], "");
        foreach (float distance in new[] { 0f, .0001f })
        {
            turns.Fill(Quaternion.Identity);
            line = [default, Z, 2 * Z];
            ok = PinSolver.FollowPath([default, Z], 0, [0, 1, 2], [0, distance, 1 + distance], 1, line, turns, kept);
            check($"chain: shortening to {distance} carries the rest of the chain", ok && kept[0] == .02f && kept[1] == 1 &&
                Near(line[1], .02f * Z) && Near(line[2], 1.02f * Z) && turns[0] == Quaternion.Identity, "");
        }
        Arcs(check);
    }

    static void Arcs(Action<string, bool, string> check)
    {
        const float degree = MathF.PI / 180;
        var shape = new ArcBend(-Y, 40 * degree, RootDown: 10 * degree, RootFade: .34f);
        Vector3[] rest = [default, Z * .1f, Z * .2f];
        float[] lengths = [.11f, .1f], radii = [.01f, .01f, .01f];
        var obstacle = .11f * Z - .02f * Y;
        Sweep[] obstacles = [Sweep.Ball(obstacle)];
        Span<Vector3> result = stackalloc Vector3[3];
        // A constant span literal in the loop loads a field handle on each call in Debug.
        ReadOnlySpan<float> fractions = stackalloc float[] { 0, 1 };
        float was = float.NaN;
        bool ok = PinSolver.ClearArc(rest, lengths, radii, obstacles, -Y, 1.2f, result, shape, fractions, [], ref was, out var clear);
        // The middle and end of the first link, followed by a vertical last link.
        bool Free(float angle)
        {
            Vector3 p = .11f * (Z * MathF.Cos(angle) - Y * MathF.Sin(angle));
            return Vector3.Distance(p * .5f, obstacle) >= .01f && Vector3.Distance(p, obstacle) >= .01f &&
                Vector3.Distance(p - .05f * Y, obstacle) >= .01f && Vector3.Distance(p - .1f * Y, obstacle) >= .01f;
        }
        float blocked = 10 * degree;
        while (blocked > -40 * degree && !Free(blocked - 6 * degree)) blocked -= 6 * degree;
        float first = blocked - 6 * degree;
        while (blocked - first > .25f * degree)
        {
            float mid = (blocked + first) * .5f;
            if (Free(mid)) first = mid; else blocked = mid;
        }
        check("arc: first clear bracket, then a quarter degree", ok && clear && MathF.Abs(was - first) < 1e-5f &&
            Near(result[1], .11f * (Z * MathF.Cos(first) - Y * MathF.Sin(first))) && Near(result[2], result[1] - .1f * Y), "");
        float last = was;
        long start = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 10; i++)
            ok &= PinSolver.ClearArc(rest, lengths, radii, obstacles, -Y, 1.2f, result, shape, fractions, [], ref was, out clear);
        long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
        check("arc: resume from the last angle without allocating", ok && clear && MathF.Abs(last - was) < .25f * degree &&
            bytes == 0, $"{bytes} B");

        was = float.NaN;
        ok = PinSolver.ClearArc(rest[..2], [.12f], radii[..2], [Sweep.Ball(.12f * Z)], -Y, 1.25f, result,
            new(-Y, 1), [], [], ref was, out clear);
        check("arc: stretching into an obstacle must raise the link", ok && clear && was < 0 &&
            Vector3.Distance(result[1], .12f * Z) >= .01f, "");
        ok = PinSolver.ClearArc(rest[..2], [.1f], radii[..2], [Sweep.Ball(.1f * Z + .02f * Y)], -Y, 1, result,
            new(-Y, 0), [], [.02f, .02f], ref was, out clear);
        check("arc: keeping existing contact with an offset is allowed", ok && clear && Near(result[1], rest[1]), "");
    }
}
