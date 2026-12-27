using System.Numerics;

namespace Ape.Posing;

public sealed partial class ArmGuide
{
    private int Index(int table, int x, int y, int z) => table * count + (x * ny + y) * nz + z;

    private Vector3 Grid(Vector3 at) => Vector3.Clamp((at - rig.Shoulder - first) / cell, Vector3.Zero,
        new(nx - 1.0001f, ny - 1.0001f, nz - 1.0001f));

    // The distance between two grips in cells.
    internal float Cells(Vector3 a, Vector3 b) => ((a - b) / cell).Length();

    private ReadOnlySpan<float> Corner(int table, Vector3 u, int corner)
    {
        int i = Index(table, (int)u.X + (corner & 1), (int)u.Y + (corner >> 1 & 1), (int)u.Z + (corner >> 2));
        return samples.AsSpan(i * Columns, Columns);
    }

    private bool Near(int table, Vector3 at)
    {
        var u = Vector3.Clamp((at - rig.Shoulder - first) / cell, Vector3.Zero, new(nx - 1, ny - 1, nz - 1));
        return (uint)table < sheets && valid[Index(table, (int)MathF.Round(u.X), (int)MathF.Round(u.Y), (int)MathF.Round(u.Z))] != 0;
    }

    private int Sheet(int previous, Vector3 grip, int fallback)
    {
        if (Near(previous, grip)) return previous;
        for (int i = 0; i < sheets; i++)
            if (Near(i, grip)) return i;
        return fallback;
    }

    /// <summary>Interpolated finger direction and palm normal, preferring the last sheet where it has a sample. Pass -1 to start.</summary>
    public (Vector3 Fingers, Vector3 Palm) Natural(Vector3 grip, int sheet)
    {
        if (!float.IsFinite(grip.LengthSquared())) return default;
        Span<float> row = stackalloc float[Columns];
        Look(Sheet(sheet, grip, 0), Grid(grip), null, row);
        return (new(row[8], row[9], row[10]), new(row[11], row[12], row[13]));
    }

    // Opposite elbows cancel. If none agrees, favour the least opposed instead.
    private void Look(int table, Vector3 u, Vector3? elbow, Span<float> row)
    {
        var t = u - new Vector3((int)u.X, (int)u.Y, (int)u.Z);
        Span<float> shares = stackalloc float[8], alike = stackalloc float[8];
        var most = 0;
        for (var i = 0; i < 8; i++)
        {
            shares[i] = ((i & 1) != 0 ? t.X : 1 - t.X) * ((i & 2) != 0 ? t.Y : 1 - t.Y) * ((i & 4) != 0 ? t.Z : 1 - t.Z);
            if (shares[i] > shares[most]) most = i;
        }
        static Vector3 Way(ReadOnlySpan<float> r) => new(r[5], r[6], r[7]);
        var reference = Unit(elbow ?? Way(Corner(table, u, most)));
        float sum = 0, best = -2;
        for (var i = 0; i < 8; i++)
        {
            alike[i] = Vector3.Dot(Unit(Way(Corner(table, u, i))), reference);
            best = MathF.Max(best, alike[i]);
            sum += shares[i] * Math.Clamp((alike[i] - .2f) / .4f, 0f, 1f);
        }
        var none = sum < .02f;
        sum = 0;
        for (var i = 0; i < 8; i++) sum += shares[i] *= none ? MathF.Exp(8 * (alike[i] - best)) : Math.Clamp((alike[i] - .2f) / .4f, 0f, 1f);
        row.Clear();
        for (var i = 0; i < 8; i++)
        {
            if (shares[i] <= 0) continue;
            var corner = Corner(table, u, i);
            var share = shares[i] / sum;
            for (var c = 0; c < Columns; c++) row[c] += corner[c] * share;
        }
    }

    private static void AnglesOf(in Rot torso, Vector3 shoulder, Vector3 elbow, Vector3 wrist, Vector3 fingers, Vector3 palm, Span<float> q)
    {
        Vector3 d = torso.Back(Unit(elbow - shoulder)), g = torso.Back(Unit(wrist - elbow));
        var axis = Vector3.Cross(-Vector3.UnitY, d);
        var l = axis.Length();
        axis = l < 1e-6f ? Vector3.UnitX : axis / l;
        var e = Angle(-d.Y);
        q[SwingX] = axis.X * e;
        q[SwingZ] = axis.Z * e;
        var swing = Rot.About(axis, e);
        var h = swing.Back(g);
        q[Elbow] = Angle(-h.Y);
        q[Turn] = q[Elbow] < .02f ? .2f : MathF.Atan2(-h.X, h.Z);
        var fore = torso * (swing * (Rot.AboutY(-q[Turn]) * Rot.AboutX(-q[Elbow])));
        Vector3 a = fore.Back(fingers), b = fore.Back(palm);
        q[Bend] = MathF.Asin(Math.Clamp(b.Y, -1f, 1f));
        q[Sideways] = MathF.Atan2(Vector3.Cross(b, a).Y, -a.Y);
        q[Pronate] = MathF.Atan2(-b.Z, -b.X);
    }

    // Hold the first five angles fixed. At a wrist stop, aim again with the offset of the hand we got.
    private float Give(Vector3 at, ReadOnlySpan<float> row, Vector3 fingers, Vector3 palm, float swing, float was, float keep, Span<float> best, out float bestCost, float atMost = float.PositiveInfinity)
    {
        Span<float> q = stackalloc float[Joints];
        row[..5].CopyTo(q);
        var torso = Torso(q);
        var shoulder = ShoulderOf(q, torso);
        Span<Sweep> ends = stackalloc Sweep[obstacles.Length];
        Turned(torso, ends);
        var elbowWay = new Vector3(row[5], row[6], row[7]);
        Vector3 f0 = Unit(fingers), n0 = Unit(palm - f0 * Vector3.Dot(palm, f0));
        // Refine the wide search around the best of its 45 samples.
        var n = swing <= 0 ? 0 : swing > 90 * D ? 22 : 12;
        var closer = n > 12 ? 4 : 0;
        var easiest = atMost;
        float swung = 0f, middle = 0f;
        for (var i = -n; i <= n + closer; i++)
        {
            if (i == n + 1) middle = swung;
            var s = i > n ? middle + swing / n * (i - n is 1 ? -.5f : i - n is 2 ? .5f : i - n is 3 ? -.25f : .25f) : n > 0 ? swing * i / n : 0;
            Vector3 f = f0, p = n0;
            Posed posed = default;
            for (var round = 0; round < 5; round++)
            {
                var toWrist = at - f * rig.GripOffset.X - p * rig.GripOffset.Y - shoulder;
                var l = toWrist.Length();
                toWrist = l > 1e-6f ? toWrist / l : -Vector3.UnitY;
                var far = (rig.Upper + rig.Fore) * .999f;
                var near = MathF.Max(rig.Nearest, MathF.Abs(rig.Upper - rig.Fore));
                l = Math.Clamp(l, MathF.Min(far, MathF.Max(near, 1e-6f)), far);
                var cos = TwoBone.Cosine(rig.Upper, rig.Fore, l);
                var sin = MathF.Sqrt(MathF.Max(0, 1 - cos * cos));
                var e = elbowWay - toWrist * Vector3.Dot(elbowWay, toWrist);
                e = e.LengthSquared() < 1e-18f ? Unit(Vector3.Cross(toWrist, MathF.Abs(toWrist.X) < .9f ? Vector3.UnitX : Vector3.UnitY)) : Unit(e);
                if (s != 0) { var (sn, cs) = MathF.SinCos(s); e = e * cs + Vector3.Cross(toWrist, e) * sn; }
                AnglesOf(torso, shoulder, shoulder + toWrist * (rig.Upper * cos) + e * (rig.Upper * sin), shoulder + toWrist * l, f, p, q);
                float turn = q[Pronate], bend = q[Bend], side = q[Sideways];
                q[Pronate] = Math.Clamp(turn, -75 * D, 70 * D);
                q[Bend] = Math.Clamp(bend, -58 * D, 60 * D);
                q[Sideways] = Math.Clamp(side, -28 * D, 17 * D);
                posed = Pose(q, torso, shoulder);
                if (MathF.Abs(turn - q[Pronate]) + MathF.Abs(bend - q[Bend]) + MathF.Abs(side - q[Sideways]) < .5f * D) break;
                f = posed.Fingers;
                p = posed.Palm;
            }
            var turned = (Angle(Vector3.Dot(f0, posed.Fingers)) + Angle(Vector3.Dot(n0, posed.Palm))) / D;
            var cost = Sq(s / D * .03f) + Sq((s - was) / D * keep) + Sq(turned * .04f) + Sq(300 * Vector3.Distance(posed.Grip, at)) * .3f;
            if (!(cost < easiest)) continue;
            cost += Uneasy(q, posed, ends, easiest - cost + .01f).Cost;
            if (!(cost < easiest)) continue;
            easiest = cost;
            swung = s;
            q.CopyTo(best);
        }
        bestCost = easiest;
        return swung;
    }

    /// <summary>Search the grid for a goal, optionally keeping close to another arm. A bounded miss leaves joints alone.
    /// Use rough for only the blended rows. Run a full search outside the frame update.</summary>
    public ArmGuideFit Fit(in ArmGuideGoal goal, ReadOnlySpan<float> near, float keep, bool allowTrunk,
        float swingRadians, Span<float> joints, float atMost = float.PositiveInfinity, bool rough = false)
    {
        if (!goal.Valid || joints.Length < Joints || !(atMost > 0) || !float.IsFinite(swingRadians + keep) ||
            keep > 0 && !Valid(near)) return default;
        Span<float> row = stackalloc float[Columns], trial = stackalloc float[Joints], best = stackalloc float[Joints];
        var u = Grid(goal.Grip);
        var any = Sheet(-1, goal.Grip, -1) >= 0;
        ArmGuideFit result = default;
        for (int table = 0; table < sheets; table++)
        {
            if (any && !Near(table, goal.Grip)) continue;
            for (int corner = -1; corner < (rough ? 0 : 8); corner++)
            {
                if (corner < 0) Look(table, u, null, row);
                else
                {
                    if (Repeated(table, u, corner)) continue;
                    Corner(table, u, corner).CopyTo(row);
                }
                if (!allowTrunk) row[..3].Clear();
                Give(goal.Grip, row, goal.Fingers, goal.Palm, swingRadians, 0, 0, trial, out var cost);
                if (!float.IsFinite(cost)) continue;
                var fit = Score(trial, goal);
                cost = fit.Cost + (keep > 0 ? keep * Apart(trial, near) : 0);
                if (!fit.Found || !(cost < atMost)) continue;
                result = fit with { Cost = cost };
                atMost = cost;
                trial.CopyTo(best);
            }
        }
        if (result.Found) best.CopyTo(joints);
        return result;
    }

    private bool Repeated(int table, Vector3 u, int corner)
    {
        var own = Corner(table, u, corner);
        for (int i = 0; i < corner; i++)
            if (own.SequenceEqual(Corner(table, u, i))) return true;
        return false;
    }

    /// <summary>Bounded estimate from one blended row, with the extra cost of the hand turn left over.</summary>
    public float Estimate(in ArmGuideGoal goal, int sheet, float atMost = float.PositiveInfinity)
    {
        if (!goal.Valid) return float.PositiveInfinity;
        Span<float> row = stackalloc float[Columns], q = stackalloc float[Joints];
        Look(Sheet(sheet, goal.Grip, sheets - 1), Grid(goal.Grip), null, row);
        Give(goal.Grip, row, goal.Fingers, goal.Palm, 60 * D, 0, 0, q, out var cost, atMost);
        if (!(cost < atMost)) return atMost;
        var p = Pose(q);
        var off = Angle(Vector3.Dot(Unit(goal.Fingers), p.Fingers)) + Angle(Vector3.Dot(Unit(goal.Palm), p.Palm));
        return cost + .25f * off / D;
    }

    /// <summary>Refit from a shown pose, keeping the trunk and collar. Zero swing tries just the current elbow.</summary>
    public ArmGuideFit Refit(in ArmGuideGoal goal, ReadOnlySpan<float> seed, float swingRadians, Span<float> joints)
    {
        if (!Valid(seed)) return default;
        var p = Pose(seed);
        return Refit(goal, seed[..5], p.Elbow - p.Shoulder, swingRadians, joints);
    }

    /// <summary>Refit from just the five trunk and collar angles and a prescribed upper arm direction.</summary>
    public ArmGuideFit Refit(in ArmGuideGoal goal, ReadOnlySpan<float> baseAngles, Vector3 pole, float swingRadians, Span<float> joints)
    {
        if (baseAngles.Length < 5 || !Finite(baseAngles[..5]) || !goal.Valid || joints.Length < Joints ||
            !float.IsFinite(pole.LengthSquared() + swingRadians)) return default;
        Span<float> row = stackalloc float[8];
        baseAngles[..5].CopyTo(row);
        (row[5], row[6], row[7]) = (pole.X, pole.Y, pole.Z);
        Give(goal.Grip, row, goal.Fingers, goal.Palm, swingRadians, 0, .15f, joints, out var cost);
        return float.IsFinite(cost) ? Score(joints, goal) : default;
    }

    private float Place(in ArmGuideGoal goal, ReadOnlySpan<float> row, float was, float keep, bool easy, Span<float> q, out float cost)
    {
        float Of(ReadOnlySpan<float> arm)
        {
            var (c, deep) = Uneasy(arm);
            return c + 3000 * MathF.Max(0, deep - .004f);
        }
        var swung = Give(goal.Grip, row, goal.Fingers, goal.Palm, 35 * D, was, keep, q, out cost);
        if (!float.IsFinite(cost)) return 0;
        cost = Of(q);
        if (cost <= 25 && MathF.Abs(was) <= 36 * D) return swung;
        if (easy) { cost = float.NaN; return 0; }
        Span<float> other = stackalloc float[Joints];
        var round = Give(goal.Grip, row, goal.Fingers, goal.Palm, 180 * D, was, keep, other, out var found);
        if (!float.IsFinite(found)) return swung;
        var otherCost = Of(other);
        if (!(otherCost < cost * .7f || MathF.Abs(was) > 36 * D)) return swung;
        other.CopyTo(q);
        cost = otherCost;
        return round;
    }

    /// <summary>Choose guidance for a moving grip, remembering the sheet, elbow and swing on the search owner's state.
    /// Pass the last shown arm as near when the search runs on its own thread.</summary>
    public ArmGuideFit Aim(in ArmGuideGoal goal, ArmGuideState state, Span<float> joints, ReadOnlySpan<float> near = default) =>
        Aim(goal, state, joints, near, false);

    // With easy, only what the blended rows give. Where one strains a joint it finds nothing, and leaves the state as it was.
    internal ArmGuideFit Aim(in ArmGuideGoal goal, ArmGuideState state, Span<float> joints, ReadOnlySpan<float> near, bool easy)
    {
        if (!goal.Valid || joints.Length < Joints || !near.IsEmpty && !Valid(near)) return default;
        if (near.IsEmpty && state.Known) near = state.Now;
        Span<float> row = stackalloc float[Columns], q = stackalloc float[Joints], other = stackalloc float[Joints], best = stackalloc float[Joints];
        var u = Grid(goal.Grip);
        var picked = -1;
        var least = float.PositiveInfinity;
        var pole = Vector3.Zero;
        var swing = 0f;
        for (int k = 0; k <= sheets; k++)
        {
            if (k == sheets ? picked >= 0 : !Near(k, goal.Grip)) continue;
            int table = k < sheets ? k : Math.Clamp(state.Sheet, 0, sheets - 1);
            bool same = state.Sheet == table;
            var (was, keep) = same && k < sheets ? (state.Swing, .08f) : (0f, 0f);
            Look(table, u, same && k < sheets ? state.Pole : null, row);
            Vector3 elbow = new(row[5], row[6], row[7]);
            var swung = Place(goal, row, was, keep, easy, q, out var cost);
            if (easy && float.IsNaN(cost)) return default;
            if (!float.IsFinite(cost)) continue;
            var far = FarFrom(q, near);
            if (cost > 25 && k < sheets)
            {
                // A corner can work where the blend fails. Give a winning one six more frames.
                bool again = state.Reuse(table);
                for (int i = 0; i < (again ? 1 : 8); i++)
                {
                    if (!again && Repeated(table, u, i)) continue;
                    var own = again ? state.Kept : Corner(table, u, i);
                    var turn = Place(goal, own, was, keep, false, other, out var otherCost);
                    if (!float.IsFinite(otherCost)) continue;
                    var distance = FarFrom(other, near);
                    if (otherCost + distance >= (cost + far) * .7f)
                    {
                        if (again) state.ForgetCorner();
                        continue;
                    }
                    (cost, far, swung, elbow) = (otherCost, distance, turn, new Vector3(own[5], own[6], own[7]));
                    if (!again) state.Keep(table, own);
                    other.CopyTo(q);
                }
            }
            var total = cost - (same ? 12 : 0) + far;
            if (!(total < least)) continue;
            (picked, least, pole, swing) = (table, total, elbow, swung);
            q.CopyTo(best);
        }
        if (picked < 0) return default;
        state.Pick(picked, pole, swing);
        best.CopyTo(joints);
        return Score(best, goal);
    }

    private static float FarFrom(ReadOnlySpan<float> q, ReadOnlySpan<float> near)
    {
        if (near.IsEmpty) return 0;
        float sum = 0;
        for (int i = SwingX; i <= Pronate; i++) sum += MathF.Abs(q[i] - near[i]);
        return .08f * sum / D;
    }
}
