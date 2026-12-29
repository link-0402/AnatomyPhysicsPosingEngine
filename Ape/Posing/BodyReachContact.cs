using System.Numerics;
using System.Runtime.CompilerServices;

namespace Ape.Posing;

/// <summary>One continuous reach above the waist. Start at default after a break.</summary>
public struct ContactMotion
{
    [InlineArray(BodyReach.BackMoves)]
    private struct Turns { private Quaternion first; }
    private Turns shown;

    /// <summary>BendBack for a single moving head contact. Keep the shown bend as the starting point
    /// on the next frame, so two solutions to the same reach don't interchange under the stroke.</summary>
    public int Follow(in ReachFrame frame, in ReachGoal goal, Span<ReachMove> moves, Span<ReachMiss> misses,
        scoped ReadOnlySpan<BackJoint> joints = default, float seconds = 1f / 60)
    {
        int n = goal.Travel.HasValue && seconds >= 0 ? BodyReach.BendBack(frame, [goal], moves, misses, joints, 0,
            Quaternion.Identity, Quaternion.Identity, shown, MathF.Min(MathF.PI, seconds * MathF.Tau)) : 0;
        if (n == 0) this = default;
        for (int i = 0; i < n; i++) shown[i] = moves[i].Rotation;
        return n;
    }
}

public static partial class BodyReach
{
    private const float KneelingPitch = 60 * Degree;

    /// <summary>Whether the pivot fits above a kneeling face at this depth without exceeding the pitch limit.
    /// Decide once at the start of the approach. Small changes of height must not keep changing the supports.</summary>
    public static bool FitsKneeling(float aboveHead, float distance, Vector2 offset) =>
        aboveHead - offset.Y <= MathF.Sin(KneelingPitch) * (distance + offset.X);

    /// <summary>A line from the pivot to a point on the face, looking back along it.
    /// Below head height sit further down. Above it, tip the line down when the
    /// knees have to come forward. Lengths in metres, offset forward and up.</summary>
    public static Vector3 KneelingLine(Vector3 horizontal, float apart, float aboveHead, float back, float distance, Vector2 offset, bool alreadyLow = false)
    {
        float reach = distance + offset.X;
        // A 30-degree lean can cover half the back length on the feet. Keep the line
        // level up close unless the body is already down for another contact.
        float drop = aboveHead - offset.Y;
        if (!alreadyLow) drop = MathF.Min(drop, apart - reach - .5f * back);
        if (!(drop > 0 && reach > 0)) return horizontal;
        float down = MathF.Min(MathF.Sin(KneelingPitch), drop / reach);
        return horizontal * MathF.Sqrt(1 - down * down) - Vector3.UnitY * down;
    }

    /// <summary>A point on the head approaches a pivot at a given distance. Keep the line to
    /// the point while the back can reach, then bring it round towards the waist, leaving
    /// the head room to face the pivot. All positions are in world space.</summary>
    public static Vector3 ContactLine(Vector3 waist, Vector3 head, Vector3 point, Vector3 pivot, float distance)
    {
        var line = Unit(point - pivot, default);
        if (!(distance > 0) || line == default) return line;
        // The head joint would have to move by as much as the point. How much further
        // would that leave it from the waist than the relaxed back accommodates?
        var from = waist + (point - head) - pivot;
        float shortBy = (from - line * distance).Length() - Vector3.Distance(head, waist);
        if (!(shortBy > 0)) return line;
        return Unit(Vector3.Lerp(line, Unit(from, line), MathF.Min(1, shortBy / distance)), line);
    }

    // At a lip the short lever from the head makes a poor last joint to aim: a small residual can
    // swing it a long way. Fit all available joints at once, giving position priority over the look.
    private static void FitContact(Span<Pivot> chain, ReadOnlySpan<BackJoint> joints, ReadOnlySpan<Quaternion> rest,
        in BackTarget point, Quaternion adjustment, Vector3 travel, float unit, ReadOnlySpan<Quaternion> shown, float maxTurn)
    {
        var face = Quaternion.Normalize(adjustment * chain[4].Turn);
        ContactTurns(chain, joints, rest, point.Offset, point.Target, face, unit, false);
        bool continuing = !shown.IsEmpty && shown[0] != default;
        if (travel == default && !continuing) return;

        // Carry the settled face through the stroke. Include the head in the fit: making it take
        // the entire counter-turn after the fact can run it into its stop in the middle of a stroke.
        face = chain[4].Turn;
        Span<Quaternion> start = stackalloc Quaternion[continuing ? BackMoves : 0];
        if (continuing)
        {
            for (int i = 0; i < chain.Length; i++)
            {
                var parent = i == 0 ? Quaternion.Identity : chain[i - 1].Turn;
                var basis = i == 0 ? rest[0] : parent * rest[i];
                var wish = shown[i] * parent * Quaternion.Conjugate(basis);
                float limit = joints[i].Limit + (i < 3 ? joints[i].Extra : 0);
                float turn = 2 * MathF.Acos(MathF.Min(MathF.Abs(wish.W), 1));
                if (turn > limit) wish = Quaternion.Slerp(Quaternion.Identity, wish, limit / turn);
                Rotate(chain, i, wish * basis * Quaternion.Conjugate(chain[i].Turn));
                // On release the new limits can already have taken several degrees off
                // each parent. Measure the step from what was really shown.
                start[i] = i == 0 ? shown[i] : Quaternion.Normalize(shown[i] * start[i - 1]);
            }
            face = StepToward(start[^1], face, maxTurn, out _);
        }
        var target = point.Target + travel - Vector3.Transform(point.Offset, face);
        ContactTurns(chain, joints, rest, default, target, face, unit, true, start, maxTurn);
    }

    private static Quaternion StepToward(Quaternion from, Quaternion to, float most, out float left)
    {
        float turn = 2 * MathF.Acos(MathF.Min(1, MathF.Abs(Quaternion.Dot(from, to))));
        left = MathF.Max(0, turn - most);
        return turn <= most ? to : Quaternion.Slerp(from, to, most / turn);
    }

    private static void ContactTurns(Span<Pivot> chain, ReadOnlySpan<BackJoint> joints, ReadOnlySpan<Quaternion> rest,
        Vector3 offset, Vector3 target, Quaternion face, float unit, bool fixedFace,
        ReadOnlySpan<Quaternion> start = default, float maxTurn = 0)
    {
        Span<Vector3> arms = stackalloc Vector3[BackMoves];
        Span<Vector3> bends = stackalloc Vector3[BackMoves];
        Span<Vector3> step = stackalloc Vector3[BackMoves];
        Span<float> limits = stackalloc float[BackMoves];
        for (int i = 0; i < chain.Length; i++)
            limits[i] = joints[i].Limit + (i < 3 ? joints[i].Extra : 0);

        for (int pass = 0; pass < 10; pass++)
        {
            var at = chain[4].Point(offset);
            var error = target - at;
            var angle = SwingVector(face * Quaternion.Conjugate(chain[4].Turn));
            if (error.LengthSquared() < 1e-8f * unit * unit && angle.LengthSquared() < 1e-6f) break;
            for (int i = 0; i < chain.Length; i++)
            {
                arms[i] = at - chain[i].At;
                var basis = i == 0 ? rest[0] : chain[i - 1].Turn * rest[i];
                bends[i] = SwingVector(chain[i].Turn * Quaternion.Conjugate(basis));
            }
            // Among the poses that touch, prefer small turns from the animation. Give back the
            // last part of the look if it costs contact. A stroke keeps the settled turn instead.
            bool finish = !fixedFace && pass >= 7;
            float give = fixedFace ? 0 : finish ? 1 : .3f;
            float relax = fixedFace ? .05f : finish ? 0 : .2f;
            // Near full extension the radial error can be larger than any actual gain. Dampen
            // in proportion to the curvature cost of turning the levers away from the target.
            float lever = fixedFace ? .025f : .012f;
            float damping = MathF.Sqrt(lever * lever * unit * unit + .08f * unit * error.Length());
            ContactStep(arms, bends, limits, error, finish ? default : angle, give, relax, damping, step);

            float size = 0;
            foreach (var by in step) size = MathF.Max(size, by.Length());
            if (size < 1e-6f) break;
            float scale = MathF.Min(1, 10 * Degree / size);
            for (int i = 0; i < chain.Length; i++)
            {
                if (limits[i] <= 0) continue;
                float amount = step[i].Length();
                var now = chain[i].Turn;
                var want = fixedFace && i == 4 ? face : amount < 1e-6f ? now :
                    Quaternion.Normalize(Quaternion.CreateFromAxisAngle(step[i] / amount, amount * scale) * now);
                // The linear fit is only a prediction. Enforce the limit on the rotation actually written.
                var basis = i == 0 ? rest[0] : chain[i - 1].Turn * rest[i];
                var after = StepToward(basis, want, limits[i], out _);
                if (!start.IsEmpty)
                {
                    // A parent can move the joint's stop past the previous turn. Start at
                    // the nearest legal turn and spend only the rest of this frame's step.
                    var near = StepToward(basis, start[i], limits[i], out float moved);
                    after = StepToward(near, after, MathF.Max(0, maxTurn - moved), out _);
                }
                Rotate(chain, i, after * Quaternion.Conjugate(now));
            }
        }
    }

    // For a small rotation d at lever r we gain d x r at the point, and d at the face.
    // Eliminate the shared turn first. That leaves a damped 3 by 3 positional fit about the
    // weighted mean lever. A joint at its stop takes what it can, the others share the remainder.
    private static void ContactStep(ReadOnlySpan<Vector3> arms, ReadOnlySpan<Vector3> bends, ReadOnlySpan<float> limits,
        Vector3 error, Vector3 angle, float give, float relax, float damping, Span<Vector3> step)
    {
        Span<float> weights = [1, 1, 1, .65f, .65f];
        for (int i = 0; i < arms.Length; i++)
        {
            if (limits[i] <= 0) weights[i] = 0;
            step[i] = -relax * bends[i];
            error -= Vector3.Cross(step[i], arms[i]);
            angle -= step[i];
        }
        for (int pass = 0; pass < arms.Length; pass++)
        {
            float total = give;
            var mean = Vector3.Zero;
            for (int i = 0; i < arms.Length; i++)
            {
                mean += weights[i] * arms[i];
                total += weights[i];
            }
            if (total == 0) return;
            mean /= total;
            var diagonal = new Vector3(damping * damping);
            var cross = Vector3.Zero;
            AddLever(mean, give, ref diagonal, ref cross);
            for (int i = 0; i < arms.Length; i++)
                AddLever(arms[i] - mean, weights[i], ref diagonal, ref cross);
            var x = new Vector3(diagonal.X, cross.Z, cross.Y);
            var y = new Vector3(cross.Z, diagonal.Y, cross.X);
            var z = new Vector3(cross.Y, cross.X, diagonal.Z);
            var yz = Vector3.Cross(y, z);
            var rhs = error - Vector3.Cross(angle, mean);
            var fit = (rhs.X * yz + rhs.Y * Vector3.Cross(z, x) + rhs.Z * Vector3.Cross(x, y)) / Vector3.Dot(x, yz);

            int stop = -1;
            float excess = 0;
            for (int i = 0; i < arms.Length; i++)
            {
                if (weights[i] == 0) continue;
                step[i] = weights[i] * (Vector3.Cross(arms[i] - mean, fit) + angle / total) - relax * bends[i];
                float over = (bends[i] + step[i]).Length() - limits[i];
                if (over > excess) (excess, stop) = (over, i);
            }
            if (stop < 0) return;
            var old = bends[stop];
            step[stop] = Vector3.Normalize(old + step[stop]) * limits[stop] - old;
            var taken = step[stop] + relax * old;
            weights[stop] = 0;
            error -= Vector3.Cross(taken, arms[stop]);
            angle -= taken;
        }
    }

    private static Vector3 SwingVector(Quaternion q)
    {
        var axis = new Vector3(q.X, q.Y, q.Z);
        float sine = axis.Length();
        return sine < 1e-6f ? default : axis * (2 * MathF.Atan2(sine, MathF.Abs(q.W)) * MathF.CopySign(1, q.W) / sine);
    }

    // w (|r|² I - r rᵀ), stored as its diagonal and the yz, zx, xy terms.
    private static void AddLever(Vector3 r, float weight, ref Vector3 diagonal, ref Vector3 cross)
    {
        diagonal += weight * (new Vector3(r.LengthSquared()) - r * r);
        cross -= weight * new Vector3(r.Y * r.Z, r.Z * r.X, r.X * r.Y);
    }
}
