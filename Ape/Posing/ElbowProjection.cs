using System.Numerics;

namespace Ape.Posing;

/// <summary>Kept per projected drag. Start with default, or set Swing to the initial swing in degrees.</summary>
public record struct ProjectedElbow
{
    public float Swing { get; set; }
    public bool Jumping { get; internal set; }
    internal Vector3 Way { get; set; }
    internal Vector3 Line { get; set; }
    internal int Facing { get; set; }
    internal int Over { get; set; }

    /// <summary>Say how far the arm really went, in degrees, when it took less than the swing last returned. The drag goes on
    /// from there. Otherwise it stays off by the difference. Side is the one given to Projected.</summary>
    public void Kept(float degrees, MotionSide side)
    {
        float back = ElbowSolver.Wrap(degrees - Swing);
        if (!float.IsFinite(back) || MathF.Abs(back) < .05f) return;
        Way = Vector3.Transform(Way, Quaternion.CreateFromAxisAngle(Line, back * (side == MotionSide.Left ? 1 : -1) * ArmRig.Degree));
        Swing = ElbowSolver.Wrap(degrees);
        Jumping = false;
        Over = 0;
    }
}

public static partial class ElbowSolver
{
    /// <summary>Find the nearest swing in degrees around the shoulder to wrist axis. The elbow is at previous.
    /// Projection takes model to clip, viewport is full size, target is pixels from its top left.
    /// Half points to the preferred half of the circle with its penalty in pixels.</summary>
    public static float Projected(in ArmTurns start, Matrix4x4 projection, Vector2 viewport, Vector2 target,
        Vector3 half, float previous, ElbowRoom room)
    {
        var state = new ProjectedElbow { Swing = previous };
        return Project(start, projection, viewport, target, half, room, 1, 1, null, ref state);
    }

    /// <summary>Follow a dragged spot a fraction along the forearm, taking its direction along with the arm.
    /// Eye is in model space. Subtract the initial mouse offset from target before calling.
    /// DrawnDegrees is the swing the arm in start was drawn with. While it agrees with the state's to about a degree, the
    /// direction followed settles on the drawn elbow. Leave it out while the two differ, and call
    /// <see cref="ProjectedElbow.Kept"/> when the arm took less than this returned.</summary>
    public static float Projected(in ArmTurns start, Matrix4x4 projection, Vector2 viewport, Vector2 target,
        Vector3? eye, float along, MotionSide side, float scale, float seconds, ElbowRoom room, ref ProjectedElbow state,
        float? drawnDegrees = null)
    {
        var angle = state.Swing;
        var line = TwoBone.Unit(start.Wrist - start.Shoulder, Vector3.UnitZ);
        var spot = Vector3.Lerp(start.Elbow, start.Wrist, along);
        var middle = start.Shoulder + line * Vector3.Dot(spot - start.Shoulder, line);
        var radius = Vector3.Distance(spot, middle);
        if (!float.IsFinite(radius + seconds + scale + target.LengthSquared() + (eye?.LengthSquared() ?? 0))) return angle;
        if (radius < .001f)
        {
            state.Jumping = false;
            state.Over = 0;
            return angle;
        }
        var drawn = (spot - middle) / radius;
        var way = Vector3.Transform(state.Way, TwoBone.Between(state.Line, line));
        way = TwoBone.Unit(way - line * Vector3.Dot(way, line), drawn);
        state.Line = line;
        seconds = Math.Clamp(seconds, 0, .1f);
        if (drawnDegrees.HasValue && MathF.Abs(Wrap(drawnDegrees.Value - angle)) * ArmRig.Degree < .02f)
        {
            var delta = MathF.Atan2(Vector3.Dot(Vector3.Cross(way, drawn), line), Vector3.Dot(way, drawn));
            way = Vector3.Transform(way, Quaternion.CreateFromAxisAngle(line, delta * (1 - MathF.Exp(-seconds * 6))));
        }
        var sees = eye.HasValue ? TwoBone.Unit(eye.Value - middle, Vector3.Zero) : Vector3.Zero;
        var faces = Vector3.Dot(way, sees);
        if (MathF.Abs(faces) > .22f) state.Facing = MathF.Sign(faces);
        var sign = side == MotionSide.Left ? 1 : -1;
        var by = Project(start with { Elbow = middle + way * radius }, projection, viewport, target,
            sees * (state.Facing * 12 * scale), room, sign, scale, seconds, ref state);
        state.Way = Vector3.Transform(way, Quaternion.CreateFromAxisAngle(line, (by - angle) * sign * ArmRig.Degree));
        return state.Swing = by;
    }

    private static float Project(in ArmTurns start, Matrix4x4 projection, Vector2 viewport, Vector2 target,
        Vector3 half, ElbowRoom room, float sign, float scale, float? seconds, ref ProjectedElbow state)
    {
        var previous = state.Swing;
        var dir = TwoBone.Unit(start.Wrist - start.Shoulder, Vector3.UnitZ);
        var middle = start.Shoulder + dir * Vector3.Dot(start.Elbow - start.Shoulder, dir);
        var off = start.Elbow - middle;
        if (!(off.LengthSquared() >= 1e-6f && viewport.X > 0 && viewport.Y > 0 && room.In <= room.Out) ||
            !float.IsFinite(previous + off.LengthSquared() + target.LengthSquared() + half.LengthSquared())) return previous;
        var across = Vector3.Cross(dir, off);
        var wide = off.Length();
        bool Screen(Vector3 to, out Vector2 at)
        {
            var clip = Vector4.Transform(new Vector4(middle + to, 1), projection);
            at = default;
            if (!(clip.W > float.Epsilon)) return false;
            at = viewport * .5f * (new Vector2(clip.X, -clip.Y) * (1f / clip.W) + Vector2.One);
            return float.IsFinite(at.X) && float.IsFinite(at.Y);
        }
        float Miss(float a)
        {
            var to = off * MathF.Cos(a) + across * MathF.Sin(a);
            if (!Screen(to, out var at)) return float.MaxValue;
            var wrong = MathF.Max(0, -Vector3.Dot(to, half) / wide);
            return Vector2.DistanceSquared(at, target) + wrong * wrong;
        }
        const float step = 6 * MathF.PI / 180;
        float best = 0, least = Miss(0);
        for (var way = -1; way <= 1; way += 2)
        {
            // Finish each downhill search before comparing the two directions.
            float there = 0, lowest = Miss(0);
            for (var k = 1; k <= 7; k++)
            {
                var miss = Miss(way * k * step);
                if (miss >= lowest) break;
                (there, lowest) = (way * k * step, miss);
            }
            for (var fine = step / 2; fine > .002f; fine /= 2)
                for (var to = -1; to <= 1; to += 2)
                {
                    var miss = Miss(there + to * fine);
                    if (miss >= lowest) continue;
                    lowest = miss;
                    there += to * fine;
                    break;
                }
            if (lowest < least) (best, least) = (there, lowest);
        }

        bool limited = (room.Out - room.In) * ArmRig.Degree < MathF.Tau - .01f;
        float angle = previous * ArmRig.Degree;
        float lo = room.In * ArmRig.Degree, hi = room.Out * ArmRig.Degree;
        bool Fits(float by) => !limited || angle + by * sign >= lo && angle + by * sign <= hi;
        float Gap(float by) => Screen(Vector3.Transform(off, Quaternion.CreateFromAxisAngle(dir, by)), out var at)
            ? Vector2.Distance(at, target) : 1e6f;
        if (limited) best = (Math.Clamp(angle + best * sign, lo, hi) - angle) * sign;
        float here = Gap(best), nearest = here, next = best;
        var margin = 32 * scale;
        for (int k = 1; k < 24; k++)
        {
            var by = MathF.IEEERemainder(k * MathF.Tau / 24, MathF.Tau);
            if (!Fits(by)) by -= MathF.CopySign(MathF.Tau, by);
            if (!Fits(by)) continue;
            var gap = Gap(by) + (state.Over != 0 && MathF.Sign(by) != state.Over ? margin : 0);
            if (gap < nearest) (nearest, next) = (gap, by);
        }
        if (next != best)
            for (float fine = MathF.Tau / 48; fine > .01f; fine /= 2)
                for (int turn = -1; turn <= 1; turn += 2)
                {
                    float by = next + turn * fine;
                    if (!Fits(by)) continue;
                    float gap = Gap(by);
                    if (gap < nearest) { (nearest, next) = (gap, by); break; }
                }
        if (nearest >= 1e6f) return previous;
        var far = here - nearest > margin;
        if (far) { best = next; state.Facing = 0; }
        state.Over = far ? MathF.Sign(best) : 0;
        if (seconds.HasValue && (far || state.Jumping || MathF.Abs(best) > .7f))
        {
            var pace = 12 * seconds.Value;
            var by = Math.Clamp(best, -pace, pace);
            state.Jumping = far || best != by;
            best = by;
        }
        var result = previous + best * sign / ArmRig.Degree;
        return limited ? Math.Clamp(result, room.In, room.Out) : Wrap(result);
    }
}
