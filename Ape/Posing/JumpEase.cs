using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// When a value told anew every frame has jumped, and how the gap is closed. Distances are in the value's own units, radians for a turn.
/// Change is the most its speed may change in one frame. Braking is the deceleration to stay near, so a long way takes longer.
/// Overshoot is about how far it's carried on by the speed it had. Shortest and Longest bound the time taken, in seconds.
/// Fastest is the highest speed ever told on purpose. Right after a jump, anything past it is the next one.
/// </summary>
public readonly record struct JumpRule(float Change, float Braking, float Overshoot, float Shortest, float Longest, float Fastest);

// Two quintics die away: the offset over one time, the speed it had over a shorter one so it isn't carried far past.
internal struct JumpFade
{
    private float age, takes, fades;

    public readonly bool Open => takes > 0;
    public void Close() => takes = 0;
    public void Pass(float seconds) { if (takes > 0 && (age += seconds) >= takes) takes = 0; }

    public void Start(float far, float fast, in JumpRule rule)
    {
        fades = Math.Clamp(MathF.Min(2.6f * fast / rule.Braking, rule.Overshoot / MathF.Max(.17f * fast, 1e-6f)), .06f, MathF.Max(.06f, rule.Longest));
        takes = MathF.Max(Math.Clamp(MathF.Sqrt(5.8f * far / rule.Braking), rule.Shortest, rule.Longest), fades);
        age = 0;
    }

    /// <summary>How much is left of the offset and of the speed.</summary>
    public readonly (float Offset, float Speed) Left
    {
        get
        {
            float u = age / fades, w = 1 - u;
            var speed = u >= 1 ? 0 : fades * u * w * w * w * (1 + 3 * u);
            (u, w) = (age / takes, 1 - age / takes);
            return (u >= 1 ? 0 : w * w * w * (1 + 3 * u + 6 * u * u), speed);
        }
    }

    /// <summary>What both change by per second.</summary>
    public readonly (float Offset, float Speed) Rate
    {
        get
        {
            float u = age / fades, w = 1 - u;
            var speed = u >= 1 ? 0 : w * w * (1 + 2 * u - 15 * u * u);
            (u, w) = (age / takes, 1 - age / takes);
            return (u >= 1 ? 0 : -30 * u * u * w * w / takes, speed);
        }
    }
}

/// <summary>
/// Values that belong together, told anew every frame. As long as they move smoothly they're returned as told, without any lag.
/// When they or their speed jump the gap is kept and dies away, starting with the speed they had. One instance per owner.
/// </summary>
public sealed class JumpEase(int count)
{
    private readonly float[] was = new float[count], speed = new float[count], off = new float[count], by = new float[count];
    private JumpFade fade;
    private bool known, fresh, jumped;

    /// <summary>Still closing a gap.</summary>
    public bool Easing => fade.Open;

    /// <summary>Take the next values as they are, whatever came before.</summary>
    public void Reset()
    {
        known = false;
        fade.Close();
    }

    /// <summary>At rest at these values, so whatever is told next is eased to from there.</summary>
    public void From(ReadOnlySpan<float> values)
    {
        values[..was.Length].CopyTo(was);
        Array.Clear(speed);
        (known, fresh, jumped) = (true, false, false);
        fade.Close();
    }

    /// <summary>The same for a position or any other three.</summary>
    public void From(Vector3 value) => From([value.X, value.Y, value.Z]);

    /// <summary>The same for a position or any other three.</summary>
    public Vector3 Step(Vector3 value, float seconds, in JumpRule rule)
    {
        Span<float> values = [value.X, value.Y, value.Z];
        Step(values, seconds, rule);
        return new(values[0], values[1], values[2]);
    }

    /// <summary>Tell it this frame's values and it leaves in them what to show. Seconds have to be more than zero.</summary>
    public void Step(Span<float> values, float seconds, in JumpRule rule)
    {
        if (!known)
        {
            From(values);
            fresh = true;
            return;
        }
        if (fresh)
        {
            for (int i = 0; i < was.Length; i++) speed[i] = (values[i] - was[i]) / seconds;
            values[..was.Length].CopyTo(was);
            fresh = false;
            return;
        }
        float change = 0, fast = 0;
        for (int i = 0; i < was.Length; i++)
        {
            var g = (values[i] - was[i]) / seconds;
            change += (g - speed[i]) * (g - speed[i]);
            fast += g * g;
        }
        // Right after a jump the speed isn't known yet, so only one that nothing goes at counts as the next.
        var jump = jumped ? fast > rule.Fastest * rule.Fastest : change > rule.Change * rule.Change;
        fade.Pass(seconds);
        if (jump || jumped && fast > 1e-6f)
        {
            var open = fade.Open;
            var (left, rate) = open ? (fade.Left, fade.Rate) : default;
            float far = 0;
            fast = 0;
            for (int i = 0; i < was.Length; i++)
            {
                var (x, v) = open ? (off[i] * left.Offset + by[i] * left.Speed, off[i] * rate.Offset + by[i] * rate.Speed) : default;
                var g = (values[i] - was[i]) / seconds;
                // The speed it goes on with is known a frame after the jump.
                if (jump) { x += was[i] + speed[i] * seconds - values[i]; v += speed[i]; speed[i] = 0; }
                else { x -= g * seconds; v -= g; speed[i] = g; }
                (off[i], by[i]) = (x, v);
                far += x * x;
                fast += v * v;
            }
            fade.Start(MathF.Sqrt(far), MathF.Sqrt(fast), rule);
        }
        else for (int i = 0; i < was.Length; i++) speed[i] = (values[i] - was[i]) / seconds;
        jumped = jump;
        values[..was.Length].CopyTo(was);
        if (!fade.Open) return;
        var (a, b) = fade.Left;
        for (int i = 0; i < was.Length; i++) values[i] += off[i] * a + by[i] * b;
    }
}

/// <summary><see cref="JumpEase"/> for a turn. The gap is a rotation vector in radians.</summary>
public sealed class TurnEase
{
    private Quaternion was = Quaternion.Identity;
    private Vector3 speed, off, by;
    private JumpFade fade;
    private bool known, fresh, jumped;

    /// <summary>Still closing a gap.</summary>
    public bool Easing => fade.Open;

    /// <summary>Take the next turn as it is, whatever came before.</summary>
    public void Reset()
    {
        known = false;
        fade.Close();
    }

    /// <summary>At rest at this turn, so whatever is told next is eased to from there.</summary>
    public void From(Quaternion turn)
    {
        (was, speed, known, fresh, jumped) = (Quaternion.Normalize(turn), default, true, false, false);
        fade.Close();
    }

    /// <summary>Tell it this frame's turn and get back what to show. Seconds have to be more than zero.</summary>
    public Quaternion Step(Quaternion turn, float seconds, in JumpRule rule)
    {
        turn = Quaternion.Normalize(turn);
        if (!known)
        {
            From(turn);
            fresh = true;
            return turn;
        }
        var g = MotionMath.RotationVector(turn * Quaternion.Inverse(was)) / seconds;
        if (fresh)
        {
            (was, speed, fresh) = (turn, g, false);
            return turn;
        }
        var jump = jumped ? g.LengthSquared() > rule.Fastest * rule.Fastest : Vector3.DistanceSquared(g, speed) > rule.Change * rule.Change;
        fade.Pass(seconds);
        if (jump || jumped && g.LengthSquared() > 1e-6f)
        {
            Vector3 x = default, v = default;
            if (fade.Open)
            {
                var (left, rate) = (fade.Left, fade.Rate);
                (x, v) = (off * left.Offset + by * left.Speed, off * rate.Offset + by * rate.Speed);
            }
            var shown = MotionMath.FromRotationVector(x);
            if (jump)
            {
                shown *= MotionMath.FromRotationVector(speed * seconds);
                v += speed;
                speed = default;
            }
            else
            {
                v -= g;
                speed = g;
            }
            off = MotionMath.RotationVector(shown * was * Quaternion.Inverse(turn));
            by = v;
            fade.Start(off.Length(), by.Length(), rule);
        }
        else speed = g;
        jumped = jump;
        was = turn;
        if (!fade.Open) return turn;
        var (a, b) = fade.Left;
        return Quaternion.Normalize(MotionMath.FromRotationVector(off * a + by * b) * turn);
    }
}
