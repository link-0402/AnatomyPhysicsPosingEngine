using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// What pulls on a limp part, metres and seconds. <paramref name="Stiffness"/> (1/s²) draws it toward its goal, 0 leaves it to
/// <paramref name="Push"/>, an acceleration such as gravity. <paramref name="Damping"/> (1/s) slows it against what carries it.
/// </summary>
/// <param name="Steps">Steps a frame is cut into.</param>
/// <param name="MostSpeed">Metres per second, the most it may move.</param>
/// <param name="Jolt">How much of the pivot's own acceleration swings a part that rides along (<see cref="LimpLimb.Ride"/>).</param>
/// <param name="WithGoal">Slowed against the goal's motion instead of the pivot's: carried along steadily it doesn't trail.</param>
/// <param name="MostCarried">Metres per second. What carries it moved faster than this was put somewhere else, and drags nothing along.</param>
/// <param name="KeepAlong">Keeps the speed along the part as well. Otherwise the length it is held at takes that away.</param>
public readonly record struct LimpRule(float Stiffness, float Damping, Vector3 Push = default, int Steps = 3, float MostSpeed = float.PositiveInfinity,
    float Jolt = 0, bool WithGoal = false, float MostCarried = float.PositiveInfinity, bool KeepAlong = false);

/// <summary>One limp part between frames. Keep one a part; default hangs as posed at first.</summary>
public struct LimpState
{
    internal Vector3 Pivot, Goal, World, WorldSpeed, Shove;
    internal bool On;

    /// <summary>Where the part's end is, in the space it was stepped in.</summary>
    public Vector3 End;
    /// <summary>Metres per second.</summary>
    public Vector3 Velocity;

    /// <summary>The end held back at <paramref name="end"/>, as by a joint at its limit. The way there counts as speed by <paramref name="hit"/>,
    /// and it keeps <paramref name="keep"/> of its own.</summary>
    public void Stop(Vector3 end, float seconds, float hit, float keep)
    {
        Velocity = (end - End) / seconds * hit + Velocity * keep;
        End = end;
    }
}

/// <summary>
/// A limb, head or tail joint left limp: a weight at the end of a rod of fixed length. Step it, take the turn from
/// <see cref="Within"/>, turn the branch at the pivot, and tell the state where the joint stopped it. Parents first, each from where
/// the one before has left it. Pure.
/// </summary>
public static class LimpLimb
{
    // Metres. A pivot that moves further in one frame was put there.
    private const float Moved = 1, MovedOnBody = .25f;
    // The jolt is smoothed (1/s) and never more than a hard stop (m/s²).
    private const float JoltRate = 15, JoltMost = 25;

    /// <summary>One frame of a part that hangs in the world. <paramref name="posedEnd"/> is where the animation has its end: how long it is, and
    /// where it starts. Give the ground's height as <paramref name="floor"/> to keep it above, Y up. Returns its end.</summary>
    public static Vector3 Hang(ref LimpState state, Vector3 pivot, Vector3 posedEnd, Vector3 goal, in LimpRule rule, float seconds,
        ReadOnlySpan<Sweep> obstacles = default, float floor = float.NaN)
    {
        float length = Vector3.Distance(pivot, posedEnd);
        if (!(seconds > 0) || !float.IsFinite(length + goal.LengthSquared()))
        {
            state = default;
            return posedEnd;
        }
        // Slowed against its goal it follows that anywhere, till it is left far behind.
        if (rule.WithGoal ? Astray(state, goal, length, float.PositiveInfinity) : Astray(state, pivot, length, Moved))
        {
            state = new() { End = posedEnd, Pivot = pivot, Goal = goal, On = true };
            return posedEnd;
        }
        var carried = (rule.WithGoal ? goal - state.Goal : pivot - state.Pivot) / seconds;
        if (carried.Length() > rule.MostCarried) carried = default;
        (state.Pivot, state.Goal) = (pivot, goal);
        Step(ref state.End, ref state.Velocity, pivot, length, goal, rule, seconds, carried, obstacles, floor);
        return state.End;
    }

    /// <summary>One frame of a part that rides on a body: points in the body's own axes, <paramref name="body"/> from there to the world.
    /// Moving along steadily doesn't trail it, however short it is. Only the pivot speeding up or slowing swings it, and the rule's push, which is
    /// given in world axes. <paramref name="still"/> keeps it as it hangs. Returns its end, in the body's axes.</summary>
    public static Vector3 Ride(ref LimpState state, in MotionTransform body, Vector3 pivot, Vector3 posedEnd, Vector3 goal, in LimpRule rule, float seconds, bool still = false)
    {
        float length = Vector3.Distance(pivot, posedEnd);
        var world = body.Position + Vector3.Transform(pivot * body.Scale, body.Rotation);
        if (!(seconds > 0) || !float.IsFinite(length + goal.LengthSquared() + world.LengthSquared()))
        {
            state = default;
            return posedEnd;
        }
        if (Astray(state, pivot, length, MovedOnBody) || Vector3.Distance(state.World, world) > Moved || !float.IsFinite(state.Shove.LengthSquared()))
        {
            state = new() { End = posedEnd, Pivot = pivot, World = world, On = true };
            return posedEnd;
        }
        var speed = (world - state.World) / seconds;
        state.Shove = Vector3.Lerp(state.Shove, (speed - state.WorldSpeed) / seconds, 1 - MathF.Exp(-seconds * JoltRate));
        (state.World, state.WorldSpeed) = (world, speed);
        state.End += pivot - state.Pivot;
        state.Pivot = pivot;
        if (still)
        {
            state.Velocity = state.Shove = default;
            state.End = OnRod(state.End, pivot, length);
            return state.End;
        }
        var shove = state.Shove.Length() > JoltMost ? state.Shove * (JoltMost / state.Shove.Length()) : state.Shove;
        var push = Vector3.Transform(rule.Push - shove * rule.Jolt, Quaternion.Inverse(body.Rotation));
        Step(ref state.End, ref state.Velocity, pivot, length, goal, rule with { Push = push }, seconds);
        return state.End;
    }

    /// <summary>The bare step, for who keeps the end and its velocity. <paramref name="carried"/> is the speed it is slowed against. It is moved out of the
    /// obstacles straight away from their middle, and stops going in.</summary>
    public static void Step(ref Vector3 end, ref Vector3 velocity, Vector3 pivot, float length, Vector3 goal, in LimpRule rule, float seconds,
        Vector3 carried = default, ReadOnlySpan<Sweep> obstacles = default, float floor = float.NaN)
    {
        int steps = Math.Max(rule.Steps, 1);
        float tick = seconds / steps;
        for (int n = 0; n < steps; n++)
        {
            velocity += (rule.Push + (goal - end) * rule.Stiffness - (velocity - carried) * rule.Damping) * tick;
            if (rule.KeepAlong) velocity = Slower(velocity, rule.MostSpeed);
            var was = end;
            end += velocity * tick;
            foreach (ref readonly var obstacle in obstacles)
            {
                var push = Clearance.Separate(obstacle, Sweep.Ball(end), end - pivot, float.PositiveInfinity, ambiguous: 0);
                if (push == default) continue;
                end += push;
                var outward = Vector3.Normalize(push);
                velocity -= outward * MathF.Min(Vector3.Dot(velocity, outward), 0);
            }
            if (end.Y < floor)
            {
                end.Y = floor;
                velocity.Y = MathF.Max(velocity.Y, 0);
            }
            end = OnRod(end, pivot, length);
            if (!rule.KeepAlong) velocity = Slower((end - was) / tick, rule.MostSpeed);
        }
    }

    /// <summary>The turn at the pivot from the posed part to the limp one, both from the pivot, at most <paramref name="most"/> radians. True when that
    /// held it back. No turn for less than a quarter of a degree, which nobody sees, nor for a part without length.</summary>
    public static bool Within(Vector3 posed, Vector3 hanging, float most, out Quaternion turn)
    {
        turn = Quaternion.Identity;
        if (!(posed.LengthSquared() > 1e-10f && hanging.LengthSquared() > 1e-10f)) return false;
        var angle = MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(posed), Vector3.Normalize(hanging)), -1, 1));
        if (!(angle > .0045f)) return false;
        turn = TwoBone.Between(posed, hanging);
        if (angle <= most) return false;
        turn = Quaternion.Slerp(Quaternion.Identity, turn, MathF.Max(most, 0) / angle);
        return true;
    }

    private static bool Astray(in LimpState state, Vector3 at, float length, float most) =>
        !state.On || !(Vector3.Distance(state.End, at) <= length * 2.5f + .3f) || !(Vector3.Distance(state.Pivot, at) <= most) ||
        !float.IsFinite(state.Velocity.LengthSquared());

    private static Vector3 OnRod(Vector3 end, Vector3 pivot, float length)
    {
        var rod = end - pivot;
        var far = rod.Length();
        return far > 1e-5f ? pivot + rod / far * length : end;
    }

    private static Vector3 Slower(Vector3 velocity, float most)
    {
        var fast = velocity.Length();
        return fast > most ? velocity * (most / fast) : velocity;
    }
}
