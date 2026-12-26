using System.Numerics;

namespace Ape.Posing;

public static partial class ArmPlacer
{
    /// <summary>
    /// Push a point out of each capsule in order. Supply a unit direction for a point right on the line.
    /// </summary>
    public static Vector3 Outside(Vector3 point, Vector3 fallback, ReadOnlySpan<Sweep> obstacles)
    {
        foreach (ref readonly var obstacle in obstacles)
        {
            var line = obstacle.B - obstacle.A;
            var length2 = line.LengthSquared();
            var t = length2 > 1e-6f ? Vector3.Dot(point - obstacle.A, line) / length2 : 0;
            var change = obstacle.RadiusB - obstacle.RadiusA;
            if (change != 0)
            {
                // On a taper the nearest surface is a little farther toward the thick end.
                t = length2 <= change * change ? (change > 0 ? 1 : 0)
                    : t + (point - obstacle.A - line * t).Length() * change / MathF.Sqrt(length2 * (length2 - change * change));
            }
            t = Math.Clamp(t, 0, 1);
            var centre = obstacle.A + line * t;
            var away = point - centre;
            var far = away.Length();
            var radius = obstacle.RadiusA + change * t;
            if (far < radius)
                point = centre + (far > 1e-3f ? away / far : fallback) * radius;
        }
        return point;
    }

    /// <summary>
    /// The greatest extra depth in metres of a placed arm, beyond both the allowed press and the depth already
    /// in the drawn pose. Supply all links in the arm's model space, including the original arm, and its drawn hand turn.
    /// Leave out the other arm of this actor only while it awaits placement. Inside the held ball the hand and forearm
    /// may touch any link of the held actor.
    /// A null allowance uses the usual press for each part of the arm.
    /// </summary>
    public static float Penetration(ReadOnlySpan<BodyLink> links, int actor, BodySide side, Quaternion drawnHand, in ArmTurns placed,
        bool otherPending = false, (Part Part, Vector3 Point, float Radius)? held = null, float? allowance = null)
    {
        float worst = 0;
        foreach (ref readonly var own in links)
        {
            if (own.Part.Actor != actor || own.Side != side || !Arm(own.Area))
                continue;
            var start = own.Shape;
            var (now, press) = own.Area switch
            {
                BodyArea.UpperArm => (start with { A = placed.Shoulder, B = placed.Elbow }, ArmSolver.UpperPress),
                BodyArea.Forearm => (start with { A = placed.Elbow, B = placed.Wrist }, ArmSolver.ForePress),
                _ => (Palm(start, drawnHand, placed), ArmSolver.PalmPress)
            };
            if (now == start || !now.IsValid)
                continue;

            var allow = MathF.Max(0, allowance ?? press);
            foreach (ref readonly var other in links)
            {
                if (other.Part.Actor == actor && Arm(other.Area) && (other.Side == side || otherPending))
                    continue;
                // Neighbouring capsules overlap at the same spot, as at the hip and thigh.
                var local = held is { } spot && spot.Part.Actor == other.Part.Actor && own.Area != BodyArea.UpperArm ? held : null;
                float depth = Depth(now, other.Shape, allow + worst, local);
                if (depth > allow + worst)
                {
                    // A deep overlap at one joint or with one body buys no room at another.
                    float before = Depth(start, other.Shape, allow, local);
                    worst = MathF.Max(worst, depth - before);
                }
            }
        }
        return worst;

        static bool Arm(BodyArea area) => area is BodyArea.UpperArm or BodyArea.Forearm or BodyArea.Hand;
    }

    private static Sweep Palm(in Sweep start, Quaternion drawn, in ArmTurns placed)
    {
        if (placed.Wrist == start.A && placed.Hand == drawn)
            return start;
        var turn = Quaternion.Normalize(placed.Hand * Quaternion.Inverse(drawn));
        return start with { A = placed.Wrist, B = placed.Wrist + Vector3.Transform(start.B - start.A, turn) };
    }

    // Clip just the stretch of the moving arm inside the contact ball. The rest can still cross the very same link.
    private static float Depth(in Sweep arm, in Sweep body, float least, (Part Part, Vector3 Point, float Radius)? held)
    {
        if (held is not { Radius: > 0 } spot)
            return Depth(arm, body, least);
        var way = arm.B - arm.A;
        var to = spot.Point - arm.A;
        float length = way.LengthSquared(), radius = spot.Radius * spot.Radius;
        if (length < 1e-12f)
            return to.LengthSquared() < radius ? least : Depth(arm, body, least);
        float at = Vector3.Dot(to, way) / length;
        float square = radius - (to - at * way).LengthSquared();
        if (square <= 0)
            return Depth(arm, body, least);
        var half = MathF.Sqrt(square / length);
        if (at - half > 0)
            least = Depth(Slice(arm, 0, MathF.Min(1, at - half)), body, least);
        if (at + half < 1)
            least = Depth(Slice(arm, MathF.Max(0, at + half), 1), body, least);
        return least;
    }

    private static Sweep Slice(in Sweep link, float a, float b) =>
        new(Vector3.Lerp(link.A, link.B, a), Vector3.Lerp(link.A, link.B, b),
            float.Lerp(link.RadiusA, link.RadiusB, a), float.Lerp(link.RadiusA, link.RadiusB, b));

    // The greater end radius bounds the whole stretch. Split only where that bound could matter.
    private static float Depth(in Sweep a, in Sweep b, float least, int steps = 8)
    {
        float ra = MathF.Max(a.RadiusA, a.RadiusB), rb = MathF.Max(b.RadiusA, b.RadiusB);
        float depth = -GraspTube.Gap(new(a.A, a.B, ra, ra), new(b.A, b.B, rb, rb));
        if (depth <= least)
            return least;
        float da = MathF.Abs(a.RadiusA - a.RadiusB), db = MathF.Abs(b.RadiusA - b.RadiusB);
        if (steps == 0 || da + db <= .001f)
            return depth;
        var (split, other) = da >= db ? (a, b) : (b, a);
        float first = split.RadiusA > split.RadiusB ? 0 : 1;
        least = Depth(Slice(split, first, .5f), other, least, steps - 1);
        return Depth(Slice(split, .5f, 1 - first), other, least, steps - 1);
    }
}
