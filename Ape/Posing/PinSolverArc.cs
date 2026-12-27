using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Plane of the bend from the first link toward Down. Raise is the most the root can turn away from Down,
/// RootDown its desired angle below level, both in radians. Fade that request near vertical over RootFade
/// (sine of the angle). Up and Forward orient optional centreline offsets. All directions in model axes.
/// </summary>
public readonly record struct ArcBend(Vector3 Down, float Raise, float RootDown = 0, float RootFade = 0,
    float Weight = 1, Vector3 Up = default, Vector3 Forward = default);

public static partial class PinSolver
{
    /// <summary>
    /// Hang a chain in the plane toward model -Y, sharing the bend evenly up to the preferred last direction.
    /// Start, radii and result include the tip. Lengths in metres, stretchMost a multiple of each starting length.
    /// A blocked arc rises as far as a right angle. Up to 256 links. False leaves result alone.
    /// </summary>
    public static bool ClearArc(ReadOnlySpan<Vector3> start, ReadOnlySpan<float> lengths, ReadOnlySpan<float> radii,
        ReadOnlySpan<Sweep> obstacles, Vector3 preferred, float stretchMost, Span<Vector3> result)
    {
        float previous = float.NaN;
        return ClearArc(start, lengths, radii, obstacles, preferred, stretchMost, result,
            new(-Vector3.UnitY, MathF.PI / 2), [], [], ref previous, out _);
    }

    /// <summary>
    /// Supply the fraction of the root-to-tip turn at each link and signed offsets at the joints, or empty
    /// spans for even spacing and zero offset. Keep previous (root radians, initially NaN) for the next search.
    /// Clear reports whether the chosen arc has room at every midpoint and end. If none fits, return the highest.
    /// </summary>
    public static bool ClearArc(ReadOnlySpan<Vector3> start, ReadOnlySpan<float> lengths, ReadOnlySpan<float> radii,
        ReadOnlySpan<Sweep> obstacles, Vector3 preferred, float stretchMost, Span<Vector3> result, in ArcBend bend,
        ReadOnlySpan<float> fractions, ReadOnlySpan<float> offsets, ref float previous, out bool clear)
    {
        clear = false;
        int n = lengths.Length;
        if (n is < 1 or > 256 || start.Length != n + 1 || result.Length < start.Length || radii.Length != start.Length ||
            !fractions.IsEmpty && fractions.Length != n || !offsets.IsEmpty && offsets.Length != start.Length ||
            !(stretchMost > 0) || preferred.LengthSquared() is not (> 1e-10f and < float.PositiveInfinity) ||
            bend.Down.LengthSquared() is not (> 1e-10f and < float.PositiveInfinity) || bend.Raise is not (>= 0 and <= MathF.PI) ||
            bend.Weight is not (>= 0 and <= 1) || bend.RootFade is not (>= 0 and <= 1) ||
            !float.IsFinite(bend.Up.LengthSquared() + bend.Forward.LengthSquared()) ||
            !(MathF.Abs(bend.RootDown) <= MathF.PI)) return false;
        Vector3 centre = default;
        foreach (ref readonly var obstacle in obstacles)
        {
            if (!obstacle.IsValid) return false;
            centre += (obstacle.A + obstacle.B) * .5f;
        }
        float radius = 0;
        if (!obstacles.IsEmpty)
        {
            centre /= obstacles.Length;
            foreach (ref readonly var obstacle in obstacles)
                radius = MathF.Max(radius, MathF.Max(Vector3.Distance(centre, obstacle.A) + obstacle.RadiusA,
                    Vector3.Distance(centre, obstacle.B) + obstacle.RadiusB));
        }
        foreach (float r in radii)
            if (r is not (>= 0 and < float.PositiveInfinity)) return false;
        foreach (float offset in offsets)
            if (!float.IsFinite(offset)) return false;
        foreach (float t in fractions)
            if (t is not (>= 0 and <= 1)) return false;

        Span<float> sizes = stackalloc float[n];
        for (int i = 0; i < n; i++)
        {
            float length = Vector3.Distance(start[i], start[i + 1]);
            if (length is not (> 1e-6f and < float.PositiveInfinity) || lengths[i] is not (> 0 and < float.PositiveInfinity))
                return false;
            sizes[i] = MathF.Min(lengths[i], length * stretchMost);
        }
        var u = Vector3.Normalize(start[1] - start[0]);
        var ground = Vector3.Normalize(bend.Down);
        var w = ground - u * Vector3.Dot(ground, u);
        if (w.LengthSquared() < 1e-8f) return false;
        float lean = bend.RootFade == 0 ? 1 : MathF.Min(w.Length() / bend.RootFade, 1);
        w = Vector3.Normalize(w);
        float level = MathF.Atan2(Vector3.Dot(ground, w), Vector3.Dot(ground, u)) - MathF.PI * .5f;
        float first = bend.Weight * lean * MathF.Max(0, level + bend.RootDown);
        float last = MathF.Atan2(Vector3.Dot(preferred, w), Vector3.Dot(preferred, u));
        var up = bend.Up == default ? Vector3.UnitY : Vector3.Normalize(bend.Up);
        var front = bend.Forward - up * Vector3.Dot(bend.Forward, up);
        if (front.LengthSquared() < 1e-6f) front = Vector3.UnitZ - up * up.Z;
        front = front.LengthSquared() > 1e-10f ? Vector3.Normalize(front) : Vector3.UnitZ;

        Span<float> room = stackalloc float[2 * n];
        var arc = new ArcSearch(start[0], u, w, last, up, front, sizes, fractions, offsets, obstacles, centre, radius, room);
        arc.Measure(start, radii);
        float angle = arc.Find(first, bend.Raise, previous, out clear);
        arc.Write(angle, result);
        previous = angle;
        return true;
    }

    private readonly ref struct ArcSearch(Vector3 root, Vector3 u, Vector3 w, float last, Vector3 up, Vector3 front,
        ReadOnlySpan<float> sizes, ReadOnlySpan<float> along, ReadOnlySpan<float> lifts,
        ReadOnlySpan<Sweep> bounds, Vector3 centre, float radius, Span<float> available)
    {
        private readonly ReadOnlySpan<float> lengths = sizes, fractions = along, offsets = lifts;
        private readonly ReadOnlySpan<Sweep> obstacles = bounds;
        private readonly Span<float> room = available;

        private Vector3 Direction(float first, int link)
        {
            float t = fractions.IsEmpty ? link / (float)Math.Max(1, lengths.Length - 1) : fractions[link];
            float angle = first + (last - first) * t;
            return Vector3.Normalize(u * MathF.Cos(angle) + w * MathF.Sin(angle));
        }

        private Vector3 Sample(Vector3 at, Vector3 way, int link, int part)
        {
            var p = at + way * (part == 0 ? lengths[link] * .5f : lengths[link]);
            if (offsets.IsEmpty) return p;
            var top = up * Vector3.Dot(way, front) - front * Vector3.Dot(way, up);
            if (top.LengthSquared() < .04f) top = up - way * Vector3.Dot(way, up);
            float offset = part == 0 ? (offsets[link] + offsets[link + 1]) * .5f : offsets[link + 1];
            return p + (top.LengthSquared() > 1e-10f ? Vector3.Normalize(top) : up) * offset;
        }

        // A chain already resting against a surface need only keep the room it started with.
        public void Measure(ReadOnlySpan<Vector3> start, ReadOnlySpan<float> radii)
        {
            var at = root;
            for (int i = 0; i < lengths.Length; i++)
            {
                var way = Vector3.Normalize(start[i + 1] - start[i]);
                for (int part = 0; part < 2; part++)
                {
                    float need = part == 0 ? (radii[i] + radii[i + 1]) * .5f : radii[i + 1];
                    var p = Sample(at, way, i, part);
                    if (Vector3.Distance(p, centre) < radius + need)
                        foreach (ref readonly var obstacle in obstacles)
                            need = MathF.Min(need, Gap(p, obstacle));
                    room[i * 2 + part] = need;
                }
                at += way * lengths[i];
            }
        }

        private static float Gap(Vector3 point, in Sweep obstacle) =>
            obstacle.A == obstacle.B && obstacle.RadiusA == obstacle.RadiusB
                ? Vector3.Distance(point, obstacle.A) - obstacle.RadiusA
                : GraspTube.Gap(obstacle, Sweep.Ball(point));

        private bool Fits(float first)
        {
            var at = root;
            for (int i = 0; i < lengths.Length; i++)
            {
                var way = Direction(first, i);
                for (int part = 0; part < 2; part++)
                {
                    var p = Sample(at, way, i, part);
                    float need = room[i * 2 + part];
                    if (Vector3.Distance(p, centre) >= radius + need) continue;
                    foreach (ref readonly var obstacle in obstacles)
                    {
                        if (obstacle.A == obstacle.B && obstacle.RadiusA == 0 && obstacle.RadiusB == 0)
                        {
                            if (need > 0 && Vector3.DistanceSquared(p, obstacle.A) < need * need) return false;
                        }
                        else if (Gap(p, obstacle) < need) return false;
                    }
                }
                at += way * lengths[i];
            }
            return true;
        }

        public float Find(float first, float raise, float previous, out bool clear)
        {
            const float near = 2 * MathF.PI / 180, step = 6 * MathF.PI / 180, fine = .25f * MathF.PI / 180;
            clear = true;
            if (Fits(first)) return first;
            float blocked = first, free = float.NaN;
            if (float.IsFinite(previous) && previous < first)
            {
                float from = MathF.Max(previous, -raise);
                if (Fits(from))
                {
                    free = from;
                    float below = from + near;
                    if (below < first)
                    {
                        if (Fits(below)) free = below;
                        else blocked = below;
                    }
                }
                else blocked = from;
            }
            while (float.IsNaN(free))
            {
                float next = MathF.Max(blocked - step, -raise);
                if (Fits(next)) free = next;
                else if (next <= -raise)
                {
                    clear = false;
                    return -raise;
                }
                else blocked = next;
            }
            while (blocked - free > fine)
            {
                float mid = (free + blocked) * .5f;
                if (Fits(mid)) free = mid;
                else blocked = mid;
            }
            return free;
        }

        public void Write(float first, Span<Vector3> joints)
        {
            joints[0] = root;
            for (int i = 0; i < lengths.Length; i++)
                joints[i + 1] = joints[i] + Direction(first, i) * lengths[i];
        }
    }
}
