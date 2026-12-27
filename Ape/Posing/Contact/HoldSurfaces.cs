using System.Numerics;

namespace Ape.Posing;

/// <summary>A bar of varying radius. Profile rows are height along the unit axis from At and radius there, heights increasing. Past either end the last radius goes on.</summary>
public readonly ref struct ProfileSurface(Vector3 at, Vector3 axis, ReadOnlySpan<Vector2> profile) : IPointGap
{
    private readonly ReadOnlySpan<Vector2> rows = profile;

    public float Radius(float height)
    {
        if (rows.IsEmpty) return float.NaN;
        for (int i = 1; i < rows.Length; i++)
        {
            if (height >= rows[i].X) continue;
            var (a, b) = (rows[i - 1], rows[i]);
            return a.Y + (b.Y - a.Y) * Math.Clamp((height - a.X) / (b.X - a.X), 0, 1);
        }
        return rows[^1].Y;
    }

    public float Gap(Vector3 point)
    {
        var off = point - at;
        float along = Vector3.Dot(off, axis);
        return (off - axis * along).Length() - Radius(along);
    }
}

/// <summary>An endless box with rounded edges along the axis square to both unit directions. Half gives its half widths along those two, Round the edges' radius.</summary>
public readonly record struct RoundedBar(Vector3 At, Vector3 First, Vector3 Second, Vector2 Half, float Round) : IPointGap
{
    public float Gap(Vector3 point)
    {
        var off = point - At;
        float x = MathF.Abs(Vector3.Dot(off, First)) - Half.X + Round, y = MathF.Abs(Vector3.Dot(off, Second)) - Half.Y + Round;
        return new Vector2(MathF.Max(x, 0), MathF.Max(y, 0)).Length() + MathF.Min(MathF.Max(x, y), 0) - Round;
    }
}
