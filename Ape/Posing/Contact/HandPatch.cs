using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Oriented points in drawn metres, borrowed for repeated finger trials. With two scratch integers per point
/// the neighbourhood is indexed once. Keep all three spans unchanged until the last query.
/// </summary>
public readonly ref struct HandPatch : IPointGap
{
    private readonly ReadOnlySpan<Vector3> points, normals;
    private readonly ReadOnlySpan<int> heads, next;
    private readonly float size;

    /// <summary>Use the given distance both as the cell size and the range over which a facing gives the sign.</summary>
    public HandPatch(ReadOnlySpan<Vector3> points, ReadOnlySpan<Vector3> normals, float signedWithin, Span<int> scratch = default)
    {
        this.points = points[..Math.Min(points.Length, normals.Length)];
        this.normals = normals;
        size = signedWithin;
        int n = this.points.Length;
        if (n == 0 || scratch.Length / 2 < n) return;
        var links = scratch[..n];
        var buckets = scratch[n..];
        buckets.Fill(-1);
        // Link backwards so ties within a cell keep the order of the points.
        for (int i = n - 1; i >= 0; i--)
        {
            var cell = Cell(points[i], signedWithin);
            int slot = Slot(cell.X, cell.Y, cell.Z, buckets.Length);
            links[i] = buckets[slot];
            buckets[slot] = i;
        }
        heads = buckets;
        next = links;
    }

    private static (int X, int Y, int Z) Cell(Vector3 p, float size) =>
        ((int)MathF.Floor(p.X / size), (int)MathF.Floor(p.Y / size), (int)MathF.Floor(p.Z / size));

    private static int Slot(int x, int y, int z, int count) =>
        (int)(unchecked((uint)(x * 73856093 ^ y * 19349663 ^ z * 83492791)) % (uint)count);

    /// <summary>
    /// Gap to the mean of the nearest five points in this cell and its neighbours. Negative inside.
    /// Beyond the signed range the edge of a patch says nothing about which side a point is on.
    /// No neighbour gives a clear gap of one and a half cells. For one question about a patch there is <see cref="HandSeat.Gap"/>.
    /// </summary>
    public float Gap(Vector3 point)
    {
        if (!(size > 0) || !float.IsFinite(size + point.LengthSquared())) return float.NaN;
        Span<(float Distance, int Cell, int Index)> best = stackalloc (float, int, int)[5];
        int count = 0;
        var (x, y, z) = Cell(point, size);
        if (heads.IsEmpty)
        {
            for (int i = 0; i < points.Length; i++)
            {
                var cell = Cell(points[i], size);
                int dx = cell.X - x, dy = cell.Y - y, dz = cell.Z - z;
                if (dx is < -1 or > 1 || dy is < -1 or > 1 || dz is < -1 or > 1) continue;
                Add(best, ref count, Vector3.DistanceSquared(point, points[i]), dx * 9 + dy * 3 + dz, i);
            }
        }
        else
        {
            for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
            for (int dz = -1; dz <= 1; dz++)
            {
                int slot = Slot(x + dx, y + dy, z + dz, heads.Length);
                for (int i = heads[slot]; i >= 0; i = next[i])
                {
                    if (Cell(points[i], size) != (x + dx, y + dy, z + dz)) continue;
                    Add(best, ref count, Vector3.DistanceSquared(point, points[i]), dx * 9 + dy * 3 + dz, i);
                }
            }
        }
        if (count == 0) return 1.5f * size;
        Vector3 centre = default, facing = default;
        for (int k = 0; k < count; k++)
        {
            centre += points[best[k].Index];
            facing += normals[best[k].Index];
        }
        var off = point - centre / count;
        if (off.LengthSquared() > size * size) return off.Length();
        return Vector3.Dot(off, facing.LengthSquared() > 1e-8f ? Vector3.Normalize(facing) : normals[best[0].Index]);
    }

    private static void Add(Span<(float Distance, int Cell, int Index)> best, ref int count, float distance, int cell, int index)
    {
        int k = count;
        while (k > 0 && (best[k - 1].Distance > distance || best[k - 1].Distance == distance && best[k - 1].Cell > cell))
        {
            if (k < best.Length) best[k] = best[k - 1];
            k--;
        }
        if (k == best.Length) return;
        best[k] = (distance, cell, index);
        if (count < best.Length) count++;
    }
}
