using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// Find the surface point nearest a place that faces much the same way, so the far side of a gap doesn't win.
/// Offer the points in any order. Normals and the facing are unit vectors, minimum is the least cosine between them.
/// </summary>
public struct NearestFacing(Vector3 at, Vector3 facing, float minimum)
{
    private float off = float.MaxValue, anyOff = float.MaxValue;

    /// <summary>The nearest one facing that way, or -1.</summary>
    public int Index { get; private set; } = -1;
    /// <summary>The nearest one whichever way it faces, or -1.</summary>
    public int Any { get; private set; } = -1;

    public void Offer(int index, Vector3 point, Vector3 normal)
    {
        float d = Vector3.DistanceSquared(point, at);
        if (d < anyOff)
            (Any, anyOff) = (index, d);
        if (d < off && Vector3.Dot(normal, facing) > minimum)
            (Index, off) = (index, d);
    }
}

/// <summary>
/// The maths of the body surface: a ray against a triangle, a triangle's closest point (Ericson, Real-Time Collision Detection 5.1.5), and a
/// transform as a matrix. System.Numerics uses row vectors throughout. Pure.
/// </summary>
public static class SkinMath
{
    /// <summary>
    /// Whether the ray hits the triangle, from either side (Möller-Trumbore), and only ahead of <paramref name="origin"/>.
    /// <paramref name="barycentric"/> holds the weights of <paramref name="b"/> and <paramref name="c"/>.
    /// </summary>
    public static bool Hit(Vector3 origin, Vector3 direction, Vector3 a, Vector3 b, Vector3 c, out float distance, out Vector2 barycentric)
    {
        distance = 0;
        barycentric = default;
        var (ab, ac) = (b - a, c - a);
        var p = Vector3.Cross(direction, ac);
        var det = Vector3.Dot(ab, p);
        if (MathF.Abs(det) < 1e-12f)
            return false;
        var s = origin - a;
        var u = Vector3.Dot(s, p) / det;
        if (u is < 0 or > 1)
            return false;
        var q = Vector3.Cross(s, ab);
        var v = Vector3.Dot(direction, q) / det;
        if (v < 0 || u + v > 1)
            return false;
        var t = Vector3.Dot(ac, q) / det;
        // Also false for NaN: a corner or ray that isn't a number never hits.
        if (!(t > 0))
            return false;
        (distance, barycentric) = (t, new Vector2(u, v));
        return true;
    }

    /// <summary>
    /// The point of triangle abc closest to <paramref name="p"/>, with its barycentric weights of a, b and c (Ericson's
    /// <c>ClosestPtPointTriangle</c>, by Voronoi region).
    /// </summary>
    public static Vector3 Closest(Vector3 p, Vector3 a, Vector3 b, Vector3 c, out Vector3 weights)
    {
        var ab = b - a;
        var ac = c - a;
        var ap = p - a;
        var d1 = Vector3.Dot(ab, ap);
        var d2 = Vector3.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0)
        {
            weights = new Vector3(1, 0, 0);
            return a;
        }
        var bp = p - b;
        var d3 = Vector3.Dot(ab, bp);
        var d4 = Vector3.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3)
        {
            weights = new Vector3(0, 1, 0);
            return b;
        }
        var vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
        {
            var v = d1 / (d1 - d3);
            weights = new Vector3(1 - v, v, 0);
            return a + v * ab;
        }
        var cp = p - c;
        var d5 = Vector3.Dot(ab, cp);
        var d6 = Vector3.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6)
        {
            weights = new Vector3(0, 0, 1);
            return c;
        }
        var vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
        {
            var w = d2 / (d2 - d6);
            weights = new Vector3(1 - w, 0, w);
            return a + w * ac;
        }
        var va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
        {
            var w = (d4 - d3) / (d4 - d3 + (d5 - d6));
            weights = new Vector3(0, 1 - w, w);
            return b + w * (c - b);
        }
        var denominator = va + vb + vc;
        if (!(MathF.Abs(denominator) > 1e-30f))
        {
            // A triangle without area: its first corner.
            weights = new Vector3(1, 0, 0);
            return a;
        }
        var inverse = 1 / denominator;
        var vv = vb * inverse;
        var ww = vc * inverse;
        weights = new Vector3(1 - vv - ww, vv, ww);
        return a + ab * vv + ac * ww;
    }

    /// <summary>
    /// What takes a surface point from rest to the pose. Supply the bones that can be read, each with its weight.
    /// They share out what the others leave. False with less than a hundredth of the weight, or if the blend isn't finite.
    /// </summary>
    public static bool Blend(ReadOnlySpan<Matrix4x4> bones, ReadOnlySpan<float> weights, out Matrix4x4 blend)
    {
        blend = default;
        if (bones.Length != weights.Length)
            return false;
        Matrix4x4 sum = default;
        float total = 0;
        for (int i = 0; i < bones.Length; i++)
        {
            sum += bones[i] * weights[i];
            total += weights[i];
        }
        if (!(total >= .01f))
            return false;
        sum *= 1 / total;
        sum.M44 = 1;
        if (!float.IsFinite(sum.M41 + sum.M42 + sum.M43 + sum.M11 + sum.M22 + sum.M33))
            return false;
        blend = sum;
        return true;
    }

    /// <summary>A transform as a matrix for row vectors: scale, then rotation, then translation.</summary>
    public static Matrix4x4 Matrix(MotionTransform transform)
        => Matrix4x4.CreateScale(transform.Scale) * Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(transform.Rotation)) *
           Matrix4x4.CreateTranslation(transform.Position);
}
