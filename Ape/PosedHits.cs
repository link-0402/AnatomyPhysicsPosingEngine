using System.Numerics;

namespace Ape;

/// <summary>
/// One person's HitSurface with their bones as they are now, to throw balls at: Set once a frame, then Hit as often as needed. Only
/// the patches something comes near are posed, and each once a Set. Both take microseconds and make no garbage, but for a first Set and
/// one with another surface. Used by one thread at a time. It keeps the surface of its last Set.
/// </summary>
public sealed class PosedHits {
    /// <summary>
    /// Metres from the path's start within which skin met from its inside counts: a tip pressed onto the skin is a little way in. Past
    /// that the ball is in the body and on its way out.
    /// </summary>
    const float Behind = .025f;
    /// <summary>The way goes out through a triangle, not along it, from this share of it square to the triangle on.</summary>
    const float Outward = .2f;

    HitSurface? surface;
    // Per bone of the surface: from its place at rest to now, and how far that stretches anything at most.
    Matrix4x4[] skin = [];
    float[] stretch = [];
    // Per patch: a ball round it now, and the Set its vertices were posed for.
    (Vector3 At, float Radius)[] balls = [];
    int[] posed = [];
    Vector3[] places = [];
    int round;
    Vector3 low, high;

    /// <summary>
    /// The bones of the body the surface was made of at these places, model space, in the body's order. Only the surface's Bones are read.
    /// False: there are too few, so they are another body's, and nothing is hit until the next Set.
    /// </summary>
    public bool Set(HitSurface surface, ReadOnlySpan<Matrix4x4> model) {
        if (surface.Bones is [.., var last] && last >= model.Length) {
            this.surface = null;
            return false;
        }
        if (this.surface != surface) {
            (this.surface, round) = (surface, 0);
            (skin, stretch) = (new Matrix4x4[surface.Bones.Length], new float[surface.Bones.Length]);
            (balls, posed) = (new (Vector3, float)[surface.Patches.Length], new int[surface.Patches.Length]);
            places = new Vector3[surface.Rest.Length];
        }
        round++;
        for (int b = 0; b < skin.Length; b++) {
            skin[b] = surface.Undo[b] * model[surface.Bones[b]];
            stretch[b] = Stretch(skin[b]);
        }
        (low, high) = (new(float.PositiveInfinity), new(float.NegativeInfinity));
        for (int p = 0; p < balls.Length; p++) {
            ref readonly var patch = ref surface.Patches[p];
            var bones = surface.PatchBones.AsSpan(patch.FirstBone, patch.BoneCount);
            // The middle goes with the bone that carries most. The others take a vertex off that by no more than their share of how
            // far they'd take the middle.
            var at = Vector3.Transform(patch.Middle, skin[bones[0]]);
            float grown = stretch[bones[0]], off = 0;
            for (int k = 1; k < bones.Length; k++) {
                grown = MathF.Max(grown, stretch[bones[k]]);
                off += surface.PatchMost[patch.FirstBone + k] * Vector3.Distance(Vector3.Transform(patch.Middle, skin[bones[k]]), at);
            }
            // A hundredth of a millimetre for the rounding.
            float radius = patch.Radius * grown + off + 1e-5f;
            balls[p] = (at, radius);
            (low, high) = (Vector3.Min(low, at - new Vector3(radius)), Vector3.Max(high, at + new Vector3(radius)));
        }
        return true;
    }

    // Nothing grows by more. Exact for a scale that is the same all ways, however it is turned, and a little much for others. The
    // longest row alone would be too little for a bone that is turned against its scale.
    static float Stretch(in Matrix4x4 m) {
        Vector3 x = new(m.M11, m.M12, m.M13), y = new(m.M21, m.M22, m.M23), z = new(m.M31, m.M32, m.M33);
        float xy = MathF.Abs(Vector3.Dot(x, y)), yz = MathF.Abs(Vector3.Dot(y, z)), zx = MathF.Abs(Vector3.Dot(z, x));
        return MathF.Sqrt(MathF.Max(x.LengthSquared() + xy + zx, MathF.Max(y.LengthSquared() + xy + yz, z.LengthSquared() + yz + zx)));
    }

    void Pose(int p) {
        posed[p] = round;
        ref readonly var patch = ref surface!.Patches[p];
        for (int v = patch.FirstVertex; v < patch.FirstVertex + patch.VertexCount; v++) {
            Vector3 sum = default;
            for (int k = surface.FirstHold[v]; k < surface.FirstHold[v + 1]; k++) sum += Vector3.Transform(surface.Rest[v], skin[surface.HoldBones[k]]) * surface.HoldWeights[k];
            places[v] = sum / 255;
        }
    }

    /// <summary>
    /// The first place that a ball of this radius, going from here to there in model space, touches. Take: which of the surface's Parts
    /// count (HitSurface.Where), the others are passed through. One that touches already gives the nearest place, Along 0. Skin that
    /// is met from its inside counts only right at the start, clothes from both sides. False: nothing, no Set yet, a negative or
    /// nonfinite radius, or a take made for another surface.
    /// </summary>
    public bool Hit(Vector3 from, Vector3 to, float radius, ReadOnlySpan<bool> take, out SkinHit hit) => Hit(from, to, radius, take, out hit, true);

    /// <summary>For tests: without leaving any triangle out beforehand, or with skin met from its inside from further on.</summary>
    internal bool Hit(Vector3 from, Vector3 to, float radius, ReadOnlySpan<bool> take, out SkinHit hit, bool cull, float behind = Behind) {
        hit = default;
        if (surface == null || take.Length != surface.Parts.Length || !float.IsFinite(radius) || radius < 0) return false;
        var (pathLow, pathHigh) = (Vector3.Min(from, to) - new Vector3(radius), Vector3.Max(from, to) + new Vector3(radius));
        if (cull && Apart(pathLow, pathHigh, low, high)) return false;
        var way = to - from;
        float squared = MathF.Max(way.LengthSquared(), 1e-12f), length = MathF.Sqrt(squared);
        // The best so far. Of several touched at the start the nearest counts.
        float along = 2, near = 0;
        int found = -1;
        Vector3 at = default, bary = default, facing = default;
        for (int p = 0; p < balls.Length; p++) {
            var (middle, reach) = balls[p];
            var toMiddle = middle - from;
            float close = radius + reach;
            if (cull && (toMiddle - way * Math.Clamp(Vector3.Dot(toMiddle, way) / squared, 0, 1)).LengthSquared() > close * close) continue;
            if (posed[p] != round) Pose(p);
            ref readonly var patch = ref surface.Patches[p];
            for (int t = patch.FirstTriangle; t < patch.FirstTriangle + patch.TriangleCount; t++) {
                var (a, b, c) = Corners(patch, t);
                if (Apart(pathLow, pathHigh, Vector3.Min(a, Vector3.Min(b, c)), Vector3.Max(a, Vector3.Max(b, c))) || !take[surface.PartOf[t]]) continue;
                float first = BallSweep.Touch(from, way, radius, a, b, c, along, out var place);
                if (first > along || first > 1) continue;
                float off = first == 0 ? Vector3.DistanceSquared(place, from) : 0;
                if (first == along && off >= near) continue;
                var normal = Vector3.Cross(b - a, c - a);
                var weights = SurfaceMesh.ClosestOn(place, a, b, c);
                var smooth = Facing(patch, t, weights, normal, out bool mirrored);
                if (mirrored) normal = -normal;
                if (!surface.Parts[surface.PartOf[t]].TwoSided && Vector3.Dot(normal, way) > Outward * normal.Length() * length && Vector3.DistanceSquared(place, from) > behind * behind) continue;
                (along, near, found, at, bary, facing) = (first, off, t, place, weights, smooth);
            }
        }
        if (found < 0) return false;
        int part = surface.PartOf[found];
        // Which way a sheet is wound says nothing, and clothes are met from inside too.
        if (surface.Parts[part].TwoSided && Vector3.Dot(facing, from + way * along - at) < 0) facing = -facing;
        hit = new(along, at, facing, part, found, bary);
        return true;
    }

    static bool Apart(Vector3 lowA, Vector3 highA, Vector3 lowB, Vector3 highB) =>
        lowA.X > highB.X || lowA.Y > highB.Y || lowA.Z > highB.Z || highA.X < lowB.X || highA.Y < lowB.Y || highA.Z < lowB.Z;

    (Vector3 A, Vector3 B, Vector3 C) Corners(in HitSurface.Patch patch, int triangle) => (places[patch.FirstVertex + surface!.Corners[triangle * 3]],
        places[patch.FirstVertex + surface.Corners[triangle * 3 + 1]], places[patch.FirstVertex + surface.Corners[triangle * 3 + 2]]);

    // The smooth facing at rest, carried by two lines in the skin as BodySpot does it: a stretched bone would tilt the normal itself.
    Vector3 Facing(in HitSurface.Patch patch, int triangle, Vector3 bary, Vector3 flat, out bool mirrored) {
        Matrix4x4 blend = default;
        Vector3 rest = default;
        for (int c = 0; c < 3; c++) {
            int v = patch.FirstVertex + surface!.Corners[triangle * 3 + c];
            rest += surface.Normals[v] * bary[c];
            for (int k = surface.FirstHold[v]; k < surface.FirstHold[v + 1]; k++) blend += skin[surface.HoldBones[k]] * (surface.HoldWeights[k] / 255f * bary[c]);
        }
        var along = Vector3.Cross(rest, MathF.Abs(rest.X) < .6f * rest.Length() ? Vector3.UnitX : Vector3.UnitY);
        var facing = Vector3.Cross(Vector3.TransformNormal(along, blend), Vector3.TransformNormal(Vector3.Cross(rest, along), blend));
        if (!(facing.LengthSquared() > 1e-12f)) facing = flat;
        // A reflection reverses both the triangle winding and the cross product of its tangents.
        mirrored = blend.GetDeterminant() < 0;
        if (mirrored) facing = -facing;
        return facing.LengthSquared() > 0 ? Vector3.Normalize(facing) : Vector3.UnitY;
    }

    /// <summary>For tests: a patch's ball and its vertices as they are now.</summary>
    internal (Vector3 At, float Radius) Ball(int patch) => balls[patch];
    internal ReadOnlySpan<Vector3> Vertices(int patch) {
        if (posed[patch] != round) Pose(patch);
        return places.AsSpan(surface!.Patches[patch].FirstVertex, surface.Patches[patch].VertexCount);
    }
    /// <summary>What it takes beside the surface.</summary>
    internal long Bytes => skin.Length * 68L + balls.Length * 20L + places.Length * 12L;
}

/// <summary>A moving ball against one triangle, exactly.</summary>
static class BallSweep {
    /// <summary>The first share, 0 to 1, of the way at which a ball from here touches the triangle, and where. 2: never, or not before this one.</summary>
    public static float Touch(Vector3 from, Vector3 way, float radius, Vector3 a, Vector3 b, Vector3 c, float before, out Vector3 at) {
        at = default;
        var normal = Vector3.Cross(b - a, c - a);
        float size = normal.Length();
        if (size < 1e-12f) return 2;
        normal /= size;
        // From the plane, and towards which side.
        float off = Vector3.Dot(from - a, normal), speed = Vector3.Dot(way, normal);
        if (off < 0) (off, speed, normal) = (-off, -speed, -normal);
        if (off > radius && off + speed > radius) return 2;
        if (off <= radius) {
            at = Nearest(from, a, b, c);
            if (Vector3.DistanceSquared(from, at) <= radius * radius) return 0;
        } else {
            // It can't touch the triangle before its plane, and if it touches that inside the triangle, that is it.
            float t = (off - radius) / -speed;
            if (t >= before || t > 1) return 2;
            var touched = from + way * t - normal * radius;
            at = Nearest(touched, a, b, c);
            if (Vector3.DistanceSquared(touched, at) < 1e-10f) return t;
        }
        float first = 2;
        Edge(from, way, radius, a, b, ref first, ref at);
        Edge(from, way, radius, b, c, ref first, ref at);
        Edge(from, way, radius, c, a, ref first, ref at);
        return first;
    }

    static Vector3 Nearest(Vector3 to, Vector3 a, Vector3 b, Vector3 c) => SurfaceMesh.ClosestOn(to, a, b, c) is var w ? a * w.X + b * w.Y + c * w.Z : default;

    // The middle's way against a pipe round the edge, and past its ends against a ball round each.
    static void Edge(Vector3 from, Vector3 way, float radius, Vector3 a, Vector3 b, ref float first, ref Vector3 at) {
        Vector3 edge = b - a, start = from - a;
        float edges = edge.LengthSquared(), ways = way.LengthSquared(), both = Vector3.Dot(edge, way), begin = Vector3.Dot(edge, start);
        float square = edges * ways - both * both;
        float half, constant;
        if (square <= 1e-6f * edges * ways) {
            // Nearly parallel: form the transverse motion directly, without subtracting nearly equal squares.
            var across = Vector3.Cross(edge, way);
            var off = Vector3.Cross(edge, start);
            square = across.LengthSquared();
            half = Vector3.Dot(off, across);
            constant = off.LengthSquared() - edges * radius * radius;
        } else {
            half = edges * Vector3.Dot(start, way) - begin * both;
            constant = edges * (start.LengthSquared() - radius * radius) - begin * begin;
        }
        if (square > 0) {
            float root = half * half - square * constant;
            if (root < 0) return;
            float t = (-half - MathF.Sqrt(root)) / square, on = begin + t * both;
            if (t >= 0 && t <= 1 && on >= 0 && on <= edges) {
                if (t < first) (first, at) = (t, a + edge * (on / edges));
                return;
            }
        }
        Corner(from, way, radius, a, ref first, ref at);
        Corner(from, way, radius, b, ref first, ref at);
    }

    static void Corner(Vector3 from, Vector3 way, float radius, Vector3 corner, ref float first, ref Vector3 at) {
        var start = from - corner;
        float ways = way.LengthSquared(), half = Vector3.Dot(start, way), root = half * half - ways * (start.LengthSquared() - radius * radius);
        if (root < 0 || ways < 1e-14f) return;
        float t = (-half - MathF.Sqrt(root)) / ways;
        if (t >= 0 && t <= 1 && t < first) (first, at) = (t, corner);
    }
}
