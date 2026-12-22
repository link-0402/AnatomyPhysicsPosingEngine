using System.Numerics;

namespace LinkIk;

/// <summary>
/// Seating a hand on the skin round it: a few points of the palm's skin (the heel of the hand, the
/// four finger bases) against the skin's points round the hand - their spots and outward facings, the hand's model space.
/// The hand is tilted onto the skin first (a hand resting on it lies along it: the skin under a palm on the back or the
/// waist slopes some 10 degrees off the spot's own facing), then lifted for what's left - so it bridges a hollow (the small
/// of the back) instead of sinking its heel and fingers into the rims. No triangles: the skin round the hand is dense
/// enough (some 450 points over 16 cm).
/// </summary>
public static class HandSeat {
    private const int Nearest = 4;   // (a sample's height: from this many of the skin's points nearest it)
    private const float Spread = 0.05f;   // (the samples with skin near: spread over the palm this well at least, for a plane - see Seat)

    /// <summary>How far <paramref name="p"/> is out of the skin (below 0: inside it), from the skin's points within
    /// <paramref name="reach"/> of it - each one's height along its own facing, the nearest counting most. NaN: none that near.</summary>
    public static float HeightAbove(ReadOnlySpan<Vector3> at, ReadOnlySpan<Vector3> facing, Vector3 p, float reach) {
        Span<int> best = stackalloc int[Nearest];
        Span<float> bestD = stackalloc float[Nearest];
        var found = 0;
        var most = reach * reach;
        // (written out by component: a Debug build calls each Vector3 operator, and this runs some 2000 times a hand)
        var length = Math.Min(at.Length, facing.Length);
        for(var i = 0; i < length; i++) {
            var q = at[i];
            float dx = p.X - q.X, dy = p.Y - q.Y, dz = p.Z - q.Z;
            var d2 = dx * dx + dy * dy + dz * dz;
            if(d2 >= most) continue;
            // (kept nearest first; all kept: it takes the furthest one's place - nearer than that, as `most` says)
            var k = found < Nearest ? found++ : Nearest - 1;
            while(k > 0 && bestD[k - 1] > d2) { best[k] = best[k - 1]; bestD[k] = bestD[k - 1]; k--; }
            best[k] = i;
            bestD[k] = d2;
            if(found == Nearest) most = bestD[Nearest - 1];
        }
        if(found == 0) return float.NaN;
        float sum = 0, weights = 0;
        for(var k = 0; k < found; k++) {
            var i = best[k];
            var w = 1 / (MathF.Sqrt(bestD[k]) + reach * 0.1f);
            sum += w * Vector3.Dot(p - at[i], facing[i]);
            weights += w;
        }
        return sum / weights;
    }

    /// <summary>The hand's frame from its palm's facing (toward the skin) and its fingers' way: <paramref name="along"/> the
    /// fingers (flat to the palm), <paramref name="face"/> the facing, <paramref name="across"/> = face x along.</summary>
    public static void Frame(Vector3 palmFace, Vector3 fingers, out Vector3 along, out Vector3 face, out Vector3 across) {
        face = Unit(palmFace, -Vector3.UnitY);
        along = Unit(fingers - face * Vector3.Dot(fingers, face), Unit(Vector3.Cross(face, Vector3.UnitX), Vector3.UnitZ));
        across = Vector3.Cross(face, along);
    }

    /// <summary>A sample of the palm's skin: <paramref name="offset"/> (along the fingers, along the facing, across - from
    /// the palm's middle on its bones) in the frame (Frame), <paramref name="grow"/> as big, <paramref name="depth"/> off the
    /// bones toward the skin.</summary>
    public static Vector3 Place(Vector3 palm, Vector3 along, Vector3 face, Vector3 across, Vector3 offset, float grow, float depth) =>
        palm + (along * offset.X + face * offset.Y + across * offset.Z) * grow + face * depth;

    /// <summary>A hand tilted onto skin sloping by <paramref name="slope"/> under it (Seat's): its facing and fingers' way
    /// turned so its palm's outward is the skin's - about the palm's middle, which stays where it is.</summary>
    public static void Turned(Vector3 palmFace, Vector3 fingers, Vector2 slope, out Vector3 faceTurned, out Vector3 fingersTurned) {
        if(slope.LengthSquared() < 1e-12f) { (faceTurned, fingersTurned) = (palmFace, fingers); return; }
        Frame(palmFace, fingers, out var along, out var face, out var across);
        var turn = TurnOf(along, face, across, slope);
        faceTurned = Vector3.Transform(palmFace, turn);
        fingersTurned = Vector3.Transform(fingers, turn);
    }

    // (the palm's outward, -face, turned to the skin's under it: its slope's sines along the fingers and across are that
    // outward's parts along them - so the far end of an axis sloping up comes down onto the skin)
    private static Quaternion TurnOf(Vector3 along, Vector3 face, Vector3 across, Vector2 slope) {
        var up = -face;
        var level = MathF.Sqrt(MathF.Max(0, 1 - slope.X * slope.X - slope.Y * slope.Y));
        var upThere = Unit(along * slope.X + up * level + across * slope.Y, up);
        var axis = Vector3.Cross(up, upThere);
        var sin = axis.Length();
        if(sin < 1e-7f) return Quaternion.Identity;
        return Quaternion.CreateFromAxisAngle(axis / sin, MathF.Atan2(sin, Vector3.Dot(up, upThere)));
    }

    /// <summary>
    /// Seats a hand on the skin. Its samples (<paramref name="offsets"/>, placed round <paramref name="palm"/> as Place does,
    /// in the frame of <paramref name="palmFace"/> and <paramref name="fingers"/>) are tilted onto the skin first: the
    /// least-squares plane of their heights over the palm (h = a + b along + c across - over a flat patch b and c are the
    /// sines of its slope) made level, turned about the palm's middle, <paramref name="tiltMost"/> (radians) at most - that
    /// slope (b, c) is <paramref name="slope"/>, as Turned takes it. Fewer than three with skin near, or not spread over the
    /// palm (in a line - the four finger bases alone): not tilted. Then lifted along <paramref name="way"/> till none is
    /// inside it (Lift, <paramref name="most"/> at most): returned. <paramref name="reach"/>: how far round a sample the skin
    /// is looked for. <paramref name="tiltFrom"/>: only a hand that would sink is tilted - in full with its deepest sample
    /// this far inside the skin as posed, less the less it is, not at all with none inside (a hand that fits as it's aimed,
    /// on a dome, a cheek, stays as aimed); 0: always in full.
    /// </summary>
    public static float Seat(ReadOnlySpan<Vector3> at, ReadOnlySpan<Vector3> facing, Vector3 palm, Vector3 palmFace, Vector3 fingers, ReadOnlySpan<Vector3> offsets,
        float grow, float depth, Vector3 way, float reach, float tiltMost, float most, out Vector2 slope, float tiltFrom = 0) {
        slope = Vector2.Zero;
        var lowest = 0f;
        var count = Math.Min(offsets.Length, 8);
        Frame(palmFace, fingers, out var along, out var face, out var across);
        Span<Vector3> placed = stackalloc Vector3[count];
        Span<float> x = stackalloc float[count], z = stackalloc float[count], h = stackalloc float[count];
        var n = 0;
        float mx = 0, mz = 0, mh = 0;
        for(var k = 0; k < count; k++) {
            placed[k] = Place(palm, along, face, across, offsets[k], grow, depth);
            var height = HeightAbove(at, facing, placed[k], reach);
            if(!float.IsFinite(height)) continue;
            if(height < lowest) lowest = height;
            var off = placed[k] - palm;
            (x[n], z[n], h[n]) = (Vector3.Dot(off, along), Vector3.Dot(off, across), height);
            (mx, mz, mh) = (mx + x[n], mz + z[n], mh + h[n]);
            n++;
        }
        if(n >= 3) {
            (mx, mz, mh) = (mx / n, mz / n, mh / n);
            float xx = 0, xz = 0, zz = 0, xh = 0, zh = 0;
            for(var k = 0; k < n; k++) {
                float u = x[k] - mx, w = z[k] - mz, d = h[k] - mh;
                xx += u * u; xz += u * w; zz += w * w; xh += u * d; zh += w * d;
            }
            var det = xx * zz - xz * xz;
            // (det / (xx + zz)^2: about the narrow way's spread against the wide way's - 0 for samples in a line; the five
            // 0.19, the four finger bases alone (a shallow arc) about 0.01)
            if(det > Spread * (xx + zz) * (xx + zz) && det > 1e-20f) {
                slope = new Vector2((xh * zz - zh * xz) / det, (zh * xx - xh * xz) / det);
                var sinMost = MathF.Sin(Math.Clamp(tiltMost, 0, MathF.PI / 2));
                var steep = slope.Length();
                if(!float.IsFinite(steep)) slope = Vector2.Zero;
                else if(steep > sinMost) slope *= sinMost / steep;
                if(tiltFrom > 0) slope *= Math.Clamp(-lowest / tiltFrom, 0, 1);
            }
        }
        if(slope != Vector2.Zero) {
            var turn = TurnOf(along, face, across, slope);
            for(var k = 0; k < count; k++) placed[k] = palm + Vector3.Transform(placed[k] - palm, turn);
        }
        return Lift(at, facing, placed, way, reach, most);
    }

    private static Vector3 Unit(Vector3 v, Vector3 fallback) {
        var l = v.Length();
        return l > 1e-8f && float.IsFinite(l) ? v / l : fallback;
    }

    /// <summary>How far to lift a hand along <paramref name="way"/> (its palm's outward) so none of <paramref name="samples"/>
    /// (points of its palm's skin, as posed) is inside the skin: the deepest one's depth, taken again from where that puts
    /// them (a groove's sides slope - a few rounds), <paramref name="most"/> at most. <paramref name="reach"/>: how far round
    /// a sample the skin is looked for (one with none that near counts as out of it).</summary>
    public static float Lift(ReadOnlySpan<Vector3> at, ReadOnlySpan<Vector3> facing, ReadOnlySpan<Vector3> samples, Vector3 way, float reach, float most) {
        // (first, for each sample, the skin's points that can be near it however far it's lifted - within reach of the way it
        // goes up: a few dozen of the 450, so the rounds after look through those only. More than room for: all of them)
        const int Room = 64;
        var count = Math.Min(samples.Length, 8);
        Span<Vector3> nearAt = stackalloc Vector3[8 * Room];
        Span<Vector3> nearFacing = stackalloc Vector3[8 * Room];
        Span<int> found = stackalloc int[8];
        found.Clear();
        var reach2 = reach * reach;
        var length = Math.Min(at.Length, facing.Length);
        float wx = way.X, wy = way.Y, wz = way.Z;
        for(var k = 0; k < count; k++) {
            var s = samples[k];
            float sx = s.X, sy = s.Y, sz = s.Z;
            var n = 0;
            for(var i = 0; i < length && n <= Room; i++) {
                var q = at[i];
                float ox = q.X - sx, oy = q.Y - sy, oz = q.Z - sz;
                var t = ox * wx + oy * wy + oz * wz;
                t = t < 0 ? 0 : t > most ? most : t;
                float dx = ox - wx * t, dy = oy - wy * t, dz = oz - wz * t;
                if(dx * dx + dy * dy + dz * dz >= reach2) continue;
                if(n < Room) { nearAt[k * Room + n] = q; nearFacing[k * Room + n] = facing[i]; }
                n++;
            }
            found[k] = n;
        }
        float HeightOf(int k, Vector3 p, ReadOnlySpan<Vector3> allAt, ReadOnlySpan<Vector3> allFacing, Span<Vector3> someAt, Span<Vector3> someFacing, Span<int> some) =>
            some[k] > Room ? HeightAbove(allAt, allFacing, p, reach) : HeightAbove(someAt.Slice(k * Room, some[k]), someFacing.Slice(k * Room, some[k]), p, reach);
        var lift = 0f;
        for(var round = 0; round < 4; round++) {
            var deepest = 0f;
            for(var k = 0; k < samples.Length; k++) {
                var p = samples[k] + way * lift;
                var h = k < count ? HeightOf(k, p, at, facing, nearAt, nearFacing, found) : HeightAbove(at, facing, p, reach);
                if(float.IsFinite(h) && -h > deepest) deepest = -h;
            }
            if(deepest <= 1e-4f || lift >= most) break;
            lift = MathF.Min(most, lift + deepest);
        }
        return lift;
    }
}
