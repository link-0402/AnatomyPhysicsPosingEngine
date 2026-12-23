using System.Numerics;
using System.Runtime.InteropServices;
using static Ape.BodyShape;

namespace Ape;

/// <summary>
/// Where bare skin stands out the most over the skin round it: a nipple. Its bone says less: it carries a wide patch whose
/// middle lies about a centimetre beside the tip, and many bodies lack it. Looked for on coarse cells first and on fine ones
/// only round the best of them, which is what makes it cheap.
/// </summary>
static class BodyBump {
    /// <summary>The ring round a place that it stands out over.</summary>
    const float Inner = .008f, Outer = .014f;
    /// <summary>What it stands out at least, and how many times as much as the next best bump: real ones are 3.5 to 6 mm, and a chest has others of 2.5.</summary>
    const float Least = .003f, Clear = 1.3f;
    /// <summary>The widths of the cells, and how far round a coarse one the fine ones are looked at.</summary>
    const float Coarse = .004f, Fine = .0015f, Round = .005f;
    /// <summary>A longer triangle is torn.</summary>
    const float Torn = .2f;
    /// <summary>How far out cloth still lies over it, and where round it that is asked: not at the tip, where a ring or a bar can be.</summary>
    const float Over = .05f, Beside = .01f;
    const int Ways = 8;

    /// <summary>All the skin in one cell as one place. Next: another cell in the same bucket, or -1.</summary>
    struct Cell {
        public Vector3 At, Way;
        public float Size;
        public int Next;
    }

    /// <summary>The cells, and the first one of each bucket. A bucket is as wide as the ring reaches.</summary>
    readonly record struct Skin(List<Cell> Cells, int[] First, Vector3 Low, int Wide, int Tall, int Deep);

    /// <summary>
    /// The tip of the bump on the skin in this box, of the places and facings that take wants. Null: none stands out enough or
    /// clearly the most, the skin ends beside it, or cloth lies over it.
    /// </summary>
    public static BodySpot? Find(Source source, Vector3 low, Vector3 high, Func<Vector3, Vector3, bool> take) {
        using var some = source.Scratch.Open();
        var body = source.Body;
        var ring = new Vector3(Outer);
        var near = Near(source, source.Faces, low - ring, high + ring, cloth: false);
        var skin = Cut(source, near, low - ring, high + ring, Coarse);
        var highs = source.Scratch.List<float>();
        foreach (ref readonly var cell in CollectionsMarshal.AsSpan(skin.Cells)) highs.Add(Vector3.Clamp(cell.At, low, high) == cell.At && take(cell.At, Vector3.Normalize(cell.Way)) ? High(skin, cell) : float.NegativeInfinity);
        int first = -1, second = -1;
        for (int i = 0; i < highs.Count; i++)
            if (highs[i] > (first < 0 ? Least / 2 : highs[first])) first = i;
        if (first < 0) return null;
        for (int i = 0; i < highs.Count; i++)
            if (highs[i] > (second < 0 ? 0 : highs[second]) && Vector3.DistanceSquared(skin.Cells[i].At, skin.Cells[first].At) > Outer * Outer) second = i;
        var (tip, most) = Refined(skin.Cells[first].At);
        if (!(most >= Least) || second >= 0 && Refined(skin.Cells[second].At).High * Clear > most) return null;

        (int Triangle, Vector3 Bary, float Off) nearest = (-1, default, float.PositiveInfinity);
        foreach (ref readonly var f in CollectionsMarshal.AsSpan(near)) {
            var bary = SurfaceMesh.ClosestOn(tip.At, body.Rest[f.A], body.Rest[f.B], body.Rest[f.C]);
            float off = Vector3.DistanceSquared(tip.At, body.Rest[f.A] * bary.X + body.Rest[f.B] * bary.Y + body.Rest[f.C] * bary.Z);
            if (off < nearest.Off && Vector3.Dot(BodySpot.Facing(body, f.A, f.B, f.C, bary), tip.Way) > 0) nearest = (f.Triangle, bary, off);
        }
        return nearest.Triangle < 0 || Covered(source, tip.At, Vector3.Normalize(tip.Way)) ? null : BodySpot.On(body, nearest.Triangle, nearest.Bary);

        (Cell Tip, float High) Refined(Vector3 at) {
            using var some = source.Scratch.Open();
            var reach = new Vector3(Round + Outer);
            var fine = Cut(source, near, at - reach, at + reach, Fine);
            var found = source.Scratch.List<(Cell Cell, float High)>();
            (Cell Tip, float High) best = (default, float.NegativeInfinity);
            foreach (ref readonly var cell in CollectionsMarshal.AsSpan(fine.Cells)) {
                if (Vector3.DistanceSquared(cell.At, at) > Round * Round) continue;
                found.Add((cell, High(fine, cell)));
                if (found[^1].High > best.High) best = found[^1];
            }
            // The middle of the top: which cell is the highest hangs on where the cells begin.
            var (sum, size) = (Vector3.Zero, 0f);
            foreach (var (cell, high) in found)
                if (high >= best.High * .95f) (sum, size) = (sum + cell.At * cell.Size, size + cell.Size);
            return size > 0 ? (best.Tip with { At = sum / size }, best.High) : best;
        }
    }

    static List<Face> Near(Source source, List<Face> faces, Vector3 low, Vector3 high, bool cloth) {
        var rest = source.Body.Rest;
        var near = source.Scratch.List<Face>();
        foreach (ref readonly var f in CollectionsMarshal.AsSpan(faces)) {
            if (f.Piece >= 0 != cloth || f.Longest > Torn) continue;
            var a = rest[f.A];
            // Most lie nowhere near.
            if (Vector3.Clamp(a, low - new Vector3(f.Longest), high + new Vector3(f.Longest)) != a) continue;
            var (b, c) = (rest[f.B], rest[f.C]);
            var (least, most) = (Vector3.Min(a, Vector3.Min(b, c)), Vector3.Max(a, Vector3.Max(b, c)));
            if (Vector3.Min(least, high) == least && Vector3.Max(most, low) == most) near.Add(f);
        }
        return near;
    }

    /// <summary>The skin in the box, in cells that wide.</summary>
    static Skin Cut(Source source, List<Face> faces, Vector3 low, Vector3 high, float width) {
        var body = source.Body;
        var size = high - low;
        int wide = (int)(size.X / width) + 1, tall = (int)(size.Y / width) + 1, deep = (int)(size.Z / width) + 1;
        // One more than its place in the list, 0 while empty.
        var known = source.Scratch.Array<int>(wide * tall * deep);
        var cells = source.Scratch.List<Cell>();
        foreach (ref readonly var f in CollectionsMarshal.AsSpan(faces)) {
            var (a, b, c) = (body.Rest[f.A], body.Rest[f.B], body.Rest[f.C]);
            int steps = Math.Max((int)MathF.Ceiling(f.Longest / width), 1);
            float share = Vector3.Cross(b - a, c - a).Length() / 2 / (steps * steps);
            for (int i = 0; i < steps; i++)
                for (int j = 0; j < 2 * (steps - i) - 1; j++) {
                    // As BodyShape.Points.
                    float third = j % 2 == 0 ? 1 / 3f : 2 / 3f, v = (i + third) / steps, w = (j / 2 + third) / steps;
                    var bary = new Vector3(1 - v - w, v, w);
                    var at = a * bary.X + b * v + c * w;
                    if (Vector3.Clamp(at, low, high) != at) continue;
                    var place = (at - low) / width;
                    ref int cell = ref known[((int)place.X * tall + (int)place.Y) * deep + (int)place.Z];
                    if (cell == 0) {
                        cells.Add(default);
                        cell = cells.Count;
                    }
                    ref var there = ref CollectionsMarshal.AsSpan(cells)[cell - 1];
                    there.At += at * share;
                    there.Way += BodySpot.Facing(body, f.A, f.B, f.C, bary) * share;
                    there.Size += share;
                }
        }
        cells.RemoveAll(c => !(c.Size > 0) || !(c.Way.LengthSquared() > 0));
        var skin = new Skin(cells, [], low, (int)(size.X / Outer) + 1, (int)(size.Y / Outer) + 1, (int)(size.Z / Outer) + 1);
        skin = skin with { First = source.Scratch.Array<int>(skin.Wide * skin.Tall * skin.Deep) };
        skin.First.AsSpan(0, skin.Wide * skin.Tall * skin.Deep).Fill(-1);
        var all = CollectionsMarshal.AsSpan(cells);
        for (int i = 0; i < all.Length; i++) {
            all[i].At /= all[i].Size;
            var place = (all[i].At - low) / Outer;
            ref int first = ref skin.First[((int)place.X * skin.Tall + (int)place.Y) * skin.Deep + (int)place.Z];
            (all[i].Next, first) = (first, i);
        }
        return skin;
    }

    /// <summary>How far a place stands out over the ring round it, the way the ring faces. Nothing where the skin doesn't go all the way round it, as at a hem.</summary>
    static float High(Skin skin, Cell place) {
        var (middle, way, size) = (Vector3.Zero, Vector3.Zero, 0f);
        var across = Vector3.Normalize(Vector3.Cross(place.Way, MathF.Abs(place.Way.Y) < .9f * place.Way.Length() ? Vector3.UnitY : Vector3.UnitX));
        var along = Vector3.Normalize(Vector3.Cross(place.Way, across));
        int sides = 0;
        var bucket = (place.At - skin.Low) / Outer;
        var cells = CollectionsMarshal.AsSpan(skin.Cells);
        for (int x = Math.Max((int)bucket.X - 1, 0); x <= bucket.X + 1 && x < skin.Wide; x++)
            for (int y = Math.Max((int)bucket.Y - 1, 0); y <= bucket.Y + 1 && y < skin.Tall; y++)
                for (int z = Math.Max((int)bucket.Z - 1, 0); z <= bucket.Z + 1 && z < skin.Deep; z++)
                    for (int i = skin.First[(x * skin.Tall + y) * skin.Deep + z]; i >= 0; i = cells[i].Next) {
                        ref readonly var other = ref cells[i];
                        var off = other.At - place.At;
                        // Skin that faces the other way is another part's.
                        if (off.LengthSquared() is < Inner * Inner or > Outer * Outer || Vector3.Dot(other.Way, place.Way) <= 0) continue;
                        (middle, way, size) = (middle + other.At * other.Size, way + other.Way, size + other.Size);
                        // An eighth of the way round each, by signs alone.
                        float right = Vector3.Dot(off, across), up = Vector3.Dot(off, along);
                        sides |= 1 << ((right > 0 ? 1 : 0) + (up > 0 ? 2 : 0) + (MathF.Abs(right) > MathF.Abs(up) ? 4 : 0));
                    }
        return sides == 255 ? Vector3.Dot(place.At - middle / size, Vector3.Normalize(way)) : float.NegativeInfinity;
    }

    /// <summary>Whether cloth lies over it: over most places round it.</summary>
    static bool Covered(Source source, Vector3 at, Vector3 way) {
        var rest = source.Body.Rest;
        var reach = new Vector3(Over + Beside);
        var cloth = Near(source, source.Faces, at - reach, at + reach, cloth: true);
        if (cloth.Count == 0) return false;
        var across = Vector3.Normalize(Vector3.Cross(way, MathF.Abs(way.Y) < .9f ? Vector3.UnitY : Vector3.UnitX));
        var along = Vector3.Cross(way, across);
        int covered = 0;
        for (int i = 0; i < Ways; i++) {
            var (sin, cos) = MathF.SinCos(MathF.Tau * i / Ways);
            // From inside: tight cloth lies on the skin, which is further back there than at the tip.
            var from = at + (across * cos + along * sin - way) * Beside;
            foreach (ref readonly var f in CollectionsMarshal.AsSpan(cloth))
                if (Crosses(from, way, rest[f.A], rest[f.B], rest[f.C])) {
                    covered++;
                    break;
                }
        }
        return covered > Ways / 2;
    }

    static bool Crosses(Vector3 from, Vector3 way, Vector3 a, Vector3 b, Vector3 c) {
        var (ab, ac) = (b - a, c - a);
        var across = Vector3.Cross(way, ac);
        float size = Vector3.Dot(ab, across);
        if (MathF.Abs(size) < 1e-12f) return false;
        var off = from - a;
        float v = Vector3.Dot(off, across) / size;
        var other = Vector3.Cross(off, ab);
        float w = Vector3.Dot(way, other) / size, far = Vector3.Dot(ac, other) / size;
        return v >= 0 && w >= 0 && v + w <= 1 && far is >= 0 and <= Over + Beside;
    }
}
