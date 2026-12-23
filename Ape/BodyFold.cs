using System.Numerics;
using static Ape.BodyShape;

namespace Ape;

/// <summary>
/// Where the skin goes in at an opening. The weights only say which skin its bone moves, and that can lie a centimetre beside
/// the opening. The body cut down its middle shows it: a fold a disc rolled along the outside of the cut doesn't get into. Its
/// mouth lies between the two places the disc rests on, and which way it goes in from there shows in the cut as well.
/// </summary>
static class BodyFold {
    /// <summary>
    /// The disc's radius, and how much deeper than the line between those two places it goes at least. A smaller disc fits inside
    /// some bodies' openings and finds the folds in there.
    /// </summary>
    const float Disc = .02f, Shallowest = .003f;
    /// <summary>How deep it goes at least for its way in to be told, and how much of that depth in it is looked at: its end is round.</summary>
    const float Canal = .01f, Within = .75f;
    /// <summary>How far from the middle of the bone's skin the mouth can be, and the skin that is looked at: the disc has to roll on past it, and some canals are 7 cm deep.</summary>
    const float Furthest = .025f, Reach = .09f;
    /// <summary>Between two places on the cut, and between two cuts: a closed opening is a slit some millimetres long.</summary>
    const float Step = .0007f, Beside = .0005f;
    const int Cuts = 4, Ways = 48;

    readonly record struct Piece(Face Face, Vector3 P, Vector3 Q, (int, int) From, (int, int) To);
    /// <summary>A place on the cut. At is Z and Y.</summary>
    readonly record struct Place(Vector2 At, Face Face, Vector3 Bary);
    readonly record struct Fold(float Depth, Place Before, Place After, Vector2 Out, (Place, Place)? Walls);

    /// <summary>
    /// The mouth of the deepest fold whose skin the bone carries at least half as much of as peak. It isn't on the skin: it
    /// goes with the skin before and behind it, and faces out. Inner: the middle of the canal further in, facing out along it. It
    /// goes with the canal's walls. Null: there is none, or it isn't deep enough to tell.
    /// </summary>
    public static (BodySpot Mouth, BodySpot? Inner)? Find(Source source, float[] hold, float peak, Vector3 middle) {
        using var some = source.Scratch.Open();
        var body = source.Body;
        var near = source.Scratch.List<Face>();
        foreach (var f in source.Faces)
            if (Near(f.A) && Near(f.B) && Near(f.C)) near.Add(f);
        var folds = new List<Fold>();
        for (int i = -Cuts; i <= Cuts; i++)
            // Off the plane the two halves of a body meet on.
            if (Deepest(Lines(body, near, middle.X + i * Beside + .0001f), hold, peak * .5f, middle) is { } fold) folds.Add(fold);
        if (folds.Count == 0) return null;
        float deepest = folds.Max(f => f.Depth);
        folds.RemoveAll(f => f.Depth < deepest * .75f);
        var (_, before, after, facing, walls) = folds[folds.Count / 2];
        var mouth = Between(before, after, new(0, facing.Y, facing.X));
        if (walls is not var (back, front)) return (mouth, null);
        var inner = Between(back, front, mouth.RestFacing);
        return (mouth, Between(back, front, Vector3.Normalize(mouth.Rest - inner.Rest)));

        BodySpot Between(Place a, Place b, Vector3 facing) => BodySpot.Between(body, (a.Face.Triangle, a.Bary), (b.Face.Triangle, b.Bary), facing);

        bool Near(int v) => Vector3.DistanceSquared(body.Rest[v], middle) < Reach * Reach;
    }

    static Fold? Deepest(List<(Place[] Line, float Outward)> lines, float[] hold, float least, Vector3 middle) {
        Fold? best = null;
        foreach (var (at, outward) in lines) {
            var open = new bool[at.Length];
            for (int i = 0; i < at.Length; i++) open[i] = Touched(lines, at, i, outward);
            for (int i = 1; i < at.Length; i++) {
                if (open[i] || !open[i - 1]) continue;
                int end = i;
                while (end < at.Length && !open[end]) end++;
                if (end == at.Length) break;
                var (before, after) = (at[i - 1], at[end]);
                var facing = Across(after.At - before.At) * outward;
                var mouth = (before.At + after.At) / 2;
                float depth = 0, held = 0;
                foreach (var p in at.AsSpan(i..end)) {
                    depth = MathF.Max(depth, Vector2.Dot(before.At - p.At, facing));
                    held = MathF.Max(held, hold[p.Face.A] * p.Bary.X + hold[p.Face.B] * p.Bary.Y + hold[p.Face.C] * p.Bary.Z);
                }
                if (depth >= MathF.Max(Shallowest, best?.Depth ?? 0) && held >= least && Vector2.Distance(mouth, new(middle.Z, middle.Y)) <= Furthest)
                    best = new(depth, before, after, facing, depth < Canal ? null : Walls(at.AsSpan(i..end), before.At - facing * (depth * Within), facing));
                i = end;
            }
        }
        return best;
    }

    /// <summary>Of the fold's skin at that depth the two places furthest apart.</summary>
    static (Place, Place) Walls(ReadOnlySpan<Place> fold, Vector2 at, Vector2 facing) {
        var across = Across(facing);
        var (back, front) = (fold[0], fold[0]);
        var (least, most) = (float.PositiveInfinity, float.NegativeInfinity);
        foreach (ref readonly var p in fold) {
            if (MathF.Abs(Vector2.Dot(p.At - at, facing)) > Step) continue;
            float along = Vector2.Dot(p.At - at, across);
            if (along < least) (back, least) = (p, along);
            if (along > most) (front, most) = (p, along);
        }
        return (back, front);
    }

    /// <summary>Whether the disc can lie on the skin there without any other skin in it.</summary>
    static bool Touched(List<(Place[] Line, float Outward)> lines, Place[] line, int i, float outward) {
        var facing = Across(line[Math.Min(i + 1, line.Length - 1)].At - line[Math.Max(i - 1, 0)].At) * outward;
        for (int k = 0; k < Ways; k++) {
            var (sin, cos) = MathF.SinCos(MathF.Tau * k / Ways);
            var way = new Vector2(cos, sin);
            if (Vector2.Dot(way, facing) < .1f) continue;
            var centre = line[i].At + way * Disc;
            bool free = Free(line, i + 1, 1, centre) && Free(line, i - 1, -1, centre);
            foreach (var (other, _) in lines) free = free && (other == line || Free(other, 0, 1, centre));
            if (free) return true;
        }
        return false;
    }

    /// <summary>No place from there on lies in the disc. They are a step apart at most, so far from it some can be left out.</summary>
    static bool Free(Place[] line, int from, int by, Vector2 centre) {
        for (int i = from; i >= 0 && i < line.Length;) {
            float room = Vector2.Distance(line[i].At, centre) - (Disc - .0003f);
            if (room <= 0) return false;
            i += by * Math.Max(1, (int)(room / Step));
        }
        return true;
    }

    static Vector2 Across(Vector2 v) => v.LengthSquared() > 0 ? Vector2.Normalize(new(v.Y, -v.X)) : default;

    /// <summary>The lines the skin makes on the plane at x, in even steps, and on which side of each outside is.</summary>
    static List<(Place[] Line, float Outward)> Lines(CharacterBody body, List<Face> faces, float x) {
        var welds = new Dictionary<Vector3, int>();
        var pieces = new List<Piece>();
        var ends = new Dictionary<(int, int), List<int>>();
        foreach (var f in faces) {
            var (a, b, c) = (body.Rest[f.A], body.Rest[f.B], body.Rest[f.C]);
            bool overA = a.X > x, overB = b.X > x, overC = c.X > x;
            if (overA == overB && overB == overC) continue;
            // The corner alone on its side.
            var (one, two, three, i, j, k) = overB == overC ? (a, b, c, 0, 1, 2) : overA == overC ? (b, c, a, 1, 2, 0) : (c, a, b, 2, 0, 1);
            var piece = new Piece(f, Bary(one, two, i, j), Bary(one, three, i, k), Key(one, two), Key(one, three));
            if (piece.From == piece.To) continue;
            foreach (var end in new[] { piece.From, piece.To }) {
                if (!ends.TryGetValue(end, out var there)) ends[end] = there = [];
                there.Add(pieces.Count);
            }
            pieces.Add(piece);
        }

        var used = new bool[pieces.Count];
        var lines = new List<(Place[], float)>();
        // From the open ends first, then what goes round.
        foreach (int start in Enumerable.Range(0, pieces.Count).OrderBy(i => Math.Min(ends[pieces[i].From].Count, ends[pieces[i].To].Count))) {
            if (used[start]) continue;
            var line = new List<Place>();
            bool back = ends[pieces[start].From].Count > 1 && ends[pieces[start].To].Count == 1;
            float outward = 0, passed = 0;
            for (int i = start; i >= 0;) {
                used[i] = true;
                var p = pieces[i];
                var (from, to) = back ? (p.Q, p.P) : (p.P, p.Q);
                Vector2 a = Flat(At(p, from)), b = Flat(At(p, to));
                float length = Vector2.Distance(a, b);
                outward += Vector2.Dot(Across(b - a), Flat(BodySpot.Facing(body, p.Face.A, p.Face.B, p.Face.C, (from + to) / 2))) * length;
                for (; passed < length; passed += Step) {
                    var bary = Vector3.Lerp(from, to, passed / length);
                    line.Add(new(Flat(At(p, bary)), p.Face, bary));
                }
                passed -= length;
                var on = back ? p.From : p.To;
                i = ends[on].FindIndex(n => !used[n]) is >= 0 and var next ? ends[on][next] : -1;
                if (i >= 0) back = pieces[i].To == on;
            }
            lines.Add(([.. line], outward < 0 ? -1 : 1));
        }
        return lines;

        Vector3 At(Piece p, Vector3 bary) => body.Rest[p.Face.A] * bary.X + body.Rest[p.Face.B] * bary.Y + body.Rest[p.Face.C] * bary.Z;
        static Vector2 Flat(Vector3 v) => new(v.Z, v.Y);
        Vector3 Bary(Vector3 from, Vector3 to, int i, int j) {
            float part = (x - from.X) / (to.X - from.X);
            var bary = Vector3.Zero;
            (bary[i], bary[j]) = (1 - part, part);
            return bary;
        }
        (int, int) Key(Vector3 a, Vector3 b) => Weld(a) is var i && Weld(b) is var j && i < j ? (i, j) : (j, i);
        int Weld(Vector3 p) {
            if (!welds.TryGetValue(p, out int known)) welds[p] = known = welds.Count;
            return known;
        }
    }
}
