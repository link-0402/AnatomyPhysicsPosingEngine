using System.Numerics;
using System.Runtime.CompilerServices;

namespace Ape;

/// <summary>
/// What <see cref="PointSurface"/> builds once per body, in the rest pose: samples of the skin with
/// their outward normals, and guard balls that lie inside the body. Both follow the skin's weights.
/// Which side of a sample is outside comes from the winding number (<see cref="RestWinding"/>).
/// </summary>
sealed class PointLayout {
    /// <summary>How far off a sample its two sides are tested.</summary>
    const float Aside = .002f;
    /// <summary>What a guard ball leaves between itself and the skin at rest.</summary>
    const float Margin = .003f;
    /// <summary>Guard balls hold what lies this many spacings under the skin, or deeper.</summary>
    const float Deep = 1.5f;
    /// <summary>How much more closely a winding number near a threshold is looked at (<see cref="RestWinding.At"/>).</summary>
    const float Sure = 3;
    /// <summary>How much too far the skin may seem from a spot inside, of its distance: a ball's <see cref="Margin"/> has room for it.</summary>
    const float Over = .02f;
    /// <summary>Within this share of the distance to the skin, what is well inside or outside stays so.</summary>
    const float Alike = .5f;
    /// <summary>Skin this many spacings over a sample is another layer.</summary>
    const float Layer = .2f;

    static readonly ConditionalWeakTable<BodyData, List<PointLayout>> Built = [];
    // It is built while a game runs: half the machine at most.
    static readonly ParallelOptions Half = new() { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount / 2) };

    /// <summary>One region of one piece, with its ranges in <see cref="Samples"/> and <see cref="Guards"/>.</summary>
    public readonly record struct Patch(int Piece, int Region, bool Solid, bool Reliable,
        int Sample, int SampleEnd, int Guard, int GuardEnd);

    /// <summary>Points that follow the skin. Item i sums over influences First[i] to First[i + 1].</summary>
    public sealed class Rigged(int[] first, int[] bone, Vector4[] at, Vector4[] way) {
        public readonly int[] First = first, Bone = bone;
        /// <summary>Weight times rest position, and the weight. Exact for a point inside a face too.</summary>
        public readonly Vector4[] At = at;
        /// <summary>Weight times rest normal.</summary>
        public readonly Vector4[] Way = way;
        public int Count => First.Length - 1;
    }

    public readonly float Spacing;
    public readonly Patch[] Patches;
    public readonly Rigged Samples, Guards;
    /// <summary>Per guard ball, its centre and radius at rest.</summary>
    public readonly Vector4[] Ball;
    /// <summary>Per sample, how far the body reaches behind it at rest, model metres; nothing for a sheet,
    /// negative for an inner one.</summary>
    public readonly float[] Depth;
    /// <summary>The bones that move samples.</summary>
    public readonly int[] Bones;
    /// <summary>Samples with the body on both sides at rest. They are skin, but tell no side.</summary>
    public readonly int Inner;

    /// <summary>The layout of a body at a spacing, built on first use. Any thread. A body made anew of the same skin (redrawn,
    /// dressed back) gets the one it had. Stopped while it is built, it throws and leaves nothing behind: the next call starts over.</summary>
    public static PointLayout For(BodyData body, float spacing, CancellationToken stop = default) {
        var list = Built.GetOrCreateValue(body);
        lock (list) {
            var found = list.Find(l => l.Spacing == spacing);
            if (found == null) {
                var of = (body.Content(), spacing);
                found = KeptLayouts.Find(of);
                if (found == null) KeptLayouts.Keep(of, found = new(body, spacing, stop));
                list.Add(found);
            }
            return found;
        }
    }

    /// <summary>A spot of skin that may become a sample. Rim: on a border or a sharp crease. Inner: with
    /// the body on both sides at rest.</summary>
    /// <remarks>Under: how the body winds round the spot <see cref="Aside"/> under it. NaN: not asked.</remarks>
    readonly record struct Candidate(Triangle Face, Vector3 Share, Vector3 At, Vector3 Way, bool Rim, bool Inner = false, float Under = float.NaN);

    PointLayout(BodyData body, float spacing, CancellationToken stop) {
        stop.ThrowIfCancellationRequested();
        Spacing = spacing;
        var few = new ParallelOptions { MaxDegreeOfParallelism = Half.MaxDegreeOfParallelism, CancellationToken = stop };
        var pieces = body.Pieces.ToArray();
        var boxes = new (Vector3 Low, Vector3 High)[pieces.Length];
        for (int p = 0; p < pieces.Length; p++) boxes[p] = Box(body, p);
        bool Solid(int p) => pieces[p].Mode is PieceMode.Closed or PieceMode.BodySurface && body.Reliable(p);
        var winding = new RestWinding?[pieces.Length];
        for (int p = 0; p < pieces.Length; p++) if (Solid(p)) winding[p] = new(body, p);

        List<Patch> patches = [];
        using Builder samples = new(body), guards = new(body);
        using var folds = new Folds(body);
        List<Builder> workers = [];
        List<float> depths = [];
        List<Vector4> balls = [];
        for (int p = 0; p < pieces.Length; p++) {
            if (pieces[p].Mode == PieceMode.Ignore) continue;
            var regions = body.Split(p).Regions;
            bool solid = pieces[p].Mode != PieceMode.Barrier, signed = Solid(p);
            folds.Turn(p);
            // Other solids of the same layer that may hide a part of this one's skin.
            int[] near = [.. Enumerable.Range(0, pieces.Length).Where(o => o != p && signed && Solid(o) &&
                pieces[o].Layer == pieces[p].Layer && Meet(boxes[o], boxes[p]))];
            var kept = new PooledList<Candidate>[regions.Length];
            for (int r = 0; r < regions.Length; r++) {
                folds.Open(regions[r].Faces);
                kept[r] = Thin(folds, spacing, signed ? new Outside(winding!, p, near, boxes, few) : null, stop);
                foreach (ref readonly var c in kept[r].Span) if (c.Inner) Inner++;
            }
            using var inside = new Inside(boxes[p], spacing);
            var held = signed ? Balls(winding[p]!, inside, kept, spacing, few) : null;
            for (int r = 0; r < regions.Length; r++) {
                int sample = samples.Count, guard = guards.Count;
                foreach (ref readonly var c in kept[r].Span) samples.Add(c.Face, c.Share, c.Way);
                depths.AddRange(Behind(signed ? winding[p] : null, inside, kept[r], spacing, few));
                var own = held?[r] ?? [];
                var each = new (Builder By, int At)[own.Count];
                var skin = kept[r];
                // Each thread collects its own, and they are put together in order.
                var free = new System.Collections.Concurrent.ConcurrentBag<Builder>(workers);
                Parallel.For(0, own.Count, few, () => {
                    if (free.TryTake(out var builder)) return builder;
                    builder = new(body);
                    lock (workers) workers.Add(builder);
                    return builder;
                }, (i, _, builder) => {
                    each[i] = (builder, builder.Count);
                    builder.Add(own[i].At, skin, own[i].Radius + Margin + 1.5f * spacing);
                    return builder;
                }, free.Add);
                foreach (var (by, at) in each) guards.Add(by, at);
                foreach (var one in workers) one.Clear();
                foreach (var (at, radius) in own) balls.Add(new(at, radius));
                patches.Add(new(p, regions[r].Id, solid, body.Reliable(p) && regions.Length <= 64, sample, samples.Count, guard, guards.Count));
            }
            foreach (var one in kept) one.Dispose();
        }
        foreach (var one in workers) one.Dispose();
        foreach (var one in winding) one?.Dispose();
        Patches = [.. patches];
        Samples = samples.Done();
        Bones = [.. Samples.Bone.Distinct()];
        Guards = guards.Done();
        Ball = [.. balls];
        Depth = [.. depths];
    }

    static (Vector3, Vector3) Box(BodyData body, int piece) {
        Vector3 low = new(float.PositiveInfinity), high = new(float.NegativeInfinity);
        foreach (var t in body.Faces(piece))
            foreach (int v in (ReadOnlySpan<int>)[t.A, t.B, t.C])
                (low, high) = (Vector3.Min(low, body.Positions[v]), Vector3.Max(high, body.Positions[v]));
        return (low, high);
    }

    static bool Meet((Vector3 Low, Vector3 High) a, (Vector3 Low, Vector3 High) b) =>
        Vector3.Max(a.Low, b.Low) is var low && Vector3.Min(a.High, b.High) is var high &&
        low.X <= high.X && low.Y <= high.Y && low.Z <= high.Z;

    static bool Holds((Vector3 Low, Vector3 High) box, Vector3 p) => Vector3.Clamp(p, box.Low, box.High) == p;

    /// <summary>
    /// Where the skin of a body ends or folds sharply, and the spots of it that may become samples. Vertices at one rest
    /// position count as one, so a rendering seam has one normal and is no border. For one piece at a time, and of it for one region.
    /// </summary>
    sealed class Folds : IDisposable {
        struct Edge {
            public Vector3 Way;
            public int Count;
            public bool Sharp;
            public readonly bool Rim => Count != 2 || Sharp;
        }

        readonly BodyData body;
        /// <summary>Per vertex the first one at its place.</summary>
        readonly Rented<int> place;
        /// <summary>By place: the normals summed, weighted by area, and whether a rim ends there.</summary>
        readonly Rented<Vector3> sums;
        readonly Rented<bool> ends;
        /// <summary>Per vertex the face that brings it, counted on from region to region.</summary>
        readonly Rented<int> brought;
        /// <summary>By the places of both ends.</summary>
        readonly PooledMap<(int A, int B), Edge> edges = new();
        Triangle[] faces = [];
        int before;

        public Folds(BodyData body) {
            this.body = body;
            int count = body.Positions.Length;
            (place, sums, ends, brought) = (new(count), new(count), new(count), new(count));
            using PooledMap<Vector3, int> first = new(count);
            for (int v = 0; v < count; v++) {
                ref int same = ref first.At(body.Positions[v], out bool known);
                if (!known) same = v;
                place[v] = same;
            }
        }

        /// <summary>The normals of one piece.</summary>
        public void Turn(int piece) {
            var all = body.Faces(piece);
            foreach (var t in all) sums[place[t.A]] = sums[place[t.B]] = sums[place[t.C]] = default;
            foreach (var t in all) {
                var (a, b, c) = Corners(t);
                var n = Vector3.Cross(b - a, c - a);
                sums[place[t.A]] += n;
                sums[place[t.B]] += n;
                sums[place[t.C]] += n;
            }
        }

        (Vector3, Vector3, Vector3) Corners(Triangle t) => (body.Positions[t.A], body.Positions[t.B], body.Positions[t.C]);

        /// <summary>One region of that piece: its edges that end the skin or fold it by more than 45 degrees, and which face brings each vertex.</summary>
        public void Open(Triangle[] region) {
            before += faces.Length;
            faces = region;
            edges.Clear();
            for (int f = 0; f < region.Length; f++) {
                var t = region[f];
                var (a, b, c) = Corners(t);
                var n = Vector3.Cross(b - a, c - a);
                if (!(n.LengthSquared() > 0)) continue;
                n = Vector3.Normalize(n);
                Join(t.A, t.B, n);
                Join(t.B, t.C, n);
                Join(t.C, t.A, n);
                foreach (int v in (ReadOnlySpan<int>)[t.A, t.B, t.C]) if (brought[v] <= before) brought[v] = before + f + 1;
            }
            ends.Span.Clear();
            foreach (ref readonly var e in edges.Entries) if (e.Value.Rim) ends[e.Key.A] = ends[e.Key.B] = true;
        }

        void Join(int a, int b, Vector3 way) {
            ref var e = ref edges.At(Key(a, b), out bool known);
            if (known) e.Sharp |= Vector3.Dot(e.Way, way) < .7f;
            (e.Way, e.Count) = (way, e.Count + 1);
        }

        (int, int) Key(int a, int b) {
            (a, b) = (place[a], place[b]);
            return a < b ? (a, b) : (b, a);
        }

        bool Rim(int a, int b) => edges.Entries[edges.Find(Key(a, b))].Value.Rim;

        /// <summary>The region's spots on a rim, or the others: every vertex of its faces, then a grid inside each face with an edge
        /// longer than the spacing. One after another, as there are several hundred thousand on a finely made body.</summary>
        public IEnumerable<Candidate> Candidates(float spacing, bool rim) {
            for (int f = 0; f < faces.Length; f++) {
                var t = faces[f];
                int me = before + f + 1;
                if (brought[t.A] != me && brought[t.B] != me && brought[t.C] != me) continue;
                var (a, b, c) = Corners(t);
                var flat = Vector3.Cross(b - a, c - a);
                if (!(flat.LengthSquared() > 0)) continue;
                flat = Vector3.Normalize(flat);
                if (brought[t.A] == me && ends[place[t.A]] == rim) yield return new(t, new(1, 0, 0), a, Way(t.A, flat), rim);
                if (brought[t.B] == me && ends[place[t.B]] == rim) yield return new(t, new(0, 1, 0), b, Way(t.B, flat), rim);
                if (brought[t.C] == me && ends[place[t.C]] == rim) yield return new(t, new(0, 0, 1), c, Way(t.C, flat), rim);
            }
            foreach (var t in faces) {
                var (a, b, c) = Corners(t);
                float edge = MathF.Sqrt(MathF.Max(Vector3.DistanceSquared(a, b),
                    MathF.Max(Vector3.DistanceSquared(b, c), Vector3.DistanceSquared(c, a))));
                int n = (int)Math.Min(MathF.Ceiling(edge / spacing), 256);
                if (n <= 1) continue;
                var flat = Vector3.Cross(b - a, c - a);
                if (!(flat.LengthSquared() > 0)) continue;
                flat = Vector3.Normalize(flat);
                bool ab = Rim(t.A, t.B), bc = Rim(t.B, t.C), ca = Rim(t.C, t.A);
                if (rim && !(ab || bc || ca)) continue;
                Vector3 na = Way(t.A, flat), nb = Way(t.B, flat), nc = Way(t.C, flat);
                for (int i = 0; i <= n; i++)
                    for (int j = 0; j <= n - i; j++) {
                        if (i == n || j == n || i + j == 0) continue;
                        if ((i == 0 && bc || j == 0 && ca || i + j == n && ab) != rim) continue;
                        var share = new Vector3(i, j, n - i - j) / n;
                        var way = na * share.X + nb * share.Y + nc * share.Z;
                        yield return new(t, share, a * share.X + b * share.Y + c * share.Z,
                            way.LengthSquared() > 1e-8f ? Vector3.Normalize(way) : flat, rim);
                    }
            }
        }

        Vector3 Way(int vertex, Vector3 flat) => sums[place[vertex]] is var n && n.LengthSquared() > 1e-16f ? Vector3.Normalize(n) : flat;

        public void Dispose() {
            place.Dispose();
            sums.Dispose();
            ends.Dispose();
            brought.Dispose();
            edges.Dispose();
        }
    }

    // Turns normals to the side with less winding, and marks the candidates with the body on both. Those
    // stay: another pose, or a mask that takes the solid over them away, can lay them bare.
    sealed class Outside(RestWinding[] winding, int piece, int[] near, (Vector3 Low, Vector3 High)[] boxes, ParallelOptions few) {
        const int Run = 64;
        int along, against;
        /// <summary>Where both sides are empty (a shell thinner than the test) the faces' order decides.</summary>
        public bool Turned => against > along;

        /// <summary>What becomes of each, and which are unsure.</summary>
        public void Of(PooledList<Candidate> all, in Rented<bool> unsure) {
            var open = unsure;
            Parallel.For(0, (all.Count + Run - 1) / Run, few, i => {
                int from = i * Run, count = Math.Min(Run, all.Count - from);
                Of(all.Span.Slice(from, count), open.Span.Slice(from, count));
            });
        }

        void Of(Span<Candidate> some, Span<bool> unsure) {
            Span<float> above = stackalloc float[Run], below = stackalloc float[Run];
            Span<int> which = stackalloc int[Run];
            Span<bool> hidden = stackalloc bool[Run];
            for (int i = 0; i < some.Length; i++) which[i] = i;
            Sides(piece, some, which[..some.Length], above, below);
            for (int i = 0; i < some.Length; i++) hidden[i] = above[i] >= .75f && below[i] >= .75f;
            Span<float> over = stackalloc float[Run], under = stackalloc float[Run];
            foreach (int o in near) {
                int held = 0;
                for (int i = 0; i < some.Length; i++) if (!hidden[i] && Holds(boxes[o], some[i].At)) which[held++] = i;
                Sides(o, some, which[..held], over, under);
                for (int k = 0; k < held; k++) hidden[which[k]] = over[k] >= .75f && under[k] >= .75f;
            }
            int kept = 0, turned = 0;
            for (int i = 0; i < some.Length; i++) {
                ref var c = ref some[i];
                unsure[i] = false;
                if (hidden[i]) c = c with { Inner = true };
                else if (above[i] > below[i] + .25f) {
                    turned++;
                    c = c with { Way = -c.Way, Under = above[i] };
                } else if (below[i] > above[i] + .25f) {
                    kept++;
                    c = c with { Under = below[i] };
                } else unsure[i] = true;
            }
            Interlocked.Add(ref along, kept);
            Interlocked.Add(ref against, turned);
        }

        /// <summary>How the body winds over and under some of them, looked at closer where it is close.</summary>
        void Sides(int p, ReadOnlySpan<Candidate> some, ReadOnlySpan<int> which, Span<float> above, Span<float> below) {
            Span<Vector3> over = stackalloc Vector3[Run], under = stackalloc Vector3[Run];
            for (int k = 0; k < which.Length; k++) {
                ref readonly var c = ref some[which[k]];
                (over[k], under[k]) = (c.At + c.Way * Aside, c.At - c.Way * Aside);
            }
            winding[p].At(over[..which.Length], 1, above);
            winding[p].At(under[..which.Length], 1, below);
            Span<int> close = stackalloc int[Run];
            int count = 0;
            for (int k = 0; k < which.Length; k++) {
                if (!(Close(above[k], .75f) || Close(below[k], .75f) || Close(MathF.Abs(above[k] - below[k]), .25f))) continue;
                (over[count], under[count]) = (over[k], under[k]);
                close[count++] = k;
            }
            Span<float> sure = stackalloc float[Run];
            winding[p].At(over[..count], Sure, sure);
            for (int k = 0; k < count; k++) above[close[k]] = sure[k];
            winding[p].At(under[..count], Sure, sure);
            for (int k = 0; k < count; k++) below[close[k]] = sure[k];
        }
    }

    static bool Certain(float winding) => winding is <= .15f or >= .85f;

    static bool Close(float winding, float threshold) => MathF.Abs(winding - threshold) < RestWinding.Slack;

    // Walk in from each sample until the winding number says the body has ended, half a spacing at a
    // time for ten. An open patch of skin has no body behind it, however long its normal line is.
    static float[] Behind(RestWinding? winding, Inside inside, PooledList<Candidate> kept, float spacing, ParallelOptions few) {
        const int most = 20;
        var depth = new float[kept.Count];
        if (winding == null) return depth;
        Parallel.For(0, kept.Count, few, i => {
            if (kept[i].Inner) {
                depth[i] = -1;
                return;
            }
            float step = spacing * .5f;
            var under = kept[i].Under;
            int n = float.IsNaN(under) || Close(under, .5f) ? 0 : 1;
            if (n == 1 && under < .5f) return;
            while (n < most && Within(kept[i].At - kept[i].Way * (Aside + n * step))) n++;
            depth[i] = n == most ? float.PositiveInfinity : n * step;
        });
        return depth;

        bool Within(Vector3 at) => inside.Holds(at) || (winding.At(at) is var w && Close(w, .5f) ? winding.At(at, Sure) >= .5f : w >= .5f);
    }

    // Greedy: a candidate is dropped only next to a kept one of the same layer that faces its way. Rims go first and
    // count only each other, twice as close: beside a rim the nearest skin is the rim itself, and a
    // sample further in would tell too large a distance. Which side is outside is dear to find out, and nine in ten are
    // dropped: one whose face looks the way of a kept one's right beside it has the same. So one of each place is asked
    // first, many places together, and the others only if that one was hidden: beside skin under clothes may lie bare skin.
    static PooledList<Candidate> Thin(Folds folds, float spacing, Outside? outside, CancellationToken stop) {
        const int most = 16384;
        PooledList<Candidate> kept = new(), first = new(), later = new();
        using Beside keptBy = new(kept, spacing), firstBy = new(first, spacing);
        List<int> unsure = [];
        foreach (bool rim in (ReadOnlySpan<bool>)[true, false]) {
            float room = rim ? spacing * .5f : spacing;
            foreach (var c in folds.Candidates(spacing, rim)) {
                stop.ThrowIfCancellationRequested();
                if (keptBy.Has(c, room, true)) continue;
                if (outside == null) keptBy.Add(c, c.Way);
                else if (!firstBy.Has(c, room, true)) firstBy.Add(c, c.Way);
                else {
                    later.Add(c);
                    if (later.Count == most) Ask();
                }
            }
            if (outside != null) Ask();

            void Ask() {
                Settle(first);
                int left = 0;
                foreach (ref readonly var c in later.Span) if (!keptBy.Has(c, room, true)) later[left++] = c;
                later.Cut(left);
                Settle(later);
                firstBy.Clear();
                later.Clear();
            }

            void Settle(PooledList<Candidate> some) {
                using var faces = new Rented<Vector3>(some.Count);
                using var open = new Rented<bool>(some.Count);
                for (int i = 0; i < some.Count; i++) faces[i] = some[i].Way;
                outside!.Of(some, open);
                for (int i = 0; i < some.Count; i++) {
                    if (keptBy.Has(some[i], room, false)) continue;
                    if (open[i]) unsure.Add(kept.Count);
                    keptBy.Add(some[i], faces[i]);
                }
            }
        }
        first.Dispose();
        later.Dispose();
        if (outside is { Turned: true }) foreach (int i in unsure) kept[i] = kept[i] with { Way = -kept[i].Way };
        return kept;
    }

    /// <summary>A list of candidates by where they are, to find one that stands for another.</summary>
    sealed class Beside(PooledList<Candidate> all, float spacing) : IDisposable {
        /// <summary>Per one in the list, how its face looks and the one before it in its cell.</summary>
        readonly PooledList<(Vector3 Face, int Next)> beside = new();
        readonly PooledMap<(int, int, int), int> cells = new();

        public void Add(in Candidate c, Vector3 face) {
            ref int last = ref cells.At(Cell(c.At, spacing), out bool some);
            beside.Add((face, some ? last : -1));
            last = all.Count;
            all.Add(c);
        }

        /// <summary>Whether one of the same layer that looks its way lies within room of it, by the faces or by what is outside.</summary>
        public bool Has(in Candidate c, float room, bool faces) {
            var (x, y, z) = Cell(c.At, spacing);
            for (int i = 0; i < 27; i++)
                for (int n = cells.Get((x + i % 3 - 1, y + i / 3 % 3 - 1, z + i / 9 - 1), -1); n >= 0; n = beside.Span[n].Next) {
                    ref readonly var k = ref all.Span[n];
                    if (k.Inner == c.Inner && Vector3.DistanceSquared(k.At, c.At) <= room * room &&
                        Vector3.Dot(faces ? beside.Span[n].Face : k.Way, c.Way) > .5f && MathF.Abs(Vector3.Dot(k.Way, c.At - k.At)) <= Layer * spacing) return true;
                }
            return false;
        }

        public void Clear() {
            all.Clear();
            beside.Clear();
            cells.Clear();
        }

        public void Dispose() {
            beside.Dispose();
            cells.Dispose();
        }
    }

    static (int, int, int) Cell(Vector3 p, float size) =>
        ((int)MathF.Floor(p.X / size), (int)MathF.Floor(p.Y / size), (int)MathF.Floor(p.Z / size));

    // Balls inside one piece's skin that together hold every point deeper than Deep: every grid
    // point below that depth, with half a grid cell's diagonal to spare. Shallow points first, each held by the
    // largest ball that can, so few balls are needed. A spot belongs to the region of its nearest
    // skin, and a ball reaches at most Deep past its own region: an excluded arm leaves no ball
    // where it was.
    static List<(Vector3 At, float Radius)>[]? Balls(RestWinding winding, Inside inside, PooledList<Candidate>[] skin, float spacing, ParallelOptions few) {
        float deep = Deep * spacing, step = inside.Step;
        if (inside.Deep.Length == 0 || skin.All(s => s.Count == 0)) return null;
        var (low, nx, ny, nz) = (inside.Low, inside.X, inside.Y, inside.Z);
        var near = Array.ConvertAll(skin, s => {
            using var order = new PooledList<((int, int, int) Cell, int Of, Vector3 At)>(s.Count);
            foreach (ref readonly var c in s.Span) order.Add((Cell(c.At, spacing * 4), order.Count, c.At));
            order.Span.Sort(static (a, b) => a.Cell.CompareTo(b.Cell) is not 0 and var by ? by : a.Of.CompareTo(b.Of));
            var cloud = new Cloud(order.Count);
            foreach (ref readonly var one in order.Span) cloud.Add(one.At);
            return cloud;
        });
        // In blocks: one with no skin near and its middle outside lies outside as a whole.
        const int block = 4;
        float half = step * (block - 1) * .5f, corner = half * MathF.Sqrt(3);
        int across = (nx + block - 1) / block, blocks = across * ((nz + block - 1) / block);
        // What each thread found, and per block whose and where in it.
        List<PooledList<(int Order, Vector3 At, float Radius, int Region)>> lists = [];
        using var found = new Rented<(int List, int From, int To)>((ny + block - 1) / block * blocks);
        Parallel.For(0, found.Length, few, () => {
            lock (lists) {
                lists.Add(new());
                return lists.Count - 1;
            }
        }, (b, _, me) => {
            PooledList<(int Order, Vector3 At, float Radius, int Region)> list;
            lock (lists) list = lists[me];
            int before = list.Count;
            int x0 = b % blocks % across * block, z0 = b % blocks / across * block, y0 = b / blocks * block;
            var middle = low + new Vector3(x0, y0, z0) * step + new Vector3(half);
            // What is known of the block so far: how far the skin is from a spot, and its winding (NaN: not asked).
            Span<(Vector3 At, float Skin, float Wound)> known = stackalloc (Vector3, float, float)[block * block * block + 1];
            int face = -1;
            float open = winding.Nearest(middle, float.MaxValue, ref face, Over), wound = open > corner ? winding.At(middle) : float.NaN;
            if (open > 2 * corner && wound < RestWinding.Slack) return me;
            known[0] = (middle, open, wound);
            int count = 1;
            for (int y = y0; y < Math.Min(y0 + block, ny); y++)
                for (int z = z0; z < Math.Min(z0 + block, nz); z++)
                    for (int x = x0; x < Math.Min(x0 + block, nx); x++) {
                        var p = low + new Vector3(x, y, z) * step;
                        // The skin's distance changes no faster than the spot does, and the winding hardly well away from it.
                        float w = float.NaN, most = float.PositiveInfinity;
                        bool shallow = false;
                        for (int k = 0; k < count && !shallow; k++) {
                            float off = Vector3.Distance(known[k].At, p);
                            most = MathF.Min(most, known[k].Skin + off);
                            shallow = most < deep;
                            if (off <= known[k].Skin * Alike && Certain(known[k].Wound)) w = known[k].Wound;
                        }
                        if (shallow || w < .5f || face >= 0 && winding.Squared(face, p) < deep * deep) continue;
                        float depth = winding.Nearest(p, most * 1.0001f + 1e-6f, ref face, Over);
                        for (int k = count - 1; k >= 0 && depth >= deep && float.IsNaN(w); k--)
                            if (Certain(known[k].Wound) && Vector3.Distance(known[k].At, p) <= depth * Alike) w = known[k].Wound;
                        if (depth >= deep && float.IsNaN(w)) w = winding.At(p);
                        known[count++] = (p, depth, w);
                        if (!(depth >= deep) || w < .75f - RestWinding.Slack) continue;
                        inside.Deep[(y * nz + z) * nx + x] = true;
                        float own = float.PositiveInfinity, other = own;
                        int region = 0;
                        for (int r = 0; r < near.Length; r++) {
                            float least = near[r].Nearest(p, other);
                            if (least < own) (own, other, region) = (least, own, r);
                            else other = MathF.Min(other, least);
                        }
                        // Whatever lies within half the difference of the two distances is nearer to the own skin.
                        float room = (MathF.Sqrt(other) - MathF.Sqrt(own)) * .5f + deep;
                        list.Add(((y * nz + z) * nx + x, p, MathF.Min(depth - Margin, room), region));
                    }
            found[b] = (me, before, list.Count);
            return me;
        }, _ => { });
        foreach (var cloud in near) cloud.Dispose();
        var balls = new List<(Vector3, float)>[skin.Length];
        Parallel.For(0, skin.Length, few, r => {
            using var points = new PooledList<(int Order, Vector3 At, float Radius)>();
            foreach (var (list, from, to) in found.Span)
                foreach (ref readonly var f in lists[list].Span[from..to]) if (f.Region == r) points.Add((f.Order, f.At, f.Radius));
            points.Span.Sort(static (a, b) => b.Radius.CompareTo(a.Radius) is not 0 and var by ? by : a.Order.CompareTo(b.Order));
            using var cloud = new Cloud(points.Count);
            foreach (ref readonly var f in points.Span) cloud.Add(f.At);
            using var reach = new Rented<float>(cloud.Filled, -1);
            for (int i = 0; i < points.Count; i++) if (points[i].Radius - step * .87f is > 0 and var room) reach[i] = room * room;
            using var held = new Rented<bool>(cloud.Filled);
            var own = balls[r] = [];
            for (int i = points.Count - 1; i >= 0; i--) {
                if (held[i]) continue;
                few.CancellationToken.ThrowIfCancellationRequested(); // (a trunk is one long turn)
                int k = cloud.Holder(points[i].At, i, reach);
                own.Add((points[k].At, points[k].Radius));
                cloud.Hold(points[k].At, reach[k], held);
            }
        });
        foreach (var list in lists) list.Dispose();
        return balls;
    }

    /// <summary>The grid over one piece that its guard balls are found on, and which of its points lie deep inside.</summary>
    sealed class Inside : IDisposable {
        public readonly Vector3 Low;
        public readonly float Step;
        public readonly int X, Y, Z;
        /// <summary>By (y * Z + z) * X + x. Empty: too thin a piece to have any.</summary>
        public readonly Rented<bool> Deep;

        public Inside((Vector3 Low, Vector3 High) box, float spacing) {
            var size = box.High - box.Low;
            Low = box.Low;
            // At most 512 steps along an axis, for a body in odd units.
            Step = MathF.Max(spacing * .75f, MathF.Max(size.X, MathF.Max(size.Y, size.Z)) / 512);
            if (!(MathF.Min(size.X, MathF.Min(size.Y, size.Z)) > 2 * PointLayout.Deep * spacing)) return;
            (X, Y, Z) = ((int)(size.X / Step) + 1, (int)(size.Y / Step) + 1, (int)(size.Z / Step) + 1);
            Deep = new(X * Y * Z);
        }

        public void Dispose() => Deep.Dispose();

        /// <summary>Surely inside: the nearest point of the grid is, further from the skin than from here.</summary>
        public bool Holds(Vector3 p) {
            if (Deep.Length == 0) return false;
            var at = (p - Low) / Step;
            int x = (int)MathF.Round(at.X), y = (int)MathF.Round(at.Y), z = (int)MathF.Round(at.Z);
            return x >= 0 && y >= 0 && z >= 0 && x < X && y < Y && z < Z && Deep[(y * Z + z) * X + x];
        }
    }

    // Points in rows, to measure from one to all of them at once.
    sealed class Cloud : IDisposable {
        const int Group = 32;
        /// <summary>To a whole number of vectors, the rest never near.</summary>
        public readonly int Filled;
        readonly Rented<float> rowX, rowY, rowZ;
        /// <summary>Round every so many points.</summary>
        readonly Rented<(Vector3 Low, Vector3 High)> boxes;
        int count;

        public Cloud(int points) {
            Filled = (points + Vector<float>.Count - 1) / Vector<float>.Count * Vector<float>.Count;
            (rowX, rowY, rowZ) = (new(Filled, float.PositiveInfinity), new(Filled, float.PositiveInfinity), new(Filled, float.PositiveInfinity));
            boxes = new((points + Group - 1) / Group);
        }

        /// <summary>The next of as many as it was made for.</summary>
        public void Add(Vector3 at) {
            ref var box = ref boxes[count / Group];
            box = count % Group == 0 ? (at, at) : (Vector3.Min(box.Low, at), Vector3.Max(box.High, at));
            (rowX[count], rowY[count], rowZ[count]) = (at.X, at.Y, at.Z);
            count++;
        }

        public void Dispose() {
            rowX.Dispose();
            rowY.Dispose();
            rowZ.Dispose();
            boxes.Dispose();
        }

        Vector<float> Squared(Vector3 p, int i) {
            var (dx, dy, dz) = (Row(rowX, i) - new Vector<float>(p.X), Row(rowY, i) - new Vector<float>(p.Y), Row(rowZ, i) - new Vector<float>(p.Z));
            return dx * dx + dy * dy + dz * dz;
        }

        static Vector<float> Row(in Rented<float> row, int i) => System.Runtime.CompilerServices.Unsafe.As<float, Vector<float>>(ref row[i]);

        /// <summary>The squared distance to the nearest point, or something over most when none is within that.</summary>
        public float Nearest(Vector3 p, float most) {
            float result = float.PositiveInfinity;
            for (int g = 0; g < boxes.Length; g++) {
                if (Vector3.Max(Vector3.Zero, Vector3.Max(boxes[g].Low - p, p - boxes[g].High)).LengthSquared() > most) continue;
                var least = new Vector<float>(float.PositiveInfinity);
                for (int i = g * Group; i < Math.Min((g + 1) * Group, Filled); i += Vector<float>.Count) least = Vector.Min(least, Squared(p, i));
                for (int i = 0; i < Vector<float>.Count; i++) result = MathF.Min(result, least[i]);
                most = MathF.Min(most, result);
            }
            return result;
        }

        /// <summary>The first point whose reach (squared) holds the given one, at most that one itself.</summary>
        public int Holder(Vector3 at, int point, in Rented<float> reach) {
            for (int i = 0; i <= point; i += Vector<float>.Count) {
                var holds = Vector.LessThanOrEqual(Squared(at, i), Row(reach, i));
                if (holds == Vector<int>.Zero) continue;
                for (int k = 0; k < Vector<float>.Count; k++) if (holds[k] != 0) return Math.Min(i + k, point);
            }
            return point;
        }

        /// <summary>Mark every point within the reach (squared) of a spot.</summary>
        public void Hold(Vector3 at, float reach, in Rented<bool> held) {
            for (int i = 0; i < Filled; i += Vector<float>.Count) {
                var holds = Vector.LessThanOrEqual(Squared(at, i), new Vector<float>(reach));
                if (holds == Vector<int>.Zero) continue;
                for (int k = 0; k < Vector<float>.Count; k++) if (holds[k] != 0) held[i + k] = true;
            }
        }
    }

    // Collects points with their summed influences per bone.
    sealed class Builder(BodyData body) : IDisposable {
        /// <summary>Per point where its influences end.</summary>
        readonly PooledList<int> ends = new(), bones = new();
        readonly PooledList<Vector4> at = new(), way = new();
        readonly List<int> around = [];
        // The point being added: its sums, by bone.
        readonly Vector4[] sumAt = new Vector4[body.Bones.Length], sumWay = new Vector4[body.Bones.Length];
        readonly bool[] moves = new bool[body.Bones.Length];
        public int Count => ends.Count;

        public void Add(Triangle face, Vector3 share, Vector3 normal) {
            Corner(face.A, share.X);
            Corner(face.B, share.Y);
            Corner(face.C, share.Z);
            Close();

            void Corner(int vertex, float part) {
                if (part == 0) return;
                foreach (var w in body.Weights(vertex)) Sum(w.Bone, w.Weight * part, body.Positions[vertex], normal);
            }
        }

        // A guard ball moves like the skin around it: the mean of the samples it nearly touches.
        public void Add(Vector3 center, PooledList<Candidate> kept, float reach) {
            var skin = kept.Span;
            int nearest = 0;
            float best = float.PositiveInfinity;
            around.Clear();
            for (int i = 0; i < skin.Length; i++) {
                float d = Vector3.Distance(skin[i].At, center);
                if (d < best) (best, nearest) = (d, i);
                if (d <= reach) around.Add(i);
            }
            if (around.Count == 0) around.Add(nearest);
            foreach (int i in around) {
                ref readonly var c = ref skin[i];
                foreach (var (vertex, part) in (ReadOnlySpan<(int, float)>)[(c.Face.A, c.Share.X), (c.Face.B, c.Share.Y), (c.Face.C, c.Share.Z)])
                    if (part > 0)
                        foreach (var w in body.Weights(vertex)) Sum(w.Bone, w.Weight * part / around.Count, center, default);
            }
            Close();
        }

        /// <summary>One point of another's.</summary>
        public void Add(Builder other, int point) {
            var its = (point > 0 ? other.ends[point - 1] : 0)..other.ends[point];
            bones.AddRange(other.bones.Span[its]);
            at.AddRange(other.at.Span[its]);
            way.AddRange(other.way.Span[its]);
            ends.Add(bones.Count);
        }

        void Sum(int bone, float weight, Vector3 rest, Vector3 normal) {
            if (weight == 0) return;
            moves[bone] = true;
            sumAt[bone] += new Vector4(rest * weight, weight);
            sumWay[bone] += new Vector4(normal * weight, 0);
        }

        void Close() {
            for (int bone = 0; bone < moves.Length; bone++) {
                if (!moves[bone]) continue;
                bones.Add(bone);
                at.Add(sumAt[bone]);
                way.Add(sumWay[bone]);
                moves[bone] = false;
                sumAt[bone] = sumWay[bone] = default;
            }
            ends.Add(bones.Count);
        }

        public Rigged Done() => new([0, .. ends.Span], bones.ToArray(), at.ToArray(), way.ToArray());

        public void Clear() {
            ends.Clear();
            bones.Clear();
            at.Clear();
            way.Clear();
        }

        public void Dispose() {
            ends.Dispose();
            bones.Dispose();
            at.Dispose();
            way.Dispose();
        }
    }
}
