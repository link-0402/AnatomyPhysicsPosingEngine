using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;

namespace Ape;

/// <summary>
/// The live body test: samples of the skin about a spacing apart, posed every frame with the skin's
/// own weights, and guard balls for the inside. A sweep is one pass over the samples near it.
/// The error is a measured allowance, not a proven bound: ProvenClear here means clear by more than
/// the allowance (docs/clearance.md gives the measurements). Made for limbs: with a radius under
/// about 25 mm a centre that is inside the body can read outside where limbs press together.
/// A gap of <see cref="Range"/> or more is reported as <see cref="Range"/>, a lower bound without a
/// part. A sweep proven inside may be deeper than its gap says: the search stops at the proof. To
/// measure a depth, ask with a compression larger than any depth, say one metre.
/// </summary>
public sealed class PointSurface : IBodyClearance {
    /// <summary>The grid's cell. Cells hash into a fixed table, so a body may stand anywhere.</summary>
    const float Cell = .025f;
    const int Buckets = 1 << 14;
    /// <summary>An axis with skin this near may cross it, whatever the side of its ends.</summary>
    const float Touch = .004f;
    /// <summary>The step along an axis that touches or enters the body, and the most steps.</summary>
    const float Step = .01f;
    const int MostSteps = 48;
    /// <summary>Guard balls to a box. They lie patch by patch, so those of a box are mostly near each other.</summary>
    const int Boxed = 16;

    struct Sample {
        public Vector3 At;
        public int Patch;
        public Vector3 Way;
        public float Depth; // how far the body reaches behind it; negative: it tells no side
        public float Cover2; // squared distance to the farthest spot of skin it stands for
    }

    readonly record struct Patch(Part Part, bool Solid, bool Reliable);
    /// <summary>One actor: its layout, and where its patches and rows start.</summary>
    readonly record struct Actor(BodyPose Pose, PointLayout Layout, int Patch, int Sample);

    readonly Actor[] actors;
    readonly Patch[] patches;
    readonly Vector4[] rows; // the skin matrices of the actor being posed, row by row
    readonly float[] stretch; // the largest scale of each of its bones
    readonly Sample[] loose, samples;
    readonly int[] buckets, looseId, id; // id: which sample of all actors it is, however many are left out
    readonly int[] start = new int[Buckets + 1];
    readonly Vector4[] guards;
    readonly int[] guardPatch;
    readonly (Vector4 Low, Vector4 High)[] boxes; // round every so many guard balls
    readonly float allowance, cover;
    Part[] masked = [];
    int maskedCount, guardCount, revision;
    float cover2; // the largest of all samples
    // Whether, under the mask of the last rebind, anything is in play and all of it is reliable.
    bool eligible, reliable;

    public BodySnapshot Snapshot { get; }

    /// <summary>What an anchor's samples count in, body by body. Two surfaces with the same ones, in the same order, share their anchors.</summary>
    internal PointLayout[] Layouts { get; }

    /// <summary>Gaps are searched this far, world metres.</summary>
    public float Range { get; }

    /// <param name="snapshot">The scene. Build it on the pose at hand; layouts are shared per body.</param>
    /// <param name="spacing">About the largest distance from a spot of skin to its nearest sample at rest, model metres.</param>
    /// <param name="allowance">The error every answer carries, metres. The default is measured at 1 cm.</param>
    /// <param name="range">How far gaps are measured, metres.</param>
    public PointSurface(BodySnapshot snapshot, float spacing = .01f, float allowance = .002f, float range = .05f)
        : this(snapshot, CancellationToken.None, spacing, allowance, range) { }

    /// <summary>...which can be stopped while it builds a body's layout: OperationCanceledException, and the next surface starts
    /// that body over. The rest as above.</summary>
    public PointSurface(BodySnapshot snapshot, CancellationToken stop, float spacing = .01f, float allowance = .002f, float range = .05f) {
        if (!(spacing > 0 && allowance >= 0 && range > 0 && float.IsFinite(spacing + allowance + range)))
            throw new ArgumentOutOfRangeException(nameof(spacing));
        Snapshot = snapshot;
        Range = range;
        cover = spacing;
        this.allowance = allowance;
        List<Patch> all = [];
        var bodies = snapshot.Bodies;
        actors = new Actor[bodies.Length];
        int points = 0, balls = 0, bones = 0;
        for (int i = 0; i < bodies.Length; i++) {
            var layout = PointLayout.For(bodies[i].Body, spacing, stop);
            actors[i] = new(bodies[i], layout, all.Count, points);
            foreach (var p in layout.Patches) all.Add(new(new(bodies[i].Actor, p.Piece, p.Region), p.Solid, p.Reliable));
            points += layout.Samples.Count;
            balls += layout.Guards.Count;
            bones = Math.Max(bones, bodies[i].Body.Bones.Length);
        }
        Layouts = Array.ConvertAll(actors, a => a.Layout);
        patches = [.. all];
        rows = new Vector4[bones * 4];
        stretch = new float[bones];
        loose = new Sample[points];
        buckets = new int[points];
        looseId = new int[points];
        id = new int[points];
        samples = new Sample[points];
        guards = new Vector4[balls];
        guardPatch = new int[balls];
        boxes = new (Vector4, Vector4)[(balls + Boxed - 1) / Boxed];
        Rebind();
    }

    /// <summary>Samples and guard balls of the last rebind.</summary>
    internal (int Samples, int Guards) Size => (start[Buckets], guardCount);

    /// <summary>Pose the samples after all readers finish. Every query must also exclude all parts
    /// skipped here, or it receives Unavailable. Allocates only when the mask grows.</summary>
    public void Rebind(ReadOnlySpan<Part> exclude = default) {
        revision = Snapshot.Revision;
        if (masked.Length < exclude.Length) masked = new Part[exclude.Length];
        exclude.CopyTo(masked);
        maskedCount = exclude.Length;
        guardCount = 0;
        if (!Snapshot.IsComplete) return;
        eligible = false;
        reliable = true;
        cover2 = 0;
        int count = 0;
        Array.Clear(start);
        foreach (var actor in actors) {
            var skin = actor.Pose.Skin;
            for (int b = 0; b < skin.Length; b++) {
                ref readonly var m = ref skin[b];
                rows[b * 4] = new(m.M11, m.M12, m.M13, 0);
                rows[b * 4 + 1] = new(m.M21, m.M22, m.M23, 0);
                rows[b * 4 + 2] = new(m.M31, m.M32, m.M33, 0);
                rows[b * 4 + 3] = new(m.M41, m.M42, m.M43, 0);
            }
            var layout = actor.Layout;
            // Samples lie apart by as much more as the skin is stretched: root and bone scales.
            foreach (int b in layout.Bones) stretch[b] = CapsuleBody.Stretch(skin[b]).High;
            for (int i = 0; i < layout.Patches.Length; i++) {
                int patch = actor.Patch + i;
                if (exclude.Contains(patches[patch].Part)) continue;
                eligible = true;
                reliable &= patches[patch].Reliable;
                ref readonly var p = ref layout.Patches[i];
                PoseSamples(layout.Samples, layout.Depth, p.Sample, p.SampleEnd, patch, actor.Sample, ref count);
                PoseGuards(layout, p.Guard, p.GuardEnd, patch);
            }
        }
        for (int b = 0; b * Boxed < guardCount; b++) {
            Vector4 low = new(float.PositiveInfinity), high = new(float.NegativeInfinity);
            foreach (var g in guards.AsSpan(b * Boxed, Math.Min(Boxed, guardCount - b * Boxed))) {
                // A hair more for rounding.
                var r = new Vector4(g.W + 1e-5f);
                low = Vector4.Min(low, g - r);
                high = Vector4.Max(high, g + r);
            }
            boxes[b] = (low with { W = 0 }, high with { W = 0 });
        }
        // Counting sort by bucket, so a cell's samples lie together.
        int total = 0;
        for (int b = 0; b <= Buckets; b++) (start[b], total) = (total, total + start[b]);
        for (int i = 0; i < count; i++) {
            int to = start[buckets[i]]++;
            (samples[to], id[to]) = (loose[i], looseId[i]);
        }
        Array.Copy(start, 0, start, 1, Buckets);
        start[0] = 0;
    }

    void PoseSamples(PointLayout.Rigged from, float[] depth, int first, int end, int patch, int before, ref int count) {
        for (int i = first; i < end; i++) {
            Vector4 at = default, way = default;
            float scale = 0;
            for (int k = from.First[i]; k < from.First[i + 1]; k++) {
                int row = from.Bone[k] * 4;
                Vector4 p = from.At[k], n = from.Way[k];
                Vector4 x = rows[row], y = rows[row + 1], z = rows[row + 2];
                at = Add(Add(Add(Add(at, x, p.X), y, p.Y), z, p.Z), rows[row + 3], p.W);
                way = Add(Add(Add(way, x, n.X), y, n.Y), z, n.Z);
                scale += p.W * stretch[from.Bone[k]];
            }
            way *= 1 / MathF.Max(way.Length(), 1e-12f);
            var cell = Vector128.ConvertToInt32(Vector128.Floor((at * (1 / Cell)).AsVector128()));
            int bucket = Bucket(cell.GetElement(0), cell.GetElement(1), cell.GetElement(2));
            float reach = cover * scale;
            cover2 = MathF.Max(cover2, reach * reach);
            loose[count] = new() { At = at.AsVector3(), Way = way.AsVector3(), Patch = patch, Depth = depth[i] * scale, Cover2 = reach * reach };
            looseId[count] = before + i;
            buckets[count++] = bucket;
            start[bucket]++;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static Vector4 Add(Vector4 sum, Vector4 row, float by) => Vector4.MultiplyAddEstimate(row, new(by), sum);

    // A ball scales with its blended transform, by the shortest row: a joint's blend shrinks it.
    void PoseGuards(PointLayout layout, int first, int end, int patch) {
        var from = layout.Guards;
        for (int i = first; i < end; i++) {
            Vector4 x = default, y = default, z = default, at = default;
            for (int k = from.First[i]; k < from.First[i + 1]; k++) {
                int row = from.Bone[k] * 4;
                float weight = from.At[k].W;
                x = Add(x, rows[row], weight);
                y = Add(y, rows[row + 1], weight);
                z = Add(z, rows[row + 2], weight);
                at = Add(at, rows[row + 3], weight);
            }
            var ball = layout.Ball[i];
            at = Add(Add(Add(at, x, ball.X), y, ball.Y), z, ball.Z);
            float least = MathF.Sqrt(MathF.Min(x.LengthSquared(), MathF.Min(y.LengthSquared(), z.LengthSquared())));
            guards[guardCount] = at with { W = ball.W * least };
            guardPatch[guardCount++] = patch;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static int Floor(float v) => (int)MathF.Floor(v * (1 / Cell));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static int Bucket(int x, int y, int z) => (x + y * 64 + z * 4933) & (Buckets - 1);

    /// <inheritdoc/>
    public Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0) {
        if (!Snapshot.IsComplete || revision != Snapshot.Revision || !sweep.IsValid ||
            !(compression >= 0 && float.IsFinite(compression))) return Clearance.Unavailable;
        if (exclude.SequenceEqual(masked.AsSpan(0, maskedCount))) {
            if (!eligible) return Clearance.Unavailable;
            if (!reliable) return Clearance.Unknown;
            exclude = default; // nothing excluded is posed
        } else {
            for (int i = 0; i < maskedCount; i++)
                if (!exclude.Contains(masked[i]) && Known(masked[i])) return Clearance.Unavailable;
            bool any = false;
            foreach (ref readonly var p in patches.AsSpan()) {
                if (any && p.Reliable || exclude.Contains(p.Part)) continue;
                if (!p.Reliable) return Clearance.Unknown;
                any = true;
            }
            if (!any) return Clearance.Unavailable;
        }

        var s = sweep;
        float length = Vector3.Distance(s.A, s.B), change = MathF.Abs(s.RadiusA - s.RadiusB);
        // When one end ball contains the other, it contains every ball between them as well.
        if (length <= change) {
            s = s.RadiusA >= s.RadiusB ? Sweep.Ball(s.A, s.RadiusA) : Sweep.Ball(s.B, s.RadiusB);
            length = change = 0;
        }

        // Skin this close to the axis proves the sweep inside. How deep does not matter then.
        float proof = -compression - allowance;
        var near = Pass(s, length, proof, exclude);
        float least = near.Gap;
        int nearest = near.Patch;
        if (least < proof) return Answer(least, allowance, nearest, compression);
        // The side can only change along the axis where the skin crosses it, and a sample lies there. So
        // one spot would do for the rest, but a single one can be judged wrong: any of three counts.
        if (near.Axis > Touch && Signed(s.A, exclude, out _) > 0 && (length == 0 || Signed(s.B, exclude, out _) > 0 &&
            Signed((s.A + s.B) * .5f, exclude, out _) > 0)) return Answer(least, allowance, nearest, compression);
        int steps = (int)Math.Min(MathF.Ceiling(length / Step), MostSteps);
        bool inside = false;
        for (int i = 0; i <= steps; i++) {
            float t = (float)i / Math.Max(steps, 1);
            float at = Signed(Vector3.Lerp(s.A, s.B, t), exclude, out int patch);
            inside |= at < 0;
            at -= float.Lerp(s.RadiusA, s.RadiusB, t);
            if (at < least) (least, nearest) = (at, patch);
        }
        // Between two steps the depth can grow by half the travel between them.
        return Answer(least, inside && steps > 0 ? allowance + (length + change) / steps * .5f : allowance, nearest, compression);
    }

    Clearance Answer(float gap, float error, int patch, float compression) =>
        Clearance.From(gap, error, patch < 0 ? default : patches[patch].Part, compression);

    bool Known(Part part) {
        foreach (ref readonly var p in patches.AsSpan())
            if (p.Part == part) return true;
        return false;
    }

    struct Found {
        public float Gap, Axis; // least gap to the sweep; least distance of a solid's skin to its axis
        public int Patch;
    }

    // The distance of a point to the skin at a sample: along the normal while the sample is within
    // its cover of the foot of the point, else at least what is left past the cover.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static float Off(float squared, float along, float cover2) => MathF.Max(MathF.Abs(along), MathF.Sqrt(MathF.Max(0, squared - cover2)));

    // How far from the axis a sample may be and still give this distance.
    float Reach(float distance) => MathF.Sqrt(MathF.Max(distance, 0) * MathF.Max(distance, 0) + cover2);

    // Most sweeps that matter are near the skin: a narrow pass first, the whole range only if it finds nothing.
    // Stops at the first gap below the proof.
    Found Pass(in Sweep sweep, float length, float proof, ReadOnlySpan<Part> exclude) {
        float narrow = MathF.Min(.01f, Range);
        var found = Pass(sweep, length, narrow, proof, exclude);
        return found.Patch >= 0 || narrow == Range ? found : Pass(sweep, length, Range, proof, exclude);
    }

    Found Pass(in Sweep sweep, float length, float limit, float proof, ReadOnlySpan<Part> exclude) {
        Vector3 a = sweep.A, d = sweep.B - a;
        float change = sweep.RadiusB - sweep.RadiusA, most = MathF.Max(sweep.RadiusA, sweep.RadiusB);
        float inverse = length > 0 ? 1 / (length * length) : 0;
        // The nearest point of a tapered segment shifts toward its wider end.
        float shift = length > 0 ? change / (length * MathF.Sqrt(length * length - change * change)) : 0;
        var found = new Found { Gap = limit, Axis = float.PositiveInfinity, Patch = -1 };
        float reach = Reach(limit + most), reach2 = reach * reach;
        const float half = Cell * .8661f; // a cell's centre to its corner
        float cull = (reach + half) * (reach + half);
        Vector3 low = Vector3.Min(a, sweep.B) - new Vector3(reach), high = Vector3.Max(a, sweep.B) + new Vector3(reach);
        int lx = Floor(low.X), hx = Floor(high.X), ly = Floor(low.Y), hy = Floor(high.Y), lz = Floor(low.Z), hz = Floor(high.Z);
        for (int z = lz; z <= hz; z++)
            for (int y = ly; y <= hy; y++) {
                for (int x = lx; x <= hx; x++) {
                    int bucket = Bucket(x, y, z), i = start[bucket], end = start[bucket + 1];
                    if (i == end) continue;
                    var c = new Vector3(x + .5f, y + .5f, z + .5f) * Cell - a;
                    if ((c - Math.Clamp(Vector3.Dot(c, d) * inverse, 0, 1) * d).LengthSquared() > cull) continue;
                    for (; i < end; i++) {
                        ref readonly var s = ref samples[i];
                        var w = s.At - a;
                        float t = Vector3.Dot(w, d) * inverse;
                        float aside = MathF.Sqrt(MathF.Max(0, w.LengthSquared() - t * t * length * length));
                        t = Math.Clamp(t + shift * aside, 0, 1);
                        w -= t * d;
                        float squared = w.LengthSquared();
                        if (squared > reach2) continue;
                        float off = Off(squared, Vector3.Dot(w, s.Way), s.Cover2);
                        float gap = off - sweep.RadiusA - t * change;
                        bool axis = off < found.Axis && patches[s.Patch].Solid;
                        if (gap >= found.Gap && !axis || !exclude.IsEmpty && exclude.Contains(patches[s.Patch].Part)) continue;
                        if (axis) found.Axis = off;
                        if (gap >= found.Gap) continue;
                        (found.Gap, found.Patch) = (gap, s.Patch);
                        if (gap < proof) return found;
                        reach = Reach(gap + most);
                        reach2 = reach * reach;
                        cull = (reach + half) * (reach + half);
                    }
                }
            }
        return found;
    }

    /// <summary>
    /// The skin round a point, smoothed over about sigma: its middle and the way it faces. Only skin that faces the given way within
    /// about 75 degrees. Folds and bumps smaller than sigma are averaged away. Null where there is none.
    /// </summary>
    public (Vector3 At, Vector3 Facing)? Skin(Vector3 at, Vector3 facing, float sigma) {
        if (revision != Snapshot.Revision || !Snapshot.IsComplete) return null;
        float reach = 2.5f * sigma, sum = 0;
        Vector3 middle = default, way = default;
        Vector3 low = at - new Vector3(reach), high = at + new Vector3(reach);
        for (int z = Floor(low.Z); z <= Floor(high.Z); z++)
            for (int y = Floor(low.Y); y <= Floor(high.Y); y++)
                for (int x = Floor(low.X); x <= Floor(high.X); x++) {
                    int bucket = Bucket(x, y, z);
                    for (int i = start[bucket]; i < start[bucket + 1]; i++) {
                        ref readonly var s = ref samples[i];
                        float squared = Vector3.DistanceSquared(s.At, at);
                        if (squared > reach * reach || Vector3.Dot(s.Way, facing) < .25f) continue;
                        float w = MathF.Exp(-squared / (2 * sigma * sigma));
                        middle += (s.At - at) * w;
                        way += s.Way * w;
                        sum += w;
                    }
                }
        return sum > 0 && way.LengthSquared() > 1e-8f ? (at + middle / sum, Vector3.Normalize(way)) : null;
    }

    /// <summary>The samples of all bodies, however many are left out.</summary>
    internal int Total => id.Length;

    /// <summary>One sample: which of all it is, whose, and where.</summary>
    internal readonly record struct Near(int Sample, int Actor, Vector3 At, Vector3 Way);

    const float Aside = .05f; // metres that a sample counts as further off when it faces square to the asked way

    /// <summary>The sample nearest to a point, however far, those that face the same way first.</summary>
    internal Near? Closest(Vector3 at, Vector3 facing) => Nearest(at, facing, float.PositiveInfinity, at, float.PositiveInfinity, -1, default, 0, 0);

    /// <summary>The same within reach of a shoulder and on one body, without those that are nearer to a ruled out place than the larger of
    /// fine and that share of their way.</summary>
    /// <param name="ruled">For every sample of all, metres to the nearest such place.</param>
    internal Near? Nearest(Vector3 at, Vector3 facing, float within, Vector3 shoulder, float length, int actor, ReadOnlySpan<float> ruled, float fine, float coarse) {
        if (revision != Snapshot.Revision || !Snapshot.IsComplete) return null;
        float best = float.PositiveInfinity;
        int found = -1;
        for (int i = 0; i < start[Buckets]; i++) {
            ref readonly var s = ref samples[i];
            float squared = Vector3.DistanceSquared(s.At, at);
            if (squared >= best * best || squared > within * within) continue;
            float off = MathF.Sqrt(squared), cost = off + Aside * (1 - Vector3.Dot(s.Way, facing));
            if (cost >= best || ruled.Length > 0 && ruled[id[i]] <= MathF.Max(fine, coarse * off)) continue;
            if (Vector3.DistanceSquared(s.At, shoulder) > length * length || actor >= 0 && patches[s.Patch].Part.Actor != actor) continue;
            (best, found) = (cost, i);
        }
        return found < 0 ? null : new(id[found], patches[samples[found].Patch].Part.Actor, samples[found].At, samples[found].Way);
    }

    /// <summary>A place is ruled out: for every sample that faces about the same way, how far that is when no other one is nearer.</summary>
    internal void Around(Vector3 at, Vector3 facing, Span<float> ruled) {
        for (int i = 0; i < start[Buckets]; i++) {
            ref readonly var s = ref samples[i];
            float squared = Vector3.DistanceSquared(s.At, at);
            ref float now = ref ruled[id[i]];
            if (squared < now * now && Vector3.Dot(s.Way, facing) > .25f) now = MathF.Sqrt(squared);
        }
    }

    /// <summary>A spot on the skin that goes along with the samples round it. See <see cref="Where"/>.</summary>
    public SkinAnchor Anchor(Vector3 at, Vector3 facing) {
        var anchor = new SkinAnchor();
        const float reach = .025f;
        Span<float> off = stackalloc float[SkinAnchor.Most];
        off.Fill(reach * reach);
        Vector3 low = at - new Vector3(reach), high = at + new Vector3(reach);
        for (int z = Floor(low.Z); z <= Floor(high.Z); z++)
            for (int y = Floor(low.Y); y <= Floor(high.Y); y++)
                for (int x = Floor(low.X); x <= Floor(high.X); x++) {
                    int bucket = Bucket(x, y, z);
                    for (int i = start[bucket]; i < start[bucket + 1]; i++) {
                        ref readonly var s = ref samples[i];
                        float squared = Vector3.DistanceSquared(s.At, at);
                        if (Vector3.Dot(s.Way, facing) < .25f) continue;
                        // The nearest few, in order. Two cells can share a bucket, which must not count a sample twice.
                        for (int k = 0; k < off.Length; k++) {
                            if (k < anchor.Count && anchor.Samples[k] == id[i]) break;
                            if (squared >= off[k]) continue;
                            for (int l = off.Length - 1; l > k; l--) (off[l], anchor.Samples[l]) = (off[l - 1], anchor.Samples[l - 1]);
                            (off[k], anchor.Samples[k]) = (squared, id[i]);
                            anchor.Count = Math.Min(anchor.Count + 1, off.Length);
                            break;
                        }
                    }
                }
        if (Middle(anchor) is { } m) {
            var back = Quaternion.Conjugate(m.Turn);
            (anchor.Off, anchor.Facing) = (Vector3.Transform(at - m.At, back), Vector3.Transform(facing, back));
        }
        return anchor;
    }

    /// <summary>Where an anchored spot is in the pose the snapshot has now, and the way it faces. Null without skin round it.</summary>
    public (Vector3 At, Vector3 Facing)? Where(in SkinAnchor anchor) {
        if (!Snapshot.IsComplete || Middle(anchor) is not { } m) return null;
        return (m.At + Vector3.Transform(anchor.Off, m.Turn), Vector3.Transform(anchor.Facing, m.Turn));
    }

    // The middle of an anchor's samples and how they lie: the way they face, and where the last of them is.
    (Vector3 At, Quaternion Turn)? Middle(in SkinAnchor anchor) {
        if (anchor.Count == 0) return null;
        Vector3 at = default, way = default, last = default;
        for (int k = 0; k < anchor.Count; k++) {
            int sample = anchor.Samples[k], a = actors.Length - 1;
            while (actors[a].Sample > sample) a--;
            var from = actors[a].Layout.Samples;
            var skin = actors[a].Pose.Skin;
            sample -= actors[a].Sample;
            Vector3 facing = default, place = default;
            for (int i = from.First[sample]; i < from.First[sample + 1]; i++) {
                ref readonly var m = ref skin[from.Bone[i]];
                Vector4 p = from.At[i], n = from.Way[i];
                place += Vector4.Transform(p, m).AsVector3();
                facing += Vector3.TransformNormal(n.AsVector3(), m);
            }
            at += last = place;
            way += facing / MathF.Max(facing.Length(), 1e-12f);
        }
        if (!(way.LengthSquared() > 1e-8f)) return null;
        at /= anchor.Count;
        way = Vector3.Normalize(way);
        var side = last - at;
        side -= way * Vector3.Dot(side, way);
        if (side.LengthSquared() < 1e-8f) side = Vector3.Cross(way, MathF.Abs(way.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ);
        side = Vector3.Normalize(side);
        return (at, ArmRig.Axes(way, side, Vector3.Cross(way, side)));
    }

    /// <summary>
    /// Signed distance from a point to the body in play, at most Range either way. The nearest
    /// sample of a solid gives the side: behind it, as far as the body reaches there, is inside. A
    /// point in a guard ball is inside whatever that says.
    /// </summary>
    float Signed(Vector3 p, ReadOnlySpan<Part> exclude, out int patch) {
        float narrow = MathF.Min(.03f, Range);
        if (!Nearest(p, narrow, exclude, out float solid, out bool behind, out int solidPatch, out float sheet, out int sheetPatch)
            && narrow < Range)
            Nearest(p, Range, exclude, out solid, out behind, out solidPatch, out sheet, out sheetPatch);
        if (!behind) {
            float depth = Guarded(p, exclude, out int guard);
            if (depth > 0) {
                behind = true;
                if (depth > solid || solidPatch < 0) (solid, solidPatch) = (MathF.Max(depth, solid), guard);
            }
        }
        if (behind) solid = -solid;
        patch = sheet < solid ? sheetPatch : solidPatch;
        return MathF.Min(solid, sheet);
    }

    // True when the search held everything that can matter.
    bool Nearest(Vector3 p, float range, ReadOnlySpan<Part> exclude, out float solid, out bool behind, out int solidPatch,
        out float sheet, out int sheetPatch) {
        (solid, behind, solidPatch, sheet, sheetPatch) = (Range, false, -1, Range, -1);
        float nearest = range * range, limit = nearest;
        Vector3 low = p - new Vector3(range), high = p + new Vector3(range);
        int lx = Floor(low.X), hx = Floor(high.X), ly = Floor(low.Y), hy = Floor(high.Y), lz = Floor(low.Z), hz = Floor(high.Z);
        for (int z = lz; z <= hz; z++) {
            float gz = Past(p.Z, z);
            for (int y = ly; y <= hy; y++) {
                float gy = gz + Past(p.Y, y);
                if (gy > limit) continue;
                for (int x = lx; x <= hx; x++) {
                    int bucket = Bucket(x, y, z), i = start[bucket], end = start[bucket + 1];
                    if (i == end || gy + Past(p.X, x) > limit) continue;
                    for (; i < end; i++) {
                        ref readonly var s = ref samples[i];
                        var w = p - s.At;
                        float squared = w.LengthSquared();
                        if (squared > limit) continue;
                        float along = Vector3.Dot(w, s.Way), off = Off(squared, along, s.Cover2);
                        ref readonly var from = ref patches[s.Patch];
                        // Skin that tells no side is an obstacle like a sheet.
                        bool sided = from.Solid && s.Depth >= 0, closer = sided && squared < nearest;
                        if (!closer && off >= (sided ? solid : sheet) || !exclude.IsEmpty && exclude.Contains(from.Part)) continue;
                        if (closer) (nearest, behind) = (squared, along < 0 && -along <= s.Depth);
                        if (sided && off < solid) (solid, solidPatch) = (off, s.Patch);
                        if (!sided && off < sheet) (sheet, sheetPatch) = (off, s.Patch);
                        // A sheet does not end the search for the solid that gives the side.
                        limit = MathF.Min(range * range, nearest + cover2);
                    }
                }
            }
        }
        return nearest + cover2 <= range * range;
    }

    // The squared distance from a coordinate to a cell's span on its axis.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static float Past(float at, int cell) {
        float gap = MathF.Max(MathF.Max(cell * Cell - at, at - (cell + 1) * Cell), 0);
        return gap * gap;
    }

    // How deep in a guard ball the point lies, at most; zero for none.
    float Guarded(Vector3 p, ReadOnlySpan<Part> exclude, out int patch) {
        float best = 0;
        patch = -1;
        var at = new Vector4(p, 0);
        for (int b = 0; b * Boxed < guardCount; b++) {
            ref readonly var box = ref boxes[b];
            if (!Vector128.LessThanOrEqualAll(box.Low.AsVector128(), at.AsVector128()) ||
                !Vector128.LessThanOrEqualAll(at.AsVector128(), box.High.AsVector128())) continue;
            for (int i = b * Boxed, end = Math.Min(i + Boxed, guardCount); i < end; i++) {
                var g = guards[i];
                var w = at - g;
                float squared = Vector4.Dot(w, w) - w.W * w.W, room = g.W - best;
                if (!(room > 0) || !(squared < room * room)) continue;
                if (!exclude.IsEmpty && exclude.Contains(patches[guardPatch[i]].Part)) continue;
                (best, patch) = (g.W - MathF.Sqrt(squared), guardPatch[i]);
            }
        }
        return best;
    }
}

/// <summary>A spot of skin by the samples nearest to it. From <see cref="PointSurface.Anchor"/>, for that surface and any other of the same bodies in the same order.</summary>
public struct SkinAnchor {
    internal const int Most = 8;
    [InlineArray(Most)]
    internal struct Few {
        int first;
    }

    internal Few Samples;
    internal int Count;
    internal Vector3 Off, Facing; // of the spot, from their middle and as they lie
}
