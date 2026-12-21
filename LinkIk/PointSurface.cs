using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;

namespace LinkIk;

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

    struct Sample {
        public Vector3 At;
        public int Patch;
        public Vector3 Way;
        public float Depth; // how far the body reaches behind it; negative: it tells no side
        public float Cover2; // squared distance to the farthest spot of skin it stands for
    }

    readonly record struct Patch(Part Part, bool Solid, bool Reliable);
    /// <summary>One actor: its layout, and where its patches and rows start.</summary>
    readonly record struct Actor(BodyPose Pose, PointLayout Layout, int Patch);

    readonly Actor[] actors;
    readonly Patch[] patches;
    readonly Vector4[] rows; // the skin matrices of the actor being posed, row by row
    readonly float[] stretch; // the largest scale of each of its bones
    readonly Sample[] loose, samples;
    readonly int[] buckets;
    readonly int[] start = new int[Buckets + 1];
    readonly Vector4[] guards;
    readonly int[] guardPatch;
    readonly float allowance, cover;
    Part[] masked = [];
    int maskedCount, guardCount, revision;
    float cover2; // the largest of all samples
    // Whether, under the mask of the last rebind, anything is in play and all of it is reliable.
    bool eligible, reliable;

    public BodySnapshot Snapshot { get; }

    /// <summary>Gaps are searched this far, world metres.</summary>
    public float Range { get; }

    /// <param name="snapshot">The scene. Build it on the pose at hand; layouts are shared per body.</param>
    /// <param name="spacing">About the largest distance from a spot of skin to its nearest sample at rest, model metres.</param>
    /// <param name="allowance">The error every answer carries, metres. The default is measured at 1 cm.</param>
    /// <param name="range">How far gaps are measured, metres.</param>
    public PointSurface(BodySnapshot snapshot, float spacing = .01f, float allowance = .002f, float range = .05f) {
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
            var layout = PointLayout.For(bodies[i].Body, spacing);
            actors[i] = new(bodies[i], layout, all.Count);
            foreach (var p in layout.Patches) all.Add(new(new(bodies[i].Actor, p.Piece, p.Region), p.Solid, p.Reliable));
            points += layout.Samples.Count;
            balls += layout.Guards.Count;
            bones = Math.Max(bones, bodies[i].Body.Bones.Length);
        }
        patches = [.. all];
        rows = new Vector4[bones * 4];
        stretch = new float[bones];
        loose = new Sample[points];
        buckets = new int[points];
        samples = new Sample[points];
        guards = new Vector4[balls];
        guardPatch = new int[balls];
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
                PoseSamples(layout.Samples, layout.Depth, p.Sample, p.SampleEnd, patch, ref count);
                PoseGuards(layout, p.Guard, p.GuardEnd, patch);
            }
        }
        // Counting sort by bucket, so a cell's samples lie together.
        int total = 0;
        for (int b = 0; b <= Buckets; b++) (start[b], total) = (total, total + start[b]);
        for (int i = 0; i < count; i++) samples[start[buckets[i]]++] = loose[i];
        Array.Copy(start, 0, start, 1, Buckets);
        start[0] = 0;
    }

    void PoseSamples(PointLayout.Rigged from, float[] depth, int first, int end, int patch, ref int count) {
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
        for (int i = 0; i < guardCount; i++) {
            var g = guards[i];
            var w = at - g;
            float squared = Vector4.Dot(w, w) - w.W * w.W, room = g.W - best;
            if (!(room > 0) || !(squared < room * room)) continue;
            if (!exclude.IsEmpty && exclude.Contains(patches[guardPatch[i]].Part)) continue;
            (best, patch) = (g.W - MathF.Sqrt(squared), guardPatch[i]);
        }
        return best;
    }
}
