namespace Ape;

/// <summary>A skeleton with its number in the draw object. A missing partial leaves a gap.</summary>
public readonly record struct CapturedPartial(int Ordinal, SkeletonInput Skeleton);

/// <summary>One worn model. MadeFor gives the race for a renamed file when its path doesn't say.</summary>
public readonly record struct ModelSlot(int Slot, ModelInput Model, ushort MadeFor = 0);

/// <summary>The body's partial first, then the others in drawing order. Repeated files keep their own slots.</summary>
public sealed record OutfitInput(ushort Race, CapturedPartial[] Partials, ModelSlot[] Slots, string? RaceFile = null) {
    internal static OutfitInput From(CharacterInput input) => new(input.Race,
        [.. input.Skeletons.Select((s, i) => new CapturedPartial(i, s))],
        [.. input.Models.Select((m, i) => new ModelSlot(i, m))], input.RaceFile);

    internal OutfitInput Copy() => this with {
        Slots = [.. Slots],
        Partials = Array.ConvertAll(Partials, p => new CapturedPartial(p.Ordinal,
            new([.. p.Skeleton.Bones], [.. p.Skeleton.Parents], [.. p.Skeleton.Reference])))
    };

    // Computed on the worker. A draw's live transform and animation never enter the reading.
    internal ulong Signature() {
        ulong hash = 14695981039346656037;
        void Add(uint value) => hash = (hash ^ value) * 1099511628211;
        void Number(float value) => Add((uint)value.GetHashCode());
        void Text(string? text) {
            Add((uint)(text?.Length ?? -1));
            if (text != null) foreach (char c in text) Add(c);
        }
        Add(Race);
        Text(RaceFile);
        Add((uint)Slots.Length);
        foreach (var (slot, model, madeFor) in Slots) {
            Add((uint)slot);
            Text(model.File);
            Text(model.GamePath);
            Add(model.Attributes);
            Add(model.Shapes);
            Add(model.Hidden ? 1u : 0);
            Add(madeFor);
        }
        Add((uint)Partials.Length);
        foreach (var (ordinal, skeleton) in Partials) {
            Add((uint)ordinal);
            Add((uint)skeleton.Bones.Length);
            foreach (string bone in skeleton.Bones) Text(bone);
            Add((uint)skeleton.Parents.Length);
            foreach (int parent in skeleton.Parents) Add((uint)parent);
            Add((uint)skeleton.Reference.Length);
            foreach (var (at, turn, scale) in skeleton.Reference) {
                Number(at.X);
                Number(at.Y);
                Number(at.Z);
                Number(turn.X);
                Number(turn.Y);
                Number(turn.Z);
                Number(turn.W);
                Number(scale.X);
                Number(scale.Y);
                Number(scale.Z);
            }
        }
        return hash;
    }

    internal bool Same(OutfitInput other) => Race == other.Race && RaceFile == other.RaceFile &&
        Slots.AsSpan().SequenceEqual(other.Slots) && SameSkeleton(other.Partials);

    internal bool SameSkeleton(CapturedPartial[] other) {
        if (Partials.Length != other.Length) return false;
        for (int i = 0; i < Partials.Length; i++) {
            var (ordinal, a) = Partials[i];
            var (number, b) = other[i];
            if (ordinal != number || !a.Bones.AsSpan().SequenceEqual(b.Bones) || !a.Parents.AsSpan().SequenceEqual(b.Parents) ||
                !a.Reference.AsSpan().SequenceEqual(b.Reference)) return false;
        }
        return true;
    }
}

/// <summary>A hidden or missing file has no model or meshes. The slot itself keeps its place.</summary>
public readonly record struct BoundSlot(int Slot, ModelInput Input, ushort MadeFor, DecodedModel? Model, ReadOnlyMemory<BoundMesh> Meshes);

/// <summary>Just the skeleton and where to find each bone. The crowd keeps this after measuring.</summary>
sealed record OutfitMap(CapturedPartial[] Partials, (int Partial, int Bone)[] Indices);

/// <summary>
/// What one skeleton wears. Keep this while using its skin. Ask for Body and Measures on a worker.
/// The measures can outlive the outfit without keeping it or its files.
/// </summary>
public sealed class Outfit {
    readonly Lazy<BoundSlot[]> slots;
    readonly Func<BoundSlot[], Scratch?, BodyMeasures?, CharacterBody> project;
    readonly Lock gate = new();
    WeakReference<CharacterBody>? body;
    BodyMeasures? measures;

    internal OutfitInput Input { get; }
    internal ulong Signature { get; }
    internal OutfitMap? Map { get; }
    readonly DecodedModel?[] models;
    readonly RaceDeformer? races;

    internal bool Matches(OutfitInput input, DecodedModel?[] files, RaceDeformer? raceFile) =>
        races == raceFile && models.AsSpan().SequenceEqual(files) && Input.Same(input);

    /// <summary>Unique within the reader, even after replacing a file under the same name.</summary>
    public long Revision { get; }
    public ushort Race => Input.Race;
    public ReadOnlyMemory<BoundSlot> Slots => slots.Value;
    /// <summary>In body order, the first occurrence of each name, with the references used to measure it.</summary>
    public ReadOnlyMemory<Bone> Bones { get; }
    /// <summary>Skin rest in the same order. Extra chains hang from the body's bones, with scale applied before rotation.</summary>
    public ReadOnlyMemory<BoneTransform> Rest { get; }
    /// <summary>Keep the body while inspecting it. The outfit alone keeps only its measures.</summary>
    public CharacterBody Body { get { lock (gate) return Project(null); } }
    public BodyMeasures Measures { get { lock (gate) return measures ?? Measure(new()); } }

    internal Outfit(long revision, OutfitInput input, DecodedModel?[] models, RaceDeformer? races,
        Bone[] bones, BoneTransform[] rest, OutfitMap? map, Func<BoundSlot[]> bind,
        Func<BoundSlot[], Scratch?, BodyMeasures?, CharacterBody> project) {
        (Revision, Input, this.models, this.races, Bones, Rest) = (revision, input, models, races, bones, rest);
        Map = map;
        if (revision != 0) Signature = input.Signature();
        slots = new(bind);
        this.project = project;
    }

    CharacterBody Project(Scratch? scratch) {
        if (body != null && body.TryGetTarget(out var live)) return live;
        var made = project(slots.Value, scratch, measures);
        // A body made in the worker's buffers must never escape the job.
        if (scratch == null) body = new(made);
        return made;
    }

    BodyMeasures Measure(Scratch scratch) => measures ??= Project(scratch).Measures(scratch);

    internal HitReading Read(Make what, Scratch scratch) {
        CharacterBody body;
        BodyMeasures? measured;
        lock (gate) {
            if (what == Make.Measures) {
                var kept = Measure(scratch);
                return new(kept, null, kept.Bones, kept.Whole, null, Map);
            }
            body = Project(scratch);
            measured = what == Make.Hits ? null : measures ??= body.Measures(scratch);
        }
        try { return new(measured, HitSurface.From(body), body.Bones, body.Whole, null, Map); }
        catch (Exception e) { return new(measured, null, body.Bones, body.Whole, e.Message, Map); }
    }
}
