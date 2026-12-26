using System.Text;

namespace Ape.Game;

/// <summary>One loaded model, before finding which game path the file stands for.</summary>
public readonly record struct CapturedSlot(int Slot, string File, uint Attributes, uint Shapes, bool Hidden);

/// <summary>One draw, copied for a worker. Race is zero for a non-human. A missing partial leaves a gap.</summary>
public sealed record DrawSnapshot(ushort Race, CapturedPartial[] Partials, CapturedSlot[] Slots, ulong Signature);

// The same walk for a copy and a look at what's changed. Only a copy makes strings and arrays.
struct DrawScan(ushort race, bool human, bool copy) {
    const int GearSlots = 10;
    readonly List<CapturedSlot>? slots = copy ? [] : null;
    readonly List<CapturedPartial>? partials = copy ? [] : null;
    ulong hash = (14695981039346656037 ^ race) * 1099511628211;
    bool perDraw, any, body;

    // The old Signature is shared by people dressed alike. A draw belongs to just one of them,
    // even when several copies in group pose have the same entity id.
    public void Owner(nint character, ushort index, uint entity, nint drawn, nint skeleton) {
        perDraw = true;
        Add((ulong)character);
        Add(index);
        Add(entity);
        Add((ulong)drawn);
        Add((ulong)skeleton);
        Add(human ? 1u : 0);
    }

    public void Slot(int slot, nint model, nint handle, ReadOnlySpan<byte> file, uint attributes, uint shapes, uint flags) {
        if (file.IsEmpty) return;
        any = true;
        bool hidden = human && slot < GearSlots && (flags & 1) == 0;
        if (perDraw) {
            Add((ulong)model);
            Add((ulong)handle);
        }
        Add((uint)slot);
        Add(file);
        Add(attributes);
        Add(shapes);
        Add(hidden ? 1u : 0);
        slots?.Add(new(slot, Encoding.UTF8.GetString(file), attributes, shapes, hidden));
    }

    public void Partial(int ordinal, PartialIdentity id, nint handle, ReadOnlySpan<byte> file, SkeletonInput? input) {
        if (ordinal == 0 && id.Bones > 0) body = true;
        if (perDraw) {
            Add((ulong)id.Skeleton);
            Add((ulong)handle);
            Add(id.Resource);
        }
        Add((uint)ordinal);
        Add((uint)id.Bones);
        if (handle != 0) Add(file);
        if (input != null) partials?.Add(new(ordinal, input));
    }

    public readonly ulong Signature => !any || !body ? 0 : hash == 0 ? 1 : hash;

    public readonly DrawSnapshot? Snapshot() => Signature == 0 || slots == null || partials == null
        ? null : new(race, [.. partials], [.. slots], Signature);

    void Add(ulong value) => hash = (hash ^ value) * 1099511628211;

    void Add(ReadOnlySpan<byte> text) {
        foreach (byte b in text) Add(b);
        Add((uint)text.Length);
    }
}
