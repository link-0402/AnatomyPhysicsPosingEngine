using System.Buffers;
using System.Collections;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Ape;

/// <summary>
/// A list in borrowed memory, for the work of a build that is over when it is: grown like any other it would leave twice
/// its size behind, tens of megabytes a body. Dispose gives the memory back and leaves the list empty. Never disposed it is only a list.
/// </summary>
public sealed class PooledList<T> : IReadOnlyList<T>, IDisposable where T : unmanaged {
    Rented<T> room;
    int count;

    public PooledList(int capacity = 0) => room = capacity > 0 ? Rented<T>.Unset(capacity) : default;

    public int Count => count;
    public T this[int index] {
        get => (uint)index < (uint)count ? room[index] : throw new ArgumentOutOfRangeException(nameof(index));
        set {
            if ((uint)index >= (uint)count) throw new ArgumentOutOfRangeException(nameof(index));
            room[index] = value;
        }
    }

    /// <summary>What is in it. Good until the next Add.</summary>
    public Span<T> Span => room.Span[..count];

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Add(T item) {
        if (count == room.Length) Grow(count + 1);
        room[count++] = item;
    }

    public void AddRange(ReadOnlySpan<T> more) {
        if (more.Length > room.Length - count) Grow(count + more.Length);
        more.CopyTo(room.Span[count..]);
        count += more.Length;
    }

    public T[] ToArray() => Span.ToArray();

    /// <summary>Empty, its memory kept for the next use.</summary>
    public void Clear() => count = 0;

    /// <summary>Only its first so many.</summary>
    public void Cut(int to) => count = Math.Min(count, to);

    public void Dispose() {
        var old = room;
        (room, count) = (default, 0);
        old.Dispose();
    }

    void Grow(int least) {
        var old = room;
        room = Rented<T>.Unset(Math.Max(least, Math.Max(16, old.Length * 2)));
        old.Span[..count].CopyTo(room.Span);
        old.Dispose();
    }

    public IEnumerator<T> GetEnumerator() {
        for (int i = 0; i < count; i++) yield return room[i];
    }

    IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();
}

/// <summary>A dictionary in borrowed memory, which only grows. What is in it stays in the order it was added.</summary>
sealed class PooledMap<TKey, TValue> : IDisposable where TKey : unmanaged, IEquatable<TKey> where TValue : unmanaged {
    public struct Entry {
        public TKey Key;
        public TValue Value;
        internal int Next;
    }

    readonly PooledList<Entry> entries;
    Rented<int> heads;

    public PooledMap(int capacity = 0) {
        entries = new(capacity);
        heads = new(Heads(capacity), -1);
    }

    static int Heads(int capacity) => (int)System.Numerics.BitOperations.RoundUpToPowerOf2((uint)Math.Max(capacity, 16));

    public int Count => entries.Count;
    public Span<Entry> Entries => entries.Span;

    /// <summary>The place of a key in Entries, or -1.</summary>
    public int Find(TKey key) {
        var all = entries.Span;
        int i = heads[Slot(key, heads.Length)];
        while (i >= 0 && !all[i].Key.Equals(key)) i = all[i].Next;
        return i;
    }

    public TValue Get(TKey key, TValue missing) => Find(key) is >= 0 and var i ? entries.Span[i].Value : missing;

    /// <summary>A key's value, added as nothing when it wasn't there. Good until the next one.</summary>
    public ref TValue At(TKey key, out bool known) {
        int i = Find(key);
        known = i >= 0;
        if (!known) {
            if (entries.Count == heads.Length) Grow();
            ref int head = ref heads[Slot(key, heads.Length)];
            i = entries.Count;
            entries.Add(new() { Key = key, Next = head });
            head = i;
        }
        return ref entries.Span[i].Value;
    }

    public void Clear() {
        entries.Clear();
        heads.Span.Fill(-1);
    }

    public void Dispose() {
        entries.Dispose();
        heads.Dispose();
        heads = default;
    }

    void Grow() {
        int length = heads.Length * 2;
        heads.Dispose();
        heads = new(length, -1);
        var all = entries.Span;
        for (int i = 0; i < all.Length; i++) {
            ref int head = ref heads[Slot(all[i].Key, length)];
            (all[i].Next, head) = (head, i);
        }
    }

    static int Slot(TKey key, int length) {
        uint hash = (uint)key.GetHashCode() * 2654435769u;
        return (int)((hash ^ hash >> 15) & (uint)(length - 1));
    }
}

/// <summary>
/// A borrowed array for one build, zeros as a new one. All of them share the pool's bytes, whatever they hold: a pool for each
/// type is empty again a minute after a build, and the next one would make every size of every type anew.
/// </summary>
readonly struct Rented<T> : IDisposable where T : unmanaged {
    readonly byte[]? bytes;
    public readonly int Length;

    Rented(byte[] bytes, int length) => (this.bytes, Length) = (bytes, length);

    public Rented(int length) {
        this = Unset(length, true);
        Span.Clear();
    }

    public Rented(int length, T fill) {
        this = Unset(length, true);
        Span.Fill(fill);
    }

    /// <summary>With whatever was in it, and as long as its memory goes unless it must be exact.</summary>
    public static Rented<T> Unset(int length, bool exact = false) {
        var bytes = ArrayPool<byte>.Shared.Rent(checked(length * Unsafe.SizeOf<T>()));
        return new(bytes, exact ? length : bytes.Length / Unsafe.SizeOf<T>());
    }

    public ref T this[int index] {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get {
            if ((uint)index >= (uint)Length) Outside();
            return ref Unsafe.Add(ref Unsafe.As<byte, T>(ref MemoryMarshal.GetArrayDataReference(bytes!)), index);
        }
    }

    static void Outside() => throw new IndexOutOfRangeException();

    public Span<T> Span => MemoryMarshal.Cast<byte, T>(bytes.AsSpan())[..Length];

    public void Dispose() {
        if (bytes is { Length: > 0 }) ArrayPool<byte>.Shared.Return(bytes);
    }
}
