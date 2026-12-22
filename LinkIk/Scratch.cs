namespace LinkIk;

/// <summary>
/// The big lists and arrays of a measuring, handed out again for the next part and the next body: made anew they were over
/// 100 MB of garbage a person. What is taken goes back at the end of the Open it was taken in. One thread at a time.
/// </summary>
sealed class Scratch {
    abstract class Shelf {
        public int Used;
    }

    sealed class Lists<T> : Shelf {
        public readonly List<List<T>> All = [];
    }

    sealed class Arrays<T> : Shelf {
        public readonly List<T[]> All = [];
    }

    /// <summary>One array, cut up. Used can be more than its length: what didn't fit was made anew, and next time all of it fits.</summary>
    sealed class Block<T> : Shelf {
        public T[] All = [];
        public int Most;
    }

    readonly Dictionary<Type, Shelf> shelves = [];
    readonly List<(Shelf Shelf, int Count)> taken = [];
    byte[] file = [];

    /// <summary>For joining cloth into pieces.</summary>
    public readonly Dictionary<int, int> Welds = [];
    public readonly Dictionary<System.Numerics.Vector3, int> Places = [];

    public readonly struct Room(Scratch owner, int before) : IDisposable {
        public void Dispose() {
            for (int i = owner.taken.Count - 1; i >= before; i--) owner.taken[i].Shelf.Used -= owner.taken[i].Count;
            owner.taken.RemoveRange(before, owner.taken.Count - before);
        }
    }

    public Room Open() => new(this, taken.Count);

    /// <summary>An empty list.</summary>
    public List<T> List<T>() {
        var shelf = Take<Lists<T>>(1);
        if (shelf.Used > shelf.All.Count) shelf.All.Add([]);
        var list = shelf.All[shelf.Used - 1];
        list.Clear();
        return list;
    }

    /// <summary>An array at least that long. As far as asked for it is all zeros, as a new one.</summary>
    public T[] Array<T>(int length) {
        var shelf = Take<Arrays<T>>(1);
        if (shelf.Used > shelf.All.Count) shelf.All.Add([]);
        ref var array = ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(shelf.All)[shelf.Used - 1];
        if (array.Length < length) return array = new T[length];
        System.Array.Clear(array, 0, length);
        return array;
    }

    /// <summary>All zeros and exactly that long, a piece of one large array. For what is needed in many sizes.</summary>
    public ArraySegment<T> Piece<T>(int length) {
        var shelf = Take<Block<T>>(length);
        int from = shelf.Used - length;
        if (from == 0 && shelf.All.Length < shelf.Most) shelf.All = new T[shelf.Most];
        shelf.Most = Math.Max(shelf.Most, shelf.Used);
        if (shelf.Used > shelf.All.Length) return new T[length];
        var piece = new ArraySegment<T>(shelf.All, from, length);
        piece.AsSpan().Clear();
        return piece;
    }

    /// <summary>For the bytes of one file, until the next is asked for. Longer than asked.</summary>
    public byte[] File(int length) => file.Length >= length ? file : file = new byte[length + length / 4];

    TShelf Take<TShelf>(int count) where TShelf : Shelf, new() {
        if (!shelves.TryGetValue(typeof(TShelf), out var shelf)) shelves[typeof(TShelf)] = shelf = new TShelf();
        shelf.Used += count;
        taken.Add((shelf, count));
        return (TShelf)shelf;
    }
}
