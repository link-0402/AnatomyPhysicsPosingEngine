namespace Ape;

/// <summary>
/// The layouts used last, by what they were built of. A character that is redrawn, changes zone or dresses back is a new
/// body with the same skin: building that again is most of what an arm costs the processor. Any thread.
/// </summary>
static class KeptLayouts {
    /// <summary>Also limit the arrays kept for very fine spacings.</summary>
    internal const int Most = 12;
    const long Budget = 32L << 20;

    /// <summary>The one asked for last at the end.</summary>
    static readonly List<((UInt128 Content, float Spacing) Of, PointLayout Layout)> Kept = [];

    public static PointLayout? Find((UInt128 Content, float Spacing) of) {
        lock (Kept) {
            int at = Kept.FindIndex(k => k.Of == of);
            if (at < 0) return null;
            var found = Kept[at];
            Kept.RemoveAt(at);
            Kept.Add(found);
            return found.Layout;
        }
    }

    /// <summary>For a bench or a test that wants to see one built.</summary>
    internal static void Clear() {
        lock (Kept) Kept.Clear();
    }

    public static void Keep((UInt128 Content, float Spacing) of, PointLayout layout) {
        long bytes = Bytes(layout);
        if (bytes > Budget) return;
        lock (Kept) {
            Kept.RemoveAll(k => k.Of == of); // (two threads may have built the same)
            long total = bytes + Kept.Sum(k => Bytes(k.Layout));
            while (Kept.Count >= Most || total > Budget) {
                total -= Bytes(Kept[0].Layout);
                Kept.RemoveAt(0);
            }
            Kept.Add((of, layout));
        }
    }

    static long Bytes(PointLayout layout) {
        static long Size<T>(T[] a) where T : unmanaged => a.LongLength * System.Runtime.CompilerServices.Unsafe.SizeOf<T>();
        static long Points(PointLayout.Rigged p) => Size(p.First) + Size(p.Bone) + Size(p.At) + Size(p.Way);
        return Points(layout.Samples) + Points(layout.Guards) + Size(layout.Patches) + Size(layout.Ball) + Size(layout.Depth) + Size(layout.Bones);
    }
}
