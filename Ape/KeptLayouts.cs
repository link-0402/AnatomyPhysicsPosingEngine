namespace Ape;

/// <summary>
/// The layouts used last, by what they were built of. A character that is redrawn, changes zone or dresses back is a new
/// body with the same skin: building that again is most of what an arm costs the processor. Any thread.
/// </summary>
static class KeptLayouts {
    /// <summary>One or two MB each. More than the bodies a plugin has around at once.</summary>
    internal const int Most = 12;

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
        lock (Kept) {
            Kept.RemoveAll(k => k.Of == of); // (two threads may have built the same)
            if (Kept.Count == Most) Kept.RemoveAt(0);
            Kept.Add((of, layout));
        }
    }
}
