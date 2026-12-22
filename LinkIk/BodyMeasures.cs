namespace LinkIk;

/// <summary>
/// What was measured on a body, and what it takes to pose it, without the body: about a tenth of a megabyte where a body is
/// 1 to 14. For whoever keeps many people. Any thread.
/// </summary>
public sealed class BodyMeasures {
    readonly IReadOnlyDictionary<string, int> byName;

    /// <summary>The skeleton's: 801 for a Miqo'te woman.</summary>
    public ushort Race { get; }
    /// <summary>The body's, in its order.</summary>
    public Bone[] Bones { get; }
    public BodyShape Shape { get; }
    public BodyParts Parts { get; }
    /// <summary>The bones that Shape's and Parts' spots go with, indices into Bones in rising order: about a fifth of all.</summary>
    public int[] Needed { get; }
    /// <summary>As the body's: what couldn't be read, for a person to see.</summary>
    public string[] Problems { get; }
    /// <summary>As the body's: false when a file couldn't be read.</summary>
    public bool Whole { get; }

    internal BodyMeasures(CharacterBody body, BodyShape shape, BodyParts parts) {
        (Race, Bones, byName, Shape, Parts, Problems, Whole) = (body.Race, body.Bones, body.ByName, shape, parts, body.Problems, body.Whole);
        Needed = NeededBy([.. shape.Spots(), .. parts.Spots()]);
    }

    /// <summary>The bone's index, or -1.</summary>
    public int BoneNamed(string name) => byName.GetValueOrDefault(name, -1);

    /// <summary>
    /// The bones these spots go with, indices in rising order, to pose only them. A ball or a ring goes with its Middle, an
    /// opening's width with all of its Left and Right.
    /// </summary>
    public static int[] NeededBy(params ReadOnlySpan<BodySpot> spots) {
        var bones = new SortedSet<int>();
        foreach (var spot in spots)
            for (int i = 0; i < spot.BoneCount; i++) bones.Add(spot.BoneAt(i));
        bones.Remove(-1);
        return [.. bones];
    }
}
