namespace LinkIk.Posing;

/// <summary>
/// What the solvers say when they refuse a bone, as the user may read it. The defaults use the bones' game names; a plugin puts its own
/// words and readable names here once, when it starts.
/// </summary>
public static class PosingText
{
    /// <summary>For a bone the skeleton lacks: the bone.</summary>
    public static Func<string, string> MissingBone { get; set; } = bone => $"This skeleton has no bone {bone}.";

    /// <summary>For a top a bone can't bend up to: who asks ("A drag"), the bone and the top.</summary>
    public static Func<string, string, string, string> WrongTop { get; set; } =
        (name, bone, top) => $"{name} lets {bone} bend up to {top}, which isn't above it below the body.";
}
