namespace Ape;

/// <summary>
/// Draw identifies one occupant and draw, zero while undrawn. Files changes on replacement under the same paths.
/// Publish the answer's version once resolved. Binding and eviction leave it unchanged.
/// </summary>
public readonly record struct OutfitVersion(ulong Draw, ulong Files) {
    public ulong Files { get; } = Files;
    /// <summary>The resolved input and file changes, shared across draws. Zero while resolving.</summary>
    public ulong Content { get; private init; }

    internal OutfitVersion Resolve(ulong signature) {
        ulong content = (signature ^ Files) * 1099511628211;
        return this with { Content = content == 0 ? 1 : content };
    }
}

public enum OutfitState : byte { Pending, Ready, Failed }

/// <summary>One plugin's outfit owner. Both calls run on the frame thread and return immediately.</summary>
public interface IOutfitSource {
    /// <summary>A lookup of the current version, including while its reading is pending. Keep it after eviction.</summary>
    OutfitVersion Current(nint character);
    /// <summary>Request measures, and a skin if hits are wanted. A pending request can be asked again next frame.</summary>
    OutfitAnswer Acquire(nint character, bool hits);
}

/// <summary>
/// A pending request, a failure, or work ready for the crowd's reading thread. The owner can let go of an
/// outfit as soon as it hands it over. For measures alone it can hand over BodyReader.PrepareMeasures instead.
/// </summary>
public readonly struct OutfitAnswer {
    readonly Outfit? outfit;
    readonly BodyReader? reader;
    readonly OutfitInput? input;
    public OutfitState State => Failure != null ? OutfitState.Failed :
        outfit != null || input != null ? OutfitState.Ready : OutfitState.Pending;
    public OutfitVersion Version { get; }
    public string? Failure { get; }

    public static OutfitAnswer Pending => default;
    public static OutfitAnswer Failed(OutfitVersion version, string reason) => new(version, reason);
    public static OutfitAnswer Ready(OutfitVersion version, Outfit outfit) => new(version, outfit);

    OutfitAnswer(OutfitVersion version, string reason) => (Version, Failure) = (version, reason);
    OutfitAnswer(OutfitVersion version, Outfit outfit) => (Version, this.outfit) = (version.Resolve(outfit.Signature), outfit);
    internal OutfitAnswer(OutfitVersion version, BodyReader reader, OutfitInput input) =>
        (Version, this.reader, this.input) = (version.Resolve(input.Signature()), reader, input);

    internal HitReading Read(Make what, Scratch buffers) {
        using var _ = buffers.Open();
        if (outfit != null) return outfit.Read(what, buffers);
        if (reader != null) return reader.Measure(input!, what, buffers);
        throw new InvalidOperationException(Failure ?? "The outfit isn't ready.");
    }
}
