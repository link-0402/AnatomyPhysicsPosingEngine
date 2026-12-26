namespace Ape;

/// <summary>
/// Signature identifies one occupant, draw and set of resolved files. Change it on replacement, even under
/// the same paths. Zero while undrawn. Revision is Outfit.Revision, zero before binding or for measures alone.
/// </summary>
public readonly record struct OutfitVersion(ulong Signature, long Revision);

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
    public static OutfitAnswer Ready(ulong signature, Outfit outfit) => new(signature, outfit);

    OutfitAnswer(OutfitVersion version, string reason) => (Version, Failure) = (version, reason);
    OutfitAnswer(ulong signature, Outfit outfit) => (Version, this.outfit) = (new(signature, outfit.Revision), outfit);
    internal OutfitAnswer(ulong signature, BodyReader reader, OutfitInput input) =>
        (Version, this.reader, this.input) = (new(signature, 0), reader, input);

    internal HitReading Read(Make what) {
        if (outfit != null) return outfit.Read(what);
        if (reader != null) return reader.Measure(input!, what, true);
        throw new InvalidOperationException(Failure ?? "The outfit isn't ready.");
    }
}
