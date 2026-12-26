using System.Numerics;
using System.Text;

namespace Ape.Game;

/// <summary>What a partial skeleton is known by from one frame to the next. The address is compared, never followed.</summary>
readonly record struct PartialIdentity(nint Skeleton, int Bones, uint Resource);

/// <summary>A character's bones at one moment. CharacterCapture.Pose fills it, the arrays are used again each frame.</summary>
public sealed class LivePose {
    readonly ReadOnlyMemory<Bone> prepared;
    readonly ulong signature;
    ulong lastDraw;
    long waitingSince;
    bool hadControls;

    /// <summary>For a CharacterBody or BodyMeasures.</summary>
    public LivePose() { }

    /// <summary>Prepare on a worker with the snapshot the outfit was read from. One per draw, even for a shared outfit.</summary>
    public LivePose(Outfit outfit, DrawSnapshot draw) {
        if (!Fits(outfit.Input, draw)) throw new ArgumentException("The outfit wasn't read from this draw.", nameof(draw));
        prepared = outfit.Bones;
        signature = draw.Signature;
        Bones = new Matrix4x4[prepared.Length];
        Map = outfit.Map!.Indices;
    }

    static bool Fits(OutfitInput input, DrawSnapshot draw) {
        if (draw.Signature == 0 || draw.Race != input.Race || draw.Slots.Length != input.Slots.Length ||
            draw.Partials is not [{ Ordinal: 0 }, ..] || !input.SameSkeleton(draw.Partials)) return false;
        for (int i = 0; i < draw.Slots.Length; i++) {
            var (slot, model, _) = input.Slots[i];
            if (draw.Slots[i] != new CapturedSlot(slot, model.File, model.Attributes, model.Shapes, model.Hidden)) return false;
        }
        return true;
    }

    internal bool Matches(Outfit outfit, ulong current, bool controls, long now) =>
        Ready(current == signature ? current : 0, controls, now) && Body == null && prepared.Equals(outfit.Bones);

    // The first frame with animation controls can still be the bind pose.
    internal bool Ready(ulong draw, bool controls, long now) {
        bool same = draw == lastDraw && controls == hadControls;
        if (!same) waitingSince = now;
        (lastDraw, hadControls) = (draw, controls);
        // A readable skeleton can stay still indefinitely.
        return draw != 0 && same && (controls || now - waitingSince >= 1000);
    }

    // Check the local reference, including the anchors repeated by an extra partial.
    internal static bool SameBone(SkeletonInput expected, int bone, ReadOnlySpan<byte> name, int parent, in BoneTransform rest) {
        if (expected.Parents[bone] != parent || expected.Reference[bone] != rest) return false;
        string text = expected.Bones[bone];
        if (Ascii.IsValid(name)) return Ascii.Equals(name, text);
        foreach (var rune in text.EnumerateRunes()) {
            if (Rune.DecodeFromUtf8(name, out var actual, out int used) != System.Buffers.OperationStatus.Done || actual != rune) return false;
            name = name[used..];
        }
        return name.IsEmpty;
    }

    /// <summary>
    /// Model space, in the order of the body's Bones. Where only some were asked for, the others hold anything.
    /// </summary>
    public Matrix4x4[] Bones { get; private set; } = [];
    /// <summary>Model space to world: scale, turn, place.</summary>
    public Matrix4x4 World { get; internal set; } = Matrix4x4.Identity;

    /// <summary>The bones of the body it was last asked for, the body's own array.</summary>
    internal Bone[]? Body { get; private set; }
    internal List<PartialIdentity> Partials { get; } = [];
    /// <summary>Where the game has each of the body's bones, null when these skeletons aren't the body's.</summary>
    internal (int Partial, int Bone)[]? Map { get; private set; }

    /// <summary>The body was tried on the skeletons the character has now, and they aren't its own.</summary>
    internal bool Misfit(Bone[] body) => Body == body && Map == null;

    internal void Fit(Bone[] body, (int Partial, int Bone)[]? map) {
        (Body, Map) = (body, map);
        if (map != null && Bones.Length != map.Length) Bones = new Matrix4x4[map.Length];
    }
}
