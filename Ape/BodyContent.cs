using System.Runtime.InteropServices;
using System.Security.Cryptography;

namespace Ape;

public sealed partial class BodyData {
    /// <summary>
    /// Stands for all that is built of this body at rest: its bones, skin, weights and pieces, bit by bit. Two bodies made
    /// of the same outfit have the same, one after the other or side by side. About a millisecond for a dressed one.
    /// </summary>
    internal UInt128 Content() {
        using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        void Add<T>(ReadOnlySpan<T> of) where T : unmanaged {
            // The length too: nothing may pass from one list into the next unseen.
            hash.AppendData(MemoryMarshal.AsBytes<int>([of.Length]));
            hash.AppendData(MemoryMarshal.AsBytes(of));
        }
        Add<int>([bones.Length, pieces.Length]);
        foreach (var bone in bones) {
            Add<int>([bone.Parent]);
            Add([bone.Reference]);
        }
        Add<int>(boneRegions);
        Add<System.Numerics.Vector3>(positions);
        Add<Influence>(influences);
        Add<int>(first);
        for (int p = 0; p < pieces.Length; p++) {
            Add<int>([(int)pieces[p].Mode, (int)pieces[p].Layer, reliable[p] ? 1 : 0]);
            Add<Triangle>(faces[p]);
        }
        Span<byte> all = stackalloc byte[SHA256.HashSizeInBytes];
        hash.GetHashAndReset(all);
        return MemoryMarshal.Read<UInt128>(all);
    }
}
