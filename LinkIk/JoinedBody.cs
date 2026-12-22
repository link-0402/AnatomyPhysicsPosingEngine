using System.Numerics;

namespace LinkIk;

public sealed partial class BodyData {
    /// <summary>
    /// Skin and everything worn as one solid, piece 0: the outermost layer is what an arm meets. Outfits
    /// leave out most of the skin they cover, so neither closes the body alone. A piece in mode Ignore
    /// (hair, by the loader) stays out, a sheet takes part. Faces must be wound outward. A face wound the
    /// wrong way takes from the winding number around it instead of making the body unreliable.
    /// </summary>
    public BodyData Joined() {
        List<Triangle> all = [];
        for (int p = 0; p < pieces.Length; p++) {
            if (pieces[p].Mode == PieceMode.Ignore) continue;
            foreach (var t in faces[p]) {
                var a = positions[t.A];
                if (Vector3.Cross(positions[t.B] - a, positions[t.C] - a).LengthSquared() > 0) all.Add(t);
            }
        }
        return new(bones, positions, weights, [new("body")], [[.. all]], boneRegions, true) { hands = hands, apart = apart ?? this };
    }
}
