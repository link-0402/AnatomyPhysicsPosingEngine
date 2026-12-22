namespace LinkIk;

public sealed partial class BodyData {
    /// <summary>The regions <see cref="ArmRegions"/> gives, for a query to leave an arm out.</summary>
    public const int Trunk = 0, LeftArm = 1, RightArm = 2;

    /// <summary>
    /// Each arm as a region of its own: the upper arm, every bone below it, and the shoulder, elbow and wrist
    /// helpers of that side. The collarbones stay with the trunk.
    /// </summary>
    public static int[] ArmRegions(ReadOnlySpan<Bone> bones) {
        var regions = new int[bones.Length];
        for (int b = 0; b < bones.Length; b++) {
            regions[b] = Named(bones[b].Name);
            for (int a = bones[b].Parent, depth = 0; a >= 0 && regions[b] == Trunk && depth < bones.Length; a = bones[a].Parent, depth++)
                if (bones[a].Name is "j_ude_a_l" or "j_ude_a_r") regions[b] = Named(bones[a].Name);
        }
        return regions;

        static int Named(string bone) => bone switch {
            "j_ude_a_l" or "n_hkata_l" or "n_hhiji_l" or "n_hte_l" => LeftArm,
            "j_ude_a_r" or "n_hkata_r" or "n_hhiji_r" or "n_hte_r" => RightArm,
            _ => Trunk,
        };
    }

    // Right and left, when the character they are measured on is known.
    HandShape?[]? hands;
    // What this one was joined from: it still tells skin from cloth.
    BodyData? apart;

    /// <summary>A hand's measures: from the whole character if this body was read from one, else from this mesh. Null: no hand.</summary>
    internal HandShape? HandOf(bool left) => hands != null ? hands[left ? 1 : 0] : HandShape.Measure(apart ?? this, left);

    internal static BodyData? From(CharacterBody body, SurfaceMesh surface) {
        var faces = new List<Triangle>();
        for (int t = 0; t < surface.TriCount; t++) {
            int a = surface.Tri[t * 3];
            if (body.Meshes[surface.Model[a]].Cover is Cover.Hair or Cover.Lashes or Cover.Eyes or Cover.Mouth) continue;
            // What dangles from an ear gives way to an arm, as hair does.
            int main = a * CharacterBody.Slots;
            for (int k = main + 1; k < (a + 1) * CharacterBody.Slots; k++)
                if (surface.Weights[k] > surface.Weights[main]) main = k;
            if (body.Bones[surface.Bones[main]].Name.StartsWith("j_ex_earring", StringComparison.Ordinal)) continue;
            faces.Add(new(a, surface.Tri[t * 3 + 1], surface.Tri[t * 3 + 2]));
        }
        if (faces.Count == 0) return null;
        var weights = new Influence[surface.Rest.Length][];
        for (int v = 0; v < weights.Length; v++) {
            var used = new List<Influence>(4);
            for (int k = v * CharacterBody.Slots; k < (v + 1) * CharacterBody.Slots; k++)
                if (surface.Weights[k] > 0) used.Add(new(surface.Bones[k], surface.Weights[k]));
            weights[v] = [.. used];
        }
        return new(body.Bones, surface.Rest, weights, [new("body")], [[.. faces]], ArmRegions(body.Bones), true) {
            hands = [body.Hand(false), body.Hand(true)],
        };
    }
}
