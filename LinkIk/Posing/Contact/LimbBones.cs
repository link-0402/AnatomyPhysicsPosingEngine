namespace LinkIk.Posing;

/// <summary>
/// The bones that go with a limb: what a body leaves out of itself while that limb is moved over it. An arm from the upper arm down with the
/// shoulder pad, a leg from the thigh down with the skirt that hangs over it, the head with the neck; for any other bone, it and what hangs from
/// it. Pure.
/// </summary>
public static class LimbBones
{
    /// <summary>The limb <paramref name="bone"/> belongs to, by index into <paramref name="skeleton"/>.</summary>
    public static IReadOnlySet<int> Of(PoseRig skeleton, int bone)
    {
        var bones = skeleton.Bones;
        Func<string, bool> top = name => name == bones[bone].Name;
        for (var b = bone; b >= 0; b = bones[b].Parent)
        {
            var (name, side) = (bones[b].Name, bones[b].Name[^Math.Min(2, bones[b].Name.Length)..]);
            if (name.StartsWith("j_ude_a", StringComparison.Ordinal) || name.StartsWith("n_hkata", StringComparison.Ordinal))
                top = other => other == "j_ude_a" + side || other == "n_hkata" + side;
            else if (name.StartsWith("j_asi_a", StringComparison.Ordinal))
                top = other => other == "j_asi_a" + side || other.StartsWith("j_sk_", StringComparison.Ordinal);
            else if (name == "j_kubi" || name == PinChains.Head)
                top = other => other is "j_kubi" or PinChains.Head;
            else
                continue;
            break;
        }
        var limb = new HashSet<int>();
        // Parents come before their children.
        for (var b = 0; b < bones.Length; b++)
            if (bones[b].Parent >= 0 && limb.Contains(bones[b].Parent) || top(bones[b].Name))
                limb.Add(b);
        return limb;
    }

    /// <summary><see cref="Of(PoseRig, int)"/> by name.</summary>
    public static IReadOnlySet<int> Of(PoseRig skeleton, string bone) =>
        Of(skeleton, MotionMath.Index(skeleton).TryGetValue(bone, out var found) ? found : throw MotionMath.Missing(bone));

    /// <summary>The names of <see cref="Of(PoseRig, string)"/>, for <see cref="ContactBody.Exclude"/>.</summary>
    public static IReadOnlySet<string> Names(PoseRig skeleton, string bone) =>
        Of(skeleton, bone).Select(b => skeleton.Bones[b].Name).ToHashSet(StringComparer.Ordinal);
}
