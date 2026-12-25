using System.Collections.Concurrent;
using System.Collections.Immutable;

namespace Ape.Posing;

/// <summary>One bone of a <see cref="PoseRig"/>: its name, its parent's index (-1 for a root) and its rest transform under its parent.</summary>
public readonly record struct RigBone(string Name, short Parent, MotionTransform Reference);

/// <summary>
/// All the posing solvers need of a skeleton: bone names, parents before their children, and the rest pose in local space (the skeleton's
/// own, not one scaled by Customize+). Make one per skeleton and keep it, as it keeps what the solvers work out from it. Any thread.
/// </summary>
public sealed class PoseRig(string name, ImmutableArray<RigBone> bones)
{
    // Made when first asked for: some solves build a small rig of their own that never needs them.
    private ConcurrentDictionary<string, float>? elbowBends;
    private ConcurrentDictionary<string, ArmChain?>? armChains;
    private ConcurrentDictionary<string, PalmRig?>? palms;
    private ConcurrentDictionary<string, ArmBones?>? arms;

    public string Name { get; } = name;

    public ImmutableArray<RigBone> Bones { get; } = bones;

    /// <summary>Every bone's model-space transform in the rest pose: a new array each time.</summary>
    public MotionTransform[] RestModel() => MotionMath.ModelSpace(this, Bones.Select(bone => bone.Reference).ToArray());

    /// <summary>The rest pose's elbow bends by side (<see cref="JointLimits.For"/>), asked for with every forearm.</summary>
    internal ConcurrentDictionary<string, float> ElbowBends => LazyInitializer.EnsureInitialized(ref elbowBends, static () => new(StringComparer.Ordinal));

    /// <summary>The whole-arm chains by hand (<see cref="ArmReachSolver.Chain"/>); null for a hand without one.</summary>
    internal ConcurrentDictionary<string, ArmChain?> ArmChains => LazyInitializer.EnsureInitialized(ref armChains, static () => new(StringComparer.Ordinal));

    /// <summary>The palms by hand (<see cref="PalmRig.For"/>); null for a hand without one.</summary>
    internal ConcurrentDictionary<string, PalmRig?> Palms => LazyInitializer.EnsureInitialized(ref palms, static () => new(StringComparer.Ordinal));

    /// <summary>The arms by hand (<see cref="ArmBones.For"/>); null for a hand without one.</summary>
    internal ConcurrentDictionary<string, ArmBones?> Arms => LazyInitializer.EnsureInitialized(ref arms, static () => new(StringComparer.Ordinal));
}
