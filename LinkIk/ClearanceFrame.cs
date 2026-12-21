using System.Numerics;

namespace LinkIk;

/// <summary>One actor's model pose and placement. Supply actors in the original order.</summary>
public readonly record struct PoseInput(int Actor, Matrix4x4[] Model, Vector3 RootScale, Matrix4x4 Root);

/// <summary>
/// Owns reusable pose buffers for a fixed set of actors. Snapshot and its poses are borrowed
/// until the next Bind. Finish all reads before writing. Rebind the live providers after Bind.
/// </summary>
public sealed class ClearanceFrame {
    public BodySnapshot Snapshot { get; }

    public ClearanceFrame(BodySnapshot initial) {
        if (!initial.IsComplete) throw new ArgumentException("Expected a complete initial scene.");
        Snapshot = new BodySnapshot(initial.Stamp, initial.Time, initial.Stage, initial.Bodies.ToArray());
    }

    /// <summary>Copy all model matrices without allocating. A missing actor invalidates the entire frame.</summary>
    public bool Bind(ReadOnlySpan<PoseInput> inputs, long stamp = 0, double time = 0, string stage = "pose") {
        var bodies = Snapshot.Bodies;
        bool complete = inputs.Length == bodies.Length;
        for (int i = 0; complete && i < bodies.Length; i++) {
            ref readonly var input = ref inputs[i];
            var pose = bodies[i];
            pose.Set(input.Model, input.RootScale, input.Root);
            complete = pose.Actor == input.Actor && pose.IsComplete;
        }
        Snapshot.Advance(stamp, time, stage, complete);
        return complete;
    }
}
