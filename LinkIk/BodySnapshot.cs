using System.Numerics;

namespace LinkIk;

/// <summary>One actor's final model transforms, including any candidate overrides, for this query stage.</summary>
public sealed class BodyPose {
    readonly Matrix4x4[] model, skin;
    public int Actor { get; }
    public BodyData Body { get; }
    public ReadOnlySpan<Matrix4x4> Model => model;
    /// <summary>Rest model to common space per bone, including the inverse bind.</summary>
    public ReadOnlySpan<Matrix4x4> Skin => skin;
    public Vector3 RootScale { get; private set; }
    public Matrix4x4 ModelToWorld { get; private set; }
    public bool IsComplete { get; private set; }

    internal BodyPose(BodyPose source) {
        Actor = source.Actor;
        Body = source.Body;
        RootScale = source.RootScale;
        ModelToWorld = source.ModelToWorld;
        model = (Matrix4x4[])source.model.Clone();
        skin = (Matrix4x4[])source.skin.Clone();
        IsComplete = source.IsComplete;
    }

    /// <summary>Root is a rigid placement in the shared metre frame. Scale is applied before placement.</summary>
    public BodyPose(int actor, BodyData body, Matrix4x4[] model, Vector3 rootScale, Matrix4x4 root) {
        Actor = actor;
        Body = body;
        this.model = new Matrix4x4[body.Bones.Length];
        skin = new Matrix4x4[body.Bones.Length];
        Set(model, rootScale, root);
    }

    internal void Set(ReadOnlySpan<Matrix4x4> model, Vector3 rootScale, Matrix4x4 root) {
        IsComplete = false;
        var body = Body;
        RootScale = rootScale;
        ModelToWorld = Matrix4x4.CreateScale(rootScale) * root;
        if (body.Pieces.IsEmpty || model.Length != body.Bones.Length || !BodyData.ValidTransform(ModelToWorld))
            return;
        // Capsule radii use RootScale, so reject extra scale or shear hidden in the placement.
        var gram = root * Matrix4x4.Transpose(root);
        if (!(MathF.Abs(gram.M11 - 1) + MathF.Abs(gram.M22 - 1) + MathF.Abs(gram.M33 - 1)
            + MathF.Abs(gram.M12) + MathF.Abs(gram.M13) + MathF.Abs(gram.M23) < 1e-5f)) return;
        model.CopyTo(this.model);
        for (int i = 0; i < skin.Length; i++) {
            if (!BodyData.ValidTransform(model[i])) return;
            skin[i] = body.InverseBind[i] * model[i] * ModelToWorld;
        }
        IsComplete = true;
    }

    internal Vector3 Blend(int vertex) {
        Vector3 p = default;
        foreach (var w in Body.Weights(vertex))
            p += w.Weight * Vector3.Transform(Body.Positions[vertex], skin[w.Bone]);
        return p;
    }
}

/// <summary>Public snapshots are frozen. A ClearanceFrame lends a snapshot only until its next Bind.</summary>
public sealed class BodySnapshot {
    readonly BodyPose[] bodies;
    public ReadOnlySpan<BodyPose> Bodies => bodies;
    public long Stamp { get; private set; }
    public double Time { get; private set; }
    public string Stage { get; private set; }
    public bool IsComplete { get; private set; }
    internal int Revision { get; private set; }

    internal void Advance(long stamp, double time, string stage, bool complete) {
        Stamp = stamp;
        Time = time;
        Stage = stage;
        IsComplete = complete;
        Revision++;
    }

    public BodySnapshot(params BodyPose[] bodies) : this(0, 0, "pose", bodies) { }

    /// <summary>Supply every expected actor. Set complete to false if one is stale or missing.</summary>
    public BodySnapshot(long stamp, double time, string stage, BodyPose[] bodies, bool complete = true) {
        Stamp = stamp;
        Time = time;
        Stage = stage;
        // A caller can pass poses borrowed from a reusable frame. Own their buffers here.
        this.bodies = Array.ConvertAll(bodies, pose => new BodyPose(pose));
        var actors = new HashSet<int>();
        IsComplete = complete && bodies.Length > 0 &&
            bodies.All(pose => pose.IsComplete && actors.Add(pose.Actor));
    }
}
