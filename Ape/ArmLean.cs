using System.Numerics;

namespace Ape;

/// <summary>
/// The spine turned, in degrees: forward, to the left, and over to the left side. Shared out over its three joints, everything
/// above a joint goes with it. In model space, which has Y up and Z ahead.
/// </summary>
public readonly record struct TrunkLean(float Pitch, float Yaw, float Roll) {
    /// <summary>The joints in the order they are turned, each about where it is by then.</summary>
    public static ReadOnlySpan<string> Joints => names;
    static readonly string[] names = ["j_sebo_a", "j_sebo_b", "j_sebo_c"];
    static readonly float[] shares = [.4f, .35f, .25f];

    public float Size => MathF.Sqrt(Pitch * Pitch + Yaw * Yaw + Roll * Roll);

    /// <summary>What a joint turns.</summary>
    public Quaternion Turn(int joint) {
        float share = shares[joint] * ArmRig.Degree;
        return Quaternion.CreateFromAxisAngle(Vector3.UnitY, Yaw * share) * Quaternion.CreateFromAxisAngle(Vector3.UnitX, Pitch * share)
            * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -Roll * share);
    }

    public static TrunkLean operator -(TrunkLean a, TrunkLean b) => new(a.Pitch - b.Pitch, a.Yaw - b.Yaw, a.Roll - b.Roll);
    public static TrunkLean operator +(TrunkLean a, TrunkLean b) => new(a.Pitch + b.Pitch, a.Yaw + b.Yaw, a.Roll + b.Roll);
    public static TrunkLean operator *(TrunkLean a, float by) => new(a.Pitch * by, a.Yaw * by, a.Roll * by);
}

/// <summary>
/// Finds how the trunk has to go for a hand to get to a spot that no arm holds from where the shoulder is: the smallest lean with an
/// arm that keeps out of everybody, and that does not push the one leaning into the others. It is a whole arm search for every
/// lean it tries, tens to hundreds of milliseconds: for a worker thread, on copies of the poses. It has a frame and a surface
/// of its own for that. One call at a time.
/// </summary>
public sealed class ArmLean {
    const float Deeper = .01f;          // metres the trunk may be in another body, or as deep as it is upright
    const float ArmDeep = .03f;     // metres an arm may be in a body to count here: one deeper is no reason to lean, and one to
    const float Along = .5f;            // how much a degree away from the lean there is counts, next to one of the lean itself
    const int Skin = 400;               // points of the trunk's own skin that are looked at for that
    static readonly TrunkLean[] leans = [.. from pitch in new[] { -20, -10, 0, 10, 20, 30 } from yaw in new[] { -45, -30, -15, 0, 15, 30, 45 }
                                            from roll in new[] { -15, 0, 15 } select new TrunkLean(pitch, yaw, roll)];

    readonly ClearanceFrame frame;
    readonly PointSurface surface;
    readonly ArmRig[] rigs;
    readonly BodyData body;
    readonly int actor;
    readonly int[] skin;
    readonly Part[] all;
    // Per joint of the spine: itself and every bone that hangs from it.
    readonly int[] joints = new int[TrunkLean.Joints.Length];
    readonly int[][] above = new int[TrunkLean.Joints.Length][];

    /// <summary>One hand and what it is asked for.</summary>
    /// <param name="Rig">0 or 1: which of the rigs.</param>
    public readonly record struct Hand(int Rig, ArmAsk Ask);

    /// <param name="scene">The one who leans comes first. Any pose will do.</param>
    /// <param name="rigs">Arms of the one who leans, whose body has <see cref="BodyData.ArmRegions"/>.</param>
    public ArmLean(BodySnapshot scene, params ArmRig[] rigs) {
        frame = new(scene);
        surface = new(frame.Snapshot);
        this.rigs = rigs;
        var pose = frame.Snapshot.Bodies[0];
        (body, actor) = (pose.Body, pose.Actor);
        for (int j = 0; j < joints.Length; j++) {
            joints[j] = -1;
            for (int b = 0; b < body.Bones.Length && joints[j] < 0; b++) if (body.Bones[b].Name == TrunkLean.Joints[j]) joints[j] = b;
            if (joints[j] < 0) throw new ArgumentException($"The body has no {TrunkLean.Joints[j]}.", nameof(scene));
            above[j] = Above(joints[j]);
        }
        var trunk = new List<int>();
        var regions = new HashSet<int>();
        var up = above[0].ToHashSet();
        // Only what the body is made of: the corners of its hair are still there.
        var used = new SortedSet<int>();
        for (int p = 0; p < body.Pieces.Length; p++) foreach (var t in body.Faces(p)) used.UnionWith([t.A, t.B, t.C]);
        foreach (int v in used) {
            var most = new Influence(0, 0);
            foreach (var w in body.Weights(v)) if (w.Weight > most.Weight) most = w;
            regions.Add(body.BoneRegions[most.Bone]);
            if (body.BoneRegions[most.Bone] == 0 && up.Contains(most.Bone)) trunk.Add(v);
        }
        int every = Math.Max(1, trunk.Count / Skin);
        skin = [.. trunk.Where((_, i) => i % every == 0)];
        all = [.. from r in regions from p in Enumerable.Range(0, body.Pieces.Length) select new Part(actor, p, r)];
    }

    int[] Above(int joint) {
        var list = new List<int>();
        for (int b = 0; b < body.Bones.Length; b++)
            for (int a = b; a >= 0; a = body.Bones[a].Parent)
                if (a == joint) {
                    list.Add(b);
                    break;
                }
        return [.. list];
    }

    /// <summary>Turns the trunk of a pose. Bones without a parent, as a face's in the game, stay: see <paramref name="hung"/>.</summary>
    /// <param name="hung">For such a bone the one it goes with, else -1. May be empty.</param>
    public void Apply(TrunkLean by, Span<Matrix4x4> model, ReadOnlySpan<int> hung = default) {
        for (int j = 0; j < joints.Length; j++) Turned(j, by.Turn(j), model, hung);
    }

    /// <summary>Takes a lean off again.</summary>
    public void Undo(TrunkLean by, Span<Matrix4x4> model, ReadOnlySpan<int> hung = default) {
        for (int j = joints.Length - 1; j >= 0; j--) Turned(j, Quaternion.Conjugate(by.Turn(j)), model, hung);
    }

    void Turned(int j, Quaternion turn, Span<Matrix4x4> model, ReadOnlySpan<int> hung) {
        var at = model[joints[j]].Translation;
        var move = Matrix4x4.CreateTranslation(-at) * Matrix4x4.CreateFromQuaternion(turn) * Matrix4x4.CreateTranslation(at);
        foreach (int b in above[j]) model[b] = Moved(model[b], move);
        for (int b = 0; b < hung.Length; b++) if (hung[b] >= 0 && Array.BinarySearch(above[j], hung[b]) >= 0) model[b] = Moved(model[b], move);
    }

    static Matrix4x4 Moved(in Matrix4x4 bone, in Matrix4x4 move) {
        var to = bone * move;
        (to.M14, to.M24, to.M34, to.M44) = (0, 0, 0, 1);
        return to;
    }

    /// <summary>The smallest lean from which every one of the hands has an arm. None: there is no such lean.</summary>
    /// <param name="upright">The poses without any lean, the leaning one's first. Not changed.</param>
    /// <param name="now">The lean there is: of two alike the nearer one is taken.</param>
    public TrunkLean? Find(ReadOnlySpan<PoseInput> upright, ReadOnlySpan<Hand> hands, TrunkLean now = default, ReadOnlySpan<int> hung = default, CancellationToken stop = default) {
        var poses = upright.ToArray();
        var rest = upright[0].Model;
        var model = (Matrix4x4[])rest.Clone();
        poses[0] = poses[0] with { Model = model };
        if (hands.Length == 0 || !frame.Bind(poses)) return null;
        float deepest = float.NaN;
        var solvers = new ArmSolver[hands.Length];
        var arms = new HashSet<int>();
        for (int h = 0; h < hands.Length; h++) {
            solvers[h] = new(rigs[hands[h].Rig]);
            arms.Add(rigs[hands[h].Rig].Left ? BodyData.LeftArm : BodyData.RightArm);
        }
        // An arm that is not asked about goes along as it is, and is in the way.
        Part[] own = [.. all.Where(p => arms.Contains(p.Region))];
        foreach (var lean in leans.OrderBy(l => l.Size + Along * (l - now).Size)) {
            stop.ThrowIfCancellationRequested();
            rest.AsSpan().CopyTo(model);
            Apply(lean, model, hung);
            if (!frame.Bind(poses)) return null;
            var toWorld = frame.Snapshot.Bodies[0].ModelToWorld;
            // The joints first: they rule out most, and need no body.
            bool able = true;
            for (int h = 0; h < hands.Length && able; h++) able = solvers[h].Reachable(rigs[hands[h].Rig].Read(model, toWorld), hands[h].Ask);
            if (!able) continue;
            surface.Rebind(own);
            for (int h = 0; h < hands.Length && able; h++) {
                var arm = rigs[hands[h].Rig].Read(model, toWorld);
                solvers[h].Release();
                ArmState state;
                do state = solvers[h].Update(arm, hands[h].Ask, surface, own, 1 / 60f, 2000);
                while (state == ArmState.Searching && !stop.IsCancellationRequested);
                able = state == ArmState.Held && solvers[h].Room >= -ArmDeep;
            }
            if (!able) continue;
            if (float.IsNaN(deepest)) {
                rest.AsSpan().CopyTo(model);
                frame.Bind(poses);
                deepest = MathF.Min(Depth(), -Deeper);
                Apply(lean, model, hung);
                frame.Bind(poses);
            }
            if (lean.Size == 0 || Depth() >= deepest) return lean;
        }
        return null;
    }

    // How near the trunk is to the others: less than nothing inside them.
    float Depth() {
        surface.Rebind(all);
        var pose = frame.Snapshot.Bodies[0];
        float least = float.PositiveInfinity;
        foreach (int v in skin) least = MathF.Min(least, surface.Query(Sweep.Ball(pose.Blend(v), .001f), all).Gap);
        return least;
    }
}
