using System.Numerics;

namespace LinkIk;

/// <summary>
/// The spine turned, in degrees: forward, to the left, and over to the left side. Shared out over its three joints, everything
/// above a joint goes with it. In model space, which has Y up and Z ahead.
/// </summary>
/// <param name="Down">How far the hips go straight down on bent knees, the feet staying: a share of the leg's length.</param>
public readonly record struct TrunkLean(float Pitch, float Yaw, float Roll, float Down = 0) {
    /// <summary>The joints in the order they are turned, each about where it is by then.</summary>
    public static ReadOnlySpan<string> Joints => names;
    static readonly string[] names = ["j_sebo_a", "j_sebo_b", "j_sebo_c"];
    static readonly float[] shares = [.4f, .35f, .25f];

    /// <summary>How far the spine is turned, without the knees.</summary>
    public float Size => MathF.Sqrt(Pitch * Pitch + Yaw * Yaw + Roll * Roll);

    /// <summary>What a joint turns.</summary>
    public Quaternion Turn(int joint) {
        float share = shares[joint] * ArmRig.Degree;
        return Quaternion.CreateFromAxisAngle(Vector3.UnitY, Yaw * share) * Quaternion.CreateFromAxisAngle(Vector3.UnitX, Pitch * share)
            * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -Roll * share);
    }

    public static TrunkLean operator -(TrunkLean a, TrunkLean b) => new(a.Pitch - b.Pitch, a.Yaw - b.Yaw, a.Roll - b.Roll, a.Down - b.Down);
    public static TrunkLean operator +(TrunkLean a, TrunkLean b) => new(a.Pitch + b.Pitch, a.Yaw + b.Yaw, a.Roll + b.Roll, a.Down + b.Down);
    public static TrunkLean operator *(TrunkLean a, float by) => new(a.Pitch * by, a.Yaw * by, a.Roll * by, a.Down * by);
}

/// <summary>
/// Finds how the trunk has to go for a hand to get to a spot that no arm holds from where the shoulder is: the smallest lean with an
/// arm that keeps out of everybody, and that does not push the one leaning into the others. With the knees bent too, if they may.
/// It is a whole arm search for every lean it tries, tens to hundreds of milliseconds: for a worker thread, on copies of the poses.
/// It has a frame and a surface of its own for that. One call at a time.
/// </summary>
public sealed class ArmLean {
    const float Deeper = .01f;          // metres the trunk or a leg may be in another body, or as deep as it is upright
    const float Along = .5f;            // how much a degree away from the lean there is counts, next to one of the lean itself
    const float Bend = 270;             // degrees of lean that going down by the whole leg would count as
    const int Skin = 400;               // points of the trunk's own skin that are looked at for that, and as many of the legs'
    static readonly TrunkLean[] leans = [.. from pitch in new[] { -20, -10, 0, 10, 20, 30 } from yaw in new[] { -45, -30, -15, 0, 15, 30, 45 }
                                            from roll in new[] { -15, 0, 15 } select new TrunkLean(pitch, yaw, roll)];
    // Not further down: the shins would tip over 50 degrees, more than an ankle bends. Never leaning forward with it: nothing is won
    // by that, as finer steps down win nothing.
    static readonly float[] steps = [.16f, .32f];
    static readonly TrunkLean[] bent = [.. from down in steps from lean in leans where lean.Pitch <= 0 select lean with { Down = down }];

    readonly ClearanceFrame frame;
    readonly PointSurface surface;
    readonly ArmRig[] rigs;
    readonly BodyData body;
    readonly int actor;
    readonly int[] skin, legSkin;
    readonly Part[] all;
    // Per joint of the spine: itself and every bone that hangs from it.
    readonly int[] joints = new int[TrunkLean.Joints.Length];
    readonly int[][] above = new int[TrunkLean.Joints.Length][];
    // What goes down with the hips, and the two legs that bend for it. Without all of their bones none.
    readonly int[] lowered = [];
    readonly Leg[] legs = [];

    /// <summary>A leg's joints, each with every bone that hangs from it.</summary>
    readonly record struct Leg(int Hip, int Knee, int Ankle, int[] Thigh, int[] Shin, int[] Foot);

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
            joints[j] = Find(TrunkLean.Joints[j]);
            if (joints[j] < 0) throw new ArgumentException($"The body has no {TrunkLean.Joints[j]}.", nameof(scene));
            above[j] = Above(joints[j]);
        }
        int hips = Find("n_hara");
        int[][] chains = [.. new[] { "_l", "_r" }.Select(side => new[] { Find("j_asi_a" + side), Find("j_asi_b" + side), Find("j_asi_d" + side) })];
        if (hips >= 0 && chains.All(c => !c.Contains(-1))) {
            lowered = Above(hips);
            legs = [.. chains.Select(c => new Leg(c[0], c[1], c[2], Above(c[0]), Above(c[1]), Above(c[2])))];
        }
        var (trunk, bending) = (new List<int>(), new List<int>());
        var regions = new HashSet<int>();
        var up = above[0].ToHashSet();
        var leg = legs.SelectMany(l => l.Thigh.Except(l.Foot)).ToHashSet();
        // Only what the body is made of: the corners of its hair are still there.
        var used = new SortedSet<int>();
        for (int p = 0; p < body.Pieces.Length; p++) foreach (var t in body.Faces(p)) used.UnionWith([t.A, t.B, t.C]);
        foreach (int v in used) {
            var most = new Influence(0, 0);
            foreach (var w in body.Weights(v)) if (w.Weight > most.Weight) most = w;
            regions.Add(body.BoneRegions[most.Bone]);
            if (body.BoneRegions[most.Bone] == 0 && up.Contains(most.Bone)) trunk.Add(v);
            else if (leg.Contains(most.Bone)) bending.Add(v);
        }
        (skin, legSkin) = (Some(trunk), Some(bending));
        all = [.. from r in regions from p in Enumerable.Range(0, body.Pieces.Length) select new Part(actor, p, r)];
    }

    int Find(string name) {
        for (int b = 0; b < body.Bones.Length; b++) if (body.Bones[b].Name == name) return b;
        return -1;
    }

    static int[] Some(List<int> of) {
        int every = Math.Max(1, of.Count / Skin);
        return [.. of.Where((_, i) => i % every == 0)];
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

    /// <summary>The length of a leg in a pose, which <see cref="TrunkLean.Down"/> is a share of. None: 0, and the knees don't bend.</summary>
    public float LegLength(ReadOnlySpan<Matrix4x4> model) {
        float sum = 0;
        foreach (var leg in legs) {
            var knee = model[leg.Knee].Translation;
            sum += Vector3.Distance(model[leg.Hip].Translation, knee) + Vector3.Distance(knee, model[leg.Ankle].Translation);
        }
        return legs.Length == 0 ? 0 : sum / legs.Length;
    }

    /// <summary>Bends the knees and turns the trunk of a pose. Bones without a parent, as a face's in the game, stay: see <paramref name="hung"/>.</summary>
    /// <param name="hung">For such a bone the one it goes with, else -1. May be empty.</param>
    public void Apply(TrunkLean by, Span<Matrix4x4> model, ReadOnlySpan<int> hung = default) {
        if (by.Down != 0) Lower(by.Down * LegLength(model), model, hung);
        for (int j = 0; j < joints.Length; j++) Turned(j, by.Turn(j), model, hung);
    }

    /// <summary>Takes a lean off again. Knees that didn't point ahead before they were bent do afterwards.</summary>
    public void Undo(TrunkLean by, Span<Matrix4x4> model, ReadOnlySpan<int> hung = default) {
        for (int j = joints.Length - 1; j >= 0; j--) Turned(j, Quaternion.Conjugate(by.Turn(j)), model, hung);
        if (by.Down != 0) Lower(-by.Down * LegLength(model), model, hung);
    }

    // The hips straight down, the feet left as they are, the knees going ahead.
    void Lower(float by, Span<Matrix4x4> model, ReadOnlySpan<int> hung) {
        if (legs.Length == 0) return;
        var feet = new Matrix4x4[legs.Length][];
        for (int l = 0; l < legs.Length; l++) {
            feet[l] = new Matrix4x4[legs[l].Foot.Length];
            for (int i = 0; i < feet[l].Length; i++) feet[l][i] = model[legs[l].Foot[i]];
        }
        foreach (int b in lowered) model[b].M42 -= by;
        for (int b = 0; b < hung.Length; b++) if (hung[b] >= 0 && Array.BinarySearch(lowered, hung[b]) >= 0) model[b].M42 -= by;
        for (int l = 0; l < legs.Length; l++) {
            var leg = legs[l];
            var (hip, knee, foot) = (model[leg.Hip].Translation, model[leg.Knee].Translation, feet[l][Array.IndexOf(leg.Foot, leg.Ankle)].Translation);
            float thigh = Vector3.Distance(hip, knee), shin = Vector3.Distance(knee, model[leg.Ankle].Translation);
            if (!(thigh > 0 && shin > 0)) continue;
            float far = Math.Clamp(Vector3.Distance(hip, foot), MathF.Abs(thigh - shin) + .005f, (thigh + shin) * .999f);
            var along = Vector3.Normalize(foot - hip);
            var ahead = Vector3.Normalize(Vector3.UnitZ - along * along.Z);
            float cos = Math.Clamp((thigh * thigh + far * far - shin * shin) / (2 * thigh * far), -1, 1);
            var to = hip + (along * cos + ahead * MathF.Sqrt(1 - cos * cos)) * thigh;
            Swing(leg.Thigh, hip, knee, to, model);
            Swing(leg.Shin, to, model[leg.Ankle].Translation, foot, model);
            for (int i = 0; i < feet[l].Length; i++) model[leg.Foot[i]] = feet[l][i];
        }
    }

    // Bones turned about a joint, so that what was toward one place is toward another.
    static void Swing(int[] bones, Vector3 joint, Vector3 from, Vector3 to, Span<Matrix4x4> model) {
        var (a, b) = (Vector3.Normalize(from - joint), Vector3.Normalize(to - joint));
        // Never near half a turn: a thigh or a shin.
        var turn = Quaternion.Normalize(new Quaternion(Vector3.Cross(a, b), 1 + Vector3.Dot(a, b)));
        var move = Matrix4x4.CreateTranslation(-joint) * Matrix4x4.CreateFromQuaternion(turn) * Matrix4x4.CreateTranslation(joint);
        foreach (int i in bones) model[i] = Moved(model[i], move);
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
    /// <param name="knees">The knees may bend as well.</param>
    public TrunkLean? Find(ReadOnlySpan<PoseInput> upright, ReadOnlySpan<Hand> hands, TrunkLean now = default, ReadOnlySpan<int> hung = default, CancellationToken stop = default,
        bool knees = false) {
        var poses = upright.ToArray();
        var rest = upright[0].Model;
        var model = (Matrix4x4[])rest.Clone();
        poses[0] = poses[0] with { Model = model };
        if (hands.Length == 0 || !frame.Bind(poses)) return null;
        // How deep they are in each other as they stand.
        surface.Rebind(all);
        float deepest = MathF.Min(Depth(skin), -Deeper);
        // The legs don't mind which way the spine goes: looked at once for each step down.
        var downs = new List<float> { 0 };
        if (knees && legs.Length > 0) {
            float legsDeepest = MathF.Min(Depth(legSkin), -Deeper);
            foreach (float down in steps) {
                rest.AsSpan().CopyTo(model);
                Apply(new(0, 0, 0, down), model, hung);
                if (!frame.Bind(poses)) return null;
                surface.Rebind(all);
                if (Depth(legSkin) >= legsDeepest) downs.Add(down);
            }
        }
        var solvers = new ArmSolver[hands.Length];
        var arms = new HashSet<int>();
        for (int h = 0; h < hands.Length; h++) {
            solvers[h] = new(rigs[hands[h].Rig]);
            arms.Add(rigs[hands[h].Rig].Left ? BodyData.LeftArm : BodyData.RightArm);
        }
        // An arm that is not asked about goes along as it is, and is in the way.
        Part[] own = [.. all.Where(p => arms.Contains(p.Region))];
        foreach (var lean in (downs.Count > 1 ? [.. leans, .. bent.Where(l => downs.Contains(l.Down))] : leans).OrderBy(l => Cost(l) + Along * Cost(l - now))) {
            stop.ThrowIfCancellationRequested();
            rest.AsSpan().CopyTo(model);
            Apply(lean, model, hung);
            if (!frame.Bind(poses)) return null;
            var toWorld = frame.Snapshot.Bodies[0].ModelToWorld;
            // The joints first: they rule out most, and need no body.
            bool able = true;
            for (int h = 0; h < hands.Length && able; h++) able = solvers[h].Reachable(rigs[hands[h].Rig].Read(model, toWorld), hands[h].Ask);
            if (!able) continue;
            // Then the trunk: far fewer questions than an arm.
            surface.Rebind(all);
            if (lean != default && Depth(skin) < deepest) continue;
            surface.Rebind(own);
            for (int h = 0; h < hands.Length && able; h++) {
                var arm = rigs[hands[h].Rig].Read(model, toWorld);
                solvers[h].Release();
                ArmState state;
                do state = solvers[h].Update(arm, hands[h].Ask, surface, own, 1 / 60f, 2000);
                while (state == ArmState.Searching && !stop.IsCancellationRequested);
                able = state == ArmState.Held;
            }
            if (able) return lean;
        }
        return null;

        static float Cost(TrunkLean l) => l.Size + Bend * MathF.Abs(l.Down);
    }

    // How near this skin is to the others: less than nothing inside them.
    float Depth(int[] skin) {
        var pose = frame.Snapshot.Bodies[0];
        float least = float.PositiveInfinity;
        foreach (int v in skin) least = MathF.Min(least, surface.Query(Sweep.Ball(pose.Blend(v), .001f), all).Gap);
        return least;
    }
}
