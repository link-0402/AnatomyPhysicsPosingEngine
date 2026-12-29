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

/// <summary>The spine of a body with nothing of the rest, to put a lean on a pose of it and take it off again. Never changes: for any thread.</summary>
public sealed class Spine {
    // Per joint of it: itself and every bone that hangs from it.
    readonly int[] joints = new int[TrunkLean.Joints.Length];
    readonly int[][] above = new int[TrunkLean.Joints.Length][];

    public Spine(BodyData body) {
        for (int j = 0; j < joints.Length; j++) {
            joints[j] = -1;
            for (int b = 0; b < body.Bones.Length && joints[j] < 0; b++) if (body.Bones[b].Name == TrunkLean.Joints[j]) joints[j] = b;
            if (joints[j] < 0) throw new ArgumentException($"The body has no {TrunkLean.Joints[j]}.", nameof(body));
            var list = new List<int>();
            for (int b = 0; b < body.Bones.Length; b++)
                for (int a = b; a >= 0; a = body.Bones[a].Parent)
                    if (a == joints[j]) {
                        list.Add(b);
                        break;
                    }
            above[j] = [.. list];
        }
    }

    /// <summary>Whether a bone goes along when the trunk leans.</summary>
    public bool Carries(int bone) => Array.BinarySearch(above[0], bone) >= 0;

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
}

/// <summary>
/// Finds how the trunk has to go for a hand to get to a spot that no arm holds from where the shoulder is: the smallest lean with an
/// arm that keeps out of everybody, and that does not push the one leaning into the others. It is a whole arm search for every
/// lean it tries, tens to hundreds of milliseconds: for a worker thread, which gets a few more to help, on copies of the poses. It has frames and
/// surfaces of its own for that. One call at a time.
/// </summary>
public sealed class ArmLean {
    const float Deeper = .01f;          // metres the trunk may be in another body, or as deep as it is upright
    const float ArmDeep = .03f;     // metres an arm may be in a body to count here: one deeper is no reason to lean, and one to
    const float Along = .5f;            // how much a degree away from the lean there is counts, next to one of the lean itself
    const int Skin = 400;               // points of the trunk's own skin that are looked at for that
    const float Touches = .01f, PerMetre = 1000, PerRoll = .1f; // metres off a spot that a fingertip counts as on it, and the degrees it is worth to lean for a metre, and for a degree of the hand's roll
    const int SeatsMost = 4;            // threads at once, of a quarter of what there are
    static readonly TrunkLean[] leans = [.. from pitch in new[] { -20, -10, 0, 10, 20, 30 } from yaw in new[] { -45, -30, -15, 0, 15, 30, 45 }
                                            from roll in new[] { -15, 0, 15 } select new TrunkLean(pitch, yaw, roll)];

    // At arm's length the gap between adjacent pitches can be wider than the palm.
    // Test the midpoints as well for a hand required to touch one exact patch.
    static readonly TrunkLean[] contactLeans = [.. leans, .. leans.Where(l => l.Pitch < 30).Select(l => l with { Pitch = l.Pitch + 5 })];

    /// <summary>What one thread of a search works with: the bodies as it has posed them.</summary>
    sealed class Seat(BodySnapshot scene, ArmRig[] rigs) {
        readonly ClearanceFrame frame = new(scene);
        readonly ArmSolver?[] solvers = new ArmSolver?[rigs.Length];
        readonly ArmContact?[] contacts = new ArmContact?[rigs.Length];
        PoseInput[] poses = [];
        Matrix4x4[] rest = [], model = [];
        public PointSurface Surface = null!;
        public float Deepest;           // how deep the trunk may be in the others: NaN, not known yet
        public bool Alone => poses.Length == 1;
        public ReadOnlySpan<Matrix4x4> Model => model;
        public BodyPose Pose => frame.Snapshot.Bodies[0];

        public void Sit(PoseInput[] upright) {
            Surface ??= new(frame.Snapshot);
            poses = [.. upright];
            rest = upright[0].Model;
            if (model.Length != rest.Length) model = new Matrix4x4[rest.Length];
            poses[0] = poses[0] with { Model = model };
            Deepest = float.NaN;
        }

        /// <summary>The one leaned so. The bodies are where they were till <see cref="Bind"/>.</summary>
        public void Lean(Spine spine, TrunkLean by, ReadOnlySpan<int> hung) {
            rest.AsSpan().CopyTo(model);
            spine.Apply(by, model, hung);
        }

        public bool Bind() => frame.Bind(poses);

        /// <summary>An arm of the one leaned so.</summary>
        public ArmFrame Read(int rig) => rigs[rig].Read(model, Matrix4x4.CreateScale(poses[0].RootScale) * poses[0].Root);

        public ArmContact Contact(int rig) => contacts[rig] ??= new(rigs[rig]);
        public ArmSolver Solver(int rig) => solvers[rig] ??= new(rigs[rig]);
    }

    readonly Seat[] seats;
    readonly ArmRig[] rigs;
    readonly int actor;
    readonly int[] skin;
    readonly Part[] all;
    readonly Spine spine;

    /// <summary>One hand and what it is asked for.</summary>
    /// <param name="Rig">0 or 1: which of the rigs.</param>
    public readonly record struct Hand(int Rig, ArmAsk Ask) {
        /// <summary>Require a palm on the actual point when choosing a lean for ArmContact.</summary>
        public bool Contact { get; init; }
    }

    /// <param name="scene">The one who leans comes first. Any pose will do.</param>
    /// <param name="rigs">Arms of the one who leans, whose body has <see cref="BodyData.ArmRegions"/>.</param>
    public ArmLean(BodySnapshot scene, params ArmRig[] rigs) {
        this.rigs = rigs;
        seats = [.. Enumerable.Range(0, Math.Clamp(Environment.ProcessorCount / 4, 1, SeatsMost)).Select(_ => new Seat(scene, rigs))];
        var pose = scene.Bodies[0];
        var body = pose.Body;
        actor = pose.Actor;
        spine = new(body);
        var trunk = new List<int>();
        var regions = new HashSet<int>();
        // Only what the body is made of: the corners of its hair are still there.
        using var used = new Rented<bool>(body.Positions.Length);
        for (int p = 0; p < body.Pieces.Length; p++) foreach (var t in body.Faces(p)) used[t.A] = used[t.B] = used[t.C] = true;
        for (int v = 0; v < used.Length; v++) {
            if (!used[v]) continue;
            var most = new Influence(0, 0);
            foreach (var w in body.Weights(v)) if (w.Weight > most.Weight) most = w;
            regions.Add(body.BoneRegions[most.Bone]);
            if (body.BoneRegions[most.Bone] == 0 && spine.Carries(most.Bone)) trunk.Add(v);
        }
        int every = Math.Max(1, trunk.Count / Skin);
        skin = [.. trunk.Where((_, i) => i % every == 0)];
        all = [.. from r in regions from p in Enumerable.Range(0, body.Pieces.Length) select new Part(actor, p, r)];
    }

    /// <inheritdoc cref="Spine.Apply"/>
    public void Apply(TrunkLean by, Span<Matrix4x4> model, ReadOnlySpan<int> hung = default) => spine.Apply(by, model, hung);

    /// <inheritdoc cref="Spine.Undo"/>
    public void Undo(TrunkLean by, Span<Matrix4x4> model, ReadOnlySpan<int> hung = default) => spine.Undo(by, model, hung);

    /// <summary>The smallest lean from which every one of the hands has an arm. None: there is no such lean.</summary>
    /// <param name="upright">The poses without any lean, the leaning one's first. Not changed.</param>
    /// <param name="now">The lean there is: of two alike the nearer one is taken.</param>
    public TrunkLean? Find(ReadOnlySpan<PoseInput> upright, ReadOnlySpan<Hand> hands, TrunkLean now = default, ReadOnlySpan<int> hung = default, CancellationToken stop = default) {
        if (hands.Length == 0) return null;
        var (poses, asks, loose) = (upright.ToArray(), hands.ToArray(), hung.ToArray());
        // An arm that is not asked about goes along as it is, and is in the way.
        var own = Own(asks);
        var choices = asks.Any(h => h.Contact) ? contactLeans : leans;
        TrunkLean[] order = [.. choices.OrderBy(l => l.Size + Along * (l - now).Size)];
        int next = -1, first = order.Length;
        // Every thread takes the next one, up to the first that will do.
        Together(poses, stop, seat => {
            for (int i; (i = Interlocked.Increment(ref next)) < Volatile.Read(ref first);) {
                stop.ThrowIfCancellationRequested();
                if (!Holds(seat, i)) continue;
                for (int was = Volatile.Read(ref first); i < was && Interlocked.CompareExchange(ref first, i, was) is var other && other != was; was = other) { }
            }
        });
        return first < order.Length ? order[first] : null;

        bool Holds(Seat seat, int i) {
            seat.Lean(spine, order[i], loose);
            // The joints first: they rule out most, and need no body.
            foreach (var hand in asks) {
                var arm = seat.Read(hand.Rig);
                if (!(hand.Contact ? seat.Contact(hand.Rig).MayReach(arm, hand.Ask, true) : seat.Solver(hand.Rig).Reachable(arm, hand.Ask))) return false;
            }
            if (!seat.Bind()) return false;
            seat.Surface.Rebind(own);
            foreach (var hand in asks) {
                var arm = seat.Read(hand.Rig);
                if (hand.Contact) {
                    var contact = seat.Contact(hand.Rig);
                    contact.Release();
                    if (contact.Update(arm, hand.Ask, seat.Surface, own, 1 / 60f, palmOnly: true, quick: true) != ArmState.Held) return false;
                    continue;
                }
                var solver = seat.Solver(hand.Rig);
                solver.Release();
                ArmState state;
                do state = solver.Update(arm, hand.Ask, seat.Surface, own, 1 / 60f, 2000);
                while (state == ArmState.Searching && i < Volatile.Read(ref first) && !stop.IsCancellationRequested);
                if (state != ArmState.Held || solver.Room < -ArmDeep) return false;
            }
            return Fits(seat, order[i], loose);
        }
    }

    /// <summary>
    /// The smallest lean with which a hand that reaches out (<see cref="ArmRig.Toward"/>) gets its fingertips to a spot, else the one that gets them nearest. For a spot
    /// <see cref="Find"/> knows no lean for. None: there is no such arm that is out of everybody.
    /// </summary>
    /// <param name="stays">Only as it is leaned now: for the sake of the other hand.</param>
    /// <returns>Short: metres they are off it.</returns>
    public (TrunkLean Lean, ArmReach How, float Short)? Toward(ReadOnlySpan<PoseInput> upright, Hand hand, TrunkLean now = default, bool stays = false, ReadOnlySpan<int> hung = default, CancellationToken stop = default) {
        var (poses, loose, rig) = (upright.ToArray(), hung.ToArray(), rigs[hand.Rig]);
        TrunkLean[] from = stays ? [now] : [now, .. leans];
        // What the joints can do from each, by its price: the lean, what is missing to the spot, and the hand turned from its natural way.
        var arms = new (ArmReach How, float Short, float Price)[from.Length][];
        int next = -1;
        Together(poses, stop, seat => {
            for (int i; (i = Interlocked.Increment(ref next)) < from.Length;) {
                stop.ThrowIfCancellationRequested();
                seat.Lean(spine, from[i], loose);
                var arm = seat.Read(hand.Rig);
                float leaned = from[i].Size + Along * (from[i] - now).Size;
                var got = new List<(ArmReach How, float Short, float Price)>();
                foreach (var how in ArmRig.Reaches)
                    if (rig.Toward(arm, hand.Ask, how, out float off).Reaches) got.Add((how, off, leaned + PerMetre * MathF.Max(off - Touches, 0) + PerRoll * MathF.Abs(how.Roll)));
                arms[i] = [.. got.OrderBy(a => a.Price)];
            }
        });
        int[] order = [.. Enumerable.Range(0, from.Length).Where(i => arms[i].Length > 0).OrderBy(i => arms[i][0].Price)];
        var own = Own([hand]);
        var best = (At: -1, How: default(ArmReach), Short: 0f, Price: float.PositiveInfinity);
        var gate = new Lock();
        next = -1;
        // The cheapest first, till no other can be cheaper than what there is.
        Together(poses, stop, seat => {
            for (int n; (n = Interlocked.Increment(ref next)) < order.Length;) {
                stop.ThrowIfCancellationRequested();
                int i = order[n];
                if (arms[i][0].Price > Most()) break;
                seat.Lean(spine, from[i], loose);
                if (!seat.Bind()) break;
                seat.Surface.Rebind(own);
                var arm = seat.Read(hand.Rig);
                foreach (var (how, off, price) in arms[i]) {
                    if (price > Most()) break;
                    if (!rig.Free(arm, rig.Toward(arm, hand.Ask, how, out _), seat.Surface, own)) continue;
                    if (Fits(seat, from[i], loose))
                        lock (gate)
                            if (price < best.Price || price == best.Price && i < best.At) best = (i, how, off, price);
                    break;
                }
            }

            float Most() {
                lock (gate) return best.Price;
            }
        });
        return best.At >= 0 ? (from[best.At], best.How, best.Short) : null;
    }

    Part[] Own(ReadOnlySpan<Hand> hands) {
        var arms = new HashSet<int>();
        foreach (var hand in hands) arms.Add(rigs[hand.Rig].Left ? BodyData.LeftArm : BodyData.RightArm);
        return [.. all.Where(p => arms.Contains(p.Region))];
    }

    void Together(PoseInput[] poses, CancellationToken stop, Action<Seat> work) => Parallel.ForEach(seats, new ParallelOptions { CancellationToken = stop }, seat => {
        seat.Sit(poses);
        work(seat);
    });

    // Whether the trunk is no deeper in the others leaned so, as the seat's bodies are bound, than it may be. Alone there is nothing to ask.
    bool Fits(Seat seat, TrunkLean lean, ReadOnlySpan<int> hung) {
        if (lean.Size == 0 || seat.Alone) return true;
        if (float.IsNaN(seat.Deepest)) {
            seat.Lean(spine, default, hung);
            seat.Bind();
            seat.Deepest = MathF.Min(Depth(seat), -Deeper);
            seat.Lean(spine, lean, hung);
            seat.Bind();
        }
        return Depth(seat) >= seat.Deepest;
    }

    // How near the trunk is to the others: less than nothing inside them.
    float Depth(Seat seat) {
        seat.Surface.Rebind(all);
        float least = float.PositiveInfinity;
        foreach (int v in skin) least = MathF.Min(least, seat.Surface.Query(Sweep.Ball(seat.Pose.Blend(v), .001f), all).Gap);
        return least;
    }
}
