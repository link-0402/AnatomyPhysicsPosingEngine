using System.Numerics;

namespace LinkIk;

/// <summary>A limb in its bone's own frame at rest, metres.</summary>
readonly record struct Limb(Vector3 A, Vector3 B, float RadiusA, float RadiusB);

/// <summary>
/// One arm of one body, read once from its bones and mesh. The bones are found by the game's names. The
/// solver works in body space: the model axes as the chest carries them, from the collarbone's pivot, in
/// common-space metres.
/// </summary>
public sealed class ArmRig {
    internal const int Fingers = 5;
    static readonly string[] FingerNames = ["j_hito_a", "j_naka_a", "j_kusu_a", "j_ko_a", "j_oya_a"];

    internal readonly int Chest, Collar, Upper, Fore, Hand, ShoulderHelp, ElbowHelp, WristHelp;
    internal readonly int[] FingerBones = new int[Fingers];
    /// <summary>Per bone, the one of the arm's bones it hangs from, itself included. -1 above the arm.</summary>
    internal readonly int[] Carrier;
    /// <summary>Outward is minus X on the right arm. Mirrored turns change sign with it.</summary>
    internal readonly float Out;
    internal readonly Quaternion ChestRest, CollarRest, UpperRest, HandRest;
    /// <summary>At rest and in body space: the collarbone's turn, its way, the upper arm's way and its hinge.</summary>
    internal readonly Quaternion CollarBody;
    internal readonly Vector3 CollarWay, UpperWay, Hinge;
    /// <summary>Takes the hand's palm frame (fingers, palm side, across) to the axes.</summary>
    internal readonly Quaternion PalmTurn;
    /// <summary>In the hand's frame: where the palm's skin meets what it lies on, and the side it faces.</summary>
    internal readonly Vector3 PalmPoint, PalmSide;
    /// <summary>The wrist is the forearm's last bit: flatter than the rest, and it lies on the skin with the palm.</summary>
    internal readonly Limb UpperLimb, ForeLimb, WristLimb;
    /// <summary>In the hand's frame at rest, the five fingers' first and second joints.</summary>
    internal readonly Vector3[] Knuckles = new Vector3[Fingers], Middles = new Vector3[Fingers];
    /// <summary>In the hand's frame: three limbs across the palm, from its heel to the knuckles, the thumb's side first.</summary>
    internal readonly Limb[] HandLimbs = new Limb[PalmLimbs];
    /// <summary>In the hand's frame at rest, each finger up to its second joint and from there to its tip.</summary>
    internal readonly Limb[] FingerLimbs = new Limb[Fingers * 2];
    // What each joint bends about, toward the palm. The first joint's holds once the thumb lies beside the palm.
    readonly Vector3[] curlFirst = new Vector3[Fingers], curlSecond = new Vector3[Fingers];
    /// <summary>In the hand's frame, the turn that lays the thumb from its rest beside the palm.</summary>
    internal readonly Quaternion ThumbTurn;
    /// <summary>Which way across the palm frame the thumb is.</summary>
    internal readonly float ThumbSide;
    internal const int PalmLimbs = 3;
    /// <summary>Lengths at rest, the hand's from the wrist to the four knuckles on average.</summary>
    internal readonly float UpperLength, ForeLength, HandLength;
    /// <summary>Per finger: its next bone, or -1, and how far that is at rest.</summary>
    readonly int[] next = new int[Fingers];
    readonly float[] fingerLength = new float[Fingers];

    public BodyData Body { get; }
    public bool Left { get; }

    public ArmRig(BodyData body, bool left) {
        Body = body;
        Left = left;
        Out = left ? 1 : -1;
        string side = left ? "_l" : "_r";
        Chest = Find("j_sebo_c");
        Collar = Find("j_sako" + side);
        Upper = Find("j_ude_a" + side);
        Fore = Find("j_ude_b" + side);
        Hand = Find("j_te" + side);
        ShoulderHelp = Find("n_hkata" + side, false);
        ElbowHelp = Find("n_hhiji" + side, false);
        WristHelp = Find("n_hte" + side, false);
        for (int i = 0; i < Fingers; i++) FingerBones[i] = Find(FingerNames[i] + side);

        Carrier = new int[body.Bones.Length];
        for (int b = 0; b < Carrier.Length; b++) {
            Carrier[b] = -1;
            for (int a = b; a >= 0; a = body.Bones[a].Parent)
                if (a == Hand || a == Fore || a == Upper || a == Collar || a == ShoulderHelp || a == ElbowHelp ||
                    a == WristHelp || Array.IndexOf(FingerBones, a) >= 0) {
                    Carrier[b] = a;
                    break;
                }
        }

        ChestRest = Turn(Rest(Chest));
        CollarBody = Turn(Rest(Collar));
        var upper = Turn(Rest(Upper));
        var fore = Turn(Rest(Fore));
        var hand = Turn(Rest(Hand));
        CollarRest = Quaternion.Inverse(ChestRest) * CollarBody;
        UpperRest = Quaternion.Inverse(CollarBody) * upper;
        HandRest = Quaternion.Inverse(fore) * hand;
        CollarWay = Vector3.Transform(Vector3.UnitX, CollarBody);
        UpperWay = Vector3.Transform(Vector3.UnitX, upper);
        Hinge = Vector3.Transform(Vector3.UnitZ, upper);

        // The palm runs from the wrist to the four knuckles. The fingers curl about minus their Z.
        Vector3 knuckles = default, curl = default;
        for (int i = 0; i < 4; i++) {
            var local = Local(FingerBones[i], hand);
            knuckles += local.At / 4;
            HandLength += local.At.Length() / 4;
            curl -= Vector3.Transform(Vector3.UnitY, local.Turn) / 4;
        }
        var way = Vector3.Normalize(knuckles);
        PalmSide = Vector3.Normalize(curl - way * Vector3.Dot(curl, way));
        PalmTurn = Quaternion.Inverse(Basis(way, PalmSide));

        UpperLength = Vector3.Distance(Rest(Upper).Translation, Rest(Fore).Translation);
        ForeLength = Vector3.Distance(Rest(Fore).Translation, Rest(Hand).Translation);
        // Without a mesh of its own (a body part swapped out) the arm gets an average build.
        // Its first part is the shoulder's own flesh, inside the body in any pose, the rest pose included.
        UpperLimb = Measure(Upper, UpperLength, .42f, new(.16f, .135f), new(.185f, .145f));
        var fore_ = Measure(Fore, ForeLength, 0, new(.165f, .12f), new(.195f, .125f));
        ForeLimb = fore_ with { B = Vector3.Lerp(fore_.A, fore_.B, .85f), RadiusB = float.Lerp(fore_.RadiusA, fore_.RadiusB, .85f) };
        WristLimb = new(ForeLimb.B, new(fore_.B.X, 0, 0), fore_.RadiusB * .85f, fore_.RadiusB * .75f);
        float thick = PalmThickness(hand, knuckles);
        PalmPoint = knuckles * .6f + PalmSide * thick;
        var middle = (Local(FingerBones[1], hand).At + Local(FingerBones[2], hand).At) / 2;
        Vector3[] ends = [Local(FingerBones[0], hand).At, middle, Local(FingerBones[3], hand).At];
        for (int i = 0; i < PalmLimbs; i++) {
            // From the heel of the hand, side by side, to the knuckles.
            var end = ends[i];
            HandLimbs[i] = new((end - way * Vector3.Dot(end, way)) * .6f + way * thick, end, thick, thick);
        }
        ThumbSide = MathF.Sign(Vector3.Dot(ends[0] - ends[2], Vector3.Cross(way, PalmSide)));
        var skin = FingerSkin();
        for (int i = 0; i < Fingers; i++) {
            var (at, turn) = Local(FingerBones[i], hand);
            next[i] = Child(FingerBones[i]);
            float bone = next[i] < 0 ? knuckles.Length() * .5f : Vector3.Distance(Rest(FingerBones[i]).Translation, Rest(next[i]).Translation);
            fingerLength[i] = bone;
            Knuckles[i] = at;
            var points = Vector3.Transform(Vector3.UnitX, turn);
            var (second, bent) = next[i] < 0 ? (at + points * bone, turn) : Local(next[i], hand);
            Middles[i] = second;
            FingerLimbs[i * 2] = Phalanx(skin[i * 2], bone, bone, .23f, .21f, at, turn);
            FingerLimbs[i * 2 + 1] = Phalanx(skin[i * 2 + 1], 0, bone, .2f, .17f, second, bent);
            curlFirst[i] = -Vector3.Transform(Vector3.UnitZ, turn);
            curlSecond[i] = -Vector3.Transform(Vector3.UnitZ, bent);
            if (i < 4) continue;
            // At rest the thumb points in front of the palm. On a flat hand its tip lies level with the palm's
            // skin. The ball of the thumb is soft and gives way.
            var root = FingerLimbs[i * 2];
            FingerLimbs[i * 2] = root with { A = Vector3.Lerp(root.A, root.B, .8f), RadiusA = float.Lerp(root.RadiusA, root.RadiusB, .8f) };
            var tip = FingerLimbs[i * 2 + 1];
            float reached = Vector3.Distance(tip.B, at);
            var flat = Vector3.Normalize(points - PalmSide * Vector3.Dot(points, PalmSide)) * reached +
                PalmSide * (thick - tip.RadiusB - Vector3.Dot(at, PalmSide));
            flat = Vector3.Normalize(flat);
            ThumbTurn = ArmPose.Shortest(Vector3.Normalize(tip.B - at), flat);
            curlFirst[i] = Vector3.Normalize(Vector3.Cross(flat, PalmSide));
        }

        int Find(string name, bool must = true) {
            for (int b = 0; b < body.Bones.Length; b++)
                if (body.Bones[b].Name == name) return b;
            return must ? throw new ArgumentException($"The body has no bone {name}.") : -1;
        }
    }

    internal const float Degree = MathF.PI / 180;

    Matrix4x4 Rest(int bone) => Body.Bones[bone].Reference;

    (Vector3 At, Quaternion Turn) Local(int bone, Quaternion hand) {
        var back = Quaternion.Inverse(hand);
        return (Vector3.Transform(Rest(bone).Translation - Rest(Hand).Translation, back), back * Turn(Rest(bone)));
    }

    int Child(int bone) {
        for (int b = 0; b < Body.Bones.Length; b++)
            if (Body.Bones[b].Parent == bone) return b;
        return -1;
    }

    /// <summary>In the hand's frame: how a bend turns a finger about its first joint, and what its second joint adds.</summary>
    internal (Quaternion First, Quaternion Second) Bent(int finger, Vector2 bend) {
        var first = Quaternion.CreateFromAxisAngle(curlFirst[finger], bend.X * Degree);
        return (finger == Fingers - 1 ? first * ThumbTurn : first, Quaternion.CreateFromAxisAngle(curlSecond[finger], bend.Y * Degree));
    }

    /// <summary>Whether a finger's bone moves with its second joint.</summary>
    internal bool PastMiddle(int bone, int finger) {
        for (int a = bone; a >= 0 && next[finger] >= 0 && a != FingerBones[finger]; a = Body.Bones[a].Parent)
            if (a == next[finger]) return true;
        return false;
    }

    // Per finger, the skin that follows its first bone and the skin that follows the rest, each in its bone's frame.
    List<Vector3>[] FingerSkin() {
        var part = new int[Body.Bones.Length];
        var back = new Matrix4x4[part.Length];
        for (int b = 0; b < part.Length; b++) {
            int finger = Array.IndexOf(FingerBones, Carrier[b]);
            part[b] = finger < 0 ? -1 : finger * 2;
            if (finger < 0) continue;
            int bone = FingerBones[finger], second = Child(bone);
            for (int a = b; a != bone; a = Body.Bones[a].Parent)
                if (a == second) {
                    (part[b], bone) = (finger * 2 + 1, second);
                    break;
                }
            Matrix4x4.Invert(Rest(bone), out back[b]);
        }
        var skin = new List<Vector3>[Fingers * 2];
        for (int i = 0; i < skin.Length; i++) skin[i] = [];
        var positions = Body.Positions;
        for (int v = 0; v < positions.Length; v++)
            if (Main(v) is var main && part[main] >= 0) skin[part[main]].Add(Vector3.Transform(positions[v], back[main]));
        return skin;
    }

    // One part of a finger as a tapered limb in the hand's frame, its rounded end inside. Without a length it goes as far as its
    // skin. Without skin of its own (a body part swapped out) it gets an average build. A long nail or claw is no finger.
    static Limb Phalanx(List<Vector3> skin, float length, float bone, float usualA, float usualB, Vector3 at, Quaternion turn) {
        bool tip = length == 0;
        if (tip) length = skin.Count < 24 ? bone * .95f : Math.Clamp(Spread([.. skin.Select(p => p.X)]).High, bone * .7f, bone * 1.3f);
        var (a, radiusA) = Half(0, usualA);
        var (b, radiusB) = Half(1, usualB);
        return new(In(new(0, a.X, a.Y)), In(new(tip ? length - radiusB : length, b.X, b.Y)), radiusA, radiusB);

        Vector3 In(Vector3 p) => at + Vector3.Transform(p, turn);
        (Vector2 Middle, float Radius) Half(int half, float usual) {
            var own = skin.Where(p => p.X > length * half * .5f && p.X < length * (half + 1) * .5f).ToArray();
            if (own.Length < 12) return (default, usual * bone);
            var (lowY, highY) = Spread([.. own.Select(p => p.Y)]);
            var (lowZ, highZ) = Spread([.. own.Select(p => p.Z)]);
            return (new((lowY + highY) / 2, (lowZ + highZ) / 2), Math.Clamp((highY - lowY) / 2, usual * .6f * bone, usual * 1.6f * bone));
        }
    }

    /// <summary>A bone's turn without its scale.</summary>
    internal static Quaternion Turn(in Matrix4x4 m) {
        var x = Vector3.Normalize(new Vector3(m.M11, m.M12, m.M13));
        var y = new Vector3(m.M21, m.M22, m.M23);
        y = Vector3.Normalize(y - x * Vector3.Dot(x, y));
        return Axes(x, y, Vector3.Cross(x, y));
    }

    /// <summary>A bone's rest in the hand's frame, without scale.</summary>
    internal Matrix4x4 InHand(int bone) {
        var (at, turn) = Local(bone, Turn(Rest(Hand)));
        return Matrix4x4.CreateFromQuaternion(turn) * Matrix4x4.CreateTranslation(at);
    }

    internal static Quaternion Axes(Vector3 x, Vector3 y, Vector3 z) => Quaternion.CreateFromRotationMatrix(
        new(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, 0, 0, 0, 1));

    /// <summary>The turn that takes X to a and Y to b, which are square to each other.</summary>
    internal static Quaternion Basis(Vector3 a, Vector3 b) => Axes(a, b, Vector3.Cross(a, b));

    // A tapered limb along a bone through the middle of the flesh around it, from the vertices that follow the
    // bone or its helpers most. Flesh sits off the bone's line, 1 cm at the forearm. Usual and most are radii as
    // shares of the length: an average build, and the strongest bare arm in the game. More than that is sleeve,
    // and cloth gives.
    Limb Measure(int bone, float length, float start, Vector2 usual, Vector2 most) {
        Matrix4x4.Invert(Rest(bone), out var local);
        List<float>[] y = [[], []], z = [[], []];
        var positions = Body.Positions;
        for (int v = 0; v < positions.Length; v++) {
            int main = Carrier[Main(v)];
            bool own = main == bone || main >= 0 && (bone == Upper ? main == ShoulderHelp : main == ElbowHelp || main == WristHelp);
            if (!own) continue;
            var p = Vector3.Transform(positions[v], local);
            float t = p.X / length;
            if (t < MathF.Max(start, .05f) || t > .95f) continue;
            int half = t < .5f * (1 + start) ? 0 : 1;
            y[half].Add(p.Y);
            z[half].Add(p.Z);
        }
        var a = Section(0, usual.X);
        var b = Section(1, usual.Y);
        // The sections stand for the middles of the two halves: carry them on to the ends.
        var out_ = (b - a) / 2;
        return new(End(start, a - out_), End(1, b + out_), Radius(a - out_, most.X), Radius(b + out_, most.Y));

        Vector3 End(float t, Vector3 s) => new(t * length, s.X, s.Y);
        float Radius(Vector3 s, float most) => Math.Clamp(s.Z, .08f * length, most * length);
        Vector3 Section(int half, float share) {
            if (y[half].Count < 12) return new(0, 0, share * length);
            var (lowY, highY) = Spread(y[half]);
            var (lowZ, highZ) = Spread(z[half]);
            return new((lowY + highY) / 2, (lowZ + highZ) / 2, (highY - lowY + highZ - lowZ) / 4);
        }
    }

    // How far the palm's skin lies in front of the bones.
    float PalmThickness(Quaternion hand, Vector3 knuckles) {
        var back = Quaternion.Inverse(hand);
        var way = Vector3.Normalize(knuckles);
        List<float> skin = [];
        var positions = Body.Positions;
        for (int v = 0; v < positions.Length; v++) {
            if (Carrier[Main(v)] != Hand) continue;
            var p = Vector3.Transform(positions[v] - Rest(Hand).Translation, back);
            float along = Vector3.Dot(p, way) / knuckles.Length(), out_ = Vector3.Dot(p, PalmSide);
            if (along is > .3f and < .95f && out_ > 0) skin.Add(out_);
        }
        float usual = .19f * knuckles.Length();
        return skin.Count < 6 ? usual : Math.Clamp(Spread(skin).High, usual * .7f, usual * 1.6f);
    }

    int Main(int vertex) {
        var main = new Influence(0, 0);
        foreach (var w in Body.Weights(vertex))
            if (w.Weight > main.Weight) main = w;
        return main.Bone;
    }

    static (float Low, float High) Spread(List<float> values) {
        values.Sort();
        return (values[(int)(values.Count * .04f)], values[(int)((values.Count - 1) * .96f)]);
    }

    /// <summary>How long and how thick a finger is this frame against the rest, without the root's size.</summary>
    internal Vector2 FingerSize(int finger, ReadOnlySpan<Matrix4x4> model, float hand) {
        var m = model[FingerBones[finger]];
        float along = next[finger] < 0 || !(fingerLength[finger] > 1e-4f) ? hand
            : Vector3.Distance(m.Translation, model[next[finger]].Translation) / fingerLength[finger];
        return new(along, ArmFrame.Across(m));
    }

    /// <summary>Read this frame's pose: what the arm hangs from, its lengths and its thickness.</summary>
    /// <param name="model">The body's model transforms, one per bone.</param>
    /// <param name="modelToWorld">The body's placement in the common space, scale included.</param>
    public ArmFrame Read(ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld) => new(this, model, modelToWorld);
}

[System.Runtime.CompilerServices.InlineArray(ArmRig.Fingers)]
struct FingerSizes {
    Vector2 first;
}

/// <summary>What the arm hangs from in one frame. Valid for the pose it was read from.</summary>
public readonly struct ArmFrame {
    /// <summary>Body space to common space.</summary>
    internal readonly Quaternion Turn;
    internal readonly Vector3 Pivot;
    /// <summary>The shoulder in the collarbone's own frame.</summary>
    internal readonly Vector3 Shoulder;
    internal readonly float Upper, Fore, Size;
    /// <summary>The size of the bones across their length, the root's included.</summary>
    internal readonly float ThickUpper, ThickFore, ThickHand;
    /// <summary>The bones' lengths against the rest pose, the root's size included. A bone scaled with all that
    /// hangs on it is longer than the mesh was measured, and its limbs with it.</summary>
    internal readonly float AlongUpper, AlongFore, AlongHand;
    /// <summary>Per finger the same: along and across.</summary>
    internal readonly FingerSizes Fingers;
    public bool IsValid { get; }

    internal ArmFrame(ArmRig rig, ReadOnlySpan<Matrix4x4> model, in Matrix4x4 modelToWorld) {
        if (model.Length != rig.Body.Bones.Length || !Proper(modelToWorld)) return;
        foreach (int b in (ReadOnlySpan<int>)[rig.Chest, rig.Collar, rig.Upper, rig.Fore, rig.Hand])
            if (!Proper(model[b])) return;
        // The small bones may be scaled to nothing, but not turned inside out.
        for (int b = 0; b < model.Length; b++)
            if (rig.Carrier[b] >= 0 && model[b].GetDeterminant() < 0) return;
        Size = MathF.Cbrt(MathF.Abs(modelToWorld.GetDeterminant()));
        var root = ArmRig.Turn(modelToWorld);
        Turn = root * ArmRig.Turn(model[rig.Chest]) * Quaternion.Inverse(rig.ChestRest);
        Pivot = Vector3.Transform(model[rig.Collar].Translation, modelToWorld);
        var collar = Quaternion.Inverse(ArmRig.Turn(model[rig.Collar]));
        Shoulder = Vector3.Transform(model[rig.Upper].Translation - model[rig.Collar].Translation, collar) * Size;
        Upper = Vector3.Distance(model[rig.Upper].Translation, model[rig.Fore].Translation) * Size;
        Fore = Vector3.Distance(model[rig.Fore].Translation, model[rig.Hand].Translation) * Size;
        ThickUpper = Across(model[rig.Upper]) * Size;
        ThickFore = Across(model[rig.Fore]) * Size;
        ThickHand = Across(model[rig.Hand]) * Size;
        float hand = 0;
        for (int i = 0; i < 4; i++) hand += Vector3.Distance(model[rig.FingerBones[i]].Translation, model[rig.Hand].Translation) / 4;
        (AlongUpper, AlongFore, AlongHand) = (Upper / rig.UpperLength, Fore / rig.ForeLength, hand * Size / rig.HandLength);
        for (int i = 0; i < ArmRig.Fingers; i++) Fingers[i] = rig.FingerSize(i, model, AlongHand / Size) * Size;
        // A body in the middle of a redraw reads bones of no length, or metres long.
        IsValid = Upper > .02f && Fore > .02f && Upper < 5 && Fore < 5 && Size > .01f && AlongHand > .1f * Size && AlongHand < 10 * Size;

        // A mirrored bone has no turn that says where its mesh goes.
        static bool Proper(in Matrix4x4 m) => BodyData.ValidTransform(m) && m.GetDeterminant() > 0;    }

    internal static float Across(in Matrix4x4 m) =>
        (new Vector3(m.M21, m.M22, m.M23).Length() + new Vector3(m.M31, m.M32, m.M33).Length()) / 2;

    internal Vector3 ToBody(Vector3 p) => Vector3.Transform(p - Pivot, Quaternion.Conjugate(Turn));
    internal Vector3 ToWorld(Vector3 p) => Pivot + Vector3.Transform(p, Turn);
}
