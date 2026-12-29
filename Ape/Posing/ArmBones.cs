using System.Collections.Immutable;
using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// One arm of a <see cref="PoseRig"/>: its bones and what its joints are counted from. The joints are read as <see cref="ArmAngles"/> and judged by
/// <see cref="ArmLimits"/>, the same as <see cref="ArmSolver"/>'s arm, but from the skeleton alone: no mesh is needed.
/// </summary>
public sealed class ArmBones
{
    // As the game's clips turn them: the shoulder's helper against the upper arm's roll, the wrist's by half of the hand's.
    internal const float ShoulderShare = -.58f, WristShare = .49f;

    public int Chest { get; }
    /// <summary>What the upper arm hangs from: the collarbone.</summary>
    public int Collar { get; }
    public int Upper { get; }
    public int Fore { get; }
    public int Hand { get; }
    /// <summary>The helper bones, -1 where the skeleton lacks them.</summary>
    public int ShoulderHelper { get; }
    /// <inheritdoc cref="ShoulderHelper"/>
    public int ElbowHelper { get; }
    /// <inheritdoc cref="ShoulderHelper"/>
    public int WristHelper { get; }
    public bool Left { get; }
    /// <summary>The bones an elbow's swing turns (<see cref="ElbowSolver.Drag"/>), ascending: the forearm goes along without turning in its joint.</summary>
    public ImmutableArray<int> Turned { get; }

    /// <summary>Outward is minus X on the right arm: mirrored turns change sign with it.</summary>
    internal float Out => Zero.Out;
    internal ArmZero Zero { get; }
    internal Quaternion UpperRest { get; }
    /// <summary>The hand's rest offset from the forearm: the way the forearm goes, in its own frame.</summary>
    internal Vector3 HandAt { get; }
    private readonly Quaternion chestRest, collarRest;
    private readonly Vector3 collarWay;

    private ArmBones(PoseRig rig, Dictionary<string, int> index, MotionTransform[] rest, int chest, int hand, string side)
    {
        (Chest, Hand, HandAt) = (chest, hand, rig.Bones[hand].Reference.Position);
        Fore = rig.Bones[hand].Parent;
        Upper = rig.Bones[Fore].Parent;
        Collar = rig.Bones[Upper].Parent;
        Left = side == "_l";
        ShoulderHelper = Helper("n_hkata", Upper);
        ElbowHelper = Helper("n_hhiji", Fore);
        WristHelper = Helper("n_hte", Fore);
        Turned = [.. new[] { Upper, Hand, ShoulderHelper, WristHelper }.Where(bone => bone >= 0).Order()];
        var upper = Quaternion.Normalize(rest[Upper].Rotation);
        chestRest = Quaternion.Normalize(rest[chest].Rotation);
        collarRest = Quaternion.Normalize(rest[Collar].Rotation);
        collarWay = Vector3.Transform(Vector3.UnitX, collarRest);
        UpperRest = Quaternion.Inverse(collarRest) * upper;
        Zero = new(Left ? 1 : -1, Vector3.Transform(Vector3.UnitX, upper), Vector3.Transform(Vector3.UnitZ, upper),
            Quaternion.Inverse(Quaternion.Normalize(rest[Fore].Rotation)) * Quaternion.Normalize(rest[hand].Rotation));

        int Helper(string name, int parent) => index.TryGetValue(name + side, out var bone) && rig.Bones[bone].Parent == parent ? bone : -1;
    }

    /// <summary>The arm that ends in <paramref name="hand"/> (<see cref="PinChains.HandL"/> or <see cref="PinChains.HandR"/>); null for another bone, and where the skeleton hasn't an arm like the game's.</summary>
    public static ArmBones? For(PoseRig skeleton, string hand)
    {
        if (hand is not (PinChains.HandL or PinChains.HandR))
            return null;
        return skeleton.Arms.GetOrAdd(hand, static (name, rig) => Find(rig, name), skeleton);
    }

    /// <summary>The arm whose forearm is <paramref name="bone"/>, the bone an elbow is dragged at (<see cref="ElbowSolver.Drag"/>); null for another bone, and as for <see cref="For"/>.</summary>
    public static ArmBones? AtForearm(PoseRig skeleton, string bone) => bone switch
    {
        "j_ude_b_l" => For(skeleton, PinChains.HandL),
        "j_ude_b_r" => For(skeleton, PinChains.HandR),
        _ => null,
    };

    private static ArmBones? Find(PoseRig skeleton, string name)
    {
        var index = MotionMath.Index(skeleton);
        var side = name[^2..];
        if (!index.TryGetValue(name, out var hand) || !index.TryGetValue("j_sebo_c", out var chest) || !index.TryGetValue("j_ude_b" + side, out var fore) ||
            !index.TryGetValue("j_ude_a" + side, out var upper) || skeleton.Bones[hand].Parent != fore || skeleton.Bones[fore].Parent != upper ||
            !PinChains.IsBelow(skeleton, upper, chest))
            return null;
        return new(skeleton, index, skeleton.RestModel(), chest, hand, side);
    }

    /// <summary>The joints of an arm posed so, however it was posed.</summary>
    public ArmAngles Angles(in ArmTurns arm)
    {
        var body = Quaternion.Inverse(Quaternion.Normalize(arm.Chest * Quaternion.Inverse(chestRest)));
        return ArmPose.Read(Zero, body * arm.Upper, body * arm.Fore, body * arm.Hand);
    }

    /// <summary>The way an elbow points by itself with the wrist off the shoulder by <paramref name="line"/> (model space, any length): square to the line.</summary>
    internal Vector3 Natural(Quaternion chest, Vector3 line, float length)
    {
        var body = Quaternion.Normalize(chest * Quaternion.Inverse(chestRest));
        var own = Vector3.Transform(line, Quaternion.Inverse(body)) / length;
        var way = ArmPose.NaturalElbow(own with { X = own.X * Out });
        return Vector3.Transform(way with { X = way.X * Out }, body);
    }

    // Relative to the chest as posed, even if a single swing can also turn the body.
    internal float Behind(in ArmHang hang, Vector3 goal)
    {
        var front = Vector3.Transform(Vector3.UnitZ, Quaternion.Normalize(hang.Chest * Quaternion.Inverse(chestRest)));
        float back = Vector3.Dot(hang.Shoulder - goal, front);
        return MotionMath.SmoothStep(Math.Clamp(back / (.5f * (hang.Upper + hang.Fore)), 0, 1));
    }

    /// <summary>The turn from this collar to the one fitted to the wrist in the game's clips, in model space.</summary>
    internal Quaternion FittedCollar(in ArmHang hang, Vector3 pivot, Vector3 wrist)
    {
        var body = Quaternion.Normalize(hang.Chest * Quaternion.Inverse(chestRest));
        var own = Vector3.Transform(wrist - pivot, Quaternion.Inverse(body));
        var fitted = ArmPose.Collared(Out, collarWay, collarRest, own, hang.Upper + hang.Fore, default);
        return Quaternion.Normalize(body * fitted * Quaternion.Inverse(hang.Collar));
    }

    /// <summary>The upper arm's roll from rest on a collarbone turned so, radians: the shoulder's helper takes its share of it. It starts anew at a half turn.</summary>
    internal float UpperRoll(Quaternion collar, Quaternion upper) => ArmPose.UpperRoll(Out, UpperRest, collar, upper);
}

/// <summary>An arm as a pose has it, model space: the chest's turn, and where each joint is and how its bone is turned.</summary>
public readonly record struct ArmTurns(Quaternion Chest, Vector3 Shoulder, Quaternion Upper, Vector3 Elbow, Quaternion Fore, Vector3 Wrist, Quaternion Hand)
{
    public static ArmTurns Of(ArmBones arm, ReadOnlySpan<MotionTransform> model) => new(Quaternion.Normalize(model[arm.Chest].Rotation),
        model[arm.Upper].Position, Quaternion.Normalize(model[arm.Upper].Rotation), model[arm.Fore].Position, Quaternion.Normalize(model[arm.Fore].Rotation),
        model[arm.Hand].Position, Quaternion.Normalize(model[arm.Hand].Rotation));

    /// <summary>The elbow's offset from the line between shoulder and wrist: the radius of the circle it can go round.</summary>
    public Vector3 Off => Across(Elbow - Shoulder);

    /// <summary>The part of an offset from the shoulder that is square to the line from shoulder to wrist.</summary>
    internal Vector3 Across(Vector3 offset)
    {
        var line = Wrist - Shoulder;
        return line.LengthSquared() > 1e-12f ? offset - line * (Vector3.Dot(offset, line) / line.LengthSquared()) : offset;
    }

    /// <summary>The turn about the line from shoulder to wrist that swings the elbow outward by <paramref name="swing"/> degrees.</summary>
    public Quaternion SwingTurn(ArmBones arm, float swing)
    {
        var line = Wrist - Shoulder;
        return line.LengthSquared() > 1e-12f ? Quaternion.CreateFromAxisAngle(Vector3.Normalize(line), swing * arm.Out * ArmRig.Degree) : Quaternion.Identity;
    }

    /// <summary>The arm with its elbow swung outward by <paramref name="swing"/> degrees: the hand stays where it is, turned as it is.</summary>
    public ArmTurns Swung(ArmBones arm, float swing)
    {
        var turn = SwingTurn(arm, swing);
        return this with { Upper = turn * Upper, Fore = turn * Fore, Elbow = Shoulder + Vector3.Transform(Elbow - Shoulder, turn) };
    }
}
