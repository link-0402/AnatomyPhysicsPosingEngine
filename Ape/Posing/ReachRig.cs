namespace Ape.Posing;

/// <summary>One skeleton's joints and rest pose for a live body. Prepare once and share across frames and threads.</summary>
public sealed class ReachRig
{
    internal readonly record struct Leg(int Thigh, int Knee, int Calf, int Ankle, int Toe);

    private readonly MotionTransform[] rest;
    internal ReadOnlySpan<MotionTransform> Rest => rest;
    internal int Body { get; }
    internal int Hips { get; }
    internal Leg Left { get; }
    internal Leg Right { get; }
    private readonly int[] back = [-1, -1, -1, -1, -1];
    internal ReadOnlySpan<int> Back => back;
    // Waist, chest, neck and head again, for a bend that makes do with a shorter spine. Each hangs below the last one there is.
    private readonly int[] trunk = [-1, -1, -1, -1, -1];
    internal ReadOnlySpan<int> Trunk => trunk;
    // An upper arm and the highest trunk joint above it.
    internal (int Bone, int On) LeftArm { get; } = (-1, -1);
    internal (int Bone, int On) RightArm { get; } = (-1, -1);
    internal int LeftShoulder { get; }
    internal int RightShoulder { get; }

    /// <summary>The first missing or unusable bone from the body to either ankle. Null for two complete legs.</summary>
    public string? MissingBone { get; }

    /// <summary>Both feet have a toe to pivot on.</summary>
    public bool CanTiptoe => MissingBone == null && Left.Toe >= 0 && Right.Toe >= 0;

    /// <summary>Use the skeleton's own local rest transforms, including their scales.</summary>
    public static ReachRig Prepare(PoseRig skeleton) => new(skeleton);

    private ReachRig(PoseRig skeleton)
    {
        rest = new MotionTransform[skeleton.Bones.Length];
        for (int i = 0; i < rest.Length; i++)
        {
            var bone = skeleton.Bones[i];
            if (bone.Parent < -1 || bone.Parent >= i)
            {
                MissingBone = bone.Name;
                return;
            }
            rest[i] = bone.Parent < 0 ? bone.Reference : ReachMath.Compose(rest[bone.Parent], bone.Reference);
        }

        var index = MotionMath.Index(skeleton);
        string? missing = null;
        Body = Required(PinChains.Body);
        Hips = Required(PinChains.Hips, Body);
        Left = FindLeg("_l");
        Right = FindLeg("_r");
        MissingBone = missing;

        // A hand needs the back only as far as the chest. A point on the head needs the neck as well.
        back[0] = Find("j_sebo_a", Body);
        back[1] = Find("j_sebo_b", back[0]);
        back[2] = Find("j_sebo_c", back[1]);
        back[3] = Find("j_kubi", back[2]);
        back[4] = Find(PinChains.Head, back[3]);
        LeftShoulder = Find("j_ude_a_l", back[2]);
        RightShoulder = Find("j_ude_a_r", back[2]);

        ReadOnlySpan<string> names = ["j_sebo_a", "j_sebo_b", "j_sebo_c", "j_kubi", PinChains.Head];
        int last = -1;
        for (int i = 0; i < names.Length; i++)
            if (index.TryGetValue(names[i], out int bone) && (last < 0 || PinChains.IsBelow(skeleton, bone, last)))
                trunk[i] = last = bone;
        LeftArm = Arm("j_ude_a_l");
        RightArm = Arm("j_ude_a_r");

        (int, int) Arm(string name)
        {
            if (index.TryGetValue(name, out int bone))
                for (int on = 3; on >= 0; on--)
                    if (trunk[on] >= 0 && PinChains.IsBelow(skeleton, bone, trunk[on])) return (bone, on);
            return (-1, -1);
        }

        int Find(string name, int? above) => index.TryGetValue(name, out int bone) && ReachMath.Valid(rest[bone]) &&
            (above == null || above >= 0 && PinChains.IsBelow(skeleton, bone, above.Value)) ? bone : -1;

        int Required(string name, int? above = null)
        {
            int bone = Find(name, above);
            if (bone < 0)
                missing ??= name;
            return bone;
        }

        Leg FindLeg(string side)
        {
            int thigh = Required("j_asi_a" + side, Hips);
            int knee = Required("j_asi_b" + side, thigh);
            // Some skeletons go straight from the knee to the foot.
            int calf = Find("j_asi_c" + side, knee);
            int ankle = Required("j_asi_d" + side, calf >= 0 ? calf : knee);
            return new(thigh, knee, calf, ankle, Find("j_asi_e" + side, ankle));
        }
    }
}
