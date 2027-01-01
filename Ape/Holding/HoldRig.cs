using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace Ape.Holding;

/// <summary>Where a bone is, how it is turned and how large it is.</summary>
public readonly record struct Bone(Vector3 At, Quaternion Turn, Vector3 Size)
{
    public static readonly Bone None = new(Vector3.Zero, Quaternion.Identity, Vector3.One);

    /// <summary>A child, told from its parent's place, in the space the parent is in.</summary>
    public Bone Put(in Bone child) => new(At + Vector3.Transform(child.At * Size, Turn), Quaternion.Normalize(Turn * child.Turn), Size * child.Size);

    /// <summary>The other way round: this one as told from its parent.</summary>
    public Bone From(in Bone parent)
    {
        var undo = Quaternion.Inverse(parent.Turn);
        return new(Vector3.Transform(At - parent.At, undo) / parent.Size, Quaternion.Normalize(undo * Turn), Size / parent.Size);
    }

    public bool Finite => float.IsFinite(At.LengthSquared() + Turn.LengthSquared() + Size.LengthSquared());
}

/// <summary>The bones of a skeleton: names, parents and how each is at rest from its parent. Never changed.</summary>
public sealed class Skeleton
{
    private readonly Dictionary<string, int> places = new(StringComparer.Ordinal);
    private readonly int[]?[] below;

    public Skeleton(string[] names, int[] parents, Bone[] rest)
    {
        (Names, Parents, Rest) = (names, parents, rest);
        below = new int[names.Length][];
        for (var i = 0; i < names.Length; i++)
        {
            places.TryAdd(names[i], i);
        }

        AtRest = new Bone[rest.Length];
        for (var i = 0; i < rest.Length; i++)
        {
            AtRest[i] = parents[i] >= 0 && parents[i] < i ? AtRest[parents[i]].Put(rest[i]) : rest[i];
        }
    }

    public string[] Names { get; }

    public int[] Parents { get; }

    public Bone[] Rest { get; }

    /// <summary>At rest in model space.</summary>
    public Bone[] AtRest { get; }

    /// <summary>Its place, or -1.</summary>
    public int this[string name] => places.GetValueOrDefault(name, -1);

    /// <summary>A bone and all that hangs on it. Parents come before their children in the game's skeletons.</summary>
    public int[] Below(int bone)
    {
        if (below[bone] is { } known)
        {
            return known;
        }

        var on = new bool[Names.Length];
        var all = new List<int>();
        on[bone] = true;
        for (var i = bone; i < on.Length; i++)
        {
            if (i != bone)
            {
                on[i] = Parents[i] >= 0 && Parents[i] < i && on[Parents[i]];
            }

            if (on[i])
            {
                all.Add(i);
            }
        }

        return below[bone] = [.. all];
    }
}

/// <summary>
/// One character's pose for one frame: read from the game, changed here, written back. All in the character's own space;
/// <see cref="World"/> and <see cref="Local"/> go between that and the world. It knows nothing of the game, so it runs in the tests.
/// </summary>
public sealed class Rig(Skeleton skeleton)
{
    public Skeleton Skeleton { get; } = skeleton;

    public Bone[] Now { get; } = (Bone[])skeleton.AtRest.Clone();

    /// <summary>Where the character stands: their turn has no lean, their size is the same every way.</summary>
    public Bone Stands { get; set; } = Bone.None;

    public Vector3 World(Vector3 at) => Stands.At + Vector3.Transform(at * Stands.Size, Stands.Turn);

    public Vector3 Local(Vector3 at) => Vector3.Transform(at - Stands.At, Quaternion.Inverse(Stands.Turn)) / Stands.Size;

    public Vector3 WorldWay(Vector3 way) => Vector3.Transform(way, Stands.Turn);

    public Vector3 LocalWay(Vector3 way) => Vector3.Transform(way, Quaternion.Inverse(Stands.Turn));

    /// <summary>Metres in the world for one of the character's own.</summary>
    public float Scale => Stands.Size.Y;

    public Bone this[string name] => Skeleton[name] is >= 0 and var at ? Now[at] : Bone.None;

    public bool Has(string name) => Skeleton[name] >= 0;

    private static readonly string[] Joints =
    [
        "j_sebo_a", "j_sebo_b", "j_sebo_c", "j_kubi", "j_kao", "j_sako_l", "j_sako_r", "j_ude_a_l", "j_ude_a_r", "j_ude_b_l", "j_ude_b_r", "j_te_l", "j_te_r",
        "j_asi_a_l", "j_asi_a_r", "j_asi_b_l", "j_asi_b_r", "j_asi_c_l", "j_asi_c_r", "j_asi_d_l", "j_asi_d_r",
    ];

    private readonly int[] joints = [.. Joints.Select(j => skeleton[j]).Where(j => j >= 0 && skeleton.Parents[j] >= 0)];

    /// <summary>
    /// The first joint of the body that is torn off the one before it, or null when the body is one. For a few frames the game can
    /// have an arm that is hundreds of metres long, and nobody can be posed by that. Bodies that were made larger are far from it,
    /// and bones that mods add are not looked at: some are kept far away on purpose.
    /// </summary>
    public string? Torn()
    {
        const float Most = 2.5f;
        foreach (var joint in joints)
        {
            if (!(Vector3.DistanceSquared(Now[joint].At, Now[Skeleton.Parents[joint]].At) < Most * Most))
            {
                return Skeleton.Names[joint];
            }
        }

        return null;
    }

    /// <summary>Turns a bone, and all that hangs on it, around its own joint.</summary>
    public void Turn(int bone, Quaternion by) => Turn(bone, by, Now[bone].At);

    public void Turn(int bone, Quaternion by, Vector3 around)
    {
        foreach (var i in Skeleton.Below(bone))
        {
            Now[i] = Now[i] with { At = around + Vector3.Transform(Now[i].At - around, by), Turn = Quaternion.Normalize(by * Now[i].Turn) };
        }
    }

    /// <summary>Turns a bone until it is turned like this.</summary>
    public void TurnTo(int bone, Quaternion to) => Turn(bone, Quaternion.Normalize(to * Quaternion.Inverse(Now[bone].Turn)));

    /// <summary>All of it at once.</summary>
    public void Shift(Quaternion by, Vector3 around, Vector3 move)
    {
        for (var i = 0; i < Now.Length; i++)
        {
            Now[i] = Now[i] with { At = around + Vector3.Transform(Now[i].At - around, by) + move, Turn = Quaternion.Normalize(by * Now[i].Turn) };
        }
    }

    /// <summary>
    /// The face, the hair, a hat: skeletons of their own, in the body's space, that hang on one of its bones. They have been put there
    /// already when the body is posed, and stay behind if nobody moves them along with the bone.
    /// </summary>
    public void Along(in Bone was, in Bone now)
    {
        var by = Quaternion.Normalize(now.Turn * Quaternion.Inverse(was.Turn));
        Shift(by, was.At, now.At - was.At);
    }

    /// <summary>Back to how it is at rest, as told from its parent, with all below it.</summary>
    public void Reset(int bone)
    {
        foreach (var i in Skeleton.Below(bone))
        {
            Now[i] = Now[Skeleton.Parents[i]].Put(Skeleton.Rest[i]);
        }
    }

    private readonly Bone[] after = new Bone[skeleton.Names.Length];

    /// <summary>Towards another pose of the same bones, as told from the parents: 0 = as it is, 1 = as the other.</summary>
    public void Blend(ReadOnlySpan<Bone> before, float amount)
    {
        if (amount >= 1)
        {
            return;
        }

        Now.CopyTo(after, 0);
        for (var i = 0; i < Now.Length; i++)
        {
            var parent = Skeleton.Parents[i];
            if (parent < 0 || parent >= i)
            {
                Now[i] = Mix(before[i], after[i], amount);
                continue;
            }

            Now[i] = Now[parent].Put(Mix(before[i].From(before[parent]), after[i].From(after[parent]), amount));
        }
    }

    public static Bone Mix(in Bone a, in Bone b, float t) => new(Vector3.Lerp(a.At, b.At, t), Quaternion.Normalize(Quaternion.Slerp(a.Turn, b.Turn, t)), Vector3.Lerp(a.Size, b.Size, t));
}
