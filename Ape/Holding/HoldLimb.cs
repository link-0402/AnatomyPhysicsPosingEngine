using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace Ape.Holding;

/// <summary>A hand's own shape, read off the skeleton at rest. All of it as told from the wrist's bone.</summary>
internal sealed class HandShape
{
    private static readonly string[] Fingers = ["hito", "naka", "kusu", "ko"];

    public HandShape(Skeleton skeleton, bool left)
    {
        var s = left ? "_l" : "_r";
        Wrist = skeleton["j_te" + s];
        Finger = [.. Fingers.Select(f => (skeleton[$"j_{f}_a{s}"], skeleton[$"j_{f}_b{s}"]))];
        Thumb = (skeleton["j_oya_a" + s], skeleton["j_oya_b" + s]);
        Whole = Wrist >= 0 && Thumb.A >= 0 && Thumb.B >= 0 && Finger.All(f => f.A >= 0 && f.B >= 0);
        if (!Whole)
        {
            return;
        }

        Vector3 In(int bone) => skeleton.AtRest[bone].From(skeleton.AtRest[Wrist]).At;
        var knuckles = (In(Finger[0].A) + In(Finger[1].A) + In(Finger[2].A) + In(Finger[3].A)) / 4;
        Length = knuckles.Length();
        Along = Vector3.Normalize(knuckles);
        var across = In(Finger[0].A) - In(Finger[3].A);
        Index = Vector3.Normalize(across - (Along * Vector3.Dot(across, Along)));
        Palm = left ? Vector3.Cross(Along, Index) : Vector3.Cross(Index, Along);
        Knuckles = knuckles;
    }

    public bool Whole { get; }

    public int Wrist { get; }

    public (int A, int B)[] Finger { get; } = [];

    public (int A, int B) Thumb { get; }

    /// <summary>From the wrist to the knuckles, in metres of the character's own.</summary>
    public float Length { get; }

    /// <summary>The way the fingers go, the way the palm looks, and the way the first finger is off the last.</summary>
    public Vector3 Along { get; }

    public Vector3 Palm { get; }

    public Vector3 Index { get; }

    public Vector3 Knuckles { get; }

    /// <summary>The wrist's turn that has the palm look and the fingers go like this.</summary>
    public Quaternion Facing(Vector3 palm, Vector3 along) => NaturalArm.FrameTurn(Along, Palm, along, palm);
}

/// <summary>One arm's bones at rest, and what is remembered of it from frame to frame, so that it never jumps.</summary>
internal sealed class Limb
{
    private readonly ArmRest? rest;
    private readonly int side;
    private float? swing, twist, roll, shown;
    private float speed;
    private Vector3? angles;

    public Limb(Skeleton skeleton, bool left)
    {
        Left = left;
        side = left ? 0 : 1;
        Hand = new HandShape(skeleton, left);
        var s = left ? "_l" : "_r";
        int upper = skeleton["j_ude_a" + s], fore = skeleton["j_ude_b" + s], hand = skeleton["j_te" + s];
        if (!Hand.Whole || upper < 0 || fore < 0 || skeleton.Parents[fore] != upper || skeleton.Parents[hand] != fore)
        {
            return;
        }

        var local = skeleton.Rest;
        var hinge = NaturalArm.Hinge(local[fore].At, local[fore].Turn, local[hand].At);
        // How far a shoulder goes in the game's own animations, and a little more: as Slappy measured it.
        var limit = left ? new JointLimit(new(-138, 112), new(-100, 70), new(-132, 82)) : new JointLimit(new(-123, 150), new(-85, 101), new(-120, 84));
        rest = new ArmRest
        {
            UpperBone = upper, ForeBone = fore, HandBone = hand, Upper = local[upper].Turn, Fore = local[fore].Turn, Hand = local[hand].Turn,
            ForeOffset = local[hand].At, UpperHinge = hinge, ForeHinge = Vector3.Transform(hinge, Quaternion.Inverse(local[fore].Turn)),
            UpperLimit = limit, Wrist = NaturalArm.Wrist(side), ForeTwist = NaturalArm.ForeTwist(side),
        };
        if (skeleton["n_hte" + s] is >= 0 and var wrist && skeleton.Parents[wrist] == fore)
        {
            (rest.WristHelperBone, rest.WristHelper) = (wrist, local[wrist].Turn);
        }

        if (skeleton["n_hhiji" + s] is >= 0 and var elbow && skeleton.Parents[elbow] == fore)
        {
            (rest.ElbowHelperBone, rest.ElbowHelper) = (elbow, local[elbow].Turn);
        }

        (Upper, Fore) = (local[fore].At.Length(), local[hand].At.Length());
    }

    public bool Left { get; }

    public HandShape Hand { get; }

    public bool Whole => rest is not null;

    /// <summary>From the shoulder to the wrist, stretched, in metres of the character's own.</summary>
    public float Long => Upper + Fore;

    public float Upper { get; }

    public float Fore { get; }

    /// <summary>How far off a natural arm the last one was, in degrees.</summary>
    public float Bad { get; private set; }

    public void Forget() => (swing, twist, roll, angles, shown) = (null, null, null, null, null);

    /// <summary>
    /// Starts looking for the elbow's place anew: while the arm is hardly <paramref name="seen"/> yet, or when it is stuck in one no
    /// arm could be in.
    /// </summary>
    public void Settle(float seen)
    {
        if (seen < 0.06f || Bad > 60)
        {
            // Not where the elbow is now: it goes over from there.
            var from = shown;
            Forget();
            shown = from;
        }
    }

    /// <summary>
    /// The wrist to a spot, turned like this, with the elbow out towards <paramref name="pole"/> or wherever near that the wrist
    /// can do it. True when the arm is long enough.
    /// </summary>
    public bool Reach(Rig rig, Vector3 wrist, Quaternion turn, Vector3 pole, float seconds)
    {
        if (rest is null)
        {
            return false;
        }

        var (upper, fore, hand) = (rig.Now[rest.UpperBone], rig.Now[rest.ForeBone], rig.Now[rest.HandBone]);
        var parent = rig.Now[rig.Skeleton.Parents[rest.UpperBone]].Turn;
        var upperOffset = Vector3.Transform(fore.At - upper.At, Quaternion.Inverse(upper.Turn));
        var foreOffset = Vector3.Transform(hand.At - fore.At, Quaternion.Inverse(fore.Turn));
        var (a, b) = (upperOffset.Length(), foreOffset.Length());
        var way = wrist - upper.At;
        var far = way.Length();
        // The nearest and the farthest a wrist can be. With one half of the arm many times the other there is nothing between them.
        var (least, most) = (MathF.Abs(a - b) + 0.03f, (a + b) * 0.995f);
        if (a < 0.01f || b < 0.01f || far < 0.01f || !(least < most))
        {
            return false;
        }

        way /= far;
        var d = Math.Clamp(far, least, most);
        swing = NaturalArm.Search(rest, side, parent, upper.At, way, d, a, b, pole, turn, twist, swing ?? 0, swing is null ? null : MathF.Max(1, 420 * seconds), upperOffset, foreOffset, out _);
        // The search goes in steps, and at times over to quite another side. The elbow follows it like something with weight.
        if (shown is { } was)
        {
            const float Pull = 9;
            var on = Math.Min(seconds, 0.05f);
            speed = (speed + (Pull * Pull * on * MathF.IEEERemainder(swing.Value - was, 360f))) / (1 + (2 * Pull * on) + (Pull * Pull * on * on));
            shown = was + (speed * on);
        }
        else
        {
            (shown, speed) = (swing, 0);
        }

        var arm = NaturalArm.Pose(rest, side, parent, upper.At, way, d, a, b, NaturalArm.Swung(pole, way, shown.Value), turn, twist, upperOffset, foreOffset, roll, angles, 720 * MathF.Max(seconds, 0.002f));
        (twist, roll, angles, Bad) = (arm.Twist, arm.ForeRoll, arm.HandAngles, arm.Bad);
        rig.TurnTo(rest.UpperBone, arm.Upper);
        rig.TurnTo(rest.ForeBone, arm.Fore);
        rig.Reset(rest.HandBone);
        rig.TurnTo(rest.HandBone, arm.Hand);
        // Skin round the wrist and the elbow is carried by helpers between the bones.
        if (rest.WristHelperBone >= 0)
        {
            rig.TurnTo(rest.WristHelperBone, arm.Fore * NaturalArm.WristHelper(rest, Quaternion.Inverse(arm.Fore) * arm.Hand));
        }

        if (rest.ElbowHelperBone >= 0)
        {
            rig.TurnTo(rest.ElbowHelperBone, arm.Fore * NaturalArm.ElbowHelper(rest, Quaternion.Inverse(arm.Upper) * arm.Fore));
        }

        return far <= (a + b) * 1.03f;
    }
}

/// <summary>A hand closed round something: where the wrist is, as the thing's own space has it, and how the fingers bend.</summary>
internal sealed class Grasp
{
    private const float Step = 2 * MathF.PI / 180;
    private readonly float[] first = new float[4], second = new float[4];
    private Quaternion thumb = Quaternion.Identity;
    private float thumbBend;

    /// <summary>The wrist, off the tube's own middle; both as (its left, up, ahead).</summary>
    public Vector3 Wrist { get; private set; }

    public Vector3 Palm { get; private set; }

    public Vector3 Along { get; private set; }

    /// <summary>
    /// Works out a hand round a tube, all in the space of the hand's owner.
    /// <paramref name="degrees"/>: where round it the palm lies; <paramref name="up"/>: how high;
    /// <paramref name="over"/>: the fingers go this many degrees up from straight round;
    /// <paramref name="thumbTo"/>: where round it the thumb's tip should end.
    /// </summary>
    public static Grasp Round(Rig rig, HandShape hand, Tube tube, float degrees, float up, float over, float thumbTo, bool indexUp = true)
    {
        var made = new Grasp();
        var (at, outward) = tube.On(degrees, up);
        var palm = -outward;
        // The first finger's side is up, so which way the fingers go round follows from which hand it is.
        var index = indexUp ? tube.Up : -tube.Up;
        var right = Vector3.Dot(Vector3.Cross(hand.Along, hand.Palm), hand.Index) > 0;
        var along = right ? Vector3.Cross(palm, index) : Vector3.Cross(index, palm);
        along = Vector3.Normalize(Vector3.Transform(along, Quaternion.CreateFromAxisAngle(palm, (right ? 1 : -1) * over * MathF.PI / 180)));
        var turn = hand.Facing(palm, along);
        var thick = hand.Length * 0.2f;
        // The palm touches a little before the knuckles.
        var wrist = at - (palm * thick) - Vector3.Transform(hand.Knuckles * 0.72f, turn);
        made.Wrist = InTube(tube, wrist - tube.At);
        made.Palm = InTube(tube, palm);
        made.Along = InTube(tube, along);

        // The hand as it would be there, at rest, and then its fingers bent until they touch.
        var place = new Bone(wrist, turn, Vector3.One);
        Bone Rest(int bone) => rig.Skeleton.Rest[bone];
        var bend = Vector3.Normalize(Vector3.Cross(along, palm));
        var thin = hand.Length * 0.115f;
        for (var f = 0; f < 4; f++)
        {
            var (a, b) = hand.Finger[f];
            var root = place.Put(Rest(a)).At;
            var one = Rest(b).At.Length();
            var two = one * (f == 3 ? 1.15f : 1.2f);
            var (angle, more) = (-12f * MathF.PI / 180, 0f);
            Vector3 Way(float by) => Vector3.Transform(along, Quaternion.CreateFromAxisAngle(bend, by));
            while (angle < 1.5f && tube.Off(root + (Way(angle) * one)) > thin && tube.Off(root + (Way(angle) * one * 0.5f)) > thin)
            {
                angle += Step;
            }

            var joint = root + (Way(angle) * one);
            while (more < 1.7f && tube.Off(joint + (Way(angle + more) * two)) > thin && tube.Off(joint + (Way(angle + more) * two * 0.5f)) > thin)
            {
                more += Step;
            }

            (made.first[f], made.second[f]) = (angle, more);
        }

        // The thumb lies round the other way: of all it can do, what is on the skin and ends nearest to where it should.
        var (ta, tb) = hand.Thumb;
        var base0 = place.Put(Rest(ta));
        var long1 = Rest(tb).At;
        var (goal, outGoal) = tube.On(thumbTo, up + (hand.Length * 0.3f));
        goal += outGoal * thin;
        var best = float.MaxValue;
        for (var i = -14; i <= 14; i++)
        {
            for (var j = -7; j <= 7; j++)
            {
                var tried = Quaternion.CreateFromAxisAngle(along, i * 0.14f) * Quaternion.CreateFromAxisAngle(palm, j * 0.14f);
                var bone = base0 with { Turn = tried * base0.Turn };
                var joint = bone.Put(Rest(tb));
                var way = Vector3.Normalize(joint.At - bone.At);
                var axis = Vector3.Cross(way, palm);
                axis = axis.LengthSquared() > 1e-5f ? Vector3.Normalize(axis) : bend;
                for (var k = 0; k <= 6; k++)
                {
                    var tip = Vector3.Transform(way, Quaternion.CreateFromAxisAngle(axis, k * 0.14f)) * long1.Length() * 0.62f;
                    var bad = Vector3.DistanceSquared(joint.At + tip, goal) * 1.5f;
                    foreach (var spot in (ReadOnlySpan<Vector3>)[joint.At, joint.At + (tip / 2), joint.At + tip])
                    {
                        var off = tube.Off(spot) - thin;
                        bad += off * off * (off < 0 ? 30 : 3);
                    }

                    bad += ((i * i) + (j * j) + (k * k)) * 2e-6f;
                    if (bad < best)
                    {
                        (best, made.thumb, made.thumbBend) = (bad, Quaternion.Normalize(Quaternion.Inverse(turn) * tried * turn), k * 0.14f);
                    }
                }
            }
        }

        return made;
    }

    /// <summary>A hand that lies there with its fingers bent so much, in radians, and holds nothing.</summary>
    public static Grasp Loose(float bent)
    {
        var made = new Grasp();
        Array.Fill(made.first, bent);
        Array.Fill(made.second, bent * 1.2f);
        return made;
    }

    private static Vector3 InTube(in Tube tube, Vector3 v) => new(Vector3.Dot(v, Vector3.Cross(tube.Up, tube.Ahead)), Vector3.Dot(v, tube.Up), Vector3.Dot(v, tube.Ahead));

    public static Vector3 OfTube(in Tube tube, Vector3 v) => (Vector3.Cross(tube.Up, tube.Ahead) * v.X) + (tube.Up * v.Y) + (tube.Ahead * v.Z);

    /// <summary>Where the wrist has to be and how turned, now.</summary>
    public (Vector3 At, Quaternion Turn) For(in Tube tube, HandShape hand) => (tube.At + OfTube(tube, Wrist), hand.Facing(OfTube(tube, Palm), OfTube(tube, Along)));

    /// <summary>Bends the fingers, the wrist being in its place. <paramref name="tight"/>: 1 = on the skin, less is more open.</summary>
    public void Close(Rig rig, HandShape hand, float tight)
    {
        var wrist = rig.Now[hand.Wrist].Turn;
        var (along, palm) = (Vector3.Transform(hand.Along, wrist), Vector3.Transform(hand.Palm, wrist));
        var bend = Vector3.Normalize(Vector3.Cross(along, palm));
        for (var f = 0; f < 4; f++)
        {
            rig.Turn(hand.Finger[f].A, Quaternion.CreateFromAxisAngle(bend, first[f] * tight));
            rig.Turn(hand.Finger[f].B, Quaternion.CreateFromAxisAngle(bend, second[f] * tight));
        }

        rig.Turn(hand.Thumb.A, Quaternion.Normalize(wrist * Quaternion.Slerp(Quaternion.Identity, thumb, tight) * Quaternion.Inverse(wrist)));
        var way = rig.Now[hand.Thumb.B].At - rig.Now[hand.Thumb.A].At;
        var axis = Vector3.Cross(way, palm);
        rig.Turn(hand.Thumb.B, Quaternion.CreateFromAxisAngle(axis.LengthSquared() > 1e-8f ? Vector3.Normalize(axis) : bend, thumbBend * tight));
    }
}
