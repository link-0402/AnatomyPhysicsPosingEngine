using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace Ape.Holding;

/// <summary>What the two are doing this moment, everything from 0 to 1.</summary>
/// <param name="Hold">The hands are there: 0 while nobody holds anybody.</param>
/// <param name="Squeeze">How hard.</param>
/// <param name="Air">What is left of the breath.</param>
/// <param name="Fight">How much the held one is struggling.</param>
/// <param name="Two">With both hands.</param>
/// <param name="Left">With the left one, when it is one.</param>
/// <param name="Time">Seconds, for everything that trembles.</param>
/// <param name="Lift">How far up the held one is taken, of what the two bodies allow (<see cref="ThroatHold.Room"/>).</param>
/// <param name="Still">Somebody else has the held one by the wrists: they do not come to the holder, and have no hands to help themselves with.</param>
/// <param name="Behind">From behind: one arm goes round the throat, two hands go round the neck.</param>
public readonly record struct Moment(float Hold, float Squeeze, float Air, float Fight, bool Two, bool Left, double Time, bool Behind = false, float Lift = 0, float Still = 0);

/// <summary>
/// Two bodies and the hands between them: the one who holds and the one who is held. One of these lasts as long as the hold does.
/// It poses both for a frame, from however the game has them.
/// </summary>
public sealed class ThroatHold(Skeleton holder, Skeleton held, ushort heldRace)
{
    private readonly Limb[] holds = [new(holder, true), new(holder, false)], grabs = [new(held, true), new(held, false)];
    private readonly Grasp?[] onNeck = new Grasp?[2], onArm = new Grasp?[2];
    private readonly (float Fore, float Wide, float Back) neck = Tube.Neck(heldRace);
    /// <summary>Seconds it takes to go over from one hand to two, or to the other one.</summary>
    private const float Change = 0.45f;

    private (bool Two, bool Left, bool Behind)? made;
    private Vector3 elbow, end;
    private float raised;
    private float twist;
    private (Quaternion Turn, Vector3 Move) turned = (Quaternion.Identity, Vector3.Zero);
    private readonly Bone[] holderBefore = new Bone[holder.Names.Length], heldBefore = new Bone[held.Names.Length];
    private double last;
    private Vector3 shoulder, throat;

    // Going over from one hand to two and back: how much each hand is there, how much both are, and from where each goes on.
    private readonly float[] there = new float[2];
    private readonly (Vector3 Wrist, Quaternion Turn)[] holdAt = new (Vector3, Quaternion)[2], holdFrom = new (Vector3, Quaternion)[2], grabAt = new (Vector3, Quaternion)[2], grabFrom = new (Vector3, Quaternion)[2];
    private float both, since = 1;

    /// <summary>Both have everything that is needed.</summary>
    public bool Whole => holds.All(l => l.Whole) && grabs.All(l => l.Whole) && held["j_kubi"] >= 0 && held["j_kao"] >= 0;

    /// <summary>The arms were long enough.</summary>
    public bool Reached { get; private set; }

    /// <summary>How far off a natural arm each is: the holder's left and right, the other's left and right.</summary>
    public float[] Bad => [holds[0].Bad, holds[1].Bad, grabs[0].Bad, grabs[1].Bad];

    /// <summary>The throat is too high up, or too far down, for the arm.</summary>
    public bool TooFar { get; private set; }

    /// <summary>
    /// How far off the ground the held one can be lifted, in metres: until the throat is well over the holder's shoulder. Nothing
    /// when it is there already.
    /// </summary>
    public float Room { get; private set; }

    private void Lift(Rig a, Rig b, in Moment now)
    {
        raised = 0;
        var top = holds[1].Long * a.Scale * (0.62f - (now.Behind ? 0.24f * (1 - both) : 0));
        Room = Math.Clamp(top - Rise(a, b), 0, 0.5f);
        Room = Room < 0.04f ? 0 : Room;
        raised = Room * Math.Clamp(now.Lift, 0, 1) * (1 - now.Still);
    }

    /// <summary>
    /// How far apart they should stand, in metres on the ground, so that the arm is comfortably bent. By where the shoulder and
    /// the throat are, slowly followed: whoever kneels or sits down is held there, and breathing does not rock anybody.
    /// </summary>
    private float Apart(Rig a, Rig b, in Moment now)
    {
        var two = both;
        var far = 0f;
        var tooFar = false;
        if (now.Behind && two < 1)
        {
            // The elbow comes out in front of the throat, and the chest to the back.
            var (upper, r) = (holds[1].Upper * a.Scale, holds[1].Fore * a.Scale * Thick);
            var rise = Rise(a, b);
            var (aside, at) = (MathF.Abs((shoulder.X * a.Scale) - (holds[1].Fore * a.Scale * Across)), rise - (Slope(rise) * holds[1].Fore * a.Scale * Across));
            tooFar = (aside * aside) + (at * at) > upper * upper * 0.96f;
            var ahead = MathF.Sqrt(MathF.Max(upper * upper * 0.04f, (upper * upper) - (aside * aside) - (at * at)));
            var chest = 0.55f * ((shoulder.X * a.Scale) + (MathF.Abs(b["j_ude_a_l"].At.X - b["j_ude_a_r"].At.X) / 2 * b.Scale));
            var gets = ahead - (neck.Fore * b.Scale) - r;
            // With a big chest the arm does not get round by itself: that shoulder comes forward, as far as a back turns.
            var wide = MathF.Max(0.01f, shoulder.X * a.Scale);
            twist = MathF.Asin(Math.Clamp((chest - gets) / wide, 0, 0.5f));
            far = (shoulder.Z * a.Scale) + MathF.Max(chest * 0.8f, gets + (wide * MathF.Sin(twist))) - (throat.Z * b.Scale);
            if (two <= 0)
            {
                TooFar = tooFar;
                return far;
            }
        }

        var (up, side) = (b.Stands.At.Y + raised + (throat.Y * b.Scale) - a.Stands.At.Y - (shoulder.Y * a.Scale), shoulder.X * a.Scale * (0.9f + (0.1f * two)));
        var arm = holds[1].Long * a.Scale;
        TooFar = (up * up) + (side * side) > arm * arm * 0.8f;
        var reach = arm * (0.86f - (0.04f * two));
        var flat = MathF.Sqrt(MathF.Max(reach * reach * 0.2f, (reach * reach) - (up * up) - (side * side)));
        var hands = flat + (shoulder.Z * a.Scale) + (holds[1].Hand.Length * a.Scale * 0.75f) + ((now.Behind ? neck.Back - throat.Z : neck.Fore + throat.Z) * b.Scale);
        TooFar = two < 0.5f && now.Behind ? tooFar : TooFar;
        return now.Behind ? far + ((hands - far) * two) : hands;
    }

    /// <summary>How thick a forearm is for its length, and how far along it the throat lies.</summary>
    private const float Thick = 0.135f, Across = 0.5f;

    /// <summary>How far the throat is above the shoulder of the one behind, in the world.</summary>
    private float Rise(Rig a, Rig b) => b.Stands.At.Y + raised + ((throat.Y + 0.025f) * b.Scale) - a.Stands.At.Y - (shoulder.Y * a.Scale);

    /// <summary>How steeply the forearm goes up from the elbow: more for whoever has to reach up.</summary>
    private static float Slope(float rise) => Math.Clamp(0.2f + (rise * 1.6f), 0, 0.7f);

    /// <summary>
    /// From behind with one arm: the forearm lies across the throat and the hand goes on round the other side of the neck. In the
    /// space of the arm's owner: where the wrist is, how the hand is turned, and where the elbow comes to be.
    /// </summary>
    private (Vector3 Wrist, Quaternion Turn, Vector3 Elbow) Round(Rig a, Rig b, Limb limb, in Tube throatThere, in Moment now)
    {
        // Straight lines on the ground, whatever the neck leans.
        var own = limb.Left ? Vector3.UnitX : -Vector3.UnitX;
        var ahead = Vector3.UnitZ;
        var way = Vector3.Normalize((-own * MathF.Sqrt(1 - MathF.Pow(Slope(Rise(a, b)), 2))) + (Vector3.UnitY * Slope(Rise(a, b))) - (ahead * 0.12f));
        var touch = throatThere.At + (throatThere.Ahead * (throatThere.Fore + (limb.Fore * Thick * (1.08f - (0.16f * now.Squeeze)))));
        var wrist = touch + (way * limb.Fore * (1 - Across));
        var along = Vector3.Normalize(way + (ahead * -0.75f));
        var palm = -ahead - (along * Vector3.Dot(-ahead, along));
        return (wrist, limb.Hand.Facing(Vector3.Normalize(palm), along), touch - (way * limb.Fore * Across));
    }

    private void Follow(Rig a, Rig b, float seconds)
    {
        var one = (a["j_ude_a_l"].At + a["j_ude_a_r"].At) / 2;
        one.X = MathF.Abs(a["j_ude_a_l"].At.X - a["j_ude_a_r"].At.X) / 2;
        var t = throat == default ? 1 : 1 - MathF.Exp(-seconds / 0.4f);
        (shoulder, throat) = (Vector3.Lerp(shoulder, one, t), Vector3.Lerp(throat, b["j_kubi"].At, t));
    }

    /// <summary>
    /// Stands them face to face, or one at the other's back. The holder turns where they are, the held one comes to them. Only the picture moves:
    /// to the game both stay where they stand.
    /// </summary>
    private void Meet(Rig a, Rig b, in Moment now)
    {
        var way = b.Stands.At - a.Stands.At;
        way.Y = 0;
        way = way.Length() > 0.05f ? Vector3.Normalize(way) : a.WorldWay(Vector3.UnitZ);
        static Quaternion Facing(Vector3 to) => Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.Atan2(to.X, to.Z));
        var t = Ease(now.Hold);
        var behind = now.Behind ? -1 : 1;
        void Go(Rig rig, Vector3 to, Vector3 facing)
        {
            var turn = Quaternion.Slerp(Quaternion.Identity, Quaternion.Normalize(Quaternion.Inverse(rig.Stands.Turn) * Facing(facing)), t);
            var move = Vector3.Lerp(Vector3.Zero, rig.Local(to), t);
            // Until all is posed the rig stands there, so that ahead is ahead for whoever is posed.
            rig.Stands = rig.Stands with { At = rig.World(move), Turn = Quaternion.Normalize(rig.Stands.Turn * turn) };
            if (ReferenceEquals(rig, a))
            {
                turned = (turn, move);
            }

            if (ReferenceEquals(rig, b))
            {
                Away = (turn, move);
            }
        }

        var (atA, looksA, atB, looksB) = WhoGoes(a, b, way, Apart(a, b, now), now, behind * throat.X * b.Scale);
        Go(a, atA, looksA);
        Go(b, atB + new Vector3(0, raised, 0), looksB);
    }

    /// <summary>Where the held one was put beside where they stand.</summary>
    public (Quaternion Turn, Vector3 Move) Away { get; private set; } = (Quaternion.Identity, Vector3.Zero);

    private static float Ease(float t) => t * t * (3 - (2 * t));

    /// <summary>A shake that never repeats exactly, about -1 to 1.</summary>
    private static float Shake(double time, float seed) => (float)((Math.Sin((time * 13.1) + seed) * 0.5) + (Math.Sin((time * 21.7) + (seed * 2.3)) * 0.3) + (Math.Sin((time * 7.3) + (seed * 5.1)) * 0.2));

    private static Quaternion About(Vector3 axis, float degrees) => Quaternion.CreateFromAxisAngle(axis, degrees * MathF.PI / 180);

    public Tube On(Rig b) => Neck(b);

    public float Tall => 0.075f;

    public string Bone => "j_kubi";

    /// <summary>The neck to hold, in the held one's space.</summary>
    public Tube Neck(Rig b)
    {
        var (low, high) = (b["j_kubi"], b["j_kao"]);
        var up = Vector3.Normalize(high.At - low.At);
        var ahead = Vector3.Transform(Vector3.Transform(Vector3.UnitZ, Quaternion.Inverse(b.Skeleton.AtRest[b.Skeleton["j_kubi"]].Turn)), low.Turn);
        ahead = Vector3.Normalize(ahead - (up * Vector3.Dot(ahead, up)));
        var at = low.At + ((high.At - low.At) * 0.36f);
        return new Tube(at, up, ahead, neck.Wide, neck.Fore, neck.Back);
    }

    /// <summary>A forearm, <paramref name="along"/> of the way from the elbow to the wrist, in its owner's space.</summary>
    private static Tube Forearm(Rig rig, bool left, float along, Vector3 ahead)
    {
        return Forearm(rig[left ? "j_ude_b_l" : "j_ude_b_r"].At, rig[left ? "j_te_l" : "j_te_r"].At, along, ahead);
    }

    private static Tube Forearm(Vector3 elbow, Vector3 wrist, float along, Vector3 ahead)
    {
        var up = Vector3.Normalize(wrist - elbow);
        ahead = Vector3.Normalize(ahead - (up * Vector3.Dot(ahead, up)));
        var thick = Vector3.Distance(elbow, wrist) * Thick;
        return new Tube(Vector3.Lerp(elbow, wrist, along), up, ahead, thick, thick, thick);
    }

    /// <summary>Poses both. Their <see cref="Rig.Now"/> is how the game has them before, and how they are to be drawn after.</summary>
    public void Pose(Rig a, Rig b, in Moment now)
    {
        if (!Whole || now.Hold <= 0)
        {
            return;
        }

        var (one, other) = (a.Stands, b.Stands);
        Work(a, b, now);
        // To the game they stand where they stood, and only their bones are elsewhere.
        (a.Stands, b.Stands) = (one, other);
        a.Shift(turned.Turn, Vector3.Zero, turned.Move);
        b.Shift(Away.Turn, Vector3.Zero, Away.Move);
    }

    private void Work(Rig a, Rig b, in Moment now)
    {
        var seconds = (float)Math.Clamp(now.Time - last, 0, 0.1);
        last = now.Time;
        if (made != (now.Two, now.Left, now.Behind))
        {
            var first = made is null || made.Value.Behind != now.Behind;
            made = (now.Two, now.Left, now.Behind);
            Array.Clear(onNeck);
            Array.Clear(onArm);
            since = first ? 1 : 0;
            for (var i = 0; i < 2; i++)
            {
                var on = now.Two || now.Left == (i == 0);
                (holdFrom[i], grabFrom[i]) = (holdAt[i], grabAt[i]);
                if (first)
                {
                    (there[i], both) = (on ? 1 : 0, now.Two ? 1 : 0);
                    grabs[i].Forget();
                }

                if (there[i] <= 0 || first)
                {
                    holds[i].Forget();
                }
            }
        }

        since = Math.Min(1, since + (seconds / Change));
        both = Math.Clamp(both + ((now.Two ? seconds : -seconds) / Change), 0, 1);

        Follow(a, b, seconds);
        Lift(a, b, now);
        Meet(a, b, now);
        HeldBody(b, now);
        Dangle(b, now);
        if (now.Behind)
        {
            Aside(a, now);
        }

        // The hands on the neck.
        var arms = Math.Clamp((now.Hold - 0.25f) / 0.75f, 0, 1);
        var neckThere = Neck(b).To(b, a);
        if (now.Behind)
        {
            // Seen from there a neck is as it is from the front, only the other way round.
            neckThere = neckThere with { Ahead = -neckThere.Ahead, Fore = neckThere.Back, Back = neckThere.Fore };
        }

        var wraps = now.Behind && !now.Two;
        a.Now.CopyTo(holderBefore, 0);
        Reached = true;
        for (var i = 0; i < 2; i++)
        {
            var on = now.Two || now.Left == (i == 0);
            var coming = on && there[i] < since;
            there[i] = Math.Clamp(there[i] + ((on ? seconds : -seconds) / Change), 0, 1);
            if (there[i] <= 0)
            {
                continue;
            }

            var (limb, side) = (holds[i], i == 0 ? -1 : 1);
            var arm = arms * Ease(there[i]);
            // Seen by the holder the held one's left is to the right: a right hand lies there.
            onNeck[i] ??= !on ? null : wraps ? Grasp.Loose(0.45f) : Grasp.Round(a, limb.Hand, neckThere, side * (now.Two ? 62 : 44), 0, now.Two ? 14 : 8, now.Two ? side * 6 : side * -58);
            var (wrist, turn) = onNeck[i]?.For(neckThere, limb.Hand) ?? holdFrom[i];
            var pole = new Vector3(side * -0.55f, -1, -0.15f);
            if (wraps && on)
            {
                (wrist, turn, elbow) = Round(a, b, limb, Neck(b).To(b, a), now);
                end = wrist;
                pole = Vector3.Normalize(elbow - a[limb.Left ? "j_ude_a_l" : "j_ude_a_r"].At);
            }

            (wrist, turn) = holdAt[i] = coming ? (wrist, turn) : GoOn(holdFrom[i], (wrist, turn));
            limb.Settle(arm);
            (wrist, turn) = OnTheWay(a, limb, wrist, turn, Ease(arm));
            if (wraps && on)
            {
                // Round the shoulder on the way there, and not through it.
                wrist += new Vector3(side * -0.2f, 0, 0.06f) * MathF.Sin(MathF.PI * Ease(arm));
            }

            Reached &= limb.Reach(a, wrist, turn, wraps && on ? Vector3.Normalize(Vector3.Lerp(new Vector3(side * -0.6f, 0.1f, -1), pole, Ease(arm))) : Elbow(pole, Ease(arm)), seconds);
            onNeck[i]?.Close(a, limb.Hand, Ease(arm) * (0.55f + (0.45f * Math.Clamp(now.Squeeze * 2, 0, 1))));
        }

        a.Blend(holderBefore, Ease(Math.Min(1, arms * 3)));

        // The other one's hands on those arms, a moment later.
        var late = Math.Clamp((now.Hold - 0.45f) / 0.55f, 0, 1);
        // With the last of the breath they slip off. The arms stay led to where they held and go limp from there, all at once:
        // led down to the sides, the wrists would come by places no wrist can turn to.
        var strength = Ease(Math.Clamp(now.Air * 5, 0, 1)) * (1 - now.Still);
        if (late <= 0 || strength <= 0)
        {
            return;
        }

        b.Now.CopyTo(heldBefore, 0);
        for (var i = 0; i < 2; i++)
        {
            var (limb, side) = (grabs[i], i == 0 ? 1 : -1);
            // Whose arm: with two, the one on this side; with one, both hands on it, one before the other.
            var arm = now.Two ? i == 1 : now.Left;
            var near = !now.Two && (now.Left ? i == 1 : i == 0);
            if (now.Behind)
            {
                Clutch(a, b, i, late, seconds, now);
                continue;
            }

            var pipe = Forearm(a, arm, now.Two || near ? 0.86f : 0.52f, a.LocalWay(b.WorldWay(Vector3.UnitZ))).To(a, b);
            pipe = pipe with { Ahead = Vector3.Normalize(Vector3.UnitY - (pipe.Up * Vector3.Dot(Vector3.UnitY, pipe.Up))) };
            // From outside, with the thumb underneath: a palm that lies on the far side of the arm would need a broken wrist.
            var from = Vector3.Dot(Vector3.Cross(pipe.Up, pipe.Ahead), Vector3.UnitX) > 0 ? side : -side;
            onArm[i] ??= Grasp.Round(b, limb.Hand, pipe, from * 84, 0, 0, from * -90, Vector3.Dot(pipe.Up, Vector3.UnitZ) < 0);
            var (wrist, turn) = onArm[i]!.For(pipe, limb.Hand);
            (wrist, turn) = grabAt[i] = GoOn(grabFrom[i], (wrist, turn));
            wrist += new Vector3(Shake(now.Time, i), Shake(now.Time, i + 7), 0) * (0.004f * now.Fight);
            limb.Settle(late);
            (wrist, turn) = OnTheWay(b, limb, wrist, turn, Ease(late));
            limb.Reach(b, wrist, turn, Elbow(new Vector3(side * 0.7f, -1, 0), Ease(late)), seconds);
            onArm[i]!.Close(b, limb.Hand, Ease(late));
        }

        b.Blend(heldBefore, Ease(Math.Min(1, late * 3)) * strength);
    }

    /// <summary>
    /// Held from behind: both hands pull at the arm in front of the throat, fingers over the top of it; or lie on the fingers there.
    /// </summary>
    private void Clutch(Rig a, Rig b, int i, float late, float seconds, in Moment now)
    {
        var (limb, side) = (grabs[i], i == 0 ? 1 : -1);
        Tube pipe;
        if (now.Two)
        {
            var fingers = holds[0].Hand.Length * a.Scale / b.Scale * 0.25f;
            pipe = Neck(b) is var n ? n with { Wide = n.Wide + fingers, Fore = n.Fore + fingers, Back = n.Back + fingers } : default;
            onArm[i] ??= Grasp.Round(b, limb.Hand, pipe, side * 48, -0.01f, 42, side * 100);
        }
        else
        {
            // The hand on the side of the wrist, and the one on the side of the elbow.
            // The arm as it will lie there, and not on its way: it swings right past them.
            pipe = Forearm(elbow, end, now.Left == (i == 0) ? 0.3f : 0.78f, a.LocalWay(b.WorldWay(Vector3.UnitZ))).To(a, b);
            onArm[i] ??= Grasp.Round(b, limb.Hand, pipe, 0, 0, 0, 0, !now.Left == (i == 0));
        }

        var (wrist, turn) = onArm[i]!.For(pipe, limb.Hand);
        (wrist, turn) = grabAt[i] = GoOn(grabFrom[i], (wrist, turn));
        wrist += new Vector3(Shake(now.Time, i), Shake(now.Time, i + 7), 0) * (0.004f * now.Fight);
        limb.Settle(late);
        (wrist, turn) = OnTheWay(b, limb, wrist, turn, Ease(late));
        limb.Reach(b, wrist, turn, Elbow(new Vector3(side * 0.7f, -1, 0), Ease(late)), seconds);
        onArm[i]!.Close(b, limb.Hand, Ease(late));
    }

    /// <summary>The one behind leans the head to the side that the arm does not come from: two heads do not fit into one place.</summary>
    private void Aside(Rig a, in Moment now)
    {
        var to = (now.Left ? 1 : -1) * (1 - both) * Ease(now.Hold);
        foreach (var (name, by) in (ReadOnlySpan<(string, float)>)[("j_sebo_b", -1f), ("j_kubi", 1f)])
        {
            if (a.Skeleton[name] is >= 0 and var bone)
            {
                a.Turn(bone, Quaternion.CreateFromAxisAngle(Vector3.UnitY, to * by * twist));
            }
        }

        foreach (var (name, by) in (ReadOnlySpan<(string, float)>)[("j_kubi", 12), ("j_kao", 11)])
        {
            if (a.Skeleton[name] is >= 0 and var bone)
            {
                a.Turn(bone, About(Vector3.UnitZ, to * by));
            }
        }
    }

    /// <summary>
    /// Where the elbow points: down when the hand is up, and back when the arm hangs. Down along an arm that hangs is no way at
    /// all, and the elbow would flip from side to side as it goes past.
    /// </summary>
    private static Vector3 Elbow(Vector3 up, float t) => Vector3.Normalize(Vector3.Lerp(new Vector3(up.X * 0.5f, 0.1f, -1), up, t));

    /// <summary>From where a hand was when the hold changed to where it is to be now.</summary>
    private (Vector3 Wrist, Quaternion Turn) GoOn((Vector3 Wrist, Quaternion Turn) from, (Vector3 Wrist, Quaternion Turn) to) =>
        since >= 1 || from.Turn == default ? to : (Vector3.Lerp(from.Wrist, to.Wrist, Ease(since)), Quaternion.Slerp(from.Turn, to.Turn, Ease(since)));

    /// <summary>
    /// Between where the game has the hand and where it goes. The hand is led there and the arm follows: going over from one pose
    /// of the arm to the other joint by joint, a shoulder can take the long way round.
    /// </summary>
    private static (Vector3 Wrist, Quaternion Turn) OnTheWay(Rig rig, Limb limb, Vector3 wrist, Quaternion turn, float t)
    {
        var from = rig.Now[limb.Hand.Wrist];
        return (Vector3.Lerp(from.At, wrist, t), Quaternion.Slerp(from.Turn, turn, t));
    }

    /// <summary>Off the ground: the toes stay down as long as they can, then the legs hang, and kick.</summary>
    private void Dangle(Rig b, in Moment now)
    {
        var off = raised / b.Scale * Ease(now.Hold);
        var hangs = Ease(Math.Clamp(off / 0.12f, 0, 1));
        if (hangs <= 0)
        {
            return;
        }

        b.Now.CopyTo(heldBefore, 0);
        var kick = Math.Clamp((now.Fight * 0.9f) + (0.35f * Math.Clamp((0.7f - now.Air) * 2, 0, 1)), 0, 1) * Math.Clamp(now.Air * 5, 0, 1);
        for (var side = 0; side < 2; side++)
        {
            var (left, phase) = (side == 0, side * 2.6f);
            var (thigh, knee, foot) = (b.Skeleton[left ? "j_asi_a_l" : "j_asi_a_r"], b.Skeleton[left ? "j_asi_b_l" : "j_asi_b_r"], b.Skeleton[left ? "j_asi_d_l" : "j_asi_d_r"]);
            if (thigh < 0 || knee < 0 || foot < 0)
            {
                continue;
            }

            foreach (var bone in (ReadOnlySpan<int>)[thigh, knee, foot])
            {
                b.TurnTo(bone, b.Now[b.Skeleton.Parents[bone]].Put(b.Skeleton.Rest[bone]).Turn);
            }

            var swing = (float)Math.Sin((now.Time * 7.5) + phase);
            var idle = (float)Math.Sin((now.Time * 1.7) + phase);
            b.Turn(thigh, About(Vector3.UnitX, -7 - (2 * idle) - (kick * (12 + (20 * swing)))));
            b.Turn(knee, About(Vector3.UnitX, 12 + (3 * idle) + (kick * (22 - (18 * swing)))));
            b.Turn(foot, About(Vector3.UnitX, 38));
        }

        b.Blend(heldBefore, hangs);
    }

    /// <summary>The held one's back, neck and head: pushed back, chin up, and more of everything as the air goes.</summary>
    private void HeldBody(Rig b, in Moment now)
    {
        b.Now.CopyTo(heldBefore, 0);
        var need = 1 - now.Air;
        var shake = now.Fight + (need * 0.35f * now.Squeeze);
        var room = now.Behind ? 0.1f : 1;
        void Lean(string name, float back, float side, float round)
        {
            // From behind somebody is there.
            back *= room;
            if (b.Skeleton[name] is >= 0 and var bone)
            {
                b.Turn(bone, Quaternion.Normalize(About(Vector3.UnitX, -back) * About(Vector3.UnitZ, side) * About(Vector3.UnitY, round)));
            }
        }

        // The neck and head as they are at rest first: looking at things would twist the neck out of the hand.
        foreach (var name in (ReadOnlySpan<string>)["j_kubi", "j_kao"])
        {
            var bone = b.Skeleton[name];
            var parent = b.Skeleton.Parents[bone];
            b.TurnTo(bone, Quaternion.Slerp(b.Now[bone].Turn, b.Now[parent].Put(b.Skeleton.Rest[bone]).Turn, 0.85f));
        }

        // Straight up first, whatever the back does in the animation, so that the head is where the hand expects it.
        Lean("j_sebo_a", 2 + (3 * now.Squeeze), 2.5f * Shake(now.Time * 0.55, 1) * shake, 5 * Shake(now.Time * 0.5, 2) * shake);
        Lean("j_sebo_b", 2 + (4 * now.Squeeze), 2 * Shake(now.Time * 0.55, 3) * shake, 4 * Shake(now.Time * 0.5, 4) * shake);
        Lean("j_kubi", 6 + (7 * now.Squeeze), 1.5f * Shake(now.Time, 5) * shake, 0);
        Lean("j_kao", 6 + (10 * now.Squeeze) + (5 * need), 4 * Shake(now.Time * 0.7, 6) * shake, 7 * Shake(now.Time * 0.6, 8) * shake);
        b.Blend(heldBefore, Ease(now.Hold));
    }

    /// <summary>
    /// Who goes to whom. The held one comes to whoever holds them; but for as much as somebody else has them already
    /// (<see cref="Moment.Still"/>), they stay, and the other one comes to stand before them or at their back.
    /// </summary>
    private static (Vector3 A, Vector3 LooksA, Vector3 B, Vector3 LooksB) WhoGoes(Rig a, Rig b, Vector3 way, float apart, in Moment now, float aside = 0)
    {
        var facing = now.Behind ? way : -way;
        var to = new Vector3(a.Stands.At.X, b.Stands.At.Y, a.Stands.At.Z) + (way * apart) + (Vector3.Cross(Vector3.UnitY, way) * aside);
        if (now.Still <= 0)
        {
            return (a.Stands.At, way, to, facing);
        }

        var ahead = b.WorldWay(Vector3.UnitZ);
        ahead = Vector3.Normalize(ahead with { Y = 0 });
        var from = b.Stands.At + (ahead * (now.Behind ? -apart : apart));
        from.Y = a.Stands.At.Y;
        return (Vector3.Lerp(a.Stands.At, from, now.Still), Round(way, now.Behind ? ahead : -ahead, now.Still), Vector3.Lerp(to, b.Stands.At, now.Still), Round(facing, ahead, now.Still));

        static Vector3 Round(Vector3 from, Vector3 to, float t)
        {
            var (one, other) = (MathF.Atan2(from.X, from.Z), MathF.Atan2(to.X, to.Z));
            var (sin, cos) = MathF.SinCos(one + (MathF.IEEERemainder(other - one, MathF.Tau) * t));
            return new(sin, 0, cos);
        }
    }
}
