using System.Numerics;

namespace Ape.Posing;

/// <summary>Camera in the arm's frame. Back points away from the image. Slope is the tangent of half the vertical field of view.</summary>
public readonly record struct ViewVolume(Vector3 Origin, Vector3 Back, Vector3 Right, Vector3 Up, float Slope, float Aspect);

/// <summary>Search and display displacements from the actual wrist in metres and elbow swing in radians. Start with default.</summary>
public record struct ArmViewHistory
{
    internal Vector4? Move { get; set; }
    internal Vector4 Shown { get; set; }
    internal int Turn { get; set; }
}

public static partial class ArmPlacer
{
    /// <summary>Elbow direction for a unit reach and a swing in radians from down, in the outward arm frame.</summary>
    public static Vector3 ElbowWay(Vector3 reach, float swing) => ViewArm.ElbowWay(reach, swing);

    /// <summary>Find a low-strain elbow swing in radians. Use the same outward arm frame as OutsideView.</summary>
    public static float ComfortableSwing(in ArmHang hang, Vector3 wrist, Vector3 fingers, Vector3 palm, Vector3 thumb)
    {
        if (!Usable(hang, wrist, fingers, Quaternion.Identity) || !float.IsFinite(palm.LengthSquared() + thumb.LengthSquared()) ||
            hang.Upper + hang.Fore <= .002f) return 0;
        return new ViewArm(hang.Shoulder).Comfortable(wrist, fingers, palm, thumb, hang.Upper, hang.Fore);
    }

    /// <summary>Move only the displayed arm out of the picture. Use a chest frame with X out, Y up, Z forward,
    /// scaled to a .46 metre arm and shoulder at (.13, 0, 0). Keep next per view. Run the initial search off the drawing thread.
    /// Fingers is their direction in that frame, by default the hand's X as on a left hand's bone. Give it for a frame with another
    /// finger axis and for a right arm: reflecting a right hand with <see cref="MotionMirror"/> leaves its fingers along -X.
    /// The same reflection takes the displayed hand back.</summary>
    public static bool OutsideView(in ArmHang hang, in ArmTurns actual, in ViewVolume view, in ArmViewHistory previous,
        out ArmViewHistory next, out ArmAsked display, float seconds = 1f / 60, Vector3 fingers = default)
    {
        next = previous;
        display = default;
        if (!Usable(hang, actual.Wrist, actual.Elbow, actual.Hand) || hang.Upper + hang.Fore <= .002f ||
            !(view.Slope > 0 && view.Aspect > 0 && view.Right.LengthSquared() > 0 && view.Up.LengthSquared() > 0 && view.Back.LengthSquared() > 0) ||
            !float.IsFinite(view.Slope + view.Aspect + view.Origin.LengthSquared() + view.Back.LengthSquared() +
                view.Right.LengthSquared() + view.Up.LengthSquared() + seconds + fingers.LengthSquared())) return false;
        var shot = new ViewArm.Shot(view.Origin, view.Back, view.Right, view.Up, view.Slope, view.Aspect);
        var way = TwoBone.Unit(actual.Wrist - hang.Shoulder, Vector3.UnitZ);
        var off = actual.Elbow - hang.Shoulder;
        var swing = MathF.Atan2(Vector3.Dot(off, ElbowWay(way, MathF.PI / 2)), Vector3.Dot(off, ElbowWay(way, 0)));
        var search = new ViewArm(hang.Shoulder);
        var turn = previous.Turn;
        var move = seconds > .5f ? null : previous.Move;
        var solved = search.OwnArm(shot, actual.Wrist, swing, hang.Upper, hang.Fore, move, ref turn);
        if (!float.IsFinite(solved.LengthSquared())) return false;
        var shown = move == null ? solved : Vector4.Lerp(previous.Shown, solved, 1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * 16));
        var goal = actual.Wrist + new Vector3(shown.X, shown.Y, shown.Z);
        var pole = ElbowWay(TwoBone.Unit(goal - hang.Shoulder, Vector3.UnitZ), swing + shown.W);
        var (elbow, wrist) = search.Bend(goal, swing + shown.W, hang.Upper, hang.Fore);
        var away = ViewArm.HandAway(TwoBone.Unit(wrist - elbow, Vector3.UnitZ), shot, wrist);
        if (fingers == default) fingers = Vector3.Transform(Vector3.UnitX, actual.Hand);
        var hand = Quaternion.Normalize(TwoBone.Between(fingers, away) * actual.Hand);
        next = new() { Move = solved, Shown = shown, Turn = turn };
        display = new(goal, hand, pole, 0);
        return true;
    }

    private readonly struct ViewArm(Vector3 shoulder)
    {
        private const float Degree = ArmRig.Degree;

        private static float Over(float x) => x > 0 ? x * x : 0;
        private static Vector3 Unit(Vector3 v) { var l = v.Length(); return l > 1e-7f ? v / l : Vector3.UnitZ; }

        internal static Vector3 ElbowWay(Vector3 reachWay, float swing)
        {
            var down = reachWay * reachWay.Y - Vector3.UnitY;
            down = down.LengthSquared() > 1e-5f ? Vector3.Normalize(down) : Vector3.UnitZ;
            return down * MathF.Cos(swing) + Vector3.Cross(reachWay, down) * MathF.Sin(swing);
        }

        internal (Vector3 Elbow, Vector3 Wrist) Bend(Vector3 wrist, float swing, float upper, float fore)
        {
            var to = wrist - shoulder;
            var way = Unit(to);
            var far = Math.Clamp(to.Length(), MathF.Min(.08f, upper + fore - .002f), upper + fore - .002f);
            var cos = TwoBone.Cosine(upper, fore, far);
            return (shoulder + way * upper * cos + ElbowWay(way, swing) * upper * MathF.Sqrt(1 - cos * cos), shoulder + way * far);
        }

        private float Strain(Vector3 elbow, Vector3 wrist, Vector3 fingers, Vector3 palm, Vector3 thumb)
        {
            var fore = Unit(wrist - elbow);
            var flex = MathF.Atan2(-Vector3.Dot(fore, palm), Vector3.Dot(fore, fingers)) / Degree;
            var side = MathF.Asin(Math.Clamp(-Vector3.Dot(fore, thumb), -1, 1)) / Degree;
            // (the forearm's roll: the thumb, the wrist's bend taken out, against the way back up to the shoulder)
            var up = shoulder - elbow;
            up = Unit(up - fore * Vector3.Dot(up, fore));
            var axis = Vector3.Cross(fingers, fore);
            var sin = axis.Length();
            var straight = sin > 1e-5f ? Vector3.Transform(thumb, Quaternion.CreateFromAxisAngle(axis / sin, MathF.Atan2(sin, Vector3.Dot(fingers, fore)))) : thumb;
            var roll = MathF.Atan2(Vector3.Dot(Vector3.Cross(up, straight), fore), Vector3.Dot(up, straight)) / Degree;
            var arm = Unit(elbow - shoulder);
            return Over((MathF.Abs(flex) - 25) / 20) + Over((MathF.Abs(side) - 15) / 14) + Over((MathF.Abs(roll) - 75) / 18)
                + Over((arm.Y + .1f) / .3f) + Over((-arm.Z - .3f) / .15f) + Over((-arm.X - .05f) / .12f);
        }

        internal float Comfortable(Vector3 wrist, Vector3 fingers, Vector3 palm, Vector3 thumb, float upper, float fore)
        {
            const int steps = 30;
            const float from = -1, step = .1f;
            Span<float> cost = stackalloc float[steps + 1];
            var best = 0;
            for (var i = 0; i <= steps; i++)
            {
                var swing = from + step * i;
                var (elbow, hand) = Bend(wrist, swing, upper, fore);
                cost[i] = Strain(elbow, hand, fingers, palm, thumb) + .15f * (swing - .5f) * (swing - .5f);
                if (cost[i] < cost[best]) best = i;
            }
            var between = 0f;
            if (best > 0 && best < steps)
            {
                var curve = cost[best - 1] - 2 * cost[best] + cost[best + 1];
                if (curve > 1e-6f) between = Math.Clamp(.5f * (cost[best - 1] - cost[best + 1]) / curve, -.5f, .5f);
            }
            return from + step * (best + between);
        }

        internal readonly struct Shot
        {
            internal readonly Vector3 Lens, Back, Right, Up;
            internal readonly float Slope, Aspect;
            private readonly Vector3 left_, right_, low, high;   // (its four sides: each side's way out of the picture)
            internal Shot(Vector3 lens, Vector3 back, Vector3 right, Vector3 up, float slope, float aspect)
            {
                Lens = lens; Back = back; Right = right; Up = up; Slope = slope; Aspect = aspect;
                left_ = Unit(-right + back * (slope * aspect)); right_ = Unit(right + back * (slope * aspect));
                low = Unit(-up + back * slope); high = Unit(up + back * slope);
            }
            internal Vector3 Side(int i) => i switch { 0 => left_, 1 => right_, 2 => low, _ => high };
            /// <summary>How far out of the picture (a minus: that far in it) - from the lens.</summary>
            internal float Out(Vector3 at) => MathF.Max(MathF.Max(Vector3.Dot(at, left_), Vector3.Dot(at, right_)), MathF.Max(Vector3.Dot(at, low), Vector3.Dot(at, high)));
            internal Vector3 Nearest(Vector3 at)
            {
                var best = 0;
                var most = float.MinValue;
                for (var i = 0; i < 4; i++) { var d = Vector3.Dot(at, Side(i)); if (d > most) { most = d; best = i; } }
                return Side(best);
            }
        }

        internal static Vector3 HandAway(Vector3 fore, in Shot shot, Vector3 wrist)
        {
            var way = Unit(fore + shot.Nearest(wrist - shot.Lens) * 1.1f);
            var cos = Math.Clamp(Vector3.Dot(way, fore), -1, 1);
            const float most = 60 * Degree;
            if (cos >= MathF.Cos(most)) return way;
            return Unit(fore * MathF.Cos(most) + Unit(way - fore * cos) * MathF.Sin(most));
        }

        private float OwnCost(Vector4 x, in Shot shot, Vector3 trueWrist, Vector3 trueElbow, float upper, float fore)
        {
            var want = new Vector3(x.X, x.Y, x.Z);
            var reach = Vector3.Distance(want, shoulder) / (upper + fore);
            var cost = 3000 * Over(reach - .95f) + 300 * Over(.5f - reach);
            var (elbow, wrist) = Bend(want, x.W, upper, fore);
            var foreWay = Unit(wrist - elbow);
            // the hand: all of it out
            var hand = HandAway(foreWay, shot, wrist);
            var across = Unit(Vector3.Cross(hand, shot.Back));
            var from = wrist - shot.Lens;
            cost += .5f * Over((.055f - shot.Out(from)) / .018f);
            for (var i = 0; i < 3; i++)
            {
                var along = from + hand * (i switch { 0 => .03f, 1 => .09f, _ => .15f });
                for (var s = -1; s <= 1; s += 2) cost += .5f * Over((.045f - shot.Out(along + across * (.036f * s))) / .018f);
            }
            // Sample both limbs along their centrelines.
            for (var part = 0; part < 2; part++)
                for (var i = 0; i < 9; i++)
                {
                    var t = i / 8f;
                    var at = (part == 0 ? Vector3.Lerp(elbow, wrist, t) : Vector3.Lerp(shoulder, elbow, t)) - shot.Lens;
                    var thick = part == 0 ? .036f - .012f * t : .043f - .007f * t;
                    cost += Over((.10f + thick - at.Length()) / .03f);
                    var shown = (thick - shot.Out(at)) / .03f;
                    if (shown <= 0) continue;
                    shown = MathF.Min(shown, 1);
                    var deep = MathF.Max(-Vector3.Dot(at, shot.Back), .03f) * shot.Slope;
                    var middle = MathF.Max(MathF.Abs(Vector3.Dot(at, shot.Right)) / (deep * shot.Aspect), MathF.Abs(Vector3.Dot(at, shot.Up)) / deep);
                    cost += shown * (.22f * Over((.80f - middle) / .3f) + .13f * Over((thick / deep - .30f) / .2f));
                }
            // the joints
            var arm = Unit(elbow - shoulder);
            cost += Over(arm.Y / .3f) + Over((-arm.Z - .35f) / .15f) + Over((-arm.X - .05f) / .12f);
            var open = MathF.Acos(Math.Clamp(Vector3.Dot(Unit(shoulder - elbow), Unit(wrist - elbow)), -1, 1)) / Degree;
            cost += .6f * Over((open - 140) / 12) + Over((60 - open) / 12);
            // clear of the head and the chest
            for (var i = 0; i < 4; i++)
            {
                var at = Vector3.Lerp(elbow, wrist, i / 3f);
                var (wide, deep) = at.Y >= .02f ? (.12f, .14f) : (.17f, at.Y > -.26f && at.Y < -.02f && at.Z > 0 ? .24f : .15f);
                cost += Over((1 - MathF.Sqrt(at.X * at.X / (wide * wide) + at.Z * at.Z / (deep * deep))) / .12f);
            }
            // (never far off: with the lens overhead the other way round the head hid the hand a little better)
            cost += Over((Vector3.Distance(want, trueWrist) - .22f) / .06f);
            return cost + (.7f * Vector3.DistanceSquared(want, trueWrist) + .4f * Vector3.DistanceSquared(elbow, trueElbow)) / (.15f * .15f);
        }

        internal Vector4 OwnArm(in Shot shot, Vector3 wrist, float swing, float upper, float fore, Vector4? move, ref int turn)
        {
            var (elbow, _) = Bend(wrist, swing, upper, fore);
            var home = new Vector4(wrist, swing);
            Vector4 best;
            float cost;
            if (move is { } last)
            {
                (best, cost) = Better(home + last, .03f, 64, shot, wrist, elbow, upper, fore);
                // (somewhere else better by now? One other place tried a frame, in turn - and only gone to if it's clearly so)
                turn = (turn + 1) % 5;
                var (other, otherCost) = Better(Start(turn, shot, wrist, swing), .05f, 48, shot, wrist, elbow, upper, fore);
                if (otherCost < cost * .85f - .12f) best = other;
            }
            else
            {
                (best, cost) = Better(home, .06f, 160, shot, wrist, elbow, upper, fore);
                for (var i = 1; i < 5; i++)
                {
                    var (other, otherCost) = Better(Start(i, shot, wrist, swing), .06f, 160, shot, wrist, elbow, upper, fore);
                    if (otherCost < cost) { best = other; cost = otherCost; }
                }
            }
            return best - home;
        }

        /// <summary>Where to look from: the true arm (0), or the hand just past one side of the picture.</summary>
        private Vector4 Start(int i, in Shot shot, Vector3 wrist, float swing) =>
            i == 0 ? new(wrist, swing) : new(shot.Lens + shot.Side(i - 1) * .11f - Unit(shot.Lens - shoulder) * .05f, swing);

        private (Vector4 At, float Cost) Better(Vector4 at, float step, int tries, in Shot shot, Vector3 wrist, Vector3 elbow, float upper, float fore)
        {
            var cost = OwnCost(at, shot, wrist, elbow, upper, fore);
            while (tries > 0 && step > .0015f)
            {
                var from = at;
                for (var axis = 0; axis < 4 && tries > 0; axis++)
                {
                    var by = axis switch { 0 => new Vector4(step, 0, 0, 0), 1 => new Vector4(0, step, 0, 0), 2 => new Vector4(0, 0, step, 0), _ => new Vector4(0, 0, 0, step * 7) };
                    for (var way = 0; way < 2; way++)
                    {
                        var next = way == 0 ? at + by : at - by;
                        var c = OwnCost(next, shot, wrist, elbow, upper, fore);
                        tries--;
                        if (c < cost) { cost = c; at = next; break; }
                    }
                }
                if (at == from) { step *= .5f; continue; }
                // (on the same way again, while it helps)
                var on = at + (at - from);
                var ahead = OwnCost(on, shot, wrist, elbow, upper, fore);
                tries--;
                if (ahead < cost) { cost = ahead; at = on; }
            }
            return (at, cost);
        }
    }
}
