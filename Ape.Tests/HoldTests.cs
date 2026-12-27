using Ape.Posing;
using System.Numerics;

/// <summary>What a hand held on a moving body needs beside its arm: the spring, the skin under it and the grip still to come.</summary>
static class HoldTests
{
    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok) => check("hold: " + name, ok, "");
        Spring(Check);
        Skin(Check);
        Grip(Check);
    }

    static void Spring(Action<string, bool> check)
    {
        var goal = new Vector3(.3f, 1, -.2f);
        (Vector3 At, Vector3 Speed) Run(int steps, float seconds)
        {
            Vector3 at = default, speed = Vector3.UnitX;
            for (int i = 0; i < steps; i++) MotionMath.Spring(ref at, ref speed, goal, 8, seconds / steps);
            return (at, speed);
        }
        var one = Run(4, .3f);
        check("a spring goes the same way at every frame rate", new[] { 9, 18, 43 }.All(n => Vector3.Distance(Run(n, .3f).At, one.At) < 1e-5f &&
            Vector3.Distance(Run(n, .3f).Speed, one.Speed) < 1e-4f));
        var last = Run(180, 3);
        check("a spring comes to rest at its goal", Vector3.Distance(last.At, goal) < 1e-5f && last.Speed.Length() < 1e-4f);
        Vector3 kept = Vector3.One, pace = Vector3.UnitY;
        MotionMath.Spring(ref kept, ref pace, goal, 8, 0);
        check("no time, no step", kept == Vector3.One && pace == Vector3.UnitY);

        var way = MotionMath.EaseWay(Vector3.UnitX, Vector3.UnitY, 10, .1f);
        check("a direction eased the share its rate gives, and still a direction", MathF.Abs(way.Y / way.X - (MathF.E - 1)) < 1e-5f && MathF.Abs(way.Length() - 1) < 1e-6f);
        check("no direction yet, or halfway between opposites: the one wanted", MotionMath.EaseWay(default, Vector3.UnitY, 10, .1f) == Vector3.UnitY &&
            MotionMath.EaseWay(-Vector3.UnitY, Vector3.UnitY, MathF.Log(2) * 10, .1f) == Vector3.UnitY);
    }

    static void Skin(Action<string, bool> check)
    {
        var a = Matrix4x4.CreateTranslation(.1f, 0, 0);
        var b = Matrix4x4.CreateTranslation(0, .3f, 0);
        check("a surface point goes with its bones", SkinMath.Blend([a, b], [.25f, .75f], out var blend) &&
            Vector3.Distance(blend.Translation, new(.025f, .225f, 0)) < 1e-6f && blend.M44 == 1);
        check("the bones there are take the share of one that's missing", SkinMath.Blend([a], [.25f], out blend) &&
            Vector3.Distance(blend.Translation, a.Translation) < 1e-6f);
        check("hardly any weight, no blend", !SkinMath.Blend([a], [.009f], out _) && !SkinMath.Blend([], [], out _) &&
            !SkinMath.Blend([a, b], [1], out _));
        check("no blend from a transform that isn't finite", !SkinMath.Blend([a with { M42 = float.NaN }], [1], out blend) && blend == default);

        var nearest = new NearestFacing(default, Vector3.UnitZ, .2f);
        check("nothing offered, nothing nearest", nearest.Index == -1 && nearest.Any == -1);
        nearest.Offer(4, new(0, 0, .01f), -Vector3.UnitZ);
        check("the far side of a gap is only the nearest of any", nearest.Index == -1 && nearest.Any == 4);
        nearest.Offer(5, new(0, 0, -.02f), Vector3.UnitZ);
        nearest.Offer(6, new(0, 0, -.03f), Vector3.UnitZ);
        check("the nearest that faces the same way", nearest.Index == 5 && nearest.Any == 4);
    }

    static void Grip(Action<string, bool> check)
    {
        foreach (var side in new[] { MotionSide.Left, MotionSide.Right })
        {
            float handed = side == MotionSide.Left ? 1 : -1;
            var shoulder = new Vector3(.15f * handed, 1.3f, 0);
            var grip = new GripTurnHistory();
            GripArc Arc(float t) => new(new(.05f * MathF.Sin(t), 1, .35f), Vector3.UnitZ,
                Vector3.Transform(Vector3.UnitX, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, t)),
                Vector3.Transform(Vector3.UnitY, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, t)), .03f, .08f, 8);
            var shown = ArmPlacer.Grip(Arc(0), shoulder, side, GripSide.Free, 1, .016f, ref grip);
            check($"{side}: the first contact is the one to settle on", shown == grip.Settled);

            // Another reach: what is shown eases there, what it settles on is what a grip begun there takes.
            var moved = shoulder with { X = -shoulder.X, Y = .8f };
            bool eased = false, same = true;
            for (int i = 0; i < 240; i++)
            {
                shown = ArmPlacer.Grip(Arc(0), moved, side, GripSide.Free, 1, .016f, ref grip);
                var anew = new GripTurnHistory();
                var there = ArmPlacer.Grip(Arc(0), moved, side, GripSide.Free, 1, .016f, ref anew);
                same &= Vector3.Distance(grip.Settled.Point, there.Point) < 1e-6f && Vector3.Distance(grip.Settled.Facing, there.Facing) < 1e-6f;
                eased |= i == 0 && Vector3.Distance(shown.Facing, there.Facing) > .1f;
            }
            check($"{side}: the settled contact is there before the hand", same && eased);
            check($"{side}: the hand arrives at it", Vector3.Distance(shown.Point, grip.Settled.Point) < 1e-4f &&
                Vector3.Distance(shown.Facing, grip.Settled.Facing) < 1e-3f);
            // Turning the thumb over goes through directions neither contact has.
            shown = ArmPlacer.Grip(Arc(0), moved, side, GripSide.Free, -1, .016f, ref grip);
            check($"{side}: a thumb turning over is settled at once", grip.Thumb == -1 &&
                Vector3.Distance(shown.Facing, grip.Settled.Facing) > 1);
        }
    }
}
