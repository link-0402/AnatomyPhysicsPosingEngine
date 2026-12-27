using System.Numerics;

namespace Ape.Posing;

/// <summary>A round thing held by its rim from above. Centre is the middle of the rim, Up its axis and Out the fingers' side, all in palm axes and palm lengths.</summary>
public readonly record struct RimHold(bool Found, Vector3 Centre, Vector3 Up, Vector3 Out, ThumbReach Thumb, float Cost);

public static partial class HandShapes
{
    /// <summary>
    /// Put four fingertips and the thumb round an upright cylinder just under its rim, the hand over it. Radius, and the
    /// depth the tips go below the rim, are in palm lengths. The palm lies <paramref name="tiltDegrees"/> off upright, 0 with the fingers
    /// straight down. Hand runs from thumb to little finger, bends from index to little. The skins are a fingertip's radius and
    /// the thumb's. A worker's job, some thousand trials.
    /// </summary>
    public static RimHold Rim(ReadOnlySpan<FingerMeasure> hand, float radius, float under, float tiltDegrees, float skin, float thumbSkin, Span<FingerBend> bends)
    {
        if (hand.Length < 5 || bends.Length < 4 || !(radius >= 0 && skin > 0)) return default;
        var search = new RimSearch(hand, bends, radius, under, tiltDegrees, skin, thumbSkin);
        for (float down = .35f; down < 1.5f; down += .115f)
        for (float back = -.35f; back < 1.0f; back += .15f)
        for (float over = -.10f; over < .30f; over += .13f)
        for (float turn = -.3f; turn < .31f; turn += .3f)
            search.Try(new(down, back, over), turn);
        if (!search.Best.Found) return default;
        ReadOnlySpan<Vector3> ways = [Vector3.UnitX, -Vector3.UnitX, Vector3.UnitY, -Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ];
        ReadOnlySpan<float> turns = [0, .15f, -.15f];
        for (float step = .055f; step > .008f; step *= .5f)
        for (int round = 0; round < 3; round++)
        {
            var from = search.Offset;
            foreach (var way in ways)
            foreach (float turn in turns)
                search.Try(from + way * step, turn);
        }
        return search.Best;
    }

    private ref struct RimSearch
    {
        private readonly ReadOnlySpan<FingerMeasure> hand;
        private readonly Span<FingerBend> bends;
        private readonly Vector3 up, side, middle;
        private readonly float radius, under, around, spread, thumbSkin;
        private float least = float.MaxValue;

        internal RimHold Best { get; private set; }

        /// <summary>The best centre from between the middle and ring knuckles: down, back and to the index side.</summary>
        internal readonly Vector3 Offset
        {
            get
            {
                var off = Best.Centre - middle;
                return new(-Vector3.Dot(off, up), -Vector3.Dot(off, side), off.Z);
            }
        }

        internal RimSearch(ReadOnlySpan<FingerMeasure> hand, Span<FingerBend> bends, float radius, float under, float tilt, float skin, float thumbSkin)
        {
            this.hand = hand;
            this.bends = bends;
            (this.radius, this.under, this.thumbSkin) = (radius, under, thumbSkin);
            var (s, c) = MathF.SinCos(tilt * (MathF.PI / 180));
            (up, side) = (new(-c, -s, 0), new(s, -c, 0));
            middle = (hand[2].Root + hand[3].Root) / 2;
            around = radius + skin;
            spread = Math.Clamp(.36f / around, .30f, 1.12f);
        }

        private readonly Vector3 Way(float round) => side * MathF.Cos(round) + Vector3.UnitZ * MathF.Sin(round);

        internal void Try(Vector3 offset, float turn)
        {
            var at = middle - up * offset.X - side * offset.Y + Vector3.UnitZ * offset.Z;
            var toThumb = Way(MathF.PI - turn - .62f);
            var thumb = ThumbTo(hand[0], at + toThumb * (radius + thumbSkin) + up * .06f, -toThumb);
            float cost = thumb.Miss * 5 + .05f * MathF.Abs(offset.Z - .06f) + .04f * offset.X + .03f * MathF.Abs(turn);
            if (cost >= least) return;
            Span<FingerBend> trial = stackalloc FingerBend[4];
            for (int i = 1; i < 5; i++)
            {
                float round = spread * (i switch { 1 => .92f, 2 => .24f, 3 => -.42f, _ => -1.08f }) + turn;
                var (bend, off) = Reach(hand[i], at + Way(round) * around + up * (i == 4 ? .06f : i == 1 ? .02f : 0));
                trial[i - 1] = bend;
                var d = bend.Degrees;
                cost += off * (i == 4 ? 1.2f : 2.6f) + .0007f * MathF.Max(0, 14 - (d.Y - d.X)) + .0006f * MathF.Max(0, -d.X) * 4;
                // Nothing goes through the side, and the hand stays off the rim.
                for (int k = 1; k <= 2; k++)
                {
                    var joint = hand[i].At(bend, k) - at;
                    float high = Vector3.Dot(joint, up);
                    float wide = (joint - up * high).Length();
                    if (high < under + .05f) cost += 1.5f * MathF.Max(0, around - .012f - wide);
                    else if (wide < radius) cost += 1.5f * MathF.Max(0, under + .10f - high);
                }
                if (cost >= least) return;
            }
            // The palm itself stays over it.
            cost += 2.5f * MathF.Max(0, under + .04f - Vector3.Dot(new Vector3(.62f, .16f, 0) - at, up));
            if (cost >= least) return;
            least = cost;
            trial.CopyTo(bends);
            Best = new(true, at, up, side, thumb, cost);
        }
    }
}
