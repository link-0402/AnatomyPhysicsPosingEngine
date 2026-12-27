using Ape;
using Ape.Posing;
using System.Numerics;

static class HandFitTests
{
    public static void Run(Action<string, bool, string> check)
    {
        void Check(string name, bool ok) => check("static hand: " + name, ok, "");
        foreach (bool tips in new[] { true, false }) Measured(tips, Check);
        Local(Check);
    }

    static bool Near(Vector3 a, Vector3 b) => Vector3.Distance(a, b) < 2e-5f;

    // The two measured hands, with the original directions and contact centres in palm lengths.
    static void Measured(bool tips, Action<string, bool> check)
    {
        float palm = tips ? .096f : .043f;
        var straight = Vector3.Normalize(new Vector3(.99f, .10f, 0));
        FingerMeasure Digit(HandFinger finger, Vector3 root, float first) =>
            FingerMeasure.From(finger, root, root + straight * first, tips ? root + straight * (first * 1.56f) : null);
        var index = Digit(HandFinger.Index, tips ? new(.985f, -.012f, .236f) : new(.97f, -.02f, .262f), tips ? .52f : .45f);
        var middle = Digit(HandFinger.Middle, Vector3.UnitX, tips ? .57f : .49f);
        var root = tips ? new Vector3(.29f, .11f, .27f) : new Vector3(.31f, .13f, .30f);
        var way = Vector3.Normalize(tips ? new Vector3(.62f, .20f, .74f) : new Vector3(.58f, .24f, .76f));
        var thumb = FingerMeasure.From(HandFinger.Thumb, root, root + way * (tips ? .76f : .69f), null);
        var point = tips ? new Vector3(1.085f, .61f, .1298f) : new Vector3(1.07f, .52f, .1441f);
        var up = Vector3.Normalize(new Vector3(.16f, .10f, 1));
        var press = Vector3.Normalize(new Vector3(.86f, -.38f, 0));
        press = Vector3.Normalize(press - up * Vector3.Dot(press, up));
        float gap = .003f / palm + .085f * .86f;
        var to = point + press * gap + up * .10f;
        var (bend, cost) = HandShapes.Reach(index, to);
        var d = bend.Degrees;
        float b = tips ? d.Y : d.Y + (d.Z - d.Y) * .42f;
        Vector3 Way(float angle)
        {
            var (s, c) = MathF.SinCos(angle * MathF.PI / 180);
            var (ss, cs) = MathF.SinCos(bend.SpreadDegrees * MathF.PI / 180);
            return new(c * cs, s, c * ss);
        }
        var last = index.Root + Way(d.X) * index.Lengths.X + Way(b) * index.Lengths.Y;
        var tip = last + Way(tips ? d.Z : b) * index.Lengths.Z;
        float old = Vector3.Distance(Vector3.Lerp(last, tip, .72f), to) + .0004f * MathF.Abs(d.Y - d.X - d.X * .9f);
        check($"reach and redistribution, tips {tips}", MathF.Abs(cost - old) < 1e-6f && Near(tip, index.At(bend, 3)) &&
            Near(Way(d.X), tips ? new(.83537614f, .5446391f, -.074263245f) : new(.88158476f, .45554495f, -.12364091f)) &&
            Near(Way(b), tips ? new(-.40989783f, .9114033f, .036439084f) : new(-.4697535f, .8803358f, .065882206f)));

        var aim = point - press * gap + up * .02f;
        var turn = HandShapes.ThumbTo(thumb, aim, press);
        float l1 = thumb.Lengths.X, l2 = thumb.Lengths.Y * .62f;
        var line = aim - root;
        float distance = Math.Clamp(line.Length(), MathF.Sqrt(l1 * l1 + l2 * l2 + 2 * l1 * l2 * .21f), l1 + l2 - .004f);
        var end = root + Vector3.Normalize(line) * distance;
        check($"thumb reach and roll, tips {tips}", Near(root + turn.First * l1 + turn.Second * l2, end) &&
            MathF.Abs(turn.Miss - Vector3.Distance(end, aim)) < 1e-6f &&
            Near(turn.First, tips ? new(.7589546f, .6399584f, -.12017187f) : new(.7349651f, .6612976f, -.15003975f)) &&
            Near(turn.SecondAcross, tips ? new(-.23709506f, .7156274f, .65701103f) : new(.11565502f, .78798556f, .6047336f)));

        float radius = .0039f / palm;
        var pair = HandShapes.Separate(index, middle, new(14, 34, 48), new(17, 40, 56), .34f, 2 * (.085f * .80f) + 2 * radius);
        check($"adjacent pads, tips {tips}", Near((pair.First + pair.Second) / 2,
            tips ? new(1.5996119f, .20278814f, .11233969f) : new(1.4880651f, .16432878f, .13752796f)));

        float stubby = Math.Clamp((.76f - l1) / .06f, 0, 1);
        var pads = HandShapes.Oppose(index, thumb, radius, .80f + (.52f - .80f) * stubby, .092f, .27f, .108f + .02f * stubby,
            baseDegrees: 40, middleDegrees: 48, spreadDegrees: 2);
        var axis = tips ? new Vector3(-.027822837f, .22845536f, -.9731568f) : new Vector3(-.013499179f, -.035760537f, -.9992692f);
        var centre = tips ? new Vector3(1.1970042f, .6962446f, .3999418f) : new Vector3(1.256566f, .5225993f, .63698345f);
        check($"opposed pads, tips {tips}", Near(pads.Point, centre + axis * (.012f / palm)) &&
            Near(pads.Press, tips ? new(.9926584f, .12095194f, .00001390185f) : new(.9299918f, -.36757982f, .0005911574f)) &&
            Near(pads.Thumb.First, tips ? new(.7925494f, .6094019f, -.022246914f) : new(.8540992f, .5189994f, .033973273f)));

        var at = tips ? new Vector3(.74914485f, .46967933f, 0) : new Vector3(.85845053f, .8675176f, 0);
        var along = tips ? new Vector3(.18017684f, .04084628f, .9827858f) : new Vector3(.19359453f, .022413453f, .98082566f);
        var taper = new AxialSurface(at * palm, along, .030f, .1f, .015f, float.PositiveInfinity, -1, 1);
        var wrap = HandShapes.Wrap(index, 1.5f, new(-8, 3, 3), new(84, 104, 62),
            new Vector3(.94f, .94f, .84f) * (.085f * palm), Matrix4x4.CreateScale(palm), taper);
        var folded = index.Fold(wrap).Degrees;
        check($"closing around a taper, tips {tips}",
            Near(FingerBend.Way(folded.X, 1.5f), tips ? new(.52973765f, .8480481f, .01387167f) : new(.87005746f, .4924236f, .022783259f)) &&
            Near(FingerBend.Way(folded.Y, 1.5f), tips ? new(-.30060285f, .95371693f, -.007871564f) : new(.7434736f, .66848195f, .019468542f)));
        var above = index.At(wrap, 1) + Vector3.UnitZ * .1f;
        check($"sampled clearance, tips {tips}", index.Clearance(wrap, above, above + Vector3.UnitZ) is > .099f and <= .10001f);
    }

    static void Local(Action<string, bool> check)
    {
        static MotionTransform At(float x, float z = 0) => MotionTransform.Identity with { Position = new(x, 0, z) };
        var rig = new PoseRig("hand", [
            new("j_te_l", -1, MotionTransform.Identity),
            new("helper", 0, At(.1f, .025f) with { Rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitX, .5f) }),
            new("j_hito_a_l", 1, MotionTransform.Identity), new("j_hito_b_l", 2, At(.05f)), new("iv_hito_c_l", 3, At(.028f)),
            new("j_naka_a_l", 0, At(.1f)), new("j_naka_b_l", 5, At(.05f)),
            new("j_oya_a_l", 0, At(.03f, .03f)), new("j_oya_b_l", 7, At(.07f))]);
        var hand = HandRig.For(rig, MotionSide.Left)!;
        var rest = rig.RestModel();
        var turns = new Quaternion[rest.Length];
        var index = new FingerGoal(HandFinger.Index, new(.15f, .055f, .025f), Vector3.UnitY, Vector3.One, default, 0, 1);
        var middle = index with { Finger = HandFinger.Middle, Bend = new(.1f, .3f, .7f), Weight = 0 };
        var fit = HandShapes.Fit(hand, rest, [index, middle, index with { Finger = HandFinger.Little }], [], [], [], turns);
        var pose = rig.Bones.Select((b, i) => turns[i] == default ? b.Reference : b.Reference with { Rotation = turns[i] }).ToArray();
        var model = MotionMath.ModelSpace(rig, pose);
        var pad = model[4].Position + Vector3.Transform(Vector3.UnitX, model[4].Rotation) * (.05f * .30f * .72f);
        float angle = .3f + (.7f - .3f) * .42f;
        var shortPad = model[6].Position + new Vector3(MathF.Cos(angle), MathF.Sin(angle), 0) * (.025f + .015f * .72f);
        check("parent-local turns, missing tip and absent digit", fit.Found && turns[1] == default &&
            Near(fit.Point, (pad + shortPad) / 2) && Vector3.Distance(pad, index.Point) < .005f &&
            MathF.Abs(Vector3.Dot(fit.Along, fit.Normal)) < 1e-6f);

        var thumb = index with { Finger = HandFinger.Thumb, Point = new(.2f, 0, .03f) };
        var reached = HandShapes.Fit(hand, rest, [thumb], [], [], [], turns);
        var knee = rest[7].Position + Vector3.Transform(Vector3.UnitX, turns[7]) * .07f;
        var end = knee + Vector3.Transform(Vector3.UnitX, turns[7] * turns[8]) * (.07f * .30f * .62f);
        check("thumb extension and miss in metres", reached.Found && Near(reached.Point, end) &&
            MathF.Abs(reached.Miss - (.17f - (.07f + .07f * .30f * .62f - .0004f))) < 1e-6f);

        var held = HandShapes.Fit(hand, rest, [index with { Radius = .002f }],
            [new(2, Vector3.UnitZ, .4f, .4f, 1)], [Sweep.Ball(rest[2].Position, .01f)], [], turns);
        var first = Vector3.Transform(Vector3.UnitX, rest[1].Rotation * turns[2]);
        check("hinge and unavoidable knuckle depth", held.Found && MathF.Abs(held.Depth - .012f) < 1e-6f &&
            Near(first, new(MathF.Cos(.4f), MathF.Sin(.4f), 0)));
        var clear = HandShapes.Fit(hand, rest, [index], [], [], [new(-Vector3.UnitY, .005f)], turns);
        check("choose a clear bend and report miss", clear.Found && clear.Depth == 0 && clear.Miss >= .049f);
        Array.Clear(turns);
        rest[6] = rest[6] with { Scale = default };
        check("no partial writes", !HandShapes.Fit(hand, rest, [index, middle], [], [], [], turns).Found &&
            !HandShapes.Fit(hand, rest, [index], [], [], [], turns.AsSpan(0, 4)).Found && turns.All(q => q == default));
    }
}
