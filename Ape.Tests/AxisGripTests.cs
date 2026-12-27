using Ape.Posing;
using System.Numerics;

/// <summary>FitAxis against the sum it took over: the arm posed anew for each pass, and the forearm read off it.</summary>
static class AxisGripTests
{
    static Vector3 Unit(Vector3 v, Vector3 otherwise) => v.LengthSquared() > 1e-12f ? Vector3.Normalize(v) : otherwise;

    static Vector3 Elbow(Vector3 reach, float swing)
    {
        var down = Unit(reach * reach.Y - Vector3.UnitY, Vector3.UnitZ);
        return down * MathF.Cos(swing) + Vector3.Cross(reach, down) * MathF.Sin(swing);
    }

    static Vector3 Forearm(Vector3 shoulder, Vector3 elbow, Vector3 wrist, Vector3 goal, Vector3 reach, Vector3 pole)
    {
        if (Vector3.DistanceSquared(goal, shoulder) <= 1e-10f) goal = shoulder + reach * .001f;
        return TwoBone.Toward(shoulder, elbow, wrist, goal, pole, out var upper, out _, out var lower)
            ? Unit(Vector3.Transform(Vector3.Transform(wrist - elbow, upper), lower), reach) : reach;
    }

    public static void Run(Action<string, bool, string> check)
    {
        var random = new Random(3);
        float R(float a, float b) => a + (b - a) * random.NextSingle();
        Vector3 Way() => Unit(new(R(-1, 1), R(-1, 1), R(-1, 1)), Vector3.UnitZ);
        float far = 0, turned = 0, bent = 0;
        for (int i = 0; i < 4000; i++)
        {
            float outward = i % 2 == 0 ? 1 : -1, size = R(.5f, 1.3f), swing = R(-.5f, 2.2f);
            var shoulder = new Vector3(outward * .15f, 1.4f, 0) * size;
            var elbow = shoulder + Way() * (.24f * size);
            var wrist = elbow + Way() * (.22f * size);
            // Folded, easy, at full reach and past it. Right on the shoulder no way there is the right one.
            var spot = shoulder + Way() * (size * (i % 4) switch { 0 => R(.005f, .06f), 1 => R(.46f, .8f), _ => R(.1f, .44f) });
            var along = Way();
            var offset = new Vector2(R(.03f, .09f), .029f);

            Vector3 top = Vector3.UnitZ, palm = default, pole = default, goes = spot;
            for (int k = 0; k < 4; k++)
            {
                var reach = Unit(goes - shoulder, along);
                pole = Elbow(reach, swing * outward);
                var fingers = Forearm(shoulder, elbow, wrist, goes, reach, pole) - Vector3.UnitY * .08f;
                top = Unit(fingers - along * Vector3.Dot(fingers, along), top);
                palm = Vector3.Cross(top, along * outward);
                goes = spot - palm * offset.Y - top * offset.X;
            }

            var hang = new ArmHang(Quaternion.Identity, Quaternion.Identity, shoulder, Vector3.Distance(shoulder, elbow), Vector3.Distance(elbow, wrist));
            if (!ArmPlacer.FitAxis(hang, spot, along * outward, -Vector3.UnitY, offset, out var asked, swing * outward, new(0, -.08f, 0)))
            {
                far = float.PositiveInfinity;
                break;
            }
            far = MathF.Max(far, Vector3.Distance(asked.Wrist, goes));
            turned = MathF.Max(turned, MathF.Max(Vector3.Distance(Vector3.Transform(Vector3.UnitZ, asked.Hand), top),
                Vector3.Distance(Vector3.Transform(Vector3.UnitY, asked.Hand), palm)));
            bent = MathF.Max(bent, Vector3.Distance(asked.Elbow, pole));
        }
        check("axis grip: the arm folded, easy, at full reach and past it", far < .0005f && turned < .005f && bent < .005f,
            $"wrist {far * 1000:F3} mm, hand {turned:F4}, elbow {bent:F4}");
    }
}
