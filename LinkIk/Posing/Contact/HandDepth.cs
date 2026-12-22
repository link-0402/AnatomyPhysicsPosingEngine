using System.Numerics;

namespace LinkIk.Posing;

/// <summary>
/// How deep a hand lies in a body: its palm centre (<see cref="PalmRig"/>) or any part of a finger (<see cref="PalmRig.Parts"/>), whichever is
/// deepest under the outer layer, hair left out: it is soft and often sits off the skin, so a hand in it (behind the head, through a ponytail)
/// isn't in a body. Pure.
/// </summary>
public static class HandDepth
{
    /// <summary>How far down a point's depth is read, world metres; a point deeper reads as this deep.</summary>
    public const float Reach = .1f;

    /// <summary>
    /// The depth of <paramref name="palm"/>'s hand in <paramref name="pose"/> (model space, as drawn) under <paramref name="surface"/> (the bodies
    /// as drawn without that arm, seen from that model space), world metres, negative outside; the actor whose body it is, -1 with none near; and
    /// the palm centre in the world.
    /// </summary>
    public static (float Depth, int Actor, Vector3 Palm) Of(PalmRig palm, ReadOnlySpan<MotionTransform> pose, ContactSurface surface)
    {
        var centre = palm.CentreOf(pose[palm.Hand]);
        var max = surface.Model(Reach);
        var (deepest, actor) = (-surface.Signed(centre, max, out var at, noHair: true), at);
        foreach (var chain in palm.Fingers.Chains)
            foreach (var part in PalmRig.Parts(chain, pose))
                if (-surface.Signed(part, max, out var partActor, noHair: true) is var depth && depth > deepest)
                    (deepest, actor) = (depth, partActor);
        return (deepest * surface.Scale, actor, Vector3.Transform(centre, surface.World));
    }
}
