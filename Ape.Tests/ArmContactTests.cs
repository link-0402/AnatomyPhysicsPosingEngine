using Ape;
using System.Numerics;

static partial class ArmTests
{
    public static void RunContacts(Action<string, bool, string> check)
    {
        var body = Body();
        foreach (bool left in new[] { false, true })
        {
            var s = new Scene(body, left, Matrix4x4.Identity);
            ContactOnSkin(check, s);
            ContactAcross(check, s);
            ContactBeside(check, s);
            ContactWithLean(check, s);
        }
    }

    static ArmState FindContact(ArmContact contact, Scene s, ArmAsk ask, PointSurface skin, bool palmOnly, ArmContactStart? start = null)
    {
        for (int i = 0; i < 256; i++)
        {
            var state = contact.Update(s.Frame, ask, skin, s.Own, 1 / 60f, palmOnly, i == 0 ? start : null);
            if (state != ArmState.Searching) return state;
        }
        return contact.State;
    }

    static bool SameContact(in ArmPose a, in ArmPose b)
    {
        for (int i = 0; i < ArmRig.Fingers; i++)
            if (a.Grip[i] != b.Grip[i]) return false;
        return a.ShoulderAt == b.ShoulderAt && a.ElbowAt == b.ElbowAt && a.WristAt == b.WristAt &&
            a.Collar == b.Collar && a.Upper == b.Upper && a.Fore == b.Fore && a.Hand == b.Hand && a.Opposed == b.Opposed;
    }

    static void ContactOnSkin(Action<string, bool, string> check, Scene s)
    {
        Vector3 here = new(s.Rig.Out, .1f, .3f);
        var ask = s.On(Hips, here);
        var preview = new ArmContact(s.Rig);
        bool possible = preview.MayReach(s.Frame, ask, true);
        var quick = preview.Update(s.Frame, ask, s.Points, s.Own, 1 / 60f, true, quick: true);
        check($"{s} a quick lean probe can plant a palm", possible && quick == ArmState.Held, $"{possible}, {quick}");
        preview.Release();
        var state = FindContact(preview, s, ask, s.Points, true);
        check($"{s} puts a palm on the hip", state == ArmState.Held && preview.Tips == null && preview.Miss <= .02f,
            $"{state}, {preview.Miss * 1000:F1} mm");
        if (preview.Start is not { } start) return;
        var seen = preview.Pose;
        bool clear = s.Limbs(seen).All(l => s.Mesh.Query(l.Sweep, s.Own, l.Press).Quality == Quality.ProvenClear);
        check($"{s} contact clears the actual triangles", clear, "");
        // A planted palm alone leaves the four fingers almost two centimetres above this hip.
        // Measure the far links independently on the triangles, including the thumb.
        float worst = 0, thumb = 0;
        int bent = 0;
        for (int i = 0; i < ArmRig.Fingers; i++)
        {
            var tip = ArmPose.FingerSweep(s.Rig, s.Frame, i, 1, seen.Grip[i], seen.WristAt, seen.Hand, seen.Opposed);
            float gap = s.Mesh.Query(tip, s.Own, .1f).Gap;
            if (i == ArmRig.Fingers - 1) thumb = gap;
            else worst = MathF.Max(worst, gap);
            if (seen.Grip[i].X + seen.Grip[i].Y > 0) bent++;
        }
        check($"{s} four fingers and thumb close around a rounded hip", bent == 5 && worst <= .005f && thumb <= .005f,
            $"{bent} bent, farthest {worst * 1000:F2} mm, thumb {thumb * 1000:F2} mm");

        // Keep the wrist, but put a plane tangent to the hip under the fingers.
        // Carrying the old angles unchanged here would push the tips through it.
        float Gap(Vector3 at, float radius) => Vector3.Dot(at - ask.Spot, ask.Outward) - radius;
        float ToPlane(Sweep link) => MathF.Min(Gap(link.A, link.RadiusA), Gap(link.B, link.RadiusB));
        var plane = new Says(s.Points, (link, _) => new(ToPlane(link), 0, default, Quality.ProvenClear));
        bool opened = new ArmSolver(s.Rig, false).FitGrip(s.Frame, seen, plane, s.Own, out var flat);
        var flatTips = s.Limbs(seen.With(flat)).Skip(3 + ArmRig.PalmLimbs).Where((_, i) => i % 2 == 1)
            .Select(l => ToPlane(l.Sweep)).ToArray();
        check($"{s} a curved grip opens on flat skin", opened && flatTips.All(d => MathF.Abs(d) <= ArmSolver.HandPress),
            $"{opened}, {string.Join(", ", flatTips.Select(d => $"{d * 1000:F2}"))} mm");

        var other = new Scene(s.Body, s.Rig.Left, s.World);
        var hand = new ArmContact(s.Rig);
        hand.Update(other.Frame, ask, other.Points, other.Own, 1 / 30f, true, start);
        check($"{s} the first held frame is the preview", hand.State == ArmState.Held && SameContact(hand.Pose, seen)
            && hand.Miss == preview.Miss && !hand.Switched && hand.AtEdge == preview.AtEdge, $"{hand.State}");

        bool still = true;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++)
        {
            hand.Update(other.Frame, ask, other.Points, other.Own, 1 / 144f, true);
            still &= hand.State == ArmState.Held && !hand.Switched && hand.Pose.WristAt == seen.WristAt && hand.Pose.Hand == seen.Hand;
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        check($"{s} the planted hand settles without allocating", still && SameContact(hand.Pose, seen) && bytes == 0, $"{hand.State}, {bytes} bytes");

        // The worker is a frame behind a moving target, even on a click with no drag.
        var nearby = other.On(Hips, here + Vector3.UnitZ * .05f);
        bool matches = start.TryShow(other.Frame, nearby, out var shown);
        hand.Update(other.Frame, nearby, other.Points, other.Own, 1 / 60f, true, start);
        matches &= hand.State == ArmState.Held && !hand.Switched && SameContact(shown, hand.Pose);
        for (int i = 0; i < 101; i++)
        {
            hand.Update(other.Frame, i % 2 == 0 ? ask : nearby, other.Points, other.Own, 1 / 60f, true);
            matches &= hand.State == ArmState.Held && !hand.Switched && SameContact(hand.Pose, i % 2 == 0 ? seen : shown);
        }
        check($"{s} reprojects without dragging or accumulating drift", matches, $"{hand.State}, {Vector3.Distance(seen.WristAt, hand.Pose.WristAt) * 1000:F3} mm");

        var root = Matrix4x4.CreateRotationY(.5f) * Matrix4x4.CreateTranslation(3, 0, -2);
        var moved = new Scene(s.Body, s.Rig.Left, root);
        hand.Update(moved.Frame, moved.On(Hips, here), moved.Points, moved.Own, 1 / 60f, true);
        float shift = Vector3.Distance(Vector3.Transform(s.Frame.ToWorld(seen.WristAt), root), moved.Frame.ToWorld(hand.Pose.WristAt));
        check($"{s} the grip travels with the skin", hand.State == ArmState.Held && !hand.Switched && shift < .0001f,
            $"{hand.State}, {shift * 1000:F2} mm");

        int misses = 0, staleBends = 0;
        float jump = 0, depth = 0, change = 0;
        for (int i = 1; i <= 24; i++)
        {
            var last = hand.Pose;
            var target = moved.On(Hips, here + Vector3.UnitZ * (.012f * i));
            hand.Update(moved.Frame, target, moved.Points, moved.Own, 1 / 60f, true, following: last);
            if (hand.State != ArmState.Held || hand.Miss > .02f) misses++;
            var current = hand.Pose;
            for (int finger = 0; finger < ArmRig.Fingers; finger++)
            {
                var bend = current.Grip[finger];
                change = MathF.Max(change, Vector2.Distance(seen.Grip[finger], bend));
                for (int part = 0; part < 2; part++)
                {
                    var link = ArmPose.FingerSweep(moved.Rig, moved.Frame, finger, part, bend, current.WristAt, current.Hand);
                    var gap = moved.Points.Query(link, moved.Own, .02f);
                    depth = MathF.Max(depth, gap.Error - gap.Gap);
                }
            }
            if (hand.Start is not { } next || !next.TryShow(moved.Frame, target, out var shownNow) ||
                !SameContact(current, shownNow)) staleBends++;
            if (last.Reaches && hand.Pose.Reaches) jump = Math.Max(jump, Vector3.Distance(last.WristAt, hand.Pose.WristAt));
        }
        check($"{s} a slow drag across the hip holds contact", misses == 0 && jump < .015f, $"{misses} misses, {jump * 1000:F1} mm step");

        check($"{s} sliding refits the grip and publishes the new bends", change > 0 && depth <= ArmSolver.HandPress && staleBends == 0,
            $"{change:F1} degrees, {depth * 1000:F2} mm, {staleBends} stale");

        // The finger that began on a rounded edge must be able to open again.
        // Confirm the tips are still down on the actual mesh when the drag stops.
        var end = moved.On(Hips, here + Vector3.UnitZ * (.012f * 24));
        var stopped = hand.Pose;
        bool steady = true;
        for (int i = 0; i < 30; i++)
        {
            hand.Update(moved.Frame, end, moved.Points, moved.Own, 1 / 60f, true);
            steady &= hand.State == ArmState.Held && SameContact(stopped, hand.Pose);
        }
        var distances = moved.Limbs(stopped).Skip(3 + ArmRig.PalmLimbs).Where((_, i) => i % 2 == 1)
            .Select(l => moved.Mesh.Query(l.Sweep, moved.Own, .1f).Gap).ToArray();
        check($"{s} after a drag the fingers settle against the mesh", steady && distances.All(d => MathF.Abs(d) <= ArmSolver.HandPress),
            $"{steady}, {string.Join(", ", distances.Select(d => $"{d * 1000:F2}"))} mm");

        hand.Release();
        check($"{s} release forgets the arm", hand.State == ArmState.None && hand.Start == null && !hand.Pose.Reaches, "");
        var stale = FindContact(hand, s, ask with { Spot = ask.Spot + Vector3.UnitY * 2 }, s.Points, true, start);
        check($"{s} a preview never grants a distant click", stale == ArmState.Refused && hand.Start == null && !hand.Pose.Reaches, $"{stale}");
    }

    static void ContactAcross(Action<string, bool, string> check, Scene s)
    {
        Matrix4x4 At(float off) => Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, off);
        ArmAsk On(float off, Vector3 unit) => new(Vector3.Transform(Torso.At + Torso.Size * unit, At(off)),
            Vector3.Normalize(Vector3.TransformNormal(unit / Torso.Size, At(off))));
        PointSurface Both(float off)
        {
            var skin = new PointSurface(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, s.World),
                new BodyPose(2, s.Body, s.Model, Vector3.One, At(off))));
            skin.Rebind(s.Own);
            return skin;
        }

        var hand = new ArmContact(s.Rig);
        // The middle of the palm won't go this far. A pad nearer the knuckles will.
        var unit = Vector3.Normalize(new Vector3(-s.Rig.Out * .35f, .35f, 1));
        var close = FindContact(hand, s, On(.65f, unit), Both(.65f), true);
        check($"{s} another part of the palm can make contact", close == ArmState.Held && hand.Tips == null && hand.Miss <= .002f,
            $"{close}, {hand.Miss * 1000:F1} mm");
        hand.Release();
        float off = .69f;
        var skin = Both(off);
        var ask = On(off, unit);
        var state = FindContact(hand, s, ask, skin, false);
        check($"{s} the fingers can reach beyond the palm", state == ArmState.Held && hand.Tips != null && hand.Miss <= .02f,
            $"{state}, {hand.Tips}, {hand.Miss * 1000:F1} mm");
        if (hand.Start is { } start)
        {
            float pressed = s.Limbs(hand.Pose).Skip(3 + ArmRig.PalmLimbs)
                .Select(l => skin.Query(l.Sweep, s.Own, .02f)).Max(hit => hit.Error - hit.Gap);
            check($"{s} no reaching finger exceeds skin compression", pressed <= ArmSolver.HandPress, $"{pressed * 1000:F1} mm");
            var other = new ArmContact(s.Rig);
            other.Update(s.Frame, ask, Both(off), s.Own, 1 / 60f, false, start);
            check($"{s} the held fingertips match the preview", other.State == ArmState.Held && other.Tips == hand.Tips
                && SameContact(other.Pose, hand.Pose) && start.TryShow(s.Frame, ask, out var seen) && SameContact(seen, hand.Pose), $"{other.State}");
            int misses = 0, rolls = 0;
            float jump = 0;
            for (int i = 1; i <= 30; i++)
            {
                var previous = other.Pose;
                var target = On(off, Vector3.Normalize(new Vector3(-s.Rig.Out * .35f, .35f + .004f * i, 1)));
                other.Update(s.Frame, target, skin, s.Own, 1 / 60f, false, following: previous);
                if (other.State != ArmState.Held || other.Miss > .02f) misses++;
                if (other.Tips?.Roll != hand.Tips?.Roll) rolls++;
                if (previous.Reaches && other.Pose.Reaches) jump = Math.Max(jump, Vector3.Distance(previous.WristAt, other.Pose.WristAt));
            }
            check($"{s} sliding fingertips keep their approach", misses == 0 && rolls == 0 && jump < .015f,
                $"{misses} misses, {rolls} rolled, {jump * 1000:F1} mm step");
            var palm = FindContact(other, s, ask, skin, true, start);
            check($"{s} a palm grip cannot inherit a fingertip reach", palm == ArmState.Refused && other.Tips == null, $"{palm}");
        }
        var blocked = FindContact(hand, s, On(.4f, -Vector3.UnitZ), Both(.4f), false);
        check($"{s} the hand cannot reach through the other person", blocked is ArmState.Refused or ArmState.Lost
            && hand.Start == null && !hand.Pose.Reaches, $"{blocked}");
        hand.Release();
        var behind = On(-.35f, Vector3.Normalize(new Vector3(-s.Rig.Out * .75f, -.2f, -1)));
        var rear = FindContact(hand, s, behind, Both(-.35f), true);
        check($"{s} can hold a clear patch behind the shoulder", rear == ArmState.Held && hand.Miss <= .02f,
            $"{rear}, {hand.Miss * 1000:F1} mm");
    }

    // Somebody right in front. Low down and round their far side no hand touches the point that is asked for.
    static void ContactBeside(Action<string, bool, string> check, Scene s)
    {
        var there = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .5f);
        ArmAsk On(Vector3 unit) => new(Vector3.Transform(Torso.At + Torso.Size * unit, there),
            Vector3.Normalize(Vector3.TransformNormal(unit / Torso.Size, there)));
        PointSurface Both()
        {
            var bound = new PointSurface(new BodySnapshot(new BodyPose(1, s.Body, s.Model, Vector3.One, s.World),
                new BodyPose(2, s.Body, s.Model, Vector3.One, there)));
            bound.Rebind(s.Own);
            return bound;
        }
        var skin = Both();
        int refused = 0, held = 0, unlike = 0, buried = 0, far = 0, stays = 0;
        Vector3 from = default;
        float least = float.PositiveInfinity;
        for (int i = 0; i < 24; i++)
        {
            float round = (i % 6 - 2.5f) * .5f, high = (i / 6 - 2f) * .4f;
            var unit = Vector3.Normalize(new Vector3(MathF.Sin(round), high, MathF.Cos(round)));
            var ask = On(unit);
            var alone = new ArmContact(s.Rig);
            if (FindContact(alone, s, ask, skin, true) != ArmState.Refused) continue;
            refused++;
            var hand = new ArmContact(s.Rig) { Beside = .25f };
            if (FindContact(hand, s, ask, skin, true) != ArmState.Held) continue;
            held++;
            if (!(hand.Miss <= .26f) || hand.Tips != null) far++;
            if (!s.Limbs(hand.Pose).All(l => skin.Query(l.Sweep, s.Own, l.Press).Quality == Quality.ProvenClear)) buried++;
            // What the preview shows is what the click takes. From there it may ease a little nearer, without being let look beside the point again.
            var click = new ArmContact(s.Rig);
            bool shows = hand.Start!.Value.TryShow(s.Frame, ask, out var shown) && Travel(shown, hand.Pose) < .0001f;
            if (!shows || click.Update(s.Frame, ask, Both(), s.Own, 1 / 60f, true, hand.Start) != ArmState.Held ||
                Travel(click.Pose, hand.Pose) > .002f || click.Switched) unlike++;
            bool still = true;
            for (int j = 0; j < 60; j++)
            {
                var was = click.Pose;
                still &= click.Update(s.Frame, ask, skin, s.Own, 1 / 60f, true) == ArmState.Held && !click.Switched && Travel(was, click.Pose) < .005f;
            }
            if (still && click.Miss < hand.Miss + .001f) stays++;
            if (hand.Miss < least) (least, from) = (hand.Miss, unit);
        }
        check($"{s} lies beside a point no hand can touch", refused >= 5 && held >= refused / 2 && far == 0 && buried == 0,
            $"{refused} refused alone, {held} held beside, {far} too far, {buried} buried");
        check($"{s} beside a point the hold is the preview and stays", held > 0 && unlike == 0 && stays == held, $"{unlike} unlike it, {stays} of {held} stay");
        if (held == 0) return;

        // From there on it is dragged like any other: to a point that can be touched it comes all the way.
        var drag = new ArmContact(s.Rig) { Beside = .25f };
        FindContact(drag, s, On(from), skin, true);
        var to = Vector3.Normalize(new Vector3(-s.Rig.Out * .2f, .2f, 1));
        float jump = 0;
        int lost = 0;
        bool over = false;
        for (int i = 1; i <= 240; i++)
        {
            var last = drag.Pose;
            var state = drag.Update(s.Frame, On(Vector3.Normalize(Vector3.Lerp(from, to, MathF.Min(1, i / 120f)))), skin, s.Own, 1 / 60f, true, following: last);
            if (state != ArmState.Held) lost++;
            else if (drag.Switched) over = true;
            else if (last.Reaches) jump = MathF.Max(jump, Vector3.Distance(last.WristAt, drag.Pose.WristAt));
        }
        check($"{s} dragged from beside a point it comes to one it can touch", lost == 0 && jump < .03f && drag.Miss < .01f,
            $"{lost} lost, {jump * 1000:F1} mm step, went over {over}, {drag.Miss * 1000:F1} mm off");

        // A point nothing is near stays refused, also once it was held elsewhere.
        drag.Release();
        var none = FindContact(drag, s, On(-Vector3.UnitZ) with { Spot = Vector3.Transform(new(0, 1.2f, 1.6f), s.World) }, skin, true);
        check($"{s} nothing within reach beside it: refused", none == ArmState.Refused && drag.Start == null && !drag.Pose.Reaches, $"{none}");
    }

    static void ContactWithLean(Action<string, bool, string> check, Scene s)
    {
        var b = s.Body;
        var body = new BodyData(b.Bones.ToArray(), b.Positions.ToArray(), [.. Enumerable.Range(0, b.Positions.Length).Select(v => b.Weights(v).ToArray())],
            b.Pieces.ToArray(), [.. Enumerable.Range(0, b.Pieces.Length).Select(p => b.Faces(p).ToArray())], BodyData.ArmRegions(b.Bones)).Joined();
        var rig = new ArmRig(body, s.Rig.Left);
        Part[] own = [new(1, 0, rig.Left ? BodyData.LeftArm : BodyData.RightArm)];
        var there = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .69f);
        BodySnapshot Both(Matrix4x4[] model) => new(new BodyPose(1, body, model, Vector3.One, s.World), new BodyPose(2, body, s.Model, Vector3.One, there));
        PointSurface Bind(Matrix4x4[] model)
        {
            var skin = new PointSurface(Both(model));
            skin.Rebind(own);
            return skin;
        }

        var unit = Vector3.Normalize(new Vector3(-s.Rig.Out * .35f, .35f, 1));
        var ask = new ArmAsk(Vector3.Transform(Torso.At + Torso.Size * unit, there), Vector3.Normalize(Vector3.TransformNormal(unit / Torso.Size, there)));
        var lean = new ArmLean(Both(s.Model), rig);
        PoseInput[] upright = [new(1, s.Model, Vector3.One, s.World), new(2, s.Model, Vector3.One, there)];
        var by = lean.Find(upright, [new(0, ask) { Contact = true }]);
        var model = s.Model.ToArray();
        if (by.HasValue) lean.Apply(by.Value, model);
        var preview = new ArmContact(rig);
        var frame = rig.Read(model, s.World);
        var first = preview.Update(frame, ask, Bind(model), own, 1 / 60f, true, quick: true);
        check($"{s} leaning brings a distant palm into contact", by is { Size: > 0 } && first == ArmState.Held && preview.Miss <= .02f,
            $"{by}, {first}, {preview.Miss * 1000:F1} mm");
        var hold = new ArmContact(rig);
        var state = hold.Update(frame, ask, Bind(model), own, 1 / 60f, true, preview.Start);
        check($"{s} a leaned preview transfers its exact contact", preview.Start.HasValue && state == ArmState.Held
            && SameContact(hold.Pose, preview.Pose), $"{state}");
        var back = new ArmContact(rig);
        var straight = back.Update(rig.Read(s.Model, s.World), ask, Bind(s.Model), own, 1 / 60f, true, preview.Start, quick: true);
        check($"{s} removing the lean invalidates the planted preview", straight is ArmState.Refused or ArmState.Lost
            && !back.Pose.Reaches, $"{straight}, {back.Miss * 1000:F1} mm");
    }
}
