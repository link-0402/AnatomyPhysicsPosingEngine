using System.Numerics;
using System.Runtime.InteropServices;

namespace Ape;

/// <summary>What a measure rests on. Cloth: some of it is cloth.</summary>
public enum Ground : byte { None, Skin, Cloth }

/// <summary>
/// A round part of the body. Middle isn't on the skin: it goes with the bones that carry the part's skin, by their mean
/// weights, and can't be found again on another body. Front is on the skin.
/// </summary>
public sealed record BodyBall(BodySpot Middle, float Radius, BodySpot Front, Ground On, int Points) {
    /// <summary>
    /// The ball with the body's bones at these places, model space, in the order of the body's bones. It grows with the
    /// bones that carry it.
    /// </summary>
    public (Vector3 At, float Radius) At(ReadOnlySpan<Matrix4x4> model) => (Middle.At(model).At, Radius * Middle.Growth(model));
}

/// <summary>
/// One cut across a limb or the torso: four spots on the skin, straight out from the cut's middle. Left and Right are the
/// character's own. Width and Depth are the whole cut's, so at the hips over the cheeks, where Back lies between them. All
/// at rest, metres.
/// </summary>
public sealed record BodyCut(BodySpot Front, BodySpot Back, BodySpot Left, BodySpot Right, Ground On) {
    public Vector3 Middle { get; } = (Front.Rest + Back.Rest + Left.Rest + Right.Rest) / 4;
    public float Width { get; internal init; }
    public float Depth { get; internal init; }
}

/// <summary>A limb's cuts, square to its bone, from the body outwards. At least three.</summary>
public sealed record BodyLimb(BodyArea Area, BodySide Side, BodyCut[] Cuts);

/// <summary>
/// The body's build, measured on its triangles at rest: limbs, torso, neck, shoulders, breasts and butt. Skin counts where it goes
/// all the way round a part, and the cloth with it where it doesn't. What is found are spots and sizes that go with the bones.
/// </summary>
public sealed class BodyShape {
    /// <summary>Directions looked in from the middle of a cut: left, front, right and back are every quarter.</summary>
    const int Around = 48, Quarter = Around / 4;
    /// <summary>Directions that may be empty: the hole of a seam, not a side without skin.</summary>
    const int Holes = 3;
    /// <summary>What a bone must carry of the skin for it to be the limb's, and to have to do with a breast or cheek at all.</summary>
    internal const float Mostly = .5f, Partly = .1f;

    readonly BodySpot?[] shoulders = new BodySpot?[2], nipples = new BodySpot?[2];
    readonly BodyBall?[] breasts = new BodyBall?[2], butts = new BodyBall?[2];

    /// <summary>UpperArm, Forearm, Thigh and Shin, the left one before the right. One that can't be measured isn't there.</summary>
    public BodyLimb[] Limbs { get; }
    /// <summary>Square to the spine, from the hips up to under the collarbones.</summary>
    public BodyCut[] Torso { get; }
    /// <summary>The narrowest of the torso between hips and ribs.</summary>
    public BodyCut? Waist { get; }
    /// <summary>The widest below the waist.</summary>
    public BodyCut? Hips { get; }
    /// <summary>
    /// Square to the neck, a fifth of the way from its bone to the head's, or higher where a collar hides the skin there: up to
    /// a third of the way. Always skin.
    /// </summary>
    public BodyCut? Neck { get; }
    /// <summary>What couldn't be measured and why, for a person to read.</summary>
    public string[] Missing { get; }

    /// <summary>The top of the shoulder, over its joint.</summary>
    public BodySpot? Shoulder(bool left) => shoulders[left ? 1 : 0];
    public BodyBall? Breast(bool left) => breasts[left ? 1 : 0];
    /// <summary>Its tip, by the shape of the bare skin. Null under cloth, and where none stands out clearly, as on most of the game's own men.</summary>
    public BodySpot? Nipple(bool left) => nipples[left ? 1 : 0];
    public BodyBall? Butt(bool left) => butts[left ? 1 : 0];

    /// <summary>All there are.</summary>
    internal IEnumerable<BodySpot> Spots() {
        var cuts = Limbs.SelectMany(l => l.Cuts).Concat(Torso).Append(Waist).Append(Hips).Append(Neck).OfType<BodyCut>();
        return cuts.SelectMany(c => new[] { c.Front, c.Back, c.Left, c.Right }).Concat(shoulders.Concat(nipples).OfType<BodySpot>())
            .Concat(breasts.Concat(butts).OfType<BodyBall>().SelectMany(b => new[] { b.Middle, b.Front }));
    }

    // BodyParts measures with these too.
    internal readonly record struct Face(int Triangle, int A, int B, int C, int Piece, float Longest);
    /// <summary>Where a cut crosses a triangle: both ends in the cut, and as weights of the triangle's corners.</summary>
    internal readonly record struct Edge(Face Face, Vector2 P, Vector2 Q, Vector3 AtP, Vector3 AtQ);
    readonly record struct Hit(float Far, int Triangle, int Piece, Vector3 Bary);
    /// <summary>A small piece of a triangle: how much of it the part's bones carry, and how much skin it stands for.</summary>
    internal readonly record struct Point(Vector3 At, Vector3 Facing, float Share, float Size, Face Face, Vector3 Bary) {
        public bool Skin => Face.Piece < 0;
    }

    // Only needed while measuring.
    internal readonly record struct Source(CharacterBody Body, BodyArea[] Areas, BodySide[] Sides, bool[] Sound, List<Face> Faces, Scratch Scratch) {
        /// <summary>Metres between two points on a triangle.</summary>
        public float Step { get; init; }
    }

    internal static BodyShape Measure(CharacterBody body, Scratch scratch) => new(body, scratch);

    BodyShape(CharacterBody body, Scratch scratch) {
        using var all = scratch.Open();
        var missing = new List<string>();
        var source = Read(body, scratch);
        float spine = At("j_kosi") is { } low && At("j_kubi") is { } high ? Vector3.Distance(low, high) : 0;
        // Without a spine it is taken for a middling one, for what doesn't need it.
        float size = spine > .01f ? spine : .35f;
        source = source with { Step = size / 80 };

        // Per limb its bone line and the areas its skin can go with. Near the armpit and the crotch a cut isn't closed.
        (BodyArea Area, string From, string To, BodyArea[] Own)[] limbs = [
            (BodyArea.UpperArm, "j_ude_a", "j_ude_b", [BodyArea.Shoulder, BodyArea.UpperArm, BodyArea.Forearm]),
            (BodyArea.Forearm, "j_ude_b", "j_te", [BodyArea.UpperArm, BodyArea.Forearm, BodyArea.Hand]),
            (BodyArea.Thigh, "j_asi_a", "j_asi_b", [BodyArea.Thigh, BodyArea.Knee, BodyArea.Butt, BodyArea.Shin]),
            (BodyArea.Shin, "j_asi_c", "j_asi_d", [BodyArea.Knee, BodyArea.Shin, BodyArea.Foot])];
        var measured = new List<BodyLimb>();
        foreach (var (area, from, to, own) in limbs)
            foreach (var side in new[] { BodySide.Left, BodySide.Right }) {
                string name = $"{side} {(area == BodyArea.UpperArm ? "upper arm" : area.ToString().ToLowerInvariant())}", end = side == BodySide.Left ? "_l" : "_r";
                if (At(from + end) is not { } a || At(to + end) is not { } b || Vector3.Distance(a, b) < .01f) {
                    missing.Add($"{name}: the skeleton lacks its bones.");
                    continue;
                }
                using var some = scratch.Open();
                var axis = Vector3.Normalize(b - a);
                var front = Square(Vector3.UnitZ, axis);
                var (faces, hold) = Part(source, bone => source.Sides[bone] == side && own.Contains(source.Areas[bone]), Mostly, Vector3.Distance(a, b) * 1.5f);
                // High on the thigh the hips carry much of the skin. What of them lies past the body's middle isn't this leg's.
                var (wider, share) = (faces, hold);
                if (area == BodyArea.Thigh && At("j_kosi") is { } between) {
                    (wider, share) = Part(source, bone => source.Sides[bone] == side && own.Contains(source.Areas[bone]) || source.Areas[bone] == BodyArea.Hips, Mostly, Vector3.Distance(a, b) * 1.5f);
                    for (int v = 0; v < body.Vertices; v++)
                        if ((body.Rest[v].X - between.X) * (a.X - between.X) < 0) share[v] = 0;
                }
                var cuts = new List<BodyCut>();
                foreach (float along in new[] { .1f, .25f, .4f, .55f, .7f, .85f }) {
                    var (at, left) = (Vector3.Lerp(a, b, along), Vector3.Cross(front, axis));
                    if ((Cut(source, faces, hold, at, axis, left, front) ?? (wider != faces ? Cut(source, wider, share, at, axis, left, front) : null)) is { } cut) cuts.Add(cut);
                }
                if (cuts.Count < 3) missing.Add($"{name}: neither skin nor cloth goes all the way round it.");
                else measured.Add(new(area, side, [.. cuts]));
            }
        Limbs = [.. measured];

        Torso = [];
        // Without what dangles.
        BodyArea[] trunk = [BodyArea.Hips, BodyArea.Groin, BodyArea.Belly, BodyArea.Chest, BodyArea.Breast, BodyArea.Collar, BodyArea.Neck, BodyArea.Butt, BodyArea.Thigh];
        var (trunkFaces, trunkHold) = Part(source, bone => trunk.Contains(source.Areas[bone]) && !Dangles(body.Bones[bone].Name), Mostly, size * .75f);
        if (spine < .01f || At("j_sebo_b") is not { } ribs || At("j_sebo_c") is not { } chest || At("j_asi_a_l") is not { } leftHip || At("j_asi_a_r") is not { } rightHip)
            missing.Add("Torso, waist and hips: the skeleton lacks their bones.");
        else {
            var hips = At("j_kosi")!.Value;
            var up = (At("j_kubi")!.Value - hips) / spine;
            var front = Square(Vector3.UnitZ, up);
            float Up(Vector3 p) => Vector3.Dot(p - hips, up);
            float joints = Up((leftHip + rightHip) / 2), step = spine / 36;
            var found = new List<(float At, int Step, BodyCut Cut)>();
            for (int i = 0; joints * 1.6f + i * step < Up(chest); i++) {
                float at = joints * 1.6f + i * step;
                if (Cut(source, trunkFaces, trunkHold, hips + up * at, up, Vector3.Cross(up, front), front, legs: at < 0) is { } cut) found.Add((at, i, cut));
            }
            // Under a coat a few cuts can close on the skin or a rim beneath it: a waist's width doesn't jump like that.
            for (int i = 1; i < found.Count; i++) {
                if (found[i].Cut.On != Ground.Skin || found[i - 1].Cut.On == Ground.Skin) continue;
                int end = i;
                while (end < found.Count && found[end].Cut.On == Ground.Skin) end++;
                if (end < found.Count && found[i - 1].Cut.Width > found[i].Cut.Width * 1.2f && found[end].Cut.Width > found[end - 1].Cut.Width * 1.2f)
                    found.RemoveRange(i, end - i);
            }
            if (found.Zip(found.Skip(1)).Any(p => p.Second.Step - p.First.Step > 3)) missing.Add("Torso: at some heights neither skin nor cloth goes all the way round it.");
            Torso = [.. found.Where(f => f.Step % 3 == 0).Select(f => f.Cut)];
            var middle = found.Where(f => f.At > joints && f.At < (Up(ribs) + Up(chest)) / 2).ToArray();
            if (found.Count == 0) missing.Add("Torso: neither skin nor cloth goes all the way round it.");
            var waist = middle.Length > 0 ? middle.MinBy(f => f.Cut.Width) : default;
            // At the edge of a hole the narrowest cut is just the last one there is.
            if (waist.Cut != null && found.Any(f => f.Step < waist.Step && f.Step >= waist.Step - 3) && found.Any(f => f.Step > waist.Step && f.Step <= waist.Step + 3)) Waist = waist.Cut;
            else missing.Add("Waist: neither skin nor cloth goes all the way round there.");
            var under = found.Where(f => f.At <= (waist.Cut != null ? waist.At : 0)).ToArray();
            if (under.Any(f => f.At <= joints + step)) Hips = under.MaxBy(f => f.Cut.Width).Cut;
            else missing.Add("Hips: neither skin nor cloth goes all the way round them.");
        }

        foreach (bool left in new[] { true, false }) {
            string name = left ? "Left" : "Right", end = left ? "_l" : "_r";
            shoulders[left ? 1 : 0] = At("j_ude_a" + end) is { } joint ? Top(joint) : null;
            if (shoulders[left ? 1 : 0] == null) missing.Add($"{name} shoulder: {(At("j_ude_a" + end) == null ? "the skeleton lacks its bone" : "nothing covers it")}.");
        }

        // A cheek is half the hips wide at most.
        float cheek = Hips is { } widest ? widest.Width / 4 : size * .2f;
        if (body.Race / 100 is 11 or 12 || body.Race % 100 == 4) missing.Add("Neck, breasts, nipples and butt: never measured on Lalafell or children.");
        else {
            var bust = Sides(end => [.. new[] { body.BoneNamed("j_mune" + end) }.Where(b => b >= 0)]);
            var cheeks = Sides(Butt);
            foreach (bool left in new[] { true, false }) {
                string name = left ? "Left" : "Right", end = left ? "_l" : "_r";
                int side = left ? 1 : 0;
                int bone = body.BoneNamed("j_mune" + end);
                if (bone < 0 || !source.Sound[bone]) missing.Add($"{name} breast: the skeleton lacks its bone.");
                else {
                    using (scratch.Open()) breasts[side] = Ball(source, Points(source, bust[side], size * .3f, bust[1 - side]), body.Bones[bone].Reference.Translation, float.PositiveInfinity, BodyArea.Breast, left);
                    if (breasts[side] == null) missing.Add($"{name} breast: neither skin nor cloth goes with its bone.");
                }
                var butt = Butt(end);
                if (butt.Length > 0) {
                    var root = butt.Aggregate(Vector3.Zero, (sum, b) => sum + body.Bones[b].Reference.Translation) / butt.Length;
                    using (scratch.Open()) butts[side] = Ball(source, Points(source, cheeks[side], size * .3f, cheeks[1 - side]), root, cheek, BodyArea.Butt, left);
                }
                // A body without bones for it, or whose clothes don't follow them.
                butts[side] ??= Cheek(left);
                if (butts[side] == null) missing.Add($"{name} butt cheek: neither skin nor cloth covers it.");
                nipples[side] = Tip(breasts[side], left);
                if (nipples[side] == null) missing.Add($"{name} nipple: none stands out on bare skin.");
            }
            if (At("j_kubi") is not { } neck || At("j_kao") is not { } head || Vector3.Distance(neck, head) < .01f) missing.Add("Neck: the skeleton lacks its bones.");
            else if ((Neck = Throat(neck, head)) == null) missing.Add("Neck: no skin goes all the way round it.");
        }
        Missing = [.. missing];

        Vector3? At(string name) => body.BoneNamed(name) is var b and >= 0 && source.Sound[b] ? body.Bones[b].Reference.Translation : null;

        int[] Butt(string end) => [.. Enumerable.Range(0, body.Bones.Length).Where(b => source.Sound[b] && source.Areas[b] == BodyArea.Butt && body.Bones[b].Name.EndsWith(end))];

        // Right, left.
        bool[][] Sides(Func<string, int[]> bones) => [Below(body, bones("_r")), Below(body, bones("_l"))];

        BodySpot? Top(Vector3 joint) {
            using var some = scratch.Open();
            var (faces, hold) = Part(source, bone => source.Areas[bone] is BodyArea.Shoulder or BodyArea.UpperArm or BodyArea.Collar or BodyArea.Chest or BodyArea.Neck, Mostly, size * .75f);
            var hits = Hits(source, Across(source, faces, joint, Vector3.UnitZ, Vector3.UnitX, Vector3.UnitY), hold, default, Vector3.UnitX, Vector3.UnitY);
            var top = Near(Outermost(hits, h => h.Piece < 0), Quarter) ?? Near(Outermost(hits, _ => true), Quarter);
            return top is { } hit ? BodySpot.On(body, hit.Triangle, hit.Bary) : null;
        }

        BodyCut? Throat(Vector3 neck, Vector3 head) {
            using var some = scratch.Open();
            // Cloth never counts, so it needn't be cut.
            var skin = scratch.List<Face>();
            foreach (ref readonly var f in CollectionsMarshal.AsSpan(source.Faces))
                if (f.Piece < 0) skin.Add(f);
            var (faces, hold) = Part(source with { Faces = skin }, bone => source.Areas[bone] is BodyArea.Neck or BodyArea.Head or BodyArea.Collar or BodyArea.Chest or BodyArea.Shoulder, Mostly, size * .75f);
            var axis = Vector3.Normalize(head - neck);
            var front = Square(Vector3.UnitZ, axis);
            foreach (float along in new[] { .2f, .25f, .3f, 1 / 3f })
                if (Cut(source, faces, hold, Vector3.Lerp(neck, head, along), axis, Vector3.Cross(axis, front), front) is { } cut) return cut;
            return null;
        }

        // Round the breast's front. A body without breasts has it somewhere on the front of its chest.
        BodySpot? Tip(BodyBall? breast, bool left) {
            if (breast != null) {
                const float reach = .035f;
                var (at, way) = (breast.Front.Rest, breast.Front.RestFacing);
                return breast.On != Ground.Skin ? null : BodyBump.Find(source, at - new Vector3(reach), at + new Vector3(reach), (p, facing) => Vector3.Distance(p, at) <= reach && Vector3.Dot(facing, way) > 0);
            }
            if (Torso.Length == 0 || Torso[^1] is not { On: Ground.Skin } top || At("j_sebo_b") is not { } ribs) return null;
            var chest = top.Front.Rest;
            float highY = chest.Y + size * .12f;
            if (highY < ribs.Y) return null; // On a leg model the last cut can still be at the hips.
            var (near, far) = (chest.X + (left ? 1 : -1) * size * .15f, chest.X + (left ? 1 : -1) * size * .4f);
            return BodyBump.Find(source, new(MathF.Min(near, far), ribs.Y, chest.Z - size * .1f), new(MathF.Max(near, far), highY, chest.Z + size * .15f), (_, facing) => facing.Z > .5f);
        }

        BodyBall? Cheek(bool left) {
            if (At("j_kosi") is not { } hips || At(left ? "j_asi_a_l" : "j_asi_a_r") is not { } joint) return null;
            using var some = scratch.Open();
            float drop = hips.Y - joint.Y, side = MathF.Sign(joint.X - hips.X);
            // Not down into the cleft, which faces the other cheek, nor the inside of the cloth in front.
            float cleft = MathF.Abs(joint.X - hips.X) * .25f;
            var inside = joint with { Z = joint.Z - drop * .5f };
            var points = Points(source, Array.ConvertAll(source.Areas, area => area is BodyArea.Hips or BodyArea.Butt or BodyArea.Thigh), size * .75f, take: p =>
                p.Share >= Mostly && p.Facing.Z < 0 && Vector3.Dot(p.Facing, p.At - inside) > 0 && (p.At.X - hips.X) * side > cleft && p.At.Y > joint.Y - drop * .6f && p.At.Y < joint.Y + drop * .8f);
            foreach (ref var p in CollectionsMarshal.AsSpan(points)) p = p with { Share = 1 };
            return Ball(source, points, inside, cheek, BodyArea.Butt, left);
        }
    }

    static bool Dangles(string bone) => bone.Contains("ochinko") || bone.Contains("funyachin") || bone.Contains("kougan") || bone.Contains("kintama");

    static Vector3 Square(Vector3 v, Vector3 axis) => Vector3.Normalize(v - axis * Vector3.Dot(v, axis));

    // The bones and what hangs from them, up to the next joint: a mod's own breast bone counts, a finger wouldn't.
    static bool[] Below(CharacterBody body, int[] bones) {
        var own = new bool[body.Bones.Length];
        for (int b = 0; b < own.Length; b++)
            own[b] = bones.Contains(b) || body.Bones[b].Parent is var p and >= 0 && own[p] && !body.Bones[b].Name.StartsWith("j_", StringComparison.Ordinal);
        return own;
    }

    // The skin and the cloth, without what follows a bone that isn't a place. A bone whose name says nothing carries
    // something that dangles, so it has no area here.
    internal static Source Read(CharacterBody body, Scratch scratch, Func<BodyMesh, bool>? take = null) {
        var bones = body.Bones;
        var sound = Array.ConvertAll(bones, b => MathF.Abs(b.Reference.GetDeterminant()) is > 1e-9f and < 1e9f && b.Reference.Translation.Length() < 100);
        var faces = scratch.List<Face>();
        var (up, first) = (scratch.Welds, scratch.Places);
        up.Clear();
        first.Clear();
        foreach (var mesh in body.Meshes) {
            // An Au Ra's tail is skin.
            if (!(take?.Invoke(mesh) ?? mesh.Cover is Cover.Skin or Cover.Cloth && BodyLabels.Model(mesh.GamePath)?.Kind != 't' && !Shell(mesh))) continue;
            for (int c = mesh.FirstCorner; c < mesh.FirstCorner + mesh.CornerCount; c += 3) {
                var (i, j, k) = (body.Corners[c], body.Corners[c + 1], body.Corners[c + 2]);
                if (!Follows(i) || !Follows(j) || !Follows(k)) continue;
                var (p, q, r) = (body.Rest[i], body.Rest[j], body.Rest[k]);
                float longest = MathF.Max(Vector3.Distance(p, q), MathF.Max(Vector3.Distance(q, r), Vector3.Distance(r, p)));
                if (!float.IsFinite(longest)) continue;
                int piece = -1;
                if (mesh.Cover == Cover.Cloth) {
                    piece = Weld(i);
                    up[Root(Weld(j))] = Root(piece);
                    up[Root(Weld(k))] = Root(piece);
                }
                faces.Add(new(c / 3, i, j, k, piece, longest));
            }
        }
        // Cloth by its connected pieces: a belt is another piece than the trousers it holds.
        foreach (ref var face in CollectionsMarshal.AsSpan(faces))
            if (face.Piece >= 0) face = face with { Piece = Root(face.Piece) };
        return new(body, Array.ConvertAll(bones, b => BodyLabels.Area(b.Name)), Array.ConvertAll(bones, b => BodyLabels.Side(b.Name)), sound, faces, scratch);

        bool Follows(int v) {
            for (int k = v * CharacterBody.Slots; k < (v + 1) * CharacterBody.Slots; k++)
                if (body.SkinWeights[k] > 0 && !sound[body.SkinBones[k]]) return false;
            return true;
        }
        int Weld(int v) {
            if (first.TryGetValue(body.Rest[v], out int known)) return known;
            up[v] = v;
            return first[body.Rest[v]] = v;
        }
        int Root(int v) {
            while (up[v] != v) v = up[v] = up[up[v]];
            return v;
        }
    }

    /// <summary>A shell of body hair is skin by its name, but has a material of its own (_h).</summary>
    internal static bool Shell(BodyMesh mesh) => mesh.Cover == Cover.Skin && mesh.Material.EndsWith("_h.mtrl", StringComparison.OrdinalIgnoreCase);

    // The triangles these bones carry at least that much of somewhere, and per vertex how much. A triangle longer than that
    // is torn: a broken file's vertices lie at the model's origin.
    internal static (List<Face> Faces, float[] Hold) Part(Source source, Func<int, bool> own, float least, float torn) {
        var body = source.Body;
        var mine = new bool[body.Bones.Length];
        for (int b = 0; b < mine.Length; b++) mine[b] = own(b);
        var hold = source.Scratch.Array<float>(body.Vertices);
        for (int v = 0; v < body.Vertices; v++) {
            int sum = 0;
            for (int k = v * CharacterBody.Slots; k < (v + 1) * CharacterBody.Slots; k++)
                if (mine[body.SkinBones[k]]) sum += body.SkinWeights[k];
            hold[v] = sum / 255f;
        }
        var faces = source.Scratch.List<Face>();
        foreach (ref readonly var f in CollectionsMarshal.AsSpan(source.Faces))
            if (f.Longest < torn && MathF.Max(hold[f.A], MathF.Max(hold[f.B], hold[f.C])) >= least) faces.Add(f);
        return (faces, hold);
    }

    // ---- Cuts

    static BodyCut? Cut(Source source, List<Face> faces, float[] hold, Vector3 at, Vector3 axis, Vector3 left, Vector3 front, bool legs = false) {
        using var some = source.Scratch.Open();
        var edges = Across(source, faces, at, axis, left, front);
        // From the bone first, then from the middle of what was found.
        Vector2 middle = default;
        Hit?[]? ring = null;
        Hit l = default, f = default, r = default, b = default;
        for (int round = 0; round < 3; round++) {
            using var one = source.Scratch.Open();
            var hits = Hits(source, edges, hold, middle, left, front);
            ring = Ring(hits);
            if (ring == null || Near(ring, 0) is not { } toLeft || Near(ring, Quarter) is not { } toFront ||
                Near(ring, Quarter * 2) is not { } toRight || Near(ring, Quarter * 3) is not { } toBack) return null;
            // Lower down a cut runs into the gap between the thighs: the skin in front lies far behind the thighs' beside it.
            if (legs && toFront.Far * 2 < .55f * ((Near(ring, Quarter / 2)?.Far ?? 0) + (Near(ring, Quarter * 3 / 2)?.Far ?? 0))) return null;
            (l, f, r, b) = (toLeft, toFront, toRight, toBack);
            middle += new Vector2(l.Far - r.Far, f.Far - b.Far) / 2;
        }
        return new(On(f), On(b), On(l), On(r), ring!.Any(h => h is { Piece: >= 0 }) ? Ground.Cloth : Ground.Skin) {
            Width = Reach(0) + Reach(Quarter * 2), Depth = Reach(Quarter) + Reach(Quarter * 3),
        };

        // How far the whole ring goes that way.
        float Reach(int way) => ring!.Select((h, i) => (h?.Far ?? 0) * MathF.Cos(MathF.Tau * (i - way) / Around)).Max();
        BodySpot On(Hit hit) => BodySpot.On(source.Body, hit.Triangle, hit.Bary);
    }

    // Where the plane through a place crosses the triangles, so a cut is right however few of them there are.
    internal static List<Edge> Across(Source source, List<Face> faces, Vector3 at, Vector3 axis, Vector3 left, Vector3 front) {
        var edges = source.Scratch.List<Edge>();
        var rest = source.Body.Rest;
        foreach (var face in faces) {
            var (a, b, c) = (rest[face.A] - at, rest[face.B] - at, rest[face.C] - at);
            float x = Vector3.Dot(a, axis), y = Vector3.Dot(b, axis), z = Vector3.Dot(c, axis);
            if (x >= 0 == y >= 0 && y >= 0 == z >= 0) continue;
            // The corner alone on its side of the cut, and the way from it to the two others.
            var (p, q) = x >= 0 == y >= 0 ? (Between(Vector3.UnitZ, Vector3.UnitX, z, x), Between(Vector3.UnitZ, Vector3.UnitY, z, y)) :
                x >= 0 == z >= 0 ? (Between(Vector3.UnitY, Vector3.UnitX, y, x), Between(Vector3.UnitY, Vector3.UnitZ, y, z)) :
                (Between(Vector3.UnitX, Vector3.UnitY, x, y), Between(Vector3.UnitX, Vector3.UnitZ, x, z));
            edges.Add(new(face, Flat(p), Flat(q), p, q));

            static Vector3 Between(Vector3 from, Vector3 to, float before, float after) => Vector3.Lerp(from, to, before / (before - after));
            Vector2 Flat(Vector3 bary) {
                var p = a * bary.X + b * bary.Y + c * bary.Z;
                return new(Vector3.Dot(p, left), Vector3.Dot(p, front));
            }
        }
        return edges;
    }

    // Per direction all skin and cloth of the part that faces out there, the furthest first. Two-sided cloth has a second
    // layer that faces in.
    static List<Hit>[] Hits(Source source, List<Edge> edges, float[] hold, Vector2 middle, Vector3 left, Vector3 front) {
        var hits = new List<Hit>[Around];
        for (int i = 0; i < Around; i++) {
            var (sin, cos) = MathF.SinCos(MathF.Tau * i / Around);
            var way = new Vector2(cos, sin);
            var outward = left * cos + front * sin;
            hits[i] = source.Scratch.List<Hit>();
            foreach (ref readonly var edge in CollectionsMarshal.AsSpan(edges)) {
                var (p, q) = (edge.P - middle, edge.Q - middle);
                float before = way.X * p.Y - way.Y * p.X, after = way.X * q.Y - way.Y * q.X;
                // Straight ahead often runs along a body's middle seam, where rounding must not open a gap.
                bool past = before >= 0 == after >= 0;
                if (past && MathF.Min(MathF.Abs(before), MathF.Abs(after)) > 1e-6f) continue;
                float share = !past ? before / (before - after) : MathF.Abs(before) < MathF.Abs(after) ? 0 : 1, far = Vector2.Dot(way, Vector2.Lerp(p, q, share));
                if (far <= 0) continue;
                var bary = Vector3.Lerp(edge.AtP, edge.AtQ, share);
                var face = edge.Face;
                if (hold[face.A] * bary.X + hold[face.B] * bary.Y + hold[face.C] * bary.Z < Mostly) continue;
                if (Vector3.Dot(BodySpot.Facing(source.Body, face.A, face.B, face.C, bary), outward) > 0) hits[i].Add(new(far, face.Triangle, face.Piece, bary));
            }
            hits[i].Sort((x, y) => y.Far.CompareTo(x.Far));
        }
        return hits;
    }

    // The skin if it goes all the way round. Else the innermost piece of cloth that does, with the skin beside it: a belt, a
    // cuff or a long top lies over it. Else all there is. Null if even that leaves a side open.
    static Hit?[]? Ring(List<Hit>[] hits) {
        var bare = Outermost(hits, h => h.Piece < 0);
        if (Closed(bare)) return bare;
        var own = hits.SelectMany(h => h.Select(x => x.Piece).Where(p => p >= 0).Distinct()).CountBy(p => p).Where(p => p.Value >= Around - Holes)
            .Select(p => (Piece: p.Key, Ring: Outermost(hits, h => h.Piece == p.Key))).Where(p => Closed(p.Ring)).OrderBy(p => p.Ring.Sum(h => h?.Far ?? 0)).ToArray();
        var all = Outermost(hits, h => own.Length == 0 || h.Piece < 0 || h.Piece == own[0].Piece);
        return Closed(all) ? all : null;

        static bool Closed(Hit?[] ring) => ring.Count(h => h == null) <= Holes;
    }

    // The furthest in each direction. One that stands out from those beside it is a scrap or a stray weight, and the next one
    // in counts.
    static Hit?[] Outermost(List<Hit>[] hits, Func<Hit, bool> take) {
        var next = new int[Around];
        var (ring, before) = (new Hit?[Around], new Hit?[Around]);
        for (int i = 0; i < Around; i++) Next(i);
        for (bool changed = true; changed;) {
            changed = false;
            ring.CopyTo(before, 0);
            for (int i = 0; i < Around; i++) {
                if (before[i] is not { } own || own.Far <= Usual(before, i) * 1.5f) continue;
                Next(i);
                changed = true;
            }
        }
        return ring;

        void Next(int i) {
            while (next[i] < hits[i].Count && !take(hits[i][next[i]])) next[i]++;
            ring[i] = next[i] < hits[i].Count ? hits[i][next[i]++] : null;
        }
    }

    // How far out it is around there: the middle one of an eighth of the way round to both sides.
    static float Usual(Hit?[] ring, int i) {
        Span<float> near = stackalloc float[Around / 4 + 1];
        int count = 0;
        for (int k = i + Around * 7 / 8; k <= i + Around * 9 / 8; k++)
            if (ring[k % Around] is { } hit) near[count++] = hit.Far;
        near[..count].Sort();
        return count > 0 ? near[count / 2] : 0;
    }

    // That direction, or the nearest beside it where a seam leaves a hole.
    static Hit? Near(Hit?[] ring, int i) => ring[i] ?? ring[(i + 1) % Around] ?? ring[(i + Around - 1) % Around] ?? ring[(i + 2) % Around] ?? ring[(i + Around - 2) % Around];

    // ---- Balls

    // The triangles of a part in small pieces, so its size counts and not where its vertices are. What the other
    // side's bones carry about as much of is neither's: a neck cloth hangs in front of both breasts. take leaves the rest out
    // before it fills the list: a hip has some 200,000.
    internal static List<Point> Points(Source source, bool[] own, float torn, bool[]? other = null, Func<Point, bool>? take = null) {
        var body = source.Body;
        var (faces, hold) = Part(source, b => own[b], Partly, torn);
        var others = other == null ? null : Part(source, b => other[b], Partly, torn).Hold;
        var points = source.Scratch.List<Point>();
        foreach (var face in faces) {
            var (a, b, c) = (body.Rest[face.A], body.Rest[face.B], body.Rest[face.C]);
            int steps = Math.Clamp((int)MathF.Ceiling(face.Longest / source.Step), 1, 60);
            float size = Vector3.Cross(b - a, c - a).Length() / 2 / (steps * steps);
            for (int i = 0; i < steps; i++)
                for (int j = 0; j < 2 * (steps - i) - 1; j++) {
                    // The small triangles of a row, every other one upside down.
                    float third = j % 2 == 0 ? 1 / 3f : 2 / 3f;
                    float v = (i + third) / steps, w = (j / 2 + third) / steps;
                    var bary = new Vector3(1 - v - w, v, w);
                    float share = hold[face.A] * bary.X + hold[face.B] * v + hold[face.C] * w;
                    if (others != null && others[face.A] * bary.X + others[face.B] * v + others[face.C] * w > share * .75f) continue;
                    if (share < Partly) continue;
                    var point = new Point(a * bary.X + b * v + c * w, BodySpot.Facing(body, face.A, face.B, face.C, bary), share, size, face, bary);
                    if (take == null || take(point)) points.Add(point);
                }
        }
        return points;
    }

    /// <summary>
    /// The ball that lies closest to the skin that is mostly the part's own: what its bones carry at least half as much of as
    /// they do where they carry the most. A breast's front is the middle of the furthest of it, the way it faces as a whole. A
    /// cheek is nearly flat, so its front is straight behind the ball's middle.
    /// </summary>
    internal static BodyBall? Ball(Source source, List<Point> points, Vector3 root, float largest, BodyArea area, bool left) {
        const float frontShare = .03f;
        points.RemoveAll(p => !p.Skin && Vector3.Dot(p.Facing, p.At - root) < 0);
        if (points.Count == 0) return null;
        // Far past nearly all of it lies a scrap with a stray weight.
        float reach = Share(source.Scratch, points.Select(p => (Vector3.Distance(p.At, root), p.Size)), .9f) * 1.5f;
        points.RemoveAll(p => Vector3.Distance(p.At, root) > reach);

        var bare = Only(points, p => p.Skin);
        points = bare.Count > 0 && Middle(Main(points)) - root is var rough && rough.Length() > 1e-4f && Covers(bare, Vector3.Normalize(rough)) ? bare : Outer(points);
        var most = Main(points);
        float whole = most.Sum(p => p.Size);
        var axis = Vector3.Zero;
        foreach (var p in most) axis += p.Facing * p.Size;
        if (!(axis.Length() > whole * .05f)) return null;
        axis = area == BodyArea.Butt ? -Vector3.UnitZ : Vector3.Normalize(axis);
        float edge = Share(source.Scratch, most.Select(p => (Vector3.Dot(p.At - root, axis), p.Size)), 1 - frontShare) - .001f;
        var front = Middle(most.Where(p => Vector3.Dot(p.At - root, axis) >= edge));

        // Nearly flat skin fits a ball of any size: it gets the one it is a quarter of at most.
        largest = MathF.Min(largest, MathF.Sqrt(whole / MathF.PI));
        var centre = Fit(most) is { } fit && Vector3.Dot(front - fit, axis) is > 0 and var ahead && ahead < largest ? fit : Held(most, axis, largest);
        float radius = Share(source.Scratch, most.Select(p => (Vector3.Distance(p.At, centre), p.Size)), .5f);
        if (area == BodyArea.Butt) front = Middle([most.MinBy(p => Vector3.Cross(p.At - centre, axis).LengthSquared() + (Vector3.Dot(p.Facing, axis) > 0 ? 0 : 1))]);
        if (!(radius > .005f)) return null;

        // The nipple's own bone knows its place better.
        var body = source.Body;
        var tip = Array.ConvertAll(body.Bones, b => b.Name.StartsWith("nf_nipple", StringComparison.Ordinal));
        float peak = 0;
        foreach (var p in points) peak = MathF.Max(peak, On(p));
        if (peak > Partly) front = Middle(points.Where(p => On(p) >= peak / 2));
        // Facing the way the part does: in the cleft between two of them the skin can be near and face the other one.
        var nearest = points.Where(p => Vector3.Dot(p.Facing, axis) > .5f).DefaultIfEmpty(points[0]).MinBy(p => Vector3.DistanceSquared(p.At, front));
        var bary = SurfaceMesh.ClosestOn(front, body.Rest[nearest.Face.A], body.Rest[nearest.Face.B], body.Rest[nearest.Face.C]);

        var carried = new SortedDictionary<int, float>();
        foreach (var p in most)
            foreach (var (vertex, share) in (ReadOnlySpan<(int, float)>)[(p.Face.A, p.Bary.X), (p.Face.B, p.Bary.Y), (p.Face.C, p.Bary.Z)])
                for (int k = vertex * CharacterBody.Slots; k < (vertex + 1) * CharacterBody.Slots; k++)
                    if (body.SkinWeights[k] > 0)
                        carried[body.SkinBones[k]] = carried.GetValueOrDefault(body.SkinBones[k]) + body.SkinWeights[k] / 255f * share * p.Size / whole;
        bool clad = most.Any(p => !p.Skin);
        var middle = BodySpot.In(body, area, left ? BodySide.Left : BodySide.Right, clad ? Cover.Cloth : Cover.Skin, centre, axis, carried);
        return new(middle, radius, BodySpot.On(body, nearest.Face.Triangle, bary), clad ? Ground.Cloth : Ground.Skin, most.Count);

        // The most is what a fiftieth of the skin has, not one point.
        List<Point> Main(List<Point> some) {
            float least = Share(source.Scratch, some.Select(p => (p.Share, p.Size)), .98f) / 2;
            return Only(some, p => p.Share >= least);
        }

        List<Point> Only(List<Point> some, Func<Point, bool> take) {
            var kept = source.Scratch.List<Point>();
            foreach (ref readonly var p in CollectionsMarshal.AsSpan(some))
                if (take(p)) kept.Add(p);
            return kept;
        }

        float On(Point p) => Tip(p.Face.A) * p.Bary.X + Tip(p.Face.B) * p.Bary.Y + Tip(p.Face.C) * p.Bary.Z;
        float Tip(int v) {
            float sum = 0;
            for (int k = v * CharacterBody.Slots; k < (v + 1) * CharacterBody.Slots; k++)
                if (tip[body.SkinBones[k]]) sum += body.SkinWeights[k] / 255f;
            return sum;
        }

        // Whether the skin alone is on nearly every side of the part's front that has anything. Clothes go with it further round.
        bool Covers(List<Point> skin, Vector3 ahead) {
            var bared = skin.Select(p => Side(p, 4)).ToHashSet();
            var sides = points.Where(p => Vector3.Dot(Vector3.Normalize(p.At - root), ahead) > .5f).Select(p => Side(p, 4)).Distinct().ToArray();
            return sides.Count(s => bared.Any(b => Math.Abs(b.Item1 - s.Item1) <= 1 && Math.Abs(b.Item2 - s.Item2) <= 1 && Math.Abs(b.Item3 - s.Item3) <= 1)) >= sides.Length * .9f;
        }

        // What nothing further out lies over. Of several pieces of cloth on one side the largest counts, not the belt on it.
        List<Point> Outer(List<Point> some) {
            var sizes = new Dictionary<int, double>();
            foreach (var p in some) sizes[p.Face.Piece] = sizes.GetValueOrDefault(p.Face.Piece) + p.Size;
            var largest = new Dictionary<(int, int, int), float>();
            foreach (var (side, piece) in some.Where(p => !p.Skin).Select(p => (Side(p, 8), p.Face.Piece)).Distinct())
                for (int i = 0; i < 27; i++) {
                    var beside = (side.Item1 + i % 3 - 1, side.Item2 + i / 3 % 3 - 1, side.Item3 + i / 9 - 1);
                    largest[beside] = MathF.Max(largest.GetValueOrDefault(beside), (float)sizes[piece]);
                }
            some = Only(some, p => p.Skin || (float)sizes[p.Face.Piece] >= largest[Side(p, 8)]);
            var far = new Dictionary<(int, int, int), float>();
            foreach (var p in some) far[Side(p, 8)] = MathF.Max(far.GetValueOrDefault(Side(p, 8)), Vector3.Distance(p.At, root));
            return Only(some, p => Vector3.Distance(p.At, root) > far[Side(p, 8)] - .012f);
        }

        // The direction from the bone, in this many steps an axis.
        (int, int, int) Side(Point p, int steps) {
            var way = Vector3.Normalize(p.At - root) * steps;
            return ((int)MathF.Round(way.X), (int)MathF.Round(way.Y), (int)MathF.Round(way.Z));
        }
    }

    internal static Vector3 Middle(IEnumerable<Point> some) {
        var (sum, size) = (Vector3.Zero, 0f);
        foreach (var p in some) (sum, size) = (sum + p.At * p.Size, size + p.Size);
        return sum / size;
    }

    // The middle of the ball closest to these points, by least squares: |p|^2 = 2 middle . p + something, solved from the
    // points' own middle. Null if they lie in one plane.
    static Vector3? Fit(List<Point> points) {
        var from = Middle(points);
        double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0, x = 0, y = 0, z = 0;
        foreach (var p in points) {
            var d = p.At - from;
            double size = p.Size, square = d.LengthSquared() * size / 2;
            (xx, xy, xz, yy, yz, zz) = (xx + size * d.X * d.X, xy + size * d.X * d.Y, xz + size * d.X * d.Z, yy + size * d.Y * d.Y, yz + size * d.Y * d.Z, zz + size * d.Z * d.Z);
            (x, y, z) = (x + square * d.X, y + square * d.Y, z + square * d.Z);
        }
        double a = yy * zz - yz * yz, b = xz * yz - xy * zz, c = xy * yz - xz * yy, whole = xx * a + xy * b + xz * c, trace = xx + yy + zz;
        if (!(whole > trace * trace * trace * 1e-7)) return null;
        double e = xx * zz - xz * xz, f = xy * xz - xx * yz, g = xx * yy - xy * xy;
        return from + new Vector3((float)((a * x + b * y + c * z) / whole), (float)((b * x + e * y + f * z) / whole), (float)((c * x + f * y + g * z) / whole));
    }

    // The middle of the ball of this size that lies closest to these points: each moves it to where it would touch.
    static Vector3 Held(List<Point> points, Vector3 axis, float radius) {
        var middle = Middle(points);
        var centre = middle - axis * radius;
        for (int round = 0; round < 60; round++) {
            var (sum, size) = (Vector3.Zero, 0f);
            foreach (ref readonly var p in CollectionsMarshal.AsSpan(points)) (sum, size) = (sum + Vector3.Normalize(p.At - centre) * p.Size, size + p.Size);
            var next = middle - sum / size * radius;
            if (Vector3.Distance(next, centre) < 1e-5f) return next;
            centre = next;
        }
        return centre;
    }

    // The value below which this share of the size lies.
    internal static float Share(Scratch scratch, IEnumerable<(float Value, float Size)> some, float share) {
        using var _ = scratch.Open();
        var values = scratch.List<(float Value, float Size)>();
        values.AddRange(some);
        values.Sort((x, y) => x.Value.CompareTo(y.Value));
        double left = values.Sum(v => (double)v.Size) * share;
        foreach (var (value, size) in values)
            if ((left -= size) <= 0) return value;
        return values[^1].Value;
    }
}
