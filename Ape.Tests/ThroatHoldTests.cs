using Ape.Holding;
using System.Numerics;
using System.Text.Json;
using Bone = Ape.Holding.Bone;

/// <summary>Somebody held by the throat (ThroatHold), on a real skeleton: where the hands lie, that both stay whole and steady, and what it costs.</summary>
static class ThroatHoldTests
{
    const float Dt = 1 / 60f;
    const ushort Race = 801;

    static Skeleton Bones()
    {
        using var stream = typeof(ThroatHoldTests).Assembly.GetManifestResourceStream("miqote-f-rig.json")!;
        using var json = JsonDocument.Parse(stream);
        var all = json.RootElement.GetProperty("bones").EnumerateArray().ToArray();
        Bone Rest(JsonElement of)
        {
            var n = of[2].EnumerateArray().Select(x => x.GetSingle()).ToArray();
            return new(new Vector3(n[0], n[1], n[2]), Quaternion.Normalize(new(n[3], n[4], n[5], n[6])), new(n[7], n[8], n[9]));
        }
        return new([.. all.Select(b => b[0].GetString()!)], [.. all.Select(b => b[1].GetInt32())], [.. all.Select(Rest)]);
    }

    sealed class Two
    {
        public readonly Rig A, B;
        public readonly ThroatHold Hold;
        public double Time;

        public Two(Skeleton bones, float apart = 1, float turned = MathF.PI)
        {
            (A, B) = (new(bones), new(bones));
            Hold = new(bones, bones, Race);
            A.Stands = new(default, Quaternion.Identity, Vector3.One);
            B.Stands = new(new(0, 0, apart), Quaternion.CreateFromAxisAngle(Vector3.UnitY, turned), Vector3.One);
        }

        /// <summary>A frame: both as the game has them, and posed from there.</summary>
        public void Frame(Moment now)
        {
            Time += Dt;
            A.Skeleton.AtRest.CopyTo(A.Now, 0);
            B.Skeleton.AtRest.CopyTo(B.Now, 0);
            Hold.Pose(A, B, now with { Time = Time });
        }

        public Two Settled(Moment now)
        {
            for (int i = 0; i < 120; i++) Frame(now);
            return this;
        }

        /// <summary>How far a hand's middle is off the skin of the neck.</summary>
        public float OffNeck(bool left)
        {
            var (wrist, knuckle) = (A[left ? "j_te_l" : "j_te_r"].At, A[left ? "j_naka_a_l" : "j_naka_a_r"].At);
            return Hold.Neck(B).To(B, A).Off((wrist + knuckle) / 2);
        }
    }

    static readonly Moment Plain = new(1, .5f, 1, 0, false, false, 0);

    public static void Run(Action<string, bool, string> check)
    {
        var bones = Bones();
        (string Name, Moment Now, float Turned)[] ways =
        [
            ("the right hand", Plain, MathF.PI), ("the left hand", Plain with { Left = true }, MathF.PI), ("both hands", Plain with { Two = true }, MathF.PI),
            ("one arm, from behind", Plain with { Behind = true }, 0), ("both hands, from behind", Plain with { Behind = true, Two = true }, 0),
        ];
        foreach (var (name, now, turned) in ways)
        {
            var two = new Two(bones, 1, turned).Settled(now);
            check($"throat, {name}: both are whole, and it is reached", two.Hold.Whole && two.Hold.Reached && !two.Hold.TooFar && two.A.Now.All(b => b.Finite) && two.B.Now.All(b => b.Finite)
                && two.A.Torn() is null && two.B.Torn() is null, $"{two.Hold.Reached} {two.Hold.TooFar}");
            if (!now.Behind || now.Two)
            {
                foreach (var left in new[] { true, false })
                {
                    if (!now.Two && now.Left != left) continue;
                    float off = two.OffNeck(left);
                    check($"throat, {name}: the {(left ? "left" : "right")} one lies on the neck", off is > 0 and < .05f, $"{off * 1000:0} mm");
                }
            }

            // The bones keep their lengths: a pose turns joints, and pulls nothing longer.
            float stretched = 0;
            foreach (var rig in new[] { two.A, two.B })
                for (int i = 1; i < bones.Names.Length; i++)
                    if (bones.Parents[i] >= 0)
                        stretched = MathF.Max(stretched, MathF.Abs(Vector3.Distance(rig.Now[i].At, rig.Now[bones.Parents[i]].At) - Vector3.Distance(bones.AtRest[i].At, bones.AtRest[bones.Parents[i]].At)));
            check($"throat, {name}: no bone is pulled longer", stretched < 1e-3f, $"{stretched * 1000:0.00} mm");

            float most = 0;
            var was = (A: (Bone[])two.A.Now.Clone(), B: (Bone[])two.B.Now.Clone());
            for (int f = 0; f < 240; f++)
            {
                two.Frame(now);
                for (int i = 0; i < was.A.Length; i++)
                    most = MathF.Max(most, MathF.Max(Vector3.Distance(was.A[i].At, two.A.Now[i].At), Vector3.Distance(was.B[i].At, two.B.Now[i].At)));
                two.A.Now.CopyTo(was.A, 0);
                two.B.Now.CopyTo(was.B, 0);
            }
            check($"throat, {name}: nothing shakes while nobody struggles", most < .004f, $"{most * 1000:0.0} mm in a frame");
        }

        var free = new Two(bones).Settled(Plain with { Left = true });
        var idle = new Two(bones).Settled(Plain with { Left = true, Squeeze = 1 });
        string[] arm = ["j_ude_a_r", "j_ude_b_r", "j_te_r"];
        check("throat: the arm that holds nothing stays as the game has it", arm.All(b =>
            Vector3.Distance(free.A[b].From(free.A["j_sebo_c"]).At, bones.AtRest[bones[b]].From(bones.AtRest[bones["j_sebo_c"]]).At) < 1e-4f &&
            Vector3.Distance(free.A[b].At, idle.A[b].At) < 1e-4f), "");

        var up = new Two(bones).Settled(Plain with { Lift = 1 });
        float raised = up.B["j_kosi"].At.Y - new Two(bones).Settled(Plain).B["j_kosi"].At.Y;
        check("throat: lifted, they hang as far up as there is room for", up.Hold.Room > .05f && MathF.Abs(raised - up.Hold.Room) < .02f, $"{raised:0.000} of {up.Hold.Room:0.000} m");

        // From one hand to both and back, and to the other one: on the way, never at once.
        var change = new Two(bones).Settled(Plain);
        float jump = 0;
        foreach (var next in new[] { Plain with { Two = true }, Plain with { Left = true }, Plain })
            for (int f = 0; f < 90; f++)
            {
                var (l, r) = (change.A["j_te_l"].At, change.A["j_te_r"].At);
                change.Frame(next);
                jump = MathF.Max(jump, MathF.Max(Vector3.Distance(l, change.A["j_te_l"].At), Vector3.Distance(r, change.A["j_te_r"].At)));
            }
        check("throat: from one hand to two, and to the other, without a jump", jump < .08f, $"{jump * 1000:0} mm in a frame");

        var none = new Two(bones);
        none.Frame(Plain with { Hold = 0 });
        check("throat: no hold changes nothing", none.A.Now.SequenceEqual(bones.AtRest) && none.B.Now.SequenceEqual(bones.AtRest), "");

        foreach (var (name, now, turned) in ways)
        {
            var busy = now with { Lift = 1, Fight = 1, Air = .4f };
            var two = new Two(bones, 1, turned).Settled(busy);
            long bytes = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 20; i++) two.Frame(busy);
            bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
            check($"throat, {name}: a frame allocates nothing", bytes == 0, $"{bytes / 20} B");
        }

        // The hands shown before anybody's taken lie on the neck where it is.
        var ghost = new HoldGhost(bones, bones, Race);
        var (a, b) = (new Rig(bones), new Rig(bones));
        a.Stands = new(default, Quaternion.Identity, Vector3.One);
        b.Stands = new(new(0, 0, 2), Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI), Vector3.One);
        var place = ghost.Hands(a, b, false, false, 0);
        var standing = new Rig(bones) { Stands = b.Stands };
        var hand = Vector3.Transform((a["j_te_r"].At + a["j_naka_a_r"].At) / 2, place);
        float away = new ThroatHold(bones, bones, Race).Neck(standing).Off(standing.Local(hand));
        check("throat: the hands shown ahead lie on the neck where it is", away is > -.01f and < .06f, $"{away * 1000:0} mm");
    }
}
