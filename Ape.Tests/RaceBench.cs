using Ape;
using System.Numerics;

// "races <folder>" uses the base skeletons and human.pbd from the vanilla reader cases.
static class RaceBench
{
    static readonly string[] Names = ["Midlander", "Highlander", "Elezen", "Miqo'te", "Roegadyn", "Lalafell", "Au Ra", "Hrothgar", "Viera"];

    public static void Table(string folder)
    {
        var races = new RaceDeformer(File.ReadAllBytes(Path.Combine(folder, "files", RaceDeformer.GamePath)));
        var bodies = new Dictionary<int, SkeletonInput>();
        for (int i = 1; i <= 2 * Names.Length; i++)
        {
            int race = i * 100 + 1;
            var input = ReaderCases.Load(Path.Combine(folder, $"vanilla_c{race:0000}.json"));
            if (input.Race != race || !races.Knows(race)) throw new InvalidDataException($"Missing race c{race:0000}.");
            bodies.Add(race, input.Skeletons[0]);
        }
        var at = bodies.ToDictionary(b => b.Key, b => ReaderCases.Places(b.Value));
        var pairs = new Dictionary<(int From, int To), IReadOnlyDictionary<string, Matrix4x4>>();
        foreach (int to in bodies.Keys)
            foreach (int from in bodies.Keys)
                if (races.Onto(to, from) is { } steps) pairs.Add((from, to), steps);

        int earlierOnly = 0, unlisted = 0;
        Console.WriteLine("Rest errors in mm. Listed as in reader. Other columns are medians by nearest listed parent.");
        Console.WriteLine("model wearer race          listed   use       n    still  earlier   parent  bones");
        foreach (var (from, to) in pairs.Keys)
        {
            // The longest playable route has two steps. Use only single steps for the matrices,
            // so Onto's choice of keys for a longer route can't decide the answer.
            int via = bodies.Keys.SingleOrDefault(r => pairs.ContainsKey((from, r)) && pairs.ContainsKey((r, to)));
            var first = via == 0 ? null : pairs[(from, via)];
            var last = pairs[(via == 0 ? from : via, to)];
            Matrix4x4 Move(string bone) => first != null && first.TryGetValue(bone, out var m) ? m * last[bone] : last[bone];
            float Error(string bone, Matrix4x4 m) => 1000 * Vector3.Distance(Vector3.Transform(at[from][bone], m), at[to][bone]);

            var body = bodies[to];
            string? Parent(int b)
            {
                for (int p = body.Parents[b]; p >= 0; p = body.Parents[p])
                    if (last.ContainsKey(body.Bones[p])) return body.Bones[p];
                return null;
            }

            var common = Enumerable.Range(0, body.Bones.Length).Where(b => at[from].ContainsKey(body.Bones[b])).ToArray();
            var listed = common.Select(b => body.Bones[b])
                .Where(k => last.ContainsKey(k) && !k.StartsWith("j_kami") && !k.StartsWith("n_sippo"))
                .Select(k => Error(k, Move(k))).Order().ToArray();
            string race = Names[(to / 100 - 1) / 2] + (to / 100 % 2 == 1 ? " M" : " F");
            string row = $"c{from:0000} c{to:0000}  {race,-12} {listed[listed.Length / 2],6:F2}";
            var missing = common.Where(b => !last.ContainsKey(body.Bones[b]));
            foreach (var group in missing.GroupBy(b => (Parent: Parent(b), Earlier: first?.ContainsKey(body.Bones[b]) == true)))
            {
                var bones = group.Select(b => body.Bones[b]).ToArray();
                float Median(Func<string, Matrix4x4> move)
                {
                    var errors = bones.Select(k => Error(k, move(k))).Order().ToArray();
                    return (errors[(errors.Length - 1) / 2] + errors[errors.Length / 2]) / 2;
                }
                if (group.Key.Earlier) earlierOnly += bones.Length;
                else unlisted += bones.Length;
                float still = Median(_ => Matrix4x4.Identity);
                string earlier = group.Key.Earlier ? Median(k => first![k]).ToString("F2") : "-";
                float parent = Median(_ => group.Key.Parent is { } p ? Move(p) : Matrix4x4.Identity);
                Console.WriteLine($"{row}   {group.Key.Parent ?? "-",-7} {bones.Length,2}  {still,7:F2}  {earlier,7}  {parent,7:F2}  " +
                    string.Join(" ", bones));
            }
            if (to is 1701 or 1801)
                foreach (string k in new[] { "j_kosi", "j_mune_l", "j_mune_r" })
                    if (last.ContainsKey(k)) Console.WriteLine($"{row}   {k} listed, error {Error(k, Move(k)):F4} mm");
        }
        Console.WriteLine($"{bodies.Count} skeletons, {pairs.Count} pairs. Bones missing from the last step: {earlierOnly} earlier only, {unlisted} unlisted.");
    }
}
