using LinkIk;
using System.Diagnostics;
using System.Numerics;

// "hands <folder> [name]": how well the measured fingers fit the skin of real characters.
static class HandCases
{
    static float Pick(List<float> values, float share)
    {
        if (values.Count == 0) return float.NaN;
        values.Sort();
        return values[(int)((values.Count - 1) * share)];
    }

    public static bool Table(string folder, string only)
    {
        var files = Directory.GetFiles(folder, "*.json").Order().Where(f => Path.GetFileName(f).Contains(only)).ToArray();
        var said = new (bool Good, string Text)[files.Length];
        Parallel.For(0, files.Length, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(2, Environment.ProcessorCount / 2) }, i => said[i] = One(folder, files[i]));
        Console.WriteLine("mm. tip: limb past the mesh's (index, middle, ring, little, thumb). front, back: the finger's surface past the limb, p5 p50 p95");
        foreach (var (_, text) in said) Console.Write(text);
        bool good = files.Length > 0 && said.All(s => s.Good);
        Console.WriteLine(good ? "hands: all fit" : "hands: FAILED");
        return good;
    }

    static (bool, string) One(string folder, string file)
    {
        bool good = true;
        var text = new System.Text.StringBuilder();
        {
            string name = Path.GetFileNameWithoutExtension(file);
            var body = ReaderCases.Reader(folder).Read(ReaderCases.Load(file));
            var solid = body.Clearance(body.Surface())!;
            foreach (bool left in new[] { true, false })
            {
                var clock = Stopwatch.StartNew();
                var shape = body.Hand(left)!;
                double took = clock.Elapsed.TotalMilliseconds;
                var rig = new ArmRig(solid, left);
                var hand = body.Bones[rig.Hand].Reference;
                Matrix4x4.Invert(hand, out var toHand);
                // Every vertex of a finger, by its heaviest part, without nails: skin if there is any past the second joint.
                var points = new List<(int Part, Vector3 At, Vector3 Normal, bool Skin)>();
                for (int v = 0; v < body.Rest.Length; v++)
                {
                    if (body.Areas[v] != BodyArea.Hand || body.Meshes[body.MeshOf(v)].Cover is not (Cover.Skin or Cover.Cloth)) continue;
                    int best = v * CharacterBody.Slots;
                    for (int k = best + 1; k < (v + 1) * CharacterBody.Slots; k++)
                        if (body.SkinWeights[k] > body.SkinWeights[best]) best = k;
                    int main = body.SkinBones[best], finger = Array.IndexOf(rig.FingerBones, rig.Carrier[main]);
                    if (finger >= 0)
                        points.Add((finger * 2 + (rig.PastMiddle(main, finger) ? 1 : 0), Vector3.Transform(body.Rest[v], toHand),
                            Vector3.TransformNormal(body.Normals[v], toHand), body.Meshes[body.MeshOf(v)].Cover == Cover.Skin));
                }
                bool bare = points.Any(p => p.Skin);
                points.RemoveAll(p => p.Skin != bare);
                {
                    var limbs = shape.Limbs;
                    var tips = new float[ArmRig.Fingers];
                    var (front, rear) = (new List<float>(), new List<float>());
                    for (int f = 0; f < ArmRig.Fingers; f++)
                    {
                        var turn = ArmRig.Turn(rig.InHand(shape.Bones[f * 2 + 1]));
                        var way = Vector3.Transform(Vector3.UnitX, turn);
                        var limb = limbs[f * 2 + 1];
                        tips[f] = (Vector3.Dot(limb.B, way) + limb.RadiusB - points.Where(p => p.Part == f * 2 + 1).Max(p => Vector3.Dot(p.At, way))) * 1000;
                        for (int part = 0; part < 2; part++)
                        {
                            var l = limbs[f * 2 + part];
                            var toward = -Vector3.Transform(Vector3.UnitY, ArmRig.Turn(rig.InHand(shape.Bones[f * 2 + part])));
                            foreach (var p in points.Where(p => p.Part == f * 2 + part && MathF.Abs(Vector3.Dot(Vector3.Normalize(p.Normal), toward)) > .8f))
                            {
                                float t = Vector3.Dot(p.At - l.A, l.B - l.A) / (l.B - l.A).LengthSquared();
                                if (t is < 0 or > 1) continue;
                                float off = Vector3.Dot(p.At - Vector3.Lerp(l.A, l.B, t), toward);
                                (off > 0 ? front : rear).Add((MathF.Abs(off) - float.Lerp(l.RadiusA, l.RadiusB, t)) * 1000);
                            }
                        }
                    }
                    // No finger gets thicker toward its tip.
                    bool widens = shape.Limbs.Any(l => l.RadiusB > l.RadiusA * 1.05f);
                    if (!(tips.All(t => MathF.Abs(t) < 2) && shape.Measured.All(m => m) && !widens)) good = false;
                    text.AppendLine($"{name,-14} {(left ? "L" : "R")}  tip {string.Join(" ", tips.Select(t => $"{t,5:F1}"))}  front {Pick(front, .05f),5:F1} {Pick(front, .5f),5:F1} {Pick(front, .95f),5:F1}  back {Pick(rear, .05f),5:F1} {Pick(rear, .5f),5:F1} {Pick(rear, .95f),5:F1}{(widens ? "  WIDENS" : "")}" +
                        $"  palm {string.Join(" ", shape.Palm.Select(s => $"{s.Heel * 1000:F0}-{s.Knuckles * 1000:F0}"))}  radii {string.Join(" ", shape.Limbs.Select(l => $"{l.RadiusA * 1000:F0}-{l.RadiusB * 1000:F0}"))}  {took:F0} ms");
                }
            }
        }
        return (good, text.ToString());
    }
}
