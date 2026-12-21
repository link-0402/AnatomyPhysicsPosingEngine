using LinkIk;
using System.Numerics;

// A closed tube along Y with a pole at each end. Bone b of each vertex is also its region.
// Faces between rings i and i+1 ride ring i or ring i+1 alternately, so a cut between
// two rings zigzags the way a dominant-bone cut does on a real skin.
static class Tube
{
    public static BodyData Build(int rings, int columns, Func<int, int, Vector3> at, int[,] bone, int bones)
    {
        List<Vector3> pos = [];
        List<Influence[]> weights = [];
        List<Triangle> faces = [];
        int Add(Vector3 p, int b)
        {
            pos.Add(p);
            weights.Add([new(b, 1)]);
            return pos.Count - 1;
        }

        var first = at(0, 0);
        var last = at(rings - 1, 0);
        int low = Add(new(0, first.Y - .02f, 0), bone[0, 0]);
        var index = new int[rings, columns];
        for (int i = 0; i < rings; i++)
            for (int j = 0; j < columns; j++)
                index[i, j] = Add(at(i, j), bone[i, j]);
        int high = Add(new(0, last.Y + .02f, 0), bone[rings - 1, 0]);
        for (int j = 0; j < columns; j++)
        {
            int n = (j + 1) % columns;
            faces.Add(new(low, index[0, j], index[0, n]));
            faces.Add(new(index[rings - 1, j], high, index[rings - 1, n]));
            for (int i = 0; i + 1 < rings; i++)
            {
                faces.Add(new(index[i, j], index[i + 1, j], index[i, n]));
                faces.Add(new(index[i + 1, j], index[i + 1, n], index[i, n]));
            }
        }
        var rig = Enumerable.Range(0, bones).Select(b => new Bone($"bone{b}", -1, Matrix4x4.Identity)).ToArray();
        return new BodyData(rig, pos.ToArray(), weights.ToArray(), [new("tube")], [faces.ToArray()],
            Enumerable.Range(0, bones).ToArray());
    }

    public static Vector3 Ring(float radius, float y, int column, int columns)
    {
        var (s, c) = MathF.SinCos(column * MathF.Tau / columns);
        return new(radius * c, y, radius * s);
    }

    // Vertices with a cut degree other than zero or two, by the documented ride rule.
    public static List<int> Branches(int[] vertexBone, Triangle[] faces)
    {
        Dictionary<(int, int), int> owner = [];
        Dictionary<int, int> degree = [];
        foreach (var t in faces)
        {
            int region = vertexBone[t.B] == vertexBone[t.C] ? vertexBone[t.B] : vertexBone[t.A];
            foreach (var (a, b) in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
            {
                if (owner.Remove((b, a), out int other))
                {
                    if (other == region) continue;
                    degree[a] = degree.GetValueOrDefault(a) + 1;
                    degree[b] = degree.GetValueOrDefault(b) + 1;
                }
                else owner[(a, b)] = region;
            }
        }
        return degree.Where(d => d.Value != 2).Select(d => d.Key).ToList();
    }
}
