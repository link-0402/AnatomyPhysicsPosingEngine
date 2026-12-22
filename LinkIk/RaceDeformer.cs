using System.Buffers.Binary;
using System.Numerics;
using System.Text;

namespace LinkIk;

/// <summary>
/// The game's race file (chara/xls/boneDeformer/human.pbd): per race and bone, the matrix that takes a model made
/// for the race above it onto its own skeleton. Came from Instant Edit's RacialDeformer.
/// </summary>
sealed class RaceDeformer : IKept {
    public const string GamePath = "chara/xls/boneDeformer/human.pbd";
    /// <summary>Reshapes nothing.</summary>
    public static readonly RaceDeformer None = new();

    // The game's tree of races has three levels, its largest number is 2.7 and its longest name 29 letters.
    const int MaxSteps = 32, MaxName = 512;
    const float MaxValue = 100;

    readonly byte[] bytes;
    public long Bytes => bytes.Length + 20L * races.Length;
    readonly (int Race, int Node, int Matrices)[] races;
    /// <summary>Per tree node, the node above it and the race it stands for, or -1.</summary>
    readonly (int Parent, int Race)[] nodes;

    RaceDeformer() => (bytes, races, nodes) = ([], [], []);

    public RaceDeformer(byte[] file) {
        bytes = file;
        int count = I32(0);
        if (count is < 1 or > 4096 || 4 + count * 20L > file.Length) throw Broken();
        races = new (int, int, int)[count];
        nodes = new (int, int)[count];
        for (int i = 0; i < count; i++) {
            races[i] = ((ushort)I16(4 + i * 12), I16(6 + i * 12), I32(8 + i * 12));
            int node = 4 + count * 12 + i * 8;
            nodes[i] = (I16(node), I16(node + 6));
        }
    }

    public bool Knows(int race) => Array.Exists(races, r => r.Race == race);

    /// <summary>
    /// What reshapes a model made for one race onto another's skeleton, per bone and for row vectors. A bone it
    /// doesn't list stays as it is. The game reshapes for the races below the model's own only: null for any other
    /// pair.
    /// </summary>
    public IReadOnlyDictionary<string, Matrix4x4>? Onto(int skeletonRace, int modelRace) {
        int at = Array.FindIndex(races, r => r.Race == skeletonRace);
        if (at < 0) return null;
        // Each race's matrices start from the shape of the race above it, so the oldest ancestor's go first.
        // Penumbra's helper composes them the other way round, which is 5 to 24 mm off on the game's own skeletons.
        var result = Matrices(races[at].Matrices);
        for (int steps = 0; steps < Math.Min(races.Length, MaxSteps); steps++) {
            at = Above(at);
            if (at < 0) return null;
            if (races[at].Race == modelRace) return result;
            foreach (var (bone, matrix) in Matrices(races[at].Matrices))
                if (result.TryGetValue(bone, out var after)) result[bone] = matrix * after;
        }
        throw Broken();
    }

    int Above(int race) {
        int node = races[race].Node;
        int parent = node >= 0 && node < nodes.Length ? nodes[node].Parent : -1;
        int above = parent >= 0 && parent < nodes.Length ? nodes[parent].Race : -1;
        return above < races.Length ? above : -1;
    }

    Dictionary<string, Matrix4x4> Matrices(int at) {
        var result = new Dictionary<string, Matrix4x4>(StringComparer.Ordinal);
        if (at == 0) return result;
        int bones = I32(at);
        if (bones is < 0 or > 4096) throw Broken();
        int matrices = at + 4 + (bones + (bones & 1)) * 2;
        for (int b = 0; b < bones; b++) {
            int name = at + (ushort)I16(at + 4 + b * 2);
            int end = name < bytes.Length ? Array.IndexOf(bytes, (byte)0, name, Math.Min(bytes.Length - name, MaxName)) : -1;
            if (end < 0) throw Broken();
            // Stored as three rows for column vectors.
            var m = Matrix4x4.Identity;
            for (int row = 0; row < 3; row++)
                for (int column = 0; column < 4; column++) {
                    float value = BitConverter.Int32BitsToSingle(I32(matrices + b * 48 + (row * 4 + column) * 4));
                    if (!(MathF.Abs(value) <= MaxValue)) throw Broken();
                    m[column, row] = value;
                }
            result[Encoding.UTF8.GetString(bytes, name, end - name)] = m;
        }
        return result;
    }

    short I16(int at) => at >= 0 && at <= bytes.Length - 2 ? BinaryPrimitives.ReadInt16LittleEndian(bytes.AsSpan(at)) : throw Broken();
    int I32(int at) => at >= 0 && at <= bytes.Length - 4 ? BinaryPrimitives.ReadInt32LittleEndian(bytes.AsSpan(at)) : throw Broken();
    static InvalidDataException Broken() => new("The race file is damaged.");
}
