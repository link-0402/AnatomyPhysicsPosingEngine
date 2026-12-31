using System.Numerics;

namespace Ape;

/// <summary>One mesh of a body: where it came from, what it is, and its run of vertices and triangle corners.</summary>
public sealed record BodyMesh(string File, string? GamePath, string Material, Cover Cover,
    int FirstVertex, int VertexCount, int FirstCorner, int CornerCount);

/// <summary>
/// Everything a character shows, in the rest pose of its own skeleton: skin, clothes, hair, face and tail. It is
/// complete by design. The labels say what each part is and never decide what is in it.
/// The arrays are the body's own: read them, don't write them. Any thread.
/// </summary>
public sealed class CharacterBody {
    /// <summary>Bones a vertex can follow.</summary>
    public const int Slots = SurfaceSource.Slots;

    readonly Dictionary<string, int> byName;
    // A pick can identify its body without keeping the whole body alive.
    internal object SurfaceKey { get; } = new();

    /// <summary>The skeleton's: 801 for a Miqo'te woman.</summary>
    public ushort Race { get; internal init; }
    public Bone[] Bones { get; }
    public BodyMesh[] Meshes { get; }
    public Vector3[] Rest { get; }
    /// <summary>As the models have them, zero where they have none.</summary>
    public Vector3[] Normals { get; }
    /// <summary>Slots a vertex, into Bones. An unused slot has weight 0.</summary>
    public ushort[] SkinBones { get; }
    /// <summary>Slots a vertex, 255 together.</summary>
    public byte[] SkinWeights { get; }
    public BodyArea[] Areas { get; }
    public BodySide[] Sides { get; }
    /// <summary>Three a triangle.</summary>
    public int[] Corners { get; }
    /// <summary>What couldn't be read, or was read with a gap: for a person to see.</summary>
    public string[] Problems { get; }
    /// <summary>False when a file couldn't be read. It may have been locked or gone for a moment, so another read can do better.</summary>
    public bool Whole { get; internal init; } = true;
    /// <summary>How many there are. The arrays are longer in a body made of scratch, which never leaves the reader.</summary>
    internal int Vertices { get; }

    internal CharacterBody(Bone[] bones, Dictionary<string, int> byName, BodyMesh[] meshes, int vertices, int corners, string[] problems,
        Scratch? scratch = null, BodyMeasures? measured = null) {
        (Bones, this.byName, Meshes, Problems, Vertices) = (bones, byName, meshes, problems, vertices);
        (shape, parts) = (measured?.Shape, measured?.Parts);
        Rest = Take<Vector3>(vertices);
        Normals = Take<Vector3>(vertices);
        SkinBones = Take<ushort>(vertices * Slots);
        SkinWeights = Take<byte>(vertices * Slots);
        Areas = Take<BodyArea>(vertices);
        Sides = Take<BodySide>(vertices);
        Corners = Take<int>(corners);

        T[] Take<T>(int length) => scratch != null ? scratch.Array<T>(length) : new T[length];
    }

    /// <summary>For BodyMeasures, which outlives the body.</summary>
    internal IReadOnlyDictionary<string, int> ByName => byName;

    /// <summary>The mesh a vertex belongs to.</summary>
    public int MeshOf(int vertex) {
        int mesh = Meshes.Length - 1;
        while (Meshes[mesh].FirstVertex > vertex) mesh--;
        return mesh;
    }

    readonly HandShape?[] hands = new HandShape?[2];

    /// <summary>The hand as its skin has it, or its glove. Measured once, some milliseconds. Null: a body without one.</summary>
    public HandShape? Hand(bool left) => hands[left ? 1 : 0] ??= HandShape.Measure(this, left);

    readonly Lock measuring = new();
    BodyShape? shape;

    /// <summary>Limbs, torso, neck, breasts and butt as the skin has them, or what is worn. Measured once, some tenths of a second at most.</summary>
    public BodyShape Shape() => Shape(null);

    BodyShape Shape(Scratch? scratch) {
        lock (measuring) return shape ??= BodyShape.Measure(this, scratch ?? new());
    }

    readonly Lock measuringParts = new();
    BodyParts? parts;

    /// <summary>Openings, shaft, testicles, tail, ears, lips and tongue. Measured once, some tenths of a second at most.</summary>
    public BodyParts Parts() => Parts(null);

    BodyParts Parts(Scratch? scratch) {
        lock (measuringParts) return parts ??= BodyParts.Measure(this, scratch ?? new());
    }

    /// <summary>Its shape and parts and what they need to be posed, without the body: for whoever keeps many people.</summary>
    public BodyMeasures Measures() => Measures(null);

    internal BodyMeasures Measures(Scratch? scratch) => new(this, Shape(scratch), Parts(scratch));

    /// <summary>The bone's index, or -1.</summary>
    public int BoneNamed(string name) => byName.GetValueOrDefault(name, -1);

    /// <summary>
    /// The body as a surface to pick and land on, thinned to cells of a few millimetres. Its Kind is the Cover,
    /// its Area the BodyArea, its Model the index into Meshes. Eyes, lashes and the mouth hide what is behind them
    /// and are never picked.
    /// </summary>
    public SurfaceMesh Surface(float cell = .006f, float hairCell = .012f) {
        using var source = new SurfaceSource();
        for (int m = 0; m < Meshes.Length; m++) {
            var mesh = Meshes[m];
            byte kind = mesh.Cover is Cover.Eyes or Cover.Lashes or Cover.Mouth ? SurfaceSource.NoKind : (byte)mesh.Cover;
            for (int v = mesh.FirstVertex; v < mesh.FirstVertex + mesh.VertexCount; v++) {
                bool arm = Areas[v] is BodyArea.Shoulder or BodyArea.UpperArm or BodyArea.Forearm or BodyArea.Hand;
                byte side = !arm || Sides[v] == BodySide.Middle ? (byte)255 : Sides[v] == BodySide.Left ? (byte)0 : (byte)1;
                source.AddVertex(Rest[v], SkinBones.AsSpan(v * Slots, Slots), SkinWeights.AsSpan(v * Slots, Slots),
                    kind, (byte)Areas[v], side, mesh.Cover == Cover.Skin, m, -1);
            }
        }
        source.Tri.AddRange(Corners);
        using var small = source.Decimate(cell, out _, m => Meshes[m].Cover == Cover.Hair ? hairCell : cell);
        var surface = SurfaceMesh.Build(small,
            b => Matrix4x4.Decompose(Bones[b].Reference, out _, out var turn, out var at) ? (at, turn) : null);
        surface.BodyKey = SurfaceKey;
        return surface;
    }

    /// <summary>
    /// The body as one solid for the clearance test: skin and everything worn, without hair, lashes, eyes and
    /// mouth. Each arm is a region of its own (BodyData.ArmRegions). Surface is this body's. Null while there is
    /// nothing solid, as when no model has loaded yet.
    /// </summary>
    public BodyData? Clearance(SurfaceMesh surface) => BodyData.From(this, surface);
}
