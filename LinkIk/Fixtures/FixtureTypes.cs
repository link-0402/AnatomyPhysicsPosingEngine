using System.Numerics;
using System.Text.Json;

namespace LinkIk.Fixtures;

/// <summary>
/// A transform {t, r, s} from a bone's space to its parent or model space: p' = t + rotate(r, s ⊙ p).
/// As a System.Numerics row-vector matrix that is Scale(s) * FromQuaternion(r) * Translation(t).
/// </summary>
public readonly record struct FixtureTransform(Vector3 T, Quaternion R, Vector3 S) {
    public static readonly FixtureTransform Identity = new(default, Quaternion.Identity, Vector3.One);

    /// <summary>R is used as stored. The format calls it unit length and normalises only a capsule's rest (section 8).</summary>
    public Matrix4x4 Matrix => Matrix4x4.CreateScale(S) * Matrix4x4.CreateFromQuaternion(R) * Matrix4x4.CreateTranslation(T);
    public Vector3 Apply(Vector3 p) => T + Vector3.Transform(S * p, R);
    public bool IsFinite => float.IsFinite(T.X + T.Y + T.Z + R.X + R.Y + R.Z + R.W + S.X + S.Y + S.Z);
}

/// <summary>A pose record's flag bits (section 6).</summary>
[Flags]
public enum FixtureFlags {
    None = 0,
    ReadIn = 1 << 0, ReadSolve = 1 << 1, ReadOut = 1 << 2, ReadDrawn = 1 << 3,
    DeltaMeasured = 1 << 4,
    KissDrawn = 1 << 5,
    SyncIn = 1 << 6, SyncSolve = 1 << 7, SyncOut = 1 << 8, SyncDrawn = 1 << 9,
    OtherUnreadable = 1 << 10,
    Checksum = 1 << 11,
    OtherStaleIn = 1 << 12, OtherStaleSolve = 1 << 13, OtherStaleOut = 1 << 14, OtherStaleDrawn = 1 << 15,
}

/// <summary>Stage names and their flag bits. Bits go by stage, not by the stage's slot in a record.</summary>
public static class FixtureStage {
    public const string In = "in", Solve = "solve", Out = "out", Drawn = "drawn";

    /// <summary>0..3 for the format's stages, -1 for any other name.</summary>
    public static int Index(string stage) => stage switch { In => 0, Solve => 1, Out => 2, Drawn => 3, _ => -1 };
    public static FixtureFlags Read(string stage) => (FixtureFlags)(1 << Checked(stage));
    public static FixtureFlags Sync(string stage) => (FixtureFlags)(1 << (6 + Checked(stage)));
    public static FixtureFlags OtherStale(string stage) => (FixtureFlags)(1 << (12 + Checked(stage)));

    static int Checked(string stage) =>
        Index(stage) is >= 0 and var i ? i : throw new ArgumentException($"Unknown stage '{stage}'.", nameof(stage));
}

/// <summary>One entry of header.bodies (section 3).</summary>
public sealed record FixtureBodyEntry(int Gen, string Role, int ObjectIndex, int FirstFrame, int Records,
    string Body, string Pose, string? Mesh, string? GeometryHash, string RigHash);

/// <summary>header.json (section 3). NaN for a null number; Settings and Constants are informational.</summary>
public sealed record FixtureHeader(string Format, int Version, string Label, string WriterName, string WriterVersion,
    string StartedUtc, int Frames, double Seconds, string StopReason, double CapsSeconds, double CapsMegabytes,
    bool CapsHit, IReadOnlyList<FixtureBodyEntry> Bodies, IReadOnlyList<string> Files, JsonElement Settings,
    JsonElement Constants);

/// <summary>A record of a body generation in a frame: pose-&lt;Gen&gt;.bin record Record.</summary>
public readonly record struct FixtureBodyRef(int Gen, int Record);

/// <summary>One line of frames.jsonl (section 10).</summary>
public sealed record FixtureFrame(int Frame, long RenderFrame, double T, float Dt, float DtReal,
    IReadOnlyList<FixtureBodyRef> Bodies, string? Solve, IReadOnlyList<int> Hands);

/// <summary>A spot {gen, tri, bary, sign} on a recorded generation's mesh (sections 11, 12).</summary>
public sealed record FixtureHit(int Gen, int Tri, Vector3 Bary, float Sign);

/// <summary>A {gen, vertex} reference to a recorded generation's mesh.</summary>
public readonly record struct FixtureVertexRef(int Gen, int Vertex);

/// <summary>
/// One line of hands.jsonl (section 11). The top level is typed; each section is a FixtureJson read by
/// the format's conventions, and is null when the writer's code did not reach that step this frame.
/// Hold, Zone and ZoneKind are the writer's ids, whose JSON type the format doesn't state: kept as text.
/// </summary>
public sealed record FixtureHand(int Line, int Frame, int Side, string Hold, string Zone, string? ZoneName,
    string ZoneKind, string Target, int TargetGen, FixtureJson Root, FixtureJson? Start, FixtureJson? Aim,
    FixtureJson? Seat, FixtureJson? Collar, FixtureJson? Swing, IReadOnlyList<FixtureJson> Rounds,
    FixtureJson? Written, FixtureJson? End, FixtureJson? Skinned);

/// <summary>One entry of a body's bones.list (section 4).</summary>
public sealed record FixtureBone(string Name, int Parent, int Skeleton, int SkeletonIndex, FixtureTransform? Local,
    FixtureTransform? Bind, string? BindFrom, string? ParentName);

/// <summary>A body's record layout, in floats except Bytes (section 6).</summary>
public readonly record struct FixtureLayout(int Floats, int Bytes, int RootOffset, int BonesOffset, int DeltaOffset,
    int ChecksumOffset, int ChecksumCount);

/// <summary>A skin slot (section 4.1). Bone -1: not recorded, contributes nothing. A null Bind is identity.</summary>
public sealed record FixtureSlot(string Name, int Bone, FixtureTransform? Bind);

/// <summary>A capsule following a skin slot, ends in the bone's rest space, turned but not scaled (section 4.1).</summary>
public sealed record FixtureCapsule(int Slot, Vector3 A, Vector3 B, float Radius, Vector3? Fit);

/// <summary>
/// The checksum check (section 9): the worst distance between the writer's skinned checksum vertices
/// and this loader's skinning of them, with where it was. A vertex one side skinned and the other did
/// not counts as an infinite distance; one neither skinned is counted in Unskinned.
/// </summary>
public readonly record struct FixtureChecksum(int Records, int Vertices, int Unskinned, float Worst, int Gen,
    int Frame, int Record, int Index, int Vertex, Vector3 Expected, Vector3 Actual) {
    /// <summary>Section 9: "agree to about 1e-5 model units".</summary>
    public const float Tolerance = 1e-5f;
    public bool Passed => Vertices > 0 && Worst <= Tolerance;

    public override string ToString() => Vertices == 0
        ? $"no checksum compared ({Records} records with flag 11, {Unskinned} unskinned on both sides)"
        : $"{(Passed ? "passed" : "FAILED")}: worst {Worst:G4} model units at gen {Gen} frame {Frame} record {Record}, " +
          $"checksum {Index} = vertex {Vertex}: writer {Expected}, loader {Actual}; {Vertices} vertices over " +
          $"{Records} records, {Unskinned} unskinned on both sides";
}
