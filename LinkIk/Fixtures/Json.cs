using System.Numerics;
using System.Text.Json;

namespace LinkIk.Fixtures;

/// <summary>A fixture that cannot be read. The message names the file, the line, record or byte offset, and what was expected.</summary>
public sealed class FixtureException(string message) : Exception(message);

// One JSON value and where it came from, so that every error names the file, the line and the field.
internal readonly record struct Node(JsonElement E, string File, string Path) {
    public FixtureException Fail(string expected) {
        string found = E.ValueKind == JsonValueKind.Undefined ? "nothing" : string.Join(' ',
            E.GetRawText().Split((char[])[' ', '\r', '\n', '\t'], StringSplitOptions.RemoveEmptyEntries));
        if (found.Length > 80) found = found[..80] + "...";
        return new($"{File}: {(Path.Length > 0 ? Path : "(top)")}: expected {expected}, found {found}");
    }

    public bool IsNull => E.ValueKind is JsonValueKind.Null or JsonValueKind.Undefined;
    string Child(string name) => Path.Length == 0 ? name : Path + "." + name;

    public Node this[string name] {
        get {
            if (E.ValueKind != JsonValueKind.Object) throw Fail($"an object with field '{name}'");
            if (!E.TryGetProperty(name, out var value))
                throw new FixtureException($"{File}: {(Path.Length > 0 ? Path : "(top)")}: missing field '{name}'");
            return new(value, File, Child(name));
        }
    }

    /// <summary>Null when the field is missing or null.</summary>
    public Node? Opt(string name) {
        if (E.ValueKind != JsonValueKind.Object) throw Fail($"an object with field '{name}'");
        return E.TryGetProperty(name, out var value) && value.ValueKind != JsonValueKind.Null
            ? new(value, File, Child(name)) : null;
    }

    public bool Has(string name) => E.ValueKind == JsonValueKind.Object && E.TryGetProperty(name, out _);

    /// <summary>A dotted path; null when any step is missing or null.</summary>
    public Node? Find(string path) {
        Node? at = this;
        foreach (var name in path.Split('.')) {
            if (at is not { } n || n.E.ValueKind != JsonValueKind.Object) return null;
            at = n.Opt(name);
        }
        return at;
    }

    public int Int() => E.ValueKind == JsonValueKind.Number && E.TryGetInt32(out int v) ? v : throw Fail("an integer");
    public long Long() => E.ValueKind == JsonValueKind.Number && E.TryGetInt64(out long v) ? v : throw Fail("an integer");
    public bool Bool() => E.ValueKind switch {
        JsonValueKind.True => true, JsonValueKind.False => false, _ => throw Fail("true or false")
    };
    public string Str() => E.ValueKind == JsonValueKind.String ? E.GetString()! : throw Fail("a string");
    public string? StrOrNull() => IsNull ? null : Str();
    /// <summary>The value as text: a string's contents, else the raw JSON. For writer-defined ids of unstated type.</summary>
    public string Text() => E.ValueKind == JsonValueKind.String ? E.GetString()! : IsNull ? "" : E.GetRawText();

    // Section 2: a float that is not finite is written as null.
    public float Float() => IsNull ? float.NaN :
        E.ValueKind == JsonValueKind.Number && E.TryGetSingle(out float v) ? v : throw Fail("a number or null");
    public double Double() => IsNull ? double.NaN :
        E.ValueKind == JsonValueKind.Number && E.TryGetDouble(out double v) ? v : throw Fail("a number or null");

    public Node[] Items(int count = -1) {
        if (E.ValueKind != JsonValueKind.Array) throw Fail(count < 0 ? "an array" : $"an array of {count}");
        int length = E.GetArrayLength();
        if (count >= 0 && length != count) throw Fail($"an array of {count}");
        var items = new Node[length];
        int i = 0;
        foreach (var item in E.EnumerateArray()) items[i] = new(item, File, $"{Path}[{i++}]");
        return items;
    }

    // The format doesn't say how a vector is spelled in JSON. Accept an array [x, y, z] and
    // an object {x, y, z}; a whole null is the format's "not finite" (section 2).
    float[] Components(int n) {
        var result = new float[n];
        if (IsNull) {
            Array.Fill(result, float.NaN);
            return result;
        }
        if (E.ValueKind == JsonValueKind.Array) {
            var items = Items(n);
            for (int i = 0; i < n; i++) result[i] = items[i].Float();
            return result;
        }
        if (E.ValueKind == JsonValueKind.Object) {
            for (int i = 0; i < n; i++) result[i] = this["xyzw"[i].ToString()].Float();
            return result;
        }
        throw Fail($"a vector of {n} numbers or null");
    }

    public Vector3 Vec3() {
        var c = Components(3);
        return new(c[0], c[1], c[2]);
    }

    public Vector2 Vec2() {
        var c = Components(2);
        return new(c[0], c[1]);
    }

    /// <summary>Stored x, y, z, w (section 2).</summary>
    public Quaternion Quat() {
        var c = Components(4);
        return new(c[0], c[1], c[2], c[3]);
    }

    public FixtureTransform? Transform() =>
        IsNull ? null : new FixtureTransform(this["t"].Vec3(), this["r"].Quat(), this["s"].Vec3());

    /// <summary>12 floats M11 M12 M13 M21 M22 M23 M31 M32 M33 M41 M42 M43 (section 2); null is all NaN.</summary>
    public Matrix4x4 Affine() {
        if (IsNull) return Fixture.NaNMatrix;
        var c = Items(12).Select(item => item.Float()).ToArray();
        return new(c[0], c[1], c[2], 0, c[3], c[4], c[5], 0, c[6], c[7], c[8], 0, c[9], c[10], c[11], 1);
    }
}

/// <summary>
/// A section of a hands.jsonl record, read by the format's conventions: a null float is NaN, a null
/// vector is all NaN. Names may be dotted paths ("asked.hit"). A missing field throws; a section the
/// writer left out (section 11) is null from Section.
/// </summary>
public sealed class FixtureJson {
    readonly Node node;
    internal FixtureJson(Node node) => this.node = node;

    public JsonElement Element => node.E;
    public bool Has(string path) => node.Find(path) is not null;
    public FixtureJson? Section(string path) => node.Find(path) is { } n ? new(n) : null;
    public IReadOnlyList<FixtureJson> Items(string path) =>
        node.Find(path) is { } n ? Array.ConvertAll(n.Items(), item => new FixtureJson(item)) : [];

    Node Get(string path) {
        var at = node;
        foreach (var name in path.Split('.')) {
            if (at.IsNull) return at;
            at = at[name];
        }
        return at;
    }

    public float Float(string path) => Get(path).Float();
    public int Int(string path) => Get(path).Int();
    public bool Bool(string path) => Get(path).Bool();
    public string? String(string path) => Get(path).StrOrNull();
    public Vector2 Vector2(string path) => Get(path).Vec2();
    public Vector3 Vector(string path) => Get(path).Vec3();
    public Quaternion Quaternion(string path) => Get(path).Quat();
    public FixtureTransform? Transform(string path) => Get(path).Transform();
    public Matrix4x4 Affine(string path) => Get(path).Affine();

    /// <summary>A {gen, tri, bary, sign} spot on a recorded mesh, or null.</summary>
    public FixtureHit? Hit(string path) {
        var n = Get(path);
        return n.IsNull ? null : new(n["gen"].Int(), n["tri"].Int(), n["bary"].Vec3(), n["sign"].Float());
    }

    /// <summary>A {gen, vertex} reference, or null.</summary>
    public FixtureVertexRef? Vertex(string path) {
        var n = Get(path);
        return n.IsNull ? null : new(n["gen"].Int(), n["vertex"].Int());
    }

    public override string ToString() => node.E.GetRawText();
}
