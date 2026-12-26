using System.Diagnostics;

namespace Ape.Game;

/// <summary>Milliseconds the last of each took. Copy and Pose are on the frame thread, Read and Surface beside it.</summary>
public readonly record struct LiveTimes(double Copy, double Pose, double Read, double Surface);

/// <summary>
/// One character's body, kept up to date: read in the background, and again when its clothes, race or skeletons
/// change. The old body stays until the new one is there. Frame thread only.
/// </summary>
public sealed class LiveBody(CharacterCapture capture) {
    /// <summary>SettleMs keeps an address that changes every frame from starting a read each time.</summary>
    const long CheckMs = 500, SettleMs = 100;

    sealed record Result(CharacterBody? Body, SurfaceMesh? Surface, string? Failure, double Read, double Took);

    nint followed, drawn;
    uint person;
    long checkAt;
    // The signature last read, or being read, and the one Body was read for.
    ulong signature, installed;
    // When to read once more though the signature is the same.
    Retry retry = new();
    // Penumbra said what the files of the last copy stand for, or isn't there to ask.
    bool answered, outdated;
    Task<Result>? reading;

    public CharacterBody? Body { get; private set; }
    /// <summary>Body's surface. The two change together.</summary>
    public SurfaceMesh? Surface { get; private set; }
    public LivePose Pose { get; } = new();
    public bool Reading => reading != null;
    /// <summary>Why the last read threw, null when it didn't. What a read could only partly do is in Body.Problems.</summary>
    public string? Failure { get; private set; }
    public LiveTimes Times { get; private set; }

    /// <summary>
    /// Call each frame with the character's address of that frame, 0 for nobody. True when Body, Surface and Pose are
    /// good to use this frame. Another address, or somebody else at the same one, starts over.
    /// </summary>
    public bool Update(nint character) {
        uint who = CharacterCapture.Person(character);
        nint draw = CharacterCapture.DrawObject(character);
        if (character != followed || who != person || who == 0xE0000000 && draw != drawn) {
            // A read still running finishes unseen.
            (followed, person, checkAt, reading) = (character, who, Environment.TickCount64 + SettleMs, null);
            (signature, installed, retry) = (0, 0, new());
            (Body, Surface, Failure, Times) = (null, null, null, default);
        }
        else if (draw != drawn && reading != null) {
            // A replacement can wear the same files. The old worker's answer still belongs to the old draw.
            outdated = true;
        }
        drawn = draw;
        if (character == 0) return false;
        if (reading is { IsCompleted: true }) Finish(reading.Result);
        if (reading == null && Environment.TickCount64 >= checkAt) Check();
        if (Body == null) return false;
        long start = Stopwatch.GetTimestamp();
        bool good = capture.Pose(character, Body, Pose);
        Times = Times with { Pose = Stopwatch.GetElapsedTime(start).TotalMilliseconds };
        // Other bones under the same file names, as after an update of a skeleton mod.
        if (reading == null && !retry.Waits && Pose.Misfit(Body.Bones)) retry.Now();
        return good;
    }

    /// <summary>
    /// Reads the body again, for what Update can't notice: a model file overwritten in place, or a mod switched on that
    /// changes only the race file. The old body stays until then.
    /// </summary>
    public void ReadAgain() {
        capture.Forget();
        (checkAt, installed) = (0, 0);
        outdated = reading != null;
        retry.Anew();
    }

    void Check() {
        long now = Environment.TickCount64;
        checkAt = now + CheckMs;
        ulong found = capture.Signature(followed);
        if (found == 0) return;
        bool changed = found != signature;
        if (!changed && !retry.Due(now)) return;
        long start = Stopwatch.GetTimestamp();
        if (capture.Copy(followed, out answered) is not { } input) return;
        Times = Times with { Copy = Stopwatch.GetElapsedTime(start).TotalMilliseconds };
        if (changed) retry = new();
        else retry.Started();
        signature = found;
        outdated = false;
        reading = Task.Run(() => Read(input));
    }

    void Finish(Result result) {
        reading = null;
        // The character changed meanwhile, as when a redraw loads its models one by one: this is no body of its.
        if (outdated || capture.Signature(followed) != signature) {
            (signature, checkAt) = (0, 0);
            return;
        }
        Failure = result.Failure;
        bool whole = answered && result.Body is { Whole: true };
        if (!whole) retry.Failed(Environment.TickCount64);
        if (result.Body == null) return;
        // Another try that did no better: users of the old body needn't start over.
        if (!whole && Body != null && installed == signature && !Pose.Misfit(Body.Bones) && result.Body.Problems.Length >= Body.Problems.Length) return;
        (Body, Surface, installed) = (result.Body, result.Surface, signature);
        Times = Times with { Read = result.Read, Surface = result.Took };
    }

    Result Read(CharacterInput input) {
        try {
            long start = Stopwatch.GetTimestamp();
            var body = capture.Reader.Read(input);
            double read = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            start = Stopwatch.GetTimestamp();
            var surface = body.Surface();
            return new(body, surface, null, read, Stopwatch.GetElapsedTime(start).TotalMilliseconds);
        } catch (Exception e) {
            return new(null, null, e.Message, 0, 0);
        }
    }
}
