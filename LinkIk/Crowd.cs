namespace LinkIk;

/// <summary>
/// When to read once more what couldn't be read whole: a file can be locked or gone for a moment while its mod is updated,
/// and Penumbra can have no answer yet. Three times, ten seconds apart.
/// </summary>
struct Retry() {
    const long AgainMs = 10_000;
    int left = 3;
    long at = long.MaxValue;

    public readonly bool Waits => at != long.MaxValue;
    public readonly bool Due(long now) => now >= at && left > 0;
    public void Failed(long now) => at = Math.Min(at, now + AgainMs);
    public void Later(long now) => at = now + AgainMs;
    public void Now() => at = 0;
    /// <summary>Now, though it was tried often enough.</summary>
    public void Anew() => (at, left) = (0, Math.Max(left, 1));
    public void Started() => (at, left) = (long.MaxValue, left - 1);
}

/// <summary>Somebody LiveCrowd was told about.</summary>
public abstract class CrowdPerson {
    /// <summary>
    /// What is worn now, measured, and what was worn before until that is there. Null: nothing yet. People who wear the same have
    /// the same one.
    /// </summary>
    public BodyMeasures? Measures { get; internal set; }
    /// <summary>Why the last read of what is worn now threw, null when it didn't. What it could only partly do is in Measures.Problems.</summary>
    public string? Failure { get; internal set; }

    internal uint Who;
    /// <summary>The draw object, compared and never followed.</summary>
    internal nint Drawn;
    internal long SeenAt, LookAt;
    /// <summary>What it wears since when, null before the first look, and what was read of that.</summary>
    internal Worn? Worn;
    internal long Since;
    internal Reading? Reading;
}

/// <summary>What a reading depends on: CharacterCapture.Signature and the race file.</summary>
readonly record struct Worn(ulong Signature, string? RaceFile);

/// <summary>What was read of something worn, kept for whoever wears it.</summary>
sealed class Reading {
    public BodyMeasures? Measures;
    public string? Failure;
    public Retry Retry = new();
    public long UsedAt;
    /// <summary>Measures are of other bones than the game has now.</summary>
    public bool Misfit;
}

/// <summary>What a crowd needs of the game, all on its thread, about people that exist this frame.</summary>
interface ICrowdGame {
    uint Person(nint character);
    /// <summary>The draw object, 0 for none.</summary>
    nint Drawn(nint character);
    /// <summary>0 while it isn't drawn, all of it.</summary>
    ulong Signature(nint character);
    string? RaceFile(nint character);
    /// <summary>answered: Penumbra said what the files stand for, or isn't there.</summary>
    CharacterInput? Copy(nint character, out bool answered);
}

/// <summary>
/// LiveCrowd without the game: who is there, whom to look at, whom to read, and what stays known. One look or one copy a call,
/// one reading at a time, results by what is worn.
/// </summary>
sealed class Crowd<TPerson>(ICrowdGame game, Func<CharacterInput, BodyMeasures> measure, Action release, int most) : IDisposable where TPerson : CrowdPerson, new() {
    /// <summary>
    /// SettleMs: what is worn must stay the same that long before it is read, as a redraw loads its models one by one. GoneMs:
    /// somebody not named for that long is forgotten, not what they wore.
    /// </summary>
    internal const long CheckMs = 500, SettleMs = 100, GoneMs = 2000;
    /// <summary>The number that NPCs and copies of players share.</summary>
    const uint Nobody = 0xE0000000;

    readonly Dictionary<nint, TPerson> people = [];
    readonly Dictionary<Worn, Reading> known = new(most);
    readonly Measurer measurer = new(measure, release);
    // What is being read, and whether Penumbra had an answer for it.
    Worn reading;
    bool answered, outdated;

    public int Known => known.Count;
    /// <summary>Somebody is being read, or was and Update hasn't taken it yet.</summary>
    public bool Reading => measurer.Busy;
    /// <summary>Nothing is being read just now, for tests to wait for.</summary>
    public bool Finished => measurer.Finished;
    /// <summary>Milliseconds of the last reading.</summary>
    public double ReadMs { get; private set; }

    public TPerson? Find(nint character) => people.GetValueOrDefault(character);

    public void Update(ReadOnlySpan<nint> characters, long now) {
        if (measurer.Take(out var result)) Finish(result, now);
        // Whoever comes first and has something to read, else whoever wasn't looked at for longest.
        TPerson? read = null, look = null;
        nint readAt = 0, lookAt = 0;
        bool busy = measurer.Busy;
        foreach (nint character in characters) {
            if (character == 0) continue;
            var person = Meet(character, now);
            if (!busy && read == null && Wants(person, now)) (read, readAt) = (person, character);
            if (person.LookAt <= now && (look == null || person.LookAt < look.LookAt)) (look, lookAt) = (person, character);
        }
        foreach (var (character, person) in people)
            if (now - person.SeenAt > GoneMs) people.Remove(character);
        if (read != null) Read(read, readAt, now);
        else if (look != null) Look(look, lookAt, game.Signature(lookAt), now);
    }

    /// <summary>The bones that were read aren't the ones it has, under the same file names: a skeleton mod was updated.</summary>
    public void Misfit(TPerson person) {
        if (person.Reading is { } reading && reading.Measures == person.Measures && !reading.Retry.Waits) {
            reading.Misfit = true;
            reading.Retry.Now();
        }
    }

    /// <summary>Reads what somebody wears again, though it is known. Until then the old measures stay.</summary>
    public void ReadAgain(nint character) {
        if (Find(character) is not { Worn: { } worn } person) return;
        known.Remove(worn);
        outdated |= measurer.Busy && reading == worn;
        (person.Worn, person.Reading, person.LookAt) = (null, null, 0);
    }

    public void Dispose() {
        measurer.Dispose();
        people.Clear();
        known.Clear();
    }

    TPerson Meet(nint character, long now) {
        uint who = game.Person(character);
        nint drawn = game.Drawn(character);
        var person = people.GetValueOrDefault(character);
        // Somebody else at the same address starts over. A redraw is looked at right away.
        if (person == null || person.Who != who || who == Nobody && person.Drawn != drawn) people[character] = person = new() { Who = who };
        else if (person.Drawn != drawn) person.LookAt = 0;
        (person.Drawn, person.SeenAt) = (drawn, now);
        return person;
    }

    static bool Wants(TPerson person, long now) => person.Worn != null && person.Drawn != 0 &&
        (person.Reading is { } known ? known.Retry.Due(now) : now - person.Since >= SettleMs);

    void Look(TPerson person, nint character, ulong signature, long now) {
        person.LookAt = now + CheckMs;
        if (person.Reading != null) person.Reading.UsedAt = now;
        if (signature == 0 || person.Worn?.Signature == signature) return;
        var worn = new Worn(signature, game.RaceFile(character));
        (person.Worn, person.Since) = (worn, now);
        Give(person, known.GetValueOrDefault(worn), now);
    }

    void Read(TPerson person, nint character, long now) {
        ulong signature = game.Signature(character);
        if (signature != person.Worn!.Value.Signature || game.Copy(character, out answered) is not { } input) {
            // Changed since, or on its way out.
            person.Since = now;
            person.Reading?.Retry.Later(now);
            Look(person, character, signature, now);
            return;
        }
        person.Worn = reading = new(signature, input.RaceFile);
        person.Reading?.Retry.Started();
        measurer.Start(input);
    }

    // It belongs to what was worn when it was copied, whoever wears that now.
    void Finish(Measured result, long now) {
        ReadMs = result.Ms;
        bool drop = outdated;
        outdated = false;
        if (drop) return;
        if (!known.TryGetValue(reading, out var kept)) {
            if (known.Count >= most) known.Remove(known.MinBy(k => k.Value.UsedAt).Key);
            known[reading] = kept = new();
        }
        bool whole = answered && result.Measures is { Whole: true };
        // Another try that did no better: users of the old one needn't start over.
        if (result.Measures != null && (whole || kept.Misfit || kept.Measures == null || result.Measures.Problems.Length < kept.Measures.Problems.Length))
            (kept.Measures, kept.Misfit) = (result.Measures, false);
        kept.Failure = result.Failure;
        if (!whole) kept.Retry.Failed(now);
        kept.UsedAt = now;
        foreach (var (_, person) in people)
            if (person.Worn == reading) Give(person, kept, now);
    }

    static void Give(TPerson person, Reading? kept, long now) {
        (person.Reading, person.Failure) = (kept, kept?.Failure);
        if (kept == null) return;
        kept.UsedAt = now;
        if (kept.Measures != null) person.Measures = kept.Measures;
    }
}

readonly record struct Measured(BodyMeasures? Measures, string? Failure, double Ms);

/// <summary>
/// One thread below normal priority that measures one person at a time. Left without work it lets go of its buffers and ends,
/// and the next person starts another.
/// </summary>
sealed class Measurer(Func<CharacterInput, BodyMeasures> measure, Action release) : IDisposable {
    const int WaitMs = 2000;

    readonly object gate = new();
    CharacterInput? next;
    Measured? done;
    bool running, disposed;

    /// <summary>From Start until its result is taken.</summary>
    public bool Busy { get; private set; }

    public bool Finished { get { lock (gate) return !Busy || done != null; } }

    public void Start(CharacterInput input) {
        lock (gate) {
            if (Busy || disposed) return;
            (next, Busy) = (input, true);
            if (running) Monitor.Pulse(gate);
            else {
                running = true;
                new Thread(Run) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "LinkIk crowd" }.Start();
            }
        }
    }

    public bool Take(out Measured result) {
        result = default;
        if (!Busy) return false;
        lock (gate) {
            if (done is not { } finished) return false;
            (result, done, Busy) = (finished, null, false);
            return true;
        }
    }

    public void Dispose() {
        lock (gate) {
            disposed = true;
            Monitor.Pulse(gate);
        }
    }

    void Run() {
        while (Next() is { } input) {
            long start = System.Diagnostics.Stopwatch.GetTimestamp();
            Measured result;
            try { result = new(measure(input), null, 0); }
            catch (Exception e) { result = new(null, e.Message, 0); }
            lock (gate) done = result with { Ms = System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds };
        }
        release();
    }

    CharacterInput? Next() {
        lock (gate) {
            while (next == null && !disposed)
                if (!Monitor.Wait(gate, WaitMs) && next == null) break;
            var input = disposed ? null : next;
            next = null;
            if (input == null) running = false;
            return input;
        }
    }
}
