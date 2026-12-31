namespace Ape;

/// <summary>
/// When to read once more what couldn't be read whole: a file can be locked or gone for a moment while its mod is updated,
/// and Penumbra can have no answer yet. Three times, ten seconds apart.
/// </summary>
struct Retry() {
    const long AgainMs = 10_000;
    int left = 3;
    long at = long.MaxValue;

    /// <summary>One now, and the three after it.</summary>
    public static Retry First => new() { at = 0, left = 4 };

    public readonly bool Waits => at != long.MaxValue;
    public readonly bool Over => left <= 0;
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
    /// <summary>Why the last read failed or its map doesn't fit this draw. Partial results are in Measures.Problems.</summary>
    public string? Failure {
        get => WrongMap ? "The outfit's bone map doesn't fit this draw." : field;
        internal set => field = value;
    }
    /// <summary>
    /// The surface for PosedHits, of the same body as Measures: its bones are theirs. Only while somebody asks for it
    /// (LiveCrowd.WantHits). Null: not there yet, or there is none, as on Lalafell and children. Any thread can read it.
    /// </summary>
    public HitSurface? Hits => Hittable is { } made && made.Of == Measures ? made.Surface : null;
    /// <summary>Why the last try to make that surface threw, null when it didn't. The measures are good all the same.</summary>
    public string? HitsFailure => Reading?.HitsFailure;

    /// <summary>It stays with the old measures as long as they do.</summary>
    internal Hittable? Hittable;
    /// <summary>Till then the surface is asked for.</summary>
    internal long HitsUntil;
    internal uint Who;
    /// <summary>The draw object, compared and never followed.</summary>
    internal nint Drawn;
    /// <summary>Not looked at since its draw object changed.</summary>
    internal bool Redrawn;
    internal long SeenAt, LookAt;
    /// <summary>What it wears since when, null before the first look, and what was read of that.</summary>
    internal Worn? Worn;
    internal OutfitVersion Version;
    /// <summary>The map of Measures, even while a replacement is being read.</summary>
    internal OutfitMap? Map;
    internal bool WrongMap;
    internal long Since;
    internal Reading? Reading;

    internal virtual void PreparePose(BodyMeasures measures, OutfitMap map) { }
}

/// <summary>The capture and race file, or the resolved content published by the outfit owner.</summary>
readonly record struct Worn(ulong Signature, string? RaceFile, ulong PendingDraw = 0);

/// <summary>A surface and the measures it was made for. Without Surface: there is none for them.</summary>
sealed record Hittable(BodyMeasures Of, HitSurface? Surface);

/// <summary>What was read of something worn, kept for whoever wears it.</summary>
sealed class Reading {
    /// <summary>
    /// The surface of the same body, null while nobody asks. All its own: a reading for it alone touches nothing the measures go
    /// by, or a file changed meanwhile would never be noticed.
    /// </summary>
    public Hittable? Hits;
    public string? HitsFailure;
    public Retry HitsRetry = Retry.First;
    public long HitsUntil;

    public BodyMeasures? Measures;
    public OutfitMap? Map;
    public string? Failure;
    public Retry Retry = new();
    public long UsedAt;
    /// <summary>Measures are of other bones or files than there are now.</summary>
    public bool Stale;
    /// <summary>The last reading was whole, and Penumbra had an answer.</summary>
    public bool Sure;
    /// <summary>The files on disk it was read from, their stamp then, and whether to look if it is still the same.</summary>
    public string[] Files = [];
    public int Stamp;
    public bool Doubted;

    public void ExpireHits(long now) {
        if (Hits?.Surface != null && now >= HitsUntil) (Hits, HitsRetry) = (null, Retry.First);
    }

    /// <summary>
    /// Somebody put it on or was redrawn in it, which is when files changed in place show. Bones that don't fit can be tried
    /// again too: only then, as two people drawn before and after such a change would else have it read in turns for good.
    /// </summary>
    public void Doubt() {
        Doubted = Files.Length > 0;
        if (Sure) {
            // One that waits for its turn, as somebody else is being read, isn't dropped: nothing else would end Stale.
            bool due = Stale && Retry.Waits;
            Retry = new();
            if (due) Retry.Now();
        }
        if (Hits == null) HitsRetry = Retry.First;
    }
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
/// one reading at a time, results by what is worn. Hits reads somebody whose surface is asked for, with true for that alone.
/// </summary>
sealed class Crowd<TPerson>(ICrowdGame game, Func<CharacterInput, BodyMeasures> measure, Action release, int most,
    Func<CharacterInput, bool, HitReading>? hits = null, IOutfitSource? source = null) : IDisposable where TPerson : CrowdPerson, new() {
    /// <summary>
    /// SettleMs: what is worn must stay the same that long before it is read, as a redraw loads its models one by one. GoneMs:
    /// somebody not named for that long is forgotten, not what they wore. HitsMs: a surface stays that long after it was last asked for.
    /// </summary>
    internal const long CheckMs = 500, SettleMs = 100, GoneMs = 2000, HitsMs = 10_000;
    /// <summary>The number that NPCs and copies of players share.</summary>
    const uint Nobody = 0xE0000000;

    readonly Dictionary<nint, TPerson> people = [];
    readonly Dictionary<Worn, Reading> known = new(most);
    readonly Measurer measurer = new(measure, release, hits);
    // What is being read, and whether Penumbra had an answer for it.
    Worn reading;
    bool answered, outdated, disposed;
    nint readingAt;
    ulong readingDraw;
    TPerson? owner;

    public int Known => known.Count;
    /// <summary>Somebody is being read, or was and Update hasn't taken it yet.</summary>
    public bool Reading => measurer.Busy;
    /// <summary>Nothing is being read just now, for tests to wait for.</summary>
    public bool Finished => measurer.Finished;
    /// <summary>Milliseconds of the last reading.</summary>
    public double ReadMs { get; private set; }

    public TPerson? Find(nint character) => people.GetValueOrDefault(character);

    public void Update(ReadOnlySpan<nint> characters, long now) {
        if (disposed) return;
        // See replacements before collecting the worker's answer, including a redraw on its last frame.
        if (source != null) {
            foreach (nint character in characters) {
                if (character == 0) continue;
                var person = Meet(character, now);
                var current = person.Drawn == 0 ? default : source.Current(character);
                Observe(person, current, now);
            }
            if (owner != null && (!characters.Contains(readingAt) || Find(readingAt) != owner ||
                owner.Version.Draw != readingDraw || owner.Worn != reading))
                outdated = true;
        }
        if (measurer.Take(out var result)) {
            Finish(result, now);
            owner = null;
        }
        // Whoever comes first and has something to read, then a surface alone, else whoever wasn't looked at for longest.
        TPerson? read = null, hit = null, look = null;
        nint readAt = 0, hitAt = 0, lookAt = 0;
        bool busy = measurer.Busy;
        foreach (nint character in characters) {
            if (character == 0) continue;
            var person = source == null ? Meet(character, now) : people[character];
            if (!busy && read == null && Wants(person, now)) {
                if (source == null) (read, readAt) = (person, character);
                else busy = Acquire(person, character, now, false);
            }
            if (!busy && hit == null && WantsHits(person, now)) (hit, hitAt) = (person, character);
            if (source == null && person.LookAt <= now && (look == null || person.LookAt < look.LookAt)) (look, lookAt) = (person, character);
        }
        foreach (var (character, person) in people)
            if (now - person.SeenAt > GoneMs) people.Remove(character);
            else {
                HandHits(person, now);
                // A reading still in use can have left the cache.
                person.Reading?.ExpireHits(now);
            }
        foreach (var (_, kept) in known) kept.ExpireHits(now);
        if (source != null) {
            if (!busy && hit != null)
                foreach (nint character in characters)
                    if (character != 0 && WantsHits(people[character], now) && Acquire(people[character], character, now, true)) break;
        }
        else if (read != null) Read(read, readAt, now);
        else if (hit != null) ReadHits(hit, hitAt, now);
        else if (look != null) Look(look, lookAt, game.Signature(lookAt), now);
    }

    /// <summary>The bones that were read aren't the ones it has, under the same file names: a skeleton mod was updated.</summary>
    public void Misfit(TPerson person) {
        // A bad fit belongs to this draw. Other people can still use the same reading.
        if (source != null) {
            person.WrongMap = true;
            return;
        }
        // After a redraw a skeleton can still be missing: only what was looked at since counts. Given up, it isn't Stale either, as
        // no reading would come to end that.
        if (!person.Redrawn && person.Reading is { } reading && reading.Measures == person.Measures && reading.Retry is { Waits: false, Over: false }) {
            reading.Stale = true;
            reading.Retry.Now();
        }
    }

    /// <summary>Somebody's surface is of use now, and for HitsMs from now on. Nobody Update doesn't know yet.</summary>
    public void WantHits(nint character, long now) {
        if (Find(character) is not { } person) return;
        person.HitsUntil = now + HitsMs;
        HandHits(person, now);
    }

    /// <summary>Reads what somebody wears again, though it is known. Until then the old measures stay.</summary>
    public void ReadAgain(nint character) {
        if (Find(character) is not { Worn: { } worn } person) return;
        known.Remove(worn);
        outdated |= measurer.Busy && reading == worn;
        (person.Worn, person.Reading, person.LookAt) = (null, null, 0);
    }

    public void Dispose() {
        disposed = true;
        owner = null;
        measurer.Dispose();
        people.Clear();
        known.Clear();
    }

    TPerson Meet(nint character, long now) {
        uint who = game.Person(character);
        nint drawn = game.Drawn(character);
        var person = people.GetValueOrDefault(character);
        // Somebody else at the same address starts over. A redraw is looked at right away.
        if (person == null || person.Who != who || who == Nobody && person.Drawn != drawn)
            people[character] = person = new() { Who = who };
        else if (source != null && person.Drawn != drawn)
            people[character] = person = new() { Who = who, HitsUntil = person.HitsUntil };
        else if (person.Drawn != drawn) (person.LookAt, person.Redrawn) = (0, true);
        (person.Drawn, person.SeenAt) = (drawn, now);
        return person;
    }

    static bool Wants(TPerson person, long now) => person.Worn != null && person.Drawn != 0 &&
        (person.Reading is { } known ? known.Doubted || known.Retry.Due(now) : now - person.Since >= SettleMs);

    // Of somebody measured. Whoever isn't yet gets both in one reading.
    static bool WantsHits(TPerson person, long now) => now < person.HitsUntil && person is { Drawn: not 0, Redrawn: false, Worn: not null, Reading: { Measures: { } measures, Stale: false, Doubted: false } known } &&
        known.HitsRetry.Due(now) && !HitSurface.Never(measures.Race);

    static void HandHits(TPerson person, long now) {
        if (now >= person.HitsUntil) person.Hittable = null;
        else if (person.Reading is { Measures: not null } kept) {
            kept.HitsUntil = Math.Max(kept.HitsUntil, person.HitsUntil);
            if (kept.Measures == person.Measures) person.Hittable = kept.Hits;
        }
    }

    void Observe(TPerson person, OutfitVersion version, long now) {
        Worn? worn = version.Draw == 0 ? null : version.Content == 0
            ? new Worn(version.Files, null, version.Draw) : new Worn(version.Content, null);
        if (person.Version == version && person.Worn == worn) {
            if (person.Reading != null) person.Reading.UsedAt = now;
            return;
        }
        // A new draw can use known clothes immediately. Only the same draw can keep its old measures meanwhile.
        if (person.Version.Draw != version.Draw)
            (person.Measures, person.Map, person.Hittable, person.WrongMap) = (null, null, null, false);
        // Resolving an already settled request doesn't start the wait again.
        if (person.Worn == null || person.Version.Content != 0 || person.Version.Draw != version.Draw || person.Version.Files != version.Files)
            person.Since = now;
        (person.Version, person.Worn) = (version, worn);
        Give(person, worn is { } key ? known.GetValueOrDefault(key) : null, now);
    }

    // Pending costs no retry and leaves the worker free for the next person in order.
    bool Acquire(TPerson person, nint character, long now, bool alone) {
        var worn = person.Worn!.Value;
        bool skin = alone || WantsSurface(worn, now);
        var answer = source!.Acquire(character, skin);
        person.Failure = person.Reading?.Failure;
        if (answer.State == OutfitState.Pending) return false;
        if (answer.Version != person.Version) {
            person.Failure = "The outfit answer doesn't match the current version.";
            return false;
        }
        reading = worn;
        answered = true;
        if (alone) person.Reading!.HitsRetry.Started();
        else person.Reading?.Retry.Started();
        var what = alone ? Make.Hits : skin ? Make.Both : Make.Measures;
        if (answer.State == OutfitState.Failed) {
            Finish(new(what, [], 0, 0, null, default, answer.Failure, 0), now);
            return false;
        }
        (owner, readingAt, readingDraw) = (person, character, person.Version.Draw);
        measurer.Start(new(null, [], 0, what, answer));
        return true;
    }

    bool WantsSurface(Worn worn, long now) {
        foreach (var (_, other) in people)
            if (other.Worn == worn && now < other.HitsUntil) return true;
        return false;
    }

    void Look(TPerson person, nint character, ulong signature, long now) {
        person.LookAt = now + CheckMs;
        if (person.Reading != null) person.Reading.UsedAt = now;
        if (signature == 0 || person.Worn?.Signature == signature && !person.Redrawn) return;
        person.Redrawn = false;
        var worn = new Worn(signature, game.RaceFile(character));
        if (person.Worn != worn) {
            (person.Worn, person.Since) = (worn, now);
            Give(person, known.GetValueOrDefault(worn), now);
        }
        person.Reading?.Doubt();
    }

    void Read(TPerson person, nint character, long now) {
        if (person.Reading is { Doubted: true } doubted) {
            doubted.Doubted = false;
            reading = person.Worn!.Value;
            measurer.Start(new(null, doubted.Files, doubted.Stamp, Make.Check));
            return;
        }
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
        measurer.Start(new(input, Measurer.OnDisk(input), 0, hits != null && WantsSurface(reading, now) ? Make.Both : Make.Measures));
    }

    // The surface alone, of the same files as the measures: by their stamp then, and the race file they went by.
    void ReadHits(TPerson person, nint character, long now) {
        var (worn, kept) = (person.Worn!.Value, person.Reading!);
        ulong signature = game.Signature(character);
        if (signature != worn.Signature || game.Copy(character, out answered) is not { } input) {
            if (signature == worn.Signature || signature == 0) kept.HitsRetry.Later(now);
            Look(person, character, signature, now);
            return;
        }
        reading = worn;
        kept.HitsRetry.Started();
        measurer.Start(new(input with { RaceFile = worn.RaceFile }, kept.Files, kept.Stamp, Make.Hits));
    }

    // ReadAgain removes the cache entry so the next look will take a fresh copy. Somebody else can still
    // wear the old one and ask for its surface, even if the person asking for the refresh has gone away.
    Reading? StillWorn() {
        if (known.TryGetValue(reading, out var kept)) return kept;
        foreach (var (_, person) in people)
            if (person.Worn == reading && person.Reading != null) return person.Reading;
        return null;
    }

    // It belongs to what was worn when it was copied, whoever wears that now.
    void Finish(Measured result, long now) {
        bool drop = outdated;
        outdated = false;
        if (drop) {
            if (StillWorn() is { } cancelled) {
                if (result.What == Make.Hits) cancelled.HitsRetry.Anew();
                else if (result.What == Make.Check) cancelled.Doubted = true;
                else cancelled.Retry.Anew();
            }
            return;
        }
        if (result.What == Make.Check) {
            if (result.Stamp != result.Before && StillWorn() is { } changed) Renew(changed);
            return;
        }
        ReadMs = result.Ms;
        if (result.What == Make.Hits) {
            if (StillWorn() is not { } measured) return;
            // It is of other files than the measures.
            if (result.Stamp != result.Before) Renew(measured);
            else KeepHits(measured, result, now);
            return;
        }
        if (!known.TryGetValue(reading, out var kept)) {
            if (known.Count >= most) known.Remove(known.MinBy(k => k.Value.UsedAt).Key);
            known[reading] = kept = new();
        }
        bool whole = answered && result.Measures is { Whole: true };
        // Another try that did no better: users of the old one needn't start over.
        if (result.Measures != null && (whole || kept.Stale || kept.Measures == null || result.Measures.Problems.Length < kept.Measures.Problems.Length)) {
            (kept.Measures, kept.Map, kept.Stale) = (result.Measures, result.Hits.Map, false);
            // The old one's surface goes with the old one.
            (kept.Hits, kept.HitsFailure, kept.HitsRetry) = (null, null, Retry.First);
        }
        // Also when the old measures stay: it was a try for the surface as well, and may be the first to have one.
        if (result.What == Make.Both && kept.Measures != null) {
            kept.HitsRetry.Started();
            KeepHits(kept, result, now);
        }
        (kept.Failure, kept.Sure, kept.Files, kept.Stamp) = (result.Failure, whole, result.Files, result.Stamp);
        if (!whole) kept.Retry.Failed(now);
        kept.UsedAt = now;
        foreach (var (_, person) in people)
            if (person.Worn == reading) Give(person, kept, now);
    }

    // Other files under the same names: from the start, and the old measures stay until then.
    static void Renew(Reading kept) {
        (kept.Stale, kept.Retry) = (true, new());
        kept.Retry.Now();
    }

    // One of a body not read whole will do until another try has a better one.
    void KeepHits(Reading kept, in Measured result, long now) {
        var made = result.Hits;
        kept.HitsFailure = made.Failure ?? result.Failure;
        // Somebody in the same clothes can have another skeleton, from before a mod of it was updated.
        bool fits = kept.HitsFailure == null && made.Bones.AsSpan().SequenceEqual(kept.Measures!.Bones), whole = fits && answered && made.Whole;
        if (whole || fits && kept.Hits == null) kept.Hits = new(kept.Measures!, made.Surface);
        if (whole) kept.HitsRetry = new();
        else kept.HitsRetry.Failed(now);
    }

    static void Give(TPerson person, Reading? kept, long now) {
        (person.Reading, person.Failure) = (kept, kept?.Failure);
        if (kept == null) return;
        kept.UsedAt = now;
        if (kept.Measures != null) {
            (person.Measures, person.Map, person.WrongMap) = (kept.Measures, kept.Map, false);
            if (kept.Map != null) person.PreparePose(kept.Measures, kept.Map);
        }
        HandHits(person, now);
    }
}

enum Make : byte { Measures, Both, Hits, Check }

/// <summary>
/// A copy or a prepared outfit to measure. Check only looks at the files' stamp.
/// </summary>
readonly record struct Job(CharacterInput? Input, string[] Files, int Stamp, Make What = Make.Measures, OutfitAnswer Prepared = default);

/// <summary>
/// A reading of somebody whose surface is asked for: BodyReader.MeasureHits. Bones are the body's. Surface is null with a Failure,
/// and where there is none to be had.
/// </summary>
readonly record struct HitReading(BodyMeasures? Measures, HitSurface? Surface, Bone[] Bones, bool Whole, string? Failure, OutfitMap? Map = null);

/// <summary>The answer never keeps the input, the binding or the reader alive.</summary>
readonly record struct Measured(Make What, string[] Files, int Before, int Stamp, BodyMeasures? Measures, HitReading Hits, string? Failure, double Ms);

/// <summary>
/// One thread below normal priority that measures one person at a time. Left without work it lets go of its buffers and ends,
/// and the next person starts another.
/// </summary>
sealed class Measurer(Func<CharacterInput, BodyMeasures> measure, Action release, Func<CharacterInput, bool, HitReading>? hits = null) : IDisposable {
    const int WaitMs = 2000;

    readonly object gate = new();
    Job? next;
    Measured? done;
    bool running, disposed;

    /// <summary>From Start until its result is taken.</summary>
    public bool Busy { get; private set; }

    public bool Finished { get { lock (gate) return !Busy || done != null; } }

    /// <summary>The files on disk a reading depends on. The game's own don't change.</summary>
    public static string[] OnDisk(CharacterInput input) =>
        [.. input.Models.Where(m => !m.Hidden).Select(m => m.File).Append(input.RaceFile ?? "").Where(Path.IsPathRooted).Distinct()];

    public void Start(Job job) {
        lock (gate) {
            if (Busy || disposed) return;
            (next, Busy) = (job, true);
            if (running) Monitor.Pulse(gate);
            else {
                running = true;
                // Starting a thread waits until it runs, seconds below normal priority on a busy processor. The game mustn't.
                ThreadPool.UnsafeQueueUserWorkItem(static m =>
                    new Thread(m.Run) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "APE crowd" }.Start(), this, false);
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
            next = null;
            done = null;
            Busy = false;
            Monitor.Pulse(gate);
        }
    }

    void Run() {
        Scratch? buffers = null;
        while (Next() is { } job) {
            long start = System.Diagnostics.Stopwatch.GetTimestamp();
            var result = new Measured(job.What, job.Files, job.Stamp, 0, null, default, null, 0);
            try {
                if (job.Prepared.State == OutfitState.Ready) {
                    var made = job.Prepared.Read(job.What, buffers ??= new());
                    result = result with { Measures = made.Measures, Hits = made };
                }
                else {
                    result = result with { Stamp = Stamp(job.Files) };
                    if (job is { Input: { } one, What: Make.Measures }) result = result with { Measures = measure(one) };
                    else if (job.Input is { } input && (job.What == Make.Both || result.Stamp == job.Stamp)) {
                        var made = hits!(input, job.What == Make.Hits);
                        result = result with { Measures = made.Measures, Hits = made };
                    }
                }
            }
            catch (Exception e) { result = result with { Failure = e.Message }; }
            lock (gate)
                if (!disposed) done = result with { Ms = System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds };
        }
        release();
    }

    static int Stamp(string[] files) {
        var all = new HashCode();
        foreach (string file in files) {
            var info = new FileInfo(file);
            // One that isn't there has a stamp too: it may come.
            all.Add(info.Exists ? (info.Length, info.LastWriteTimeUtc.Ticks) : default);
        }
        return all.ToHashCode();
    }

    Job? Next() {
        lock (gate) {
            while (next == null && !disposed)
                if (!Monitor.Wait(gate, WaitMs) && next == null) break;
            var job = disposed ? null : next;
            next = null;
            if (job == null) running = false;
            return job;
        }
    }
}
