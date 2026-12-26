using System.Diagnostics;

namespace Ape.Game;

/// <summary>
/// Milliseconds on the frame thread: Update's last call without Penumbra's answers, those apart, and all Pose calls since that
/// one. Read is the last reading's, beside it.
/// </summary>
public readonly record struct CrowdTimes(double Update, double Penumbra, double Pose, double Read);

/// <summary>Somebody of a LiveCrowd. Measures can be handed to any thread, Pose is the frame thread's.</summary>
public sealed class LivePerson : CrowdPerson {
    public LivePose Pose { get; } = new();

    internal override void PreparePose(BodyMeasures measures, OutfitMap map) => Pose.Fit(measures.Bones, map.Indices);
}

/// <summary>
/// Many people's measures, kept up to date for one plugin: who came first is read first, one at a time, on one thread below
/// normal priority, and the body is let go of at once. What was measured is kept by what is worn, so somebody who changes back,
/// leaves and returns or wears the same as another costs nothing. For whole bodies there is LiveBody. Frame thread only.
/// </summary>
public sealed class LiveCrowd : IDisposable {
    /// <summary>What is worn that stays known, about 0.1 MB each: two for each of the 48 people it is made for.</summary>
    const int Most = 96;

    readonly CharacterCapture capture;
    readonly Crowd<LivePerson> crowd;
    readonly IOutfitSource? source;

    public LiveCrowd(CharacterCapture capture) : this(capture, null) { }

    /// <summary>With a source, use its resolved outfits for both measures and late hits. The source owns redraw and file revisions.</summary>
    public LiveCrowd(CharacterCapture capture, IOutfitSource? source) {
        this.capture = capture;
        this.source = source;
        crowd = new(new Seen(capture), capture.Reader.Measure, capture.Reader.Release, Most, capture.Reader.MeasureHits, source);
    }

    public CrowdTimes Times { get; private set; }

    /// <summary>
    /// Call once a frame with the addresses of everybody of interest that exist this frame, the most important first: the order
    /// they are read in. With a source it checks the published versions. Otherwise it copies or looks at one person a call.
    /// Somebody who isn't named for two seconds is forgotten, but not what they wore.
    /// </summary>
    public void Update(ReadOnlySpan<nint> characters) {
        double asked = capture.Asking;
        long start = Stopwatch.GetTimestamp();
        crowd.Update(characters, Environment.TickCount64);
        double took = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        asked = capture.Asking - asked;
        Times = new(took - asked, asked, 0, crowd.ReadMs);
    }

    /// <summary>What is known of somebody, null for nobody named to Update lately. Its Pose is of the last time it was asked for.</summary>
    public LivePerson? Find(nint character) => crowd.Find(character);

    /// <summary>
    /// Somebody with their bones as they are now, null while there are no measures or no pose to go with them. For whoever is
    /// in use this frame, after Update and once each. Reads the bones their spots need, or only these: BodyMeasures.NeededBy.
    /// </summary>
    public LivePerson? Pose(nint character, int[]? only = null) {
        if (crowd.Find(character) is not { Measures: { } measures } person) return null;
        long start = Stopwatch.GetTimestamp();
        bool misfit = false;
        bool good = source == null ? capture.Pose(character, measures, person.Pose, only) :
            person.Map is { } map && person.Version.Draw == source.Current(character).Draw &&
            CharacterCapture.Pose(character, person.Version.Draw, measures.Race, map, person.Pose, only ?? measures.Needed, out misfit);
        Times = Times with { Pose = Times.Pose + Stopwatch.GetElapsedTime(start).TotalMilliseconds };
        if (good) person.WrongMap = false;
        else if (misfit || person.Pose.Misfit(measures.Bones)) crowd.Misfit(person);
        return good ? person : null;
    }

    /// <summary>
    /// Somebody's surface is needed, for something to hit: LivePerson.Hits, 0.3 MB for the game's own clothes and up to 2 for a mod's,
    /// one for everybody in the same. It is made on the reading thread, after whoever isn't measured yet, so it can take a second or
    /// more. Call this each frame while it is of use, after Update: ten seconds after the last call it is let go of. Pose reads only the
    /// measures' bones by itself: hand it the ones of both, HitSurface.Bones too.
    /// </summary>
    public void WantHits(nint character) => crowd.WantHits(character, Environment.TickCount64);

    /// <summary>
    /// For a file overwritten in place or a mod that changes only the race file, while nobody who wears it is redrawn: a redraw
    /// is noticed. The old measures stay until then.
    /// </summary>
    public void ReadAgain(nint character) {
        if (source == null) capture.Forget();
        crowd.ReadAgain(character);
    }

    /// <summary>Forgets everybody. A reading still running finishes unseen.</summary>
    public void Dispose() => crowd.Dispose();

    sealed class Seen(CharacterCapture capture) : ICrowdGame {
        public uint Person(nint character) => CharacterCapture.Person(character);
        public nint Drawn(nint character) => CharacterCapture.DrawObject(character);
        public ulong Signature(nint character) => capture.Signature(character);
        public string? RaceFile(nint character) => capture.RaceFile(character);
        public CharacterInput? Copy(nint character, out bool answered) => capture.Copy(character, out answered);
    }
}
