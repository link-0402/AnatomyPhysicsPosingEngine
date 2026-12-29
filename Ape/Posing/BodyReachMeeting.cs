using System.Diagnostics;
using System.Numerics;

namespace Ape.Posing;

/// <summary>
/// One of two bodies whose heads are to meet. Frame, bounds and offset (as in a head goal) are in the body's own axes, and At is where
/// those are in the world. The body turns to the spot by at most Turn radians. Only the lower of the two uses its Rise.
/// </summary>
public readonly ref struct MeetingBody(ReachFrame frame, ReachBounds bounds, Vector3 offset, MotionTransform at, float turn = 70 * MathF.PI / 180)
{
    public ReachFrame Frame { get; } = frame;
    public ReachBounds Bounds { get; } = bounds;
    public Vector3 Offset { get; } = offset;
    public MotionTransform At { get; } = at;
    public float Turn { get; } = turn;
}

/// <summary>
/// Where two heads meet: the share of the way over from the first to the second, the world height, and the slope in radians the first
/// looks down along, the second up. Rising is 1 or 2 for the one who may go up on the toes, 0 for neither. First and Second are the
/// stances they were tried in, for <c>SolvePosture</c>.
/// </summary>
public readonly record struct MeetingSpot(float Share, float Height, float Slope, int Rising, ReachState First, ReachState Second);

/// <summary>A search for where two heads meet, over as many calls as it takes. Start one with Between.</summary>
public struct MeetingSearch
{
    internal Vector3 From, To, Off;
    internal float First, Second, Gap, Least;
    internal int Next, Count;

    /// <summary>True until every spot was tried.</summary>
    public bool Searching { get; internal set; }
    /// <summary>True once it's over and both got near one of the spots.</summary>
    public bool Found { get; internal set; }
    /// <summary>The best one so far.</summary>
    public MeetingSpot Best { get; internal set; }

    /// <summary>Both mouths in the world as they are now, and how high each is with its body standing at rest.</summary>
    public static MeetingSearch Between(Vector3 first, Vector3 second, float firstHeight, float secondHeight) => new()
    {
        From = first, To = second, First = firstHeight, Second = secondHeight, Gap = float.PositiveInfinity, Least = float.PositiveInfinity,
        Count = MathF.Abs(firstHeight - secondHeight) < .01f ? 3 : 21, Searching = true
    };
}

public static partial class BodyReach
{
    /// <summary>Without help from the legs, share the distance at the lower point's height.
    /// The taller body can bow down, the shorter has little room to reach up.</summary>
    public static Vector3 MeetLow(Vector3 first, Vector3 second) =>
        Vector3.Lerp(first, second, .5f) with { Y = MathF.Min(first.Y, second.Y) };

    /// <summary>How far round the body turns to face a spot, in radians, to its left above zero. Zero for one right above or below.</summary>
    public static float YawTo(in ReachFrame frame, Vector3 target, float most)
    {
        var at = frame.ToModel(target);
        return new Vector2(at.X, at.Z).LengthSquared() > .0025f * frame.Unit * frame.Unit ? Math.Clamp(MathF.Atan2(at.X, at.Z), -most, most) : 0;
    }

    /// <summary>The body turned about its <c>n_hara</c> in its own axes. The pinned feet stay.</summary>
    public static ReachFrame Turned(scoped in ReachFrame frame, Quaternion turn)
    {
        if (!frame.Valid)
            return frame;
        var body = frame.Model[frame.Rig.Body].Position;
        var round = Quaternion.Normalize(frame.Root.Rotation) * turn;
        return new(frame.Rig, frame.Model, frame.Root with { Position = frame.ToWorld(body) - Vector3.Transform(frame.Root.Scale * body, round), Rotation = round }, frame.Unit)
        {
            Left = frame.Left, Right = frame.Right
        };
    }

    /// <summary>
    /// Look for where two heads meet: at heights from the lower mouth to the higher, .3 to .7 of the way over. The spot both reach with
    /// the least strain wins, or else the one that leaves the smallest gap. Two more tries go to the middle of where they got to. One
    /// spot is tried in any case, then more while they should fit in the milliseconds left. True once the search is over.
    /// </summary>
    public static bool Meet(in MeetingBody first, in MeetingBody second, ref MeetingSearch search, float milliseconds = 1)
    {
        if (!search.Searching)
            return true;
        if (!first.Frame.ValidFor(ReachPoint.HeadPoint) || !second.Frame.ValidFor(ReachPoint.HeadPoint))
        {
            search.Searching = false;
            return true;
        }
        long start = Stopwatch.GetTimestamp();
        var across = (search.To - search.From) with { Y = 0 };
        float gap = MathF.Max(across.Length(), .02f), difference = search.First - search.Second, low = MathF.Min(search.First, search.Second);
        var along = Unit(across, Vector3.UnitZ);
        int rising = difference < -.03f ? 1 : difference > .03f ? 2 : 0, from = search.Next;
        float slope = Math.Clamp(.8f * MathF.Atan2(difference, gap), -32 * Degree, 32 * Degree);
        var faces = along * MathF.Cos(slope) - Vector3.UnitY * MathF.Sin(slope);
        while (search.Next < search.Count + 2)
        {
            int i = search.Next++;
            float share = .3f + .2f * (i % 3), height = low + MathF.Abs(difference) * (i / 3) / 6f;
            if (i >= search.Count)
            {
                // Both may reach up and fall short, even at equal heights.
                share = Math.Clamp(search.Best.Share - Vector3.Dot(search.Off, along) / gap, .3f, .7f);
                height = search.Best.Height - search.Off.Y;
                search.Off = default;
            }
            var spot = Vector3.Lerp(search.From, search.To, share) with { Y = height };
            var a = Toward(first, spot, faces, rising == 1, out var offA);
            var b = Toward(second, spot, -faces, rising == 2, out var offB);
            if (a.Found && b.Found)
            {
                float shortfall = MathF.Max(0, Vector3.Distance(offA, offB) - .02f), cost = a.Cost + b.Cost;
                if (shortfall < search.Gap || shortfall == search.Gap && cost < search.Least)
                {
                    (search.Gap, search.Least) = (shortfall, cost);
                    search.Best = new(share, height, slope, rising, a.Next, b.Next);
                    search.Off = (offA + offB) * .5f;
                }
            }

            if (search.Next >= search.Count && (!float.IsFinite(search.Least) || search.Off.LengthSquared() < .001f * .001f))
                break;
            var elapsed = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            if (search.Next < search.Count + 2 && elapsed + elapsed / (search.Next - from) >= milliseconds)
                return false;
        }
        search.Searching = false;
        search.Found = float.IsFinite(search.Least);
        return true;
    }

    // Off is what's left to the spot, in the world. Further than a quarter of a metre is no meeting.
    private static ReachResult Toward(in MeetingBody one, Vector3 spot, Vector3 faces, bool rises, out Vector3 off)
    {
        var inverse = Quaternion.Inverse(one.At.Rotation);
        var at = Vector3.Transform(spot - one.At.Position, inverse) / one.At.Scale;
        var bounds = rises ? one.Bounds : one.Bounds with { Rise = 0 };
        var frame = KneesAhead(Turned(one.Frame, Quaternion.CreateFromAxisAngle(Vector3.UnitY, YawTo(one.Frame, at, one.Turn))), bounds.Drop);
        Span<ReachMove> moves = stackalloc ReachMove[MaxMoves];
        Span<ReachMiss> misses = stackalloc ReachMiss[1];
        var result = Solve(frame, [new(ReachPoint.HeadPoint, at, one.Offset, Vector3.Transform(faces, inverse))], bounds, moves, misses);
        off = Vector3.Transform(result.Remaining * one.At.Scale, one.At.Rotation);
        return result.Remaining.Length() <= .25f * one.Frame.Unit ? result : default;
    }
}
