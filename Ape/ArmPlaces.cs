using System.Numerics;

namespace Ape;

/// <summary>
/// Where a hand could lie when the asked spot has no arm: the asked spot first, then the skin round it, the nearest first and across whatever
/// lies between. What was found to have no arm is left out from then on with the skin close round it, wherever the asked spot goes. One per
/// hand. Allocates only for a body with more skin.
/// </summary>
sealed class ArmPlaces {
    const float Fine = .012f, Coarse = .25f; // metres between two places, and as a share of the way to them: further off a few do, the hand slides nearer from there
    const float Beyond = .12f;               // metres that a palm and a raised collarbone add to an arm's length

    float[] ruled = []; // for every sample of the skin, metres from the nearest place that was ruled out
    int picked = -1;

    /// <summary>The place that is looked at.</summary>
    public SkinAnchor At { get; private set; }
    /// <summary>How far it was from the asked spot when it was picked, metres.</summary>
    public float Away { get; private set; }
    /// <summary>It is the asked spot itself.</summary>
    public bool Asked { get; private set; }

    /// <summary>What was ruled out may have an arm by now.</summary>
    public void Forget() {
        Array.Fill(ruled, float.PositiveInfinity);
        picked = -1;
    }

    /// <summary>On to the next place: the asked spot, else one no further than that from it. False: there is none left.</summary>
    public bool Next(PointSurface skin, in ArmFrame frame, in ArmAsk ask, float within) {
        if (ruled.Length != skin.Total) {
            ruled = new float[skin.Total];
            Forget();
        }
        picked = -1;
        if (skin.Closest(ask.Spot, ask.Outward) is not { } here) return false;
        if (ruled[here.Sample] > Fine && ArmSlide.Laid(skin, ask.Spot, ask.Outward) is { } at) {
            (picked, At, Away, Asked) = (here.Sample, skin.Anchor(at.At, at.Outward), 0, true);
            return true;
        }
        Asked = false;
        float length = frame.Shoulder.Length() + frame.Upper + frame.Fore + Beyond * frame.Size;
        while (skin.Nearest(ask.Spot, ask.Outward, within, frame.ToWorld(default), length, here.Actor, ruled, Fine, Coarse) is { } next) {
            if (ArmSlide.Laid(skin, next.At, next.Way) is { } lies) {
                (picked, At, Away) = (next.Sample, skin.Anchor(lies.At, lies.Outward), Vector3.Distance(lies.At, ask.Spot));
                return true;
            }
            ruled[next.Sample] = 0;
        }
        return false;
    }

    /// <summary>The asked spot is looked at, and a little further on by now: the search goes with it.</summary>
    public void Follow(PointSurface skin, in ArmAsk ask) {
        if (skin.Where(At) is { } was && ArmSlide.Laid(skin, ask.Spot, ask.Outward) is { } at && Vector3.Distance(was.At, at.At) is > .001f and < Fine) At = skin.Anchor(at.At, at.Outward);
    }

    /// <summary>That place has no arm.</summary>
    public void Rule(PointSurface skin) {
        if (picked < 0) return;
        if (skin.Where(At) is { } at) skin.Around(at.At, at.Facing, ruled);
        ruled[picked] = 0;
        picked = -1;
    }
}
