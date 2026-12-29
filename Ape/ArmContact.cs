using System.Numerics;

namespace Ape;

/// <summary>A validated contact on one hand, transferable to another worker posing the same bodies.</summary>
public readonly struct ArmContactStart {
    internal readonly ArmRig Rig;
    internal readonly PointLayout[] On;
    internal SkinAnchor Click { get; init; }
    internal readonly ArmReach? Tips;
    internal readonly bool PalmOnly;
    ArmPose Source { get; init; }
    internal float Relief { get; init; }
    /// <summary>The palm lies beside the click, and this is how it is held there.</summary>
    internal ArmStart? Near { get; init; }
    internal ArmContactStart WithGrip(in Grip grip) => this with { Source = Source.With(grip) };
    readonly Vector3 offset, facing;

    internal ArmContactStart(ArmRig rig, PointSurface skin, in SkinAnchor click, bool palmOnly, in ArmPose arm, ArmReach? tips,
        in ArmFrame frame, in ArmAsk ask) {
        (Rig, On, Click, PalmOnly, Tips, Source) = (rig, skin.Layouts, click, palmOnly, tips, arm);
        offset = arm.WristAt - frame.ToBody(ask.Spot);
        facing = Vector3.Transform(Vector3.Normalize(ask.Outward), Quaternion.Conjugate(frame.Turn));
    }

    /// <summary>
    /// Project the worker's pose at the current click for display. This checks the joints and pad,
    /// without touching the worker's surface. Only ArmContact.Update can validate body clearance.
    /// </summary>
    public bool TryShow(in ArmFrame frame, in ArmAsk ask, out ArmPose pose) => Project(frame, ask, out pose, out _, Relief);

    internal bool Project(in ArmFrame frame, in ArmAsk ask, out ArmPose pose, out float miss, float relief = 0) {
        pose = default;
        miss = float.PositiveInfinity;
        if (Rig == null || !ArmContact.Valid(frame, ask)) return false;
        var normal = Vector3.Normalize(ask.Outward);
        ArmPose arm;
        if (Near != null) {
            // It goes along with the click. That one's normal says nothing about the skin the hand is on.
            arm = ArmPose.Build(Rig, frame, frame.ToBody(ask.Spot) + offset, Source.Hand, Source.Setting, true).With(Source.Grip, Source.Opposed);
            if (!arm.Reaches || !(ArmLimits.Keep(arm.Angles).Most <= 1)) return false;
            pose = arm;
            return true;
        }
        if (Tips is { } how) arm = Rig.Toward(frame, ask, how, out _);
        else {
            // Always start at the original pad. Rebuilding the offset from a clamped wrist each
            // frame would make a grip creep along the hand as the other person sways back and forth.
            var turn = ArmPose.Shortest(facing, Vector3.Transform(normal, Quaternion.Conjugate(frame.Turn)));
            var wrist = frame.ToBody(ask.Spot + normal * relief) + Vector3.Transform(offset, turn);
            arm = ArmPose.Build(Rig, frame, wrist, Quaternion.Normalize(turn * Source.Hand), Source.Setting, true).With(Source.Grip, Source.Opposed);
        }
        if (!ArmContact.Touches(Rig, frame, ask.Spot, normal, arm, Tips.HasValue, out miss)) return false;
        pose = arm;
        return true;
    }
}

/// <summary>
/// Solves for a measured pad touching the requested point, carrying it on the moving skin until it needs another pose. Where no hand can touch
/// it, the palm may lie on the nearest skin <see cref="Beside"/> it instead: found, held and dragged by an <see cref="ArmSlide"/>.
/// </summary>
public sealed class ArmContact(ArmRig rig) {
    // Measured on the hand. A fingertip near the click can't make a palm grip valid.
    const float Contact = .02f;
    readonly ArmSolver fit = new(rig, false); // only its single-pose clearance and finger fitting
    const float SettleFor = 1;       // seconds ahead that a palm beside the click is taken at once, as it will lie when it has come to rest
    const int SettleQueries = 3000;
    ArmSlide? near;
    int pass; // all of them done: the slide is looking
    Vector3 began;
    bool replacing;

    public ArmState State { get; private set; }
    public ArmContactStart? Start { get; private set; }
    public ArmPose Pose { get; private set; }
    /// <summary>Where the palm lies, for a later frame. Empty for a fingertip contact.</summary>
    public ArmLaid Laid { get; private set; }
    public ArmReach? Tips { get; private set; }
    /// <summary>
    /// Metres round a point no hand can touch in which the nearest skin a palm can lie on will do. 0: the point or nothing. A hand
    /// that lies there stays when this goes back to 0.
    /// </summary>
    public float Beside { get; set; }
    /// <summary>Metres from the requested point to the nearest contacting pad, or to where the palm lies beside it. Infinite without a contact.</summary>
    public float Miss { get; private set; } = float.PositiveInfinity;
    public bool Switched { get; private set; }
    public bool AtEdge { get; private set; }

    /// <summary>Forget both the contact and the search when the hand is released or the bodies change.</summary>
    public void Release() {
        near?.Release();
        Clear(ArmState.None);
    }

    /// <summary>Can any of the quick trials reach the click, before binding the surface for a lean?</summary>
    public bool MayReach(in ArmFrame frame, in ArmAsk ask, bool palmOnly) {
        if (!Valid(frame, ask)) return false;
        if (Trials(frame, ask, default, 0, default) > 0) return true;
        if (!palmOnly)
            foreach (var how in ArmRig.Reaches)
                if (how.Lift == 0 && Touches(rig, frame, ask.Spot, Vector3.Normalize(ask.Outward), rig.Toward(frame, ask, how, out _), true, out _)) return true;
        return false;
    }

    internal static bool Valid(in ArmFrame frame, in ArmAsk ask) => frame.IsValid && ask.Outward.LengthSquared() > 1e-12f &&
        float.IsFinite(ask.Spot.LengthSquared() + ask.Outward.LengthSquared() + ask.Fingers.LengthSquared() + ask.TurnMost);

    /// <summary>
    /// Use the same call for the preview and the hold. While Searching, continue on a subsequent call.
    /// On the first call for a click pass what the preview returned as start. Recheck it against the current
    /// bodies before searching. Pass following while the hand is being dragged across the skin.
    /// Quick tries just the first batch for each candidate trunk pose.
    /// </summary>
    public ArmState Update(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds,
        bool palmOnly, ArmContactStart? start = null, ArmPose following = default, bool quick = false) {
        if (!Valid(frame, ask) || !float.IsFinite(seconds) || !skin.Snapshot.IsComplete || !own.SequenceEqual(skin.Excluded))
            return Clear(ArmState.None);

        var normal = Vector3.Normalize(ask.Outward);
        var click = skin.Anchor(ask.Spot, normal);
        if (click.Count == 0) return Clear(ArmState.Refused);

        var before = start ?? Start;
        if (before is { } held) {
            if (held.Rig?.Body != rig.Body || held.Rig.Left != rig.Left || held.PalmOnly != palmOnly ||
                !skin.Layouts.AsSpan().SequenceEqual(held.On, null)) before = null;
            else if (held.Near is { } there ? Follow(frame, ask, skin, own, seconds, palmOnly, click, following, start.HasValue ? there : null)
                : Carry(frame, ask, skin, own, held, click, following)) return State;
        }

        // Every trial here inverts a hand at the requested point. Never replace the click with an
        // easier point on a neighbouring piece of skin. A moving target may leave a search behind.
        var at = frame.ToBody(ask.Spot);
        if (quick || start.HasValue || Vector3.Distance(began, at) > Contact) pass = 0;
        // Searching publishes no unverified seed, but a later batch still replaces the same arm.
        if (pass == 0) (began, replacing) = (at, before.HasValue);
        if (pass < Passes) {
            var state = Touch(frame, ask, skin, own, palmOnly, click, following, quick);
            if (state != ArmState.Refused) return state;
        }
        return quick || !(Beside > 0) ? Clear(replacing ? ArmState.Lost : ArmState.Refused) : Lie(frame, ask, skin, own, seconds, palmOnly, click);
    }

    // The next batch of trials with a pad on the click, and after the last one the fingertips. Refused: none of them all touches it.
    ArmState Touch(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, bool palmOnly, in SkinAnchor click,
        in ArmPose following, bool quick) {
        var normal = Vector3.Normalize(ask.Outward);
        Span<Trial> choices = stackalloc Trial[24];
        int count = Trials(frame, ask, following, pass, choices);
        for (int i = 0; i < count; i++) {
            ref readonly var trial = ref choices[i];
            fit.Stand = (trial.How, trial.Fingers, default, default, 0, default, default);
            if (!fit.Fits(frame, trial.Centre, trial.Normal, trial.How, skin, own)) continue;
            var seed = new ArmContactStart(rig, skin, click, palmOnly, fit.Pose, null, frame, ask);
            // Most torso trials fail clearance. Fit the fingers only on a viable palm.
            if (!seed.Project(frame, ask, out var arm, out float off) || !rig.Free(frame, arm, skin, own) ||
                !Plant(frame, ask, ref seed, ref arm, ref off, skin, own) || !Path(frame, following, arm, skin, own)) continue;
            Hold(seed, frame, ask, arm, off, replacing);
            return State;
        }
        if (!quick && ++pass < Passes) return Clear(ArmState.Searching);

        if (!palmOnly) {
            // Compare actual fingertips. The middle one's goal by itself doesn't say where the
            // other fingers end up, especially with a different scale on each finger.
            float best = float.PositiveInfinity;
            ArmPose reaching = default;
            ArmReach? chosen = null;
            foreach (var roll in ArmRig.Reaches) {
                if (roll.Lift != 0) continue;
                var how = roll;
                for (int step = 0; step < 3; step++) {
                    var arm = rig.Toward(frame, ask, how, out _);
                    if (!Touches(rig, frame, ask.Spot, normal, arm, true, out float off)) break;
                    // A fixed two-centimetre lift skips right over the contact. Withdraw by the
                    // measured depth of the finger that is deepest, then solve the arm again.
                    float depth = FingerDepth(frame, arm, skin, own);
                    if (!(depth <= ArmSolver.HandPress)) {
                        if (!(how.Lift + depth <= Contact)) break;
                        how = how with { Lift = how.Lift + depth };
                        continue;
                    }
                    if (off < best && rig.Free(frame, arm, skin, own) && Path(frame, following, arm, skin, own))
                        (chosen, reaching, best) = (how, arm, off);
                    break;
                }
            }
            if (chosen.HasValue) {
                Hold(new(rig, skin, click, false, reaching, chosen, frame, ask), frame, ask, reaching, best, replacing);
                return State;
            }
        }
        return ArmState.Refused;
    }

    // Looks for the nearest skin a palm can lie on. The slide remembers what it has refused, so asking again costs little.
    ArmState Lie(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, bool palmOnly, in SkinAnchor click) {
        near ??= new(rig);
        if (near.Solver.State == ArmState.Held) near.Release(); // from an earlier point
        near.Reach = Beside;
        var state = near.Update(frame, ask, skin, own, seconds);
        if (state == ArmState.Held) state = near.Settle(frame, ask, skin, own, SettleFor, SettleQueries);
        if (state == ArmState.Searching) return Clear(state);
        if (state != ArmState.Held) return Clear(replacing ? ArmState.Lost : ArmState.Refused);
        Lies(near, frame, ask, skin, palmOnly, click, replacing);
        return State;
    }

    // A palm beside the click goes on toward it as far as an arm can follow.
    bool Follow(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own, float seconds, bool palmOnly, in SkinAnchor click,
        in ArmPose following, ArmStart? start) {
        near ??= new(rig);
        near.Following = following;
        if (!(start is { } there ? near.Begin(there, frame, ask, skin, own, seconds) : near.Update(frame, ask, skin, own, seconds) == ArmState.Held)) return false;
        Lies(near, frame, ask, skin, palmOnly, click, near.Switched);
        return true;
    }

    void Lies(ArmSlide by, in ArmFrame frame, in ArmAsk ask, PointSurface skin, bool palmOnly, in SkinAnchor click, bool changed) {
        pass = 0;
        (Pose, Laid, Tips) = (by.Solver.Pose, by.Laid(frame), null);
        Start = new(rig, skin, click, palmOnly, Pose, null, frame, ask) { Near = by.Start };
        (Miss, Switched, AtEdge) = (Vector3.Distance(by.Spot, ask.Spot), changed, by.AtEdge);
        State = ArmState.Held;
    }

    bool Path(in ArmFrame frame, in ArmPose from, in ArmPose to, PointSurface skin, ReadOnlySpan<Part> own) =>
        !from.Reaches || ArmFlow.Slides(rig, frame, from, to, skin, own, out _);

    float FingerDepth(in ArmFrame frame, in ArmPose arm, PointSurface skin, ReadOnlySpan<Part> own) {
        float depth = 0;
        for (int finger = 0; finger < ArmRig.Fingers; finger++)
            for (int part = 0; part < 2; part++) {
                var sweep = ArmPose.FingerSweep(rig, frame, finger, part, arm.Grip[finger], arm.WristAt, arm.Hand, arm.Opposed, fullThumb: true);
                var measured = skin.Query(sweep, own, Contact);
                depth = MathF.Max(depth, measured.Error - measured.Gap);
            }
        return depth;
    }

    bool Plant(in ArmFrame frame, in ArmAsk ask, ref ArmContactStart seed, ref ArmPose arm, ref float miss, PointSurface skin, ReadOnlySpan<Part> own) {
        if (seed.Tips.HasValue) return FingerDepth(frame, arm, skin, own) <= ArmSolver.HandPress;
        if (!fit.FitGrip(frame, arm, skin, own, out var grip)) return false;
        // Opening the thumb cannot clear its base at the wrist. Measure that pad
        // separately, preserving the original click offset so relief never accumulates.
        const int thumb = ArmRig.Fingers - 1;
        var pad = ArmPose.FingerSweep(rig, frame, thumb, 0, grip[thumb], arm.WristAt, arm.Hand, fullThumb: true);
        var room = skin.Query(pad, own, Contact);
        float relief = MathF.Max(0, room.Error - room.Gap - ArmSolver.HandPress);
        if (relief > 0) {
            if (!(relief <= Contact) || !seed.Project(frame, ask, out arm, out miss, relief) ||
                !rig.Free(frame, arm, skin, own) || !fit.FitGrip(frame, arm, skin, own, out grip)) return false;
        }
        arm = arm.With(grip);
        seed = seed.WithGrip(grip) with { Relief = relief };
        return true;
    }

    bool Carry(in ArmFrame frame, in ArmAsk ask, PointSurface skin, ReadOnlySpan<Part> own,
        in ArmContactStart held, in SkinAnchor click, in ArmPose following) {
        if (skin.Where(held.Click) is not { } was) return false;
        // A preview can be a few samples behind the click. Reproject even without a drag.
        // On a fingertip reach this retains the roll when several rolls give the same distance.
        if (!following.Reaches && Vector3.Distance(was.At, ask.Spot) > Contact) return false;
        var seed = held with { Click = click };
        if (!held.Project(frame, ask, out var arm, out float miss) || !Plant(frame, ask, ref seed, ref arm, ref miss, skin, own) ||
            !rig.Free(frame, arm, skin, own) || !Path(frame, following, arm, skin, own)) return false;
        Hold(seed, frame, ask, arm, miss, false);
        return true;
    }

    void Hold(in ArmContactStart start, in ArmFrame frame, in ArmAsk ask, in ArmPose arm, float miss, bool changed) {
        pass = 0;
        (Start, Pose, Tips) = (start, arm, start.Tips);
        Laid = Tips.HasValue ? default : new(arm, frame, start.Click, ask.Spot, Vector3.Normalize(ask.Outward));
        (Miss, Switched, AtEdge) = (miss, changed, Tips.HasValue || arm.Angles.Bend < 15 || miss > Contact / 2);
        State = ArmState.Held;
    }

    ArmState Clear(ArmState state) {
        if (state != ArmState.Searching) pass = 0;
        (Start, Pose, Laid, Tips) = (null, default, default, null);
        (Miss, Switched, AtEdge) = (float.PositiveInfinity, false, false);
        return State = state;
    }

    // For each hand, find the elbow with the most joint room first. Only these finalists need
    // expensive surface queries. Empty choices is the geometry-only preflight for a trunk pose.
    readonly record struct Trial(ArmSetting How, Vector3 Centre, Vector3 Normal, Vector3 Fingers, float Cost);
    // Alternate turns and elbow swings by half a step. Repeat both sets with the hand tipped
    // toward its chosen edge so a wrist near a joint limit needn't have a completely flat palm.
    const int Passes = 4;
    int Trials(in ArmFrame frame, in ArmAsk ask, in ArmPose from, int batch, Span<Trial> choices) {
        var back = Quaternion.Conjugate(frame.Turn);
        var spot = frame.ToBody(ask.Spot);
        var normal = Vector3.Normalize(Vector3.Transform(ask.Outward, back));
        bool directed = ask.Fingers.LengthSquared() > 1e-12f;
        var way = directed ? Vector3.Transform(ask.Fingers, back) : spot - ArmPose.Shoulder(rig, frame, spot);
        way -= normal * Vector3.Dot(way, normal);
        if (way.LengthSquared() < 1e-8f)
            way = Vector3.Cross(normal, MathF.Abs(normal.Y) < .9f ? Vector3.UnitY : Vector3.UnitZ);
        var seat = new Seat(default, normal, Vector3.Normalize(way));
        float most = directed ? Math.Clamp(ask.TurnMost, 0, 180) : 180;
        int count = 0;
        for (int turn = -6; turn <= 6; turn++) {
            if (most == 0 && turn != 0 || most == 180 && turn == 6) continue;
            float angle = (turn + (batch % 2 == 0 ? 0 : .5f)) * (most / 6);
            if (angle > most) continue;
            for (int strip = 0; strip < ArmRig.PalmLimbs; strip++) {
                var limb = rig.HandLimbs[strip];
                for (int p = -1; p <= 1; p++) {
                    // Invert the chosen pad directly, including its thickness. The palm centre handed
                    // to the finger fitter is a consequence of that wrist position, never a new aim.
                    float t = .5f + .5f * p;
                    var pad = Vector3.Lerp(limb.A, limb.B, t) * frame.AlongHand +
                        rig.PalmSide * (float.Lerp(limb.RadiusA, limb.RadiusB, t) * frame.ThickHand);
                    var how = new ArmSetting(angle, 0, 0, 0, Pitch: batch < 2 ? 0 : p * 12, Rock: batch < 2 ? 0 : (1 - strip) * 12);
                    var hand = ArmPose.HandTurn(rig, seat, how);
                    var wrist = spot - Vector3.Transform(pad, hand);
                    float length = frame.Upper + frame.Fore;
                    // If the arm is stretched, allow the collar to follow the requested pad.
                    float reach = Vector3.Distance(wrist, ArmPose.Shoulder(rig, frame, wrist));
                    float extra = Math.Clamp((reach - length * .96f) / Math.Max(frame.Shoulder.Length(), .001f), 0, .3f);
                    if (extra > 0) {
                        var by = Vector2.Normalize(new Vector2(wrist.Y, wrist.Z));
                        if (float.IsFinite(by.X)) how = how with { Raise = by.X * extra / ArmRig.Degree, Forward = by.Y * extra / ArmRig.Degree };
                    }
                    var best = default(ArmSetting);
                    float cost = float.PositiveInfinity;
                    for (int swing = -5; swing <= 5; swing++) {
                        var setting = how with { Swing = swing * 30 + (batch % 2) * 15 };
                        var arm = ArmPose.Build(rig, frame, wrist, hand, setting);
                        if (!arm.Reaches) break; // a different elbow can't change the wrist's reach
                        var strain = ArmLimits.Enter(arm.Angles);
                        if (!(strain.Most <= 1)) continue;
                        if (choices.IsEmpty) return 1;
                        float c = strain.Most * strain.Most + strain.Wrist * strain.Wrist +
                            setting.Swing * setting.Swing / (120 * 120);
                        if (from.Reaches) c += 25 * (Vector3.DistanceSquared(from.ElbowAt, arm.ElbowAt) +
                            Vector3.DistanceSquared(from.WristAt, arm.WristAt)) + 2 * (1 - MathF.Abs(Quaternion.Dot(from.Hand, arm.Hand)));
                        if (c < cost) (cost, best) = (c, setting);
                    }
                    if (!float.IsFinite(cost)) continue;
                    cost += (Math.Abs(p) + Math.Abs(strip - 1)) * .2f + MathF.Abs(angle) / (directed ? 180 : 720);
                    if (count == choices.Length && cost >= choices[^1].Cost) continue;
                    int at = Math.Min(choices.Length - 1, count);
                    while (at > 0 && cost < choices[at - 1].Cost) {
                        choices[at] = choices[at - 1];
                        at--;
                    }
                    choices[at] = new(best, wrist - ArmPose.WristOf(rig, frame, seat, best, hand), normal, seat.Fingers, cost);
                    count = Math.Min(count + 1, choices.Length);
                }
            }
        }
        return count;
    }

    internal static bool Touches(ArmRig rig, in ArmFrame frame, Vector3 spot, Vector3 normal, in ArmPose pose, bool tips, out float miss) {
        miss = float.PositiveInfinity;
        if (!pose.Reaches || !(ArmLimits.Keep(pose.Angles).Most <= 1)) return false;
        if (tips) {
            for (int i = 0; i < ArmRig.Fingers - 1; i++) {
                var tip = ArmPose.FingerSweep(rig, frame, i, 1, pose.Grip[i], pose.WristAt, pose.Hand);
                miss = MathF.Min(miss, Vector3.Distance(spot, tip.B - normal * tip.RadiusB));
            }
        } else {
            // The palm faces the skin. Comparing with the back or the side of a knuckle would
            // accept a hand on the other side of a thin limb.
            var facing = Vector3.Transform(rig.PalmSide, frame.Turn * pose.Hand);
            if (!(Vector3.Dot(facing, normal) < 0)) return false;
            for (int i = 0; i < ArmRig.PalmLimbs; i++) {
                var strip = ArmPose.PalmSweep(rig, frame, i, pose.WristAt, pose.Hand);
                var heel = strip.A + facing * strip.RadiusA;
                var along = strip.B + facing * strip.RadiusB - heel;
                float t = Math.Clamp(Vector3.Dot(spot - heel, along) / MathF.Max(1e-12f, along.LengthSquared()), 0, 1);
                miss = MathF.Min(miss, Vector3.Distance(spot, heel + along * t));
            }
        }
        return miss <= Contact;
    }
}
