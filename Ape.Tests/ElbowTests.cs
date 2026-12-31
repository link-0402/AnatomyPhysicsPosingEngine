using Ape;
using Ape.Posing;
using System.Numerics;

// An arm dragged at its elbow with the hand held (ElbowSolver), the arm for a hand that is put somewhere (ArmPlacer) and the plain bend of two bones
// (TwoBone), on a real rig in poses the game had and made ones.
static class ElbowTests
{
    static Action<string, bool, string> report = null!;

    static void Check(string name, bool ok, string detail = "") => report("elbow: " + name, ok, detail);

    public static void Run(Action<string, bool, string> check)
    {
        report = check;
        Arms();
        BothSidesReadAlike();
        HandStays();
        NoMoveIsTheStart();
        StaysNatural();
        OneStepArrives();
        SmoothAcrossTheLine();
        NearlyStraight();
        PastAlready();
        BadAims();
        PlacedAsBefore();
        PlacedScaled();
        PlacedWithoutRoom();
        PlacedCollar();
        RearStrikes();
        PlacedLikeTheGame();
        PlacedWhereAsked();
        PlacedSwingStops();
        PlacedSmoothly();
        PlacedAnywhere();
        PlacedLimitToLimit();
        PlacedTrembling();
        PlacedPastHalfTurn();
        PlacedTrials();
        PalmAsAsked();
        PalmCorrected();
        ShoulderRange();
        PosedLinks();
        MeasuredLinks();
        ArmDepth();
        OutsideInOrder();
        ClearAsPlaced();
        CloseHolds();
        AtContact();
        ElbowAround();
        CollarAround();
        SwingTravel();
        BlockedAgain();
        PlacedHolds();
        CrossingHolds();
        KeptWay();
        HalfTurnedPalm();
        StillPalms();
        SwitchedPalms();
        TurningPalms();
        JumpingPalms();
        SwayingWays();
        StretchedWays();
        PlacedBreathing();
        PlacedBadly();
        SwungHelper();
        BentAsItIs();
        PlacedOutOfReach();
        PlacedCostsNothing();
        TwoBones();
        TwoBonesHinted();
    }

    const float Degree = MathF.PI / 180;

    static float Degrees(Quaternion a, Quaternion b)
    {
        var turn = Quaternion.Inverse(Quaternion.Normalize(a)) * Quaternion.Normalize(b);
        return 2 * MathF.Atan2(new Vector3(turn.X, turn.Y, turn.Z).Length(), MathF.Abs(turn.W)) / Degree;
    }

    static ArmBones Arm(PosingTests.Figure body, string side) => ArmBones.For(body.Rig, "j_te" + side)!;

    /// <summary>A pose the arm is turned in from rest, each joint about its own axes.</summary>
    static PosingTests.Figure Turned(PosingTests.Figure from, string side, Quaternion upper, float bend, Quaternion hand)
    {
        var local = MotionMath.LocalSpace(from.Rig, from.Pose);
        void Put(string bone, Quaternion turn) => local[from.At(bone + side)] = from.Rig.Bones[from.At(bone + side)].Reference is var rest ? rest with { Rotation = Quaternion.Normalize(rest.Rotation * turn) } : default;
        Put("j_ude_a", upper);
        Put("j_ude_b", Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -bend * Degree));
        Put("j_te", hand);
        Put("n_hte", Quaternion.Identity);
        return new(from.Rig, MotionMath.ModelSpace(from.Rig, local));
    }

    /// <summary>Arms as they come up in posing: the idle, hanging, an emote's frame, and bent before the chest, up and aside.</summary>
    static IEnumerable<(string Name, PosingTests.Figure Body, string Side)> Poses()
    {
        var (idle, frame, _) = PosingTests.Read.Value;
        var emote = new PosingTests.Figure(idle.Rig, MotionMath.ModelSpace(idle.Rig, frame));
        foreach (var side in new[] { "_l", "_r" })
        {
            yield return ("idle" + side, idle, side);
            yield return ("hanging" + side, PosingTests.Hanging.Value, side);
            yield return ("emote" + side, emote, side);
            yield return ("bent" + side, Turned(idle, side, Quaternion.Identity, 80, Quaternion.Identity), side);
            yield return ("rolled" + side, Turned(idle, side, Quaternion.CreateFromAxisAngle(Vector3.UnitX, (side == "_l" ? 1 : -1) * .4f), 60, Quaternion.CreateFromAxisAngle(Vector3.UnitX, .4f)), side);
        }
    }

    static (MotionTransform[] Local, MotionTransform[] Model, int[] Changed) Drag(PosingTests.Figure body, ArmBones arm, Vector3 aim, ElbowDragState? state = null)
    {
        var (local, model) = (MotionMath.LocalSpace(body.Rig, body.Pose), (MotionTransform[])body.Pose.Clone());
        var changed = ElbowSolver.Drag(body.Rig, local, model, arm, aim, state ?? new());
        return (local, model, changed);
    }

    static void Arms()
    {
        var rig = PosingTests.Read.Value.Idle.Rig;
        var (left, right) = (ArmBones.For(rig, "j_te_l"), ArmBones.For(rig, "j_te_r"));
        Check("both arms are found, with their helpers", left is { Left: true, ShoulderHelper: >= 0, ElbowHelper: >= 0, WristHelper: >= 0 } && right is { Left: false, ShoulderHelper: >= 0, ElbowHelper: >= 0, WristHelper: >= 0 });
        Check("a foot, a forearm and an unknown bone are no arm", ArmBones.For(rig, "j_asi_d_l") == null && ArmBones.For(rig, "j_ude_b_l") == null && ArmBones.For(rig, "nothing") == null);
        Check("the same arm is given again", ReferenceEquals(left, ArmBones.For(rig, "j_te_l")));
        Check("a forearm names its arm, a hand doesn't", ReferenceEquals(left, ArmBones.AtForearm(rig, "j_ude_b_l")) && ReferenceEquals(right, ArmBones.AtForearm(rig, "j_ude_b_r")) &&
            ArmBones.AtForearm(rig, "j_te_l") == null);
        var less = new PoseRig("no chest", [.. rig.Bones.Select(b => b.Name == "j_sebo_c" ? b with { Name = "other" } : b)]);
        Check("a skeleton without a chest has no arm to read", ArmBones.For(less, "j_te_l") == null);
    }

    static void BothSidesReadAlike()
    {
        var idle = PosingTests.Read.Value.Idle;
        float worst = 0, rooms = 0;
        for (int i = 0; i < 60; i++)
        {
            var random = new Random(i);
            float Next(float most) => (random.NextSingle() * 2 - 1) * most;
            Vector3 upper = new(Next(60), Next(50), Next(50)), hand = new(Next(60), Next(25), Next(50));
            float bend = 10 + random.NextSingle() * 120;
            Quaternion Turn(Vector3 a) => Quaternion.CreateFromYawPitchRoll(a.Y * Degree, a.X * Degree, a.Z * Degree);
            var body = Turned(idle, "_l", Turn(upper), bend, Turn(hand));
            var (left, right) = (Arm(body, "_l"), Arm(body, "_r"));
            var posed = ArmTurns.Of(left, body.Pose);
            // The turn from rest, mirrored onto the other arm's rest.
            var rest = body.Rig.RestModel();
            Quaternion Other(Quaternion turn, int from, int to) => Quaternion.Normalize(MotionMirror.Rotation(turn * Quaternion.Inverse(Quaternion.Normalize(rest[from].Rotation))) * rest[to].Rotation);
            var twin = new ArmTurns(Other(posed.Chest, left.Chest, right.Chest), MotionMirror.Position(posed.Shoulder), Other(posed.Upper, left.Upper, right.Upper),
                MotionMirror.Position(posed.Elbow), Other(posed.Fore, left.Fore, right.Fore), MotionMirror.Position(posed.Wrist), Other(posed.Hand, left.Hand, right.Hand));
            var (a, b) = (left.Angles(posed), right.Angles(twin));
            if (i % 10 == 0)
            {
                var (one, two) = (ElbowSolver.Room(left, posed), ElbowSolver.Room(right, twin));
                rooms = MathF.Max(rooms, MathF.Max(MathF.Abs(one.In - two.In), MathF.Abs(one.Out - two.Out)));
            }
            foreach (var off in new[] { a.Height - b.Height, MathF.IEEERemainder(a.Around - b.Around, 360), MathF.IEEERemainder(a.Roll - b.Roll, 360), a.Bend - b.Bend, MathF.IEEERemainder(a.HandRoll - b.HandRoll, 360), a.Flex - b.Flex, a.Side - b.Side })
                worst = MathF.Max(worst, MathF.Abs(off));
        }
        Check("mirrored arms read the same, and swing as far", worst < 1.5f && rooms < 2.5f, $"{worst:F2} degrees apart at most, their room {rooms:F2}");
    }

    static void HandStays()
    {
        float place = 0, turn = 0, length = 0;
        bool others = true, listed = true;
        int moved = 0;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var before = MotionMath.LocalSpace(body.Rig, body.Pose);
            foreach (var way in new Vector3[] { new(0, .15f, 0), new(0, -.1f, .05f), new(.2f, 0, 0), new(-.2f, .1f, -.1f), new(0, 0, .3f) })
            {
                var (local, model, changed) = Drag(body, arm, body.Pose[arm.Fore].Position + way);
                place = MathF.Max(place, Vector3.Distance(model[arm.Hand].Position, body.Pose[arm.Hand].Position));
                turn = MathF.Max(turn, Degrees(model[arm.Hand].Rotation, body.Pose[arm.Hand].Rotation));
                length = MathF.Max(length, MathF.Abs(Vector3.Distance(model[arm.Fore].Position, model[arm.Upper].Position) - Vector3.Distance(body.Pose[arm.Fore].Position, body.Pose[arm.Upper].Position)));
                for (int b = 0; b < local.Length; b++)
                {
                    others &= changed.Contains(b) || local[b] == before[b];
                    others &= changed.Any(c => c == b || PinChains.IsBelow(body.Rig, b, c)) || model[b] == body.Pose[b];
                }
                listed &= changed.Length == 0 || changed.SequenceEqual(arm.Turned);
                moved += Vector3.Distance(model[arm.Fore].Position, body.Pose[arm.Fore].Position) > .005f ? 1 : 0;
            }
        }
        Check("the hand keeps its place and turn", place < 2e-5f && turn < .02f && length < 1e-5f, $"{place * 1000:F4} mm, {turn:F4} degrees, lengths {length * 1000:F4} mm");
        Check("every other bone is untouched to the bit", others && listed);
        Check("the elbow does move", moved > 25, $"{moved} of 50 drags by more than 5 mm");
    }

    static void NoMoveIsTheStart()
    {
        bool same = true;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var elbow = body.Pose[arm.Fore].Position;
            var state = new ElbowDragState();
            var start = MotionMath.LocalSpace(body.Rig, body.Pose);
            same &= Drag(body, arm, elbow, state).Changed.Length == 0;
            Drag(body, arm, elbow + new Vector3(.1f, .05f, .08f), state);
            var back = Drag(body, arm, elbow, state);
            same &= back.Changed.Length == 0 && back.Local.AsSpan().SequenceEqual(start) && state.Swing == 0;
        }
        Check("a drag that hasn't moved, or is back, is its start to the bit", same);
    }

    static void StaysNatural()
    {
        float worst = 0;
        int stopped = 0, all = 0;
        var where = "";
        foreach (var (name, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var start = ArmTurns.Of(arm, body.Pose);
            var from = ArmLimits.Keep(arm.Angles(start));
            var radius = start.Off.Length();
            var (a, b) = (Vector3.Normalize(start.Off), Vector3.Normalize(Vector3.Cross(start.Wrist - start.Shoulder, start.Off)));
            var middle = start.Elbow - start.Off;
            for (int angle = 0; angle < 360; angle += 15)
            {
                var (sin, cos) = MathF.SinCos(angle * Degree);
                var state = new ElbowDragState();
                var model = Drag(body, arm, middle + (a * cos + b * sin) * MathF.Max(radius, .05f), state).Model;
                var strain = ArmLimits.Keep(arm.Angles(ArmTurns.Of(arm, model)));
                var past = MathF.Max(strain.Shoulder - MathF.Max(1, from.Shoulder), strain.Wrist - MathF.Max(1, from.Wrist));
                if (past > worst) (worst, where) = (past, $"{name} at {angle}");
                all++;
                stopped += MathF.Abs(MathF.IEEERemainder(MathF.Abs(state.Swing) - angle, 360)) > 2 && MathF.Abs(MathF.IEEERemainder(MathF.Abs(state.Swing) + angle, 360)) > 2 ? 1 : 0;
            }
            var room = ElbowSolver.Room(arm, start);
            Check($"{name}: the elbow has room round its start", room.In <= 0 && room.Out >= 0 && room.Out - room.In is > 20 and < 359, $"{room.In:F0} to {room.Out:F0} degrees; strain {from.Shoulder:F2}, {from.Wrist:F2}");
        }
        Check("shoulder and wrist never leave their natural range", worst < .005f, $"{worst:F4} past at most {where}; {stopped} of {all} aims stopped at a limit");
        Check("some aims are stopped", stopped > all / 5 && stopped < all, $"{stopped} of {all}");
    }

    static void OneStepArrives()
    {
        float worst = 0;
        int tried = 0;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var start = ArmTurns.Of(arm, body.Pose);
            if (start.Off.Length() < ElbowSolver.LeastRadius) continue;
            var room = ElbowSolver.Room(arm, start);
            foreach (var share in new[] { .2f, .6f, .95f })
                foreach (var goal in new[] { room.In * share, room.Out * share })
                {
                    if (MathF.Abs(goal) > 178) continue;
                    // Where the mouse is on the circle there, and well off it.
                    var there = start.Swung(arm, goal).Elbow;
                    var middle = start.Elbow - start.Off;
                    foreach (var far in new[] { 1f, 2.5f })
                    {
                        var state = new ElbowDragState();
                        worst = MathF.Max(worst, MathF.Abs(MathF.IEEERemainder(ElbowSolver.Toward(arm, start, middle + (there - middle) * far, state) - goal, 360)));
                        tried++;
                    }
                }
        }
        Check("a single step puts the elbow under the mouse", tried > 40 && worst < .1f, $"{worst:F3} degrees off at most in {tried}");
    }

    static void SmoothAcrossTheLine()
    {
        float worst = 0, end = 0;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var start = ArmTurns.Of(arm, body.Pose);
            var middle = start.Elbow - start.Off;
            foreach (var aside in new[] { 0, .001f, -.004f })
            {
                // Straight through the arm's line to the other side, and on, in steps of 2 mm.
                var state = new ElbowDragState();
                var across = Vector3.Normalize(Vector3.Cross(start.Wrist - start.Shoulder, start.Off)) * aside;
                var (last, was) = (start.Elbow, start.Elbow);
                var way = Vector3.Normalize(start.Off) * -.002f;
                for (int i = 1; i <= 150; i++)
                {
                    var aim = start.Elbow + across * MathF.Min(1, i / 10f) + way * i;
                    var elbow = start.Swung(arm, ElbowSolver.Toward(arm, start, aim, state)).Elbow;
                    worst = MathF.Max(worst, Vector3.Distance(elbow, last) / Vector3.Distance(aim, was));
                    (last, was) = (elbow, aim);
                }
                // On the far side there is no room: it waits at a limit, and the mouse back where it came from has it back.
                var room = ElbowSolver.Room(arm, start);
                if (aside != 0) end = MathF.Max(end, MathF.Min(MathF.Abs(state.Swing - room.In), MathF.Abs(state.Swing - room.Out)));
                for (int i = 150; i >= 0; i--) ElbowSolver.Toward(arm, start, start.Elbow + way * i, state);
                end = MathF.Max(end, MathF.Abs(state.Swing));
            }
        }
        Check("crossing the arm's line the elbow never jumps", worst <= ElbowSolver.Pace * 1.02f, $"{worst:F2} times the mouse's way at most");
        Check("...waits at its limit and comes back", end < .1f, $"{end:F2} degrees off");
        RoundTheBack();

    }

    /// <summary>The mouse led right round the circle: the elbow stops at one limit and takes the mouse up again where its room begins on the other side.</summary>
    static void RoundTheBack()
    {
        var body = PosingTests.Hanging.Value;
        var arm = Arm(body, "_l");
        var start = ArmTurns.Of(arm, body.Pose);
        var room = ElbowSolver.Room(arm, start);
        var state = new ElbowDragState();
        int flips = 0;
        float was = 0, off = 0;
        for (int angle = 0; angle <= 360; angle += 2)
        {
            var aim = start.Swung(arm, angle).Elbow;
            float swing = ElbowSolver.Toward(arm, start, aim, state);
            if (MathF.Abs(swing - was) > 8) flips++;
            float mouse = MathF.IEEERemainder(angle, 360);
            if (angle < room.Out - 1) off = MathF.Max(off, MathF.Abs(swing - mouse));
            else if (angle < 360 + room.In - 1) off = MathF.Max(off, MathF.Abs(swing - room.Out));
            was = swing;
        }
        Check("led right round, it waits at the limit and comes over once", off < 1.5f && MathF.Abs(was) < 1, $"{off:F2} degrees off while followed, {was:F2} at the end, {flips} quick steps");
    }

    static void NearlyStraight()
    {
        var idle = PosingTests.Read.Value.Idle;
        var rested = Turned(idle, "_l", Quaternion.Identity, 0, Quaternion.Identity);
        float own = Arm(rested, "_l").Angles(ArmTurns.Of(Arm(rested, "_l"), rested.Pose)).Bend;
        float most = 0, hand = 0;
        bool fine = true;
        foreach (var bend in new[] { 0f, .05f, 1, 3 })
        {
            var body = Turned(idle, "_l", Quaternion.Identity, bend - own, Quaternion.Identity);
            var arm = Arm(body, "_l");
            var state = new ElbowDragState();
            for (int i = 0; i < 80; i++)
            {
                var model = Drag(body, arm, body.Pose[arm.Fore].Position + new Vector3(0, .002f * i, .003f * i), state).Model;
                fine &= model.All(b => float.IsFinite(b.Position.LengthSquared()) && float.IsFinite(b.Rotation.LengthSquared()));
                most = MathF.Max(most, Vector3.Distance(model[arm.Fore].Position, body.Pose[arm.Fore].Position));
                hand = MathF.Max(hand, Vector3.Distance(model[arm.Hand].Position, body.Pose[arm.Hand].Position));
            }
        }
        Check("a nearly straight arm stays sound", fine && most < .015f && hand < 1e-4f, $"elbow {most * 1000:F1} mm, hand {hand * 1000:F3} mm at most");
    }

    static void PastAlready()
    {
        // An upper arm rolled much further than one goes, and a hand bent back too far: neither is pushed back, neither gets worse.
        var idle = PosingTests.Read.Value.Idle;
        foreach (var (name, upper, hand) in new[] {
            ("shoulder", Quaternion.CreateFromAxisAngle(Vector3.UnitX, 2.4f), Quaternion.Identity),
            ("wrist", Quaternion.Identity, Quaternion.CreateFromAxisAngle(Vector3.UnitY, 1.9f)) })
        {
            var body = Turned(idle, "_l", upper, 70, hand);
            var arm = Arm(body, "_l");
            var start = ArmTurns.Of(arm, body.Pose);
            var from = ArmLimits.Keep(arm.Angles(start));
            var room = ElbowSolver.Room(arm, start);
            float worst = 0;
            for (float at = room.In; at <= room.Out; at += .5f)
            {
                var strain = ArmLimits.Keep(arm.Angles(start.Swung(arm, at)));
                worst = MathF.Max(worst, MathF.Max(strain.Shoulder - MathF.Max(1, from.Shoulder), strain.Wrist - MathF.Max(1, from.Wrist)));
            }
            Check($"a {name} past its range already stays and gets no worse", from.Most > 1 && worst < .02f && Drag(body, arm, start.Elbow).Changed.Length == 0,
                $"starts at {from.Shoulder:F2}, {from.Wrist:F2}; room {room.In:F0} to {room.Out:F0}, {worst:F3} worse at most");
        }
    }

    static void BadAims()
    {
        var body = PosingTests.Read.Value.Idle;
        var arm = Arm(body, "_r");
        var state = new ElbowDragState();
        Drag(body, arm, body.Pose[arm.Fore].Position + new Vector3(0, .05f, .05f), state);
        float was = state.Swing;
        foreach (var bad in new[] { float.NaN, float.PositiveInfinity })
            Drag(body, arm, new(bad, 0, 0), state);
        var model = Drag(body, arm, new(0, 1e6f, 0)).Model;
        Check("an aim that is no place changes nothing", was != 0 && state.Swing == was);
        Check("an aim miles away is only a direction", model.All(b => float.IsFinite(b.Position.LengthSquared())) && Vector3.Distance(model[arm.Hand].Position, body.Pose[arm.Hand].Position) < 2e-5f);
    }

    // --- a placed hand ---

    static ArmHang Hang(PosingTests.Figure body, ArmBones arm) => new(body.Pose[arm.Chest].Rotation, body.Pose[arm.Collar].Rotation, body.Pose[arm.Upper].Position,
        Vector3.Distance(body.Pose[arm.Upper].Position, body.Pose[arm.Fore].Position), Vector3.Distance(body.Pose[arm.Fore].Position, body.Pose[arm.Hand].Position));

    // Keep every bit of the arm, including its helpers, swing room and strain, before and after the hand goes past a half turn.
    static void PlacedAsBefore()
    {
        foreach (var (name, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var (start, hang, state) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm), new ArmPlaceState());
            ArmAsked ask = new(start.Wrist, start.Hand, start.Off, 0);
            var first = ArmPlacer.Solve(arm, hang, ask, state, 0);
            List<PlacedArm> frames = [first, ArmPlacer.Bend(arm, hang, start.Wrist, start.Off, Quaternion.Inverse(start.Fore) * start.Hand)];
            foreach (int way in new[] { -1, 1 })
            {
                state.Reset();
                foreach (int roll in new[] { 190, 181, 179, 182, 163, 98, 0 })
                {
                    var hand = Quaternion.Normalize(first.Arm.Fore * arm.Zero.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, way * roll * Degree));
                    var got = ArmPlacer.Solve(arm, hang, ask with { Hand = hand }, state, 1 / 60f);
                    // Past the end of the roll the elbow's room is the shown hand's. Dragged elbows check that on their own.
                    frames.Add(roll > 168 ? got with { Room = default } : got);
                }
                foreach (float reach in new[] { .75f, 1.4f, 0, .6f })
                {
                    var wrist = Vector3.Lerp(hang.Shoulder, start.Wrist, reach);
                    frames.Add(ArmPlacer.Solve(arm, hang, new(wrist, start.Hand, default, way * 120), state, 1 / 60f));
                }
            }
            ulong expected = name switch
            {
                "idle_l" => 0x39F41579172705F9, "idle_r" => 0xC7699A764D2ECB8C,
                "hanging_l" => 0xFC80F03D3EF7FB43, "hanging_r" => 0x6B92B31229E7E39C,
                "emote_l" => 0x308557B519973BA9, "emote_r" => 0x03D13924E57BF82D,
                "bent_l" => 0x31D000BFDC3F6C9E, "bent_r" => 0x4B35738D05A8FE81,
                "rolled_l" => 0x0C8E3B3533E95046, "rolled_r" => 0xCB54CFCF0D94E026,
                _ => throw new ArgumentOutOfRangeException(nameof(name))
            };
            var bits = CrowdBench.Digest(frames.ToArray());
            Check($"placed arm unchanged, {name}", bits == expected, $"{bits:X16}");
        }
    }

    static void PlacedScaled()
    {
        var body = Turned(PosingTests.Read.Value.Idle, "_l", Quaternion.Identity, 80, Quaternion.Identity);
        var arm = Arm(body, "_l");
        var local = MotionMath.LocalSpace(body.Rig, body.Pose);
        // In the game the parent's scale stretches the child's offset, also when the two bones have different scales.
        var upper = body.Pose[arm.Upper] with { Scale = new(1.3f, .9f, 1) };
        var elbow = upper.Position + Vector3.Transform(upper.Scale * local[arm.Fore].Position, upper.Rotation);
        var fore = body.Pose[arm.Fore] with { Position = elbow, Scale = new(.8f, 1, 1) };
        var wrist = elbow + Vector3.Transform(fore.Scale * local[arm.Hand].Position, fore.Rotation);
        body.Pose[arm.Upper] = upper;
        body.Pose[arm.Fore] = fore;
        body.Pose[arm.Hand] = body.Pose[arm.Hand] with { Position = wrist };
        var start = ArmTurns.Of(arm, body.Pose);
        var hang = Hang(body, arm);
        ArmAsked ask = new(wrist, start.Hand, start.Off, 0);
        var got = ArmPlacer.Solve(arm, hang, ask, new(), 0);
        Check("unequally scaled bones reach the drawn elbow and wrist", got.Found &&
            Vector3.Distance(got.Arm.Elbow, elbow) < 1e-5f && Vector3.Distance(got.Arm.Wrist, wrist) < 1e-5f);

        var rig = new PoseRig("no helpers", [.. body.Rig.Bones.Select(b => b.Name is "n_hkata_l" or "n_hhiji_l" or "n_hte_l" ? b with { Name = "_" + b.Name } : b)]);
        Check("the same arm without helper bones", ArmBones.For(rig, "j_te_l") is { ShoulderHelper: -1, ElbowHelper: -1, WristHelper: -1 } bare &&
            ArmPlacer.Solve(bare, hang, ask, new(), 0) == got);
    }

    // An arm nobody drags is asked for without its elbow's room: the same arm to the bit, frame after frame, also once it is swung and let go again.
    static void PlacedWithoutRoom()
    {
        foreach (var (name, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var (with, without) = (new ArmPlaceState(), new ArmPlaceState());
            var (same, none, searched) = (true, true, true);
            for (int i = 0; i < 240; i++)
            {
                var wrist = Vector3.Lerp(hang.Shoulder, start.Wrist, .8f + .3f * MathF.Sin(i * .07f)) + new Vector3(0, .1f * MathF.Sin(i * .11f), 0);
                var hand = Quaternion.Normalize(start.Hand * Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.Sin(i * .05f) * 2));
                ArmAsked ask = new(wrist, hand, start.Off, i is > 80 and < 120 ? 25 : 0);
                var (whole, quick) = (ArmPlacer.Solve(arm, hang, ask, with, 1 / 60f), ArmPlacer.Solve(arm, hang, ask with { Room = false }, without, 1 / 60f));
                same &= whole with { Room = default } == quick with { Room = default };
                if (i <= 80) none &= quick.Room == default;
                if (i is > 80 and < 120) searched &= quick.Room == whole.Room;
            }
            Check($"{name}: placed the same without its elbow's room, which is there while it's swung", same && none && searched);
        }
    }

    static void PlacedCollar()
    {
        var idle = PosingTests.Read.Value.Idle;
        var rest = idle.Rig.RestModel();
        var pivot = new Vector3(.25f, 1.5f, -.5f);
        var rule = new CollarRule(Vector3.UnitY, .5f, .2f, 10, 60, 40);
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(idle, side);
            var outward = Vector3.UnitX * arm.Out;
            var axis = Vector3.Cross(outward, Vector3.UnitY);
            var chest = Quaternion.CreateFromYawPitchRoll(.6f, .3f, -.2f);
            var hang = new ArmHang(chest * rest[arm.Chest].Rotation, idle.Pose[arm.Collar].Rotation, pivot + outward * .125f, .3f, .4f);

            // A 3-4-5 triangle down becomes 3 to .8 before taking half the angle.
            var low = pivot + outward * .375f - Vector3.UnitY * .5f;
            var drop = ArmPlacer.Follow(hang, pivot, low, rule, Quaternion.Identity, 1);
            Check($"a low reach drops the collar only a little {side}", Degrees(drop, Quaternion.CreateFromAxisAngle(axis, -MathF.Atan2(.8f, 3) / 2)) < .001f);

            // Level: ten degrees toward the hand, then ten up about a different axis.
            var level = hang.Shoulder + Vector3.UnitZ * .5f;
            var forward = Quaternion.CreateFromAxisAngle(Vector3.Cross(outward, Vector3.UnitZ), 10 * Degree);
            var wanted = Quaternion.CreateFromAxisAngle(axis, 10 * Degree) * forward;
            var eased = ArmPlacer.Follow(hang, pivot, level, rule, drop, .3f);
            Check($"the rise comes after the capped turn and both ease together {side}", Degrees(eased, Quaternion.Slerp(drop, wanted, .3f)) < .001f);

            var up = new Vector3(0, .8f, .6f);
            var high = hang.Shoulder + up * .5f;
            var raised = ArmPlacer.Follow(hang, pivot, high, rule with { Up = up }, eased, 1);
            Check($"overhead the collar rises with the body {side}", Degrees(raised, Quaternion.CreateFromAxisAngle(Vector3.Cross(outward, up), 50 * Degree)) < .001f);
            var off = ArmPlacer.Follow(hang, pivot, high, rule with { Share = 0 }, raised, .2f);
            Check($"zero help leaves the whole arm alone {side}", off == Quaternion.Identity && ArmPlacer.Turn(hang, pivot, off) == hang);

            var quarter = Quaternion.CreateFromAxisAngle(axis, MathF.PI / 2);
            var moved = ArmPlacer.Turn(hang, pivot, quarter);
            Check($"an authored turn carries the shoulder about the pivot {side}", Vector3.Distance(moved.Shoulder, pivot + Vector3.UnitY * .125f) < 1e-6f &&
                Degrees(moved.Collar, quarter * hang.Collar) < .001f && moved.Chest == hang.Chest && moved.Upper == hang.Upper && moved.Fore == hang.Fore);

            // Half an arm length out, down and ahead gives 4.435 degrees up and 6.075 forward in the clip fit.
            var wrist = pivot + Vector3.Transform(new Vector3(arm.Out, -1, 1) * .35f, chest);
            var fit = ArmPlacer.Turn(hang, pivot, arm.FittedCollar(hang, pivot, wrist));
            var (sinR, cosR) = MathF.SinCos(4.435f * Degree);
            var (sinF, cosF) = MathF.SinCos(6.075f * Degree);
            var way = Vector3.Transform(new Vector3(arm.Out * cosR * cosF, sinR, cosR * sinF), chest);
            Check($"the fitted collar follows the turned chest {side}", Vector3.Distance(Vector3.Transform(Vector3.UnitX, fit.Collar), way) < 1e-5f);

            long bytes = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 100; i++)
            {
                var delta = ArmPlacer.Follow(hang, pivot, level, rule, eased, .3f);
                var at = ArmPlacer.Turn(hang, pivot, delta);
                eased = arm.FittedCollar(at, pivot, wrist);
            }
            bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
            Check($"following and fitting the collar allocate nothing {side}", bytes == 0, $"{bytes} B");
        }
    }

    static void RearStrikes()
    {
        var idle = PosingTests.Read.Value.Idle;
        var rest = idle.Rig.RestModel();
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(idle, side);
            // Turn the whole rig so that behind the chest is in front in model space.
            var turn = Quaternion.CreateFromYawPitchRoll(2.6f, .1f, 0);
            Vector3 Body(Vector3 v) => Vector3.Transform(v, turn);
            var pivot = Body(rest[arm.Collar].Position);
            var hang = new ArmHang(turn * rest[arm.Chest].Rotation, turn * rest[arm.Collar].Rotation,
                Body(rest[arm.Upper].Position), .3f, .3f);
            var rule = new CollarRule(Body(Vector3.UnitY), .12f, .2f, 10, 60, 40);
            var behind = hang.Shoulder + Body(new(-.05f * arm.Out, -.46f, -.47f));
            var rear = ArmPlacer.ForStrike(arm, hang, behind, rule);
            var delta = ArmPlacer.Follow(hang, pivot, behind, rear, Quaternion.Identity, 1);
            var moved = ArmPlacer.Turn(hang, pivot, delta);
            var off = ArmPlacer.ForStrike(arm, hang, behind, rule with { Share = 0 });
            Check($"a rear strike draws the shoulder back a limited way {side}", rear.Share > rule.Share &&
                Degrees(delta, Quaternion.Identity) <= 20.1f && Vector3.Distance(moved.Shoulder, behind) < Vector3.Distance(hang.Shoulder, behind) &&
                ArmPlacer.Follow(hang, pivot, behind, off, delta, 1) == Quaternion.Identity);

            var goal = new PalmGoal(behind, Quaternion.Identity, default, default, 0);
            var away = -arm.Natural(moved.Chest, behind - moved.Shoulder, moved.Upper + moved.Fore);
            var pole = ArmPlacer.StrikePole(arm, moved, goal, away);
            var was = ArmPlacer.Bend(arm, moved, behind, away, arm.Zero.HandRest);
            var now = ArmPlacer.Bend(arm, moved, behind, pole, arm.Zero.HandRest);
            float Roll(PlacedArm posed) => MathF.Abs(arm.UpperRoll(moved.Collar, posed.Arm.Upper)) / Degree;
            Check($"the extended arm has room to untwist at impact {side}",
                Roll(now) < 90 && Roll(now) < Roll(was) && Vector3.Distance(was.Arm.Wrist, now.Arm.Wrist) < 1e-5f,
                $"roll {Roll(was):F1} to {Roll(now):F1} degrees");
            var front = hang.Shoulder + Body(Vector3.UnitZ * .4f);
            Check($"a forward strike and an authored elbow keep their pole {side}",
                ArmPlacer.ForStrike(arm, hang, front, rule) == rule &&
                ArmPlacer.StrikePole(arm, hang, goal with { Point = front }, away) == away &&
                ArmPlacer.StrikePole(arm, hang, goal with { Swing = 20 }, away) == away);
        }
    }

    static void PlacedLikeTheGame()
    {
        // The game's own arm, asked for by its wrist, hand and elbow alone, comes out as the game has it: helpers too.
        var (idle, frame, _) = PosingTests.Read.Value;
        var emote = new PosingTests.Figure(idle.Rig, MotionMath.ModelSpace(idle.Rig, frame));
        foreach (var (name, body, side) in new[] { ("idle", idle, "_l"), ("idle", idle, "_r"), ("emote", emote, "_l"), ("emote", emote, "_r") })
        {
            var arm = Arm(body, side);
            var start = ArmTurns.Of(arm, body.Pose);
            var got = ArmPlacer.Solve(arm, Hang(body, arm), new(start.Wrist, start.Hand, start.Off, 0), new(), 0);
            float[] off = [Degrees(got.Arm.Upper, start.Upper), Degrees(got.Arm.Fore, start.Fore), Degrees(got.Arm.Hand, start.Hand),
                Degrees(got.ShoulderHelper, body.Pose[arm.ShoulderHelper].Rotation), Degrees(got.ElbowHelper, body.Pose[arm.ElbowHelper].Rotation), Degrees(got.WristHelper, body.Pose[arm.WristHelper].Rotation)];
            Check($"the game's own arm comes out again: {name}{side}", off[0] < 2 && off[1] < 2 && off[2] < .05f && off[3] < 20 && off[4] < 6 && off[5] < 12,
                "upper, fore, hand, helpers off by " + string.Join(", ", off.Select(o => o.ToString("F1"))));
        }
    }

    static void PlacedWhereAsked()
    {
        float place = 0, turn = 0, stretch = 0;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var random = new Random(7);
            for (int i = 0; i < 200; i++)
            {
                var way = Vector3.Normalize(new(random.NextSingle() - .5f, random.NextSingle() - .5f, random.NextSingle()));
                var wrist = hang.Shoulder + way * (hang.Upper + hang.Fore) * (.3f + .65f * random.NextSingle());
                var bare = ArmPlacer.Solve(arm, hang, new(wrist, start.Hand, default, 0), new(), 0);
                // A hand turned as a wrist takes it.
                var hand = Quaternion.Normalize(bare.Arm.Fore * arm.Zero.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, (random.NextSingle() - .5f) * 3) * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, random.NextSingle() - .5f));
                var got = ArmPlacer.Solve(arm, hang, new(wrist, hand, default, 0), new(), 0).Arm;
                place = MathF.Max(place, Vector3.Distance(got.Wrist, wrist));
                turn = MathF.Max(turn, Degrees(got.Hand, hand));
                stretch = MathF.Max(stretch, MathF.Abs(Vector3.Distance(got.Elbow, got.Wrist) - hang.Fore) + MathF.Abs(Vector3.Distance(got.Elbow, got.Shoulder) - hang.Upper) +
                    Vector3.Distance(got.Shoulder + Vector3.Transform(new Vector3(hang.Upper, 0, 0), got.Upper), got.Elbow) + Vector3.Distance(got.Elbow + Vector3.Transform(new Vector3(hang.Fore, 0, 0), got.Fore), got.Wrist));
            }
        }
        Check("a hand is where it is asked to be, turned as asked", place < 1e-5f && turn < .06f && stretch < 1e-5f, $"{place * 1000:F4} mm, {turn:F3} degrees, bones {stretch * 1000:F4} mm");
    }

    static void PlacedSwingStops()
    {
        float worst = 0;
        int stopped = 0, free = 0;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var plain = ArmPlacer.Solve(arm, hang, new(start.Wrist, start.Hand, start.Off, 0), new(), 0);
            for (int swing = -180; swing <= 180; swing += 15)
            {
                var got = ArmPlacer.Solve(arm, hang, new(start.Wrist, start.Hand, start.Off, swing), new(), 0);
                worst = MathF.Max(worst, MathF.Max(got.Strain.Shoulder - MathF.Max(1, plain.Strain.Shoulder), got.Strain.Wrist - MathF.Max(1, plain.Strain.Wrist)));
                if (MathF.Abs(MathF.IEEERemainder(got.Swing - swing, 360)) > .1f) stopped++; else free++;
            }
        }
        Check("the user's swing stops where shoulder or wrist would leave their range", worst < .005f && stopped > 20 && free > 60, $"{worst:F4} past at most; {stopped} stopped, {free} as asked");
    }

    static void PlacedSmoothly()
    {
        // The wrist round a circle before the chest while the hand turns right round and the user swings the elbow to and fro.
        foreach (var wild in new[] { false, true })
            PlacedSmoothly(wild);
    }

    static void PlacedSmoothly(bool wild)
    {
        const float seconds = 1 / 60f;
        float elbow = 0, turn = 0, helper = 0, wrist = 0;
        var where = "";
        foreach (var side in new[] { "_l", "_r" })
        {
            var body = PosingTests.Read.Value.Idle;
            var arm = Arm(body, side);
            var (hang, state) = (Hang(body, arm), new ArmPlaceState());
            float reach = hang.Upper + hang.Fore, outward = side == "_l" ? 1 : -1;
            PlacedArm? last = null;
            for (int i = 0; i < 1800; i++)
            {
                var (sin, cos) = MathF.SinCos(i * .02f);
                var at = hang.Shoulder + new Vector3(-outward * (.15f + .3f * cos), .1f + .35f * sin, .55f) * reach;
                var way = new Vector3(outward * .5f, -1, -.3f);
                // Turned about its own fingers, or tumbling: then it is asked to point back along the forearm too.
                var hand = wild ? Quaternion.Normalize(Quaternion.CreateFromYawPitchRoll(.3f * sin, .2f * cos, i * .035f) * body.Pose[arm.Hand].Rotation)
                    : Quaternion.Normalize(ArmPlacer.Solve(arm, hang, new(at, body.Pose[arm.Hand].Rotation, default, 0), new(), 0).Arm.Fore * arm.Zero.HandRest *
                        Quaternion.CreateFromYawPitchRoll(.2f * sin, i * .035f, .4f * cos));
                var got = ArmPlacer.Solve(arm, hang, new(at, hand, way, 70 * MathF.Sin(i * .03f)), state, seconds);
                wrist = MathF.Max(wrist, Vector3.Distance(got.Arm.Wrist, at));
                if (last is { } was)
                {
                    float step = Vector3.Distance(got.Arm.Elbow, was.Arm.Elbow);
                    if (step > elbow) (elbow, where) = (step, $"frame {i}{side}");
                    turn = MathF.Max(turn, Degrees(got.Arm.Hand, was.Arm.Hand));
                    helper = MathF.Max(helper, MathF.Max(Degrees(got.WristHelper, was.WristHelper), Degrees(got.ShoulderHelper, was.ShoulderHelper)));
                }
                last = got;
            }
        }
        Check($"a {(wild ? "tumbling" : "moving")} hand's arm has no jumps", elbow < .05f && turn < 36 && helper < 36 && wrist < 1e-5f, $"elbow {elbow * 1000:F0} mm ({where}), hand {turn:F1}, helpers {helper:F1} degrees a frame at most; wrist {wrist * 1000:F4} mm off");
    }

    /// <summary>Hands led anywhere round the shoulder, past the way the elbow is asked to go and straight up too.</summary>
    static void PlacedAnywhere()
    {
        const float seconds = 1 / 60f;
        foreach (var (name, way) in new[] { ("out and down", new Vector3(.5f, -1, -.3f)), ("down", -Vector3.UnitY), ("by itself", Vector3.Zero) })
        {
            float elbow = 0, helper = 0, place = 0;
            foreach (var side in new[] { "_l", "_r" })
            {
                var body = PosingTests.Read.Value.Idle;
                var arm = Arm(body, side);
                var (start, hang, random) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm), new Random(11));
                var joint = Quaternion.Normalize(Quaternion.Inverse(start.Fore) * start.Hand);
                var toward = way with { X = way.X * (side == "_l" ? 1 : -1) };
                for (int arc = 0; arc < 300; arc++)
                {
                    Vector3 Any() => Vector3.Normalize(new(random.NextSingle() - .5f, random.NextSingle() - .5f, random.NextSingle() - .5f));
                    var (from, axis, far) = (Any(), Any(), (hang.Upper + hang.Fore) * (.5f + .4f * random.NextSingle()));
                    var state = new ArmPlaceState();
                    PlacedArm? last = null;
                    for (int i = 0; i < 150; i++)
                    {
                        var at = hang.Shoulder + Vector3.Transform(from, Quaternion.CreateFromAxisAngle(axis, i * .002f / far * 2)) * far;
                        var hand = Quaternion.Normalize((last?.Arm.Fore ?? start.Fore) * joint);
                        var got = ArmPlacer.Solve(arm, hang, new(at, hand, toward, 0), state, seconds);
                        place = MathF.Max(place, Vector3.Distance(got.Arm.Wrist, at));
                        if (last is { } was)
                        {
                            elbow = MathF.Max(elbow, Vector3.Distance(got.Arm.Elbow, was.Arm.Elbow));
                            helper = MathF.Max(helper, Degrees(Quaternion.Inverse(got.Arm.Upper) * got.ShoulderHelper, Quaternion.Inverse(was.Arm.Upper) * was.ShoulderHelper));
                        }
                        last = got;
                    }
                }
            }
            Check($"a hand led anywhere never throws the elbow or the shoulder's helper: {name}", elbow < .035f && helper < 8 && place < 1e-5f, $"elbow {elbow * 1000:F0} mm, helper {helper:F1} degrees a frame at most; wrist {place * 1000:F4} mm off");
        }
    }

    /// <summary>The swing asked from one end to the other at once goes through its room, not behind.</summary>
    static void PlacedLimitToLimit()
    {
        float worst = 0, widest = 0;
        int wide = 0;
        var body = PosingTests.Read.Value.Idle;
        var random = new Random(5);
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            for (int i = 0; i < 400; i++)
            {
                var way = Vector3.Normalize(new((random.NextSingle() - .5f) * 1.4f, random.NextSingle() * 1.4f - .9f, .3f + random.NextSingle()));
                var wrist = hang.Shoulder + way * (hang.Upper + hang.Fore) * (.5f + .4f * random.NextSingle());
                var bare = ArmPlacer.Solve(arm, hang, new(wrist, body.Pose[arm.Hand].Rotation, default, 0), new(), 0);
                var hand = Quaternion.Normalize(bare.Arm.Fore * arm.Zero.HandRest);
                var state = new ArmPlaceState();
                var first = ArmPlacer.Solve(arm, hang, new(wrist, hand, default, -179), state, 0);
                if (first.Strain.Shoulder > 1.01f || first.Strain.Wrist > 1.01f || first.Room.Out - first.Room.In is < 180 or >= 359) continue;
                wide++;
                widest = MathF.Max(widest, first.Room.Out - first.Room.In);
                for (int frame = 0; frame < 90; frame++)
                {
                    var got = ArmPlacer.Solve(arm, hang, new(wrist, hand, default, 179), state, 1 / 60f);
                    worst = MathF.Max(worst, MathF.Max(got.Strain.Shoulder, got.Strain.Wrist));
                    if (frame == 89) worst = MathF.Max(worst, MathF.Abs(got.Swing - got.Room.Out) > .2f ? 9 : 0);
                }
            }
        }
        Check("from limit to limit the elbow goes through its room", wide > 20 && worst < 1.02f, $"{worst:F3} at most in {wide} rooms over 180 degrees, up to {widest:F0}");
    }

    static void PlacedTrembling()
    {
        var body = PosingTests.Read.Value.Idle;
        float worst = 0;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var fore = ArmPlacer.Solve(arm, hang, new(start.Wrist, start.Hand, start.Off, 0), new(), 0).Arm.Fore;
            foreach (var at in new[] { -168f, -98, 98, 168 })
            {
                var (random, state) = (new Random(3), new ArmPlaceState());
                Quaternion? last = null;
                for (int i = 0; i < 300; i++)
                {
                    var hand = Quaternion.Normalize(fore * arm.Zero.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, (at + random.NextSingle() - .5f) * Degree) * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .3f));
                    var got = ArmPlacer.Solve(arm, hang, new(start.Wrist, hand, start.Off, 0), state, 1 / 60f).Arm.Hand;
                    if (last is { } was) worst = MathF.Max(worst, Degrees(got, was));
                    last = got;
                }
            }
        }
        Check("a hand trembling at the end of its roll only trembles", worst < 1.1f, $"{worst:F2} degrees a frame at most for 1 asked");
    }

    /// <summary>A roll begun past a half turn comes back to the side it can be had on, and one swaying about the half turn stays on its side.</summary>
    static void PlacedPastHalfTurn()
    {
        var body = PosingTests.Read.Value.Idle;
        float off = 0;
        int over = 0;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var fore = ArmPlacer.Solve(arm, hang, new(start.Wrist, start.Hand, start.Off, 0), new(), 0).Arm.Fore;
            Quaternion Hand(float roll) => Quaternion.Normalize(fore * arm.Zero.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, roll * Degree) * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, .3f));
            Quaternion Got(float roll, ArmPlaceState state, float seconds) => ArmPlacer.Solve(arm, hang, new(start.Wrist, Hand(roll), start.Off, 0), state, seconds).Arm.Hand;
            foreach (var way in new[] { -1, 1 })
                foreach (var fps in new[] { 13, 60 })
                {
                    foreach (var first in new[] { 163, 180, 190, 200 })
                    {
                        var state = new ArmPlaceState();
                        for (int i = 0; i < fps; i++)
                            Got(way * first, state, 1f / fps);
                        for (int i = 0; i < 2 * fps; i++)
                            Got(way * 163, state, 1f / fps);
                        off = MathF.Max(off, Degrees(Got(way * 163, state, 1f / fps), Hand(way * 163)));
                    }
                    var swaying = new ArmPlaceState();
                    var last = Got(way * 172, swaying, 1f / fps);
                    for (int i = 1; i < 40 * fps; i++)
                    {
                        var got = Got(way * (180 - 8 * MathF.Cos(i * 2f / fps)), swaying, 1f / fps);
                        if (Degrees(got, last) > 4) over++;
                        last = got;
                    }
                }
        }
        Check("a hand begun past a half turn ends as asked", off < .1f, $"{off:F2} degrees off at most");
        Check("a hand swaying about a half turn stays on its side", over == 0, $"{over} frames going over");
    }

    static void PlacedTrials()
    {
        const float seconds = 1 / 60f;
        var body = PosingTests.Read.Value.Idle;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var fore = ArmPlacer.Bend(arm, hang, start.Wrist, start.Off, arm.Zero.HandRest).Arm.Fore;
            ArmAsked other = new(Vector3.Lerp(hang.Shoulder, start.Wrist, .7f), start.Hand, -start.Off, 90);
            var control = new ArmPlaceState();
            ArmPlaceHistory kept = default;
            bool same = true;
            foreach (int roll in new[] { 172, 179, 181, 190, 163 })
            {
                var hand = Quaternion.Normalize(fore * arm.Zero.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, roll * Degree));
                ArmAsked ask = new(start.Wrist, hand, start.Off, 0);
                var discarded = ArmPlacer.Trial(arm, hang, other, kept, seconds, out var rejected);
                var trial = ArmPlacer.Trial(arm, hang, ask, kept, seconds, out var next);
                same &= discarded.Found && rejected != next && kept == control.History;
                var shown = ArmPlacer.Solve(arm, hang, ask, control, seconds);
                same &= trial.Found && trial == shown && next == control.History;
                // Starting anew here would put the hand on the other side.
                if (roll == 181)
                {
                    var fresh = ArmPlacer.Trial(arm, hang, ask, default, seconds, out _);
                    same &= Degrees(trial.Arm.Hand, fresh.Arm.Hand) > 10;
                }
                kept = next;
            }
            Check($"discarded trials leave the arm and its history unchanged past a half turn {side}", same);
            var missing = ArmPlacer.Trial(arm, hang with { Fore = 0 }, other, kept, seconds, out var after);
            Check($"a missing arm keeps the last frame's history {side}", !missing.Found && after == kept && kept != default);
            control.Reset();
            Check($"reset forgets the whole arm {side}", control.History == default);
        }
    }

    static void PalmAsAsked()
    {
        foreach (var (name, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            bool same = true;
            foreach (var wrist in new[] { start.Wrist, hang.Shoulder + 2 * Vector3.UnitZ, hang.Shoulder })
            {
                var hand = ArmPlacer.Bend(arm, hang, wrist, start.Off, arm.Zero.HandRest).Arm.Hand;
                var offset = new Vector3(.054f, -.012f, .006f);
                PalmGoal goal = new(wrist + Vector3.Transform(offset, hand), hand, offset, start.Off, 0);
                var asked = goal.Point - Vector3.Transform(offset, hand);
                var control = new ArmPlaceState();
                var plain = ArmPlacer.Solve(arm, hang, new(asked, hand, start.Off, 0), control, 0);
                var got = ArmPlacer.Trial(arm, hang, goal, default, 0, out var next);
                same &= ArmPlacer.Wrist(goal) == asked && got.Pose.Found && got.TurnMiss == 0 &&
                    CrowdBench.Digest((got.Pose, next)) == CrowdBench.Digest((plain, control.History));
                if (wrist != start.Wrist)
                    same &= got.Miss > .01f && got.AskedDistance == Vector3.Distance(hang.Shoulder, asked);
            }
            Check($"a palm turned as asked keeps the first arm even at the ends of its reach, {name}", same);
        }
    }

    static void PalmCorrected()
    {
        // A flat bend with the hand straight on the forearm, so we know how far past its limit we ask.
        string[] names = ["j_sebo_c", "j_sako_l", "j_ude_a_l", "j_ude_b_l", "j_te_l"];
        var rig = new PoseRig("flat", [.. names.Select((name, i) => new RigBone(name, (short)(i - 1), MotionTransform.Identity))]);
        var arm = ArmBones.For(rig, "j_te_l")!;
        ArmHang hang = new(Quaternion.Identity, Quaternion.Identity, default, .3f, .3f);
        PalmGoal Goal(float distance, float bend, float offset)
        {
            var wrist = distance * Vector3.UnitX;
            var fore = ArmPlacer.Bend(arm, hang, wrist, Vector3.UnitY, Quaternion.Identity).Arm.Fore;
            var hand = Quaternion.Normalize(fore * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, bend * Degree));
            var along = offset * Vector3.UnitX;
            return new(wrist + Vector3.Transform(along, hand), hand, along, Vector3.UnitY, 0);
        }

        foreach (float bend in new[] { 105, 130 })
        {
            var goal = Goal(.42f, bend, 0);
            var got = ArmPlacer.Trial(arm, hang, goal, default, 0, out var next);
            var control = new ArmPlaceState();
            var plain = ArmPlacer.Solve(arm, hang, new(goal.Point, goal.Hand, goal.Elbow, 0), control, 0);
            Check($"zero palm offset keeps the wrist solve and reports the turn past its limit at {bend} degrees",
                got.Pose.Found && CrowdBench.Digest((got.Pose, next)) == CrowdBench.Digest((plain, control.History)) &&
                MathF.Abs(got.TurnMiss - (bend - ArmPlacer.WristBend)) < .001f);
        }

        foreach (float offset in new[] { .06f, .1f })
        {
            var goal = Goal(.42f, 130, offset);
            var got = ArmPlacer.Trial(arm, hang, goal, default, 0, out _);
            var placed = got.Pose.Arm;
            var actual = placed.Wrist + Vector3.Transform(goal.InHand, placed.Hand);
            var angles = arm.Angles(placed) with { Aside = 0 };
            Check($"a whole correction brings the {(offset == .06f ? "palm" : "knuckle")} to its spot with the wrist limited",
                got.Pose.Found && got.Actual == actual && got.Miss == Vector3.Distance(actual, goal.Point) && got.Miss < .0001f &&
                MathF.Abs(got.AskedDistance - .42f) < 1e-6f && MathF.Abs(placed.Wrist.Length() - .42f) > .01f &&
                MathF.Abs(got.TurnMiss - Degrees(goal.Hand, placed.Hand)) < .001f && got.TurnMiss > 30 &&
                got.Take == ArmLimits.Take(angles) && got.Pose.Strain == ArmLimits.Keep(angles), $"{got.Miss * 1000:F3} mm off");
        }

        // The elbow comes from the side. Only the chosen wrist gets a frame of travel.
        var target = Goal(.42f, 130, .06f);
        var settled = ArmPlacer.Trial(arm, hang, target, default, 0, out _);
        ArmPlacer.Trial(arm, hang, target with { Elbow = Vector3.UnitZ }, default, 0, out var previous);
        var shown = ArmPlacer.Trial(arm, hang, target, previous, 1 / 60f, out var shownNext);
        ArmAsked chosen = new(settled.Pose.Arm.Wrist, target.Hand, target.Elbow, 0);
        var paced = ArmPlacer.Trial(arm, hang, chosen, previous, 1 / 60f, out var pacedNext);
        var actualPoint = shown.Pose.Arm.Wrist + Vector3.Transform(target.InHand, shown.Pose.Arm.Hand);
        Check("only the chosen wrist is paced and the palm measures the arm shown", shown.Pose.Found &&
            Vector3.Distance(shown.Pose.Arm.Elbow, settled.Pose.Arm.Elbow) > .05f && shown.Pose == paced && shownNext == pacedNext &&
            shown.Actual == actualPoint && shown.Miss == Vector3.Distance(actualPoint, target.Point) &&
            MathF.Abs(shown.TurnMiss - Degrees(target.Hand, paced.Arm.Hand)) < .001f &&
            shown.Take == ArmLimits.Take(arm.Angles(paced.Arm) with { Aside = 0 }));

        // Out of reach, the full correction takes the wrist past a half turn. Half of it helps, the next whole step loses again.
        var far = Goal(.65f, 170, .08f);
        ArmAsked ask = new(ArmPlacer.Wrist(far), far.Hand, far.Elbow, 0);
        const float seconds = 1 / 60f;
        var history = new ArmPlaceHistory { Roll = 1 };
        var first = ArmPlacer.Trial(arm, hang, ask, history, seconds, out _);
        var full = far.Point - Vector3.Transform(far.InHand, first.Arm.Hand);
        var half = ArmPlacer.Trial(arm, hang, ask with { Wrist = Vector3.Lerp(ask.Wrist, full, .5f) }, history, seconds, out var kept);
        var best = ArmPlacer.Trial(arm, hang, far, history, seconds, out history);
        Check("a worse palm correction is halved and only the better arm advances",
            best.Pose == half && history == kept && best.Miss is > .04f and < .05f && best.Pose.Arm.Wrist.Length() < .6f &&
            MathF.Abs(best.AskedDistance - .65f) < 1e-6f, $"{best.Miss * 1000:F2} mm off");
        var missing = ArmPlacer.Trial(arm, hang with { Fore = 0 }, far, history, 0, out var after);
        var bad = ArmPlacer.Trial(arm, hang, far with { InHand = new(float.NaN) }, history, 0, out var rejected);
        Check("a failed palm trial keeps the history and any valid asked distance", history != default && !missing.Pose.Found &&
            missing.AskedDistance == best.AskedDistance && !bad.Pose.Found && after == history && rejected == history);

        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++) ArmPlacer.Trial(arm, hang, far, default, 0, out _);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("correcting a palm allocates nothing", bytes == 0, $"{bytes} B");
    }

    static void ShoulderRange()
    {
        var rest = Quaternion.CreateFromYawPitchRoll(.4f, -.2f, .8f);
        JointLimit limit = new(new(-50, 60), new(-70, 40), new(-30, 55));
        float Over(Vector3 angles, float room) => ArmPlacer.ShoulderOver(rest, JointLimits.FromAngles(rest, angles), limit, room);
        foreach (float room in new[] { 15, 5 })
        {
            Check($"the shoulder counts only the worst excess past {room} degrees of room",
                Over(new(60 + room - .01f, -70 - room + .01f, 55 + room - .01f), room) == 0 &&
                MathF.Abs(Over(new(60 + room + .01f, 0, 0), room) - .01f) < .001f &&
                MathF.Abs(Over(new(-50 - room - 1, -70 - room - 3, 55 + room + 2), room) - 3) < .001f &&
                MathF.Abs(Over(new(0, 0, -30 - room - 2), room) - 2) < .001f);
        }
        Check("a missing shoulder is never over its range", ArmPlacer.ShoulderOver(rest, default, limit, 0) == 0);
    }

    static void PosedLinks()
    {
        var body = PosingTests.Read.Value.Idle;
        var rest = body.Rig.RestModel();
        var model = Array.ConvertAll(rest, b => Matrix4x4.CreateFromQuaternion(b.Rotation) * Matrix4x4.CreateTranslation(b.Position));
        var (hip, knee) = (body.At("j_asi_a_l"), body.At("j_asi_b_l"));
        var length = Vector3.Distance(rest[hip].Position, rest[knee].Position);
        // The leg is seated and the parent's scale has already lengthened the offset to the knee.
        model[hip] = Matrix4x4.CreateScale(1.5f, 1, 1) * Matrix4x4.CreateTranslation(rest[hip].Position);
        model[knee].Translation = rest[hip].Position + Vector3.UnitZ * (1.5f * length);
        var other = Matrix4x4.CreateScale(2, .5f, 1) * Matrix4x4.CreateRotationY(.8f) * Matrix4x4.CreateTranslation(1, 0, -2);
        var prepared = ObstacleBody.Prepare(body.Rig);
        var links = new BodyLink[2 * prepared.Capacity];
        int first = prepared.Pose(1, model, Matrix4x4.Identity, links);
        int second = prepared.Pose(2, model, other, links.AsSpan(first));
        Sweep Thigh(int actor) => links.Single(l => l.Part.Actor == actor && l.Area == BodyArea.Thigh && l.Side == BodySide.Left).Shape;
        var (one, two) = (Thigh(1), Thigh(2));
        Check("two bodies keep their own roots, seated thigh and drawn scale", first == prepared.Capacity && second == first &&
            one.A == model[hip].Translation && one.B == model[knee].Translation &&
            Vector3.Distance(two.A, Vector3.Transform(one.A, other)) < 1e-6f && Vector3.Distance(two.B, Vector3.Transform(one.B, other)) < 1e-6f &&
            MathF.Abs(one.RadiusA - .2f * length * 1.5f) < 1e-5f && MathF.Abs(two.RadiusA - 2 * one.RadiusA) < 1e-5f &&
            MathF.Abs(two.RadiusB - 2 * one.RadiusB) < 1e-5f);
        Check("both sides have separate knees, shins and hands", new[] { BodyArea.Knee, BodyArea.Shin, BodyArea.Hand }
            .All(area => links.Where(l => l.Part.Actor == 1 && l.Area == area).Select(l => l.Part).Distinct().Count() == 2));
        var drawn = ArmTurns.Of(Arm(body, "_l"), rest);
        Check("the arm as drawn needs no clearance", ArmPlacer.Penetration(links, 1, BodySide.Left, drawn.Hand, drawn) == 0);
        var lacking = new PoseRig("missing", [.. body.Rig.Bones.Select(b => b.Name is "j_kubi" or "j_ude_b_r" ? b with { Name = "_" + b.Name } : b)]);
        model[knee] = default;
        int count = ObstacleBody.Prepare(lacking).Pose(3, model, Matrix4x4.Identity, links);
        var left = links[..count];
        Check("missing and undrawn bones take out only their own links", count < first && left.All(l => l.Part.Actor == 3 && l.Shape.IsValid) &&
            !left.Any(l => l.Area is BodyArea.Head or BodyArea.Neck || l.Side == BodySide.Right && l.Area is BodyArea.UpperArm or BodyArea.Forearm ||
                           l.Side == BodySide.Left && l.Area is BodyArea.Thigh or BodyArea.Knee) &&
            left.Any(l => l.Area == BodyArea.Thigh) && left.Any(l => l.Area == BodyArea.Forearm));
    }

    static void MeasuredLinks()
    {
        var (input, files) = ShapeTests.Bare();
        var bare = new BodyReader(files.GetValueOrDefault).Read(input);
        var shape = bare.Shape();
        // An extra root puts every shape bone at a different index in the pose.
        var rig = new PoseRig("shifted", [new("extra", -1, MotionTransform.Identity), .. bare.Bones.Select(b =>
            new RigBone(b.Name, (short)(b.Parent + 1), MotionTransform.Identity with
            {
                Position = b.Reference.Translation - (b.Parent < 0 ? default : bare.Bones[b.Parent].Reference.Translation)
            }))]);
        Matrix4x4[] model = [Matrix4x4.Identity, .. bare.Bones.Select(b => b.Reference)];
        model[bare.BoneNamed("j_mune_l") + 1].Translation += new Vector3(.02f, .04f, -.01f);
        var body = ObstacleBody.Prepare(rig, shape);
        var links = new BodyLink[body.Capacity];
        int count = body.Pose(5, model, Matrix4x4.Identity, links);
        Sweep Find(BodyArea area, BodySide side) => links.Single(l => l.Area == area && l.Side == side).Shape;
        var breast = Find(BodyArea.Breast, BodySide.Left);
        var ball = shape.Breast(true)!.At(model.AsSpan(1));
        Check("measured balls keep their weights in another bone order", count == body.Capacity && breast.A == breast.B &&
            Vector3.Distance(breast.A, ball.At) < 1e-6f && MathF.Abs(breast.RadiusA - ball.Radius) < 1e-6f &&
            Vector3.Distance(Find(BodyArea.Butt, BodySide.Right).A, shape.Butt(false)!.Middle.Rest) < 1e-5f);
        var cuts = shape.Limbs.Single(l => l.Area == BodyArea.UpperArm && l.Side == BodySide.Left).Cuts;
        var upper = Find(BodyArea.UpperArm, BodySide.Left);
        static float Radius(BodyCut cut) => (cut.Width + cut.Depth) / 4;
        Check("measured cuts set the taper, waist and neck", MathF.Abs(upper.RadiusA - Radius(cuts[0])) < 1e-6f &&
            MathF.Abs(upper.RadiusB - Radius(cuts[^1])) < 1e-6f &&
            MathF.Abs(Find(BodyArea.Belly, BodySide.Middle).RadiusB - Radius(shape.Waist!)) < 1e-6f &&
            MathF.Abs(Find(BodyArea.Neck, BodySide.Middle).RadiusA - Radius(shape.Neck!)) < 1e-6f);

        var turn = Quaternion.Identity;
        ArmTurns crossing = new(turn, upper.A, turn, new(0, 1.2f, 0), turn, new(-.2f, 1, 0), turn);
        float depth = ArmPlacer.Penetration(links, 5, BodySide.Left, turn, crossing);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++)
        {
            body.Pose(5, model, Matrix4x4.Identity, links);
            ArmPlacer.Penetration(links, 5, BodySide.Left, turn, crossing);
        }
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("posing measured links and checking a crossing arm allocate nothing", depth > .01f && bytes == 0, $"{bytes} B, {depth * 1000:F1} mm in");
    }

    static void ArmDepth()
    {
        var turn = Quaternion.Identity;
        ArmTurns placed = new(turn, new(-.2f, 0, 0), turn, default, turn, new(.3f, 0, 0), turn);
        BodyLink Fore(float y) => new(1, BodyArea.Forearm, BodySide.Left, new(new(0, y, 0), new(.3f, y, 0), .03f, .03f));
        BodyLink Ball(float x, float y) => new(2, BodyArea.Thigh, BodySide.Left, Sweep.Ball(new(x, y, 0), .03f));
        float Depth(ReadOnlySpan<BodyLink> links, bool pending = false, (Part, Vector3, float)? held = null, float? allowance = null) =>
            ArmPlacer.Penetration(links, 1, BodySide.Left, turn, placed, pending, held, allowance);
        var fore = Fore(.2f);
        var close = Ball(.15f, .05f);
        Check("ordinary forearm press is free and the allowance can be set",
            Depth([fore, Ball(.15f, .055f)]) == 0 && MathF.Abs(Depth([fore, close]) - .004f) < 1e-6f && Depth([fore, close], allowance: .011f) == 0);
        Check("only depth beyond the game's own counts, separately against each link",
            Depth([Fore(.08f), close]) == 0 && MathF.Abs(Depth([Fore(.04f), Ball(.15f, .015f)]) - .01f) < 1e-6f &&
            MathF.Abs(Depth([Fore(.08f), close, Ball(.25f, .01f)]) - .044f) < 1e-6f);
        BodyLink other = new(1, BodyArea.Hand, BodySide.Right, close.Shape);
        BodyLink theirs = new(2, BodyArea.Hand, BodySide.Left, close.Shape);
        Check("only a pending arm of one's own is left out", Depth([fore]) == 0 && Depth([fore, other], true) == 0 &&
            Depth([fore, other]) > 0 && Depth([fore, theirs], true) > 0);

        var at = Ball(.3f, 0);
        var held = (at.Part, placed.Wrist, .08f);
        var along = at with { Shape = at.Shape with { A = new(.1f, 0, 0) } };
        Check("the held spot leaves the rest of the same thigh and other bodies in play", Depth([fore, at]) > .05f &&
            Depth([fore, at], held: held) == 0 && Depth([fore, along], held: held) > .05f &&
            Depth([fore, new(3, at.Area, at.Side, at.Shape)], held: held) > .05f);
        var hip = new BodyLink(2, BodyArea.Hips, BodySide.Middle, at.Shape);
        var belly = new BodyLink(2, BodyArea.Belly, BodySide.Middle, at.Shape);
        var onHip = (hip.Part, placed.Wrist, .08f);
        Check("a hand on a hip may touch the belly and thigh only inside the held ball",
            Depth([fore, hip, belly, at], held: onHip) == 0 && Depth([fore, hip, belly, along], held: onHip) > .05f &&
            Depth([fore, hip, belly, at, other], held: onHip) > 0);
        BodyLink upper = new(1, BodyArea.UpperArm, BodySide.Left, fore.Shape);
        Check("the upper arm still counts inside the held ball",
            Depth([upper, Ball(-.1f, 0)], held: (hip.Part, new(-.1f, 0, 0), .08f)) > .049f);
        BodyLink palm = new(1, BodyArea.Hand, BodySide.Left, new(placed.Wrist, new(.4f, 0, 0), .02f, .02f));
        var turned = placed with { Hand = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2) };
        Check("a turned hand carries its knuckle with it", MathF.Abs(ArmPlacer.Penetration([palm, Ball(.3f, .1f)],
            1, BodySide.Left, turn, turned) - .043f) < 1e-5f);
        var taper = fore with { Shape = fore.Shape with { RadiusA = .01f, RadiusB = .06f } };
        var parallel = at with { Shape = new(new(0, .06f, 0), new(.3f, .06f, 0), .02f, .02f) };
        Check("parallel tapered links meet at the thick end only", Depth([taper, parallel]) is > .0139f and < .0141f &&
            Depth([taper, Ball(0, .06f)]) == 0);
    }

    static void OutsideInOrder()
    {
        var a = Sweep.Ball(default, 1);
        var b = Sweep.Ball(new(1.5f, 0, 0), 1);
        var point = .25f * Vector3.UnitX;
        Check("a point is pushed out in the order given", ArmPlacer.Outside(point, Vector3.UnitZ, [a, b]) == .5f * Vector3.UnitX &&
            ArmPlacer.Outside(point, Vector3.UnitZ, [b, a]) == Vector3.UnitX);
        Sweep line = new(default, Vector3.UnitX, .2f, .2f);
        Check("right on the line a point goes out the way given", ArmPlacer.Outside(point, Vector3.UnitZ, [line]) == point + .2f * Vector3.UnitZ &&
            ArmPlacer.Outside(Vector3.UnitY, Vector3.UnitZ, [line]) == Vector3.UnitY);
        var tapered = ArmPlacer.Outside(new(.5f, .15f, 0), Vector3.UnitY, [line with { RadiusA = .1f, RadiusB = .3f }]);
        Check("a point on a taper reaches the tangent of the two end balls",
            MathF.Abs(tapered.Y * MathF.Sqrt(1 - .2f * .2f) - tapered.X * .2f - .1f) < 1e-6f);
    }

    static void ClearAsPlaced()
    {
        int changed = 0, frames = 0;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var model = Array.ConvertAll(body.Pose, b => Matrix4x4.CreateScale(b.Scale) * Matrix4x4.CreateFromQuaternion(b.Rotation) * Matrix4x4.CreateTranslation(b.Position));
            var self = ObstacleBody.Prepare(body.Rig);
            var links = new BodyLink[self.Capacity];
            int count = self.Pose(1, model, Matrix4x4.Identity, links);
            ArmPlaceHistory history = default;
            var offset = new Vector3(.055f, 0, 0);
            PalmGoal goal = new(start.Wrist + Vector3.Transform(offset, start.Hand), start.Hand, offset, start.Off, 0);
            for (int i = 0; i < 3; i++)
            {
                var plain = ArmPlacer.Trial(arm, hang, goal, history, 1 / 60f, out var expected);
                var got = ArmPlacer.Place(arm, hang, goal, history, 1 / 60f, out history, links.AsSpan(0, count), 1, start.Hand,
                    collar: (body.Pose[arm.Collar].Position, 10));
                if (!got.Pose.Found || got.Depth > LimbClear.Sinks || got.CollarDelta != Quaternion.Identity ||
                    CrowdBench.Digest((got.Pose, history)) != CrowdBench.Digest((plain.Pose, expected)))
                    changed++;
                frames++;
            }
        }
        Check("checking an arm where the game put it leaves it unchanged", frames == 30 && changed == 0, $"{changed} of {frames} frames changed");
    }

    static void CloseHolds()
    {
        const float seconds = 1 / 60f;
        var body = PosingTests.Read.Value.Idle;
        var prepared = ObstacleBody.Prepare(body.Rig);
        var links = new BodyLink[2 * prepared.Capacity];
        static Matrix4x4 Matrix(MotionTransform b) =>
            Matrix4x4.CreateScale(b.Scale) * Matrix4x4.CreateFromQuaternion(b.Rotation) * Matrix4x4.CreateTranslation(b.Position);
        int own = prepared.Pose(1, Array.ConvertAll(body.Pose, Matrix), Matrix4x4.Identity, links);
        var partner = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .26f);
        int both = own + prepared.Pose(2, Array.ConvertAll(body.Rig.RestModel(), Matrix), partner, links.AsSpan(own));
        BodyLink Link(int actor, BodyArea area) => links.Single(l => l.Part.Actor == actor && l.Area == area);
        var hip = Link(1, BodyArea.Hips);
        var waist = Link(2, BodyArea.Belly);
        var chest = Link(2, BodyArea.Chest);
        var up = Vector3.UnitY;
        var front = Vector3.UnitZ;
        var root = (hip.Shape.A + hip.Shape.B) / 2 + .02f * up + .05f * front;
        BodyLink shaft = new(1, BodyArea.Groin, BodySide.Middle, new(root, root + .15f * front + .03f * up, .02f, .02f));
        BodyLink[] withShaft = [.. links[..own], shaft];
        var hips = Link(2, BodyArea.Hips);
        var otherRoot = (hips.Shape.A + hips.Shape.B) / 2 + .02f * up - .05f * front;
        BodyLink otherShaft = new(2, BodyArea.Groin, BodySide.Middle, new(otherRoot, otherRoot - .15f * front + .03f * up, .02f, .02f));
        BodyLink[] theirShaft = [.. links[..both], otherShaft];
        var random = new Random(67);
        float Signed() => 2 * random.NextSingle() - 1;
        Vector3 Vary() => new(Signed(), Signed(), Signed());
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            var start = ArmTurns.Of(arm, body.Pose);
            var offset = Vector3.Transform(.6f * (body.Place("j_naka_a" + side) - start.Wrist), Quaternion.Inverse(start.Hand));
            var which = arm.Left ? BodySide.Left : BodySide.Right;
            var collar = (body.Pose[arm.Collar].Position, 10f);
            var outward = arm.Out * Vector3.UnitX;
            var joint = arm.Left ? hip.Shape.A : hip.Shape.B;
            var pair = links.AsSpan(0, both);
            Hold("on the hip", links.AsSpan(0, own), hip, joint, outward, .7f * front - up, outward - .7f * front);
            Hold("shaft from the side", withShaft, shaft, Vector3.Lerp(shaft.Shape.A, shaft.Shape.B, .45f), outward, .2f * front - up, outward);
            Hold("on a partner's waist", pair, waist, waist.Shape.B, outward, front - .5f * up, outward - .6f * up);
            var back = Vector3.Lerp(chest.Shape.A, chest.Shape.B, .5f);
            var hug = Hold("a hug", pair, chest, back, .6f * outward + front, -outward, outward - .5f * up);
            Nearby("a partner's shaft", theirShaft, otherShaft, new(Vector3.Lerp(otherShaft.Shape.A, otherShaft.Shape.B, .45f) + .02f * outward,
                ArmRig.Basis(-up, -front), offset, outward, 0));

            // Reach higher up the same back and the forearm crosses the partner's upper arm outside the ball.
            var higher = hug with { Point = hug.Point + (chest.Shape.B - back) };
            var held = (chest.Part, higher.Point, .08f);
            var before = ArmPlacer.Trial(arm, hang, higher, default, seconds, out _);
            var fore = links.Single(l => l.Part.Actor == 1 && l.Area == BodyArea.Forearm && l.Side == which);
            var upper = links.Single(l => l.Part.Actor == 2 && l.Area == BodyArea.UpperArm && l.Side != which);
            float crossing = ArmPlacer.Penetration([fore, upper], 1, which, start.Hand, before.Pose.Arm, held: held);
            var after = ArmPlacer.Place(arm, hang, higher, default, seconds, out _, pair, 1, start.Hand, held: held, collar: collar);
            Check($"a higher hug {side} clears the other arm without moving the hand", crossing > .01f && after.Depth <= LimbClear.Sinks &&
                after.Pose.Found && after.Miss < .0001f && after.TurnMiss == 0 && after.Pose.Arm.Elbow != before.Pose.Arm.Elbow,
                $"{crossing * 1000:F1} to {after.Depth * 1000:F1} mm");

            PalmGoal Hold(string name, ReadOnlySpan<BodyLink> obstacles, BodyLink link, Vector3 centre, Vector3 normal, Vector3 fingers, Vector3 elbow)
            {
                normal = Vector3.Normalize(normal);
                fingers = Vector3.Normalize(fingers - normal * Vector3.Dot(normal, fingers));
                var hand = ArmRig.Basis(fingers, Vector3.Cross(arm.Out * normal, fingers));
                var point = centre + normal * link.Shape.RadiusB;
                var goal = new PalmGoal(point, hand, offset, elbow, 0);
                Nearby(name, obstacles, link, goal);
                var control = new ArmPlaceState();
                ArmPlaceHistory history = default;
                bool same = true;
                float depth = 0, left = 0;
                long bytes = 0;
                for (int i = 0; i < 3; i++)
                {
                    var plain = ArmPlacer.Solve(arm, hang, new(ArmPlacer.Wrist(goal), hand, elbow, 0), control, seconds);
                    long had = GC.GetAllocatedBytesForCurrentThread();
                    var got = ArmPlacer.Place(arm, hang, goal, history, seconds, out history, obstacles, 1, start.Hand,
                        held: (link.Part, point, .08f), collar: collar);
                    bytes += GC.GetAllocatedBytesForCurrentThread() - had;
                    depth = ArmPlacer.Penetration(obstacles, 1, which, start.Hand, plain.Arm);
                    left = MathF.Max(left, got.Depth);
                    same &= plain.Found && plain.Strain.Most <= 1 && Vector3.Distance(start.Wrist, plain.Arm.Wrist) > .05f &&
                        depth > LimbClear.Sinks && got.Miss < .0001f && got.TurnMiss == 0 && got.CollarDelta == Quaternion.Identity &&
                        CrowdBench.Digest((got.Pose, history)) == CrowdBench.Digest((plain, control.History));
                }
                Check($"close hold {side} {name} keeps the ordinary arm and its history", same && left <= LimbClear.Sinks && bytes == 0,
                    $"{depth * 1000:F1} mm at contact, {left * 1000:F1} mm left, {bytes} B");
                return goal;
            }

            void Nearby(string name, ReadOnlySpan<BodyLink> obstacles, BodyLink link, PalmGoal centre)
            {
                int comfortable = 0, touching = 0, changed = 0;
                float moved = 0;
                for (int i = 0; i < 1500 && comfortable < 75; i++)
                {
                    var ask = centre with { Point = centre.Point + .04f * Vary(), Elbow = centre.Elbow + .8f * Vary() };
                    var plain = ArmPlacer.Trial(arm, hang, ask, default, seconds, out var expected);
                    if (!plain.Pose.Found || plain.Pose.Strain.Most > 1 || plain.Miss > .0001f || plain.TurnMiss != 0) continue;
                    var spot = (link.Part, ask.Point, .08f);
                    var depth = ArmPlacer.Penetration(obstacles, 1, which, start.Hand, plain.Pose.Arm, held: spot);
                    if (depth >= .01f) continue;
                    comfortable++;
                    if (depth > LimbClear.Sinks) touching++;
                    var got = ArmPlacer.Place(arm, hang, ask, default, seconds, out var next, obstacles, 1, start.Hand, held: spot, collar: collar);
                    if (got.Pose != plain.Pose || next != expected || got.Depth != depth || got.CollarDelta != Quaternion.Identity) changed++;
                    moved = MathF.Max(moved, Vector3.Distance(got.Pose.Arm.Elbow, plain.Pose.Arm.Elbow));
                }
                Check($"light contact {side} {name} keeps the ordinary arm", comfortable == 75 && touching > 0 && changed == 0,
                    $"{touching} touching, {changed} of {comfortable} changed, elbow moved {moved * 1000:F2} mm");
            }
        }
    }

    // The upper arm points along X, the forearm straight down. The animated arm hung below the reach.
    static (ArmBones Arm, ArmHang Hang, PalmGoal Goal, BodyLink Fore) Crossing()
    {
        string[] names = ["j_sebo_c", "j_sako_l", "j_ude_a_l", "j_ude_b_l", "j_te_l"];
        var rig = new PoseRig("crossing", [.. names.Select((name, i) => new RigBone(name, (short)(i - 1), MotionTransform.Identity))]);
        var arm = ArmBones.For(rig, "j_te_l")!;
        ArmHang hang = new(Quaternion.Identity, Quaternion.Identity, new(.14f, 0, 0), .3f, .3f);
        var hand = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathF.PI / 2);
        PalmGoal goal = new(new(.44f, -.36f, 0), hand, new(.06f, 0, 0), Vector3.UnitY, 0);
        BodyLink fore = new(1, BodyArea.Forearm, BodySide.Left, new(new(.14f, -.3f, 0), new(.14f, -.6f, 0), .02f, .02f));
        return (arm, hang, goal, fore);
    }

    static BodyLink Block(Vector3 at, float radius) => new(2, BodyArea.Chest, BodySide.Middle, Sweep.Ball(at, radius));

    static void AtContact()
    {
        const float seconds = 1 / 60f;
        var (arm, hang, goal, fore) = Crossing();
        var plain = ArmPlacer.Trial(arm, hang, goal, default, seconds, out var seed);
        var elbow = plain.Pose.Arm.Elbow;
        BodyLink upper = new(1, BodyArea.UpperArm, BodySide.Left, new(new(.14f, -.08f, 0), new(.14f, -.3f, 0), .01f, .01f));
        foreach (bool collar in new[] { false, true })
        {
            string joint = collar ? "collar" : "elbow";
            BodyLink[] links = [collar ? upper : fore, default];
            PalmPlacement Place(float depth, ArmPlaceHistory history, out ArmPlaceHistory next, float swing = 0)
            {
                links[1] = collar ? Block(hang.Shoulder, depth) : Block(elbow + (.046f - depth) * Vector3.UnitZ, .032f);
                return ArmPlacer.Place(arm, hang, goal with { Swing = swing }, history, seconds, out next, links, 1, goal.Hand, collar: (default, 10));
            }

            // Fresh history exposes any step at the edge, even where pacing would hide it.
            bool same = true, steady = true;
            var origin = collar ? hang.Shoulder : elbow;
            var last = origin;
            float jump = 0;
            for (int i = -10; i <= 50; i++)
            {
                float depth = .01f + .0001f * i;
                var got = Place(depth, default, out var next);
                var jointAt = collar ? got.Pose.Arm.Shoulder : got.Pose.Arm.Elbow;
                if (i < 0) same &= got.Pose == plain.Pose && next == seed && MathF.Abs(got.Depth - depth) < 1e-6f;
                steady &= Place(depth, next, out _).Pose.Arm == got.Pose.Arm;
                jump = MathF.Max(jump, Vector3.Distance(jointAt, last));
                last = jointAt;
            }
            float travel = Vector3.Distance(last, origin);
            Check($"the {joint} starts clearing smoothly past 10 mm", same && steady && travel > .01f && jump < .001f,
                $"largest step {jump * 1000:F3} mm, total {travel * 1000:F2} mm, steady {steady}");

            var clear = Place(.016f, default, out var history);
            float wave = 0, left = clear.Depth;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 120; i++)
            {
                var got = Place(.01f + .003f * MathF.Sin(i * MathF.PI / 20), history, out history);
                wave = MathF.Max(wave, Vector3.Distance(clear.Pose.Arm.Elbow, got.Pose.Arm.Elbow));
                left = MathF.Max(left, got.Depth);
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            for (int i = 0; i < 24; i++) Place(.004f, history, out history);
            Check($"a clear {joint} stays out through a 3 mm sway and lets go when clear unaided",
                left <= LimbClear.Sinks && wave < .0001f && history == seed && bytes == 0,
                $"elbow moved {wave * 1000:F3} mm, {left * 1000:F2} mm in, {bytes} B");

            if (!collar)
            {
                var manual = Place(.009f, default, out history, clear.Pose.Swing);
                var released = Place(.009f, history, out _);
                Check("light contact lets a user-set elbow unwind", manual.Depth <= LimbClear.Sinks &&
                    MathF.Abs(released.Pose.Swing) < MathF.Abs(manual.Pose.Swing));
            }
        }
    }

    static void ElbowAround()
    {
        const float seconds = 1 / 60f;
        var (arm, hang, goal, fore) = Crossing();
        var plain = ArmPlacer.Trial(arm, hang, goal, default, seconds, out var seed);
        var start = plain.Pose.Arm;
        var stop = Block(start.Elbow, .032f);
        BodyLink[] links = [fore, stop];
        var got = ArmPlacer.Place(arm, hang, goal, default, seconds, out var next, links, 1, goal.Hand, collar: (default, 10));
        var control = ArmPlacer.Trial(arm, hang, goal with { Swing = got.Pose.Swing }, default, seconds, out var expected);
        var depth = ArmPlacer.Penetration(links, 1, BodySide.Left, goal.Hand, got.Pose.Arm);
        Check("a crossing elbow clears by a small swing before the collar moves", got.Depth == depth && depth <= LimbClear.Sinks &&
            MathF.Abs(got.Pose.Swing) is > 10 and < 14 && got.CollarDelta == Quaternion.Identity &&
            got.Pose.Arm.Wrist == start.Wrist && got.Pose.Arm.Hand == start.Hand && got.Actual == plain.Actual &&
            got.Pose == control.Pose && next.Clearing && next with { Clearing = false } == expected, $"{got.Pose.Swing:F2} degrees, {depth * 1000:F2} mm in");

        var set = goal with { Swing = 5 };
        var locked = ArmPlacer.Place(arm, hang, set, default, seconds, out next, links, 1, goal.Hand, collar: (default, 10));
        var asked = ArmPlacer.Trial(arm, hang, set, default, seconds, out expected);
        Check("a user-set elbow is left where it was put even when blocked", locked.Depth > .01f && locked.Pose == asked.Pose &&
            next == expected && locked.CollarDelta == Quaternion.Identity);

        var wall = Block(start.Swung(arm, 5).Elbow, .05f);
        var away = ArmPlacer.Place(arm, hang, goal, default, seconds, out _, [fore, stop, wall], 1, goal.Hand);
        Check("a deeper crossing on the way out sends the elbow the other way", away.Pose.Swing < -5 && away.Depth <= LimbClear.Sinks);
        var trapped = ArmPlacer.Place(arm, hang, goal, default, seconds, out next, [fore, Block(start.Wrist, .05f)], 1, goal.Hand, collar: (default, 10));
        Check("a trapped wrist keeps the plain arm and remembers the obstruction", trapped.Depth > .06f &&
            trapped.Pose == plain.Pose && trapped.CollarDelta == Quaternion.Identity && next.Blocked.HasValue && next with { Blocked = null } == seed);
        var far = goal with { Point = hang.Shoulder + 2 * Vector3.UnitX, InHand = default, Hand = Quaternion.Identity };
        var reach = ArmPlacer.Trial(arm, hang, far, default, seconds, out expected);
        var straight = ArmPlacer.Place(arm, hang, far, default, seconds, out next, [fore, Block(reach.Pose.Arm.Elbow, .02f)], 1, goal.Hand);
        Check("a straight blocked arm reports the miss without twisting or retreating", straight.Pose == reach.Pose && next with { Blocked = null } == expected &&
            straight.Depth > .01f && straight.Miss == reach.Miss && straight.Miss > 1);
        var graze = Block(start.Wrist + new Vector3(.018f, .04f, 0), .006f);
        var kept = ArmPlacer.Place(arm, hang, goal, default, seconds, out _, [fore, graze], 1, goal.Hand);
        Check("a graze by the wrist isn't worth taking the elbow far round", kept.Depth > LimbClear.Sinks && kept.Pose == plain.Pose &&
            ArmPlacer.Penetration([fore, graze], 1, BodySide.Left, goal.Hand, start.Swung(arm, 35)) == 0, $"{kept.Pose.Swing:F2} degrees");

        bool steady = true;
        float last = 0;
        var history = seed;
        for (int i = 0; i < 24; i++)
        {
            links[1] = Block(start.Elbow + Vector3.UnitZ * (i % 2 == 0 ? .0005f : -.0005f), .032f);
            var step = ArmPlacer.Place(arm, hang, goal, history, seconds, out history, links, 1, goal.Hand);
            steady &= MathF.Abs(step.Pose.Swing - last) <= 2.001f && step.Pose.Swing * last >= 0 &&
                step.Depth == ArmPlacer.Penetration(links, 1, BodySide.Left, goal.Hand, step.Pose.Arm) &&
                (i < 6 || step.Depth <= LimbClear.Sinks);
            last = step.Pose.Swing;
        }
        Check("a moving obstacle keeps the elbow on its side at its own pace", steady && MathF.Abs(last) > 10, $"{last:F2} degrees");
        var sway = goal with { Point = goal.Point + .003f * Vector3.UnitZ };
        var moving = ArmPlacer.Place(arm, hang, sway, seed, seconds, out _, links, 1, goal.Hand);
        Check("a paced swing keeps a moving hand on its spot", moving.Pose.Swing != 0 && moving.Miss < 1e-6f && moving.TurnMiss == 0,
            $"{moving.Miss * 1000:F3} mm off");
        var jump = goal with { Point = goal.Point + new Vector3(-.2f, .15f, -.3f) };
        var free = ArmPlacer.Trial(arm, hang, jump, history, seconds, out expected);
        var after = ArmPlacer.Place(arm, hang, jump, history, seconds, out next, [fore], 1, goal.Hand);
        Check("a new clear target lets the swing unwind with the ordinary solve",
            after == free && next == expected && MathF.Abs(after.Pose.Swing) < MathF.Abs(last));

        var clock = System.Diagnostics.Stopwatch.StartNew();
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++)
            ArmPlacer.Place(arm, hang, goal, seed, seconds, out _, links, 1, goal.Hand);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("searching for a clear elbow allocates nothing", bytes == 0, $"{bytes} B, {clock.Elapsed.TotalMilliseconds * 10:F1} us a search");
    }

    static void CollarAround()
    {
        var (arm, hang, goal, _) = Crossing();
        Vector3 pivot = new(.1f, .2f, -.3f);
        hang = hang with { Shoulder = hang.Shoulder + pivot };
        goal = goal with { Point = goal.Point + pivot };
        BodyLink upper = new(1, BodyArea.UpperArm, BodySide.Left, new(pivot + new Vector3(.14f, -.08f, 0), pivot + new Vector3(.14f, -.3f, 0), .01f, .01f));
        BodyLink[] links = [upper, Block(hang.Shoulder, .016f)];
        var plain = ArmPlacer.Place(arm, hang, goal, default, 0, out var seed, links, 1, goal.Hand, collar: (pivot, 0));
        var fit = ArmPlacer.Place(arm, hang, goal, default, 0, out var next, links, 1, goal.Hand, collar: (pivot, 7));
        float angle = Degrees(Quaternion.Identity, fit.CollarDelta);
        Check("only the fitted collar can take the shoulder clear, within the help given", plain.Depth > .01f && plain.CollarDelta == Quaternion.Identity &&
            fit.Depth <= LimbClear.Sinks && angle is > 4 and <= 7.001f && next.Fit == fit.CollarDelta &&
            fit.Pose.Arm.Shoulder == ArmPlacer.Turn(hang, pivot, fit.CollarDelta).Shoulder &&
            fit.AskedDistance == plain.AskedDistance && fit.Miss < 1e-6f && fit.TurnMiss == 0, $"{angle:F2} degrees, {fit.Depth * 1000:F2} mm in");
        var step = ArmPlacer.Place(arm, hang, goal, seed, 1 / 60f, out _, links, 1, goal.Hand, collar: (pivot, 7));
        Check("the first collar step is paced and measured where shown",
            MathF.Abs(Degrees(Quaternion.Identity, step.CollarDelta) - .5f) < .001f && step.Depth < plain.Depth &&
            step.Depth == ArmPlacer.Penetration(links, 1, BodySide.Left, goal.Hand, step.Pose.Arm));

        // The shorter frame leaves the returning shoulder just over a millimetre deeper than the plain arm.
        var toward = Vector3.Normalize(fit.Pose.Arm.Shoulder - hang.Shoulder);
        BodyLink[] crossing = [upper, Block(hang.Shoulder + .026f * toward, .026f), Block(plain.Pose.Arm.Elbow, .013f)];
        var clear = ArmPlacer.Place(arm, hang, goal, default, 0, out _, crossing, 1, goal.Hand, collar: (pivot, 7));
        float depth = ArmPlacer.Penetration(crossing, 1, BodySide.Left, goal.Hand, plain.Pose.Arm);
        var allowed = ArmPlacer.Place(arm, hang, goal, next, 1 / 60f, out _, crossing, 1, goal.Hand, collar: (pivot, 7));
        Check("a swing can start within a millimetre of the ordinary depth", allowed.Pose.Swing != 0 &&
            allowed.Depth > depth && allowed.Depth <= depth + LimbClear.Sinks, $"{(allowed.Depth - depth) * 1000:F2} mm deeper");
        var refused = ArmPlacer.Place(arm, hang, goal, next, 1 / 120f, out _, crossing, 1, goal.Hand, collar: (pivot, 7));
        Check("a refused swing still eases the collar out", clear.Pose.Swing != 0 && clear.Depth <= LimbClear.Sinks &&
            refused.Pose.Swing == 0 && refused.Depth > depth + LimbClear.Sinks && MathF.Abs(Degrees(fit.CollarDelta, refused.CollarDelta) - .25f) < .001f,
            $"{clear.Pose.Swing:F2} degrees clear, {refused.Pose.Swing:F2} shown, {refused.Depth * 1000:F2} mm in");

        foreach (var (why, obstacles, swing, most) in new (string, BodyLink[], float, float?)[]
        {
            ("the links are gone", [], 0, 7),
            ("the user sets the elbow", links, 10, 7),
            ("nothing clears", [upper, Block(hang.Shoulder, .05f)], 0, 7),
            ("the collar is disabled", links, 0, 0),
            ("the pivot is no longer supplied", [], 0, null),
        })
        {
            var history = next;
            var last = fit.CollarDelta;
            float worst = 0;
            bool same = true;
            for (int i = 0; i < 18; i++)
            {
                var shown = ArmPlacer.Place(arm, hang, goal with { Swing = swing }, history, 1 / 60f, out history,
                    obstacles, 1, goal.Hand, collar: most.HasValue ? (pivot, most.Value) : null);
                worst = MathF.Max(worst, Degrees(last, shown.CollarDelta));
                same &= shown.Pose.Found && shown.Pose.Arm.Shoulder == ArmPlacer.Turn(hang, pivot, shown.CollarDelta).Shoulder &&
                    shown.Depth == ArmPlacer.Penetration(obstacles, 1, BodySide.Left, goal.Hand, shown.Pose.Arm) &&
                    Degrees(Quaternion.Identity, shown.CollarDelta) <= MathF.Max(0, angle - (i + 1) * .5f) + .001f;
                last = shown.CollarDelta;
            }
            Check($"the collar eases out when {why}", same && worst <= .501f && last == Quaternion.Identity && history.Fit == default,
                $"{worst:F2} degrees a frame");
        }
    }

    static void SwingTravel()
    {
        var (arm, hang, goal, fore) = Crossing();
        var hand = goal.Hand * Quaternion.CreateFromAxisAngle(Vector3.UnitX, .65f);
        goal = goal with { Hand = hand };
        var plain = ArmPlacer.Trial(arm, hang, goal, default, 0, out _);
        BodyLink[] links = [fore, Block(plain.Pose.Arm.Elbow, .06f)];
        var one = ArmPlacer.Trial(arm, hang, goal with { Swing = 21 }, default, 0, out _);
        var two = ArmPlacer.Trial(arm, hang, goal with { Swing = -21 }, default, 0, out _);
        // Start on the side that costs more strain. Both arms are comfortable, but one is further away.
        float side = one.Take.Most > two.Take.Most ? 1 : -1;
        ArmPlacer.Trial(arm, hang, goal with { Swing = side * 5 }, default, 0, out var previous);
        var step = ArmPlacer.Place(arm, hang, goal, previous, .1f, out var next, links, 1, hand);
        var got = ArmPlacer.Place(arm, hang, goal, next, .1f, out _, links, 1, hand);
        Check("a little less strain does not send the elbow to the far side", MathF.Abs(one.Take.Most - two.Take.Most) > .05f &&
            step.Pose.Swing * side > 5 && got.Pose.Swing * side > 15 && got.Depth <= LimbClear.Sinks,
            $"strain {one.Take.Most:F2} and {two.Take.Most:F2}, from {side * 5} to {got.Pose.Swing:F2} degrees");
    }

    static void BlockedAgain()
    {
        var (arm, hang, goal, fore) = Crossing();
        var plain = ArmPlacer.Trial(arm, hang, goal, default, 0, out var seed);
        BodyLink[] links = [fore, Block(plain.Pose.Arm.Wrist, .05f)];
        ArmPlaceHistory kept = seed;
        PalmPlacement Place(ArmPlaceHistory history) =>
            ArmPlacer.Place(arm, hang, goal, history, 1 / 60f, out kept, links, 1, goal.Hand, collar: (default, 10));
        for (int i = 0; i < 4; i++) Place(kept);
        long fresh = 0, again = 0;
        bool same = true;
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++)
        {
            long start = System.Diagnostics.Stopwatch.GetTimestamp();
            var first = Place(seed);
            long middle = System.Diagnostics.Stopwatch.GetTimestamp();
            var second = Place(kept);
            again += System.Diagnostics.Stopwatch.GetTimestamp() - middle;
            fresh += middle - start;
            same &= first == second && second.Depth > .05f;
        }
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        links[1] = Block(plain.Pose.Arm.Elbow, .032f);
        var moved = Place(kept);
        Check("the same blocked arm skips the search until a link moves", same && bytes == 0 && again * 2 < fresh &&
            MathF.Abs(moved.Pose.Swing) > 1, $"repeat {100.0 * again / fresh:F0}% of fresh, {bytes} B, then {moved.Pose.Swing:F2} degrees");
    }

    static void PlacedHolds()
    {
        const float seconds = 1 / 60f;
        var body = PosingTests.Read.Value.Idle;
        var prepared = ObstacleBody.Prepare(body.Rig);
        var model = Array.ConvertAll(body.Pose, b => Matrix4x4.CreateScale(b.Scale) * Matrix4x4.CreateFromQuaternion(b.Rotation) * Matrix4x4.CreateTranslation(b.Position));
        var links = new BodyLink[2 * prepared.Capacity];
        int own = prepared.Pose(1, model, Matrix4x4.Identity, links);
        var random = new Random(39);
        float Signed() => 2 * random.NextSingle() - 1;
        foreach (bool partner in new[] { false, true })
        {
            int repaired = 0, blocked = 0, limited = 0, changed = 0;
            float wrist = 0, palm = 0, elbow = 0, shoulder = 0, turn = 0, swing = 0, range = 0;
            for (int i = 0; i < 200; i++)
            {
                var arm = Arm(body, i % 2 == 0 ? "_l" : "_r");
                var hang = Hang(body, arm);
                var drawn = body.Pose[arm.Hand].Rotation;
                var point = body.Place("j_sebo_b") + new Vector3(.14f * Signed(), .16f * Signed(), partner ? .27f + .08f * Signed() : .08f * Signed());
                var offset = new Vector3(.055f, 0, 0);
                var pole = new Vector3(arm.Out * Signed(), Signed(), Signed());
                var straight = ArmPlacer.Bend(arm, hang, point, pole, arm.Zero.HandRest);
                var hand = straight.Arm.Hand * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, i % 5 == 0 ? 2 : .4f * Signed());
                var goal = new PalmGoal(point, hand, offset, pole, 0);
                var drift = .003f * Vector3.Normalize(new Vector3(Signed(), Signed(), Signed()));
                ArmPlaceHistory history = default;
                PalmPlacement last = default;
                float min = 180, max = -180;
                for (int frame = 0; frame < 17; frame++)
                {
                    int by = frame < 5 ? 0 : (frame % 4) switch { 1 => 1, 3 => -1, _ => 0 };
                    var ask = goal with { Point = point + by * drift };
                    int count = own;
                    if (partner)
                    {
                        var other = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(new Vector3(-.06f, 0, .28f) + by * drift);
                        count += prepared.Pose(2, model, other, links.AsSpan(own));
                    }
                    var got = ArmPlacer.Place(arm, hang, ask, history, seconds, out history, links.AsSpan(0, count), 1, drawn,
                        held: (new Part(partner ? 2 : 1, (int)BodyArea.Belly), ask.Point, .08f), collar: (body.Pose[arm.Collar].Position, 10));
                    var (a, b) = (last.Pose.Arm, got.Pose.Arm);
                    if (!got.Pose.Found) changed++;
                    if (frame == 0)
                    {
                        if (got.Depth > LimbClear.Sinks) blocked++;
                        if (got.TurnMiss > 1) limited++;
                        if (got.Pose.Swing != 0 || got.CollarDelta != Quaternion.Identity) repaired++;
                    }
                    else if (frame < 5)
                    {
                        if (a != b)
                            changed++;
                    }
                    else
                    {
                        wrist = MathF.Max(wrist, Vector3.Distance(a.Wrist, b.Wrist));
                        palm = MathF.Max(palm, Vector3.Distance(last.Actual, got.Actual));
                        elbow = MathF.Max(elbow, Vector3.Distance(a.Elbow, b.Elbow));
                        shoulder = MathF.Max(shoulder, Vector3.Distance(a.Shoulder, b.Shoulder));
                        turn = MathF.Max(turn, Degrees(a.Hand, b.Hand));
                        swing = MathF.Max(swing, MathF.Abs(last.Pose.Swing - got.Pose.Swing));
                    }
                    min = MathF.Min(min, got.Pose.Swing);
                    max = MathF.Max(max, got.Pose.Swing);
                    last = got;
                }
                range = MathF.Max(range, max - min);
            }
            string who = partner ? "a partner" : "oneself";
            Check($"200 fixed holds on {who} stay still", changed == 0 && blocked > 0 && limited > 0 && repaired > 0,
                $"{changed} changed, {blocked} blocked, {limited} limited, {repaired} repaired");
            Check($"200 holds on {who} moving 3 mm a frame", wrist <= .006f && palm <= .006f && elbow <= .012f &&
                shoulder <= .001f && turn <= 5 && swing <= 2.001f && range <= 8,
                $"wrist {wrist * 1000:F2}, palm {palm * 1000:F2}, elbow {elbow * 1000:F2}, shoulder {shoulder * 1000:F2} mm, hand {turn:F2}, swing {swing:F2} degrees, range {range:F2}");
        }
    }

    static void CrossingHolds()
    {
        const float seconds = 1 / 60f;
        var body = PosingTests.Read.Value.Idle;
        var prepared = ObstacleBody.Prepare(body.Rig);
        var model = Array.ConvertAll(body.Pose, b => Matrix4x4.CreateScale(b.Scale) * Matrix4x4.CreateFromQuaternion(b.Rotation) * Matrix4x4.CreateTranslation(b.Position));
        var links = new BodyLink[2 * prepared.Capacity];
        int own = prepared.Pose(1, model, Matrix4x4.Identity, links);
        var other = Matrix4x4.CreateRotationY(MathF.PI) * Matrix4x4.CreateTranslation(0, 0, .3f);
        int both = own + prepared.Pose(2, model, other, links.AsSpan(own));
        var arm = Arm(body, "_l");
        var hang = Hang(body, arm);
        var drawn = body.Pose[arm.Hand].Rotation;
        var pivot = body.Pose[arm.Collar].Position;
        var neck = links.Single(l => l.Area == BodyArea.Neck && l.Part.Actor == 2);
        var hip = links.Single(l => l.Area == BodyArea.Hips && l.Part.Actor == 1);

        PalmGoal Hold(Vector3 point, Vector3 pole) =>
            new(point, ArmPlacer.Bend(arm, hang, point, pole, arm.Zero.HandRest).Arm.Hand, new(.055f, 0, 0), pole, 0);
        PalmPlacement Place(BodyLink link, PalmGoal goal, ArmPlaceHistory last, out ArmPlaceHistory next) =>
            ArmPlacer.Place(arm, hang, goal, last, seconds, out next, links.AsSpan(0, link.Part.Actor == 1 ? own : both), 1, drawn,
                held: (link.Part, goal.Point, .08f), collar: (pivot, 10));

        // A clear path round the neck has a shallow rise at the start, both with and without collar help.
        foreach (var goal in new[]
        {
            Hold(neck.Shape.A + new Vector3(-.072f, -.013f, .034f), new(-.052f, .291f, -.43f)),
            Hold(neck.Shape.A + new Vector3(-.013f, .047f, -.068f), new(-.918f, -.126f, .137f))
        })
        {
            var plain = ArmPlacer.Trial(arm, hang, goal, default, 0, out var history);
            float depth = ArmPlacer.Penetration(links.AsSpan(0, both), 1, BodySide.Left, drawn, plain.Pose.Arm, held: (neck.Part, goal.Point, .08f));
            var clear = Place(neck, goal, default, out _);
            var jump = Place(neck, goal with { Hand = goal.Hand * new Quaternion(0, 1, 0, 0) }, default, out var switched);
            var step = Place(neck, goal, history, out history);
            float peak = step.Depth;
            var shown = step;
            for (int i = 0; i < 180; i++)
            {
                shown = Place(neck, goal, history, out history);
                jump = Place(neck, goal, switched, out switched);
                peak = MathF.Max(peak, shown.Depth);
            }
            Check($"a neck hold clears from inside and after a half turn, collar {Degrees(clear.CollarDelta, Quaternion.Identity):F1} degrees",
                depth > .019f && clear.Depth <= LimbClear.Sinks && step.Depth > depth && peak <= depth + LimbClear.Sinks &&
                shown.Depth <= LimbClear.Sinks && jump.Depth <= LimbClear.Sinks && shown.TurnMiss == 0 && jump.TurnMiss == 0 &&
                shown.Miss < .0001f && jump.Miss < .0001f,
                $"{depth * 1000:F2} mm in, {peak * 1000:F2} at worst, {shown.Depth * 1000:F2} left, {jump.Depth * 1000:F2} after the turn");
        }

        Sway(hip, new(-.014825f, -.035056f, -.088748f), new(.448f, .89f, .63f), new(.00029f, -.00126f, .00153f));
        Sway(neck, new(.00119f, .02608f, .04276f), new(.83f, -.311f, .972f), new(-.00794f, -.00212f, .0057f));

        void Sway(BodyLink link, Vector3 offset, Vector3 pole, Vector3 drift)
        {
            var goal = Hold(link.Shape.A + offset, pole);
            var clear = Place(link, goal, default, out var history);
            var blocked = Place(link, goal with { Point = goal.Point + drift }, default, out _);
            float min = 180, max = -180, left = 0;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 1; i <= 160; i++)
            {
                var point = goal.Point + drift * (.5f - .5f * MathF.Cos(i * MathF.PI / 40));
                var got = Place(link, goal with { Point = point }, history, out history);
                left = MathF.Max(left, got.Depth);
                // Allow the first breath to move the elbow farther out.
                if (i <= 80) continue;
                min = MathF.Min(min, got.Pose.Swing);
                max = MathF.Max(max, got.Pose.Swing);
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            string where = link.Area == BodyArea.Hips ? "hip" : "neck";
            Check($"a {where} hold stays out when no new swing clears on a {drift.Length() * 1000:F0} mm sway",
                clear.Depth <= LimbClear.Sinks && blocked.Depth > .013f && left <= .01f && max - min < 1 && bytes == 0,
                $"{max - min:F2} degrees round, {left * 1000:F2} mm in, {bytes} B");
        }
    }

    static void KeptWay()
    {
        var (arm, hang, goal, _) = Crossing();
        var current = ArmPlacer.Trial(arm, hang, goal, default, 0, out _);
        var easy = current with { Take = default };
        Check("either comfortable first pick stays even when the other is easier",
            current.Take.Most > .1f && !ArmPlacer.Prefer(current, easy) && !ArmPlacer.Prefer(easy, current));
        var strained = current with { Pose = current.Pose with { Strain = new(1.1f, 0, 0) }, Take = new(1.2f, 0, 0) };
        Check("past Keep a change has to earn its margin", !ArmPlacer.Prefer(strained, strained with { Take = new(1.16f, 0, 0) }) &&
            ArmPlacer.Prefer(strained, strained with { Take = new(1.14f, 0, 0) }));
        Check("a blocked or missing way gives up to a clear one", ArmPlacer.Prefer(current with { Depth = .02f }, current) &&
            ArmPlacer.Prefer(default, current) && !ArmPlacer.Prefer(current, default) && !ArmPlacer.Prefer(strained, easy with { Depth = .02f }));
        var touching = current with { Depth = .009f };
        Check("light contact counts as clear for either way round",
            !ArmPlacer.Prefer(touching, easy) && !ArmPlacer.Prefer(current with { Depth = .0105f }, easy) &&
            ArmPlacer.Prefer(current with { Depth = .02f }, touching));
        PalmPlacement Bent(float degrees) => ArmPlacer.Trial(arm, hang, goal with { Point = current.Pose.Arm.Wrist, InHand = default,
            Hand = goal.Hand * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, degrees * Degree) }, default, 0, out _);
        var (near, far) = (Bent(110), Bent(140));
        var close = Bent(114);
        Check("four degrees alone don't change sides and a worse turn can't win on strain",
            close.TurnMiss > near.TurnMiss + 3 && !ArmPlacer.Prefer(close, near) && !ArmPlacer.Prefer(near, close with { Take = default }));
        Check("tied at the wrist limit the smaller turn left wins, and a palm miss comes first",
            MathF.Abs(near.Pose.Strain.Most - far.Pose.Strain.Most) < .001f && ArmPlacer.Prefer(far, near) && !ArmPlacer.Prefer(near, far) &&
            ArmPlacer.Prefer(near with { Miss = .004f }, far) && !ArmPlacer.Prefer(far, near with { Miss = .004f }));

        bool same = true;
        foreach (int way in new[] { -1, 1 })
        {
            // From a roll it can have. At the half turn itself a fresh arm takes the easier end whichever is asked for.
            ArmPlacer.Trial(arm, hang, new PalmGoal(current.Pose.Arm.Wrist, goal.Hand * Quaternion.CreateFromAxisAngle(Vector3.UnitX, way * 165 * Degree),
                default, goal.Elbow, 0), default, 0, out var history);
            for (int i = 0; i < 16; i++)
            {
                var axis = Quaternion.CreateFromAxisAngle(Vector3.UnitY, .01f * i);
                var wrist = hang.Shoulder + Vector3.Transform(current.Pose.Arm.Wrist - hang.Shoulder, axis);
                var roll = (i % 2 == 0 ? 179.8f : 180.2f) * Degree;
                PalmGoal Around(int sign) => new(wrist, axis * goal.Hand * Quaternion.CreateFromAxisAngle(Vector3.UnitX, sign * roll), default, goal.Elbow, 0);
                var kept = ArmPlacer.Trial(arm, hang, Around(way), history, 1 / 60f, out var next);
                var other = ArmPlacer.Trial(arm, hang, Around(-way), history, 1 / 60f, out _);
                same &= kept.TurnMiss > 10 && !ArmPlacer.Prefer(kept, other) && next.Wrist is { } wristTurn && wristTurn.Shown.X * way > 0;
                history = next;
            }
        }
        Check("either first way survives a moving axis and a turn back and forth across half a turn", same);
    }

    /// <summary>
    /// A left hand on the shoulder of somebody facing you, recorded in the game: the arm all but straight, the palm turned about half round on the forearm,
    /// so either end of the roll is as near. Mirrored for the right arm. The roll asked for counts up through the half turn, from the side the shoulder can help.
    /// </summary>
    static (ArmBones Arm, ArmHang Hang, Func<float, PalmGoal> Goal) HalfTurned(bool left)
    {
        float x = left ? 1 : -1;
        var arm = Arm(PosingTests.Read.Value.Idle, left ? "_l" : "_r");
        Vector3 At(float a, float b, float c) => new(x * a, b, c);
        ArmHang hang = new(Quaternion.Normalize(new(.501265f, .498731f, .501266f, .498731f)),
            Quaternion.Normalize(new(.004179f, -.072048f * x, .055192f * x, .995864f)), At(.112107f, 1.309590f, -.014119f), .2492072f, .2111780f);
        var (wrist, elbow) = (At(.097835f, 1.242833f, .440954f), At(.110334f, 1.269414f, .231828f));
        var line = Vector3.Normalize(wrist - hang.Shoulder);
        var pole = elbow - hang.Shoulder;
        pole -= line * Vector3.Dot(pole, line);
        var hinged = ArmPlacer.Bend(arm, hang, wrist, pole, arm.Zero.HandRest).Arm.Fore;
        var inHand = new Vector3(.04502f, -.0041f, .00178f * x);
        return (arm, hang, roll =>
        {
            var hand = ArmPose.Jointed(arm.Zero.HandRest, hinged, new Vector3(-roll * x, -32.4f * x, 13.95f) * Degree);
            return new(wrist + Vector3.Transform(inHand, hand), hand, inHand, pole, 0);
        });
    }

    static void HalfTurnedPalm()
    {
        var random = new Random(41);
        float Signed() => 2 * random.NextSingle() - 1;
        Vector3 Unit() => Vector3.Normalize(new Vector3(Signed(), Signed(), Signed()));
        foreach (bool left in new[] { true, false })
        {
            var (arm, hang, goalAt) = HalfTurned(left);
            var name = left ? "_l" : "_r";
            // The side whose roll the shoulder can take over with the elbow swung in.
            int side = left ? -1 : 1, wrong = 0, tried = 0;
            float worst = 0;
            for (float roll = 166; roll <= 184; roll++)
                for (int i = 0; i < 40; i++)
                {
                    var goal = goalAt(roll);
                    goal = goal with
                    {
                        Point = goal.Point + .002f * Signed() * Unit(),
                        Hand = Quaternion.CreateFromAxisAngle(Unit(), Signed() * Degree) * goal.Hand
                    };
                    var got = ArmPlacer.Trial(arm, hang, goal, default, 0, out var next);
                    tried++;
                    if (!(next.Wrist!.Value.Shown.X * side > 0)) wrong++;
                    worst = MathF.Max(worst, got.Pose.Strain.Most);
                }
            Check($"a palm about half round on the forearm rolls to the side the shoulder can help {name}", wrong == 0,
                $"{wrong} of {tried} the other way, strain {worst:F2} at most");

            foreach (int roll in new[] { 174, 184 })
            {
                var eased = ArmPlacer.Trial(arm, hang, goalAt(roll) with { Swing = -100 }, default, 0, out _);
                Check($"with the elbow swung in that side reaches a roll of {roll} degrees in comfort {name}", eased.TurnMiss < .1f && eased.Pose.Strain.Most < 1,
                    $"{eased.TurnMiss:F1} degrees left, strain {eased.Pose.Strain.Most:F2}, swung {eased.Pose.Swing:F0}");

                // Dragged in, held on a sway across the half turn and let go again, for a palm and for a hand that gives its wrist.
                ArmPlaceHistory palm = default;
                var state = new ArmPlaceState();
                ArmPlacer.Solve(arm, hang, new(ArmPlacer.Wrist(goalAt(174)), goalAt(174).Hand, goalAt(174).Elbow, 0), state, 0);
                float least = 0, back = 0, step = 0;
                ArmTurns? was = null, had = null;
                for (int i = 0; i < 360; i++)
                {
                    var goal = goalAt(roll + 3 * MathF.Sin(.1f * i)) with { Swing = i < 240 ? -100 : 0 };
                    var a = ArmPlacer.Trial(arm, hang, goal, palm, 1 / 60f, out palm).Pose;
                    var b = ArmPlacer.Solve(arm, hang, new(ArmPlacer.Wrist(goal), goal.Hand, goal.Elbow, goal.Swing), state, 1 / 60f);
                    if (i is > 60 and < 240) least = MathF.Min(least, -MathF.Max(a.Swing, b.Swing));
                    if (i == 60) least = -MathF.Max(a.Swing, b.Swing);
                    if (i > 330) back = MathF.Max(back, MathF.Max(MathF.Abs(a.Swing), MathF.Abs(b.Swing)));
                    if (was is { } p && had is { } q)
                        step = MathF.Max(step, MathF.Max(Vector3.Distance(p.Elbow, a.Arm.Elbow), Vector3.Distance(q.Elbow, b.Arm.Elbow)));
                    (was, had) = (a.Arm, b.Arm);
                }
                Check($"an elbow dragged in at a roll of {roll} degrees goes there, stays and comes back {name}", least > 99 && back < .01f && step < .01f,
                    $"{least:F0} degrees in at least, {back:F1} left, {step * 1000:F1} mm a frame at most");
            }

            foreach (int fps in new[] { 30, 60 })
            {
                ArmPlaceHistory trial = default, placed = default;
                ArmTurns? was = null, had = null;
                float step = 0, turn = 0;
                int over = 0;
                for (int i = 0; i < 30 * fps; i++)
                {
                    float t = i / (float)fps;
                    var now = hang with { Shoulder = hang.Shoulder + .004f * MathF.Sin(1.7f * t) * Vector3.UnitZ + .003f * MathF.Sin(1.1f * t) * Vector3.UnitX };
                    var goal = goalAt(179 + 6 * MathF.Sin(2.3f * t));
                    var a = ArmPlacer.Trial(arm, now, goal, trial, 1f / fps, out trial).Pose.Arm;
                    var b = ArmPlacer.Place(arm, now, goal, placed, 1f / fps, out placed, [], 1, goal.Hand).Pose.Arm;
                    if (trial.Wrist!.Value.Shown.X * side <= 0 || placed.Wrist!.Value.Shown.X * side <= 0) over++;
                    if (was is { } p && had is { } q)
                    {
                        step = MathF.Max(step, MathF.Max(MathF.Max(Vector3.Distance(p.Elbow, a.Elbow), Vector3.Distance(p.Wrist, a.Wrist)),
                            MathF.Max(Vector3.Distance(q.Elbow, b.Elbow), Vector3.Distance(q.Wrist, b.Wrist))));
                        turn = MathF.Max(turn, MathF.Max(Degrees(p.Hand, a.Hand), Degrees(q.Hand, b.Hand)));
                    }
                    (was, had) = (a, b);
                }
                Check($"swaying about the half turn at {fps} fps it keeps that side {name}", over == 0 && step < .01f && turn < 3,
                    $"{over} frames over, {step * 1000:F1} mm and {turn:F1} degrees a frame at most");
            }
        }
    }

    // Two ways round the same spot. Even the hand past its turn must come back to the same wrist every frame.
    static void StillPalms()
    {
        const float seconds = 1 / 60f;
        var body = PosingTests.Read.Value.Idle;
        var random = new Random(73);
        float Signed() => 2 * random.NextSingle() - 1;
        int pairs = 0, switched = 0, flipped = 0, limited = 0, moved = 0;
        float wrist = 0, elbow = 0, hand = 0;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            for (int i = 0; i < 3000; i++)
            {
                var way = Vector3.Normalize(new Vector3(Signed(), Signed() - .3f, random.NextSingle()));
                var point = hang.Shoulder + way * (hang.Upper + hang.Fore) * (.4f + .5f * random.NextSingle());
                var turn = Quaternion.CreateFromYawPitchRoll(Signed() * MathF.PI, Signed() * MathF.PI, Signed() * MathF.PI);
                var offset = i % 2 == 0 ? new Vector3(.075f, -.01f, 0) : default;
                PalmGoal a = new(point, turn, offset, default, 0);
                var b = a with { Hand = turn * new Quaternion(0, 1, 0, 0) };
                var first = ArmPlacer.Trial(arm, hang, a, default, seconds, out var history);
                var other = ArmPlacer.Trial(arm, hang, b, default, seconds, out var second);
                if (!first.Pose.Found || !other.Pose.Found) continue;
                pairs++;
                if (offset != default && first.TurnMiss > 1)
                {
                    limited++;
                    var before = first.Pose.Arm;
                    var kept = history;
                    for (int frame = 0; frame < 4; frame++)
                    {
                        var now = ArmPlacer.Trial(arm, hang, a, kept, seconds, out kept).Pose.Arm;
                        wrist = MathF.Max(wrist, Vector3.Distance(before.Wrist, now.Wrist));
                        elbow = MathF.Max(elbow, Vector3.Distance(before.Elbow, now.Elbow));
                        hand = MathF.Max(hand, Degrees(before.Hand, now.Hand));
                    }
                    if (Vector3.Distance(first.Pose.Arm.Wrist, ArmPlacer.Wrist(a)) > .001f) moved++;
                }

                if (ArmPlacer.Prefer(first, other))
                {
                    (a, b, history) = (b, a, second);
                    switched++;
                }
                for (int frame = 0; frame < 4; frame++)
                {
                    first = ArmPlacer.Trial(arm, hang, a, history, seconds, out var next);
                    other = ArmPlacer.Trial(arm, hang, b, history, seconds, out _);
                    if (ArmPlacer.Prefer(first, other))
                    {
                        flipped++;
                        break;
                    }
                    history = next;
                }
            }
        }
        Check("two fixed ways round never trade places after the first pick", pairs == 6000 && switched > 500 && flipped == 0,
            $"{switched} chose the second way, {flipped} of {pairs} changed again");
        Check("a still palm past its turn keeps its corrected arm", limited > 1000 && moved > 500 && wrist < .00001f && elbow < .00001f && hand < .01f,
            $"{limited} limited, wrist {wrist * 1000:F3} mm, elbow {elbow * 1000:F3} mm, hand {hand:F3} degrees");
    }

    static void SwitchedPalms()
    {
        const int fps = 60, limit = 4 * fps;
        var body = PosingTests.Read.Value.Idle;
        var random = new Random(79);
        float Signed() => 2 * random.NextSingle() - 1;
        int tried = 0, stuck = 0, latest = 0;
        float worst = 0, angle = 0;
        long bytes = 0;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            var drawn = body.Pose[arm.Hand].Rotation;
            for (int i = 0; i < 3000; i++)
            {
                var way = Vector3.Normalize(new Vector3(Signed(), Signed() - .3f, random.NextSingle()));
                var point = hang.Shoulder + way * (hang.Upper + hang.Fore) * (.4f + .5f * random.NextSingle());
                var turn = Quaternion.CreateFromYawPitchRoll(Signed() * MathF.PI, Signed() * MathF.PI, Signed() * MathF.PI);
                PalmGoal ask = new(point, turn, new(.075f, -.01f, 0), default, 0);
                var goal = ask with { Hand = turn * new Quaternion(0, 1, 0, 0) };
                var first = ArmPlacer.Trial(arm, hang, ask, default, 0, out var from);
                var target = ArmPlacer.Trial(arm, hang, goal, default, 0, out _);
                if (!ArmPlacer.Prefer(first, target) || target.RollGap == 0) continue;
                tried++;
                // Keep the losing arm's history. A fresh arm would start at the right stop every time.
                for (int pass = 0; pass < 2; pass++)
                {
                    var history = from;
                    PalmPlacement shown = default;
                    int at = 0;
                    long before = GC.GetAllocatedBytesForCurrentThread();
                    for (int frame = 1; frame <= limit + 5; frame++)
                    {
                        shown = pass == 0 ? ArmPlacer.Trial(arm, hang, goal, history, 1f / fps, out history)
                            : ArmPlacer.Place(arm, hang, goal, history, 1f / fps, out history, [], 1, drawn);
                        if (!shown.Pose.Found || shown.Miss > target.Miss + .001f || shown.TurnMiss - shown.TurnGap > target.TurnMiss + 5)
                            at = 0;
                        else if (at == 0)
                            at = frame;
                        if (at > 0 && frame == at + 5) break;
                    }
                    bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                    worst = MathF.Max(worst, shown.Miss - target.Miss);
                    angle = MathF.Max(angle, shown.TurnMiss - shown.TurnGap - target.TurnMiss);
                    latest = Math.Max(latest, at);
                    if (at == 0 || at > limit) stuck++;
                }
            }
        }
        Check("a switch at the roll limit reaches the better palm in Trial and Place", tried > 100 && stuck == 0 && bytes == 0,
            $"{stuck} stuck in {tried} switches, {latest} frames, {worst * 1000:F2} mm and {angle:F2} degrees extra, {bytes} B");
    }

    static void TurningPalms()
    {
        var body = PosingTests.Read.Value.Idle;
        foreach (int fps in new[] { 30, 60, 144 })
        foreach (float hz in new[] { 1f, 2, 3.3f })
        {
            float trial = 0, shown = 0, apart = 0;
            bool found = true;
            long bytes = 0;
            foreach (var side in new[] { "_l", "_r" })
            {
                var arm = Arm(body, side);
                var hang = Hang(body, arm);
                var start = ArmTurns.Of(arm, body.Pose);
                var rest = ArmPlacer.Bend(arm, hang, start.Wrist, start.Off, arm.Zero.HandRest).Arm.Hand;
                foreach (var axis in new[] { Vector3.UnitX, Vector3.UnitZ })
                {
                    ArmPlaceHistory plain = default, placed = default;
                    long before = GC.GetAllocatedBytesForCurrentThread();
                    for (int i = 0; i <= 2 * fps; i++)
                    {
                        float turn = 40 * Degree * MathF.Sin(MathF.Tau * hz * i / fps);
                        var hand = Quaternion.Normalize(rest * Quaternion.CreateFromAxisAngle(axis, turn));
                        PalmGoal goal = new(start.Wrist, hand, default, start.Off, 0);
                        var a = ArmPlacer.Trial(arm, hang, goal, plain, 1f / fps, out plain);
                        var b = ArmPlacer.Place(arm, hang, goal, placed, 1f / fps, out placed, [], 1, start.Hand);
                        found &= a.Pose.Found && b.Pose.Found;
                        trial = MathF.Max(trial, Degrees(hand, a.Pose.Arm.Hand));
                        shown = MathF.Max(shown, Degrees(hand, b.Pose.Arm.Hand));
                        apart = MathF.Max(apart, Degrees(a.Pose.Arm.Hand, b.Pose.Arm.Hand));
                    }
                    bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                }
            }
            Check($"a hand turning 40 degrees either way at {hz} Hz keeps up at {fps} fps with the wrist still",
                found && trial < .001f && apart < .001f && bytes == 0,
                $"Trial {trial:F4}, Place {shown:F4} degrees off, {bytes} B");
        }
    }

    static void JumpingPalms()
    {
        const int fps = 60, limit = 3 * fps;
        var body = PosingTests.Read.Value.Idle;
        var random = new Random(87);
        float Signed() => 2 * random.NextSingle() - 1;
        Vector3 Unit() => Vector3.Normalize(new Vector3(Signed(), Signed(), Signed()));
        foreach (int degrees in new[] { 180, 90, 40 })
        {
            int tried = 0, arrived = 0, latest = 0, moved = 0;
            long bytes = 0;
            float worst = 0;
            foreach (var side in new[] { "_l", "_r" })
            {
                var arm = Arm(body, side);
                var hang = Hang(body, arm);
                var drawn = body.Pose[arm.Hand].Rotation;
                int count = 0;
                for (int i = 0; i < 4000 && count < 500; i++)
                {
                    var way = Vector3.Normalize(new Vector3(Signed(), Signed() - .3f, random.NextSingle()));
                    var wrist = hang.Shoulder + way * (hang.Upper + hang.Fore) * (.4f + .5f * random.NextSingle());
                    var fore = ArmPlacer.Bend(arm, hang, wrist, default, arm.Zero.HandRest).Arm.Fore;
                    var turn = ArmPose.Jointed(arm.Zero.HandRest, fore, new(2.9f * Signed(), .4f * Signed(), .4f * Signed()));
                    var offset = i % 2 == 0 ? new Vector3(.075f, -.01f, 0) : default;
                    PalmGoal goal = new(wrist + Vector3.Transform(offset, turn), turn, offset, default, 0);
                    var target = ArmPlacer.Trial(arm, hang, goal, default, 0, out _);
                    if (!target.Pose.Found || target.Pose.Strain.Most > 1 || target.TurnMiss > .001f || target.Miss > 1e-5f) continue;
                    count++;
                    tried++;
                    // Half the reversals are the two ways round a grip. The rest turn about arbitrary axes.
                    var axis = degrees == 180 && count <= 250 ? Vector3.UnitY : Unit();
                    var from = goal with
                    {
                        Hand = turn * Quaternion.CreateFromAxisAngle(axis, degrees * Degree),
                        Point = degrees == 40 ? goal.Point + .05f * Unit() : goal.Point
                    };
                    var last = ArmPlacer.Place(arm, hang, from, default, 0, out var history, [], 1, drawn);
                    int at = 0;
                    long before = GC.GetAllocatedBytesForCurrentThread();
                    for (int frame = 1; frame <= limit + 5; frame++)
                    {
                        var now = ArmPlacer.Place(arm, hang, goal, history, 1f / fps, out history, [], 1, drawn);
                        worst = MathF.Max(worst, Degrees(last.Pose.Arm.Hand, now.Pose.Arm.Hand));
                        if (at == 0 && now.Pose.Arm == target.Pose.Arm)
                            at = frame;
                        if (at > 0 && now.Pose.Arm != target.Pose.Arm)
                            moved++;
                        if (at > 0 && frame == at + 5) break;
                        last = now;
                    }
                    bytes += GC.GetAllocatedBytesForCurrentThread() - before;
                    if (at > 0 && at <= limit) arrived++;
                    latest = Math.Max(latest, at);
                }
            }
            Check($"after a jump of {degrees} degrees{(degrees == 40 ? " and 5 cm" : "")} a comfortable palm arrives and stays",
                tried == 1000 && arrived == tried && moved == 0 && worst <= 15 && bytes == 0,
                $"{arrived} of {tried} in {latest} frames, {moved} moved again, fastest turn {worst:F1} degrees a frame, {bytes} B");
        }
    }

    static void SwayingWays()
    {
        var body = PosingTests.Read.Value.Idle;
        var random = new Random(53);
        float Signed() => 2 * random.NextSingle() - 1;
        Vector3 Unit() => Vector3.Normalize(new Vector3(Signed(), Signed(), Signed()));
        int pairs = 0, switched = 0, flipped = 0;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            for (int i = 0; i < 10000; i++)
            {
                var way = Vector3.Normalize(new Vector3(Signed(), Signed() - .3f, random.NextSingle()));
                var point = hang.Shoulder + way * (hang.Upper + hang.Fore) * (.4f + .5f * random.NextSingle());
                var turn = Quaternion.CreateFromYawPitchRoll(Signed() * MathF.PI, Signed() * MathF.PI, Signed() * MathF.PI);
                var offset = i % 2 == 0 ? new Vector3(.075f, -.01f, 0) : default;
                var drift = .002f * Unit();
                var axis = Unit();
                // If each can displace the other somewhere in the cycle, repeating it flips the hand back and forth.
                bool first = false, second = false;
                for (int by = -1; by <= 1; by++)
                {
                    PalmGoal ask = new(point + by * drift, Quaternion.CreateFromAxisAngle(axis, by * Degree) * turn, offset, default, 0);
                    var other = ask with { Hand = ask.Hand * new Quaternion(0, 1, 0, 0) };
                    var a = ArmPlacer.Trial(arm, hang, ask, default, 0, out _);
                    var b = ArmPlacer.Trial(arm, hang, other, default, 0, out _);
                    first |= ArmPlacer.Prefer(b, a);
                    second |= ArmPlacer.Prefer(a, b);
                }
                pairs++;
                if (second) switched++;
                if (first && second) flipped++;
            }
        }
        Check("two ways round keep their side on a sway of 1 degree and 2 mm", pairs == 20000 && switched > 4000 && flipped == 0,
            $"{switched} chose the second way, {flipped} of {pairs} changed back");
    }

    static void StretchedWays()
    {
        var body = PosingTests.Read.Value.Idle;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            var pivot = body.Pose[arm.Collar].Position;
            var drawn = body.Pose[arm.Hand].Rotation;
            float reach = hang.Upper + hang.Fore;
            var way = Vector3.Normalize(new Vector3(arm.Out * .35f, -.35f, 1));
            var rest = ArmPlacer.Bend(arm, hang, hang.Shoulder + way * reach, default, arm.Zero.HandRest).Arm.Hand;
            var hand = Quaternion.Normalize(rest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI / 2));
            var offset = new Vector3(.06f, 0, 0);
            int changes = 0, inside = 0, outside = 0;
            bool measured = true, extra = true;
            float ahead = 0, behind = 0, turn = 0;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 240; i++)
            {
                var (move, sway) = MathF.SinCos(MathF.Tau * i / 240);
                var drift = .005f * sway * Vector3.UnitX;
                var now = hang with { Shoulder = hang.Shoulder + drift };
                var wrist = hang.Shoulder + way * (reach + .1f * move);
                PalmGoal ask = new(wrist + Vector3.Transform(offset, hand), hand, offset, default, 0);
                var other = ask with { Hand = hand * new Quaternion(1, 0, 0, 0) };
                // The same wrist, with one collar following the sway a little further than the other.
                var delta = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 2 * Degree * sway);
                var a = ArmPlacer.Place(arm, now, ask, default, 0, out _, [], 1, drawn);
                var b = ArmPlacer.Place(arm, ArmPlacer.Turn(now, pivot + drift, delta), other, default, 0, out _, [], 1, drawn);
                measured &= a.Pose.Found && b.Pose.Found && a.Miss == Vector3.Distance(ask.Point, a.Actual) &&
                    b.Miss == Vector3.Distance(other.Point, b.Actual);
                turn = MathF.Max(turn, MathF.Max(a.TurnMiss, b.TurnMiss));
                if (a.Miss < .00001f && b.Miss < .00001f) inside++;
                if (a.Miss > .09f && b.Miss > .09f)
                {
                    outside++;
                    extra &= ArmPlacer.Prefer(a with { Miss = a.Miss + .004f }, b);
                }
                ahead = MathF.Max(ahead, a.Miss - b.Miss);
                behind = MathF.Max(behind, b.Miss - a.Miss);
                if (ArmPlacer.Prefer(a, b) || ArmPlacer.Prefer(b, a)) changes++;
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            Check($"either way round stays put through a 10 cm reach in and out on a swaying body {side}",
                measured && inside > 100 && outside > 20 && ahead > .001f && behind > .001f && turn < .001f && changes == 0 && bytes == 0,
                $"{inside} inside, {outside} stretched, {ahead * 1000:F1} and {behind * 1000:F1} mm ahead, {turn:F2} degrees off, {changes} frames would switch, {bytes} B");
            Check($"a stretched arm still counts an extra miss of 4 mm {side}", outside > 20 && extra);
        }
    }

    /// <summary>A still arm on a breathing body, its elbow swung by hand: it breathes too, and doesn't wave.</summary>
    static void PlacedBreathing()
    {
        const float seconds = 1 / 60f;
        var body = PosingTests.Read.Value.Idle;
        var random = new Random(9);
        int waving = 0, all = 0;
        float worst = 0;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            for (int i = 0; i < 300; i++)
            {
                var way = Vector3.Normalize(new((random.NextSingle() - .5f) * 1.6f, random.NextSingle() * 1.6f - 1, random.NextSingle()));
                var wrist = hang.Shoulder + way * (hang.Upper + hang.Fore) * (.4f + .5f * random.NextSingle());
                var bare = ArmPlacer.Solve(arm, hang, new(wrist, body.Pose[arm.Hand].Rotation, default, 0), new(), 0);
                var hand = Quaternion.Normalize(bare.Arm.Fore * arm.Zero.HandRest * Quaternion.CreateFromAxisAngle(Vector3.UnitX, (random.NextSingle() - .5f) * 2) * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, (random.NextSingle() - .5f)));
                var (swing, state) = ((random.NextSingle() - .5f) * 240, new ArmPlaceState());
                Vector3? last = null;
                float most = 0;
                for (int frame = 0; frame < 500; frame++)
                {
                    var sway = new Vector3(0, .005f * MathF.Sin(frame * seconds * .3f * MathF.Tau), 0);
                    var got = ArmPlacer.Solve(arm, hang, new(wrist + sway, hand, default, swing), state, seconds).Arm.Elbow;
                    // (the first breath is for finding its place)
                    if (last is { } was && frame > 220) most = MathF.Max(most, Vector3.Distance(got, was));
                    last = got;
                }
                all++;
                if (most > .01f) waving++;
                worst = MathF.Max(worst, most);
            }
        }
        Check("on a breathing body a swung elbow doesn't wave", waving <= all / 200, $"{waving} of {all} step over 10 mm, {worst * 1000:F0} mm a frame at most");
    }

    static void PlacedBadly()
    {
        var body = PosingTests.Read.Value.Idle;
        var arm = Arm(body, "_l");
        var (start, hang, state) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm), new ArmPlaceState());
        ArmAsked asked = new(start.Wrist, start.Hand, start.Off, 20);
        var before = ArmPlacer.Solve(arm, hang, asked, state, 1);
        bool none = !ArmPlacer.Solve(arm, hang with { Upper = 0 }, asked, state, .01f).Found && !ArmPlacer.Solve(arm, hang with { Upper = 0, Fore = 0 }, asked, state, .01f).Found &&
            !ArmPlacer.Solve(arm, hang with { Fore = float.NaN }, asked, state, .01f).Found && !ArmPlacer.Solve(arm, hang, asked with { Wrist = new(float.NaN) }, state, .01f).Found &&
            !ArmPlacer.Solve(arm, hang, asked with { Hand = default }, state, .01f).Found && !ArmPlacer.Bend(arm, hang with { Upper = 0 }, start.Wrist, start.Off, start.Hand).Found;
        ArmPlacer.Solve(arm, hang, asked with { Swing = float.NaN }, state, float.NaN);
        var after = ArmPlacer.Solve(arm, hang, asked, state, .1f);
        Check("an arm that is none gives none, and leaves nothing behind", none && before.Found && after == before);
        bool sound = true;
        foreach (var small in new[] { 0, 1e-5f, 5e-4f, 9e-4f, 2e-3f })
            foreach (var (a, b) in new[] { (small, .25f), (.25f, small), (small, small) })
            {
                var (mid, end) = (new Vector3(a, 0, 0), new Vector3(a, b, 0));
                TwoBone.Toward(default, mid, end, new(.1f, .1f, .1f), Vector3.UnitZ, out var upper, out var at, out var lower);
                TwoBone.InPlane(default, mid, end, new(.1f, .1f, .1f), out var bend, out var whole, Vector3.UnitZ, .05f, .2f);
                sound &= float.IsFinite(upper.LengthSquared() + lower.LengthSquared() + at.LengthSquared() + bend.LengthSquared() + whole.LengthSquared());
            }
        Check("a limb with next to no length throws nothing", sound);
    }

    /// <summary>The shoulder's helper along a whole swing, an arm straight up too: no step where the roll starts anew.</summary>
    static void SwungHelper()
    {
        var body = PosingTests.Read.Value.Idle;
        var random = new Random(4);
        float worst = 0;
        foreach (var side in new[] { "_l", "_r" })
        {
            var arm = Arm(body, side);
            var hang = Hang(body, arm);
            for (int i = 0; i < 400; i++)
            {
                var way = Vector3.Normalize(new(random.NextSingle() - .5f, random.NextSingle() - .5f, random.NextSingle() - .5f));
                var start = ArmPlacer.Solve(arm, hang, new(hang.Shoulder + way * (hang.Upper + hang.Fore) * .8f, body.Pose[arm.Hand].Rotation, default, 0), new(), 0);
                Quaternion? last = null;
                for (int swing = -170; swing <= 170; swing += 2)
                {
                    var swung = ElbowSolver.Swung(arm, start.Arm, hang.Collar, start.ShoulderHelper, start.WristHelper, swing);
                    var helper = Quaternion.Normalize(Quaternion.Inverse(swung.Arm.Upper) * swung.ShoulderHelper);
                    if (last is { } was) worst = MathF.Max(worst, Degrees(helper, was));
                    last = helper;
                }
            }
        }
        Check("the shoulder's helper follows a swing without a step", worst < 14, $"{worst:F1} degrees for 2 of swing at most");
    }

    static void TwoBonesHinted()
    {
        // A knee a hair off straight, the wrong way or the right one, bends the way of the hint; one well bent keeps its own.
        float wrong = 1, off = 0, own = 1;
        foreach (var bend in new[] { -1f, -.2f, -.02f, 0, .02f, .2f, 1, 2 })
        {
            var (mid, turned) = (new Vector3(0, -.45f, 0), bend * Degree);
            var end = mid + new Vector3(0, -MathF.Cos(turned), -MathF.Sin(turned)) * .4f;
            var goal = new Vector3(.05f, -.7f, .1f);
            TwoBone.InPlane(default, mid, end, goal, out var lower, out var whole, Vector3.UnitZ);
            var (knee, foot) = (Vector3.Transform(mid, whole), Vector3.Transform(mid + Vector3.Transform(end - mid, lower), whole));
            wrong = MathF.Min(wrong, knee.Z - goal.Z * .5f);
            off = MathF.Max(off, Vector3.Distance(foot, goal));
        }
        foreach (var bend in new[] { -4f, -30 })
        {
            var mid = new Vector3(0, -.45f, 0);
            var end = mid + new Vector3(0, -MathF.Cos(bend * Degree), -MathF.Sin(bend * Degree)) * .4f;
            TwoBone.InPlane(default, mid, end, new(0, -.7f, 0), out _, out var whole, Vector3.UnitZ);
            own = MathF.Min(own, -Vector3.Transform(mid, whole).Z);
        }
        Check("a limb as good as straight bends the way it is told", wrong > .05f && own > .05f && off < 1e-4f, $"at least {wrong * 1000:F0} mm that way, a bent one {own * 1000:F0} its own; {off * 1000:F3} mm off");
    }

    static void BentAsItIs()
    {
        // An arm bent to where it is already, its hand left on the forearm, is that arm; bent elsewhere the hand's joint stays.
        float same = 0, joint = 0, place = 0;
        foreach (var (_, body, side) in Poses())
        {
            var arm = Arm(body, side);
            var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
            var hand = Quaternion.Normalize(Quaternion.Inverse(start.Fore) * start.Hand);
            var got = ArmPlacer.Bend(arm, hang, start.Wrist, start.Off, hand).Arm;
            same = MathF.Max(same, MathF.Max(Vector3.Distance(got.Elbow, start.Elbow), Vector3.Distance(got.Wrist, start.Wrist)));
            var goal = hang.Shoulder + (start.Wrist - hang.Shoulder) * .8f;
            got = ArmPlacer.Bend(arm, hang, goal, start.Off, hand).Arm;
            place = MathF.Max(place, Vector3.Distance(got.Wrist, goal));
            joint = MathF.Max(joint, Degrees(Quaternion.Inverse(got.Fore) * got.Hand, hand));
        }
        Check("an arm bent to a spot keeps its hand on the forearm", same < 1e-3f && place < 1e-5f && joint < .06f, $"as it was to {same * 1000:F3} mm, at the spot to {place * 1000:F4} mm, the hand's joint {joint:F3} degrees off");
    }

    static void PlacedOutOfReach()
    {
        var body = PosingTests.Read.Value.Idle;
        var arm = Arm(body, "_r");
        var (start, hang) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm));
        float reach = hang.Upper + hang.Fore;
        var far = ArmPlacer.Solve(arm, hang, new(hang.Shoulder + new Vector3(0, 0, 3), start.Hand, default, 0), new(), 0).Arm;
        Check("a hand out of reach is come as near to as the arm goes", MathF.Abs(Vector3.Distance(far.Wrist, hang.Shoulder) - reach) < .002f && Vector3.Normalize(far.Wrist - hang.Shoulder).Z > .9999f, $"{(reach - Vector3.Distance(far.Wrist, hang.Shoulder)) * 1000:F1} mm short of straight");
        var near = ArmPlacer.Solve(arm, hang, new(hang.Shoulder, start.Hand, default, 0), new(), 0);
        var folded = arm.Angles(near.Arm).Bend;
        Check("a hand on the shoulder folds the elbow as far as it goes", float.IsFinite(near.Arm.Elbow.LengthSquared()) && MathF.Abs(folded - ArmPlacer.Fold) < .5f, $"bent {folded:F1} degrees");
        var round = ArmPlacer.Solve(arm, hang, new(start.Wrist, Quaternion.Normalize(start.Hand * Quaternion.CreateFromAxisAngle(Vector3.UnitX, 2.6f)), start.Off, 0), new(), 0);
        Check("a hand rolled further than one goes takes the forearm along", Vector3.Distance(round.Arm.Wrist, start.Wrist) < 1e-5f && MathF.Abs(arm.Angles(round.Arm).HandRoll) < ArmPlacer.HandRoll + 2, $"hand roll {arm.Angles(round.Arm).HandRoll:F1}, forearm {arm.Angles(round.Arm).Aside:F1}");
    }

    static void PlacedCostsNothing()
    {
        var body = PosingTests.Read.Value.Idle;
        var arm = Arm(body, "_r");
        var (start, hang, state) = (ArmTurns.Of(arm, body.Pose), Hang(body, arm), new ArmPlaceState());
        ArmPlacer.Solve(arm, hang, new(start.Wrist, start.Hand, default, 30), state, .01f);
        long bytes = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++) ArmPlacer.Solve(arm, hang, new(start.Wrist, start.Hand, default, 30), state, .01f);
        bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
        Check("an arm a frame allocates nothing", bytes == 0, $"{bytes} B");
        var clock = System.Diagnostics.Stopwatch.StartNew();
        for (int i = 0; i < 2000; i++) ArmPlacer.Solve(arm, hang, new(start.Wrist, start.Hand, default, 30), state, .01f);
        Console.WriteLine($"    {clock.Elapsed.TotalMilliseconds / 2:F1} us an arm");
    }

    // --- two bones ---

    static void TwoBones()
    {
        var random = new Random(3);
        Vector3 Next(float most) => new Vector3(random.NextSingle() - .5f, random.NextSingle() - .5f, random.NextSingle() - .5f) * 2 * most;
        float toward = 0, plane = 0, side = 1, bent = 0;
        for (int i = 0; i < 4000; i++)
        {
            Vector3 root = Next(1), mid = root + Vector3.Normalize(Next(1)) * .3f, end = mid + Vector3.Normalize(Next(1)) * .25f, pole = Next(1);
            var goal = root + Vector3.Normalize(Next(1)) * (.06f + .48f * random.NextSingle());
            TwoBone.Toward(root, mid, end, goal, pole, out var upper, out var at, out var lower);
            var elbow = root + Vector3.Transform(mid - root, upper);
            var hand = elbow + Vector3.Transform(Vector3.Transform(end - mid, upper), lower);
            toward = MathF.Max(toward, Vector3.Distance(hand, goal) + Vector3.Distance(elbow, at));
            var way = Vector3.Normalize(goal - root);
            Vector3 Off(Vector3 v) => v - way * Vector3.Dot(v, way);
            side = MathF.Min(side, Off(pole).Length() < .05f || Off(at - root).Length() < .01f ? 1 : Vector3.Dot(Vector3.Normalize(Off(at - root)), Vector3.Normalize(Off(pole))));
            TwoBone.InPlane(root, mid, end, goal, out lower, out var whole);
            hand = root + Vector3.Transform(mid + Vector3.Transform(end - mid, lower) - root, whole);
            plane = MathF.Max(plane, Vector3.Distance(hand, goal));
            // The joint turns about the hinge it had: across its own bend nothing changes.
            var hinge = Vector3.Normalize(Vector3.Cross(root - mid, end - mid));
            bent = MathF.Max(bent, MathF.Abs(Vector3.Dot(Vector3.Transform(end - mid, lower), hinge)));
        }
        Check("two bones reach toward a pole", toward < 2e-4f && side > .999f, $"{toward * 1000:F3} mm, pole {side:F4}");
        Check("two bones reach in their own plane", plane < 3e-4f && bent < 1e-4f, $"{plane * 1000:F3} mm, {bent * 1000:F3} mm out of it");
        TwoBone.InPlane(default, new(0, -.3f, 0), new(0, -.6f, 0), new(0, -.4f, 0), out var straight, out _);
        TwoBone.InPlane(default, new(0, -.3f, 0), new(0, -.6f, 0), new(0, -.4f, 0), out var hinted, out _, Vector3.UnitZ);
        Check("a straight limb bends only with a hint", straight == Quaternion.Identity && Degrees(hinted, Quaternion.Identity) > 60);
        Check("a limb without length is refused", !TwoBone.Toward(default, default, Vector3.UnitX, Vector3.UnitY, default, out _, out _, out _) && !TwoBone.InPlane(default, Vector3.UnitX, Vector3.UnitX, Vector3.UnitY, out _, out _));
        Check("a limb asked for nowhere is refused", !TwoBone.Toward(default, Vector3.UnitX, Vector3.UnitX * 2, new(float.NaN), default, out _, out _, out _));
        var opposite = TwoBone.Between(Vector3.UnitX * 3, -Vector3.UnitX);
        Check("a turn to the opposite way is half a turn", Vector3.Distance(Vector3.Transform(Vector3.UnitX, opposite), -Vector3.UnitX) < 1e-5f && TwoBone.Between(default, Vector3.UnitX) == Quaternion.Identity);
    }
}
