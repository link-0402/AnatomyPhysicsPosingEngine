using Ape;
using System.Numerics;

// Each check prints one line. The exit code is the number of failed checks.
var failed = 0;

void Check(string name, bool ok, string detail = "") {
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {name}{(detail.Length > 0 ? ": " + detail : "")}");
    if(!ok) failed++;
}

static bool Near(float actual, float expected, float tolerance = 1e-5f) =>
    MathF.Abs(actual - expected) <= tolerance;

if (args.Length == 0 || args.Contains("contacttests")) FingerTests.Run(Check);
if (args.Length == 0 || args.Contains("contacttests")) HandFitTests.Run(Check);
if (args.Length == 0 || args.Contains("contacttests")) PalmChoiceTests.Run(Check);
if (args.Length == 0 || args.Contains("contacttests")) HandHoldTests.Run(Check);
if (args.Length == 0 || args.Contains("contacttests")) HandPoseTests.Run(Check);
if (args.Length == 0 || args.Contains("contacttests")) SurfaceHandTests.Run(Check);
if (args.Length == 0 || args.Contains("contacttests")) HoldTests.Run(Check);
if (args.Length == 0 || args.Contains("contacttests")) LimpTests.Run(Check);
if (args.Length == 0 || args.Contains("turntests")) ArmTurnTests.Run(Check);
if (args.Length == 0 || args.Contains("turntests")) ArmCarryTests.Run(Check);
if (args.Contains("turntests")) {
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

// "round3" and "round4" run only the clearance's edge cases.
if (args.Contains("round3")) {
    RoundThree.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("open")) {
    OpenSurface.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("skintests")) {
    SkinSurfaceTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("round4")) {
    RoundFour.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("pointtests")) {
    PointTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("readertests")) {
    ReaderTests.Run(Check);
    if (args.Length >= 2 && args[0] == "readertests") ReaderReference.Real(args[1], Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("shapetests")) {
    ShapeTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("partstests")) {
    PartsTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("crowdtests")) {
    CrowdTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("hittests")) {
    HitTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("posingtests")) {
    PosingTests.Run(Check);
    ArmGuideTests.Run(Check);
    AxisGripTests.Run(Check);
    ArmGuideDriverTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Length == 0 || args.Contains("bodytests")) BodyControlTests.Run(Check);
if (args.Length == 0 || args.Contains("bodytests")) StanceTests.Run(Check);
if (args.Length == 0 || args.Contains("bodytests")) StanceGlideTests.Run(Check);
if (args.Length == 0 || args.Contains("bodytests")) StandingTests.Run(Check);
if (args.Length == 0 || args.Contains("bodytests")) MeetingTests.Run(Check);
if (args.Contains("bodytests")) {
    BodyReachTests.Run(Check);
    if (args.Length >= 3 && args[0] == "bodytests")
        foreach (var idle in args.Skip(2))
            BodyReachMotion.Run(args[1], idle, Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Length == 0 || args.Contains("throattests")) ThroatHoldTests.Run(Check);
if (args.Contains("throattests")) {
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("elbowtests")) {
    ElbowTests.Run(Check);
    CarriedArmTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("steadytests")) {
    SteadyTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("contacttests")) {
    ContactTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("drivertests")) {
    ArmTests.RunDriver(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("graspshowtests")) {
    ArmTests.RunGraspShow(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

// (the planned strokes alone: seconds, the rest of grasptests takes minutes)
if (args.Contains("stroketests")) {
    ArmTests.RunStrokeContact(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("grasptests")) {
    ArmTests.RunGrasp(Check);
    ArmTests.RunStrokeContact(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("stilltests")) {
    ArmTests.RunStill(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

if (args.Contains("armtests")) {
    ArmTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

// "fixture <folder>" describes a recording and checks its checksum; "fixtures" runs only the loader's tests.
if (args.Length >= 2 && args[0] == "fixture")
    return FixtureTests.Describe(args[1]);

// "points <folder>" measures the live points on a recording; "own" or "every" after it picks one body.
if (args.Length >= 2 && args[0] == "points") {
    using var recording = Ape.Fixtures.Fixture.Load(args[1]);
    return RealPoints.Table(recording, !args.Contains("every"), !args.Contains("own")) ? 0 : 1;
}

// "outfits <folder> [name]" measures the live points on vanilla outfits, each as one joined body.
if (args.Length >= 2 && args[0] == "outfits")
    return Outfits.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;

// "arm <recording> [frame] [right|left|cost]" and "armoutfits <folder> [names]" measure the arm solver, "armclips <file> <recording>" its limits.
if (args.Length >= 2 && args[0] == "arm")
    return ArmBench.Table(args[1], args.Length > 2 ? int.Parse(args[2]) : 199, args.Length > 3 ? args[3] : "") ? 0 : 1;
if (args.Length >= 2 && args[0] == "grip")
    return GripBench.Table(args[1], args.Length > 2 ? int.Parse(args[2]) : 199, args.Length > 3 ? int.Parse(args[3]) : 0) ? 0 : 1;
// "grasphands <folder> [name]" closes real characters' hands round tubes.
if (args.Length >= 2 && args[0] == "grasphands")
    return ArmTests.HandsTable(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
if (args.Length >= 2 && args[0] == "way")
    return WayBench.Table(args[1], args.Length > 2 ? int.Parse(args[2]) : 199) ? 0 : 1;
// "slide <recording> [frame] [right|left]" and "slideoutfits <folder> [names]" measure a hand dragged over the body.
if (args.Length >= 2 && args[0] == "slide")
    return SlideBench.Table(args[1], args.Length > 2 ? int.Parse(args[2]) : 199, args.Length > 3 ? args[3] : "") ? 0 : 1;
if (args.Length >= 2 && args[0] == "slideoutfits")
    return SlideBench.OutfitTable(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "motion <recording> [frame] [right|left]" measures what the shown arm reaches, how evenly it moves, how deep it goes and what it costs.
if (args.Length == 4 && args[0] == "deeps")
    return MotionBench.Deeps(args[1], int.Parse(args[2]), args[3]) ? 0 : 1;
if (args.Length == 3 && args[0] == "searches")
    return MotionBench.Searches(args[1], int.Parse(args[2])) ? 0 : 1;
if (args.Length == 4 && args[0] == "again")
{
    MotionBench.Again(args[1], int.Parse(args[2]), args[3]);
    return 0;
}

if (args.Length >= 2 && args[0] == "motion")
    return MotionBench.Table(args[1], args.Length > 2 ? int.Parse(args[2]) : 1, args.Length > 3 ? args[3] : "") ? 0 : 1;
// "otherarm <recording> [frame] [outfits]" measures what a hand can hold of the own other arm, hanging and swung forward to meet it.
if (args.Length >= 2 && args[0] == "otherarm")
    return OtherArmBench.Table(args[1], args.Length > 2 ? int.Parse(args[2]) : 199, args.Length > 3 ? args[3] : "bodysuit_c0201,midriff_c0201,minidress_c0201,robe_c0101,coat_c0101,plate_c0101") ? 0 : 1;
// "pair <recording> [frame] [right|left] [front|back|beside]" and "pairoutfits <recording> <folder> [names]": a hand on somebody else.
if (args.Length >= 2 && args[0] == "pair")
    return PairBench.Table(args[1], args.Length > 2 ? int.Parse(args[2]) : 199, args.Length > 3 ? args[3] : "", args.Length > 4 ? args[4] : "") ? 0 : 1;
if (args.Length >= 2 && args[0] == "armcost")
    return ArmCostBench.Table(args[1]) ? 0 : 1;
if (args.Length >= 2 && args[0] == "lean")
    return LeanBench.Table(args[1], args.Length > 2 ? args[2] : "", args.Length > 3 ? args[3] : "") ? 0 : 1;
// "toward <recording> [cm]" measures how near the fingertips of an arm that reaches out get to somebody else's skin.
if (args.Length >= 2 && args[0] == "toward") {
    if (args.Length > 2 && args[2] == "own") TowardBench.Own(args[1]);
    else TowardBench.Table(args[1], args.Length > 2 ? args[2] : "");
    return 0;
}
if (args.Length >= 2 && args[0] == "sway") {
    SwayBench.Table(args[1], args.Length > 2 ? args[2] : "", args.Length > 3 ? args[3] : "");
    return 0;
}
// "still <recording> [right|left]" measures how much a hand moves that is left alone on a body that dances.
if (args.Length >= 2 && args[0] == "still")
    return StillBench.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
if (args.Length >= 3 && args[0] == "pairoutfits")
    return PairBench.OutfitTable(args[1], args[2], args.Length > 3 ? args[3] : "") ? 0 : 1;
if (args.Length >= 2 && args[0] == "gripoutfits")
    return GripBench.OutfitTable(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
if (args.Length >= 2 && args[0] == "armoutfits")
    return ArmBench.OutfitTable(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
if (args.Length >= 3 && args[0] == "armclips") {
    using var recording = Ape.Fixtures.Fixture.Load(args[2]);
    return ArmBench.Clips(args[1], recording.Bodies.First(b => b.Skin != null).ToBodyData()) ? 0 : 1;
}

// "hands <folder> [name]" measures the hands of real characters and checks them against the mesh.
if (args.Length >= 2 && args[0] == "hands")
    return HandCases.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;

// "shape <folder> [name]" measures the build of real characters and checks it against the mesh.
if (args.Length >= 2 && args[0] == "shape")
    return ShapeCases.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;

// "parts <folder> [name]" measures the openings, shaft, testicles, tail, ears, lips and tongue of real characters and checks them against the mesh.
if (args.Length >= 2 && args[0] == "parts")
    return PartsCases.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "contact <folder> [name]" settles palms on real characters and crosses their legs.
if (args.Length >= 2 && args[0] == "contact")
    return ContactBench.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "palms <folder> [name] [timed]" lets hands go on a partner standing in front.
if (args.Length >= 2 && args[0] == "palms")
    return ContactBench.Palms(args[1], args.Length > 2 && args[2] != "timed" ? args[2] : "", args.Contains("timed")) ? 0 : 1;
// "steady <folder> [name]" drags a hand onto and into a partner in small steps.
if (args.Length >= 2 && args[0] == "steady")
    return ContactBench.Steady(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "rests <folder> [name] [timed]" lets hands go all over a character and a partner and measures how natural they look.
if (args.Length >= 2 && args[0] == "rests")
    return RestBench.Table(args[1], args.Length > 2 && args[2] != "timed" ? args[2] : "", args.Contains("timed")) ? 0 : 1;
// "limbs <folder> [name]" checks sides, foot and hip drags and palms on a face against the exact winding number.
if (args.Length >= 2 && args[0] == "limbs")
    return LimbBench.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "drawn <folder> [name]" drags feet, hips and hands on characters that Customize+ draws off their bones.
if (args.Length >= 2 && args[0] == "drawn")
    return DrawnBench.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "armdrags <folder> [name]" drags a whole arm past real bodies in very small steps.
if (args.Length >= 2 && args[0] == "armdrags")
    return ContactBench.Drags(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;

// "crowd <folder>..." measures what a crowd costs, "crowddigest <folder>..." prints a number for all that is read, to compare versions.
if (args.Length >= 2 && args[0] == "crowd")
    return CrowdBench.Table(args[1..]) ? 0 : 1;
if (args.Length >= 2 && args[0] == "crowddigest")
    return CrowdBench.Digests(args[1..]) ? 0 : 1;
// "hits <folder> [name]" throws balls at the thinned surface of real characters and at all of their mesh.
if (args.Length >= 2 && args[0] == "hits")
    return HitBench.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "reader <folder> [name]" reads real characters and measures what comes out.
if (args.Length >= 2 && args[0] == "reader")
    return ReaderCases.Table(args[1], args.Length > 2 ? args[2] : "") ? 0 : 1;
// "races <folder>" compares the possible moves for bones the wearer's race leaves out.
if (args.Length > 0 && args[0] == "races") {
    if (args.Length != 2) {
        Console.Error.WriteLine("usage: races <reader folder>");
        return 1;
    }
    RaceBench.Table(args[1]);
    return 0;
}

// "fixture-write <new folder>" writes the loader tests' recording, to try "fixture" on.
if (args.Length >= 2 && args[0] == "fixture-write") {
    FixtureWriter.Write(args[1]);
    return 0;
}

if (args.Contains("fixtures")) {
    FixtureTests.Run(Check);
    Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
    return failed;
}

var identity = Matrix4x4.Identity;
var x = Vector3.UnitX;
var y = Vector3.UnitY;
var z = Vector3.UnitZ;
var origin = Sweep.Ball(default);
var (scene, fitted) = Synthetic.Sphere();
var body = scene.Bodies[0].Body;
var caps = new CapsuleBody(scene, fitted);
var rigid = new RigidSurface(scene);
var mesh = new MeshReference(scene);
var combined = new RefinedClearance(caps, rigid);
IBodyClearance[] all = [caps, rigid, combined, mesh];
var outer = Sweep.Ball(x * .12f, .01f);
foreach (var provider in all) {
    var name = provider.GetType().Name;
    var deep = provider.Query(origin);
    Check($"{name} signs the centre of a closed sphere",
        deep.Quality == Quality.ProvenInside && Near(deep.Gap, -.1f, .003f), deep.ToString());
    Check($"{name} measures a ball along a vertex normal", Near(provider.Query(outer).Gap, .01f));

    var last = provider.Query(origin);
    bool continuous = true;
    for (int i = 1; i <= 100; i++) {
        var next = provider.Query(Sweep.Ball(.0015f * i * x));
        continuous &= MathF.Abs(next.Gap - last.Gap) <= .001501f + last.Error + next.Error;
        last = next;
    }
    Check($"{name} continuous over the sphere boundary", continuous);
    Check($"{name} rejects invalid queries", provider.Query(Sweep.Ball(x, -1)).Quality == Quality.Unavailable &&
        provider.Query(Sweep.Ball(new(float.NaN))).Quality == Quality.Unavailable);
}

var (pill, links) = Synthetic.Pill();
var across = new Sweep(-x * .152f, x * .168f, .002f, .012f);
var exact = new MeshReference(pill).Query(across);
// At the centre of the inscribed 20-gon the distance to a side is r cos(pi/20).
float expected = -.1f * MathF.Cos(MathF.PI / 20) - (.002f + .01f * .152f / .32f);
Check("continuous tapered sweep through a pill", Near(exact.Gap, expected, .000012f), exact.ToString());
foreach (IBodyClearance provider in new IBodyClearance[] { new CapsuleBody(pill, links), new RigidSurface(pill) }) {
    var hit = provider.Query(across);
    Check($"{provider.GetType().Name} bounds depth between samples", hit.Quality == Quality.ProvenInside &&
        MathF.Abs(hit.Gap - exact.Gap) <= hit.Error + exact.Error, hit.ToString());
}

// A 1 mm obstacle between the two middle samples of a long sweep.
var tiny = new CapsuleBody(scene, [new(new(1, 0), 0, default, .001f, 0, default, .001f, 0)]);
var missed = tiny.Query(new(-.315f * x, .325f * x, 0, 0));
Check("between-sample miss cannot prove clear", missed.Gap > 0 && missed.Quality == Quality.Unknown &&
    missed.Gap - missed.Error <= -.001f, missed.ToString());
var taper = new CapsuleBody(scene, [new(new(1, 0), 0, default, .02f, 0, .2f * y, .12f, 0)]);
Check("taper shifts the closest point toward the wider end",
    Near(taper.Query(Sweep.Ball(.1f * y + .05f * x)).Gap, .05f * MathF.Sqrt(.75f) - .07f));
Check("contained sweep uses larger endpoint", Near(mesh.Query(new(x * .12f, x * .125f, 0, .02f)).Gap, .005f));

var (bent, _) = Synthetic.Bent();
var joint = Vector3.Lerp(x * .06f, Vector3.Transform(x * .06f, Synthetic.Bend), .5f);
var straight = new BodySnapshot(new BodyPose(1, bent.Bodies[0].Body, [identity, identity], Vector3.One, identity));
var before = new RigidSurface(straight);
var after = new RigidSurface(bent);
var bentMesh = new MeshReference(bent);
var atJoint = Sweep.Ball(joint);
Check("blended ring moves with the bend", before.Query(atJoint).Gap < -.01f &&
    Near(after.Query(atJoint).Gap, 0) && Near(bentMesh.Query(atJoint).Gap, 0));
Check("inside survives the joint seam", after.Query(origin).Quality == Quality.ProvenInside &&
    Near(after.Query(origin).Gap, bentMesh.Query(origin).Gap));

var (pair, both) = Synthetic.Pair();
Part[] omit = [new(1, 0)];
foreach (var provider in new IBodyClearance[] { new CapsuleBody(pair, both), new RigidSurface(pair), new MeshReference(pair) }) {
    var other = provider.Query(origin, omit);
    Check($"{provider.GetType().Name} masks only the named actor's piece",
        other.Part == new Part(2, 0) && Near(other.Gap, .2f) &&
        provider.Query(origin, [new(1, 0), new(2, 0)]).Quality == Quality.Unavailable);
}
var partial = new CapsuleBody(pair, both.AsSpan(1));
Check("missing coverage cannot clear", partial.Query(outer).Quality == Quality.Unavailable &&
    partial.Query(outer, omit).Quality == Quality.ProvenClear);

foreach (var mode in new[] { PieceMode.Ignore, PieceMode.Barrier, PieceMode.BodySurface }) {
    var sheet = Synthetic.Sheet(mode).Snapshot;
    foreach (var provider in new IBodyClearance[] { new RigidSurface(sheet), new MeshReference(sheet) }) {
        var back = provider.Query(Sweep.Ball(x * .115f));
        float target = mode == PieceMode.Ignore ? .015f : mode == PieceMode.Barrier ? .005f : -.005f;
        Check($"{provider.GetType().Name} sheet {mode}", Near(back.Gap, target) &&
            Near(provider.Query(Sweep.Ball(x * .125f)).Gap, mode == PieceMode.Ignore ? .025f : .005f) &&
            Near(provider.Query(Sweep.Ball(x * .115f), [new(1, 1)]).Gap, .015f) &&
            provider.Query(origin).Gap < -.095f, back.ToString());
    }
}

var (scaled, scaledLinks) = Synthetic.Scaled();
var anisotropic = new CapsuleBody(scaled, scaledLinks);
var nearLongAxis = Sweep.Ball(x * .19f);
Check("scaled capsule cannot clear through a stretched solid",
    anisotropic.Query(nearLongAxis).Quality == Quality.Unknown &&
    new RefinedClearance(anisotropic, new RigidSurface(scaled)).Query(nearLongAxis).Quality == Quality.ProvenInside);
foreach (var provider in new IBodyClearance[] { new RigidSurface(scaled), new MeshReference(scaled) })
    Check($"{provider.GetType().Name} uses world metres on both axes",
        Near(provider.Query(Sweep.Ball(x * .21f)).Gap, .01f) && Near(provider.Query(Sweep.Ball(z * .06f)).Gap, .01f));

var matrices = new[] { Matrix4x4.CreateTranslation(.3f, 0, 0) };
var moved = new BodySnapshot(new BodyPose(1, body, matrices, new(-1, 1, 1), Matrix4x4.CreateRotationZ(MathF.PI / 2)));
matrices[0] = identity;
var atMoved = Sweep.Ball(y * -.3f);
Check("snapshot owns the pose and permits reflections", new RigidSurface(moved).Query(atMoved).Gap < -.095f &&
    new MeshReference(moved).Query(atMoved).Gap < -.095f && rigid.Query(atMoved).Gap > .19f);

var bind = Matrix4x4.CreateScale(1.27f, 1, 1) * Matrix4x4.CreateTranslation(.1f, 0, 0);
var bound = new BodyData([new("root", -1, bind)], body.Positions.ToArray(),
    body.Positions.ToArray().Select(_ => new Influence[] { new(0, 1) }).ToArray(),
    body.Pieces.ToArray(), [body.Faces(0).ToArray()]);
var neutral = new BodySnapshot(new BodyPose(1, bound, [bind], Vector3.One, identity));
Check("nontrivial inverse bind preserves the neutral surface", neutral.IsComplete &&
    Near(new RigidSurface(neutral).Query(outer).Gap, .01f) && Near(new MeshReference(neutral).Query(outer).Gap, .01f));

var mixed = new BodyData([new("a", -1, identity), new("b", 0, identity)], body.Positions.ToArray(),
    body.Positions.ToArray().Select(_ => new Influence[] { new(0, .5f), new(1, .5f) }).ToArray(),
    body.Pieces.ToArray(), [body.Faces(0).ToArray()]);
var collapsed = new BodySnapshot(new BodyPose(1, mixed, [identity, Matrix4x4.CreateScale(-1, -1, 1)], Vector3.One, identity));
Check("collapsed blend cannot certify clearance", new RigidSurface(collapsed).Query(outer).Quality == Quality.Unknown &&
    new MeshReference(collapsed).Query(outer).Quality == Quality.Unknown);

var tetra = new BodyData(mixed.Bones.ToArray(), [default, x, y, Vector3.One],
    Enumerable.Range(0, 4).Select(_ => mixed.Weights(0).ToArray()).ToArray(),
    [new("tetrahedron")], [[new(0, 2, 1), new(0, 1, 3), new(1, 2, 3), new(2, 0, 3)]]);
// The signed-volume test is gone: a tetrahedron posed flat winds zero times off its plane and
// measures like a sheet, both layers of it.
var flat = new BodySnapshot(new BodyPose(1, tetra, [identity, Matrix4x4.CreateScale(1, 1, -1)], Vector3.One, identity));
var above = Sweep.Ball(new(.12f, .1f, .05f));
foreach (IBodyClearance provider in new IBodyClearance[] { new RigidSurface(flat), new MeshReference(flat) })
    Check($"{provider.GetType().Name} flat tetrahedron is a double sheet", tetra.Reliable(0) &&
        provider.Query(outer) is { Quality: Quality.ProvenInside } on && Near(on.Gap, -.01f) &&
        provider.Query(above) is { Quality: Quality.ProvenClear } off && Near(off.Gap, .05f),
        $"{provider.Query(outer)} / {provider.Query(above)}");

// One triangle labelled closed is an open skin: decided far away, ambiguous right over it.
var broken = new BodyData([new("bone", -1, identity)], [default, x, y],
    [[new(0, 1)], [new(0, 1)], [new(0, 1)]], [new("hole")], [[new(0, 1, 2)]]);
var hole = new BodySnapshot(new BodyPose(1, broken, [identity], Vector3.One, identity));
foreach (IBodyClearance provider in new IBodyClearance[] { new RigidSurface(hole), new MeshReference(hole) }) {
    var far = provider.Query(Sweep.Ball(new(.25f, .25f, 2)));
    var over = provider.Query(Sweep.Ball(new(.25f, .25f, .01f)));
    Check($"{provider.GetType().Name} open mesh labelled closed answers by winding number", broken.Reliable(0) &&
        far.Quality == Quality.ProvenClear && Near(far.Gap, 2, 1e-4f) && over.Quality == Quality.Unknown &&
        over.Gap - over.Error <= -.0099f && over.Gap + over.Error >= .0099f, $"{far} / {over}");
}
var missing = new BodySnapshot(new BodyPose(1, body, [], Vector3.One, identity));
Check("missing pose is unavailable", new CapsuleBody(missing, fitted).Query(origin).Quality == Quality.Unavailable &&
    new RigidSurface(missing).Query(origin).Quality == Quality.Unavailable &&
    new MeshReference(missing).Query(origin).Quality == Quality.Unavailable);
Check("compression changes classification only", Clearance.From(-.125f, .125f, default, .25f).Quality == Quality.ProvenClear &&
    Clearance.From(-.125f, .125f, default, 0).Quality == Quality.Unknown &&
    rigid.Query(origin, compression: .11f).Quality == Quality.ProvenClear);
Check("composite culls clear and refines both ambiguous and blocked",
    combined.Query(outer) == caps.Query(outer) && combined.Query(origin) == rigid.Query(origin) &&
    combined.Query(Sweep.Ball(x * .101f)) == rigid.Query(Sweep.Ball(x * .101f)));

var shortSweep = new Sweep(.11f * x, .12f * x, 0, .001f);
foreach (var provider in all) {
    Part[] mask = [new(7, 0)];
    provider.Query(shortSweep, mask);
    long bytes = GC.GetAllocatedBytesForCurrentThread();
    for (int i = 0; i < 10; i++) provider.Query(shortSweep, mask);
    bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
    Check($"{provider.GetType().Name} masked sweeps allocate nothing", bytes == 0, $"{bytes} B");
}
Check("queries allocate nothing and intervals cover the reference", Bench.Run());
RegionTests.Run(Check);
SkinSurfaceTests.Run(Check);
RoundThree.Run(Check);
RoundFour.Run(Check);
OpenSurface.Run(Check);
PointTests.Run(Check);
ArmTests.RunStrokeContact(Check);
ArmTests.Run(Check);
ArmTests.RunDriver(Check);
ReaderTests.Run(Check);
ShapeTests.Run(Check);
PartsTests.Run(Check);
CrowdTests.Run(Check);
HitTests.Run(Check);
PosingTests.Run(Check);
BodyReachTests.Run(Check);
ElbowTests.Run(Check);
CarriedArmTests.Run(Check);
ContactTests.Run(Check);
SteadyTests.Run(Check);
FixtureTests.Run(Check);
HumanBench.Run(Check);

Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
return failed;
