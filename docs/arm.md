# The arm

A hand on a chosen spot of a body, with an arm that a person could make and that stays out of the body. Or none:
the solver says so instead of giving an arm that goes through.

```csharp
var rig = new ArmRig(body, left);              // once per body, needs the game's bone names
var solver = new ArmSolver(rig);               // one per hand

// Each frame:
var frame = rig.Read(model, modelToWorld);     // where the arm hangs now
var state = solver.Update(frame, new ArmAsk(spot, outward), clearance, own, seconds);
if (state == ArmState.Held)
    solver.Pose.Write(rig, frame, model, modelToWorld);
```

All lengths are metres in the common space of the [body clearance](clearance.md), all angles degrees. `spot` is on
the skin, `outward` the way the skin faces there, taken over about a palm's width. `own` names the parts of the
body that are this arm, and a `PointSurface` must be bound to the same ones. Pass a direction for the fingers and
how far the hand may turn off it, or leave it out for any turn that suits the arm.

`Update` allocates nothing. A hand at rest costs about 18 body queries a frame, 66 at most in 99 of 100 frames: 0.2 to
0.3 ms. One that slides 5 mm a frame needs more where its arm has to give way: about 90 queries in one frame of ten,
about 240 in one of a hundred, 2 to 3 ms. A search takes about 14 calls of 60 queries and 1 ms each, 53 calls
at most so far.

The arm is read as it is this frame: bones scaled with all that hangs on them are longer, and the limbs tested with
them. A mirrored body or bone is not usable.

## States

| State | Meaning | What the caller does |
| --- | --- | --- |
| None | The spot, the frame or the way the skin faces is not usable | Nothing, ask again: a hold or a search goes on with the next good frame |
| Searching | Still looking | Call again next frame |
| Held | `Pose` is valid for this frame | Write it |
| Lost | The held arm no longer fits and none was found within a step | Blend out from `Pose`, then `Release` to search anew |
| Refused | No arm can hold this spot | Nothing. It looks again by itself: at once when the spot is 25 mm away, and every half second when it moved 5 mm, staying Refused until there is an arm |

`Pose` moves the elbow and the wrist by at most 25 mm from one held frame to the next. A pose further away is only
reached by a new search. How to get there without a jump: see The way there.

A spot may move while it is searched for. One that jumps begins the search again. One that drifts does not, but the
search starts over once instead of refusing. After the second time it is refused: on two bodies that both breathe a spot
never stops drifting, and the search would never end.
A held hand follows a given direction that turns up to 5 degrees a frame. When the direction jumps, is given for the
first time or is no longer given, the hand stays as it lies, if that is within its limit.

## What is solved

A hand on a spot leaves the arm four choices: the hand's turn on the skin, the elbow's swing about the line from
shoulder to wrist, and the collarbone's raise and forward turn. Three more numbers fit the palm: lift takes it up
to 2 cm off the spot where the skin is hollow, pitch and rock tip it by up to 20 degrees. `ArmSetting` holds these seven,
and `Grip` two bends for every finger. `ArmPose.Build` makes the whole arm of them, collarbone to hand, exactly. What is
tested is what is written.

- **Search.** Seat the hand first, at every 10 degrees of turn: it does not depend on the arm. Then judge the joints
  of every arm on a grid, which needs no body query, sort by comfort, and test against the body best first. A limb
  that is 5 cm inside rules out every arm whose joints lie less than that away. From the nearest misses, walk
  toward more room. Then the same with softer flesh (see The limbs). Only then is the spot refused.
- **Hold.** Rebuild the arm from the same choices for this frame's spot and body, and test all of it. Each frame
  tries one small step toward comfort, which must pass the test itself, lets the palm down again and closes the fingers.
  When the held arm fails, seat the hand anew and climb toward more room, then do the same from turns of the hand
  beside it, for about 200 queries.
- **Dead bands.** The arm gives way with less than 3 mm to spare and goes back toward comfort only down to 6 mm. The
  hand comes down from 5 mm to 3 mm. With one threshold for both ways the arm went back and forth on a breathing body.
- **A palm lifted 3 mm or more** is seated anew every 8 frames, and when it would lie 2 mm lower that way, it goes there at 4 cm a
  second, lift and tips together, while the fingers open. In small steps of one kind it stays up: an edge of it or a finger is always
  in the way. Before, a hand that had slid over the body hovered up to 2 cm above it.

Comfort only chooses among arms that pass. It is the distance from where the game's own clips have the elbow and
the collarbone for that place of the wrist, a straight wrist, and the hand turned as meant.

## The limits

Measured on 484 clips of the game, five races, both arms, 128,954 samples. `Take` is for a new arm, `Keep` a little
wider for one that is held. Each joint answers with its share of the limit, 1 is at it.

| Joint | Take | Keep |
| --- | --- | --- |
| Shoulder | how far back, across and rolled, by a table over the arm's height | 7 to 8 degrees more |
| Elbow | bend 5 to 150 | 3 to 156 |
| Wrist, forward and back | 72 each way | 80 |
| Wrist, thumb side and little finger side | 29 and 35 | 35 and 42 |
| Forearm roll | 88 each way | 98 |

The two bends of the wrist share one ellipse. They are taken in the frame of the hand after its roll: in the
forearm's frame they mix as soon as the forearm rolls. 95.6 % of the clips' samples lie inside keep, and 90.9 %
inside take. The rest are mostly resting and leaning poses that bend the wrist further.

The elbow only bends. A pose that turns it sideways is no arm.

## The limbs

The arm meets the body as tapered limbs: the upper arm from 42 % of its length (above that is the shoulder's own
flesh, inside the body in any pose), the forearm, the wrist, three across the palm, four fingers and the thumb. Their radii
are measured on the body's mesh, palm and fingers as [reader.md](reader.md) says under Hands. The palm is deeper at its heel: flat on the
skin, the hand's bones slope down 8 to 10 degrees toward the knuckles. A finger has two, one to each side of its middle joint. They stop at the strongest bare arm the game has: a wider sleeve is cloth, and
cloth gives. So a wide sleeve can go a few centimetres into the body where the arm in it does not.

The forearm and wrist may press in 6 mm, the hand 5 mm, the upper arm 10 mm. A new arm needs 3 mm to spare, the hand and wrist
do not: they lie on the skin. Where no arm fits like that, flesh gives: the search goes over the same arms again with
9 mm more for the upper arm, forearm and wrist, least deep first, and the hold keeps that (`Give`). The hand gets
nothing extra. The game's own idle arms go 15 to 34 mm in.

## The grip

The palm lies along the skin, and every finger closes by itself until it lies 1 mm in it: first both joints, then the
second alone once the first part touches. A gap divided by the longest lever to the joint gives a turn that cannot go too
far. The fingers close at 150 degrees a second, so they do it while the hand lands. A finger with nothing in its reach
stays relaxed, 12 degrees bent.

The answer of a `PointSurface` is a few millimetres too near where skin curves, so there a finger can stay that far off.
Close to the hole an arm left out of the body leaves, it now and then takes free space for body. A finger that closed into
such a place goes back to where it was and stays there until the hand has moved 5 mm.

## Sliding

```csharp
var slide = new ArmSlide(rig);                 // one per hand, in place of the solver

var state = slide.Update(frame, new ArmAsk(spot, outward), points, own, seconds);
if (state == ArmState.Held)
    slide.Solver.Pose.Write(rig, frame, model, modelToWorld);   // the hand lies on slide.Spot
```

A solver alone holds the spot it is given or lets go. `ArmSlide` drags the hand toward the asked spot instead, which may be
anywhere on the skin, and keeps the spot it really holds (`Spot`). It needs a `PointSurface`: that is the skin it goes over,
smoothed over 8 mm for the place and 20 mm for the way it faces, clothes included.

- **A step** is at most 5 mm, two a frame, 80 cm a second. One that no arm can make is taken back as if it had never been tried.
  A frame spends 120 queries on steps, and the ways left over are tried in the next one. A drag to the edges and back costs about 35
  queries at the median, 200 in one frame of a hundred, 360 at most.
- **At an edge** it tries ways up to 75 degrees off, the more off the slower, always nearer to the asked spot, and keeps to the
  side it chose. With none it stands still (`AtEdge`) until the asked spot moves over the skin.
- **When the body comes in**, it goes back to where it stood a little earlier, else to any spot within 1 cm, with a short look at each before a long one, and keeps from that
  edge for 2 seconds, twice as long each time the body pushes it off there again. Only when all of that fails is it Lost. Most of
  the time that takes 30 queries, one time in a hundred more than 500, and about 2,000 in the frame a hand is lost.
- **To another arm.** When it is 2 cm off and gets no nearer, or the asked spot jumps by 12 cm, a second solver looks for an arm at
  the asked spot. Once there is one the hand has it: `Switched` is true for that call, and `Left` is the arm it had. The caller goes
  from one to the other with an `ArmWay` whose animated pose is the old arm, written.
- **At rest** for 0.3 s with the palm lifted or the hand a little beside the asked spot, 8 mm or more together, it looks for an arm
  that gains at least 4 mm, on the asked spot or where it is. That is a change to another arm like any other.
- **A first spot no arm can hold** is given up for the nearest one round it that can be, up to `Reach` away over the skin: 5 cm
  unless told, 15 at most. The places lie 1 cm apart up to 5, then at 7, 10 and 15 cm, twelve to each ring. Those the
  joints rule out are skipped. It takes about 30 frames at the median and 175 at most, and then it is Refused. Once it holds, the hand slides on toward the asked
  spot as far as it gets, so it is at rest only some seconds later. When `Reach` grows after a refusal, only the places further off are looked at.
  A refused spot is looked at again when it moves over the skin, and after a second when the body has moved it by 2 cm. It stays
  Refused meanwhile.

`PointSurface.Anchor` and `Where` carry a spot with the skin round it. An anchor is good for every surface over the same `BodyData` in the same order.

An arm found on a worker thread, as for a preview, is handed over to the slide that is to hold it:

```csharp
ArmStart? found = worker.Start;                // null unless held. A plain value, the worker's surface may go

// Later, in the bone update, with that frame's body and another surface over the same bodies:
if (found is { } start && slide.Begin(start, frame, ask, points, own, seconds))
    slide.Solver.Pose.Write(rig, frame, model, modelToWorld);
```

`Begin` puts the same arm on the body as it is now and tests it as any held one, with up to 200 queries to look for room. When the body has come into it since, the
hand gives way to the nearest place that holds, 5 to 10 mm away, as a held hand does in `Update`. When there is none either, or a body was made anew, it says no,
and `Update` searches as after a click. That no can cost 2,000 queries in one call.
A spot the other slide has searched in vain is handed over too, so a hand that rests beside it is not followed by a search.

## Somebody else's skin

Nothing in the arm knows whose skin it is on. Put both bodies in one scene, yours first, and give each its own root in the same metres:

```csharp
var frame = new ClearanceFrame(new BodySnapshot(me, them));       // once per pair, not in the pose pass
var surface = new PointSurface(frame.Snapshot);
frame.Bind([new(0, myModel, myScale, Matrix4x4.Identity), new(1, theirModel, theirScale, theirRootFromMine)]);   // every frame
surface.Rebind(own);                                              // only your own arm is left out: their arms are in the way
```

A spot on them goes with them (`Anchor`, `Where`). When they are gone, bind them where they were last for the way back: a scene
with one body missing answers nothing.

## Leaning

Some spots on somebody no arm holds from where the shoulder is, above all the middle and the lower front of one who stands close
before you. `ArmLean` finds the smallest turn and lean of the trunk from which there is an arm:

```csharp
var lean = new ArmLean(new BodySnapshot(me, them), rig);          // once per pair, on a worker thread

// On a worker, with copies of this frame's poses, the trunk upright:
if (lean.Find(poses, [new(0, new ArmAsk(spot, outward))], now, hung) is { } to)
    // On the pose, over some time, before the arm is read:
    lean.Apply(to * share, model, hung);
// Once it is there, search the arm anew: Release, then Update as after a click.
```

`TrunkLean` is degrees forward, to the left and over to the left side, shared by the three joints of the spine as 40, 35 and 25 %. The search
goes through 126 of them, -20 to 30 forward, 45 each way round, 15 aside, the smallest first, and makes a whole arm search at each one the joints
allow. The trunk may not get deeper into the others than it is upright, or 1 cm. With two hands given both must have an arm. An arm
that is not asked about goes along as it is and is in the way. It takes 0.1 to 0.9 s to find one, 2.7 s at most, and up to 3.5 s to know there is
none. That is why it runs on a worker.

Leaning forward alone does not help: from 10 degrees on the chests meet, and the shoulder is no better placed. What helps is mostly to turn the
reaching shoulder forward, by 15 to 45 degrees.

## An arm told to another machine

Somebody else's screen needs neither the search nor the mesh to show the arm that was found:

```csharp
ArmTold told = solver.Pose.Tell(frame);                       // wrist, hand's turn, elbow, collarbone, fingers

// There, on a body made of nothing but its bones:
var rig = new ArmRig(new BodyData(bones, [], [], [], []), left);
var pose = rig.Build(rig.Read(model, modelToWorld), told, out float shortBy);
pose.Write(rig, frame, model, modelToWorld);
```

`Wrist` and `Hand` are in the common space. Send them against the skin the hand lies on, or a body that breathes out of step moves away from under
it. A wrist out of reach is pulled in on its line from the shoulder and `shortBy` says how far. Numbers that are not finite give no arm. The limits
are the caller's to check (`ArmLimits.Keep`). `ArmWay.Find` without a clearance gives the way there and back, still round the trunk by its front.

On a recorded body the arm comes out where it was, to a thousandth of a millimetre. A frame of it takes 0.02 ms, and the bones, both rigs and both ways 0.1 MB.

## The way there

```csharp
var way = new ArmWay(rig);                     // one per hand

// Once solver.Pose is there, or when it is to be let go:
if (way.Find(frame, model, modelToWorld, solver.Pose, clearance, own))
    way.Write(share, frame, solver.Pose, model, modelToWorld);   // share: 0 the animation, 1 the held arm
way.Release();                                 // once there: the way back is another one
```

`ArmWay` takes the arm from the animated pose to the held one and back, round the body. The wrist leaves the skin straight
out, goes round the trunk by its front and comes straight down onto the spot, fingers open until the last part. The arm is
tested at ten places of the way and halfway between them. Where a limb would be in the body, that place is moved, wrist and
elbow, until it is not. A limb may be as deep in the body as the animation has it. An elbow that has to hurry from one place
to the next counts too. What is written goes the same way round as what was tested, there and back.

`Find` takes as many calls as it needs, and allocates nothing. From an arm at the side it makes about 180 body queries, from
a hand elsewhere on the body about 250, 3,000 at most. `Excess` says how much deeper than allowed the way still goes.
`Write` always goes along it, or along the best one so far while `Find` is still looking: a hand has to get back somehow.

## Round a shaft, into an opening

`ArmSolver` lays a hand on skin. `ArmGrasp` holds by the shape of what it holds instead: a hand round a tube, or fingers
into an opening.

```csharp
var grasp = new ArmGrasp(rig);                     // one per hand
var tube = new GraspTube();                        // filled every frame
tube.Set(parts.Tube, model, modelToWorld);         // or tube.Add(middle, radius) ring by ring, root to tip

grasp.Tube(frame, tube, share, thumbToTip, clearance, own, shaftParts, seconds);   // share: 0 the root, 1 the tip
grasp.Finger(frame, GraspOpening.From(opening, model, modelToWorld), depth, 0b01, clearance, own, seconds);
if (grasp.State == ArmState.Held) grasp.Pose.Write(rig, frame, model, modelToWorld);
```

- The hand follows from a few numbers exactly. Round a tube the palm lies on it across the fingers' roots, pressed in
  1 mm, and each finger closes until it first touches the tube, measured on the tube itself, walked in 6 degree
  steps so that none passes through it: none more than 1 mm in. The thumb is opposed there (`ArmPose.Opposed`): it leaves the
  palm, closes the other way round than the fingers, and stops on the tube or, round a thin one, on the fingers. In the palm
  hold and with fingers in an opening it lies flat, beside the palm.
  In an opening the inserted fingers' tips are at the depth along the way in, to a hundredth of a millimetre.
- Only the arm and the rest of the hand are searched: the way round the tube or about the way in (every 15 degrees), the
  knuckles of inserted fingers (0 to 90), and the arm's swing and collarbone, the most comfortable first.
- The tube stands for the shaft against the arm and the palm. Pass the shaft's parts (`BodyData.ArmRegions(bones, shaft: true)`
  gives it a region, `BodyData.Shaft`), so the mesh's shaft is left out of the queries.
- In an opening the inserted fingers are tested only outside a channel 1 cm wider than the opening, from 15 mm outside it.
  The channel widens by how far the inserted fingers lie apart. The other fingers curl, opened as far as they must be to stay out of the body.
- A search takes the most comfortable arm that is clear, with the solver's 3 mm reserve; the hand only has to be clear, since it
  rests on what it holds. Where none is clear it takes the one whose comfort and depth in the body together cost least, none of
  its limbs more than 3 cm deeper than it may press in. Only past that is a grasp refused.

A held grasp keeps to these, in this order:

1. The hand is where it is asked to be, every frame. Only the arm's length and the joints' outer limits stop it: then it is as near
   as they allow. `Along` says where it is.
2. Nothing jumps. The way round changes by at most 90 degrees a second, the swing by 120, the collarbone by 30, a finger's bend by 240,
   and they start and stop softly. A frame counts for a tenth of a second at most. Only a finger that would be in the tube opens at once.
3. Staying out of the body is a price, not a condition: a limb 12 mm in it costs twice what an elbow swung
   out 90 degrees does, more and more for every one further, and something for the first millimetre, so that a clear arm wins where one is near.
   The grasp is never let go for it. `Room` is negative by how deep the arm is.

The choices go toward a goal: each frame one neighbour of it, the smallest steps first, is weighed against it, at either end of the
stroke made in the last 15 to 30 seconds in turn, so that they need not change within a stroke, not even within one of 6 seconds. It has to
be better by a margin. So a held frame asks about the same every time, 35 questions round a tube, whatever moves.

`grasp.Tell()` gives the choices, the fingers and how the hand lies on what it holds. `ArmGrasp.Build(rig, frame, tube, share, told)`
(or with the opening and depth) makes the same hand on a rig of bones alone, to a thousandth of a millimetre, at whatever
place the stroke has there. Round a tube the told fingers follow its girth from where they were told for (`Along`): they
close or open by as much as that rig wraps them differently there, so its own guess of a finger's thickness cancels out.
Along a stroke they stay within 0.03 degrees of the sender's own, where unchanged they were 2 to 5 off.

On the made-up body, strokes of 11 cm twice a second, once in 6 seconds, on a tube that sways or thrusts 3 cm, with the body coming in 2 cm
and going out again, and with all of it at once: held every frame and at the ask wherever the joints allow it. By its own choices the wrist
moves 1 mm a frame at most at 60 frames a second, 1.6 at 24. With the body still, an arm that can be clear is clear a second or two after the
strokes begin. With it moving the arm is 4 to 18 mm in it at the lowest, and at a twentieth of your own shaft, with the hand itself in the
belly, up to 48. A frame costs 0.17 to 0.35 ms with other programs busy, and allocates nothing. A search takes 1 to 6 calls, up to 40 where no arm is clear. A refused grasp is looked for again after a
second, or at once when the ask moves 2 cm; meanwhile it says Refused, not Searching. On a shaft pointing at you the thumb
toward its root needs the palm up, past that body's joints. Low on the front of the hips that body reaches no opening without leaning: the arm would lie in it.

## Tests

`ArmTests` in the suite uses a made-up body, `grasptests` its grasps alone. The rest needs game data that is not in the repository:

```powershell
dotnet run --project Ape.Tests -c Release -- arm <recording> [frame] [right|left|cost]
dotnet run --project Ape.Tests -c Release -- armoutfits <folder> [names]
dotnet run --project Ape.Tests -c Release -- armclips <file> <recording>
dotnet run --project Ape.Tests -c Release -- grip <recording> [frame]
dotnet run --project Ape.Tests -c Release -- gripoutfits <folder> [names]
dotnet run --project Ape.Tests -c Release -- grasphands <folder> [name]
dotnet run --project Ape.Tests -c Release -- way <recording> [frame]
dotnet run --project Ape.Tests -c Release -- slide <recording> [frame] [right|left]
dotnet run --project Ape.Tests -c Release -- slideoutfits <folder> [names]
dotnet run --project Ape.Tests -c Release -- otherarm <recording> [frame] [outfits]
dotnet run --project Ape.Tests -c Release -- pair <recording> [frame] [right|left] [front|back|beside]
dotnet run --project Ape.Tests -c Release -- pairoutfits <recording> <folder> [names]
dotnet run --project Ape.Tests -c Release -- lean <recording> [cm] [right|left]
dotnet run --project Ape.Tests -c Release -- armcost <recording>
```

The first two put a hand on spots all over the body, with any turn of the hand and with four given directions, and
compare with an exhaustive search on a finer grid. The limbs of every arm held are then measured against the mesh itself,
triangle by triangle. Up to 48 of the arms a body are written into the bones, to see that the joints are where they were
tested and, on a body with skin on its hands, that the palm lies on the spot. Then the hand slides, 5 mm a frame: every
step is tested with the points, every eighth against the mesh. Where it lets go, a dense look around the last arm says
whether one was within a step after all. Last, the spot sways 3 mm for 16 seconds, and moves there and back are counted, of the arm and
of each finger.

`grasphands` closes the hands of the reader's characters round tubes of 9 to 24 mm: the thumb against the fingers, and no finger that jumps along strokes.

`grip` measures how far palm and fingers of every held hand are from the mesh. `way` goes to held hands from the animated
arm, from an arm at the side and from hands elsewhere, and measures the arm against the mesh all along, next to joints blended
straight over.

`slide` drags hands up to 30 cm over the body and back, 5 mm a frame, with a rest at the far end, and compares where they get to with a
solver alone at the same spot. It clicks all over the body with a `Reach` of 5, 10 and 15 cm, waits ten seconds and measures the arms against the mesh. It leaves
hands at edges, and beside spots no arm holds, while the recorded body moves on. And it hands arms over to another slide, on a still body and to one that has moved
for one and three frames, alone and with a second body in front.

`otherarm` clicks along the own other arm, hanging and brought forward in several ways (shoulder, elbow, inward), and counts what a hand can hold of it there. It checks nothing.

`pair` puts the hand on a second body: facing it 45 cm ahead, turned away, or beside it. The same checks, then hands left there while
both bodies move. `pairoutfits` does it with a clothed one.

`lean` clicks on the front of a second body 35, 45, 55 and 65 cm ahead, chest to hip, looks for a lean where no arm holds, and then leans and
takes hold while both bodies move.

On the recording (both arms) and 16 bodies:

- The solver misses 0.5 % and 1.0 % of what the exhaustive search holds with 5 mm to spare.
- No limb of 2,989 arms goes into the mesh further than allowed.
- A solver alone lets go at one step in 25 when its spot slides. In a fifth of those cases an arm was within a step and was not found.
- An `ArmSlide` never let go: not in 800 drags, nor in 224 hands on the moving body. No limb was in the body in any frame. At
  the far end 428 are nearer to the asked spot than a solver alone and 96 further off, most of those on plate, bodysuits and
  other uneven clothes. 793 of 800 are back at the start, the palm
  lifted by 3 mm at the median before the drag and 5 mm after it, 13 mm at the worst tenth both times.
- Of 2,206 clicks (2026-12-23) an arm holds 555 on the asked spots themselves. With the nearest places around, by `Reach`:

  | Reach | Held | Off the asked spot when it takes hold, median and 95 % | Ten seconds on | Frames to an answer, median, 95 %, most |
  | --- | --- | --- | --- | --- |
  | 5 cm | 793 | 2.2 and 5.0 cm | 0.5 and 3.6 cm | 27, 129, 152 |
  | 10 cm | 1,035 | 4.9 and 10.0 cm | 2.3 and 8.4 cm | 31, 96, 172 |
  | 15 cm | 1,203 | 7.0 and 15.0 cm | 3.9 and 12.3 cm | 33, 100, 174 |

  The distances are of the hands beside their spot, 242, 484 and 652. None let go. At rest one crept on by 4 mm in two seconds, the others lay still. One hand of the
  3,031 arms had a finger 5.5 mm further in the mesh than allowed, between the thighs, the next worst was 1.7 mm. The points had room there.
- Of 155 hands beside spots no arm holds, 131 of them at an edge, none let go while the recorded body moved for 10 seconds. 20 were pushed back from their edge
  more than once, 3 times at most, and 9 went over to another arm. Of the 228 on spots that can be held, 60 at an edge, it was 7 and 5.
- Handed over with `Begin` after ten seconds at rest (`Reach` 15 cm, both arms): on a still body all of 269 arms are taken, and none is followed by a search. Of 76
  hands at an edge of the own body all are taken one and three frames later, 9 and 15 of them by giving way. On a second body it is 69 and 68 of 69, 32 and 34 by giving way.
  Those that give way have the elbow 4 to 12 mm and the wrist 5 to 7 mm from what was shown at the median, 23 and 14 mm at most. A handover costs up to 330 queries on
  the own body and 420 on a second one, 1,200 once. The one that wasn't taken cost 2,160.
- Fingers in reach of the body lie 0 to 0.5 mm off the mesh at the median and 1 to 4 mm at the worst tenth. The deepest place of a
  hand is 5.7 mm in, 3 mm for most bodies. Three of 16 bodies miss the bench's bounds (4 mm at the worst tenth, 5 mm deep) by up to 0.5 mm.
- The way stays within 3 mm of what is allowed in 57 of 63 cases from an arm at the side and in 158 of 189 from a hand elsewhere;
  joints blended straight over do in 50 and 48. Most of the others end at the head or on the other arm. From the recording's own pose, arms folded with the hands 2 to 3 cm in the body, it never
  does: it goes another 7 mm (left) and 24 mm (right) deeper at the median, against 39 and 28 blended. The `way` bench fails on that.
- Swaying, 672 of 702 spots stay calm. At the others the arm twitches or lets go now and then. A single frame can move
  the fingertips up to 30 mm where the hand has to turn.

On a second body, the recorded one from three sides (both arms) and 12 clothed ones:

- The solver misses 1.0 % of what the exhaustive search holds with 5 mm to spare on the recorded body (7 of 699).
- Of 2,270 arms one limb presses in 0.4 mm further than allowed, none of the others does.
- Drags never let go on a bare second body. With clothes on, on one body and on two, 4 of 1,280 did: on plate and on a skirt. No limb was
  in either body.
- Of 1,673 clicks 639 are held, against 411 of the asked spots themselves. Only spots within 75 cm of the shoulder are asked for.
- On the recorded body from three sides 254 of 545 clicks are held within 5 cm, 330 within 10 and 392 within 15, with an answer after 32 frames at the median and 172 at most.
- Of 530 clicks while both bodies move each one is answered: after 40 calls at the median, 198 at most. 251 are held, against 240 on bodies
  that stand still. Before a drifting search was made to end, half of them never got an answer.
- Of 506 hands left there while both bodies move 7 let go. For one of them there was still an arm within a step.

Leaning, the recorded body before itself, 295 spots 5 cm apart on its front, both arms:

| Distance | Spots | Held upright | More with a lean |
| --- | --- | --- | --- |
| 35 cm | 69 | 30 | 2 |
| 45 cm | 71 | 36 | 9 |
| 55 cm | 75 | 35 | 25 |
| 65 cm | 80 | 20 | 45 |

- Of the 81 with a lean 78 are held once it has leaned and both bodies move. 7 of them let go within 7 seconds.
- One of 309 arms looked at was more than 2 mm deeper in a body than allowed.
- At 35 and 45 cm the hip and the waist on the arm's own side stay out of reach for any lean: the shoulder is too high above them. With the


  body 10 to 30 cm lower (bent knees) as well, 27 to 33 of 37 (right) and 26 to 32 of 34 (left) at 45 cm are held or within 5 cm of one that is.
