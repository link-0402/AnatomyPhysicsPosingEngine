# Posing solvers

Solves for an editor: a bone dragged or turned by hand on a pose that stands still. `LinkIk.Posing`, pure. They always
answer: an aim out of reach is come as near to as the arm or leg goes. For a live hand that rests on a moving body, and
for whether an arm is really clear of it, use `ArmSolver` ([arm.md](arm.md)), which may refuse.

They came from Instant Edit and Instant Pose on 2026-12-22, the maths unchanged: both plugins' old code and this give the
same bits, but for a whole arm that touches a body, which goes round it another way since ([below](#a-whole-arm-round-a-body)), and a limb dragged from
straight or a backward knee ([below](#where-a-drag-begins)). **Until a plugin references this library it keeps its own copy**, so a fix in one goes into the other.

## What is in it

| Type | What it does | Used by |
| --- | --- | --- |
| `PoseRig`, `RigBone` | The skeleton: bone names, parents, rest pose. | both |
| `MotionTransform`, `MotionMath` | A bone's transform; local and model space, interpolation, the wrist helper's roll. | both |
| `PinChains` | Which bones bend for a dragged or held bone, and up to where. | both |
| `PinSolver` | A hand or foot to an aim with its two-bone limb; any other bone with its strand; a tongue that slides out. | both |
| `LimbSwing` | Where an elbow or knee points by itself. | both, through `PinSolver`; Instant Edit's import also directly |
| `JointLimits` | How far each joint turns. | both |
| `HipSolver` | Moves (`Solve`) or turns (`Turn`) the hips; feet and hands stay. | both, `Turn` Instant Edit |
| `HeadSolver` | Moves the head or a back bone: the back leans, the hips take the rest, the feet stay. | both |
| `TurnSolver` | Turns a bone within its joints' ranges, the next joints taking what is left. | both |
| `ArmReachSolver` | A hand to an aim with the whole arm: the limb, then the clavicle and the back, kept out of an `IArmObstacle`. | Instant Pose |
| `ReachCapsules` | The body as three capsules sized by the skeleton, for when its surface isn't read. | Instant Pose |
| `ContactSkin`, `ContactBody`, `SurfaceBuilder` | A body's mesh, posed and placed; any number of them made into one surface. | Instant Pose |
| `BodySurface`, `ContactSurface`, `PosedSurface` | The posed triangles, with the nearest skin and the side a point is on; the same asked in the character's space; the same following a drag's back. | Instant Pose |
| `HandContactDrag`, `PalmRig`, `ContactFit` | A dragged palm that settles on a body near it, fingers curled to it. | Instant Pose |
| `HandDepth` | How deep a hand lies in a body, and whose. | Instant Pose |
| `ReachWay` | The way round a body one drag's whole arm keeps to. | new |
| `LimbBones` | The bones of an arm, a leg, or the head with the neck. | new |
| `LimbClear` | Swings an elbow or knee out of a body, the hand or foot kept. | new |
| `DrawnPose` | Where a posed character's bones are drawn when Customize+ or a body gaze changes them after the plugin. | new |
| `HandRig`, `HandShapes` | A hand's finger bones; the built-in shapes, and saved ones (`FingerPose.Turns`). | both, saved ones Instant Edit |
| `MotionMirror` | A bone's twin, and turns and places mirrored. | both |
| `PosingText` | What a refusal says. A plugin sets its own words once, when it starts. | both |

## Spaces and units

- Metres. Angles are degrees, but for the quaternions.
- `local` is each bone under its parent, `model` each bone in the character's own space (x left, y up, z forward). Both
  arrays follow `PoseRig.Bones`, parents before children. Nothing checks that order.
- A solve changes `local` and `model` in place and keeps them in step: pass copies, and matching ones.
- A child's place is its parent's place plus its own offset turned by the parent. **A parent's scale doesn't stretch the
  offset**, so a product of matrices gives another pose on a scaled body. The solvers never change a scale.
- The rest pose is the skeleton's own, without Customize+. Joint ranges count from it.
- Bones go by the game's names (`j_te_l`). Solves for a missing bone throw `InvalidDataException`, or return null where
  their comment says so.

## Threads

Everything may be called from any thread, as long as two solves don't share arrays. `PoseRig` keeps what is worked out
from it (arm chains, elbow bends), so make one per skeleton and keep it. A `TurnIkState` belongs to one turn of one bone.

## Example

A hand dragged by the mouse. Solve each frame from the pose the drag began with, not from the last answer: then the result
depends on the aim alone and doesn't drift.

```csharp
var rig = new PoseRig(name, bones);                          // once per skeleton
var (chain, rest) = PinSolver.Limb(rig, "j_te_l");           // once per drag

// Each frame of the drag:
var local = (MotionTransform[])start.Clone();
var model = MotionMath.ModelSpace(rig, local);
PinSolver.Reach(rig, local, model, chain, PinSolver.DragAim(start, chain, aim), rest);

// Or with the clavicle and the back; null where the skeleton has no whole arm:
if (ArmReachSolver.Chain(rig, "j_te_l") is { } arm)
    ArmReachSolver.Solve(rig, local, model, arm, aim, bend: 0, holdHead: true, start, arm.Body);
```

### Where a drag begins

A drag that hasn't moved is its start pose, to the bit, and from there the knee or elbow goes along with the aim. Two things see to it, both for drags only:

- **`LimbRest.Drag`, for the side.** `PinSolver.Limb` gives a rest with it, and `TurnSolver` sets it. `PinSolver.Rest` gives one without, for a pin over a moving clip: there
  a backward knee is bent forward at once, whatever the aim, as before. **A program that builds its rest with `Rest`, or holds feet with `HipSolver.Anchors`, sets it itself
  for a drag**: `anchor with { Rest = anchor.Rest with { Drag = true } }`.
- **`PinSolver.DragAim`, for a leg that is nearly straight.** A foot a millimetre nearer the hip forces a straight leg's knee 20 mm out. So the dragged foot comes in a little
  behind the mouse at first: just enough that the knee goes 5 mm for each of the mouse's (`DragPace`). At most 6 mm behind on the longest legs, and on the mouse again
  once it is a twenty-fifth of the leg nearer the hip (3 to 4 cm). Nothing of it for a limb bent 11 degrees or more, nor for an aim no nearer than the start.
  For the dragged end only: a foot that is held stays where it is, a palm goes exactly to its spot (`ContactArm`, and `IkDrag` as an `IContactArm`).

What they do:

- A knee bent backward, by even a degree as in many emotes, comes forward over the outside, turning with the bending: until it is about five times as far off the line from
  hip to foot as it began. It hardly goes further back first: 10 mm behind the line to 13 from 3 degrees, 33 to 46 from 10. A knee bent less than 5 degrees to a side
  goes the same way to where the thigh's own hinge points.
- The way off the line is what the bending forces; turning adds to it, at most 1.2 times as much again (`DragTurn`).
- From half the limb's length on, a drag and a pin bend the same for the same place of the foot. So do they everywhere for a limb bent forward by 5 degrees or more.
- **One direction for each limb has no natural side**: a leg straight up, an arm pointing back and across the body. A knee or elbow turns fast near it, by up to
  180 degrees in one step for an aim that goes right through. It was so before.

Not solved, as the foot may not give way there:

- **The hips dragged with the feet held, on nearly straight legs**: a knee 1 degree backward goes 24 mm for the first millimetre, one 3 degrees backward 25 (33 before, 21 of it
  without moving). A whole arm (`ArmReachSolver`) that begins nearly straight: 12 to 19 mm.
- A nearly straight leg pulled straighter: up to 9 mm for the first millimetre, from 4 degrees. It moves no more in all than the knee stood off the line.
- A quick mouse, 6.4 mm a frame along the leg: 32 mm for a leg as the game's idle had it (48 before). `LimbEase` in Instant Pose eases the turning part of that over time,
  not the bending.

Measured on the reader's 37 rigs, both legs, start poses made on each, 27 ways, before any of this and after. The knee's move in mm:

| Knee at the start | not moved | after .01 mm | after 1 mm | after 2 mm | the largest step of 1 mm on 50 cm |
|---|---|---|---|---|---|
| bent 40 forward, turned out by 50 or not | 0 -> 0 | .02 -> .02 | 1.6 -> 1.6 | 3.1 -> 3.1 | 2.5 -> 2.5 |
| crossed, bent 60 | 0 -> 0 | .01 -> .01 | 1.1 -> 1.1 | 2.3 -> 2.3 | 3.9 -> 3.9 |
| bent 5 forward | 0 -> 0 | .1 -> .1 | 9.4 -> 8.9 | 17 -> 14 | 9.4 -> 8.9 |
| straight | .3 -> 0 | 2.2 -> .4 | 22 -> 5.0 | 32 -> 9.9 | 22 -> 5.0 |
| as in the game: bent 1.4, the hinge 128 round | 3.5 -> 0 | 3.6 -> .4 | 19 -> 10 | 32 -> 19 | 20 -> 11 |
| bent 1 to the side | 0 -> 0 | .6 -> .5 | 20 -> 9.7 | 32 -> 14 | 20 -> 9.7 |
| 1 backward | 8.7 -> 0 | 9.3 -> .5 | 27 -> 10 | 36 -> 18 | 27 -> 11 |
| 3 backward | 26 -> 0 | 26 -> .2 | 39 -> 11 | 47 -> 21 | 39 -> 11 |
| 5 backward | 44 -> 0 | 44 -> .1 | 53 -> 11 | 60 -> 22 | 53 -> 11 |
| 10 backward | 87 -> 0 | 87 -> .1 | 92 -> 11 | 97 -> 22 | 92 -> 11 |

- The leg "as in the game" is fitted to 12 first steps measured there (to .12 mm). On that rig, along (-.35, .45, .05): 27 -> 15 mm for the first 2 mm, 48 -> 32 for 6.4.
- Elbows the same, up to a quarter less. On 3,224 arms from the game's own clips the most an elbow moved without a drag was 2.95 mm, now 0; for 1 mm 17, now 8.
- A foot turned in place past its ankle's range (`TurnSolver`) threw a knee 3 degrees backward by 21 mm in one degree of turn, one 10 backward by 70. Now .7 and 2.4.
- 643,356 solves without `Drag` are the same to the bit as before.

## Contact with bodies

```csharp
// Once per character, from its model files; keep it.
var skin = ContactSkin.From(characterBody);

// When a drag begins: everybody in reach, each with its own pose, place and scale. The dragged arm stays out.
var surface = new ContactSurface(SurfaceBuilder.Build(
    [new(self, skin, skin.Pose(bones), world, LimbBones.Names(rig, "j_te_l")), new(other, otherSkin, otherPose, otherWorld)],
    centre, radius, outerLayer: false, out _), world);

var drag = ContactArm.Whole(rig, "j_te_l")!;
drag.Obstacle = new PosedSurface(surface, rig, start, ArmReachSolver.Chain(rig, "j_te_l")!.Touched(true), self);
var contact = HandContactDrag.For(rig, "j_te_l", drag, ContactArm.Limb(rig, "j_te_l"))!;
(contact.Surface, contact.OwnActor) = (surface, self);

// Each frame; full once the mouse rests.
var pose = contact.Apply(start, drag.MoveTo(start, aim, 0), aim, 0, full);
drag.Keep();   // pose is the one shown
```

- `ContactSkin` takes every triangle, not the reader's thinned surface. Race, size and hidden parts are already in it.
- A bone is found by name. One the pose lacks takes the triangles mostly on it out.
- `ContactSurface.World` is the dragged character's. Its queries take and give that character's space, scale included;
  sizes like the gap and a finger's thickness stay world metres.
- A surface that has all of a character can still be asked without a limb: `PosedSurface(..., limb: LimbBones.Of(rig, "j_asi_d_l"))`.
- Hair covers nothing and an arm passes through it. A palm may rest on it.
- **Inside or outside is the winding number's to say**: how much of the view all round a point is taken up by the body's triangles, 1 inside and
  0 outside, summed per actor over all of its skin and clothes. A body that follows a drag sums its rigid pieces, the point taken back by each
  piece's own ride, so it is the side of the body as posed now. Up to .5 counts as outside, from .75 as inside, with a smooth step between: half is
  what the flat mouth of a hole reads, such as the one a left out arm leaves, so nothing jumps there.
  Clothes over skin add up to more than 1, still inside. Two layers facing opposite ways (a lining) cancel each other, the body under them
  stays. Where a lined sleeve is all there is over a left out arm, its inside reads between the two.
- Worked out when first asked, or by `SurfaceBuilder` with `outerLayer: true` ahead of time.
- **The nearest skin is every triangle with outside just off its face**, by the same winding number (`BodySurface.IsSkin`), so the depth is nothing where the
  side changes. A layer under cloth is left out, as it is still inside there. A palm still settles only on the outer layer (`IsOuter`, a ray of 8 cm):
  skin that close to other skin has no room for a hand.
- `HandContactDrag` never blocks for long: `FullBudget`, `LiftBudget` and `OtherBudget` (ms) cut the full solve's search. The quick one has no limit in time.
  Half of the releases take under 2 to 7 ms, by character, and 95% under 19 to 30 on most bodies and 40 on `hrbody_chubby`, on a PC busy with other programs, the drag's own solve
  included. The slowest are whole arms that can't hold the hand anywhere near a heavy body: the drag's own solve alone then takes up to 16 ms, and one for the skin that is out of reach 7 to 10. At least
  five places are tried whatever the budgets say. The first release in a game takes some more, when .NET compiles it.
- **To get under that on the heaviest bodies** a release would have to go over several frames. The class has what it takes: nothing is kept before `Keep`, and a hand goes on from how it was shown. It
  would need its search to be left and taken up again (the places backed out to, with the depths known so far, are one such list already), the caller to go on calling it with the same aim until it says it
  is done, and the pose of the last drag frame shown until then. Beside the frame it would need a drag of its own (`ReachWay` and `IContactArm` are for one thread at a time) and surfaces nobody changes
  meanwhile. Neither is built.
- `IContactArm` is what it drags with; `ContactArm` is the plain one, a plugin's own drag can stand in. It hands over the drag's `ReachWay` as `Way`: the
  hand settles on a way of its own in there, so that the drag's own solve and the settling one never swap theirs. One `Keep` a frame keeps both,
  whether a hand settled or not, and the pose shown with them.
- **After `Apply` in full the drag's last solve is the one the pose comes from**: where the limb alone took the hand on, that is the plain drag's, so a miss read there is the plain drag's too. Whether the hand
  got to its spot is in `Last`.
- **While dragged the pose shown goes toward the wanted one**, each joint by the same share of its way, and neither the palm nor a fingertip nor the elbow farther than 8 times as far as the mouse did
  (`Pace`). So contact takes hold, changes its mind and ends without a jump: a hand that has to turn half round does so within about 5 cm of mouse. `Aim` is where the wrist is shown.
- **A mouse at rest moves nothing by itself**: a hand that was on its way stops there and makes the rest of the way when let go. `Last.Going` says that one is. A program should then go on asking the quick
  solve with the same aim, every frame until `Going` is false, with `LeastWay` set to how far the mouse is to count as gone in each, 1 mm say; most hands then get there within 15 frames. A full solve at
  rest would get there too, but in one step, and it can take 40 ms.
- **Contact can come in at any time of a drag**, when the bodies are read or it is switched on again: the hand goes on from the plain drag's pose, as that is what was shown. For that `Keep` has to be called
  for every pose shown, those without an `Apply` too.
- The palm keeps the last frame's turn and tilt, carried over the skin, until another scores better by more than turning there costs (a point for 5°). The full solve on release goes by the same rule, so
  letting go doesn't turn the hand away from where it was going.
- **A whole arm solves only the drag itself.** From there its limb alone takes the palm to the skin, lifts it for a finger and backs it out, the elbow swung aside if need be; the whole arm solves again where
  that doesn't get there or the elbow would lie in a body.
- **Fingers open as a hand's do** (`FingerBack`): a curled one comes straight first, all its joints together, and only a straight one bends back, the base joint up to 30°, the middle one 5
  and the end one 10. The joint ranges (`JointLimits`) allow 40 at each and stay as they are, for poses. A joint the drag began further back with keeps that. While dragging it is the same.
- **A flat palm leans for what lies under the whole hand** (up to 30°, `MaxLean`), not only under its middle: in a fold, or before a rise, it tips back as little as brings its heel, its knuckles
  and straight fingers out. The gap is still the middle's.
- **Of the turns a palm can take, one that strains the wrist or would dig straight fingers in loses.** A wrist costs nothing within half of each of its ranges.
- A settled palm leaves no part of a finger more than 15 mm (`TipInside`) in a body: the finger is bent, lifted or, the
  thumb, swung aside. If that isn't enough the palm goes up from its gap, by at most 2 cm and only as far as needed
  (`Lifted`), unless a finger would then no longer touch. If that doesn't help either it goes to a spot up to 3 cm aside, still within 6 cm of the dragged
  palm, or takes another turn.
- **A palm inside a body goes to the nearest skin however deep it was dragged** (up to 30 cm, `MaxBack`), while dragging too. Outside it still settles only
  within 6 cm. While dragged on it slides along the skin from there, and goes over to another side of the body once that is nearer by more than the way there costs: from the
  middle of a flat one when it is about half as far. A place the arm doesn't reach isn't kept, the nearest skin counts then.
- **A hand let go isn't left inside a body**, settled or out of reach. When nothing above has the fingers no deeper than 15 mm and the palm's middle outside, the
  hand is backed out, to the nearest place found on fourteen straight ways all round and the way it came (`Lifted` says how far), and then may touch nothing. When the budgets are used up and five
  places were tried only the way it came is left, and the hand may go farther than it had to. What even that leaves in is told: `InsideFinger`, `InsideDepth`, and `PalmInside` for the palm's middle.
- **A settled hand backed out by more than 2 cm counts as out of reach** (`OutOfReach`): it isn't on its spot any more. `Miss` is how far the palm ends from its place there, in every
  out of reach result, `Aim` where the hand was backed out to, null when it stayed as dragged.
- While dragging, only a settled palm's fingers are lifted for it, by how deep they are, so they move as steadily as the palm; deep ones can still show inside, and so can a hand on its way. A hand out of
  reach goes back to where it is dragged until it is let go.
- `HandDepth` looks at the palm and at whole fingers. Both leave out a finger's base joint: the thumb's lies 10 to 15 mm in
  the skin under any palm that rests well.

### A whole arm round a body

An arm the reach leaves more than half a millimetre deeper than where the drag began is swung about the line from shoulder to hand, as little as
brings it out: the hand stays on its aim, the elbow keeps its bend. Where no swing is enough the hand gives way, by as much as the arm would
otherwise sink in: the arm leans, the elbow bends or straightens. A drag that touches nothing is the same to the bit as before.

Often there are two ways round, one over and one under, that cost nearly the same. A `ReachWay`, one for each drag, keeps the arm on the one shown
until another costs less than half:

```csharp
var way = new ReachWay();                                                                          // once per drag; ContactArm has its own
ArmReachSolver.Solve(rig, local, model, arm, aim, 0, true, start, body, way: way);   // as often as needed
way.Keep();                                                                                        // once a frame, for the pose shown
```

- Only `Keep` changes the way, so solves tried and thrown away in between don't matter. Without a `ReachWay` each solve stands alone and may go back and
  forth where two ways cost the same.
- **Going over is one step.** It is rare, but the arm can then turn by 30 degrees at once. A program that wants it soft has to ease it over a few frames
  itself: compare the arm's turns with the last frame's.
- The body is always asked by its triangles (`IArmObstacle.Exact`), also when `PosedSurface` was built with thinned points.

### Knees and elbows out of a body

```csharp
// When the drag begins. shape (CharacterBody.Shape) says how thick the limb is.
var body = new PosedSurface(surface, rig, start, chain.Bones, self, triangles: true, limb: LimbBones.Of(rig, "j_asi_d_l"));
var clear = LimbClear.For(rig, "j_asi_d_l", start, body, shape)!;
// Each frame, after the solve. The same array when nothing touches.
model = clear.Apply(model);
// For a move made in one step, whose way nobody watches.
model = clear.Apply(model, once: true);
```

A limb deeper in a body than where the drag began (by more than 1 mm) turns about the line from its root to its end, as
little as brings it out. The hand or foot keeps its place and turn, the elbow or knee its bend, and the joints stay in
range; the very edge of the range is tried too. A turn costs the depth it leaves plus 4 mm for every 10 cm it takes the elbow or knee aside, and the
cheapest one is taken: a graze of 4 mm doesn't send a knee 18 cm round and back. During a drag the last turn is followed as the body's surface moves, and
any other costs the way there from it as well, at the same price. So a limb that is out never changes sides, and one that is still deep in a body does as
soon as the other side is worth the way. `Kept` is that turn, all a guard remembers: put it back after trying poses that aren't shown.
When nothing clears the limb it stays inside, as a straight leg may, or one at the end of its hip's range: look at `Last.After`.

At the release the drag's own answer is the pose to leave behind: nothing has to be solved again. With `once: true` the way costs nothing and the last turn
doesn't count: the limb comes out if any turn brings it out, however far. That is for moves made in one step.

**A character that is drawn off its bones.** Customize+ scales, turns and shifts bones after the plugin has written them, and the surface is read as drawn.
Hand both over as drawn, or the limb is looked for where it isn't seen:

```csharp
// drawn: the game's model pose at the drag's start; start: the same pose as the plugin wrote it; gazed: start with a gaze's turns, if there is one.
// Null when nothing is drawn elsewhere.
var shown = DrawnPose.For(rig, start, drawn, gazed);
var body = new PosedSurface(surface, rig, start, chain.Bones, self, triangles: true, limb: LimbBones.Of(rig, "j_asi_d_l"), drawn: shown);
var clear = LimbClear.For(rig, "j_asi_d_l", start, body, shape)!;
```

`DrawnPose` finds out once which bones have a change of their own and which hand it on to what hangs from them, and then tells for any pose where it will be
drawn, by the rule of Customize+ 2.2.1.3. The limb's points, its thickness and the body all come from that; the swing itself is made on the built bones.
There is no limit to how far off a limb may be drawn. Without a profile nothing changes, to the bit.

- **The foot or hand that is seen stays where the drag has it.** The limb swings about the line that keeps the drawn end (`DrawnPose.Line`), and the drawn end
  keeps its turn. When a profile hands changes on along the limb that is another line than the built one, so the built end moves instead. Exact but for a limb that
  hands on an uneven scale and a turn or shift besides: no turn of the whole limb makes up for that, and the drawn end still slides a little (below).
- **A whole arm** goes by the same `PosedSurface` as its obstacle, with `drawn:` too: the arm is solved on its built bones and looked at where it is drawn. Its
  built hand stays on the aim, as in a plain drag.
- **A palm that settles** gets it by `HandContactDrag.Draw(shown, gaze)`. The palm is then as large as it is drawn, and `Shift` tells for each pose how far off its bones it is.
  The fingers still go by their bones as built, and the palm faces as the built hand does.
- The two poses don't say what is handed on. `DrawnPose` takes what leaves the fewest changes for the bones below, as a profile holds a few. Rare
  mixes of flags can't be told apart that way (2 of 996 made-up profiles were over 1 mm off, the worst 20 mm).

Ask it with `triangles: true`. Without, `PosedSurface` measures against thinned points, good to a few millimetres, but the depth goes in steps: knees
jumped by up to 48 mm.

The skin a limb grows out of is no obstacle to its upper part: a leg's own hips, buttocks and belly, an arm's own shoulder. Half way down the upper
bone they don't count at all, from the middle joint on wholly, rising smoothly between. Everything else, the other leg included, counts everywhere.

**The answer still jumps, so show it eased.** Where a limb is clear by itself again it goes back to no swing at once; one pushed right through a body
comes out on the far side; and between two ways out every swing may lie in the body. Over 328 limbs in drags of feet, hands and hips the target went more than
5 cm further than the plain drag in 526 of 73,898 steps of 6 mm, 53 cm at worst. Each answer hangs only on the drag's own path, so whoever shows it
can take the joint there over time and never solve from an eased pose. `LimbEase` in Instant Pose does it: about the limb's line a joint goes as far as the
drag moved the hand or foot in that frame, and half a metre a second besides, a frame counting for 25 ms at most. After the release it goes on until it is there.

Each guard's `PosedSurface` shares the surface it was given: a second limb costs two bytes a triangle and its own actor's pieces.

## Tests

`dotnet run --project LinkIk.Tests/LinkIk.Tests.csproj -c Debug -- posingtests` runs only these. They cover drags on a made
body and on a real Miqo'te rig.

`-- steadytests` runs what a swing has to be worth and when the one kept is left: a body whose depth is told by how far the knee has swung.

`-- contacttests` runs the contact tests, on made shapes: the surface against brute force, trimming and skinning, a body
that follows its pose, whole-arm drags against a surface, palms settling, limbs swung clear.

`-- contact <folder> [name]` measures contact on the characters of the reader's folder ([reader.md](reader.md)). On 37
characters, 2026-12-22, each with itself at 0.9 in front:

- A surface of both bodies takes 3 to 5 ms for a vanilla pair and 52 ms for a modded one (494,518 triangles), without the winding numbers.
- 175 of 185 palms settled, 148 within 2 mm of their gap. 29 were lifted off it to bring a finger out, the others rest over
  a hollow or an edge.
- Whole fingers, before and after they were looked at whole, with the side told by the winding number, with the arm's way round a body, with a palm that
  goes elsewhere for a finger, and with fingers that open as a hand's do (2026-12-23) (bones looked at in six places instead of three, by the bench in twelve instead of six):

  | | only tips lifted out | whole fingers | winding number | the arm's way | elsewhere | as a hand's |
  |---|---|---|---|---|---|---|
  | Palms with a fingertip more than 15 mm inside | 3 | 0 | 0 | 0 | 0 | 0 |
  | with any part more than 5 / 10 / 15 mm inside | 116 / 77 / 47 | 106 / 28 / 9 | 103 / 27 / 8 | 107 / 37 / 12 | 92 / 27 / 0 | 93 / 28 / 4 |
  | the deepest part | 99 mm | 25 mm | 25 mm | 58 mm | 15 mm | 16 mm |
  | more than 15 mm inside and not named | 44 | 1, by under 2 mm | 2, up to 18.5 mm | 4 | 0 | 4, by about 1 mm |
  | Palms within 2 mm of their gap | 167 | 157 | 149 | 150 | 153 | 148 |
  | Fingers that touch, of 895 | 704 | 711 | 693 | 711 | 723 | 795 |
  | A palm, on average / at most | 3.7 / 18.4 ms | 3.9 / 17.9 ms | 5.0 / 27.4 ms | 5.2 / 21.7 ms | 6.4 / 21.7 ms | 6.0 / 19.3 ms |

- The bench ends sound on the 37 and on `reader-tops`. On `reader-builds` it ends "FAILED" for one line on `mens_overcoat`: with the ankle on the other knee the
  knee goes from a swing of 1.5 degrees to one of 9.3 in one step, 46 mm, as the nearer hollow closes. It was so before (51 mm).
- A ball pushed through the skin of an overcoat, a long skirt and a vanilla body, 39 mm deep on one side of the skin and 41 on the other: told 39 and 41. By the
  8 cm ray it was told up to 67, as skin with other skin in front was passed over: 0.5 to 4.6% of the skin in the open on six characters, now none.
- **A drag's frame**, the whole arm solved and the palm settled by the quick solve, five lines past the own body and a partner's: one result for
  each character. On a PC under load (44 to 97%) 95% of the frames took at most 6.1 to 7.8 ms on `hrbody_chubby` and 2.9 to 4.0 on `cotton_kurta`, up to about 10.5 on
  both in the busiest runs; the slowest frame 9.5 and 5.8 ms in the quietest run, up to 46 and 33 in busy ones. By line, 95% of the frames on their slowest one, before
  and after: belly 20 to 30 -> 8 to 10 ms, own hip 16 to 25 -> 4 to 5. Letting go takes 17 to 34 ms at worst on those two, up to 59 in busy runs. Not measured on an idle PC.

- Ankles crossed while seated: the leg sinks 64 mm at worst on average, 32 with `LimbClear`. Standing, or with the ankle
  on the other knee, the worst stays as it was (51 and 28 mm): a straight leg has no knee to swing, and the hip is at the
  end of its range. The foot has to go elsewhere then, which is the caller's to decide.
- In 1,000 steps the knee moves at most 8 mm in one, against 2 without `LimbClear`. A step that touches takes about
  0.3 ms (0.5 on a vanilla body and 3 on the modded one before the nearest skin came from the winding number's tree).

`-- palms <folder> [name] [timed]` lets hands go on a partner: the folder's next character in front at 45, 50, 55, 60 and 70 cm and at 0.9, 1 and 1.15, both hands,
the limb and the whole arm, dragged to 3 cm off and 3 cm under the skin of shoulder, chest and waist. Without time budgets; `timed` has them. A finger counts as
inside past 17 mm, as the bench looks at more places of it than the solve. It fails when a palm's middle or a finger past 20 mm is left in, named or not. Before hands were backed out, when they first were,
and since a drag goes on from what it showed (2026-12-23):

| | `reader` (37) | `reader-builds` (11) | `reader-tops` (6) |
|---|---|---|---|
| Hands let go | 13,320 | 3,960 | 2,160 |
| with the palm's middle inside | 1,023 -> 0 | 305 -> 0 | 140 -> 0 |
| its deepest | 98 -> 0 mm | 82 -> 0 | 63 -> 0 |
| with a finger inside | 1,925 -> 2 -> 0 | 544 -> 0 -> 0 | 207 -> 0 -> 0 |
| its deepest | 150 -> 18 -> 15 mm | 150 -> 16 -> 15 | 94 -> 17 -> 15 |
| of those not named | 1,404 -> 2 -> 0 | 269 -> 0 -> 0 | 74 -> 0 -> 0 |
| Palms that settle, with nothing inside | 8,119 -> 9,031 -> 9,338 | 2,670 -> 2,876 -> 3,124 | 1,305 -> 1,400 -> 1,606 |
| within 2 mm of their gap | 6,999 -> 7,802 -> 8,158 | 2,205 -> 2,348 -> 2,520 | 919 -> 942 -> 1,057 |
| with a finger that touches | 7,805 -> 8,713 -> 8,952 | 2,619 -> 2,816 -> 3,057 | 1,240 -> 1,318 -> 1,504 |
| turned over 35 degrees by letting go | 2,171 -> 2,322 -> 1,786 | 886 -> 879 -> 757 | 494 -> 495 -> 544 |
| Letting go moves the palm over 5 cm | - -> 1,528 -> 864 | - -> 669 -> 471 | - -> 261 -> 223 |
| over 20 cm | - -> 27 -> 10 | - -> 13 -> 1 | 0 |
| Hands backed out by more than 2 cm | - -> 443 -> 254 | - -> 223 -> 103 | - -> 95 -> 22 |
| how far, in the middle / 95 % / at most | 46 / 177 / 288 -> 44 / 114 / 298 mm | 78 / 181 / 318 -> 57 / 146 / 198 | 47 / 97 / 101 -> 29 / 45 / 46 |

- Most of what was inside came from hands that never settled: all of the palms on `reader` and 1,817 of the 1,925 fingers. A palm over 6 cm deep found no skin near enough and stayed where it was
  dragged, unnamed; one out of reach had only its fingers lifted. A settled palm could lie up to 11 mm in, in a hollow or behind a thin layer.
- **With the default budgets**, 52 hands on each of five characters, one after the other, old and new in turn, twice, on a busy PC. Before the drag went on from what it showed, and since; the drag's own
  solve is in the times, which are the middle / 95 % / the longest (the first release, being compiled):

  | | `hrbody_chubby` | `mens_overcoat` | `cotton_kurta` | `cotton_tabard` | `vanilla_c0901` |
  |---|---|---|---|---|---|
  | ms, before | 21 / 73 / 81, 19 / 66 / 70 | 10 / 26 / 29, 11 / 26 / 32 | 10 / 30 / 67, 9 / 35 / 59 | 13 / 26 / 48, 10 / 24 / 41 | 3 / 20 / 34, 3 / 20 / 33 |
  | ms, since | 17 / 40 / 50, 16 / 41 / 65 | 6 / 25 / 31, 6 / 30 / 33 | 6 / 29 / 66, 7 / 25 / 53 | 6 / 22 / 46, 6 / 21 / 42 | 2 / 20 / 40, 2 / 19 / 32 |
  | Hands that go over 5 cm | 27 -> 17 | 13 -> 6 | 4 -> 3 or 4 | 5 or 6 -> 7 | 12 -> 10 |
  | over 20 cm | 5 or 6 -> 1 | 1 or 2 -> 1 | 0 -> 0 | 0 -> 0 | 5 or 6 -> 1 |
  | the farthest | 389 -> 301 mm | 256 -> 211 | 184 -> 104 | 86 -> 91 | 606 -> 362 |
  | Settled with nothing inside | 15 or 17 -> 25 or 26 | 24 -> 27 | 26 -> 31 | 24 or 26 -> 31 | 29 or 30 -> 41 |
- **While dragging**, a palm shown inside 296 times on `reader`, 920 before and 1,536 before hands were backed out; a finger 7,011, 7,571 and 8,588 times.
- Drags in steps of 1 mm from 3 cm outside to 12 cm under the skin, 333,000 steps on `reader`: the palm shown moves over 5 cm in one 2 times, before 1,255, and over 2 cm 19 times, before 4,234. The plain
  drag itself does so 1,410 times. With the palm over 6 cm deep the longest step is 9 mm, before 192. In the 324,000 with palm and hand nearly still a finger's joint turns 8 degrees at most, before 24.
- **Since fingers open as a hand's do** the same drops still leave no palm inside. A finger is over 17 mm in 22, 1 and 0 times instead of 2, 0 and 0, 19 mm at most, 20 of them on the chest: the
  solve, which looks at fewer places of a finger, has none of them over 15. Settled with nothing inside: 8,926, 2,864 and 1,386, 0.4 to 1.2% fewer; backed out by more than 2 cm 525, 234 and 105 instead of 443, 223 and 95. A finger's joint turns over 5 degrees under a nearly still palm 614
  times instead of 787 on `reader`, over 20 never.

`-- steady <folder> [name]` tells how steadily a hand is dragged: the left one, by its limb and by the whole arm, from the side to a partner's shoulder, chest and waist, 12 cm into them, and 20 cm along them
3 cm under the skin, in steps of 1 and 5 mm. It is let go every 2 cm, and the drag goes on from the frame before. Nothing passes or fails. Before the drag went on from what it showed -> since (2026-12-23):

| On `reader`, mm | in the middle | 99 % within | longest | over 2 cm / 5 cm, of 1,000 |
|---|---|---|---|---|
| the palm in 1 mm of mouse | 0.8 -> 0.8 | 13.9 -> 4.9 | 192 -> 63 | 7.5 / 1.4 -> 0 / 0 |
| the fingertip that goes farthest | 1.0 -> 1.1 | 80 -> 8 | 507 -> 74 | 24 / 12 -> 0.1 / 0 |
| the palm, more than 6 cm deep | 1.0 -> 1.0 | 75 -> 7.8 | 192 -> 8 | 22 / 14 -> 0 / 0 |
| the palm as contact takes hold or ends | 39 -> 2.2 | 98 -> 7.0 | 120 -> 8 | 768 / 165 -> 0 / 0 |
| a fingertip then | 170 -> 8 | 433 -> 8.3 | 507 -> 9 | 994 / 914 -> 0 / 0 |
| the palm in 5 mm of mouse | 3.8 -> 4.1 | 50 -> 21 | 192 -> 41 | 34 / 9.2 -> 11 / 0 |
| the fingertip that goes farthest | 5.4 -> 5.6 | 227 -> 41 | 507 -> 63 | 114 / 57 -> 247 / 0 |
| the elbow in 5 mm | 2.2 -> 2.6 | 63 -> 29 | 314 -> 94 | 50 / 16 -> 32 / 0 |
| the palm when let go | 0 -> 0.2 | 132 -> 118 | 441 -> 400 | 281 / 129 -> 261 / 106 |
| the same, sliding along with contact on before and after | 0 -> 0 | 61 -> 110 | 307 -> 400 | 103 / 23 -> 156 / 45 |
| a fingertip then, the fingers as they were | 0 -> 0 | 327 -> 394 | 769 -> 632 | 426 / 249 -> 271 / 208 |

- The longest steps left are the plain drag's own, which goes up to 124 mm in one there. On `reader-builds` a palm goes 55 mm at most for 1 mm of mouse, before 187, on `reader-tops` 47, before 126.
- **To and fro**: a palm goes back over 3 mm on its step before, while the plain drag goes on, 116 times in the 403,000 steps of 1 mm (196 before the drag went on from what it showed, 210 while the spot was
  moved by the whole way), over 6 mm once (153, 3). Most of the rest looked at closely was a whole arm whose spot is in reach in one frame and not in the next, which it did before too.
- **What letting go still moves** is mostly the rest of a way: a hand that contact turns round is let go before it got there. Before, it had made that way in one step while dragged. The fingers curl onto the
  skin then too, which moves their tips by 6 to 7 cm in the middle.
- Contact takes 0.16 ms of a frame in the middle on `reader`, 95% under 2.1 and 99% under 3.6, before 0.24, 3.4 and 5.6; on `reader-builds` 0.52, 3.5 and 7.3, before 0.82, 5.4 and 8.7. It leaves 195 and
  573 KB of garbage, before 256 and 719.

`-- rests <folder> [name] [timed]` tells how natural a hand let go looks: standing, striding and sitting, the arm hanging or held forward, the hand flat, relaxed, cupped and gripping, left and
right, dragged to 1 to 5.5 cm off 13 places of the own body and 8 of a partner's and let go there, the limb and the whole arm in turn. Vanilla skeletons get the end joints body mods have. It fails when a
finger is bent back past what a hand does. Before fingers opened as a hand's do, and now (2026-12-23), of the hands that settle:

| | `reader` (37) | `reader-builds` (11) | `reader-tops` (6) |
|---|---|---|---|
| Hands let go | 37,296 | 11,088 | 6,048 |
| that settle | 28,007 -> 28,041 | 8,594 -> 8,638 | 4,557 -> 4,571 |
| a base joint over 30° back | 3.5% -> 0 | 3.7% -> 0 | 2.7% -> 0 |
| a middle joint over 5° | 16.3% -> 0 | 24.7% -> 0 | 21.6% -> 0 |
| an end joint over 10° | 5.8% -> 0 | 14.7% -> 0 | 13.3% -> 0 |
| the worst of the three joints | 45 / 40 / 40° -> 30 / 5 / 10° | the same | the same |
| the wrist off its rest, in the middle / 95% | 65 / 115° -> 64 / 112° | 68 / 114 -> 67 / 113 | 71 / 112 -> 71 / 111 |
| the wrist within 15° of an end of its range | 29.0% -> 23.3% | 32.2% -> 25.9% | 30.8% -> 24.8% |
| the hand turned by letting go, in the middle / 95% | 15 / 96° -> 15 / 96° | 30 / 97 -> 30 / 98 | 30 / 98 -> 16 / 96 |
| within 2 mm of the gap | 24,610 -> 25,224 | 7,300 -> 7,553 | 3,558 -> 3,875 |
| three fingers touch | 22,066 -> 25,729 | 6,660 -> 7,950 | 3,501 -> 4,147 |
| fingers that touch | 98,609 -> 111,507 | 29,502 -> 34,504 | 15,495 -> 18,035 |
| the palm's middle inside | 2 -> 0 | 0 -> 0 | 0 -> 0 |
| a finger over 17 mm inside, settled or not | 42 -> 23 | 5 -> 8 | 0 -> 0 |

- The wrist stays near an end of its range mostly on the partner's belly, hip and thigh fronts and the own lower back (68 to 88% of the hands there on `reader-builds`).
- **Time**, the processor's, with the default budgets, before and after in turns on a PC at full load: a dragged frame 0.70 -> 0.75 ms on `vanilla_c0801`,
  1.38 -> 1.55 on `hrbody_chubby` and 1.70 -> 1.92 on `cotton_kurta`; a release 4.3 -> 4.4, 10.6 -> 10.7 and 7.9 -> 8.0, 95% of them 17 -> 16, 32 -> 33 and 23 -> 23.

`-- limbs <folder> [name]` checks the sides, legs and palms on the face against the exact winding number, triangle by triangle, of the body built
in the pose asked about. On the same 37, before and after the side became the winding number's and a leg's own hips stopped counting:

| | before | after |
|---|---|---|
| Of 174,000 points by belly, crotch, thighs, fingers, chin, cheeks and ears, on the wrong side | 8,951, up to 100 mm | 0 |
| Feet moved in the air, seated, of 1,184: the leg swung with nothing there | 293, up to 33 degrees | 60, up to 17 |
| the same standing | 202, up to 58 degrees | 0 |
| Hips dragged 5 to 30 cm in four poses, of 7,104: told over 1 cm deep with nothing there | 740, up to 306 mm | 23, up to 68 mm |
| in the same drags, a leg really over 1 cm in: caught / missed | 1,254 / 14 | 1,238 / 30 |
| Hips dragged 25 cm in 1 mm steps, 296 a pose: steps of a knee over 2 cm further than the drag's own, knees drawn up | 660, up to 162 mm | 123, up to 122 mm |
| sat with the legs wide | 532, up to 217 mm | 21, up to 114 mm |
| seated | 295, up to 262 mm | 8, up to 186 mm |
| standing | 14, up to 92 mm | 0 |
| Palms on chin, cheek, forehead and side of the head: a finger over 17 mm in and not named, of 138 | 0 | 0 |

The missed ones all have the knees drawn up: the middle of the thigh lies 5 cm in the belly already where the drag begins, and is let that deep again.
What is told with nothing there is the rigid pieces' doing. Skin by a joint bends and a piece doesn't: after 20 to 30 cm the belly's is 3 cm off
on average, 8 on a Hrothgar.
The large steps seated come from the back, which jumps in the drag itself at 207 mm.
On 17 clothed and modded characters (`reader-builds`, `reader-tops`) no side was wrong either, of 31,200 points. There the bench also names 90 leg
positions as missed, 71 on one very heavy body. In the one looked at, bench and guard draw the line between hips and other thigh in different places;
the others are open.

`-- drawn <folder> [name]` puts Customize+ profiles on the characters, by its own copy of the plugin's rule, and drags feet, hips and hands in 1 mm steps, a hand also
with the whole arm. It measures the limb as drawn against the bodies as drawn. On the 18 vanilla characters, 180 foot drags, 288 of the hips and 72 of a hand for each
profile: how much deeper than at the start the limb is at worst, on average over the drags in mm, without `LimbClear` (the whole arm: with `ReachCapsules`) / asked on
the built bones / as drawn; then in how many drags it called the limb clear with it over 1 cm in, on the built bones -> as drawn:

| Profile | foot | hips | hand | whole arm |
|---|---|---|---|---|
| none | 43 / 32 / 32, 0 -> 0 | 28 / 24 / 24, 7 -> 7 | 48 / 15 / 15, 0 -> 0 | 34 / 12 / 12 |
| hips 1, 1.12, 1.15 handed on, thigh 1.3, knee 1.25 | 67 / 48 / 48, 40 -> 2 | 39 / 34 / 33, 26 -> 6 | 48 / 17 / 17, 0 -> 0 | 35 / 12 / 12 |
| the thigh moved by 3 cm alone, thigh 1.3, knee 1.25 | 62 / 44 / 44, 44 -> 0 | 32 / 28 / 27, 41 -> 19 | 48 / 17 / 17, 0 -> 0 | 35 / 12 / 12 |
| thigh 1.3 and knee 1.25 handed on | 96 / 86 / 82, 146 -> 0 | 49 / 42 / 38, 111 -> 6 | as none | as none |
| small: hips and thighs .85, arms .8 | 26 / 20 / 17, 43 -> 0 | 21 / 18 / 16, 40 -> 0 | 43 / 24 / 20, 23 -> 4 | 36 / 22 / 18 |
| large: hips 1.2, thighs and arms 1.4 | 91 / 77 / 74, 69 -> 0 | 53 / 49 / 46, 54 -> 4 | 82 / 30 / 22, 21 -> 0 | 64 / 17 / 18 |
| arms 1.25, forearms 1.1 | as none | as none | 68 / 26 / 12, 48 -> 0 | 54 / 26 / 16 |
| thighs 1.3, 1.1, .95 and arms 1.2, .9, 1.3 handed on | 69 / 55 / 52, 116 -> 2 | 34 / 29 / 28, 44 -> 6 | 55 / 12 / 11, 3 -> 0 | 36 / 12 / 11 |
| an uneven thigh, turned, both handed on | 55 / 49 / 41, 101 -> 0 | 39 / 35 / 33, 43 -> 2 | as none | as none |
| thigh 1.1, the knee moved 3 cm along it | 51 / 38 / 37, 51 -> 0 | 28 / 24 / 24, 17 -> 11 | as none | as none |
| the thigh moved to the front and 1.3, both handed on | 68 / 58 / 56, 110 -> 0 | 42 / 37 / 36, 32 -> 4 | as none | as none |
| bones shifted by 2 to 3 cm | 26 / 20 / 17, 10 -> 0 | 21 / 18 / 18, 21 -> 9 | 46 / 16 / 15, 8 -> 0 | 30 / 13 / 13 |
| bones turned by 6 to 13 degrees | 37 / 29 / 28, 34 -> 0 | 29 / 25 / 25, 3 -> 1 | 61 / 44 / 25, 51 -> 0 | 55 / 40 / 16 |
| thighs 1.3 that hand on 1.1, arms 1.1 that hand on 1.25 | 68 / 49 / 49, 47 -> 1 | 36 / 32 / 32, 7 -> 2 | 61 / 17 / 15, 32 -> 0 | 44 / 18 / 13 |
| all of it at once | 55 / 38 / 38, 19 -> 1 | 34 / 32 / 32, 16 -> 4 | 60 / 15 / 13, 9 -> 0 | 38 / 10 / 12 |

- Over all 14 profiles a limb over 1 cm in was called clear in 1,487 drags of 7,560 on the built bones and in 91 as drawn; without a profile in 7 of 540. The worst of
  them is 63 mm in, in a hip drag with the largest profile (184 on the built bones). On these 18 no profile's worst got deeper.
- On `hrbody_chubby`, whose thighs reach past the knee, single cases did: a foot drag with the largest profile called clear 118 mm in (21 on the built bones), a hip drag 49 (16).
  Without a profile it has such cases too, up to 82 mm: the thickness told for a knee is too thin there.
- What is left at worst is what a swing can't clear, as without a profile: a leg that is nearly straight. It is more here because the legs are thicker.
- Any bone and any palm is told where the profile draws it to under .1 mm, in every drag.
- **The drawn foot or hand stays where the drag has it**, to under .1 mm, with every profile but the ones that hand on an uneven scale and a turn: there it moves by up to 41 mm in
  a foot drag and 4 in one of the hips. About the built line it moved by up to 10 cm, a hand by 15.
- A step that touches takes .5 to 1 ms (median by profile and kind of drag; .5 to .8 without a profile), 95% of them at most 2.6 (2.1). On `hrbody_chubby` 1 to 2.8 (.9 to 1.4
  without). Working out how a character is drawn takes .05 to .3 ms, once as the drag begins, up to 17 in single cases. PC under load.
- The knee still changes sides at once now and then, by up to 44 cm with the thigh and knee both 1.3 and 1.25 and 17 without a profile; a plugin has to ease that, as before. A thicker
  leg has to more often: 54 steps over 2 cm in the 180 foot drags for the first profile, 29 without one.
- The whole arm gains most where the arm is turned or longer. With the largest profile and with all at once it ends 1 and 2 mm deeper on average than on the built bones, and with
  the small one its worst case is 121 mm instead of 84: the arm is only one of the things that solve weighs.

| Two bodies, ms | vanilla (16,912 triangles) | modded (504,048) |
|---|---|---|
| Built, winding numbers included in the second | 7.8, 7.8 | 179, 198 |
| Two legs' guards | 9.1, 2.6 | 130, 60 |
| Kept for them, MB | 7.4, 1.2 | 147, 32 |
| A step that touches, median by drag | .5 to .95, .4 to .7 | 3.0 to 7.7, .7 to 1.4 |
| the worst | 1.4, 1.3 | 12, 1.8 |

(Before, after. Debug host, library optimised.)

The arm's points ask the winding number for their side too. On all 37, `armdrags` before and after: across the belly the largest turn a step is 27
degrees on average before and 16 after, the elbow travels 1,940 mm and 1,604, steps over half a degree 6,957 and 6,351, while 0.2 mm more is left in the
body; in at the hip 14,141 and 13,807 such steps; forward 3,834 and 3,900; back, up and across the chest the same. A solve takes about 30% longer
(at most .7 ms on average). All this was before the arm's way round a body was solved anew.

`-- armdrags <folder> [name]` drags a hanging hand past the same bodies with the whole arm, in 0.05 mm steps, each step kept. On the 37, before and
after 2026-12-22 (steps of 1,033,611; depth past the drag's start by the triangles; turns of any joint):

| | largest turn in a step | over .5 / 2 / 10 degrees | elbow's way | depth left, most / mean | off the aim, mean | ms, mean / worst drag |
|---|---|---|---|---|---|---|
| forward | 133 -> 11 | 3,900 / 2,316 / 1,278 -> 58 / 12 / 4 | 737 -> 244 mm | 4.3 / .05 -> 1.3 / .09 mm | .39 -> .19 mm | .85 / 1.8 -> .77 / 2.6 |
| across the belly | 76 -> 7 | 6,351 / 2,146 / 382 -> 14 / 6 / 0 | 1,604 -> 304 | 28.3 / .69 -> 1.9 / .19 | 1.86 -> 1.84 | .50 / 1.4 -> .33 / 1.1 |
| back | 94 -> 2 | 9,068 / 4,096 / 1,068 -> 28 / 2 / 0 | 996 -> 120 | 4.1 / .26 -> 1.2 / .17 | .28 -> .07 | .70 / 1.6 -> .52 / 1.1 |
| in at the hip | 142 -> 31 | 13,807 / 6,011 / 2,726 -> 499 / 26 / 10 | 4,428 -> 182 | 23.7 / 1.66 -> .5 / .08 | 6.87 -> 10.64 | .60 / 1.1 -> .70 / 2.0 |
| up | 25 -> .1 | 1,676 / 218 / 8 -> 0 | 342 -> 171 | 0 | 0 | .03 / .1 -> .02 / .03 |
| across the chest | 50 -> .1 | 2,043 / 609 / 122 -> 0 | 997 -> 282 | 15.7 / .05 -> 1.5 / .07 | .09 -> .04 | .08 / .5 -> .05 / .2 |
| all | 142 -> 31 | 36,845 / 15,396 / 5,584 -> 599 / 46 / 14 | 1,517 -> 217 | 28.3 / .45 -> 1.9 / .10 | 1.58 -> 2.13 | .46 / 1.8 -> .40 / 2.6 |

- Where the jumps came from: 21,477 from a free solve of the upper arm and elbow, which had no single best answer; 13,660 from the swing's search, which
  stopped at a scan step of 2.5 degrees; the rest from thinned points and from going between the two. No drag of the 222 has more or larger ones now.
- The hand is farther from its aim only where the old arm reached it through the body. On the 49,114 poses looked at where the old one stayed out it is nearer,
  .93 mm off against 1.01. On the other 2,704 it is 10.6 off against 3.8, and .4 mm deep against 4.6: aims 12 to 14 cm inside the own hip.
- 390 of 51,818 poses end more than 1 mm deeper than before, none more than 1.9 mm deep in all; 2,228 end shallower by as much.
- Dragged the other way: 36,481 / 15,335 / 5,460 steps -> 775 / 125 / 24, the largest 142 -> 37 degrees, at most 27.2 -> 3.4 mm deep.
  22 poses there are over 3 mm deeper than before.
- Without a kept way: 1,089 / 252 / 58, the largest 37 degrees.
- 17 clothed characters: 21,996 / 11,481 / 5,114 -> 338 / 70 / 11. The hand is farther off there on average, 4.2 mm against 2.9 (`reader-builds`)
  and 4.8 against 2.8 (`reader-tops`), the arm .2 and .07 mm deep against 1.1 and .7. A solve takes .62 and .86 ms on average (.51 and .63 before), 4.9 on the
  slowest drag (2.1).
- Since the kept way is followed first and the others are only looked for when they could win (all of the 37): 636 / 42 / 14 steps, the largest 31 degrees,
  1.9 mm deep at most and 2.13 off as before, .41 ms a solve against .48 in the same session, 2.8 on the slowest drag against 3.4. On the 17 clothed ones 310 / 61 / 10.
- What is left over .5 degrees is mostly the arm grazing the hip: on the Miqo'te rig the least swing that stays out, found by brute force, itself
  moves by up to .74 degrees a step there. The steps over 10 are changes of way.

Against Instant Pose e6d4c77 on the same model files: the same vertices and triangles on all 37, at rest within 0.01 mm,
posed within 0.8 mm for 99% of the vertices (up to 3.8 mm), as weights are bytes here. Given one and the same surface,
3,700 whole-arm drags came out the same, and 185 settled palms until whole fingers were lifted out. That was with the arm's old way round a body.
