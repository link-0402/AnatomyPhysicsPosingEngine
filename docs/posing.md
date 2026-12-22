# Posing solvers

Solves for an editor: a bone dragged or turned by hand on a pose that stands still. `LinkIk.Posing`, pure. They always
answer: an aim out of reach is come as near to as the arm or leg goes. For a live hand that rests on a moving body, and
for whether an arm is really clear of it, use `ArmSolver` ([arm.md](arm.md)), which may refuse.

They came from Instant Edit and Instant Pose on 2026-12-22, the maths unchanged: both plugins' old code and this give the
same bits. **Until a plugin references this library it keeps its own copy**, so a fix in one goes into the other.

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
| `LimbBones` | The bones of an arm, a leg, or the head with the neck. | new |
| `LimbClear` | Swings an elbow or knee out of a body, the hand or foot kept. | new |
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
PinSolver.Reach(rig, local, model, chain, aim, rest);

// Or with the clavicle and the back; null where the skeleton has no whole arm:
if (ArmReachSolver.Chain(rig, "j_te_l") is { } arm)
    ArmReachSolver.Solve(rig, local, model, arm, aim, bend: 0, holdHead: true, start, arm.Body);
```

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
- `HandContactDrag` never blocks for long: `FullBudget` and `LiftBudget` (ms) cut its search. `IContactArm` is what it
  drags with; `ContactArm` is the plain one, a plugin's own drag can stand in.
- A settled palm leaves no part of a finger more than 15 mm (`TipInside`) in a body: the finger is bent, lifted or, the
  thumb, swung aside. If that isn't enough the palm goes up from its gap, by at most 2 cm and only as far as needed
  (`Lifted`), unless a finger would then no longer touch. What stays in is named: `InsideFinger`, `InsideDepth`.
- `HandDepth` looks at the palm and at whole fingers. Both leave out a finger's base joint: the thumb's lies 10 to 15 mm in
  the skin under any palm that rests well.

### Knees and elbows out of a body

```csharp
// When the drag begins. shape (CharacterBody.Shape) says how thick the limb is.
var body = new PosedSurface(surface, rig, start, chain.Bones, self, triangles: true, limb: LimbBones.Of(rig, "j_asi_d_l"));
var clear = LimbClear.For(rig, "j_asi_d_l", start, body, shape)!;
// Each frame, after the solve. The same array when nothing touches.
model = clear.Apply(model);
```

A limb deeper in a body than where the drag began (by more than 1 mm) turns about the line from its root to its end, as
little as brings it out. The hand or foot keeps its place and turn, the elbow or knee its bend, and the joints stay in
range. The side it goes to is kept until the limb is clear by itself. When nothing clears it, it takes the turn it sinks
least with, so a straight leg, or one at the end of its hip's range, may stay inside: look at `Last.After`.

Ask it with `triangles: true`. Without, `PosedSurface` measures against thinned points, good to a few millimetres and quick
enough for the thousand depths a whole arm asks a frame, but the depth goes in steps: knees jumped by up to 48 mm.

The skin a limb grows out of is no obstacle to its upper part: a leg's own hips, buttocks and belly, an arm's own shoulder. Half way down the upper
bone they don't count at all, from the middle joint on wholly, rising smoothly between. Everything else, the other leg included, counts everywhere.

The knee can still step further than the drag, in one place: when the limb is clear by itself again it goes back to no swing at once. Mostly with the
knees drawn up, where 3 mm of belly can take 18 degrees to get round.

A limb pushed right through a body comes out on the far side in one step, as nothing touches it there any more.

Each guard's `PosedSurface` shares the surface it was given: a second limb costs a byte a triangle and its own actor's pieces.

## Tests

`dotnet run --project LinkIk.Tests/LinkIk.Tests.csproj -c Debug -- posingtests` runs only these. They cover drags on a made
body and on a real Miqo'te rig.

`-- contacttests` runs the contact tests, on made shapes: the surface against brute force, trimming and skinning, a body
that follows its pose, whole-arm drags against a surface, palms settling, limbs swung clear.

`-- contact <folder> [name]` measures contact on the characters of the reader's folder ([reader.md](reader.md)). On 37
characters, 2026-12-22, each with itself at 0.9 in front:

- A surface of both bodies takes 3 to 5 ms for a vanilla pair and 52 ms for a modded one (494,518 triangles), without the winding numbers.
- 175 of 185 palms settled, 149 within 2 mm of their gap. 16 were lifted off it to bring a finger out, the others rest over
  a hollow or an edge.
- Whole fingers, before and after they were looked at whole, and with the side told by the winding number:

  | | only tips lifted out | whole fingers | winding number |
  |---|---|---|---|
  | Palms with a fingertip more than 15 mm inside | 3 | 0 | 0 |
  | with any part more than 5 / 10 / 15 mm inside | 116 / 77 / 47 | 106 / 28 / 9 | 103 / 27 / 8 |
  | the deepest part | 99 mm | 25 mm | 25 mm |
  | more than 15 mm inside and not named | 44 | 1, by under 2 mm | 2, up to 18.5 mm |
  | Palms within 2 mm of their gap | 167 | 157 | 149 |
  | Fingers that touch, of 895 | 704 | 711 | 693 |
  | A palm, on average / at most | 3.7 / 18.4 ms | 3.9 / 17.9 ms | 5.0 / 27.4 ms |

  The bench ends "FAILED" for one spot, on `vanilla_c1601` and `mens_c1601`: a thumb at the root of the tail lies 18.5 mm in between two of the points
  a finger is looked at by, which read 13.8. The palms that no longer settle are on the thighs of the two Hrothgar and end short of their aim.

- Ankles crossed while seated: the leg sinks 64 mm at worst on average, 32 with `LimbClear`. Standing, or with the ankle
  on the other knee, the worst stays as it was (51 and 28 mm): a straight leg has no knee to swing, and the hip is at the
  end of its range. The foot has to go elsewhere then, which is the caller's to decide.
- In 1,000 steps the knee moves at most 8 mm in one, against 2 without `LimbClear`. A step that touches takes about
  0.3 ms (0.5 on a vanilla body and 3 on the modded one before the nearest skin came from the winding number's tree).

`-- limbs <folder> [name]` checks the sides, legs and palms on the face against the exact winding number, triangle by triangle, of the body built
in the pose asked about. On the same 37, before and after the side became the winding number's and a leg's own hips stopped counting:

| | before | after |
|---|---|---|
| Of 174,000 points by belly, crotch, thighs, fingers, chin, cheeks and ears, on the wrong side | 8,951, up to 100 mm | 0 |
| Feet moved in the air, seated, of 1,184: the leg swung with nothing there | 293, up to 33 degrees | 60, up to 17 |
| the same standing | 202, up to 58 degrees | 0 |
| Hips dragged 5 to 30 cm in four poses, of 7,104: told over 1 cm deep with nothing there | 740, up to 306 mm | 21, up to 68 mm |
| in the same drags, a leg really over 1 cm in: caught / missed | 1,254 / 14 | 1,238 / 30 |
| Hips dragged 25 cm in 1 mm steps, 296 a pose: steps of a knee over 2 cm further than the drag's own, knees drawn up | 660, up to 162 mm | 167, up to 119 mm |
| sat with the legs wide | 532, up to 217 mm | 25, up to 114 mm |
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

| Two bodies, ms | vanilla (16,912 triangles) | modded (504,048) |
|---|---|---|
| Built, winding numbers included in the second | 7.8, 7.8 | 179, 198 |
| Two legs' guards | 9.1, 2.6 | 130, 60 |
| Kept for them, MB | 7.4, 0.9 | 147, 24 |
| A step that touches, median by drag | .5 to .95, .4 to .7 | 3.0 to 7.7, .7 to 1.4 |
| the worst | 1.4, 1.3 | 12, 1.8 |

(Before, after. Debug host, library optimised.)

The arm's points ask the winding number for their side too. On all 37, `armdrags` before and after: across the belly the largest turn a step is 27
degrees on average before and 16 after, the elbow travels 1,940 mm and 1,604, steps over half a degree 6,957 and 6,351, while 0.2 mm more is left in the
body; in at the hip 14,141 and 13,807 such steps; forward 3,834 and 3,900; back, up and across the chest the same. A solve takes about 30% longer
(at most .7 ms on average).

`-- armdrags <folder> [name]` drags a hanging hand past the same bodies with the whole arm, in 0.05 mm steps. It still jumps:
on 18 vanilla characters 18,500 of 504,000 steps turn a joint by more than 0.5 degrees, the worst by 133. Letting the arm's
swing keep the best angle it tried, as `LimbClear` does (`steady` in `SwingOut`), was measured there and left off. It halves
those steps (9,400) and the elbow travels a fifth less, but the largest step grew on 10 of the 108 drags (it shrank on 31),
and where the poses differ more of them end over 1 mm deeper (60) than shallower (32). On the made body one step forward went
from 3 to 20 degrees.

Against Instant Pose e6d4c77 on the same model files: the same vertices and triangles on all 37, at rest within 0.01 mm,
posed within 0.8 mm for 99% of the vertices (up to 3.8 mm), as weights are bytes here. Given one and the same surface,
3,700 whole-arm drags came out the same, and 185 settled palms until whole fingers were lifted out. A whole-arm drag is
touchy, though: a surface that differs by a thousandth of a millimetre can bring another pose.
