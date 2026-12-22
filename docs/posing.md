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
| `BodySurface`, `ContactSurface`, `PosedSurface` | The posed triangles in a grid; the same asked in the character's space; the same following a drag's back. | Instant Pose |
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

A limb pushed right through a body comes out on the far side in one step, as nothing touches it there any more.

## Tests

`dotnet run --project LinkIk.Tests/LinkIk.Tests.csproj -c Debug -- posingtests` runs only these. They cover drags on a made
body and on a real Miqo'te rig.

`-- contacttests` runs the contact tests, on made shapes: the surface against brute force, trimming and skinning, a body
that follows its pose, whole-arm drags against a surface, palms settling, limbs swung clear.

`-- contact <folder> [name]` measures contact on the characters of the reader's folder ([reader.md](reader.md)). On 37
characters, 2026-12-22, each with itself at 0.9 in front:

- A surface of both bodies takes 3 to 5 ms for a vanilla pair and 52 ms for a modded one (494,518 triangles).
- 179 of 185 palms settled, 157 within 2 mm of their gap. 13 were lifted off it to bring a finger out, the others rest over
  a hollow or an edge.
- Whole fingers, before and after they were looked at whole:

  | | only tips lifted out | whole fingers |
  |---|---|---|
  | Palms with a fingertip more than 15 mm inside | 3 | 0 |
  | with any part more than 5 / 10 / 15 mm inside | 116 / 77 / 47 | 106 / 28 / 9 |
  | the deepest part | 99 mm | 25 mm |
  | more than 15 mm inside and not named | 44 | 1, by under 2 mm |
  | Palms within 2 mm of their gap | 167 | 157 |
  | Fingers that touch, of 895 | 704 | 711 |
  | A palm, on average / at most | 3.7 / 18.4 ms | 3.9 / 17.9 ms |

- Ankles crossed while seated: the leg sinks 64 mm at worst on average, 32 with `LimbClear`. Standing, or with the ankle
  on the other knee, the worst stays as it was (51 and 41 mm): a straight leg has no knee to swing, and the hip is at the
  end of its range. The foot has to go elsewhere then, which is the caller's to decide.
- In 1,000 steps the knee moves at most 8 mm in one, against 2 without `LimbClear`. A step that touches takes about
  0.5 ms on a vanilla body and 4 on the modded one.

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
