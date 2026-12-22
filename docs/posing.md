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

## Tests

`dotnet run --project LinkIk.Tests/LinkIk.Tests.csproj -c Debug -- posingtests` runs only these. They cover drags on a made
body and on a real Miqo'te rig. Whole-arm drags against a body's mesh surface aren't covered here yet.
