# Posing solvers

Solves for an editor: a bone dragged or turned by hand on a pose that stands still. `Ape.Posing`, pure. They always
answer: an aim out of reach is come as near to as the arm or leg goes. `ArmPlacer` and `TwoBone` are for a live body as well: an arm
for a hand that is put somewhere in the air. For a live hand that rests on a moving body, and for whether an arm is really clear
of it, use `ArmSolver` ([arm.md](arm.md)), which may refuse.

## What is in it

| Type | What it does | Used by |
| --- | --- | --- |
| `PoseRig`, `RigBone` | The skeleton: bone names, parents, rest pose. | both |
| `ReachRig`, `ReachFrame`, `ReachPoint` | A live body's joints, pose and world transform for reaching. | new |
| `BodyReach`, `FootTarget`, `KneelTarget`, `StanceTarget`, `StanceGlide` | Position the hips, squat, rise on tiptoe or kneel on both knees. | new |
| `ReachGoal`, `BackJoint`, `ReachMiss` | Bend the back toward a point on the head or bring targets within reach of the hands. | new |
| `ReachBounds`, `ReachPosture`, `ReachState` | Choose and keep a stance for a live reach. | new |
| `SupportHistory`, `BodyReach` | Correct drawn height, move a foot and turn the trunk. | new |
| `HipsLevel`, `BodyReach` | Go from one placement of the hips and feet to another. | new |
| `StandBody`, `StandPlace`, `BodyReach` | Find where to stand for a reach, walk there and lean on the feet. | new |
| `GazeFrame`, `GazeHistory`, `GazeResult` | Aim the neck, head and eyes with `HeadSolver`. | new |
| `PinSolver`, `ArcBend` | Bend a live chain to a point, along a path or over obstacles. | new |
| `MotionTransform`, `MotionMath` | A bone's transform; local and model space, interpolation, the wrist helper's roll. | both |
| `PinChains` | Which bones bend for a dragged or held bone, and up to where. | both |
| `PinSolver` | A hand or foot to an aim with its two-bone limb; any other bone with its strand; a tongue that slides out. | both |
| `LimbSwing` | Where an elbow or knee points by itself. | both, through `PinSolver`; Instant Edit's import also directly |
| `JointLimits` | How far each joint turns. | both |
| `HipSolver` | Moves (`Solve`) or turns (`Turn`) the hips; feet and hands stay. | both, `Turn` Instant Edit |
| `HeadSolver` | Moves the head or a back bone: the back leans, the hips take the rest, the feet stay. | both |
| `TurnSolver` | Turns a bone within its joints' ranges, the next joints taking what is left. | both |
| `ArmReachSolver` | A hand to an aim with the whole arm: the limb, then the clavicle and the back, kept out of an `IArmObstacle`. | Instant Pose |
| `ElbowSolver` | An arm dragged at its elbow or forearm: the hand stays, shoulder and wrist keep to their natural range. | all three |
| `ArmTransfer` | An arm taking something from one hold to another place and hold, and back on the same way. | new |
| `JumpEase`, `TurnEase`, `HandShapeEase` | A place, a turn or a hand's shape told anew every frame: a jump of it is closed smoothly, anything else is left alone. | new |
| `ArmBones`, `ArmTurns` | One arm's joints as `ArmAngles`, read from the skeleton alone; an elbow swung. | all three |
| `ArmPlacer` | The whole arm, helper bones too, for a hand put somewhere and turned some way, frame after frame. | Slappy |
| `TwoBone` | A limb bent to a goal, for a program that turns a live pose's bones itself. | Slappy |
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
| `PalmFrame` | A palm's own axes: points of a hand in palm lengths, and the wrist for a hand put to a target. | new |
| `LimpLimb`, `LimpRule`, `LimpState` | Lets a limb, head or tail hang and swing by its own weight, kept out of bodies and off the ground. | Slappy |
| `RestPose` | Puts a whole pose, kept as turns from rest, on a body of any size. | Slappy |
| `MotionMirror` | A bone's twin, and turns and places mirrored. | both |
| `PosingText` | What a refusal says. A plugin sets its own words once, when it starts. | both |

## Spaces and units

- Metres. Angles are degrees, but for the quaternions.
- `local` is each bone under its parent, `model` each bone in the character's own space (x left, y up, z forward). Both
  arrays follow `PoseRig.Bones`, parents before children.
- Editor solves change `local` and `model` in place and keep them in step. Pass matching copies.
- In `MotionMath` a child's place is its parent's place plus its own offset turned by the parent. **A parent's scale
  doesn't stretch the offset** in an editor pose. The solvers never change a scale.
- `MotionMath.Spring` is one critically damped step: the way to a goal that moves, without a jerk where it sets out. It
  goes the same way at every frame rate. Keep the value and its velocity, and clear the velocity where the value is set.
- `MotionMath.EaseWay` eases a direction the same way. For an elbow over a reach that swings, keep the eased direction whole and
  let the solver take the part across: dropping the rest every frame turns it a little for good.
- The rest pose is the skeleton's own, without Customize+. Joint ranges count from it.
- Bones go by the game's names (`j_te_l`). Editor solves for a missing bone throw `InvalidDataException`, or return null where
  their comment says so.

### A live body

Prepare a `ReachRig` once per skeleton with `ReachRig.Prepare(rig)`. Keep the local rest scales. In the game's pose
each parent stretches its child's offset along its own axes before turning it. The two legs can have different lengths.
Either knee can have a calf link (`j_asi_c`) between it and the ankle.
Turn the body toward the target before solving. Forward is model +Z. Both knees share one floor height in world space.

Each frame, `new ReachFrame(reachRig, model, root, unit)` borrows the current model transforms read-only. Their
positions already include bone scale. Only `root` takes them to world metres, scaling along the model axes before
turning and translating. Plane normals use the reciprocal scale before the turn. `unit` sizes prescribed distances
in model space and defaults to 1.

`MissingBone` on the rig names the first unusable bone between the body and either ankle. The frame's `Valid`
requires both legs, a matching pose and invertible transforms. A missing toe turns off `CanTiptoe` alone.
`ValidFor(ReachPoint.HeadPoint)` also needs the back, neck and head. For `LeftHand` or `RightHand` it needs
the back to the chest and that side's shoulder.

If a result is nonfinite or a rotation cannot be replayed, the solve leaves the output buffers untouched.
On `Found == false` (or zero moves from `BendBack`), keep the current animation and leave the previous state alone.

### Hips and planted feet

```csharp
Span<ReachMove> moves = stackalloc ReachMove[BodyReach.LegMoves];
var frame = new ReachFrame(reachRig, model, root, unit);
var result = BodyReach.Squat(frame, drop, straight, moves, previous);
```

- `Squat` lowers the body from the given pose by `drop * unit` model metres and moves it back by 30% of that.
  With `straight`, the hips go straight down until the shins would tip forward past 50°, then go back as needed.
- `BodyReach.PlaceHips(frame, target, moves, previous)` takes a world target for `n_hara`, which carries both the
  pelvis and the back. The pose may already include a turn or a shift. Each leg sets a minimum and maximum
  distance from its ankle. The hips go to the closest place in model space that satisfies both legs.
- Both feet keep their position and orientation by default. To put one elsewhere, set `Left` or `Right` on
  the frame to a `FootTarget` with a world ankle position and an absolute world rotation. The knee bends
  toward the toes as the body goes down. A world direction in `Pole` overrides that. `Swing` adds a turn
  about the thigh-to-ankle line in radians, mirrored on the right. The calf link keeps its animated bend.
- Apply `moves[..result.MoveCount]` in order. For each bone translate the whole branch by `Translation`,
  then rotate it by `Rotation` about the joint's new position. Both changes use model axes.
  `Hips` gives the achieved position, `Remaining` the requested position minus that, and `SupportError`
  the larger support miss, all in world metres. Start `previous` at `default` and keep `result.Next` only
  for the pose shown. As the thigh comes off the hip-to-ankle line, the animated knee direction takes over
  from the remembered one between 1.5° and 4.5°.
- If the feet cannot both be held, a leg has no length, the pose is invalid or the buffer is too short,
  `Found` is false and the buffer stays untouched.

### From one placement to another

A solver above gives one pose. These take a body from one to the next, or back to its animation.

- `KneesAhead(frame, drop)` returns the frame with a `Pole` on both pins. The knees go over from the bend in the pose
  to straight ahead of the body during the first 0.12 of drop, for a squat on toes that point in.
- `Between(frame, from, to, share, level, moves, previous)` takes two results solved from the same frame. The hips go in
  a line and the knee directions with them, both feet on their pins. Ease `share` yourself.
- A kneel with `LevelHips` can become impossible for a moment, for instance as a stride lifts a foot. Keep
  `HipsLevel.Of(moves)` of the last good one. `PlaceHips(frame, target, level, share, moves, previous)` puts the hips
  somewhere with that share of the levelling still in them, so they don't tilt back in a frame. It needs three moves more
  than `LegMoves`, and so does `Between`.
- `KeepStance(frame, target, stood, knees, moves, previous)` is for a body that something has moved in the pose since it was
  placed, such as a shake or a breath. Read `Stood.Of(frame)` before that and let `target` be where `n_hara` is after. Both feet
  go back where they were. For a kneeling body the knees do too, by the share `knees`. The hips give way as little as the legs
  allow, and stop short of locking a leg straight unless it was straight already.
  The first move is the way the hips had to give. To take it off the pelvis alone, put that move on `j_kosi`.
- `GlideStance(frame, turn, target, step, weight, moves, ref glide, previous)` has the hips, the knees and the feet all glide to a
  squat or a kneel at once, for a stance the user scrolls up and down. `Kneel` with its `Transfer` puts one weight after the
  other instead: first the squat, then the knees, then the feet.
  - The caller sets the pace. `step` is the share of the rest of the way to go this frame, for instance `1 - exp(-3 * seconds)`.
    `weight` blends the stance in and out over the animation. Keep one `StanceGlide` per body, `default` to start with.
  - `StanceTarget.Drop` goes by the height of the hips at rest, not by the animation's. A kneel begins as high as the squat at `Drop`,
    `Seat` sits it back to `MostSit`. Give the deepest squat in `Over` so the hips stay over one spot. To rise on the knees lower `Drop`.
  - In a squat the feet keep their world pins as the root moves or turns. Turning over for a kneel each heel lifts by
    the amount its own live foot needs. Give finite, nonnegative `KneeHeight`, `AnkleHeight` and `ToeHeight` at size one.
    Knees that are down stay on the floor while the hips rise and sit back. The hips level by as much as the knees carry.
  - To go on from another solver's stance start with `new StanceGlide(joints, kneeling)`, from the joints last shown.
    Pass their blend weight on the first frame. With `step` zero the handoff holds that pose.
    `glide.Goal` is where the hips are going, `glide.Left` how far that still is. Drop the glide once it is up again.
  - It needs three moves more than `LegMoves`. Put them on the pose first, then turn it by `turn` about the moved `n_hara`.
- `Follow(frame, left, right, share, groundY)` eases the pins from the feet last shown to the live ones already in the
  frame. Give the live pins their `Pole`, the way from the ankle to the knee in the animation. The toe stays off the ground
  as the foot rolls. `share` is what's left of the shown feet, so run it from one down to zero.
- `ShoulderAfter(frame, translation, body, back, side, out at, out turn)` tells where a shoulder ends up after moving the body and
  turning its back joints, without replaying a pose. Use it to see whether a hand will still reach before you bend.

### Tiptoe and kneeling

Give each solve the original pose and vary the amount on the way up or down. The caller sets the pace.

- `BodyReach.Tiptoe(frame, rise, moves, previous)` needs `BodyReach.TiptoeMoves` slots and a toe on each foot.
  Each ankle rises by `rise * unit` up to the top of its own arc about the ball. A counter-turn keeps the toe
  facing the same way. An explicit foot pin sets the starting place and turn, including any heel lift.
- `BodyReach.Kneel(frame, target, moves, previous)` needs `BodyReach.LegMoves` slots, plus three when levelling
  the hips. In `KneelTarget` give the actual floor's world `GroundY`, even when shoes have raised the root.
  Give distances at size one, including knee and ankle heights above that floor (defaults 0.055 and 0.045).
  The shins lie back with room for the toes.
- `Sit` is the thigh angle back from upright in radians. A negative angle puts the hips ahead of the knees.
  During a transfer to a negative angle the thighs first come upright, then the hips ease forward.
  Reversing `Transfer` follows the same path back.
  `KneeAhead` sets the forward limit from the root. Leave it out to keep the depth of a straight squat at `Drop`.
  `Spread` sets how far to each side the knees go. At zero they part a little as the body sits back.
  The longer thigh can go farther out so both knees reach the floor.
- To put the knees a given distance apart, use `new KneelTarget(groundY, sit, KneeWidth: .185f)`.
  This is the full distance across the body at size one, centred between the hip joints. Each thigh goes
  as far forward as its length allows, so one knee can land ahead of the other. `KneeAhead` and `Spread`
  still place the hips. Near upright the hips can come down up to 0.002 to make room, unless you give
  `HipY`. Each knee stops at the edge of its own reach. Leave `KneeWidth` out for the usual spread.
- With weight on one leg the hips can tilt far enough to send one knee out or ahead.
  Give `KneelTarget` or `ReachBounds` `LevelHips: 1` to ease out the roll by the time both knees touch
  at `Transfer` 0.5. Use a fraction for part of the tilt, or omit it to keep the animated tilt.
  The pelvis keeps its pitch, yaw and forward hinge. Near upright with `KneeWidth`, the thighs take up
  the difference in depth between the hips. A knee changing direction can swing a little wider on the way.
  The three back joints turn the other way, mostly at the waist so the chest travels little. This needs
  the back through `j_sebo_c` and uses none of the `BackJoint` bend allowance. Like the width, the fraction
  on a chosen posture takes precedence over the bounds and stays with the glide through release.
- For a handover set `Drop` to the squat depth and `HipY` to the squat result's world `Hips.Y`. This height
  overrides `Sit`. Vary `Transfer` from 0 (straight squat) through 0.5 (both knees down, feet still pinned)
  to 1 (kneeling, the default). The knees stay at support height while the feet turn back. Raise `HipY` to rise
  on the knees. The shorter reach sets the highest position and `Remaining.Y` gives any shortfall.
  Incompatible supports leave the moves untouched.

### Back, neck and head

```csharp
Span<ReachMove> moves = stackalloc ReachMove[BodyReach.BackMoves];
Span<ReachMiss> misses = stackalloc ReachMiss[2];
int count = BodyReach.BendBack(frame, [
    new(ReachPoint.LeftHand, leftTarget, Radius: leftReach),
    new(ReachPoint.RightHand, rightTarget, Radius: rightReach),
], moves, misses);
```

Give `BendBack` the pose with the hips where they should stay. It writes one turn per joint, bottom up,
leaving hips and feet alone. Apply `moves[..count]` as above. Zero means an invalid request, a missing chain
or too little space. Both buffers then stay untouched.

- Use at most one goal each for `HeadPoint`, `LeftHand` and `RightHand`. All targets are world points.
  The misses come back in the same order. `At` is the point reached and `Remaining` the vector from there
  to the target, both in world metres.
- For a head point give `Offset` in the head bone's local axes, already sized. `Facing` is the world direction
  to look in, or zero to leave it free. The face looks along model +Z at rest. After the reach the head turns
  toward that direction, then applies the optional world rotation `Turn`. If the point has an offset,
  the back and neck reach again with that head turn in place. Turning about the head joint leaves
  the joint itself where it was. `FacingError` measures the angle left in radians after all turns.
  As a target comes close to the waist the back spends more of its bend on a forward bow. This keeps it
  from folding the other way as a target crosses under a joint. When the target and the head point are
  nearly opposite about a joint, the solver shares its correction across the passes of both reaches.
  In a deep bow the head lifts the chin to look forward and the back uses less of its extra room for the
  second reach.
- For each hand give its available `Radius` in model metres from the upper arm joint. The two shoulders
  move together, each with its own distance to cover. A hand's `At` is the nearest point to the target within
  that radius. The arm solver still places the hand. A head goal reserves the back. Any hand goals then
  measure the reach left in that pose.
- By default each back joint has 32° for a head goal, the neck 40° and the head 36°. Facing allows 35° more
  at the head and 10° more at each joint below. For hands alone the three back joints have 30° each.
  If the head is present it turns three quarters of the way back up, up to 55°.
  For one hand the back bows forward up to 45°, shared 40%, 35% and 25% from the bottom up.
  This keeps the bend on one side when a low target passes under the shoulder. If the hand still falls
  short, the shoulder can dip or twist up to 35° within the remaining room at each joint. Both turns
  ease off where turning barely improves the reach. Check `Remaining` even at the chosen stance.
  For two hands the back starts with the average of the forward bends each arm needs. The shoulders
  then reach together with the room left. Corrections ease off for low goals and near each joint's limit.
- To prescribe the shape and room to bend, supply five `BackJoint` values from `j_sebo_a` through `j_kao`.
  For hands alone you can give just the three back joints to leave the neck and head to the caller.
  `Bias` turns each branch about its moved pivot in model axes before reaching. `Limit` gives the radians
  of bend left from there. Zero holds that joint. `Extra` gives the head's facing allowance or the additional
  room for the second reach below it. With both neck and head held, the base reaches first and the upper
  back helps with what remains. The caller supplies any motion over time.

These settings of a `ReachGoal` are for a reach that comes and goes. Without them the reach is as above.

- `Weight` is how much of a head goal to show. The target starts where `Bias` has put the point and the head takes that
  share of its turn to `Facing`. Scale each joint's `Limit` and `Extra` by the same weight.
- `Tilt` adds yaw, pitch and roll in radians after the look, about up, the face's left and the way it looks. The back
  brings the point back onto its target.
- `Meet` makes up what the passes leave after the head has turned. The neck opens or closes to the target's distance from
  the waist, then the waist swings the point there.
- `Bow` is how much of the forward bow to take near the waist, along with the chin's lift. At zero each joint turns straight at
  the target. For one hand by itself zero takes the back straight at it and twists it to a target at the side, where the usual
  arc stays in front. A target passing under a pivot can then fold the back the other way, so keep it for targets ahead.
- `Travel` opts a head point into contact fitting. Zero fits the point and the turn together. For a stroke, pass
  the target for this frame and the world displacement from a fixed reference on the stroke. The back first reaches
  for `Target - Travel`, then carries that facing to the target within the joint limits. Check `Remaining` when the
  point is beyond reach. This fit uses the neck and head's `Limit` for the final pose. `Extra` on the head guides
  the look and the three back joints can use their `Extra` for contact.

For continuous contact keep one `ContactMotion` per body, starting from `default`. Call
`motion.Follow(frame, goal, moves, misses, joints, seconds)` instead of `BendBack` and reset on a break.
It starts from the last bend and shares the movement over the joints. The step allowance is one turn per
second in model space. A joint whose limits shrink on release always comes back inside them.
`ContactLine` aims from a pivot towards a point on the face with the waist held. `KneelingLine` allows a
downward slope from a high pivot. If another contact has brought the body down, use `FitsKneeling` on
approach to decide whether to pass `alreadyLow`. That allows for the height on the knees even up close,
provided the pitch stays within 60°. `MeetLow` finds a meeting at the lower of two heights for planted bodies.

`ShapeBack(frame, angles, weight, joints, tipped)` fills in `Bias` to pitch each joint to an angle against its rest,
whatever the animation has it at. Pass the forward turn already in the hips as `tipped`. Hold the neck and head with a
`Limit` of zero and the back alone reaches out of that shape.

For forward pitch alone, `BodyReach.PitchForReach` takes the starting pivots from the bottom up, their shares
of the bend, the pitch axis, shoulder, target, reach radius and maximum pitch in radians. Use one space
throughout. It returns zero within reach and up to the maximum otherwise.

### Choosing a stance

```csharp
Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
Span<ReachMiss> misses = stackalloc ReachMiss[1];
var bounds = new ReachBounds(groundY, Rise: .055f);
var result = BodyReach.Solve(frame, [new(ReachPoint.HeadPoint, target, offset)], bounds, moves, misses, previous);
```

Use the goals of `BendBack`, or a single `Hips` goal to compare hip positions. Give the original pose and any
foot pins. A successful solve returns both legs and any back turns in one list. Apply only `moves[..result.MoveCount]`.
The world misses follow the goals in order. `Remaining` on the result is for the head if present, otherwise
the first goal. Failure leaves both output spans alone.

- `new ReachBounds(groundY)` allows squatting up to 0.28 and kneeling up to 68°. Set `Drop` or `Rise` to zero
  to disable that movement and `Sit` to null to forbid kneeling. Distances are at size one, angles in radians.
  The ground height and optional `Surface` plane are in world space. Both knees must stay on the positive side
  of the plane. Automatic tiptoe needs both toes and a head or hip goal.
- Give `ReachBounds` a `KneeWidth` for `Solve` to keep in the chosen `ReachPosture`. For `SolvePosture` and
  `Glide`, a kneel takes its width from the posture first, then the bounds. The glide keeps that width on
  the way back. An explicit `KneeStop` holds the farther knee back too.
- `KneeStop` measures forward from the root. By default the stop is 0.02 short of the target, at most 0.60.
  A standing knee closer than 0.10 to the stop adds cost. Kneeling normally puts the knees up to 0.12 ahead.
  A kept kneel allows 0.03 of sway at the inferred stop. An explicit stop still applies in full.
  For spread knees, a larger `KneeAhead` lets them advance to fit the prescribed back shape, still respecting
  an explicit stop. `PreferredSit` centres the sitting cost around an angle and `FromBelow` penalizes reaching
  down from above a head target. `SitForHeight` converts a hip joint height to an angle for a given spread.
  A head target can also take advantage of a larger `KneeAhead` with the usual knee width, up to the stop.
  A contact with a prescribed spread can try the natural hip width too when it needs the extra height.
- The cost includes the bend needed from the hips, the amount of leg movement and the predicted shortfall.
  For one hand or a head point with the usual back and no knee spread, compare stances in side view
  on the resting skeleton. This keeps the idle's sway and a shoulder's sideways reach out of the price.
  The estimate for a heel rise brings the hips forward by 30% of the rise and measures the knee from the
  standing ankle. The live pose still pivots about the ball of the foot.
  On a new search, check contact in the live pose. If the cheapest stance misses and another reaches,
  take the cheapest one that reaches. Allow 0.002 beyond a hand's radius and 0.03 for a head point at size one.
  For two hands it charges the shared bend once and both shortfalls separately. The live back reaches from
  the first back joint. On the knees, `Hinge` reports the forward turn already applied at `n_hara`. It carries
  the pelvis and back together. For one hand the pelvis takes a share of the forward reach based on
  how far the shoulder falls short. For a low, close head goal the pelvis tips forward even when bending
  back would cost about the same. As the pelvis tips, the hips stay within reach of both planted feet until
  the knees take the weight. Supplying `BackJoint` values prescribes the starting shape and slack and
  disables the automatic hinge.
- Keep `result.Next` only when accepting the pose. `Next.Posture` gives the chosen distances and angle.
  The same stance is tried first while the targets stay within 0.06 of where it was chosen. Beyond that,
  a different stance must improve the cost by `Margin` (default 0.05). A forbidden or blocked stance loses
  immediately. Pass `default` for a new interaction or after a break in posing.

### Gliding to a chosen stance

Keep the choice and the glide separately for each body. Start both at `default`. The choice tells you
where to go. The glide remembers what is on screen, including the last goals and any authored joints.

```csharp
var previous = default(ReachState);
var shown = default(ReachGlide);
ReachPosture destination = default;
```

On each frame give the original animation and foot pins. Set `choose` for the first request and whenever
you want a fresh choice. Give an empty `goals` span as soon as the goal disappears. Here a full glide
takes 200 steps. Pass zero for the first frame if it should show just the animation.

```csharp
Span<ReachMove> moves = stackalloc ReachMove[BodyReach.MaxMoves];
Span<ReachMiss> misses = stackalloc ReachMiss[3];
if (choose && !goals.IsEmpty)
{
    var choice = BodyReach.Solve(frame, goals, bounds, moves, misses, previous);
    if (choice.Next.Posture is not { } wanted)
        return;
    destination = wanted;
    previous = choice.Next;
}
if (goals.IsEmpty && shown.Progress == 0)
    return;
var step = BodyReach.Glide(frame, goals, bounds, destination, firstFrame ? 0 : .005f, moves, misses, ref shown);
if (!step.Found)
    return;
// Apply moves[..step.MoveCount] to this frame.
```

Apply only the glide's moves. The search is a preview. The `step` argument is the **increment per frame**
from zero to one. Keep it small and positive in both directions. Passing one takes the whole remaining
distance in a single frame. If you prescribe `joints`, give them to both calls.

- **A different stance, halfway or at full reach.** Pass the new destination and goals straight away.
  Keep calling with the latest request. `Glide` returns along the old path all the way to zero before
  starting the latest one. Changing the number or order of reaching points or the joint count does the
  same. This gives up contact during the change. Switching to `SolvePosture` partway can snap the back.
- **Continuing a descent.** For a hips-only glide into a kneel, call `shown.LowerTo(destination)` on a copy
  before `Glide` and keep it on success. This can start from the current squat or change a kneel's destination
  before touchdown on the same supports. Other changes still come back through the animation.
- **Lost goals.** Keep passing empty goals until `shown.Progress` reaches zero. The glide keeps the last
  goals and joint settings by value. While `shown.Releasing` is true, including the frame at zero,
  `shown.Posture` and `misses[..shown.GoalCount]` still describe that reach in its original goal order.
- **Moving goals.** With the same posture and reaching points, the glide follows the live targets. Move
  them and any authored turns continuously. For an abrupt replacement with the same posture and points,
  pass empty goals for one step to start releasing, then pass the replacement.

At zero the animation holds, subject to the foot pins. The pelvis, back, neck and head turns come in
together. The legs ease into the squat or heel rise. On a kneel the knees take the weight halfway through,
then the feet can turn back. Keep the current bounds valid for the returning pose too. A blocked support
or invalid solve leaves the glide and both buffers untouched. For a trial, pass a copy of `shown` and
keep it only if you apply the moves.

Use `SolvePosture` for a prescribed pose. Its `transfer` puts a kneel between the squat at `Drop` and
the full sit. The back reaches at full strength even at zero transfer. Omit `hinge` to follow the goal's
bend times `transfer`, or supply the pelvis turn to show in radians. Both prescribed calls return zero
cost and keep only the knee directions in `Next`.

### Turning a live body

These calls use radians, metres and seconds. Replay the returned `ReachMove`s in order, turning each
subtree about its current pivot. Supply a fresh `ReachFrame` after applying a turn. In particular,
read the shoulder again before placing an arm. Zero moves leaves the move buffer alone.
The first three calls need only the joints they turn, so they also work for a body whose legs are missing or unreadable.
`BendToward` needs just the waist (`j_sebo_a`) and the neck. A joint missing between them, or one that can't be read, keeps its
share: the spine that is there bends that much less. Without hips, a head or arms it bends all the same.

| Call | Inputs and state | Moves |
| --- | --- | --- |
| `BodyReach.TurnFor` | World points and weights from 0 to 1. Keep one yaw, initially zero. Optional model rotations for the three joints compose as `additional * yawTurn`. | 3 |
| `TurnBack` | Model heading and signed yaw, pitch and roll in that order. Give a share per joint, beginning at the waist. | 1 to 5 |
| `BendToward` | World point, angular limit and four shares through the neck. Counter turns the head back and hang restores the arms, each from 0 to 1. | 2 to 7 |
| `Pitch` | An angle per joint in radians from the waist up, about the line from hip to hip. | 1 to 5 |
| `RestoreHead` | The head's model rotation before the body moved, the share of the way back, the most to turn, and a weight on both. | 0 or 1 |
| `RestoreArms` | Both upper arms' model rotations from before, null to leave one, and the share of the way back. | 0 to 2 |
| `Rock` | World displacement of the head, share and limit of the change in bend, soft zone in model metres. The head keeps its orientation. | 3 |
| `Nod` | Current point on the head and its goal in world space, model rotation axis and a limit per joint. The two passes share the limit. | 2 |

`TurnFor` smooths each weight before averaging, eases yaw and multiplies by the strongest weight.
It can advance yaw even when the visible turn is too small to draw. Passing empty goals and no
additional turns releases it. Use a copy of the yaw for a preview.

`SharedPoint` projects a preferred spot into two reach spheres in any one space. With `ordered: true`
the second reach has the final say on all twelve passes. Otherwise separated reaches divide the
distance in proportion to their radii. `Align` gives the weighted mean translation from points to
goals, limited by its total length. Supply empty weights for equal influence.

### Standing for a reach

These work out where a body stands before the pose is solved. A `StandPlace` is a step along the model's x and z at size one and
a yaw in radians about the body's pivot, off where the pose has it. A foot has one too.

```csharp
var body = new StandBody(pivot, leftShoulder, rightShoulder, leftArm, rightArm, unit);
StandPlace goal = BodyReach.StandFor(body, leftWrist, rightWrist);
// With both feet down and one of them far enough from the goal:
var (foot, to) = BodyReach.NextStep(left, right, goal, stride: .33f, last);
// Each frame, progress on the caller's clock:
StandPlace now = BodyReach.Step(from, to, progress, out float lift);
StandPlace hips = BodyReach.HipsBetween(left, right, goal.Yaw);
```

- `StandFor` puts the shoulder of each hand an easy reach off its wrist target, on the side the body comes from. `ease` is how
  straight the arm is there, `drop` how much lower a crouch will have the shoulders. A target well to a side turns the body, sooner
  if it has to walk. Give `yaw` to keep it facing one way. It knows nothing of what stands there: stop the result before it.
- `RoundPastArm` says how far a target has gone round a shoulder past where a hand can stay on it. Turn the body back by that.
- `NextStep` picks the foot and its landing. Whether to go is the caller's choice. A rest below `LastStep` isn't worth a step.
  Give `last` as null for a first step.
- `Step` for places eases along the way and lifts the foot by a third power, up to 7 cm. The knee of a nearly straight leg moves
  with the square root of the lift, so the squared sine of the other `Step` would start it with a jerk.
- `HipsBetween` turns the hips toward a yaw by at most 45 degrees off the feet. Ease it with `MotionMath.Spring`.

Feet moved off the pose lean the whole body. `TipFromAnkles` returns the root for that: along with the feet's middle, tipped about
the ankles toward the reach. Solve the legs there with both feet pinned, then call `FinishReach` on the same frame and buffers.
Feet set wide pull the hips lower than asked. It keeps `give` of that, puts the hips back up by the rest and bends the back for what
is missing. Give a squat's `drop`, or null for a kneel. Its leg moves are still those of the lower hips: place the feet again from
`Hips` when the pose is drawn.

`LiftHeel` raises one heel over the ball of its foot, for a tap. It takes the joints, returns the ankle's way and the foot's turn,
and leaves a foot alone that isn't flat below its knee. `Tiptoe` raises both and the body with them.

`InReach` says whether a hand gets to a point, by the arm alone or with `legs` that step in and crouch for it. For two people
with a hand in each other's, `ApartFor` gives how far apart they stand at ease and `ApartAtMost` the limit a large difference in
height sets, or null. Both take a `HoldingArm` of each in world space.

### Two heads that meet

`Meet` looks for the spot two heads reach with the least strain on both, or with the smallest gap if none is reached. Give each a
`MeetingBody`: its frame with both feet pinned, bounds and the mouth's offset in its own axes, and where those are in the world. Start
`MeetingSearch.Between` with both mouths and how high each is standing at rest. Each call tries at least one spot, then more while
they should fit in the milliseconds left, so keep the poses as they were until it returns true. `Best` then has the share of the way
over, the height, the slope the two look along, who rises, and both stances for `SolvePosture`. The two frames of that solve come from
`YawTo`, `Turned` and `KneesAhead`, as here.

### A stance that's kept

Give `Solve` a `ReachStay` to keep the posture in `previous` while it still does. It stays while the goals are within `Room`, or while
another of the same kind at nearly the same height would gain less than `Better`. `Next` is then `previous` itself. A change leads back through
standing, so it's worth more than a few millimetres. Set `Lost` for a reach that had contact until this frame: outside `Room` it may then change at once.

### Down until both feet reach

`Settle` says how far the hips come down for legs that wouldn't reach their feet, eased from the last answer. What can't be made up by
going down brings the hips along over the floor, or the foot, if it `Gives`. Pass the stride and the feet's lifts while stepping. Then
place the hips lower by the answer.

`RestoreNeck` puts the neck and the head back where they were before the back moved, for a mouth that stays on its spot. It's for a
sway of a few centimetres, the neck itself gives.

### Moving supports

`LevelForDrop` takes the desired vertical drop, body size multiplier, standing hip height, thigh
length, kneeling knee height and maximum sit angle. Use one scale for all measured lengths. The
default squat ends at level .40 after .28 metres times size. The upright kneel starts at .41.
Inside the gap the nearer support wins. The sitting part uses `SitForHeight`.

`SeatForHeight` is the kneeling half for a control whose deepest squat is lower than an upright kneel: how far from that squat's
height to the full sit a hip height is.

`Step` takes two world foot targets, a world support normal, the desired lift in metres and the
fraction of the step elapsed. The foot eases between the targets and lifts by a squared sine.
The caller decides where and when to step.

Keep a default `SupportHistory` for one stance. Give `SupportHeight` the left and right drawn
ankle and knee drops in model metres and the standing ankle baseline. Pass NaN for unavailable
measurements. The last valid support survives a missing frame. Pass the fraction of kneeling
already shown, the weight of the whole stance and whether the destination is kneeling. The latter
keeps the standing measurement while the feet leave the floor. Subtract the result from model Y.
Each support correction is limited to 120 mm and the shown correction eases over .08 seconds.
`KneesBelow` is how much lower the knees were last measured than the feet. Add it to a height taken over
from a squat to a kneel.

### Looking at a point

Use model metres, unit rotations and radians. In `GazeFrame` supply the current neck and head
pivots, the neutral eye midpoint relative to the head, the chest's turn from rest, then the
current and rest model rotations. A missing neck has both rotations zero. Use `ShareYaw` before
moving the body, then read the updated frame for the face.

```csharp
// Keep history for this owner and skeleton. Start with default.
GazeResult look = HeadSolver.Look(frame, target, weight, seconds, ref history);
if (look.Found)
{
    TurnBranch(neck, look.NeckDelta);
    TurnBranch(head, look.HeadDelta);
}
```

`Look` follows a point squarely from the moving eye origin. It predicts where the neck carries
the head and eases the resulting yaw and upward pitch. Confidence falls when the target gives
little indication which way to turn. A zero weight still advances the angles.

For a partial turn call `history.Track(target, weight, seconds)` once per frame. Give its point
and weight to `HeadSolver.Follow`, with the share of the angle to turn, its cap and the two
off-axis angles over which to fade. Optional `tip` angles tilt the neck and head back first.
To ease away, keep supplying the last target with weight zero. `Keep` restores a previous head
orientation after the trunk has turned. `Predict` rotates a landmark around an estimated pivot.
`PitchNeeded` subtracts the pitch already present, accounting for the previous lean.

`Eyes(direction, most)` returns a turn in face axes. The span overload takes the latest head,
a model target, the weight left by the expression, horizontal limit, the face skeleton's rest
head, and the current transforms and rest rotations of the eyes present. It writes one or two
absolute model rotations from a shared midpoint. Call it for each face skeleton, and again
after a later head turn. This leaves gaze history alone.

### Live chains

These `PinSolver` calls borrow spans for one call. Use model metres and radians, with one more
point than links, including the free tip. Keep the original goal for measuring any miss.

- `FitAxis` fits a positive turn about a unit axis. Give radius vectors from the pivot, their
  displacement errors and weights. Only the torque is weighted. Damping is a length, gain a
  multiplier and the final bound an angle.
- `BendAt` takes a fraction along the chain and a goal. A positive reach first projects the goal
  within reach of the shoulder. Give one angular limit per link and replay its model deltas
  parent first. A zero limit pins that joint. For a driven chain use the overload taking the
  current whole bend, surface offset, step fraction, pull limit and a pull kept by the caller.
  It updates the pull once. Both bend and pull are axis times angle.
- `PathPoint` samples by distance along a polyline. Each quadratic corner uses up to 45% of
  either adjacent piece. Its overload also gives the unit way the path goes on there, and `PathLength`
  its length along the straight pieces. `FollowPath` takes original and mapped distances for every point,
  including the tip. It updates positions and absolute model rotations in place and writes
  the length fraction retained per link. The weight blends the turns. Include any desired
  easing of compression in the mapped distances. Keep the path and distances separate from outputs.
- `ClearArc` fits up to 256 links in the plane from the first direction toward down. Supply
  starting points, desired lengths per link, radii per point, obstacle sweeps, the preferred
  last direction and the largest ratio of desired to starting length. The result includes the
  root. For a measured profile supply `ArcBend`, the fraction of the total turn at each link and
  the centreline offset at each point. Start `previous` at `float.NaN` and keep the returned
  root angle. A vertical first link gives no plane and returns false. The search checks
  midpoints and ends, allowing the original proximity to a surface. If even the highest arc is
  blocked the detailed overload reports `clear == false` and returns that arc.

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

## An arm dragged at its elbow

```csharp
var arm = ArmBones.AtForearm(rig, "j_ude_b_l")!;     // or For(rig, "j_te_l"); null where the skeleton has no such arm
var state = new ElbowDragState();                          // once per drag

// Each frame, on copies of the pose the drag began with; aim is where the elbow was, moved as the mouse has.
int[] changed = ElbowSolver.Drag(rig, local, model, arm, aim, state);
```

- Shoulder, wrist and both lengths are fixed, so **the elbow has one freedom: round the line from shoulder to wrist**. On a nearly straight arm that circle is
  a centimetre or two and the elbow hardly moves, wherever the mouse goes. The collarbone stays out of it.
- The hand keeps its place and its turn (.0002 mm on a real rig). The forearm stays a pure hinge, as in the game's clips: what the swing asks of the
  wrist is taken by the hand's joint. `n_hte` takes half of its roll, `n_hkata` its share of the upper arm's.
- **It stops where the shoulder or the wrist would leave `ArmLimits.Keep`**, the ranges `ArmSolver` goes by, measured on the game's clips. An arm past a range
  already may stay so and gets no worse: it may then have only a few degrees. That leaves about 80 to 100 degrees either way from an arm as the game has it. The room is
  the unbroken stretch round the start, looked for in steps of 3 degrees. Stopped, the elbow waits there until the mouse is back in its room, from either side.
- Where the mouse crosses the arm's line the way round it turns over at once. The elbow goes at most pi times as far as the mouse, so it swings there instead of
  jumping, and one single step still arrives.
- Not `JointLimits`: that is a box for each axis and isn't mirrored for the left arm.

## An arm for a hand put somewhere

```csharp
var state = new ArmPlaceState();                           // once per arm
var hang = new ArmHang(chest, collar, shoulder, upperLength, foreLength);   // this frame, as drawn
var got = ArmPlacer.Solve(arm, hang, new(wrist, hand, elbowWay, swing), state, seconds);
```

- Gives the turns of the upper arm, forearm, hand and the three helper bones. The game's own arm, asked for by its wrist, hand and elbow, comes out again to
  .1 degrees; the wrist's and elbow's helpers to .3, the shoulder's to 2 to 17, as the clips themselves differ there.
- **The hand is always placed.** Its wrist may be past its range when it is asked to be; only the user's `swing` is held to the ranges. The hand rolls about the
  forearm up to 98 degrees, the forearm takes the next 70, a wrist bends to 90.
- **Nothing jumps**, which is what the `state` is for: an elbow whose asked way runs along the arm's line has two sides to go to and goes over at `SwingPace`, a hand
  asked to roll right round turns over once at `TurnPace`, and the shoulder's helper goes on where the upper arm's roll starts anew. An elbow way that lies
  within 17 degrees of the line gives way to the arm's own.
- `got.Found` is false for a bone without length or a place that is none, as a body has while it is redrawn. The state stays as it was.
- `got.Swing` is the swing it really has, `got.Room` how far it could go: hold a drag's own value to `got.Room.Within(...)`, or it runs on past the limit.
- Looking for that room takes most of the time an arm does. Ask with `Room: false` for an arm nobody drags: it is placed the same to the bit, and the room is only
  looked for while it is swung.
- `ArmPlacer.Bend` only bends the arm to a spot and leaves the hand on the forearm as it is.
- For a palm resting down a leg in front, `ArmPlacer.Brace(arm, hang, goal, facing)` offers a lateral elbow and
  turns the fingers in the plane of the surface as the shoulders lower. It leaves an explicit swing alone.
- For an arm the game's animation has, `ElbowSolver.Follow` keeps a swing on it from frame to frame and `ElbowSolver.Swung` gives the turns, in model space.

### Choosing an arm from examples

`ArmGuide` works before a skeleton is available. It suggests a trunk, collar and elbow for a requested grip. Keep the requested wrist
and hand turn for the final `ArmPlacer` call. Read the guidance from the arm actually shown this frame.

- Use reference metres, X outward, Y up, Z forward. Reflect X with `MotionMirror.Position` and turns with `MotionMirror.Rotation`
  on the other side. Scale a wrist offset by reference length divided by measured arm length, then add the reference shoulder.
  Add the grip offset along the two unit hand axes after scaling.
- Supply decoded sheets one after another, Z varying fastest, then Y, then X. The first cell is relative to the reference shoulder.
  Each cell has fourteen floats. The first five are trunk twist, pitch, side, collar lift and forward in radians. Next come the
  elbow direction, finger direction and palm normal, three floats each. Supply the nearest valid example even for an invalid cell.
  A separate byte per cell says which sheet covers a goal. Opposing elbows lose weight in the blend.
- A joint vector starts with the same five angles, then the X and Z components of one swing vector, upper roll, elbow bend,
  forearm roll, wrist bend and wrist side, all radians. Supply crossing midpoints as consecutive vectors of twelve.
  The elevation curve has plane, maximum and comfortable elevation in degrees, ordered by plane from -180 to 180.
  Supply a `Sweep` for every obstacle the arm should avoid. A nonzero attachment byte turns that sweep about the waist with the trunk.
- Prepare the guide and buffers once. The guide copies its inputs. Keep separate `ArmGuideState` instances per owner and side.
  Reset on a new arm, or use `From` to ease from a known joint vector. Give a worker its own search state and a copy of the last shown vector.

For an arm that follows a hand from frame to frame, give each one an `ArmGuideDriver`. It keeps the states and works out what
can be done in the frame.

```csharp
readonly ArmGuideDriver arm = new(guide);           // one per arm, made once

// Once per frame, on the drawing thread
var fit = arm.Step(goal, seconds);
if (arm.Request() is { } search) queue.Enqueue(search);
if (fit.Found) Use(guide.Pose(arm.Now));

// On a worker of yours, once for each
search.Find();
```

- An easy arm is found in the frame, in about .06 ms. Where the examples strain a joint every row nearby has to be tried,
  which takes 2 ms and up to 3. Only that search is handed out, one at a time per arm. Always run what you get. The driver
  picks up the answer by itself and starts no thread of its own.
- While a search is out the hand stays on the live grip and the elbow eases toward the last answer. After a jump that the last
  elbow can't reach the arm waits where it is. A late answer is used if it is for a grip near this one, or at least nearer than the
  last. After a reversal it is dropped.
- The first step after `Reset` or `From` does the whole search in the frame, so the arm never shows up in one pose to leave it for another.
  A `Reset` with a search still out ignores its answer, and the next one is only given out once that has run.
- `Settled` says there is nothing left to do. Then a step costs next to nothing until the grip moves by half a millimetre
  or the hand turns. Keep calling it every frame.

To drive it yourself, use the parts:

```csharp
// On the worker, with prepared buffers of ArmGuide.Joints floats.
var fit = guide.Aim(goal, search, candidate, lastShown);
var detour = fit.Found && guide.Plan(lastShown, candidate, via, out _);

// Once per frame, after accepting a current, successful result.
var drawn = guide.Step(goal, history, seconds, candidate, detour ? via : ReadOnlySpan<float>.Empty, shown);
var pose = guide.Pose(shown);
```

`Natural` prefers the last sheet. `Estimate` tries a 60 degree swing. `Aim` starts with 35 degrees and searches all the way round
when necessary, keeping a good corner for up to six more searches. `Fit` compares alternatives with an optional proximity cost.
Set `allowTrunk` false for a fixed torso. A failed bound leaves the output untouched. `Score` includes grip distance and angular
error. `FoldCost` prices the extra bend when the exact requested wrist must be restored. `Refit` uses a known elbow without a table search.

`Plan` samples nine points per path. False and positive seconds means a direct crossing. `Step` first tries to recover the grip
after easing each joint, then uses the prepared path for a large change that cannot hold the grip. Movement and settling are
separate checks. `Straight` detects excess roll along an interpolated path. For a timed movement give `Travel` the three windows for
upper arm, elbow and wrist. Save its progress on reversal. `ArmSample.Between` does the same for directions without a joint vector,
with separate progress for upper direction, forearm and wrist bend. `ArmSample.To` takes the wrist relative to the shoulder.
Use `Eased` after interpolating to soften excessive wrist bend. For example, `arm.Eased(.70f, .26f)` keeps the first .70 radians
and lets the bend approach .96 radians while preserving roll. Two arms that hang down and point straight up have no short way
between them that an arm would take. `ArmSample.Through` goes by way of a third one, and `ForearmTurn` tells how far apart two are.
`AboutShoulder` turns the whole arm, `TurnHand` just the hand.

A bar can be held in many ways, each a turn of the hand about it. Make the goals, then ask the guide which is easiest:

```csharp
Span<ArmGuideWay> ways = stackalloc ArmGuideWay[24];
for (int i = 0; i < ways.Length; i++)
{
    var goal = HandRoundBar(i * MathF.Tau / ways.Length);              // yours: grip, fingers, palm in the reference frame
    ways[i] = new(goal, blocked[i] ? float.PositiveInfinity : price[i]); // what you have against it, in the units of a fit's cost
}
var best = guide.Easiest(ways, sheet, out var cost);                   // -1 if every way was left out
```

- This one uses `Estimate` and is meant for the frame. The cheapest prices come first, so with prices that differ most arms are never tried.
- Without prices pass the goals alone. That overload uses `Hold`, which is `Fit` with the trunk still and the bend of the wrist in
  its cost, and gives the joints too. It can stay close to an arm (`near`, `keep`). `refine` says how many of the best are looked at
  again properly. Zero is enough for a preview, two for a hold that is kept.
- Nothing is kept between calls. Ask once as the hand sets out, or a hold may go to and fro between two alike.

`Folded` gives the bend in degrees that `FoldCost` prices, `WristOf` the wrist of a goal, and `Collar` the collar's turn of a joint vector
on a chest with X left, for either side.

### Carrying something

These work on joint vectors in the reference frame and allocate nothing. `GoalOf` makes a goal from a wrist.

| Call | What it does | Cost |
| --- | --- | --- |
| `EaseTurn` | Turns the hand a step round what it holds if that's easier, by `Estimate`. Every so often it can look all the way round. | up to 3 estimates, and one per way round |
| `RefitTurn` | The same choice for an arm that's already there, by `Refit` with its elbow. | one refit per turn tried |
| `Land` | Brings a point of what's held onto its place, though the wrist gives less than the goal asks. | at most `rounds` refits |
| `TurnHand` | The hand turned about a point and moved, with elbow and collar as they are. | one refit |
| `AboutShoulder` | The whole arm turned about its shoulder, such as one that hangs straight on a leaning chest. | one refit |
| `ElbowBetween` | One hand, its elbow part of the way from one arm's to another's. | two refits |
| `Follow` | Joints after a goal that moves, with a top speed and a limit on how fast they pick it up. | none |

- `TurnRule.Better` is what a turn has to save before it's taken. Without it the hand goes to and fro between two turns alike.
- `Land` takes your own `IArmMiss`, a struct, so what's held and where it belongs stays with you. Read `off`: where no arm gets there
  it returns the nearest try. Pass a swing only when the elbow may move, or it can hop from one frame to the next.
- `TurnHand` returns the goal it made, for scoring another arm against it.

To take something elsewhere, keep one `ArmTransfer` per arm:

```csharp
transfer.From(joints, handNow, new InHand(offsetNow, turnNow));       // as it sets off
var way = transfer.Easiest(ways, 2, out _);                           // if it can be held in several ways there
transfer.Toward(ways[way]);                                           // once: a full search
// Every frame. The clock is yours, and running it backward goes back.
var pose = transfer.Step(goal, heldThere, progress, seconds, mirrored);
```

- The joints are interpolated, so the hand takes a way a wrist can go. What they leave out at either end is put back, so hand and
  thing arrive exactly. Where the joints would take them a long way round, both turn the short way instead. That's decided once.
- A goal that shifts a little keeps the arm chosen by `Toward`. For one that goes on moving pass `follow`, which takes a rough search per step.
- For a right arm mirror the goals and pass `mirrored`. `InHand` is in the drawn hand's frame, fingers on Z and palm on Y, and isn't mirrored.
- `Start` and `StartHeld` tell what it set off with, `HeldTurn` how far the thing turns in the hand, `Now` and `Elbow` the arm of the last step.

### Closing a jump

A goal that comes from several sources jumps when one takes over from another. `JumpEase` (numbers) and `TurnEase` (a turn) return
what they're told as long as it moves smoothly, so nothing comes late. On a jump of the value or its speed the gap is kept and dies
away, going on at the speed it had.

```csharp
var rule = new JumpRule(Change: .08f + 26 * seconds, Braking: 9, Overshoot: .045f, Shortest: .20f, Longest: .80f, Fastest: 3.2f);
wrist = ease.Step(wrist, seconds, rule);
```

- `Change` is the most the speed may change in one frame, so let it grow with the frame's length. Below it nothing is eased.
- `Reset` when the limb wasn't shown. `From` says where it is now, so whatever is told next is gone over to from there.
- Seconds have to be more than zero.

### Guiding a placed arm

`ExamplePole` takes matching examples in one frame. `Pole` takes the resulting preference in model space. Give it the turn
from the previous pole's chest frame in `hang.Chest`, and store the result rotated back into that frame.
`BetweenPoles` takes a direction from shoulder to wrist. Keep its sign across an arc with a moving end near a half turn.
`PoleSpring` lets an elbow or knee swing after the direction asked for, critically damped, about the line from root to end. It turns
along with that line, so a hand that passes the direction doesn't throw the elbow across. Keep one per limb in the chest's frame and
`Reset` it when the limb wasn't shown. `MotionMath.EaseWay` with a top speed limits a direction in radians per second instead.
Both take seconds, at most a tenth at once. `MotionMath.SoftLimit` slows a length down over its last part, for a wrist near full reach.
`MotionMath.RotationVector` gives a turn as its axis times the radians, the short way, and `FromRotationVector` the turn again.
`Collar` takes normalized height and forward reach and signed side from the outward direction. `ClearEdge` uses a plane point,
outward normal and direction into the support. Keep the returned swing in radians for the next frame.

`ClearEdge` keeps a swing that still clears, so where an elbow stays can depend on how it got there. To have it come back down
with the arm, take the swing from `EdgeSwing` instead and ease it yourself. It has the same inputs, looks at this pose only and
answers in steps of 9 degrees up to 81. Close to the shoulder its elbow folds no further than `Bend` and `Place` fold it. A zero edge direction makes a wall of the support.

A hand resting on something can end up out of reach as the body moves. `SlideIntoReach` takes the hand from its shoulder and the
unit way it may slide, and gives how far to go along it in metres. `KeepInReach` returns the wrist itself, still on its plane or
bar. Close to the end of the arm it eases over to the straight way back to the shoulder. `ease` is that last part as a share of the
reach. Neither keeps anything between frames, and any space will do as long as both inputs share it.

`ElbowSolver.Projected` takes a model-to-clip matrix, viewport size and target in pixels from its top left. The result and
`ElbowRoom` use degrees. The simple call finds a target angle. Keep a `ProjectedElbow` for a continuing drag with paced recovery.
When the arm takes less than the swing returned, call `state.Kept(degrees, side)` with what it took, so the drag goes on from there.
An unprojectable circle leaves the previous angle alone.

`ComfortableSwing` and `OutsideView` use a separate chest frame scaled to a .46 metre arm, shoulder at (.13, 0, 0), X outward.
Supply the camera axes in that frame. The hand's fingers go along its X, as on a left hand's bone, unless you pass their direction.
For a right arm reflect positions with `MotionMirror.Position` and the hand with `MotionMirror.Rotation`. The reflected turn has the
fingers on -X, so pass `fingers: MotionMirror.Position(Vector3.Transform(Vector3.UnitX, hand))` as well. Reflect the displayed arm
the same way to take it back. Keep the returned `ArmViewHistory` for the displayed arm only. Start the five-seed search
on a worker and pass elapsed seconds for the subsequent eased displacements. The display has no effect on the actual grip.
`FitAxis` takes the signed axis across the fingers, a bend pole, and the two grip offsets in metres. Its hand frame has fingers
on Z and the palm normal on Y. Use `MotionMath.FrameTurn` from the measured hand axes to apply this to another wrist basis.
`Adjust` takes wrist bend, side and twist, then upper and forearm twist in degrees. The upper twist affects that bone alone.
It works in model space. By default the fingers go along the hand bone's X and the palm faces its -Z on the left arm, Z on the right.
Pass both directions for a hand from `FitAxis` or `ArmSample`.

`ReachPalm`, `Present` and `StrikeMoves` write three parent-first branch rotations in model space. Supply `ArmBones` for rig indices.
Without it the indices 0, 1, 2 and 3 mean upper, forearm, hand and elbow helper. Skip a missing helper (-1).

- `ReachPalm` carries a hand-local contact in metres and can correct facing once. Its turn cap is radians. It reports the final miss in metres.
  Without `ArmBones` give the side, or a right arm's elbow swings inward. With `keepPlane` the swing is ignored.
  With a normal, a palm within .02 radians of its facing is left as it is. `faceLeast` changes that.
- `Presentation` uses the caller's rest-space ramps and desired angles. `Present` takes the whole-degree result and a body frame
  with X left, Y up and Z forward. Keep one history. The predicted and drawn moves both start at the input arm and end with the helper.
  Restore the input before switching between them and refresh any dependent surface after applying either set.
  The bend it stops at and the arms it leaves alone are an `ArmPresentRule`. Leave it out for the usual one, or start from `new()`.
- `Strike` learns the levers once at contact. Its body frame has X left for a right arm too, and `StrikeMoves` is told the side.
  `StrikeMoves` takes the sampled wrist, elbow and upper arm speed integrals in seconds, round in radians and recoil in metres.
  The motion clock and curves belong to the caller. Pass the target's current `normal` if it turns while the hand is on its way.

For branch blending, pass full model buffers indexed by bone and a parent-first subset in `order`. Use a separate result.
`MotionMath.BlendBranch` preserves goal-local offsets for unowned bones. Keep speed across a reversal of `Rise`.
`RiseWeights` gives the four shares for upper arm, forearm, wrist and fingers. `JointLimits.Measured` supplies the side-specific
collar and shoulder ranges for `ClampLocal`. Pass extra room and the fold limit for `ArmRange` in degrees. The rotation-vector
clamp keeps fixed axes locked. `KneeDirection` takes three model-space offsets and preserves the proposed shin length.

### Letting the collarbone follow the hand

Start with the collar and shoulder as drawn in this frame. Keep the last turn per arm, starting at `Quaternion.Identity`.

```csharp
var rule = new CollarRule(bodyUp, share, DropShare: .2f, TurnMost: 10, RiseFrom: 60, RiseMost: 40);
var blend = 1 - MathF.Exp(-Math.Clamp(seconds, 0, .1f) * speed);
var delta = ArmPlacer.Follow(hang, pivot, goal, rule, previous, blend);
var moved = ArmPlacer.Turn(hang, pivot, delta);
```

`pivot` is the collarbone's position and `goal` the place the hand is reaching for, both in model space. Here the collar follows a fifth of
the drop in model Y before taking its share of the turn, up to 10 degrees. From 60 degrees above hanging down it rises another degree for
every three the arm rises, up to 40 more. This rise follows the body's own up direction. A share of zero leaves the collar alone.

For a strike behind the shoulder, pass the rule through `ArmPlacer.ForStrike(arm, hang, goal.Point, rule)` before `Follow`.
It measures back along the animated chest and gradually allows up to twice the share and turn. Use
`ArmPlacer.StrikePole(arm, moved, goal, elbow)` for the elbow after moving the shoulder. It follows the bend learned
from the clips as the target moves behind the body. A forward reach or an explicit swing keeps its original elbow.

Use `moved.Shoulder` when choosing the elbow's direction and pass `moved` to `Solve`. An animated elbow goes to
`pivot + Vector3.Transform(elbow - pivot, delta)`. Apply the same turn to the collar before writing the arm. Keep `delta` only for
the pose shown. For a turn already chosen, use `Turn` alone.

### Placing a palm or knuckle

Measure from the wrist to the point on the hand as drawn, including scale. For a palm centre use a point six tenths of the way
to the middle knuckle. Express that offset in the hand's axes before turning it toward the goal.

```csharp
ArmPlaceHistory history = default;   // once per arm

var offset = Vector3.Transform(contact - wrist, Quaternion.Inverse(hand));
var goal = new PalmGoal(point, wantedHand, offset, elbowWay, swing);
var got = ArmPlacer.Trial(arm, hang, goal, history, seconds, out var next);
if (got.Pose.Found)
    history = next;                  // only for the pose shown
```

`point` and the unit turn `wantedHand` are in model space. Use `ArmPlacer.Wrist(goal)` if choosing the elbow's way from the
requested wrist position.

When the hand turns as asked, the first arm stands, even out of reach. Otherwise the solver tries moving the wrist by the
whole change in the offset, halving a step that made things worse. It chooses the closest of at most four tries
with `default` history, then paces just that wrist from the last arm shown. This keeps the previous correction out of the next search.
When both ends of the wrist's roll fall short, a palm keeps its side unless the other stop saves over 1 mm of
miss or gives over 5 degrees more turn without losing contact. The wrist goes round at its usual pace.
`Actual` is the point reached, `Miss` its distance from the goal in metres and `TurnMiss` the remaining turn in degrees.
`AskedDistance` stays the distance from the shoulder to the first wrist request. Use `Take` for starting a reach and
`Pose.Strain` for keeping it.

For a separate shoulder check, `ArmPlacer.ShoulderOver(rest, local, limit, room)` gives the largest excess in degrees
across twist and both swings. Pass the upper arm's rest and final turns relative to the collar, the measured `JointLimit`
and the extra degrees allowed on each side.

### Checking a placed arm against bodies

Prepare each body once from the rig and, if available, its measured `BodyShape`. Keep that thickness through the reach.
The links are tapered capsules. They estimate overlap with the body even when their thickness comes from measurements.

```csharp
var self = ObstacleBody.Prepare(rig, shape);
var other = ObstacleBody.Prepare(otherRig);
var buffer = new BodyLink[self.Capacity + other.Capacity];

// Each frame, before moving this arm
var count = self.Pose(1, model, Matrix4x4.Identity, buffer);
count += other.Pose(2, otherModel, otherToSelf, buffer.AsSpan(count));
var links = buffer.AsSpan(0, count);
var depth = ArmPlacer.Penetration(links, 1, BodySide.Left, drawnHand, placed.Arm);
```

Supply drawn model matrices in each rig's order. Their positions already include the parent's scale on the child's offset.
Here `otherToSelf` takes the other actor's model space into this arm's, including the two root transforms. Radii grow by
the largest stretch. Missing bones leave gaps in the estimate. Use only the links written this frame.

`drawnHand` is the hand's model turn before placement. Keep its arm in the list so each moving link has its original
thickness and depth against each obstacle. The result is the greatest depth in metres beyond both that original depth
and the allowed press. By default the upper arm gets 10 mm, the forearm 6 mm and the palm 7 mm. Set `allowance` to
give them all the same room.

Use `otherPending: true` while the opposite arm of the same actor awaits placement. Pose the links again with the first
arm in place for the second. For intended contact pass `held: (link.Part, point, radius)`. Within that radius the hand
and forearm may touch any link of `link.Part.Actor`, since several capsules can overlap at the same spot. Outside the
ball every link still counts. The upper arm and contact with other actors get no exemption.
For a point kept outside a series of capsules, `ArmPlacer.Outside` pushes it out of each in the order given.

### Taking the elbow round a body

```csharp
var got = ArmPlacer.Place(arm, hang, goal, history, seconds, out var next,
    links, actor, drawnHand, collar: (pivot, 10));
```

Give `Place` the hang after any collar follow, the same links as for `Penetration` and the same optional
`otherPending`, `held` and `allowance`. A nonzero swing belongs to the user.

Up to 10 mm of extra depth counts as touching. This is measured after the allowed press and the overlap in the
drawn pose. `Depth` still reports that extra depth. `Place` eases a new correction in from 10 to 13 mm.
Once the arm is clear it keeps a useful correction through a sway, even if a fresh search would fail. The
correction must still keep the hand in place, respect the joint limits and leave at most 10 mm of extra depth.
It unwinds when the ordinary arm would be at most 5 mm in. `Prefer` accepts a way up to 10 mm in and gives
the current way another 1 mm.

When the ordinary arm crosses a body, `Place` tries to keep the last repair. It then tries both ways from the unswung arm, up to 90 degrees,
checking every five degrees and narrowing the first clear stretch. The search and the paced step both allow
up to 1 mm more depth than the ordinary arm on the way out. The price includes both how far the elbow
goes round and how far it travels from last frame. If neither way pays, the optional `collar` lets the shoulder
follow the game's fit by up to the given number of extra degrees. If no repair works or can be kept, the arm returns to the
ordinary pose. Once there, it skips the failed search until the request, hang or capsules change. While they only drift, as with
breathing, and the arm stays within 2 mm as deep, it searches again every 0.1 seconds.

Apply `got.CollarDelta` about `pivot` after the original follow and before writing `got.Pose`. Keep `next`
only for the pose shown. A new arm goes straight to its placement. The extra collar turn then moves at 30 degrees
a second both ways. Even if the links or collar option go away, apply the remaining turn until it reaches identity.
With the option omitted the last pivot still applies.

For small movements `Place` paces the automatic swing at 120 degrees a second. It tries slowing the elbow first
to keep the hand on its spot. Larger moves of the requested wrist give the arm proportionally more room, and so
does a shoulder on its way somewhere: a body that crouches to a spot brings the hand there with it.
Even with the wrist still, the hand can follow a requested turn of up to 900 degrees a second.
A faster change counts as a grip switch. The arm keeps aiming for the requested hand turn and paces the wrist's roll and bend.
The shortest turn between the two hands can run into the wrist's roll limit.
`got.Depth` measures the pose returned, so it can still be positive on the way out. `AskedDistance` stays
that of the first wrist request before repair.

For two ways round, start with the one you'd normally pick and keep its identity as the target moves.
Judge both from `default` history so the way the hand turned last frame cannot favour one over the other.
Use `Place` for both trials when checking clearance. Only the winner uses the history of the last arm shown.

```csharp
var current = ArmPlacer.Trial(arm, hang, kept, default, 0, out _);
var other = ArmPlacer.Trial(arm, hang, alternative, default, 0, out _);
if (ArmPlacer.Prefer(current, other))
    kept = alternative;
var shown = ArmPlacer.Trial(arm, hang, kept, history, seconds, out var next);
if (shown.Pose.Found)
    history = next;
```

`Prefer` compares the palm miss, turn and strain before pacing. It leaves out the distance the requested wrist
lies beyond each arm's reach, so a small difference in collar turn can't flip a stretched hand.
The measures on `shown` describe this frame, including the full miss.
A clear hold within `Keep` stays while it reaches the point and turn. Otherwise a clear alternative can win on
palm miss, then hand turn left, then clearance and strain. Changing sides takes a gain of more than 1 mm,
5 degrees or .05 of a joint's range. A smaller gain needs help from a later measure. Lower strain alone
can't win at the expense of the turn.

The hand can roll 168 degrees about the forearm either way, so neither end reaches a turn within 12 degrees of
half round. There the hand takes the end whose roll the shoulder could take over with the elbow swung round,
unless the other is more than 12 degrees nearer. Once held, an end gives way only to one 5 degrees nearer
than that. The easier end can therefore leave a larger `TurnMiss` than the other would. `Prefer` leaves out that
difference, and its margin on palm miss includes the distance between the two spots.

### Choosing a palm around an axis

`PalmRest.From(side, wrist, middle, index, little)` takes the wrist and three knuckle positions
in model metres. The centre lies 60% of the way to the middle knuckle. Use `knuckle: true` to
put that knuckle on the target instead. `Along` keeps the full wrist-to-knuckle vector.
For a single contact use `ArmPlacer.Palm(start, rest.Centre, rest.Normal, rest.Along, point,
facing, fingers, swingDegrees)`. Swing is positive outward. Choose the elbow from the resulting
wrist as above. `FingersAcrossPalm` eases toward the reach when the desired fingers point nearly
along the facing.

For a round grip, give `GripFrame` the rest axis, its up direction and the current unit axis
in the same model frame. It carries the grip across vertical. `Outward` measures from the axis
to the palm against the facing. `Along` measures back along the fingers. Both are in metres.

```csharp
var (x, y) = ArmPlacer.GripFrame(restAxis, up, axis);
var arc = new GripArc(at, axis, x, y, outward, along, tiltDegrees);
var input = new GripPlacement(bones, start, collar, rest, pivot, rule, links, actor, drawnHand)
{
    Undo = undo, Scratch = scratch, Held = (heldPart, contactRadius),
    Preferred = elbowWay, CollarDegrees = extraDegrees, SwingDegrees = swingDegrees
};
var contact = ArmPlacer.Grip(arc, start.Shoulder, side, GripSide.Over, thumb, seconds,
    ref grip, input, search);
var placed = ArmPlacer.PlaceGrip(input, contact, history, seconds, out var next, out var follow);
```

- Prepare a `GripSearch` with room for all links outside the frame loop. Keep it with one
  `GripTurnHistory` per hand and grip. Reset both on a change of skeleton, owner or a jump.
  Preview with a copy of the history and its own search or no search. The cache compares with
  the last full search so a drift of 5 mm or 2 degrees eventually asks again.
- `GripSide.Free` follows the reach. Thumb +1 goes along the axis, −1 against it and 0 lets a
  sustained lean choose. For `Over` or `Under` with a placement, supply a fixed thumb sign.
  For a free sliding grip, set `GripArc.Sliding` to favour the shoulder side with the palm and
  keep the chosen thumb through each reversal. Use fresh history for a new hold.
  Omitting the placement gives the starting turn of at most 45 degrees from the side.
  The contact returned is the eased point and directions as drawn. Its `Radial` can guide
  a measured grasp. `grip.Turn` is the chosen turn before easing, in radians.
  `grip.Settled` is the contact it is on its way to. Ask with that one for what takes longer to find
  than the easing lasts, and show the eased one.
- Each trial follows the collar and finds its own wrist and elbow from the same starting arm.
  `Undo` takes the drawn contact back to the pose. If it moves another body's links, give
  `Scratch` a disjoint span as long as `links`. Every trial starts from the original links.
  Optional `Support` lifts the palm off another point before undoing the drawn change.
- Only call `PlaceGrip` with the arm history for the contact to show. It takes the previous
  follow turn and blend if the collar is eased. On success apply `follow` around the pivot,
  then `placed.CollarDelta` and the arm. Keep `next` and `follow` for the next frame.
- For a fixed starting direction, `GripTurn` takes signed radians and an `IPalmTrials` value.
  It tests the requested turn and incumbent, then eight intervals toward the side and four
  refinements. A fit allows 1 mm miss, 5 degrees of turn error, 10 mm penetration and strain
  up to 1 under Take or Keep. If none fits it uses `Prefer`. The return value includes easing.

## Showing an arm of your own

For a live `ArmPose`, keep one `ArmDriver` per arm. For a hand round a tube or fingers in an opening,
[`ArmGrasp` has its own driver](#showing-a-grasp). These types live in `Ape`. Both recipes write straight into the model.

Start each frame with the current animation in `model`, one `Matrix4x4` per bone in the `ArmRig`'s order.
Read the frame before writing the arm. Here `solved` is the current `ArmSolver.Pose`, or the result of
`rig.Build(frame, told, out _)` for [an arm told to another machine](arm.md#an-arm-told-to-another-machine).

```csharp
// Once per arm
var driver = new ArmDriver(rig);
float previous = 0;

// From the click through the last frame of the release
var frame = rig.Read(model, modelToWorld);
var target = rig.SwingElbow(frame, solved, degrees, previous, 1.2f, out previous);
var drive = new ArmDrive(seconds, Back: releasing, Halt: waiting, Changed: switched, Quick: clicked);
var progress = driver.Write(drive, frame, target, model, modelToWorld, clearance, own);
float weight = driver.Weight;
```

- Give the first goal as soon as the hold is found. Reset `previous` for a new hold. With no elbow handle
  pass `solved` directly. [SwingElbow](arm.md#swinging-the-elbow) takes degrees positive outward.
- `Weight` runs from 0 to 1 by the way's own clock. `Phase` goes from `Home` through `Out` to `There`,
  then `Back` to `Home`. During `Over`, a change from the last arm drawn, weight stays at 1.
  Keep the driver when a new hold takes over. Read its weight into the new hold, including halfway home.
  To resume the same hold just clear `Back`. The hand slows before reversing.
- While looking for another arm set `Halt` each frame with the current target or `default`. The hand brakes
  and waits. `Stands` tells when the way has stopped and, on a change, the fingers have finished coming over.
  Clear `Halt` to resume or give the next goal. A moving target can still move a hand at a stand.
- Pass the bodies the arm can meet as an `IBodyClearance` in the common space of `modelToWorld`.
  `own` lists the parts of this arm to leave out. Without a clearance the way still goes round the trunk by the front.
  For a hand going round a tube, pass `tube: tube` and include the tube's parts in the exclusions.
- Set `Changed` once when switching to another arm. Leave it false while the same hold moves. Where
  [`ArmFlow.Straight`](arm.md#the-last-step) allows it the hand goes straight over. Otherwise it slows to a
  stand and takes an [`ArmWay`](arm.md#the-way-there) from the last arm drawn. Keep giving it the new target.
  Set `Quick` with `Changed` to hurry a change someone clicked for.
- For a fast stroke give `Pushed` the acceleration you asked for in m/s². For a straight stroke use
  `MathF.Abs(speed - lastSpeed) / seconds` with signed speeds in m/s. Start from zero speed. Leave out
  the body's own motion and the jump between holds. Without this allowance the flow can hold back each reversal.
- To let go, clear `Halt` and give `default` for the target until `ArmProgress.Home`. A hand going over to
  another arm stops and goes back from there. To keep moving the held end during release, set `Back` and
  give the updated arm each frame. This finishes any change over to that arm first. Once on the way back,
  the arm reaches home within 1.7 s on valid frames even when the animation keeps moving.

The `ArmDrive` overload limits the pace along the way by the distance the elbow, wrist and fingertips travel,
including on a quick change. The call with `seconds` alone and `ArmGrasp.Show` keep their own pacing.

`Write` and `Show` return the same `ArmProgress`.

| Progress | What the caller does |
| --- | --- |
| `Moving` | Use the model as returned. Keep calling each frame. While looking for a way the driver keeps the last arm drawn, or leaves the animation alone on a first reach. |
| `There` | The arm has reached the hold. Keep supplying it each frame so the hand follows it. |
| `Home` | The animation is untouched. After release you can stop calling. |

`ArmWay.Write` blends the fingers and helper bones with the animation. `driver.Shown` is the arm before that
blend. Writing it again would undo the blend. Skip any separate way or flow for an arm the driver writes.
If the frame is unreadable, keep calling with the full model. The driver keeps the last arm for up to
.25 s, then tries to read the animation for the way home. If that too fails it stops writing.

## Showing a grasp

Keep one [`ArmGrasp`](arm.md#round-a-shaft-into-an-opening) per hand. While you want the hold, ask once
per frame and call `Show` whatever the answer. Give both calls the same frame and bodies.

```csharp
// Once per hand
var grasp = new ArmGrasp(rig) { Regrip = true };

// Each frame, with the tube filled from this frame's bones
var frame = rig.Read(model, modelToWorld);
if (wantHold)
    grasp.Tube(frame, tube, share, thumbToTip, clearance, own, tubeParts, seconds);
else if (lettingGo)
    grasp.Release();
var progress = grasp.Show(frame, model, modelToWorld, seconds, clearance);
```

Set `lettingGo` once when `wantHold` changes to false. Keep calling `Show` with the live animation and bodies
until `ArmProgress.Home`. Keep filling the same tube on the way back too.
`tubeParts` lists the parts the tube stands for in the body queries. Leave it empty
if the tube is separate. The way checks both the palm against the tube and the arm and fingers against
the bodies. The hand can leave the tube during a change and a clear way isn't always possible.

Use `TubeToward` for a preferred side or `Finger` for an opening in place of `Tube`. The grasp works out
`pushed` from the movement along the tube or the change in depth. `Show` does the only write.

| `grasp.State` | What happens when you call `Show` |
| --- | --- |
| `None` | Release or an empty tube sends the arm home. An unreadable frame gets the short wait described above. |
| `Searching` | A first search leaves the animation alone. After `Lost` the hand stays where drawn. After changing thumb or fingers the return continues. |
| `Held` | A first reach starts from the current animation. A retake or replacement goes over from the arm last drawn. The grip can be `Held` while the arm is still `Moving`. |
| `Lost` | The last arm drawn stays still, fingers and helpers included. Keep asking so the grasp can recover or search again. |
| `Refused` | The arm goes home while the grasp retries. Once home, the next hold starts from that frame's animation. |

`grasp.Pose` stays available through a loss. Only call `grasp.Tell()` while held. It describes the solved
grasp so each screen can ease the change itself.

With `Regrip` enabled, more than 30 mm of arm depth beyond the allowed press starts another search.
The old grip keeps following the stroke and the state stays `Held`. A replacement must work at the place
still held and both ends of the recent stroke, with at least 3 mm to spare under that limit. It keeps
the stroke range. If the joints run out of reach, the hand tries the previous grip before reporting `Lost`.
`Show` eases over either way. If none works, the arm keeps its grip and can try again after a second.
By default a held arm only adjusts its choices locally.

## Finding the way on another thread

By default `Write` and `Show` spread the search over frames, with about 250 body queries per call.
This is separate from the grasp's search for a hold. To supply the way yourself, use `new ArmDrive(seconds, Queries: 0)`
or pass `queries: 0` to the call with `seconds` or to `Show`. Use the same driver throughout (`grasp.Driver` for a grasp).

1. Keep a copy of the animation from **before** the write. Afterwards get `var request = driver.Request(out var start, out var end)`.
   Zero means there's nothing to find. Start one search per new request number.
2. Give the worker its own `ArmWay` made with the same rig. Pass the copy, root transform, both poses and a
   frozen view of the bodies, exclusions and tube. If `start.Reaches`, write `start` into the copy and read
   the frame again. Otherwise use the animation as it is.
3. Call `way.Find` with that frame, the copy and `end` until it returns true. For a grasp or a driver given
   a tube, use `way.FindGrasp` with the same exclusions, including the tube's parts, and the tube or `null`
   for an opening. Even on the way home the search runs from the animation to `end`.
4. On the drawing thread call `driver.Take(request, ref way)`. On success `way` is now a spare ready for
   another search. A late answer can be refused. Call `way.Release()` before reusing a refused way.

A worker that finds the hold itself can bring a way with the goal, before a request. Send it a snapshot of
`driver.Goal` for `ArmFlow.Straight`, `driver.Shown` for the start and `driver.Stands`. For a straight change
give the new goal directly. For a change that needs a way, halt first if still moving. Search from the animation
for a first hold, or from the arm drawn at a stand for a change. Check the answer still belongs to this hold
and start pose. On the drawing thread call `driver.Start(ref way, over: changing, quick: clicked)`. On success
write the new goal with `Changed` and `Halt` both false. For an outstanding numbered request use `Take` instead.

For told arms with no measured bodies, share a number of searches between hands. Reset `slots` once a frame.
An arm already on a way can keep going even after the slots run out.

```csharp
var drive = new ArmDrive(seconds, Changed: switched, Queries: slots > 0 ? 2500 : null);
driver.Write(drive, frame, target, model, modelToWorld);
if (driver.Searched) slots--;
```

With 2,500 questions a skin way finishes in one call. With `null` a new search waits for a slot. With zero
the driver expects a worker and can find a way home itself if the worker is late.

### A palm's own axes

A saved spot in a hand, a grip's centre or a fingertip is kept in a `PalmFrame`, so that it fits a hand
of any size and either side. The wrist is the origin, the unit is the distance to the middle knuckle. X runs along the
fingers, Y out of the palm and Z toward the index side on both hands. One hand's axes are therefore a
reflection of the other's, so don't make a quaternion of all three.

`From` measures a hand as it is posed. `Facing` and `Across` are a hand as it should be: by its fingers and
palm, or laid across an axis that comes out on the index side. `Reaching` moves such a hand until a point of it lies on
a target, and its `Wrist` is the goal to give an arm. Joints or directions that give no palm return a default
frame, with a length of zero. Nothing is kept between calls.
`FingerMeasure.Tip` gives a fingertip in the same axes from the measured finger and its links' directions.

```csharp
var held = PalmFrame.Across(side, axis, palm, slantDegrees: 12, length);
var wrist = ArmPlacer.Within(shoulder, held.Reaching(gripInHand, gripAt).Wrist, .97f * armLength);
```

`ArmPlacer.Within` brings a wrist that is too far away back along its line from the shoulder. Use it when the
hand is to stop short of a straight arm; `Place` has a limit of its own.

## Setting finger joints

Every way to set joints gives branch turns to replay parent first, as `ReachMove`s, and borrows its spans. The
start is the pose as it stands, so the wrist can have been moved already. All arrays are indexed by bone. A
buffer of 15 holds a whole hand, one too short is left untouched with a count of zero. Nothing is kept or allocated.

| Call | The shape is given as |
| --- | --- |
| `Apply` | a model direction per joint, and the way across the knuckles for its roll |
| `ApplyPads` | a model direction per joint, and the way its pad faces for its roll |
| `ApplyTurns` | turns from rest, counted from the wrist and in the body's rest axes |
| `ApplyLocal` | absolute local rotations, as `Fit` and `Targets` return them |
| `AimAt` | model points for one finger: the next joint of each toward its point, the tip toward the last |

A zero direction or a default quaternion leaves a joint out. It then goes along with the joint before.
`Loosen` opens a shape of directions before `Apply`. It leaves each finger joint a share of its bend, so
the fingers straighten together, and leaves the thumb alone.

```csharp
HandShapes.Loosen(hand, directions, palm.X, share: .6f);
int count = HandShapes.Apply(hand, model, directions, across, moves);
foreach (var move in moves[..count]) TurnBranch(move.Bone, move.Rotation);
```

`Between` blends two shapes of 84 numbers, fourteen links with a direction and the direction across it. It goes joint by joint, so
a finger open in one and closed in the other curls. Blended number by number it would pass through nothing. The thumb has its own
share. `JointTurns` and `FromJointTurns` are the two halves of that. `HandShapeEase` closes a jump of such a shape, and returns null
when there's nothing to close.

A thumb posed by hand has figures of its own. `ThumbLevel` lays it level with the palm, `ThumbTurn` is its first joint
spread, lifted and twisted in degrees. `ThumbHinges` gives the two hinges it closes by, for `Curl` and
`CurlMoves`: the first from the thumb's line and the palm, the second as the caller's own X and Y against them.
`HingeOnto` is the first hinge for a thumb that has to come onto a straight shaft by the shortest way.

## Posing fingers against a surface

Prepare `HandRig.For` once per skeleton and side. For a live hand, keep a flat table of grip rows
and their increasing widths. `HandShapes.Sample` takes the width in the table's units even when
`logarithmic` is true. It interpolates each column and clamps to the end rows. The caller supplies
the hand dimensions, the width range for each shape and any blend between shapes.

`HandShapes.Apply` takes the starting model pose and the desired directions and across vectors in
model axes, all indexed by bone. It aims each joint, then matches its roll about that direction.
Use zero directions to leave joints out. Replay the returned `ReachMove`s parent first. A buffer
of 15 holds a whole hand. These calls borrow the spans and keep no state.

For contact, give `HandShapes.Curl` the two hinges of one digit, base first. Each
`FingerConstraint` gives the bone index, starting model axis, turn limits in radians and radians
per unit of curl. `FingerSample.FromModel` takes a measured point into the carrying bone's local
frame. Its pad radius is in drawn metres. The search carries the second hinge with the first and applies the model-to-drawn
matrix once. It returns a curl, leaving the pose untouched. Use `CurlMoves` with that eased curl
to get the two branch turns in order.

```csharp
// Reuse the index for all fingers on this patch. Scratch holds two ints per point.
var skin = new HandPatch(points, normals, signedWithin: .04f, scratch);
float curl = HandShapes.Curl(samples, model, hinges, drawn, skin,
    low: -.35f, high: 1, samplesAcross: 12, refinements: 6, previous, seconds);
```

- Keep the last shown curl per finger. For a search every other frame, keep `CurlTarget` separately
  and call `EaseCurl` once per frame. It opens at 22/s and closes at 10/s. Time is in seconds.
  Start a new hold from zero. A nonfinite previous curl takes the target immediately.
  For a settled grip on the same patch, pass the previous target as `resting`. A target within 2 mm of contact
  stays put. A finger further out moves when the new target gets measurably closer. Leave `resting` unset for a
  new grip or a new surface. If every opening still presses into the skin, the search keeps the current
  curl unless another relieves more than 2 mm of pressure. A clear opening still takes precedence.
- The search steps outward from the sample nearest zero, opening when already inside. Below zero
  the second hinge takes a quarter of its share. For a finger without skin samples, `Samples` can
  estimate the last link and tip with `missing: .8f, extension: .9f, midpoints: false`.
- For a straight cylinder use an `AxialSurface` with a unit axis, zero slope and the desired axial
  limits in metres. Infinities leave an end open. A taper takes minimum and maximum changes from
  the radius at the origin, with an optional `MinimumRadius`. No caps are added.
  For six samples use a .0075 m pad, `missing: .6f, extension: .8f, midpoints: true` and
  `straightMissing: true`. Sign the common axis with `CurlAxis`, give the hinges .45 and .55
  shares, then use `samplesAcross: 0, refinements: 7` and `linearRate: 16`. This checks the
  two ends before bisecting and uses full hinge shares in both directions. Pass `openingShare: 1`
  to `CurlMoves` for this search.

`Ape.HandSeat.Gap` is `HandPatch.Gap` for a single point and goes through the whole patch for it. Prepare a
`HandPatch` with scratch space to ask more often, as for the fingers of a hand. The nearest five
oriented points give a signed gap within the chosen distance and an unsigned distance farther
away. `Principal` takes the points and their outward normals and finds the facing, tangent of
greatest curvature and roundness on the chosen side of a fold.

`Ring` measures a section's centre and radius with a squared falloff along its axis. For a bent
line supply the signed distances along the original line. `Band` measures one side at a time.
Pass the eligible points on each side separately, a unit axis and a float of scratch per point.
For the lower fifth use `quantile: .2f` and average the two results only when both succeeded.
`CorrectWidth` updates a multiplier from the measured and requested widths in metres. Keep the
returned multiplier until the next measurement.

## Fitting a static hand

Run `HandShapes.Fit` on a worker with a hand prepared by `HandRig.For` and the measured rest pose
in model space. It keeps no history. Supply one goal per finger you want to pose. Positions,
skin radii and distances are in model metres. Normal points in the direction of pressure. The
thumb rolls its pad toward it, carrying the roll to the next joint without adding twist.

```csharp
FingerGoal[] goals = [
    new(HandFinger.Index, point, press, along, default, 0, 1) { Pad = 1, Radius = .006f },
    new(HandFinger.Thumb, opposite, -press, along, default, 0, 1) { Radius = .007f }
];
var fit = HandShapes.Fit(hand, rest, goals, limits, solids, planes, local);
```

- `Pad` is the fraction along the last link. The defaults are .72 for a finger and .62 for the
  thumb. Use 1 for a tip. Weight runs from the supplied bend and spread at 0 to full reach at 1.
  The full reach is found first and then blended. A partial weight that would end up in a solid takes the nearest clear share.
  Supply the three angles from straight and the spread toward the index side in radians.
- Give a constrained joint one `FingerConstraint` with its rest axis in model space and limits
  in radians relative to rest. Static hinges turn independently, so the curl share is unused.
  A `Sweep` excludes a tapered segment or sphere. A plane excludes its negative half-space.
  The search prefers less penetration, then a closer reach. It checks each digit independently.
- `local` receives absolute rotations at the fitted skeleton indices. Missing fingers are
  skipped. Failure leaves the buffer alone. A reachable pose can still miss a goal or intersect
  a surface. Check `Miss` and `Depth` for the worst residuals. `Point` averages the fitted pad
  centres. The first fitted goal supplies the pressure normal and tangent, made perpendicular.

For searches over many possible contact points, measure each finger once with `FingerMeasure.From`.
Use the wrist as origin and the distance to the middle knuckle as one palm length. X runs to
that knuckle, Y out of the palm and Z toward the index side on either hand. Pass a null last
joint for a short chain. The estimated middle and end lengths are .50 and .30 of the first
link. A thumb has two links, with the second estimated at .30 of the first.

- `HandShapes.Reach` returns the bend and a cost in palm lengths including a preference for
  bending the joints together. `FingerBend` uses degrees from straight for each link. Pass that
  bend directly to `At` and `Clearance`. Use `Fold` once when reading the final angles to draw
  a short chain. Its middle joint takes 42% of the difference from the last angle.
- `ThumbTo` returns the directions, roll axes and remaining miss in palm lengths. Use `Roll`
  for known directions. `Oppose` searches for a common centre with room between two rigid
  pads. Supply pad lengths as fractions of the first links, depths and radius in palm lengths,
  and preferred angles in degrees. `Separate` fits the spacing between adjacent fingers.
- `Wrap` closes the links in order against an `IPointGap`. Give the transform from palm lengths
  to drawn metres, the three skin radii in metres and the range of each joint relative to the
  preceding link in degrees. The returned bend again measures each link from straight.

### Finding a hold

These search for where a hand holds a thing. Everything is in palm axes and palm lengths, so one description of a
thing serves every hand. They take milliseconds and keep nothing: ask once per hand and thing, on a worker, and keep the answer.
Pass the hand as five `FingerMeasure`s from thumb to little finger. What a thing is like (its size, which fingers, what looks easy)
stays with the caller.

| Call | Holds |
| --- | --- |
| `Meet` | pads put round a common centre. It tries every centre and turn you give and takes the easiest |
| `Rim` | a round thing from above, fingertips and thumb just under its rim |
| `OnSphere`, `ThumbOnSphere` | a ball of known centre and radius, one finger at a time |
| `Lay` | a bar of any profile under a finger, its middle and pad touching |
| `ThumbAround` | the same bar, by the thumb |
| `Hook` | an edge, one finger bent round it |
| `Beside`, `Lift`, `ThumbAlong`, `ThumbThrough` | a finger straight beside a flat side, a finger opened until it is clear, a thumb anywhere along a line, a thumb over two points |

- A `PadGoal` is an offset from the centre in the thing's axes with its weight. Give the thumb's goal apart, with the
  direction it presses. `HoldTaste` decides between centres that are all in reach. A part left at zero has no say.
- For a ball in some fingertips and the thumb, put the goals on its surface (radius plus the finger's skin) and let `Meet` find the
  centre. For one lying against the palm the centre is known: ask `OnSphere` for the fingers that hold it and `ThumbOnSphere`.
- A hold is found even where the thing is too big. Look at the thumb's `Miss`.
- `ProfileSurface` is a bar that gets thicker and thinner, `RoundedBar` a box with round edges. Both also do for `Wrap`.
- For `ThumbAround`, `Beside`, `Close` and `LayThumb`, give finite angle ranges and a positive step large enough to advance
  a `float` across the whole range. Each range can request up to 65,536 trials. For `ThumbAround` each angle counts as
  `ThumbRound.Count` trials. An invalid range returns the default bend or reach, `false` from `Close` or `null` from `LayThumb`.

```csharp
Span<FingerBend> bends = stackalloc FingerBend[3];
var held = HandShapes.Meet(hand, [new(HandFinger.Index, one, 3), new(HandFinger.Middle, two, 3), new(HandFinger.Ring, three, 3)],
    thumb: new(HandFinger.Thumb, across, 4), press: -Vector3.Normalize(across), centres, turns: [], new() { Stretch = new(.84f, .12f) }, bends);
if (held.Found) Keep(centres[held.Centre], bends, held.Thumb);
```

### A surface seen from one side

Points read from one look have holes where something was in front. `SeenPoints` takes such points and the unit way each faces in
palm axes, lengths in palm lengths. `reach` is how near the closest point has to be to say anything about a place, `beside` how far
to its side the place still counts as seen. It borrows the spans.

- `HandShapes.Close` closes one finger against it link by link. `FingerClosing` has the range and step of each link in degrees past
  the link before. Where nothing's known a finger feels its way on only for the first `Feel` degrees, and the outer links then stay
  `Unseen` past the link before. Where the surface is known and just not met they stay at `Free`. False means there was nothing
  to close on, so keep your own loose finger.
- `HandShapes.LayThumb` lowers a thumb held out flat and returns the last rise in degrees that didn't touch. Pass the two link
  directions in the palm's plane.
- `FlatHand.On` works out how an open hand lies on its lowest places: the wrist's height in palm lengths, the dip of the fingers and
  the roll to the little finger in radians. Work it out once per hand and keep it. `At` then gives the wrist, fingers and palm for a
  point and outward normal, in the left hand's axes. For a right hand mirror the inputs and the results.

These searches try many poses. Run them when the hand gets a new place. They keep nothing between calls.

## A limb left limp

`LimpLimb` swings one joint's branch as a weight on a rod. Keep a `LimpState` a joint and go parents first, each from where the one
before has left it.

```csharp
var rule = new LimpRule(Stiffness: 0, Damping: 2, Push: new(0, -9.8f, 0));
var end = LimpLimb.Hang(ref state, pivot, posedEnd, goal: default, rule, seconds, bodies, floor);
if (LimpLimb.Within(posedEnd - pivot, end - pivot, most, out var turn))
    state.Stop(pivot + Vector3.Transform(posedEnd - pivot, turn), seconds, hit: .2f, keep: .5f);
// Turn the branch by `turn` about the pivot. `most` is in radians.
```

- With a `Stiffness` it is drawn to `goal`, for a limb that only gives a little or a back that slumps. `WithGoal` slows it against
  the goal's own motion, so it doesn't trail somebody walking along steadily.
- `Ride` is for short parts, a hand or a head. It works in the body's axes, where only the pivot speeding up or slowing swings it.
  In the world a rod that short is flung round.
- When a joint limit or hinge of your own moves the end further, tell the state with `Stop`. Otherwise it keeps pushing against it.
- Obstacles are `Sweep` capsules, passed out of straight away from their middle. The floor is a height, Y up.
- A pivot moved more than a metre in a frame, or an end that is no number, starts it again as posed. It never flies after a teleport.
  With `WithGoal` it starts again when the goal is far off instead.
- Steps are short but not exact, so the swing differs a little between frame rates. Loose, fast settings magnify the smallest
  difference: two runs that start a hair apart soon swing differently.

## A whole pose on another body

A pose kept as each bone's turn from rest against its parent's fits any body with the same joints. `RestPose` walks it over the
model buffers. It takes the parents, model-space rest turns, the pose as animated and a separate buffer for the result.

```csharp
var body = new RestPose(parents, rest, start, posed);
for (int bone = 0; bone < count; bone++)
{
    if (!body.Hangs(bone)) { body.Leave(bone); continue; }
    body.Put(bone, Quaternion.Slerp(body.Change(bone), pose[bone], weight));
}
```

Every bone keeps its distance from its parent and its scale. `Change` gives the turn as animated, so the same call records a pose.
Go parents first and put or leave every bone, children read it. The hips take a place of their own in the longer `Put`. Its turn
is from rest in model space, as are `Turned` and `StartTurned`. `Put` leaves a bone as animated and says so when a turn is no number.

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
- For a surface you hold yourself, `SkinMath.Blend` carries one of its points from rest to the pose. Leave out the bones that can't
  be read and the others take their share. `NearestFacing` finds the point nearest a place that faces the same way, so a thigh
  isn't mistaken for the one beside it. `Any` is the nearest whichever way it faces, for when none does.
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
  letting go rarely turns a hand that lay still (about 1 in 100 by over 20 degrees), but for a finger or the palm that would stay in a body.
- **A whole arm solves only the drag itself.** From there its limb alone takes the palm to the skin, lifts it for a finger and backs it out, the elbow swung aside if need be; the whole arm solves again where
  that doesn't get there or the elbow would lie in a body.
- **On release or placement, each finger and the thumb wrap from the knuckle out.** Each free joint turns until its own or a later segment meets the surface.
  The solver checks six points per segment, including the estimated pad carried by the last bone's rotation. An 8 mm radius approximates the finger.
  The solver leaves 0.6 mm for curvature between samples. If a ridge stops a finger short, the last two joints can bend around it.
  Pressed allows 3 mm of compression. Locked joints keep their local turns.
  When thumb flexion alone misses, both joints can swing sideways and the root can roll. Hair counts for the fingers only if the palm landed on hair.
  With Natural or Loose, if a fold still cuts into a free finger, the palm can lift by the overlap plus the margin when this at least halves the overlap and keeps the touching fingers in contact.
- While dragging, fingers open together to avoid a deep crossing. `FingerBack` limits backward bending to 30° at the base joint, 5° at the middle and 10° at the end.
  A joint already further back can keep its starting angle.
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

`dotnet run --project Ape.Tests/Ape.Tests.csproj -c Debug -- posingtests` runs only these. They cover drags on a made
body and on a real Miqo'te rig.

`-- bodytests` checks live poses on the recorded rig and on uneven legs, including missing joints and scaled roots.
It replays the moves through full extension, deep squats, a toe rise and a transfer onto both knees, and checks
the hips and knees against 24 side views. It checks knee widths with uneven hips and turned-out feet,
then sweeps the width on a swaying body and glides down, holds and rises again.
It checks three recorded head reaches, turns about a prescribed pose, separate arm lengths and bounded pitch.
It also replays 75 stance choices on three body shapes, compares each with the same prescribed stance,
and checks the pelvis turn, knee stop, a blocking plane and retention.
Weighted, tilted and shaped reaches, the way from one placement to another and the turns back are compared with the
per-bone passes they come from, on three sizes, both sides and a moving target. Those passes are only in the test.
On the recorded skeleton, 110 targets for each hand, both hands together and a head point with and without
a facing are checked at rest and in the idle. For a single goal a different stance must recover a miss in
the original one. For a pair both hands must reach for the target to count.

`-- bodytests level <idle recording> [more idle recordings]` checks level kneels on the recorded bodies.
At 0.185 across, the knees must finish within 40 mm in depth and the upper body within 15 mm of its
animated position over the hips. A held reach, transfer and glide allow 40 mm per frame beyond the idle.

`-- bodytests <reader folder> <idle recording> [more idle recordings]` runs each idle's local turns and body
shift on all 18 vanilla skeletons. For each joint from the hips down to the toes and up to the shoulders and
head it compares consecutive positions against the same joint's step in the idle. The extra step allowed is
2 mm for shallow squats, tiny drops from zero and tiptoe, and 10 mm for a held kneel and for a head or one
or two hands reaching from a fixed stance. Targets stand still or move 3 mm per frame. The kneel uses 2 mm of sway.
In a separate upright kneel at rest and during the idle, low targets move sideways, up or forward by 2 or
3 mm per frame. For the head bone and an offset point, each with and without a facing, and both hands together,
the head must move at most ten times the target step per frame.
For glides in 200 steps the bound is 20 mm above the idle. With a head goal, one hand and both hands,
each test goes from the animation to a standing reach, squat, tiptoe or kneel and back, then reverses
halfway. The same bound covers replacing a kneel halfway with a squat, asking for the kneel again at
full reach and dropping the goals. The kneels include upright and both extremes of `Sit`. For glides to and past upright, both
`Glide` and `SolvePosture` also run with staggered foot pins from random frames of the idle. The tests
check the foot or toe pins until the knees take the weight, then both knees against the floor. They also
cover transfers from a squat and opposite knee directions at touchdown and at the end of the sit.

`-- elbowtests` covers the placed arm, palm and collar, capsule clearance, swing repairs and choice of grip, and a hand whose shoulder moves.

`-- armtests` covers arm samples, ways to have a grip, carrying and jumps, against the sums written out, on arms that move at 30, 60
and 144 frames a second.

`-- drivertests` covers reaching, changing arms, turning back and handing over a way.
`-- graspshowtests` checks the bones written on reaches, retakes, strokes and returns. It also runs in `-- grasptests`.

`-- steadytests` runs what a swing has to be worth and when the one kept is left: a body whose depth is told by how far the knee has swung.

`-- contacttests` runs the contact tests, on made shapes: the surface against brute force, trimming and skinning, a body
that follows its pose, whole-arm drags against a surface, palms settling, limbs swung clear, limp limbs, poses kept from rest.

The benches need real characters, which are not in the repository ([reader.md](reader.md#tests)). Each takes a folder and, if wanted, a name in it:

| Bench | What it measures |
|---|---|
| `contact` | Surfaces built, palms settled, legs crossed, and what a drag's frame costs. |
| `palms` | Hands let go on a partner. Fails when a palm's middle or a finger past 20 mm is left inside. `timed` adds the time budgets. |
| `steady` | How evenly palm, fingertips and elbow follow a drag, in steps of 1 and 5 mm. |
| `rests` | How natural a hand let go looks. Fails when a finger is bent back past what a hand does. `timed` as above. |
| `limbs` | Sides, legs and palms on the face against the exact winding number. |
| `drawn` | Drags on characters with Customize+ profiles, the limb as drawn against the bodies as drawn. |
| `armdrags` | A whole arm dragged past the bodies in 0.05 mm steps: turns in a step, depth, time. |

### Known limits

- A nearly straight leg has no knee to swing, so it can stay in the other one. The foot has to go elsewhere, which is the caller's to decide.
- A knee can still change sides at once now and then. The caller has to ease that.
- On very heavy bodies the thickness told for a knee is too thin, so a leg can be called clear while it is in the body.
- Skin by a joint bends and a rigid piece doesn't, so a hip dragged 20 to 30 cm can be told contact where there is none.
