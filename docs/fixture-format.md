# APE fixture format, version 1

A fixture is a recording of characters' bones frame by frame. It also holds, once per body, the rig, the
surface mesh and the capsules needed to skin that body offline, plus a record per frame for each hand that
rests on or holds a body. It is the input for offline replays, reference measures and benches.

This document is the whole contract: a loader can be written from it alone. The first writer is Slappy &
Grabby (`source/ArmRecord.cs`). Instant Edit and Instant Pose will write the same format.

## 1. Folder layout

A recording is one folder:

| File | What | Kind |
|---|---|---|
| `header.json` | the recording: format, version, frames, bodies, files, writer settings | JSON |
| `body-<g>.json` | body generation `g`: bones, bind pose, skin slots, mesh layout, capsules | JSON |
| `body-<g>.bin` | body generation `g`: the surface mesh arrays (only if the body had one) | binary |
| `pose-<g>.bin` | body generation `g`: one fixed-size record per frame the body was recorded in | binary |
| `frames.jsonl` | one line per frame | JSON lines |
| `hands.jsonl` | one line per hand per frame, for the frames where the hand pass ran | JSON lines |

The writer writes `header.json` last, so a folder without it is incomplete. `header.files` lists every file.
A writer never writes into a folder that already exists.

A **body generation** (`gen`, numbered from 0 in the order created) is one body with one rig and one mesh. A
character gets a new generation when its skeleton changes (redraw, new bone count), when its surface mesh
appears or changes (outfit, rebuild), when its capsules change, or when the extra skeletons it is skinned
with change. Every frame record names the generation it belongs to.

Only generations with at least one record are written. A generation made on a frame that was never kept
(the recording stopped mid-frame) has no files and isn't listed. Generation numbers can therefore have gaps.
Take the list from `header.bodies`; don't assume `0..n-1`.

## 2. Conventions

- **Byte order.** All binary is little-endian. `f32` is IEEE-754 single. `i32`/`u16`/`u8`/`i8` are plain
  integers. `pose-*.bin` holds only `f32` slots. The two integer slots in it (frame and flags) are int32
  bits stored in the float's 4 bytes, so read them by reinterpreting the bytes, never by converting the value.
- **JSON numbers.** A float that is not finite is written as `null`. A vector or quaternion with any
  component that is not finite is written as `null` as a whole. Float text round-trips to the same f32.
- **Spaces.**
  - *Model space*: a character's own space, before its root transform. Units are metres before the root's
    scale (the writer calls them "model units").
  - *World space*: the game world, in metres.
  - `world = rootPosition + rotate(rootRotation, model ⊙ rootScale)`, where ⊙ is per-component.
  - The **holder** is the body whose hands are recorded (role `self`). The **target** is the body a hand
    rests on (`self` for a hand on its own body, else `other`). Every field below names its space. "Holder
    model" is the holder's model space and "target model" is the target's.
- **Axes.** Right-handed. +Y is up. +Z is the character's forward and +X the character's left, in the rest
  pose of model space.
- **Quaternions** are stored `x, y, z, w` (Hamilton convention, unit length). `rotate(q, v)` is the active
  rotation `q v q*`. A product `a·b` applies `b` first, then `a`, which is the same as System.Numerics'
  `a * b`.
- **Transforms** (`{t, r, s}` in JSON, or 10 consecutive floats `tx ty tz qx qy qz qw sx sy sz` in
  binary) map a point from the bone's own space to its parent or model space:
  `p' = t + rotate(r, s ⊙ p)`.
  - As a System.Numerics row-vector matrix this is `Scale(s) * FromQuaternion(r) * Translation(t)`, with
    `p' = p · M`.
  - Model-space bone transforms are exactly what the game's pose holds (Havok `hkQsTransform`, model
    space). The scale is not folded into the rotation.
- **Affine matrices** (`delta`, `handDelta`) are 12 floats `M11 M12 M13 M21 M22 M23 M31 M32 M33 M41 M42 M43`
  of a row-vector 4×4 matrix whose last column is `0 0 0 1`. A point maps as
  `p' = (x·M11 + y·M21 + z·M31 + M41, x·M12 + y·M22 + z·M32 + M42, x·M13 + y·M23 + z·M33 + M43)`.
  A direction maps the same way without the `M4x` terms.
- **Angles** are radians unless a field says degrees.
- **Indices** are zero-based. `-1` means none.

## 3. header.json

| Field | Meaning |
|---|---|
| `format` | `"linkik-fixture"` (the library's first name) |
| `version` | `1` (this document) |
| `label` | free text given at start |
| `writer.name`, `writer.version` | the program that wrote it, and its version |
| `startedUtc` | ISO-8601 UTC time the recording started |
| `frames` | number of frames (lines in `frames.jsonl`) |
| `seconds` | `t` of the last frame |
| `stopReason` | `"stopped"`, `"cap reached (...)"` or `"failed: ..."` |
| `caps.seconds`, `caps.megabytes`, `caps.hit` | the recording's limits, and whether it stopped on one |
| `bodies[]` | per generation: `gen`, `role`, `objectIndex` (the game's object table slot, not a name), `firstFrame`, `records`, `body`/`pose`/`mesh` file names (`mesh` may be `null`), `geometryHash`, `rigHash` |
| `files[]` | every file of the recording |
| `settings` | writer-specific settings that bear on the arm, under the writer's own names. Informational. |
| `constants` | writer-specific solver constants (`Type.Name`: value). Informational. |

## 4. body-&lt;g&gt;.json

| Field | Meaning |
|---|---|
| `format`, `version` | `"linkik-fixture-body"`, `1` |
| `gen`, `role`, `objectIndex`, `race` | as in the header; `race` is the game's skeleton race code (0 if unknown) |
| `firstFrame`, `records` | first frame index this generation appears in; how many records `pose-<g>.bin` holds |
| `rigHash` | SHA-256 (hex) of the bone names, parents, reference and bind floats; equal hashes mean the same rig |
| `stages[]` | the stages each record holds, in record order: `["in","solve","out","drawn"]` for the holder, `["in","out","drawn"]` for others (section 6) |
| `bones.count` (N), `bones.main` (M) | all recorded bones, and how many of them are the main skeleton's (the first M) |
| `bones.list[]` | N entries (below) |
| `record` | `floats`, `bytes`, `rootOffset`, `bonesOffset`, `deltaOffset`, `checksumOffset`, `checksumCount` (C): the record layout (section 6) |
| `skin` | `null` when the body had no surface mesh yet; else section 4.1 |

**Bone entries.** Each entry has these fields:

- `name`: the bone's name.
- `parent`: the recorded index of its parent, or -1.
- `skeleton`: 0 for the main skeleton; ≥1 for one of the character's other skeletons (face, hair, tail),
  whose bones live in the same model space.
- `skeletonIndex`: the bone's index in that skeleton.
- `local`: the reference pose against the parent, as `{t,r,s}`. Main skeleton bones only; `null` for the others.
- `bind`: the model-space rest transform the skinning undoes, as `{t,r,s}`, or `null`.
- `bindFrom`: `"skin"` when `bind` is the skin's own rest (what the writer's skinning uses), `"reference"`
  when it is the reference pose chained from the root
  (`t += rotate(r, s ⊙ local.t); r = r·local.r; s = s ⊙ local.s`).
- `parentName`: other skeletons only. The parent's name within its own skeleton.

The recorded bones are the whole main skeleton, plus those bones of the other skeletons that the skin
uses. A bone of the other skeletons is resolved by name: the first match, taking skeletons 1, 2, … in order.

### 4.1 skin

**`slots[]`** lists the skin's bone slots, which is what mesh vertices reference. Each slot has:

- `name`;
- `bone`: the recorded bone index, or -1 when it is not recorded. A slot that is not recorded contributes
  nothing.
- `bind`: `{t,r,s}`, or `null`, which means identity: the slot's inverse bind is then the identity matrix.

**`mesh`** describes the surface mesh:

- `file`: the `body-<g>.bin` file that holds the arrays.
- `geometryHash`: SHA-256 (hex) of that file's bytes.
- `vertices` (V), `triangles` (T), `pieces` (P), `slotsPerVertex` (8).
- `arrays[]`: each array's `name`, `type`, `components`, `count`, byte `offset` and `bytes`. Each array
  starts on a 4-byte boundary; zero padding follows any array whose size isn't a multiple of 4.
- `kindNames`, `areaNames`: the writer's names for the `kind` and `area` codes.

| Array | Type × comps | Count | Meaning |
|---|---|---|---|
| `rest` | f32 × 3 | V | rest position, model space |
| `normal` | f32 × 3 | V | rest outward normal (unit; zero for a vertex in no triangle) |
| `slots` | u16 × 8 | V | skin slot per influence |
| `weights` | u8 × 8 | V | influence weight, 0..255; 0 = unused |
| `kind` | u8 | V | body-part code (`kindNames`; 255 = none, never picked) |
| `area` | u8 | V | touch-area code (`areaNames`; 0 = none) |
| `armSide` | u8 | V | arm the vertex is on: 0 left, 1 right, 255 neither |
| `ownSkin` | u8 | V | 1: the body's own skin; 0: something worn over it (clothing) |
| `model` | i32 | V | which source mesh (one mesh of one model file) it came from |
| `point` | i32 | V | writer's skin-point index for it, -1 none (writer-specific) |
| `weld` | i32 | V | the first vertex at the same rest position (itself if none before it) |
| `piece` | i32 | V | connected piece, -1 none |
| `triangles` | i32 × 3 | T | corners, wound so `(b − a) × (c − a)` points outward |
| `pieceSign` | i8 | P | −1: the piece's winding pointed inward and was turned over when built |
| `pieceSheet` | u8 | P | 1: too flat to tell inside from outside (a sheet); its winding is as it came |

A triangle's piece is `piece[triangles[3t]]`. A triangle's kind, area, arm side and own-skin flag are its
corners' values (a piece is one material). Per-triangle values are derived; they aren't stored.

**`capsules[]`** are the capsules fitted round the body's skin, each following one bone. Each has:

- `slot`: the skin slot it follows. `bone` is that slot's recorded bone.
- `a`, `b`: the ends, in the bone's rest space, turned but not scaled.
- `radius`: in model units.
- `fit`: `{p10, p50, p90}`, how far the outermost skin lies out past the capsule's surface (m, over the
  directions round its line; below 0 the capsule stands out of the skin there), or `null`. Informational.

Section 8 gives how to pose a capsule.

**`checksumVertices[]`** lists up to 64 vertex indices, spread evenly over the vertices that follow
main-skeleton bones only and have a first triangle. That includes a vertex in no triangle itself that is
welded to one which is. Section 9 gives the checksum check.

## 5. body-&lt;g&gt;.bin

The concatenated arrays of `skin.mesh.arrays`, at the given offsets. Nothing else.

## 6. pose-&lt;g&gt;.bin

The file is `records` fixed-size records of `record.floats` f32 each, in frame order. Record `k` starts at
byte `k * record.bytes`. Let S be the number of `stages`, N and M the bone counts, and C the
`checksumCount`.

| Offset (floats) | Count | Content |
|---|---|---|
| 0 | 1 | frame index (int32 bits): the line in `frames.jsonl` |
| 1 | 1 | flags (int32 bits), below |
| `rootOffset` | S × 10 | the root transform at each stage, in `stages` order: world position, rotation, scale (world = root ∘ model, section 2) |
| `bonesOffset` | S × N × 10 | every recorded bone's model-space transform, stage by stage; bone `b` at stage slot `s` starts at `bonesOffset + (s·N + b)·10` |
| `deltaOffset` | M × 12 | per main bone, the change other plugins (Customize+ and the like) make after the writer, as last measured (affine, model space, section 2); identity when not measured |
| `checksumOffset` | C × 3 | the writer's skinned model-space position of each `checksumVertices[i]` at the `out` stage (NaN if not skinned) |

A stage or bone that couldn't be read holds NaN in all its floats.

**Stages:**

- `in`: at the start of the hand pass, before any hand is posed. Every recorded body has it.
- `solve` (holder only): when the arm solve starts, after the writer has put back its own previous frame's
  changes and moved the legs and torso for the reach, before any arm is posed. Present only on frames where
  the writer's hand pass ran for the holder (`frames.jsonl` `solve` not null).
  - On `afterKiss` frames the put-back is skipped: the arm starts from where the kiss pose left it.
- `out`: after the writer's last change of the frame.
- `drawn`: after the game's own bone update returned, when every plugin is done with the bones (as drawn).

**Flags:**

| Bit | Meaning |
|---|---|
| 0, 1, 2, 3 | stage `in`, `solve`, `out`, `drawn` was read (by stage, not by slot) |
| 4 | `delta` was measured (else it is identity) |
| 5 | kiss-drawn: on this frame the writer's skinning of this body used the previous frame's `drawn` bones for the main skeleton, with no delta, instead of the current bones and delta (section 7) |
| 6, 7, 8, 9 | the pose's model space was in sync when stage `in`, `solve`, `out`, `drawn` was read (if not, some model-space bones may be stale) |
| 10 | a bone of the other skeletons couldn't be read at some stage (its floats are NaN) |
| 11 | the checksum was computed |
| 12, 13, 14, 15 | one of the other skeletons' poses was out of model-space sync when stage `in`, `solve`, `out`, `drawn` was read: its bones at that stage may be stale |

## 7. Skinning (how the writer moves the mesh)

For body generation `g`, a record, and a stage slot `s`:

- `Bone(b)` = the record's transform of bone `b` at slot `s`, as a matrix (section 2).
- `Bind(slot)` = the slot's `bind` as a matrix (identity if `null`). `BindInv` = its inverse.
- `Delta(b)` = the record's delta for `b` if `b < M`, else identity.

Each slot maps as `m(slot) = BindInv(slot) · Bone(bone(slot)) · Delta(bone(slot))`. This is a row-vector
product: undo the bind first, then apply the bone, then the delta.

For vertex `v`, take its 8 influences `(slot_k, w_k)` with `w_k > 0`. Skip any influence whose slot has
`bone = -1`, or whose bone holds NaN at this stage. Then:

```
W      = Σ w_k
pos    = Σ w_k · (rest_v · m(slot_k)) / W            (point: with translation)
normal = normalize(Σ w_k · (normal_v · L(slot_k)))   (L = the upper-left 3×3 of m; no inverse-transpose)
```

The vertex fails when `W ≤ 2.55` (under 1/100 of a full weight found). Weights are not renormalised to 255
first; the division by `W` does it.

The result is in model space. Map it to world with that record's root at the same stage.

**Kiss-drawn frames (flag 5).** On these frames, when the writer skinned during the hand pass, it took the
main skeleton's bones from its own kept copy of the bones as drawn, with no delta. Bones of the other
skeletons use the current stage, also with no delta.

That kept copy is not recorded, and it can be older than the previous frame's `drawn` stage. A loader can
only approximate the writer on these frames, by using the previous frame's `drawn`. Leave frames with flag 5
out of exact comparisons against the writer's own anchors. The checksum (section 9) always uses the plain
formula.

## 8. Capsules

To pose a capsule at a stage, let `rest` be its slot's `bind` `{t, r, s}` and `m = m(slot)` from section 7:

```
q      = normalize(rest.r)
a'     = (rest.t + rotate(q, a)) · m
b'     = (rest.t + rotate(q, b)) · m
radius = radius · (|row1(m)| + |row2(m)| + |row3(m)|) / 3     (rows of the upper-left 3×3)
```

The ends come out in model space. A capsule is skipped (not posed with an identity rest) when:

- its slot's `bind` is `null` (the writer's own code refuses those);
- its slot's bone isn't recorded;
- its slot's bone isn't readable at the stage.

## 9. Checking a loader (the checksum)

Take each record with flag 11 set. Skin `checksumVertices[i]` at the `out` stage with the plain formula of
section 7, and compare with `checksum[i]`. They should agree to about 1e-5 model units: both are
single-precision runs of the same sum. A larger difference means the loader reads the layout or applies the
formula wrongly.

The checksum is computed by the writer's own copy of its skinning formula, on the floats it records. It
checks the data and the formula, not the writer's runtime choices such as the kiss-drawn branch.

## 10. frames.jsonl

One object per line:

| Field | Meaning |
|---|---|
| `frame` | index, from 0 |
| `renderFrame` | the writer's own frame counter (increments once per bone update) |
| `t` | seconds since the recording started (wall clock, at the start of the hand pass) |
| `dt` | the frame step the writer's hand pass used: seconds, clamped to 0..0.05 |
| `dtReal` | the frame's real length: seconds, clamped to 0..1 |
| `bodies[]` | `{gen, record}`: the bodies recorded this frame and their record index in `pose-<gen>.bin` |
| `solve` | `"hands"`: the hand pass posed the holder's arms in its usual place; `"afterKiss"`: later, after a kiss pose; `null`: not this frame |
| `hands[]` | the sides (0 left, 1 right) with a line in `hands.jsonl` this frame |

## 11. hands.jsonl

One object per hand per frame, for frames where the hand pass ran for the holder and the hand held
something. The sections appear in this order. A section is missing when the writer's code didn't reach that
step this frame (for example an arm that isn't solved, or a hand let go early).

### Top level

- `frame`, `side` (0 left, 1 right).
- `hold`: an id that stays the same for one hold over its frames.
- `zone`, `zoneName`, `zoneKind`: the writer's part ids.
- `target`: `"self"`, `"other"`, `"world"`, `"none"` or `"unrecorded"`.
- `targetGen`: the target's body generation, or -1.

### `start`: as the hand pass found the hold

- `weight` (0..1): the blend in, before this frame's step.
- `flags`: the writer's hold flags.
- `cheap`: posed without the fine work.
- `asked`: the spot the user asked for.
  - `point`: the writer's skin-point index.
  - `hit`: `{gen, tri, bary, sign}` on the target mesh, or `null`. `sign` is always 1 here.
  - `hitCameraSide`: which side of the triangle faced the camera (+1/−1, 0 unknown). Informational.
  - `vertex`: `{gen, vertex}`, the asked point's surface vertex.
  - `slidePoint`, `slideHit`, `slideHitCameraSide`, `slideVertex`: a pending slide, the same way.
- `anchor`: the anchor as it stood from the previous frame, as `{gen, tri, bary, sign}`. `sign` (+1/−1) is
  which side of a sheet the hand is on.
- Every `{gen, tri, …}` hit and `{gen, vertex}` reference in these records is `null` unless it is on a
  recorded generation's mesh. That covers a hold whose surface is gone but still keeps an old triangle.
  `gen` is therefore never -1.
- `spotWorld`, `outwardWorld`, `upWorld` (world): the part's spot, facing and up, as the hold keeps them.
- `kept`: the state the hold carries between frames, before this frame (below).

### `aim`: after the aim (holder model)

- `onSkin`.
- `surface`, `outward`: the spot and its facing.
- `palm`, `face`, `fingers`: the palm target, the palm's facing and the fingers' way.
- `judged`: `{palm, face, fingers}` aimed on the anchor's own spot while the hand glides there, or `null`.

### `seat`: after easing and seating (holder model)

- `seated`, plus `lift` (model units) and `slope` (2D): how far the hand is lifted and tilted to sit on the
  skin.
- `palmSeated`: the posed palm after seating.
- `palm`: the palm target after the later changes (stacking on the other hand; undoing other plugins' change
  to the hand).
- `judgedPalm`: the palm the arm is judged on.
- `face`, `fingers`: as posed.
- `meantFace`, `meantFingers`: as meant, before easing.
- `handDelta` (affine): the other plugins' change to the hand bone that is aimed through.

### `collar`: the collarbone's turn this frame

- `pivot` (holder model).
- `wanted`: the eased-toward turn, a quaternion.
- `applied`: the turn applied, a model-space rotation about `pivot` applied to the collarbone and everything
  under it (`r' = applied · r`; `t' = pivot + rotate(applied, t − pivot)`).

### `swing`: the solver's ask, its pole and verdict, on the first round (holder model)

- `ask`: the solver's input in full.
  - `shoulder`, `dir`, `d`: the wrist is asked at `shoulder + dir·d`; `wrist` gives that point.
  - `upper`, `fore`: segment lengths.
  - `short`: how much nearer the shoulder than the arm folds the wrist was wanted.
  - `fingerWay`, `palmFace`: the hand's turn wanted.
  - `wristModel`, `handFingers`, `handNormal`: the hand as it hangs off the forearm, in the hinge frame
    (x along the forearm, y the elbow's hinge, z across).
  - `shoulderRange`, `shoulderBox`: `{twistMin, twistMax, bendMin[2], bendMax[2]}`, in degrees.
  - `shoulderRoom` (degrees).
  - `upperRest`: the upper arm's reference rotation against its parent.
  - `collarTurn`: the upper arm's parent's model rotation now.
  - `alongLocal`, `frontLocal`: the upper arm's own frame (along it; the elbow's inside).
  - `forward`: the way the chest faces; zero if unknown.
  - `capsules[]`: `[ax,ay,az,bx,by,bz,r]`, already posed, with the target's mapped into holder model space.
    An element that isn't finite is `null`.
  - `skinGap`: whether a skin-distance function was used instead of capsules. The function isn't recorded.
  - `upperR`, `foreR`: the arm's radii.
  - `shoulderZone`, `touchAllowed`.
- `poleIn`: the elbow's way going in.
- `pole`: the way the solver returned.
- `lastPole`: the previous frame's way.
- `chestTurn`: a quaternion, the chest's turn from its rest.
- `wristTarget`: the wrist target this round.
- `meantWrist`, `meantFingers`, `meantFace`: what reachability is judged on.
- `armNear`, `armFar`: the folded and straight reach.
- `swingBefore`, `outBefore`: the kept swing and out-of-reach flag going in.
- `verdict`:
  - `reachScore`: under 1 means reachable.
  - `reachOut`.
  - `swingOff` (radians).
  - `shoulderPast` (degrees).
  - `cost`, `costParts` (wrist, torso, shoulder).
  - `swingAfter`.
- `predicted`: `{shoulder, elbow, wrist}`, the solver's arm for `pole`. `elbow` is the two-bone elbow
  towards `pole`.

A loader rebuilds the reach ask from `ask` by re-aiming it at `meantWrist`, clamping the distance to
`[armNear, armFar]`, and setting the hand's turn to `meantFingers`/`meantFace`.

### `rounds[]`: each round of the arm's posing (holder model)

- `round`: 0..2.
- `shoulder`, `elbow`, `wrist`: as read at the round's start.
- `palmNow`.
- `wristTarget`: where the wrist is aimed this round.
- `distance`, `d` (clamped), `dir`.
- `pole`: the elbow's way used.
- `elbowTo`, `wristTo`: the elbow and wrist it poses.
- `upper`, `fore`.

### `written`: the arm as the hand pass wrote it (after the blend and the cancel of other plugins' turns)

- `blend` (0..1).
- `cancelling`, `natural`, `grip`, `fingering`, `touch`.
- `joints`: `{collar, upper, fore, hand}`, as model-space `{t,r,s}`. These are the collarbone, upper arm,
  forearm and hand bones.
  - A joint is `null` when the bone isn't in the skeleton.
  - `joints` is `{}` when the holder's skeleton changed mid-frame.

### `end`: the hold after the frame (after every step of the writer)

- `weight`.
- `released`: the hold is gone now.
- `flags`.
- `accepted`: the spot the hand is on.
  - `point`.
  - `anchor`: `{gen, tri, bary, sign}`.
  - `vertex`, `sheet`.
  - `spotNow`, `facingNow`, `askedNow` (target model): the writer's own skinning of the anchor and of the
    asked spot, at the time it ran in the hand pass.
- `verdict`:
  - `reachScore`, `reachOut`, `reachBackFor` (s), `farFor` (s).
  - `judgedScore`, `judgedShort` (model units), `judgedNear` (model units), `judgedPast`.
  - `judgedWristWorld`, `judgedFingersWorld`, `judgedFaceWorld` (world).
  - `judgedUndo` (m).
  - `slideThere`, `slideTaken`.
  - `swingOff`, `shoulderPast`, `cost`, `costParts`.
  - `swingFrame`: relative to this frame, 0 = this frame.
  - `reachGateScore`, `wristBend` (radians).
- `targetWorld`, `intendedPalmWorld` (world).
- `targetFrame`: relative to this frame.
- `kept`: the state the hold carries into the next frame (below).
- `notes`: the writer's free text (why it let go, how it landed). Not for loaders.

### `kept`: what a replay needs to carry from frame to frame

- `pole` (holder model); `chestPole` (in the chest's rest frame).
- `collar`: the collarbone's eased turn, as in `collar.applied`.
- `swing`: `{way, goalWay, has, jumpWait, rate}`. The ways are in the chest's frame; `jumpWait` in seconds;
  `rate` in radians a second.
- `smoothFace`, `smoothFingers` (holder model).
- `spotLag`, `spotLagSpeed` (target model).
- `facingFrom`, `facingBlend`.
- `seatLift`, `seatSlope`.
- `roll` (radians), `hasRoll`.
- `elbowTwist` (degrees).
- `handDistance` (m).
- `reachDueFor`, `reachDueFrames`, `reachMoved`.
- `handWay`: the hand shape chosen and its turning. Writer-specific.

### `skinned`: added by the writer at the end, from the recorded data

- `passStage`: `"solve"` for a target that is the holder (the bones the hand pass saw), else `"in"`.
- `atPass`, `atOut`: each holds `asked`, `askedVertex`, `accepted` and `acceptedVertex`. Each of those is
  `{at, normal}` in target model space, skinned by section 7 (the spot of a triangle hit as in section 12) on
  that stage, or `null`.

## 12. A spot on a triangle

The position and outward facing at `{tri, bary, sign}`:

- Skin the three corners `a, b, c` (positions and normals; section 7).
- `at = a·bary.x + b·bary.y + c·bary.z`.
- `n = na·bary.x + nb·bary.y + nc·bary.z`. If `|n|² < 1e-8`, use `n = (b − a) × (c − a)` instead.
- `facing = normalize(n · sign)`.

## 13. Versions and extensions

- `version` changes when a field changes meaning or the binary layout changes.
- New JSON fields may appear without a version change; loaders ignore fields they don't know.
- Writer-specific fields (`settings`, `constants`, `notes`, `point`, `handWay`, part ids) carry no meaning in
  this format.

## 14. Known limits of version 1 (Slappy & Grabby's writer)

- Only the writer's own hands are recorded. Other people's hands and a partner's arm are not.
- Bodies recorded: the holder, plus the bodies its hands hold.
- The `in` stage of a target is read before the hand pass. Other passes that move the target (its own
  hands, physics after the hands) show only in `out` and `drawn`.
- When the game doesn't pose the holder's arms again (a frozen pose), `in` can still hold the writer's
  write from the previous frame. `solve` is read after the writer's put-back (except on `afterKiss` frames).
- `spotNow`/`askedNow` come from the writer's per-frame skinning cache, which is first filled at some point
  during the hand pass. A self-touch on the arm itself may see the other arm already posed. Compare them
  with `skinned.atPass` within about a millimetre, not bit for bit.
- `drawn` is read right after the game's bone update returns. That this is after Customize+ has applied is
  the writer's assumption, the same one its face recording makes.
- `delta` is the writer's own measure of what other plugins did after it. It is recorded as the writer's
  skinning had it at the start of the hand pass.
  - Its "after" side is the bones as drawn.
  - Its "before" side is the bones as whichever of the writer's passes recorded them last in that frame. That
    is not necessarily the `out` stage.
  - It is measured on the UI side, not every frame, and each new measure is eased half-way from the last one.
  - So `out · delta` approximates `drawn` only roughly.
