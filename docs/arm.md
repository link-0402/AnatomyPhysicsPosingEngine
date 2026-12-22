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

`Update` allocates nothing. A hand at rest costs about 11 body queries a frame, 15 at most in 99 of 100 frames: 0.1 to
0.2 ms. One that slides 5 mm a frame needs more where its arm has to give way: about 50 queries in one frame of ten,
about 220 in one of a hundred, 2 to 4 ms at most. A search takes about ten calls of 60 queries and 1 ms each, 28 calls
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
reached by a new search. How to get there without a jump is the caller's: it knows what the arm did before.

A spot may move while it is searched for. One that jumps begins the search again. One that drifts does not, but the
search then starts over instead of refusing, so a spot that keeps moving is held or still searched for, never refused.
A held hand follows a given direction that turns up to 5 degrees a frame. When the direction jumps, is given for the
first time or is no longer given, the hand stays as it lies, if that is within its limit.

## What is solved

A hand on a spot leaves the arm four choices: the hand's turn on the skin, the elbow's swing about the line from
shoulder to wrist, and the collarbone's raise and forward turn. Two more numbers fit the hand: lift takes the palm up
to 2 cm off the spot where the skin is hollow, lay bends the fingers back. `ArmSetting` holds these six.
`ArmPose.Build` makes the whole arm of them, collarbone to hand, exactly. What is tested is what is written.

- **Search.** Seat the hand first, at every 10 degrees of turn: it does not depend on the arm. Then judge the joints
  of every arm on a grid, which needs no body query, sort by comfort, and test against the body best first. A limb
  that is 5 cm inside rules out every arm whose joints lie less than that away. From the nearest misses, walk
  toward more room. Then the same with softer flesh (see The limbs). Only then is the spot refused.
- **Hold.** Rebuild the arm from the same choices for this frame's spot and body, and test all of it. Each frame
  tries one small step toward comfort, which must pass the test itself, and lets the palm and the fingers down again.
  When the held arm fails, seat the hand anew and climb toward more room, then do the same from turns of the hand
  beside it, for about 200 queries.
- **Dead bands.** The arm gives way with less than 3 mm to spare and goes back toward comfort only down to 6 mm. The
  hand comes down from 5 mm to 3 mm. With one threshold for both ways the arm went back and forth on a breathing body.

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
are measured on the body's mesh. They stop at the strongest bare arm the game has: a wider sleeve is cloth, and
cloth gives. So a wide sleeve can go a few centimetres into the body where the arm in it does not.

The forearm, wrist and hand may press in 6 mm, the upper arm 10 mm. A new arm needs 3 mm to spare, the hand and wrist
do not: they lie on the skin. Where no arm fits like that, flesh gives: the search goes over the same arms again with
9 mm more for the upper arm, forearm and wrist, least deep first, and the hold keeps that (`Give`). The hand gets
nothing extra. The game's own idle arms go 15 to 34 mm in.

The hand is flat. Bending the fingers to the body comes after.

## Tests

`ArmTests` in the suite uses a made-up body. The rest needs game data that is not in the repository:

```powershell
dotnet run --project LinkIk.Tests -c Release -- arm <recording> [frame] [right|left|cost]
dotnet run --project LinkIk.Tests -c Release -- armoutfits <folder> [names]
dotnet run --project LinkIk.Tests -c Release -- armclips <file> <recording>
```

The first two put a hand on spots all over the body, with any turn of the hand and with four given directions, and
compare with an exhaustive search on a finer grid. The limbs of every arm held are then measured against the mesh itself,
triangle by triangle. Up to 48 of the arms a body are written into the bones, to see that the joints are where they were
tested and, on a body with skin on its hands, that the palm lies on the spot. Then the hand slides, 5 mm a frame: every
step is tested with the points, every eighth against the mesh. Where it lets go, a dense look around the last arm says
whether one was within a step after all. Last, the spot sways 3 mm for 16 seconds, and moves there and back are counted.

On the recording (both arms) and 16 bodies:

- The solver misses 1.6 % and 0.7 % of what the exhaustive search holds with 5 mm to spare.
- No limb of 2,425 arms goes into the mesh further than allowed.
- Sliding, the hand lets go at one step in 30. In a third of those cases an arm was within a step and was not found.
- Swaying, 617 of 648 spots stay calm. At the others the arm twitches or lets go now and then. A single frame can move
  the fingertips up to 30 mm where the hand has to turn.
