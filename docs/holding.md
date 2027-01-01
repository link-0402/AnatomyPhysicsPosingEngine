# A hold between two bodies

`Ape.Holding`, pure. Somebody holds somebody else by the throat: both bodies are posed whole for a frame, from however the game has
them. Used by Slappy.

| Type | What it does |
| --- | --- |
| `Skeleton`, `Bone`, `Rig` | A skeleton's bones at rest, and one character's pose for one frame: read from the game, changed here, written back. |
| `ThroatHold` | The two of them. One lasts as long as the hold does and remembers the arms, so that nothing jumps. |
| `Moment` | What the two are doing now: how far the hands are there, how hard, what is left of the breath, how much they struggle, one hand or two, from behind, how far up. |
| `HoldGhost` | The hands as they would lie on the neck, before anybody is taken. |
| `Tube` | A neck or a forearm to hold. `Tube.Neck` has the necks of the game's own bodies. |

## A frame

1. Put the game's pose into `Rig.Now` of both, and where they stand into `Rig.Stands`. Always the game's own pose, not last frame's answer.
2. `ThroatHold.Pose(holder, held, moment)`. `Whole` is false when a skeleton lacks a bone that is needed: nothing is done then.
3. Write `Rig.Now` back. What hangs on the body (the face, the hair) goes along with `Rig.Along`.

The holder turns where they are and the held one comes to them. Only the picture moves: to the game both stay where they stand, and
`Rig.Stands` is as before afterwards. `Away` is how far the held one was put.

- `Reached` and `TooFar` tell whether the arm is long enough; `Room` is how far up the held one can be lifted, by both bodies' heights.
- The arm that holds nothing is left as the game has it, so the caller can pose it with something else afterwards.
- Going over from one hand to two, or to the other one, takes just under half a second.
- A frame allocates nothing, apart from the first one of a way to hold.

## The arm

The arms here go by `NaturalArm`, which came from Slappy: the elbow is a hinge, it swings round the line from shoulder to wrist until the
wrist can take the hand's turn, and the forearm rolls for the rest. It knows nothing of the body's surface. `ArmSolver` does, and keeps
an arm out of a body, but it may refuse; a hold that is on has to have an answer every frame. `ArmPlacer` always answers too, for one
arm: whether it could take this one's place has not been tried.
