# The arm

A hand on a chosen spot of a body, with an arm that a person could make and that stays out of the body, or as little in it as may be
where none is clear. Or none: the solver says so instead of giving an arm that goes right through.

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
to 3 cm off the spot where the skin is hollow, pitch and rock tip it by up to 20 degrees. `ArmSetting` holds these seven,
and `Grip` two bends for every finger. `ArmPose.Build` makes the whole arm of them, collarbone to hand, exactly. What is
tested is what is written.

- **Search.** One queue, the cheapest first. In it are the turns of the hand, 10 degrees apart, at about the least an arm would cost with each, and the
  arms at what they cost. A turn that comes up has its hand seated and puts the arms whose joints pass into the queue, by comfort: that needs no
  body query. An arm that comes up is tested against the body, and one that is in it goes back with its depth as part of its price (see The limbs). The first
  that comes up tested is taken. A limb that is 5 cm inside rules out every arm whose joints lie less than that away. From the nearest misses it walks
  toward more room. Of the spots all over a bare body an arm is found with about 100 queries at the median and 500 to 700 for nine in ten, and a refusal takes about 250.
- **Hold.** Rebuild the arm from the same choices for this frame's spot and body, and test all of it. Each frame
  tries one small step toward comfort, which must pass the test itself, lets the palm down again and closes the fingers.
  An arm in the body steps toward where comfort and depth together cost less, by its turn, swing and collarbone at their
  ordinary speeds. So something that comes into it pushes it aside without a jump, and it is clear again where a clear arm lies that way.
  Only when the hand, a joint or the deepest there may be fail, seat the hand anew and climb toward more room, then do the same from turns of the hand
  beside it, for about 200 queries.
- **Dead bands.** The arm gives way with less than 3 mm to spare and goes back toward comfort only down to 6 mm. The
  hand comes down from 5 mm to 3 mm. With one threshold for both ways the arm went back and forth on a breathing body.
- **A palm lifted 3 mm or more** is seated anew every 8 frames, and when it would lie 2 mm lower that way, it goes there at 4 cm a
  second, lift and tips together, while the fingers open. In small steps of one kind it stays up: an edge of it or a finger is always
  in the way. Before, a hand that had slid over the body hovered up to 2 cm above it.
- **A palm that only fits lifted** lies level first, by the skin under its corners. Then tips of 8 and of 4 degrees are tried, and one that lets it lie 3 mm
  lower is taken: a palm beside a breast lies on its heel or its edge, with the fingers up. On somebody 45 cm away no palm hangs in the air by it any more, 9 of 120 did, and the lift
  comes close to the least there is. Only where a hand is seated: one that slides would hop from tip to tip.

Comfort only chooses among arms that pass. It is the distance from where the game's own clips have the elbow and
the collarbone for that place of the wrist, a straight wrist, and the hand turned as meant. From 70 % of a joint's `Take` on it costs more and more to go
nearer to the limit, so the arm gives way before it gets there. Without that a hand carried along by a body had its wrist run into the limit, and the elbow had to swing
by 10 to 18 degrees in one frame to free it.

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

The collarbone goes up to 18 degrees off its natural place for that wrist, up or down and forward or back. 98 % of the clips' samples lie within that, 87 % within 12.

## The limbs

The arm meets the body as tapered limbs: the upper arm from 42 % of its length (above that is the shoulder's own
flesh, inside the body in any pose), the forearm, the wrist, three across the palm, four fingers and the thumb.
The palm is deeper at its heel. Flat on the skin, the hand's bones slope down 8 to 10 degrees toward the knuckles.
Each finger has two limbs, one to each side of its middle joint.

The moving arm measures only its skin. Where a glove or sleeve replaces the skin, the solver estimates the missing
dimensions from the bones. Clothing stays on the surface a hand touches, even on yourself. A sleeve can overlap that
surface while the palm makes contact. For a mesh that mixes materials within a piece, pass
`new ArmRig(body, left, surface.OwnSkin)` with the same vertex order as the body. The [reader](reader.md) supplies
the distinction automatically and still measures gloves for callers of `CharacterBody.Hand`.

The forearm and wrist may press in 6 mm, the fingers 5 mm, the palm 7 mm and the upper arm 10 mm. With 10 mm for the palm too, one in four lay more than 5 mm in the
mesh. A new arm needs 3 mm to spare, the hand and wrist
do not: they lie on the skin. An arm like that is clear. Past it the body is a price for the upper arm, forearm
and wrist, and ends 80 mm deep: nothing deeper is taken or stepped to. One that is held may get 2 cm deeper before it is let go: without that an arm
taken at the cap was lost with the next breath and taken again, over and over. A limb 12 mm past where it has to give way costs twice what
an elbow swung out 90 degrees does, more and more for every one further, and something for the first millimetre, so that a clear arm
wins where one is near. Nine in ten held arms are less than 35 mm in. The cap was 40 mm at first: twice that brings the hand nearer to one spot in ten
and lets it go over to another arm less often. `Room` is negative by how much deeper than it may press in the arm is. The hand gets nothing extra, and the
joints' limits stay. The game's own idle arms go 15 to 34 mm in.

## The grip

The palm lies along the skin, and every finger closes by itself until it lies 1 mm in it: first both joints, then the
second alone once the first part touches. A gap divided by the longest lever to the joint gives a turn that cannot go too
far. The fingers close at 150 degrees a second, so they do it while the hand lands. A finger with nothing in its reach
stays relaxed, 12 degrees bent.

The answer of a `PointSurface` is a few millimetres too near where skin curves, so there a finger can stay that far off.
Close to the hole an arm left out of the body leaves, it now and then takes free space for body. A finger that closed into
such a place goes back to where it was and stays there until the hand has moved 5 mm.

All that is for a hand that goes somewhere. Fitted anew in every frame, a hand that is left on a body in an emote flaps with every crease under it: its fingers bent and
stretched by up to 290 degrees in five seconds and its palm rose and fell by 28 mm. So a hand **at rest** (`ArmRest`) stays as it lies. The palm and the fingers may press in 6 mm more
than usual. What is still too much opens that finger, or lifts the palm, by just that much. They come down again, slowly, only by what has been free all along for 2.5 to 5 seconds,
longer than most emotes take to come round. The arm goes after its best place only when that is more than 8 degrees off. A solver by itself never rests: `ArmSlide` tells it to.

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

- **Two arms.** One leads: it makes the steps below and gives way at once. The held one, `Solver`, goes after it on a critically damped spring (36 a
  second): the hand and its turn, the elbow, the collarbone and the lift together, as one distance to the leading arm. So a hand dragged at 30 cm a second stays about 2 cm
  behind the leading one, which waits when it is 4 cm ahead. The held arm is tested like any other before it is shown, and at rest it is the leading one, exactly.
  Where it fails it takes half the step, then the hand waits and only the arm goes on, or it goes over what is in the way by at most 12 mm at the elbow and
  the wrist, 35 mm after 0.2 s. When that is not enough either, or it gets no nearer in 0.3 s to a leading arm that stands still, the leading arm is another one, as below:
  `Switched`.
- **A step** is at most 5 mm, two a frame or more below 60 frames a second, 80 cm a second. One that no arm can make is taken back as if it had never been tried.
  A sixtieth of a second spends 140 queries on steps, and the ways left over are tried in the next one. A dragged frame costs about 90
  queries at the median, .35 ms, and 440 in one of a hundred, about 4 ms: those in which another arm is looked for.
- **Not at any price.** Two things bring a hand a centimetre or two nearer that are no gain to the eye, so a step to another spot may cost neither. The palm stays on the skin: over it by
  4 mm at most, unless it was higher before. And the elbow keeps some bend, 20 degrees from 5 cm off the asked spot on, less from there to 1 cm, and none at the
  spot. A straight arm is the restless one: its elbow moves by half the cotangent of half its bend for each millimetre the shoulder comes nearer or goes, 19 mm at 3 degrees and
  3 at 20. Those 20 degrees cost 8 mm of the arm's length.
- **At an edge** it tries ways up to 75 degrees off, the more off the slower, always nearer to the asked spot, and keeps to the
  side it chose. With none it stands still (`AtEdge`) until the asked spot moves over the skin. When the body gives way for it instead, it goes on at 10 cm a second: nobody waits for it.
- **Back from an edge.** A resting palm that the body has left 6 mm or more in the air, or an arm that it has pulled to under 60 % of that bend, goes back over the skin, toward the shoulder,
  at 10 cm a second at most and the elbow at no more than 30, until the palm is down to 3 mm or the arm has 80 % of it.
- **When the body comes in**, it goes back to where it stood a little earlier, else to any spot within 1 cm, with a short look at each before a long one, and keeps from that
  edge for 2 seconds, twice as long each time the body pushes it off there again. Only when all of that fails is it Lost. Most of
  the time that takes 30 queries, one time in a hundred more than 500, and about 2,000 in the frame a hand is lost.
- **To another arm.** When it is 2 cm off for a twentieth of a second and gets no nearer, or the asked spot jumps by 12 cm, a second solver looks for an arm at
  the asked spot, and round it for one that brings the hand at least 1 cm and 10 % nearer than it is. As long as the asked spot goes on over the skin the arm must also be worth
  its way: nearer by 0.3 of what elbow or wrist, whichever goes further, go for it. Without that a dragged hand went over so often that its elbow went as far by it as by all its steps.
  When the caller supplies the displayed arm in `Following`, the search also weighs wrist and elbow travel and the hand's turn.
  The travel test then applies through a pause. A jump is still a new destination. A replacement sets `Switched` for one call
  and leaves the old arm in `Left`. The caller goes straight over where `ArmFlow.Straight` allows it, otherwise by an `ArmWay`
  from the old arm. Check a change to a fingertip reach with `CanFollow`. It checks both palm edges and all five fingertips.
- **At rest** for 0.3 s with the palm lifted, the arm in the body or the hand a little beside the asked spot, 8 mm or more together, it looks for an arm
  that gains 4 mm, and half as much again as the elbow would swing for it, on the asked spot or where it is. That is a change to another arm like any other: the swing is seen, a few
  millimetres of depth are not. In `Settle`, before the hand is shown, the swing costs nothing.
- **Left alone.** A hand rests a second after the asked spot last moved over the skin, once it is there. At an edge it rests when it has made no step for 2.5 seconds, 6 at the
  latest: its arm eases by and by and lets it a little further. The body carrying the spot along doesn't count as a move. From then on its palm and fingers lie still, as in [The grip](#the-grip), and
  it stays where it is on the skin. It goes on toward the asked spot, when more than 5 mm are left, only after 8 seconds, and to another arm only for one that brings it 3 cm nearer or
  gains 2 cm in lift and depth that were missing all along. When the body pushes it off its place it stays there, up to a minute when that goes on;
  once it has been let be for 4 seconds it looks for the arm that brings it back. The first move of the asked spot by 3 mm
  ends all that: the hand gets firm again at 5 cm a second, the held one half as fast behind the leading one. `Begin` hands the rest over too.
- **Ever more rarely.** What was looked for in vain is looked for again once the body has stirred, be it by a millimetre: after a second, then after two, and so on up to 16, as long as nobody moves the
  asked spot. Two bodies that sway would else find another arm at every turn and lose it at the next. A spot the hand has lain on since it was last asked for is looked at after 4 seconds at most, and that
  even where the body hasn't moved it: something came in there that may be gone again.
- **A spot no arm can hold** is given up for the nearest skin round it that can be held, up to `Reach` away, in a straight line and across whatever lies between: 5 cm
  unless told, 60 at most. `ArmPlaces` goes through it, the nearest first, 12 mm apart close by and further apart further off, and leaves out what it has found to have no
  arm, with the skin close round it. Those the joints rule out are skipped. Once it holds, the hand slides on toward the asked
  spot as far as it gets. When `Reach` grows after a refusal, the search goes on where it ended.
  A refused spot is looked at again when it moves over the skin, and after a second when the body has moved it by 2 cm. It stays
  Refused meanwhile.

`PointSurface.Anchor` and `Where` carry a spot with the skin round it. Call `Rebind` before picking a new spot.
`Anchor` returns an empty anchor if the snapshot is incomplete or the samples still represent an earlier pose.
`Where` follows an existing anchor in the current pose. It returns `null` if the actor IDs, `BodyData` instances,
their order or the sample spacing differ.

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

The whole slide can also run beside the frames, so that no search is ever waited for:

```csharp
// On a worker, with copies of a frame's poses and a surface of its own:
slide.Update(frame, ask, points, own, seconds);
while (spare && slide.Further(frame, ask, points, own)) { }       // on with the search for another arm, in the same call
ArmLaid laid = slide.Laid(frame);                                 // a plain value

// In the bone update, a frame or two later, with that frame's bodies bound:
if (laid.On(rig, frame, surface, out spot, out outward) is { Reaches: true } arm)
    arm.Write(rig, frame, model, modelToWorld);
```

Use `laid.SpotOn(surface)` before replacing a landing to get the previous contact on this frame's moving skin.
It returns null if the anchor is missing.

`ArmLaid` has the arm by its choices and the skin its hand lay on. `On` puts it on the bodies as they are now, as a held hand does: the hand stays on its skin exactly, and what
lags is only what the slide would have changed meanwhile. That takes no body query. So a frame costs what writing an arm costs, and one with a search in it no more than any other.

On a moving body, pass `easeReach: true` to `ArmLaid.On` to ease the elbow through full extension. A millimetre of wrist travel here can
otherwise move the elbow by centimetres. The collarbone follows by at most one degree within its usual limits. This keeps the wrist
where the arm reached, even as the skin goes further. The adjustment is made afresh from the landing each frame and gives way
at the joints' limits.

`Settle` is for a held hand that isn't shown there yet. It runs up to so many seconds ahead on the body as it is: to the edge toward the asked spot, down with the palm, to an arm at ease. Without it
all that happens while the hand is on its way, and its way is another one every frame.

A given direction for the fingers can jump, where the skin turns under a hand that is dragged. A held hand turns there as it can, like any step. Taken over at once the arm failed its joints
and the hand let go.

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

## The last step

```csharp
var flow = new ArmFlow(rig);                   // one per hand

// Every frame, with the arm that is to be shown, wherever it comes from:
var shown = flow.Next(frame, arm, seconds);
shown.Write(rig, frame, model, modelToWorld);
```

An arm that goes over to another one jumps, stops dead or sets off all at once. `ArmFlow` passes every arm on as it comes until its elbow, wrist or fingertips
change their speed by more than 20 cm a second from one frame to the next. Then the shown arm goes on with the speed it has, and what is between the two fades
out on a critically damped spring, in 0.2 to 0.6 seconds. At a joint's limit the offset gives way on a spring too.
The usual speed limit is 5 m/s. When `ArmWay.Go` shortens an approach to meet a deadline, `Write` scales the start and speed limits
with the same clock, up to twice the usual pace. A long detour can still take longer than requested.

All of it is in body space. For a fixed hold on another moving body, pass the anchor's current position in world metres as
`heldAt` to `Next`. The shown pose and the previous input move with that point. Omit it when the two frames have no common contact.
When updating a grip on the same body, give `Next` the old point on this frame's skin, then call `FollowFrom` with
the new point on this same frame. Only the skin motion carries the arm. The wrist can move independently between the grips.
`Anew`, `Release` and a long frame forget the old point.

For a drag, set `Stroke` to the last bound `PointSurface` with that arm excluded. Keep it unchanged while `Next` uses it.
This checks the palm edges and fingertips on the eased path between clear endpoints. You can set `Stroke` before the first
`Next`. A long frame or an invalid pose resets the motion history and keeps the surface. Set `Stroke` to `null` or call `Release` when done.
Without a surface the flow needs no body queries.

If the drag needs another arm, call `ArmWay.Find` with `sliding: true` from the last displayed arm. It checks all ten
finger segments. A nearby change can take a short wrist path if the joints allow it. `Go` times the route at the display's
sliding speed, measuring elbow travel, wrist travel and hand rotation at the tips. Otherwise the arm on screen can lag
behind a bend and cut across it.

An arm that is all but straight is a case of its own. The elbow's distance from the line goes with the root of what is missing to straight, so a wrist that comes to its end at
an even speed throws the elbow the harder the straighter the arm is: up to 60 m/s². `ArmPose` measures the last 2 mm of the stretch by another scale, in which an arm goes flat evenly, and the way and
the fading out of a break go by that. Twice as much of it stops the arm visibly short.

On an `ArmWay` it belongs before what hangs on the arm is blended: hand it to `ArmWay.Write`, not the arm that returns. Written over that afterwards, the fingers
jumped from the animation to the held grip and back. `Write` also says how hard the way pushes the arm on purpose (`pushed`): taken for a jump, a bend in the way
held the arm back by half a metre and then had it whip after. `Keep` and `Hang` do the same for an arm written by other means.

So the hand can go straight over to an arm less than 40 cm away: `ArmFlow.Straight` says whether every arm between the two is within 1.1 times what the joints
keep, and with a body to ask, whether the palm stays less than 5 cm in it. The hand is back under the mouse sooner than on the way round. The hand that is told to
somebody else is the one that comes, not the shown one: it is theirs to ease.

Where an arm sets out from the one that is shown, on a way over to another one or back in the middle of that, call `Anew` first. The shown arm is then what the way starts from,
and nothing that was still fading out is left to be added to it: that pushed the arm at up to 40 m/s² where a hand changed its mind. In the first frame after a way tell `Next` that it is
pushed (the way's `Pushing`), since the arm comes to a stand there: else the hand went up to 6 cm too far at 25 frames a second.

`most` is for an arm that goes out, back to the animation: let it fall to 0 with the last of its weight, so that nothing of the offset is left to jump.

## Leaning

Some spots no arm holds from where the shoulder is: on somebody the middle and the lower front of one who stands close before you, or what is an arm's length away, and on yourself your
hips and legs. `ArmLean` finds the smallest turn and lean of the trunk from which there is an arm:

```csharp
var lean = new ArmLean(new BodySnapshot(me, them), rig);          // once per pair, or for yourself alone, on a worker thread

// On a worker, with copies of this frame's poses, the trunk upright:
if (lean.Find(poses, [new(0, new ArmAsk(spot, outward))], now, hung, stop) is { } to)
    // On the pose, over some time, before the arm is read:
    spine.Apply(to * share, model, hung);                         // new Spine(me): for any thread
```

`TrunkLean` is degrees forward, to the left and over to the left side, shared by the three joints of the spine as 40, 35 and 25 %. The search
goes through 126 of them, -20 to 30 forward, 45 each way round, 15 aside, the smallest first, and makes a whole arm search at each one the joints
allow. The trunk may not get deeper into the others than it is upright, or 1 cm. With two hands given both must have an arm, and none more than 3 cm in a body: a deeper one is no reason to lean, and one to. An arm
that is not asked about goes along as it is and is in the way. Up to four threads share the leans, a quarter of what the machine has, and the first one in order that will do is taken, as with one thread.
To find one takes 12 ms at the median and 63 for nine in ten, to know that there is none 20 and 170, 0.55 s at most. That is why it runs on a worker.

Leaning forward alone does not help on somebody close: from 10 degrees on the chests meet, and the shoulder is no better placed. What helps is mostly to turn the
reaching shoulder forward, by 15 to 45 degrees. On your own legs bending forward does most. Up to 60 degrees instead of 30 brought 2 or 3 more spots of 268, so it stays at 30.

The arm need not wait until the trunk is there. Take the leant pose for the arm (`Undo` the lean there is, `Apply` the one to come), work the arm out on that, and
write it with the frame of the body as it is: an `ArmPose` is in body space, so it goes along with the trunk and is right once both are there. Waiting cost up to 1.7 s.

A spot on a body goes with that body's trunk or stays: `Spine.Carries` tells for each bone. Leaning for a spot that goes along gains nothing.

## Reaching out

Where neither helps, a hand can still get there with its fingertips:

```csharp
// As the trunk is now: the best of nine ways, none if a body is in the way of all. Or with a lean, for a worker.
if (rig.Toward(frame, ask, clearance, own, float.PositiveInfinity, out float shortBy) is { } how) { }
if (lean.Toward(poses, hand, now, stays: false, hung, stop) is { } far) { }   // far.Lean, far.How, far.Short

// Every frame:
var arm = rig.Toward(frame, ask, how, out shortBy);
if (rig.Free(frame, arm, clearance, own, more: .01f)) arm.Write(rig, frame, model, modelToWorld);
```

- The arm is a closed form of the spot and the way the skin faces, no search: it moves as evenly as they do. The hand goes on from the arm's line, bent back to lay the fingers on the skin by as much as there
  is length to spare. A spot out of reach gets the arm toward it, which stops short of straight softly. `shortBy` is what the middle fingertip is off it.
- However far the spot is, there is such an arm. How far short is still worth reaching is the caller's to say, against `ArmFrame.Length`: pass it as `most`, and let go of a kept one beyond it.
- An `ArmReach` is all there is to choose: the palm turned by 0 or 40 degrees each way about the arm, and the tips on the skin, 2 or 4 cm off it. The caller keeps it while it is good. Chosen anew every frame it
  would jump.
- The joints are held to like anywhere. Where the elbow's natural side fails them, it swings as far as it has to. `Free` asks the bodies: the arm may be 3 cm in one, the hand 12 mm.
- `ArmLean.Toward` weighs a lean against what is missing: a centimetre nearer is worth 10 degrees.

Of the spots at 65 and 80 cm on somebody that a click takes and no palm gets to, all have such an arm, the fingertips 1 to 2 cm off at the median. Before, the palm lay
up to 48 cm away or there was no arm at all.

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

## Swinging the elbow

Give the rig the solved arm before the owner's turn, each frame. Keep the last good offset per hold.

```csharp
var target = rig.SwingElbow(frame, solved, degrees, previous, 1.2f, out float reached);
previous = reached;
var told = target.Tell(frame);
```

Angles are offsets from the solved elbow in degrees, positive outward as in `ArmSetting.Swing`. Negate both
input and output for a handle that turns inward. The wrist and hand stay in place. The rig tries the requested
turn, then the previous one, then the solved arm. It allows up to 5 mm of lost reach and the greater of the
given strain limit and the strain the arm already had by `ArmLimits.Keep`. A request for zero clears the turn.
Tell the result while held and give it to the driver, including on the way home if the handle is still moving.

## The way there

For a driver that handles the way there, changes of hold and the return, see [Showing an arm of your own](posing.md#showing-an-arm-of-your-own).

Keep one driver on the arm from the first click through the release. A new hold on the same hand reads
`driver.Weight` and keeps the way and its speed. For a hand that vanishes altogether call `driver.Reset()`.

```csharp
var way = new ArmWay(rig);                     // one per hand

// Once solver.Pose is there, or when it is to be let go:
if (way.Find(frame, model, modelToWorld, solver.Pose, clearance, own))
    way.Write(share, frame, solver.Pose, model, modelToWorld);   // share of its time: 0 the animation, 1 the held arm
// Long enough looked for: way.Take(frame, model, modelToWorld, solver.Pose) settles for the best so far.
way.Release();                                 // once there: the way back is another one

share = way.Go(share, +1, seconds, frame, model, modelToWorld, solver.Pose);   // where on it the hand is a frame later. -1: back, 0: to a stand
```

`ArmWay` takes the arm from the animated pose to the held one and back, round the body. The wrist leaves the skin straight
out, goes round the trunk by its front and comes straight down onto the spot, fingers open until the last part. The arm is
tested at ten places of the way and halfway between them. Where a limb would be in the body, that place is moved, wrist and
elbow, until it is not. A limb may be as deep in the body as the animation or the held arm has it. An elbow that has to hurry from one place
to the next counts too, and so does a hand that has to turn by more than 45 degrees. What is written goes the same way round as what was tested, there and back.

- **The elbow's side** is carried along the way in 64 small steps, from the start. What it is off at the end is shared out over the way, the short way
  round or, where that goes into the body, the other. Taken over from both ends at once it had no answer where the arm points the other way than
  there, and the elbow changed sides within a frame.
- **The hand** goes over joint by joint, on its forearm. Turned in space it went past the wrist's limits between two arms well within them.
- **A wrist that hardly goes anywhere** hardly leaves the skin either: the 6 cm it is lifted grow with the way it has to go, up to 30 cm.
- **Past the shoulder.** Where the wrist would go by the shoulder's joint closer than 14 cm, it makes a bow round it, in front and outside. Through the joint itself the arm turns about within a frame.
- **Which way.** Six are tried at most, with the elbow round either side. One is good that is no deeper than 1 cm past what is allowed and takes less than 0.9 s. Else the best is taken, a second less being worth 8 cm in the body.
- **Time.** Once a way is found its places are evened out, at most about a centimetre, and it is timed: as fast as it goes with neither elbow, wrist nor fingertips pushed by
  more than 16 m/s², from a stand to a stand, slower round a bend. `Seconds` is what that takes, 0.45 to 0.7 for most and up to
  about a second round the body. `Write` takes a share of that time.
- **The pace** is `Go`'s: every frame as fast as it can go from there with the ends where they are now, from the speed the hand has. Passed on evenly instead, a way whose held end moves meanwhile jerks. Turned round on
  its way, or let go, a hand slows down first, comes to a stand and goes back. `shortest` and `longest` bound the whole way's time; quicker than `Seconds` it is pushed harder.
  `hurry` lets it be pushed that many times harder altogether: 3 for a hand somebody has just clicked with (there in .29 s instead of .50 at 45 cm), 1 where it goes over by itself.

`Find` takes as many calls as it needs, and allocates nothing. From an arm at the side it makes about 180 body queries, from
a hand elsewhere on the body about 250, 3,000 at most. `Excess` says how much deeper than allowed the way still goes.
`Write` always goes along it, or along the best one so far while `Find` is still looking: a hand has to get back somehow.

## Round a shaft, into an opening

`ArmSolver` lays a hand on skin. `ArmGrasp` holds by the shape of what it holds instead: a hand round a tube, or fingers
into an opening.

```csharp
var grasp = new ArmGrasp(rig) { Regrip = true };   // one per hand
var tube = new GraspTube();

// Each frame
var frame = rig.Read(model, modelToWorld);
if (parts.Shaft is { } shaft) tube.Set(shaft, shaftModel, shaftToWorld);
else tube.Clear();
grasp.Tube(frame, tube, share, thumbToTip, clearance, own, shaftParts, seconds);   // 0 at the root, 1 at the tip
var progress = grasp.Show(frame, model, modelToWorld, seconds, clearance);
```

You can also fill the tube by hand with `Clear()` then `Add(middle, radius)` ring by ring from root to tip.
For an opening use `grasp.Finger(frame, opening, depth, deepest, inserted, clearance, own, seconds)` in place
of `Tube`. Call `Show` in every state. It writes the model through `ArmDriver`. After `Release()` keep calling
`Show` until `ArmProgress.Home`. See [Showing a grasp](posing.md#showing-a-grasp) for the full loop.

- The hand follows from a few numbers exactly. Round a tube the palm lies on it across the fingers' roots, pressed in
  1 mm, and each finger closes until it first touches the tube, measured on the tube itself, walked in 6 degree
  steps so that none passes through it: none more than 1 mm in. The thumb is opposed there (`ArmPose.Opposed`): it leaves the
  palm, closes the other way round than the fingers, and stops on the tube or, round a thin one, on the fingers. In the palm
  hold and with fingers in an opening it lies flat, beside the palm.
  In an opening the inserted fingers normally follow a straight path along the way in.
- Set `GraspOpening.Curl` in degrees to turn the ends toward the palm while keeping their mean depth.
  `CurlToward` gives the preferred direction across the opening. The arm chooses a reachable turn with clearance.
  The selected approach stays fixed. The wrist follows the depth change and compensates for the reach lost
  to the bend. Supply the current angle with the opening on both `Finger` and `Build`. The grasp in `Tell()`
  stays at its reference bend throughout. `FingerTargets` gives the corresponding joint targets for a hand
  placed by its knuckle, with two or three links. Pass zero for the third length on a two-link rig.
- For a sliding grip use `new GraspTube { Sliding = true }` on both sides. A broad knuckle that touches first can
  support the hand. The wrap carries the end radius past each end so an outer finger cannot hook around it.
  The palm follows the direction between points 3 cm either side of the contact, up to the ends of the tube.
  This keeps a single uneven ring from turning the wrist abruptly. The centre and radius still come from the contact itself.
  The collision surface for the arm still ends at the last ring. At each joint keep a bend within 0.5 mm of the
  intended pressure or at its stop. A changing radius can still open and close the fingers. Pass the previous
  pose and elapsed seconds to `Build` on the receiving side to keep the same rest across updates.
- Only the arm and the rest of the hand are searched: the way round the tube or about the way in (every 15 degrees), the
  knuckles of inserted fingers (0 to 90), and the arm's swing and collarbone, the most comfortable first.
- The hand may also lie slanted across the tube, as a fist does round a pole that points at you: 15 or 30 degrees either way
  (`GraspSetting.Slant`). Straight across comes first. A slant is tried where that finds nothing, leaves the hand deeper in a body
  than 8 mm, or goes round by more than 90 degrees from the side that was asked for. Once held the slant stays, through adjustments
  and regrips. The told turn has it in it already, so a receiver needs nothing for it. A search that goes through all of them takes
  up to 20 calls. For a planned stroke (`StrokeRange`) every slant counts from the start, up to 45 degrees.
- To leave both the angle and thumb to the solver, call `TubeFree` with the same arguments as `Tube` except for
  `thumbToTip`. It ranks both wraps together by comfort and clearance. Once held, `ThumbToTip` stays fixed
  through the stroke, including elbow adjustments. A fresh grasp after a loss can choose either way again.
  The side is the one that leaves shoulder, elbow, wrist and hand the most relaxed: the elbow near where it goes by itself, the wrist near
  straight, and the palm on the arm's own outer side, facing in as for a handshake. A shaft in front of you is taken from outside, not from
  between it and your body. `PreferredSwing` biases both the initial search
  and adjustments while held, in degrees outward. The turn and swing in `Tell()` already describe
  the resulting pose. Apply edits to the tube centres on both sides before fitting and replay.
- Set `StrokeRange` for a repeated stroke. Use shares of the fitted tube or metres of finger depth. `StrokeShares` maps the travel around the measured contact, allowing for the fitted length. The search weighs the midpoint and both extremes, and an arm that stops 15 mm short of one costs as much as an elbow swung out by 60 degrees: a relaxed arm that does most of the stroke is better than a twisted one that does all of it. It first lists every hand, by its best arm with the collarbone at rest, and then all arms of the best 24, and of the next 24 only if none of those will do: 5 calls as a rule. The held hand follows the reachable portion of the stroke, using the same wrap across reversals. After brief loss it can retry on relative movement or a cooldown.
  When taking hold, a planned grip may be 8 mm in a body past what each part may press in. If none fits, the search
  allows up to 25 mm. Placement allows another 5 mm for movement since the search. After a loss the wider search
  starts immediately and the best grip so far can be taken after a quarter of a second.
  Once the hand holds the tube, the stroke checks reach, joints and travel only. A body crossing its path can clip
  through the arm without stopping the stroke or changing the grip. `Room` keeps the clearance measured at pickup.
  Send the actual held position with the usual choices. Leave the range null for the original single-position search.
- To favour one side, call `TubeToward` with `preferredRadial` just after `thumbToTip`. It points from the tube's axis
  toward the palm in the tube's common space. Its part along the tube drops out. With no direction left the grip is neutral.
  The search and both ends of a held stroke count the shorter turn to that side. Missing by 45 degrees costs as much as
  swinging the elbow 90 degrees. Changing sides while held keeps the usual speeds. Only the chosen angle goes into `Tell()`.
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
2. Within a grip the way round changes by at most 90 degrees a second, the swing by 120, the collarbone by 30, a finger's bend by 240,
   and they start and stop softly. A frame counts for a tenth of a second at most. Only a finger that would be in the tube opens at once.
3. Staying out of the body is a price, not a condition: a limb 12 mm in it costs twice what an elbow swung
   out 90 degrees does, more and more for every one further, and something for the first millimetre, so that a clear arm wins where one is near.
   The grasp is never let go for it. `Room` is negative by how deep the arm is.

The choices go toward a goal: each frame one neighbour of it, the smallest steps first, is weighed against it, at either end of the
stroke made in the last 15 to 30 seconds in turn, so that they need not change within a stroke, not even within one of 6 seconds. It has to
be better by a margin. An ordinary held frame asks about 35 questions round a tube.

For a sliding tube, a failed pickup at the requested section and the middle also tries a nearby section on
either side, up to 5 cm or a quarter of the tube away. All the usual clearance checks apply. The elbow keeps
a reachable middle when comparing the ends. A one-second pause within 0.5 mm clears the old stroke range so a
resting hand can settle at the requested section.

With `Regrip` enabled, when `Room` falls below −30 mm the hand searches again while still held. The search
gets the usual query budget in addition to following the stroke. It checks the winner again before changing
grips. The solved `Pose` can change at once. `Show` eases the arm over even while the state stays `Held`.

`grasp.Tell()` gives the choices, the fingers and how the hand lies on what it holds. `ArmGrasp.Build(rig, frame, tube, share, told)`
(or with the opening and depth) makes the same hand on a rig of bones alone, to a thousandth of a millimetre, at whatever
place the stroke has there. Round a tube the told fingers follow its girth from where they were told for (`Along`): they
close or open by as much as that rig wraps them differently there, so its own guess of a finger's thickness cancels out.
Along a stroke they stay within 0.03 degrees of the sender's own, where unchanged they were 2 to 5 off.

On the made-up body, strokes of 11 cm twice a second, once in 6 seconds, on a tube that sways or thrusts 3 cm, with the body coming in 2 cm
and going out again, and with all of it at once: held every frame and at the ask wherever the joints allow it. By its own choices the wrist
moves 1 mm a frame at most at 60 frames a second, 1.6 at 24. With the body still, an arm that can be clear is clear a second or two after the
strokes begin. With it moving the arm is 4 to 18 mm in it at the lowest, and at a twentieth of your own shaft, with the hand itself in the
belly, up to 48. A frame costs 0.17 to 0.35 ms with other programs busy, and allocates nothing. A search takes 1 to 6 calls, up to 40 where no arm is clear.
A refused grasp tries again after a second, or at once when the ask moves 2 cm. Turning the preferred side leaves the wait
alone. The retry uses the latest side and keeps reporting `Refused` until the hand takes hold. On a shaft pointing at you the thumb
toward its root needs the palm up, past that body's joints. Low on the front of the hips that body reaches no opening without leaning: the arm would lie in it.

## Tests

`ArmTests` in the suite uses a made-up body, `grasptests` its grasps alone, `stroketests` the planned strokes among them in a few seconds, and `stilltests` its hands at rest. The rest needs game data that is not in the repository:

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
dotnet run --project Ape.Tests -c Release -- toward <recording> [cm|own]
dotnet run --project Ape.Tests -c Release -- sway <recording> [cm] [frames]
dotnet run --project Ape.Tests -c Release -- still <recording> [right|left]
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

`grip` measures how far palm and fingers of every held hand are from the mesh, on the holder's own body or on somebody so many centimetres ahead, and counts the hands that lie cleanly:
the palm not more than 3 mm off nor 5 mm in, no finger deeper than 3 mm, and four fingers at the skin. `way` goes to held hands from the animated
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

`toward` clicks on the front of a second body, or on the holder's own, and tells how each spot is answered: by the arm as it is, with a lean, with the fingertips, or not at all, how far off the
spot the hand ends up, and how long the search takes.

`sway` leaves hands on the front of a second body 45 and 65 cm ahead, once with both only breathing and once with them shifting about too, and tells how restless they
are: how often a minute one goes over to another arm, is lost, or moves more than 12 mm in a frame, how far the elbows travel, how far off the spot the hands are, and how far over the skin. It checks
nothing. Any change to how a hand is held is worth a look at it: what helps a dragged hand can make a resting one fidget.

`still` leaves hands all over the own body while an emote rolls its hips, thighs and spine, not at all, half and in full, and tells how much each of them moves on the skin that carries
it. On the first body, dancing, the fingers went from 22 degrees a second to 1.2 on the left hand and from 15 to 0.5 on the right by resting, and from 100 and 32 changes to another arm to 8 and 6.
The palm lies up to 6 mm deeper for it. What the elbow still does is the body carrying the arm.
