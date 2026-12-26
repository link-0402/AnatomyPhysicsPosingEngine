# Reading a body

A character's whole visible surface from the model files the game loaded: skin, clothes, hair, face, tail, each vertex
with its bones and with labels for what and where it is. Nothing is left out because of what it would be used for.

```csharp
var reader = new BodyReader(path => ReadFromTheGame(path));   // one per plugin, keeps the files it read

// On a background thread, with plain data copied from the game:
var body = reader.Read(new CharacterInput(801, skeletons, models, raceFile));
var surface = body.Surface();                                 // to pick and land on, see surface.md
var solid = body.Clearance(surface);                          // to stay out of, see clearance.md. Null: nothing solid

var spot = BodySpot.On(body, surface, triangle, bary);        // where the surface was picked, lasts
var (at, facing) = spot.At(model);                            // each frame, bones in model space, in body.Bones' order
spot = spot.Rebind(newBody);                                  // after a change of clothes, null if the place is gone
```

`Read` may run on any thread but not the game's own. It takes 2 to 5 ms for a vanilla outfit and about 20 ms for a modded
one with 200,000 vertices. Surface and clearance take 15 ms and about 300 ms. A second read with one changed glove reads
one file. A reader keeps up to 32 MiB of decoded files, including up to 2 MiB of race files, dropping the longest unused
first. A file still held by a caller can be reused even then. `Measure` keeps only race files. It reuses buffers for disk
reads, the drawn triangles, mapping bones and measuring. Decoded models have their own arrays so other callers can use them.

## One outfit for several uses

On a worker, give `reader.Open` an `OutfitInput` with the race, the partial skeletons and the slots in order,
and optionally the race file. Each `CapturedPartial` carries the partial's number in the draw object. Start with
the body at 0 and keep gaps. A `ModelSlot` holds the slot number and the usual `ModelInput`. Give it `MadeFor`
when the path doesn't say which race the model was made for.

```csharp
var outfit = reader.Open(new(801, partials, slots, raceFile));
foreach (var slot in outfit.Slots.Span)
    foreach (var mesh in slot.Meshes.Span) {
        if (mesh.Drawn.Hidden) continue;
        var vertices = mesh.Vertices.Span;
        // For vertex v, mesh.Drawn.OriginalVertices.Span[v] indexes mesh.Source.Positions.
    }
var measures = outfit.Measures;
var body = outfit.Body;
```

A hidden slot keeps its number and has no meshes. Two slots can use the same file with different masks.
The low-poly body `b0003` has bound meshes for point readers. The visible body, measures and hits leave it out.
Each bound vertex has a rest position and normal in the wearer's race. Take `Count` entries of `mesh.Influences`
from `FirstInfluence`. Bones the skeleton lacks leave their weight to the others, in file order. Each influence's
`Slot` still indexes the original vertex's weights. A rigid mesh has no influences here and follows the root in
the body. `outfit.Rest` gives the skin transforms in `outfit.Bones` order, with extra chains attached to the nearest
body bone. For measuring and posing, `Bone.Reference` keeps each partial's own reference matrix.

Keep the outfit while using its skin. Equal requests on the same reader share the binding and its revision as
long as it is alive and its files haven't changed. Missing files are tried again on the next request.
Keep `outfit.Body` while inspecting it. The outfit shares a live body and keeps the measures after the
body goes. Another inspection projects the same bound meshes again and reuses the shape and parts.
Keeping just the measures lets the binding go. For measures alone, `reader.Measure` uses temporary buffers throughout.

## In the game

`Ape.Game` fills these records from a drawn character and gives its live pose. It is the only project here that
touches the game, and it finds Dalamud by path. Penumbra is asked over IPC and may be missing.

```csharp
var capture = new CharacterCapture(plugin, data, log);        // one per plugin
var live = new LiveBody(capture);                             // one per character followed

// Each frame, on the frame thread, with the character's address of that frame:
if (live.Update(address)) {
    var (at, facing) = spot.At(live.Pose.Bones);              // model space
    var world = Vector3.Transform(at, live.Pose.World);
}
```

`LiveBody` looks twice a second whether the clothes, race or skeletons changed, reads the new body and its surface in the
background and swaps both at once. Spots and clearance made from the old body belong to it: `Rebind` them when `Body` is
another object. The old body is used until then, as long as the skeleton is still its own. Another address starts over.
`Failure` says why a read threw. A read that threw, missed a file or got no answer from Penumbra is tried again up to
three times, ten seconds apart.

`Update` is false while the character isn't drawn, is being redrawn, has a new skeleton whose body isn't read yet, or
isn't a person. A model file overwritten in place under the same name isn't noticed, and neither is a mod that changes
only the race file: call `ReadAgain` for those, on Penumbra's redraw event for example.

The pose is what the game holds at that moment. At the framework update and the UI draw it has physics and Customize+ in
it. In a hook on the bone update Customize+ hasn't run yet: put its change on yourself there. The picture is a frame late:
what is drawn over it from the UI draw needs the bones of the UI draw before, with the camera of now.

A `LiveBody` keeps 1 to 14 MB. For more than a few people there is `LiveCrowd`, below.
Changing draws or calling `ReadAgain` while a read is running discards that worker's answer, even for the same file names.

`CharacterCapture` has the parts for doing it otherwise: `Copy`, `Signature` and `Pose`. A copy takes a third of a
millisecond, and a few when there are files Penumbra has to be asked about.

### Following an outfit

On the frame thread, `capture.Snapshot(address)` copies a draw without asking Penumbra. It also works in group
pose and on minions, with no animation required. A missing body skeleton or no loaded files gives null. Keep
each slot in order, even a hidden slot or a file used twice. Add game paths and the race file when known.

```csharp
// On a worker, with the snapshot and any path answers for that draw
var slots = Array.ConvertAll(draw.Slots, s => new ModelSlot(s.Slot,
    new(s.File, GamePathFor(s), s.Attributes, s.Shapes, s.Hidden)));
var outfit = capture.Reader.Open(new(draw.Race, draw.Partials, slots, raceFile));
var pose = new LivePose(outfit, draw);

// Each frame, on the frame thread
if (capture.Pose(address, outfit, pose))
    Use(pose.Bones, pose.World);
```

`DrawSignature(address)` gives the snapshot's signature without making a copy, or zero while unavailable.
It distinguishes occupants, draw objects, model handles and partial skeletons. A file overwritten in place
still needs explicit invalidation. Two copies of a character can share an outfit. Give each its own pose.
Preparing it checks the slots, partial numbers and local references against the binding. Each update checks
the draw and the live skeleton before writing. Call once a frame. Pose skips the first frame with animation
controls, which can still show the bind pose. If the same draw has a readable pose for a second without
controls, Pose accepts it. A redraw or an unreadable pose resets the wait. A failed update leaves the last
matrices intact.

## Many people

`LiveCrowd` keeps the measures of everybody around (`Shape` and `Parts`, below) without their bodies. It is made for 48
people, all dressed differently and all in use. By itself it takes its own copies from the game.

```csharp
var crowd = new LiveCrowd(capture);                           // one per plugin, Dispose it with the plugin

// Once a frame, with everybody of interest that exists in it, the most important first:
crowd.Update(addresses);
// Then for whoever is in use this frame, once each:
if (crowd.Pose(address) is { Measures: { } body } person) {
    var (middle, radius) = body.Shape.Breast(left: true)!.At(person.Pose.Bones);
}
```

`BodyMeasures` has the race, the bones with their rest places, `Shape`, `Parts`, `Problems` and which bones the spots need
(`Needed`). It holds nothing of the body, so there is nothing to pick on and no `Rebind`. `reader.Measure(input)` and
`body.Measures()` give the same without a crowd.

- **Reading**: one person at a time on one thread below normal priority, in the order `Update` got them, once what they wear
  has stayed the same for 100 ms. The thread ends after two seconds without work and lets go of its buffers.
- **Results are kept by what is worn**, the signature and the race file, for 96 outfits, the longest unused out first. Who
  changes back, leaves and returns or wears the same as another isn't read. The old measures stay until the new ones are there.
  Retries and `ReadAgain` are as with `LiveBody`. The same files that Penumbra serves two people as something else count as
  the same.
- **A file overwritten in place or another race file is noticed at the next redraw**, or when somebody puts the outfit on:
  the reading thread then looks at the files' size and time, and reads again only if one differs. Without a redraw it isn't.
- **On the game's thread** each `Update` looks at or copies one person. So everybody is looked at about once a second, and a
  redraw first. Somebody not named for two seconds is forgotten.
- **`Pose` reads only the bones needed**, about 60 of 270. `BodyMeasures.NeededBy(spots)` says which some spots need: hand that
  array over, kept, to read fewer. All others in `Pose.Bones` hold anything, also ones a caller looks up by name.
- **`Times`** has the milliseconds of the last frame, with Penumbra's answers apart.
- **A surface to hit** ([surface.md](surface.md#something-flying-against-a-body)) is made only for whom it is asked, with `WantHits(address)` each frame after
  `Update`, and is then in `LivePerson.Hits`. Somebody not measured yet gets both from one reading. For somebody measured the body is built again for the
  surface alone, reusing any models still alive. `Measures` stays the same object, and whoever isn't measured yet goes first. Everybody in the same clothes
  has the same one. Ten seconds after the last call it is let go of.
- **`Hits` always fits `Measures`**: the same bones in the same order. In a change of clothes both old ones stay until the new ones are there, and known clothes
  whose surface isn't made yet have none for a moment. `Pose` reads the measures' bones only: hand it those and `Hits.Bones` in one array, kept for as long as
  both objects are the same.
- **A surface that can't be made** is tried three times more, ten seconds apart, and again after a redraw. `HitsFailure` says why; the measures aren't touched. One
  of a body that wasn't read whole is used until a better try. When a mod's file was replaced since the measuring, both are read anew.

```csharp
crowd.WantHits(address);
if (crowd.Pose(address, bones) is { Hits: { } surface } person) {  // bones: person.Measures.Needed and surface.Bones together
    hits.Set(surface, person.Pose.Bones);
}
```

In one run of `crowd` on 48 real characters outside the game, the modded ones first, the reader took 5.7 s to measure
everyone. It allocated 10.7 MiB per person on average, up from about 6 MiB before decoded models had their own arrays.
After releasing the buffers, all the measures and poses together with the reader took 7.3 MiB, including 1.93 MiB of
race files. Reading the bones needed and 827 spots took 0.12 ms a frame at the median, with no allocations in 2,000
frames. A copy from the game and Penumbra's answers come on top.

### Sharing a plugin's outfits

Use `new LiveCrowd(capture, source)` when the plugin already follows outfits. Implement `IOutfitSource` with
two immediate calls on the frame thread. The crowd uses the same worker, priority and expiry as above.
It never copies models or asks for paths in this mode.

- `Current(address)` returns `default` while undrawn. Start with `new OutfitVersion(draw, files)`.
  Give each occupant and draw its own nonzero `Draw`, changing it even on a redraw at the same address.
  Use the same `Files` for the same file versions across draws. Change it when a file is replaced under
  the same path, including the race file. Pending requests have zero `Content` and stay separate by draw.
- `Acquire(address, hits)` requests a measurement, with a surface if `hits` is true. Return
  `OutfitAnswer.Pending` while preparing. The next person can go first and this one can be asked again
  next frame. `OutfitAnswer.Failed(version, reason)` uses the ordinary retry delay.
- For a skin in use, return `OutfitAnswer.Ready(version, outfit)`. The job keeps its own reference.
  Measures, late hits and an inspector using `outfit.Body` share that binding. Without a live inspector
  body the worker projects into its reusable buffers for the duration of the request.
- For measures alone, make the answer once on a worker with `capture.Reader.PrepareMeasures(version, input)`.
  This copies the resolved slots and skeletons. Keep that answer for a later request. The reading thread uses
  an existing binding if one is alive, otherwise it binds in temporary buffers. After measuring, only the
  measures and pose map stay in the crowd. Later hits can bind again from the same copy.

Once ready, return the answer's `Version` from `Current`, even after letting the skin go. APE computes
`Content` from the race, partial skeletons and their reference transforms, ordered slots, masks, hidden
gear, resolved paths and `Files`. Actor scale comes from the live pose. Draws with the same content get
known measures immediately. The crowd checks the version on acquisition and again before publication.
A mismatch shows in `Failure` until the next pending or matching answer. If the live race or skeleton
doesn't fit the prepared map, `Pose` returns null and sets `Failure` on that draw alone.
On the same draw the old measures, pose map and requested surface stay until replaced, including during
`ReadAgain`. The source owns file invalidation. Disposing the crowd drops queued and completed jobs.
A running job finishes unseen and lets go of its buffers.

## A model before it is worn

`reader.OpenModel(file)` opens the highest detail of a V5 or V6 file. `Read`, `Measure` and `OpenModel` share one
decode per live file, even when they start together or ask for different masks. A rooted path names a disk file.
For other names the reader calls the game's file delegate with the original name. Game paths ignore case and slash
direction in the file list. A key without slashes, such as `"0"`, is used as given.

The reader checks a disk file's length and write time. Call `reader.Invalidate(file)` for a replacement with the same
stamp or a change behind a game path. `reader.Forget()` drops all files. Both invalidate reads in progress and leave
models already handed out alone. If a file changes during a read, the reader immediately tries the new revision,
up to three attempts in all. `OpenModel` throws on failure. A body can still be read without the file and reports
the problem. A mesh declared with no vertices or no indices leaves the body whole.

For bytes already in hand use `DecodedModel.Read(bytes)` directly. `Meshes` includes hidden parts, rigid
meshes and spare vertices. For vertex `v`, read `Slots` bytes of `Weights` and `Indices` starting at `v * Slots`.
Weights are out of 255. Indices go through the mesh's `Palette` into the model's `AllBones`. A rigid mesh has
zero slots and may still have a palette. Allow for missing bones and short palettes on damaged files.
An empty bone table leaves the body whole. Weighted triangles that follow no bone still drop out.

```csharp
var model = reader.OpenModel(file);
foreach (var mesh in model.Meshes.Span) {
    var view = mesh.View(new ModelMask(attributes, shapes));
    if (view.Hidden) continue;
    // For vertex v of the view, mesh.Positions.Span[view.OriginalVertices.Span[v]] is its place in the file.
}
```

`View()` keeps all vertices and the original corners. With a mask, a part needs every one of its attribute bits on.
If the enabled parts show no corners, `Hidden` is true even when a part with zero length is enabled.
Bit n names `model.Attributes.Span[n]`. The last enabled shape to replace a corner wins. `Corners` indexes the
view's vertices in file order. `FirstPart` gives the first shown part using each vertex, or -1 without a part.
Read its mask from `mesh.Parts.Span[part].Attributes`. A short file can leave vertices without triangles, an
incomplete triangle or a corner of -1 for a missing vertex.

`Open` accepts V5 and V6. `Read` and `Measure` on `CharacterInput` still take V6 only. The body keeps whole
triangles, puts rigid meshes on the root and reports a damaged visible mesh in `Problems` while keeping the others.

## What the caller gives

- **Race**: the skeleton's, 801 for a Miqo'te woman.
- **Skeletons**: the partial skeletons in their reference pose, the body's first. They become one list of bones by name.
  A bone several of them have is taken from the first.
- **Models**: per model the file the game loaded (a path on disk, or in the game's files), the game path it was asked for
  as, and the masks of enabled attributes and shapes. Set `Hidden` for gear that another piece hides: the game keeps such
  models loaded.
- **RaceFile**: the `human.pbd` the character's collection serves. Skeleton mods replace it.

## What comes out

`Rest` and `Normals` in the character's own reference pose, metres. The reader reshapes models made for an ancestor
race, oldest step first. It leaves a bone out of the reshape if [the wearer's step skips it](races.md).
Up to eight bones a vertex, weights adding up to 255. `Meshes` says for each run of vertices which file and material it came from.

`Problems` is for a person to read: files that are missing, damaged or in the format from before Dawntrail, models whose
name doesn't say their race, a race the race file lacks, bones the skeleton lacks, triangles left out because they follow
no bone or lie over 20 m away. `Read` throws only for a character without a skeleton. The rest of the body is still there. Look at it before trusting
that a place is bare.

Never drawn and so not in the body: hidden gear, parts whose attribute is off, and the low-poly body `b0003`. Its name is
the only safe sign: the Roegadyn's real body has edges as long as it does.

## Labels

They describe the surface and never decide what is in it.

- **Cover**, per mesh, from the material's name: skin, cloth, nails, fur, hair, lashes (with brows and face paint), eyes,
  mouth, accessory. A name that says nothing is cloth, so a mod that names its skin freely shows up as cloth.
- **Area**, per vertex: the one most of its weight is on, all bones of an area together. A bone the table doesn't know
  counts for the one it hangs from. Breasts, butt and groin have bones that never carry much over half of a vertex, so
  they win from a quarter. Vanilla bodies have no bones for butt and groin: there both are hips.
- **Side**, from the bone's name.

## Spots

The surface is thinned, so its triangles are not the body's: hand over the surface with a triangle picked on it.

A `BodySpot` holds its bones by name and moves exactly as the skin under it. `Rebind` carries it over by those bones and
then takes the nearest place facing the same way within 3 cm, on the same cover if there is one.

## Hands

`body.Hand(left)` measures a hand once and keeps it: call it on a background thread the first time (some milliseconds).
`AtRest` has two tapered limbs a finger, index first and thumb last, up to the second joint and from there to the tip.
`Bones` says which bone each goes with, `PalmAtRest` where the palm's skin runs from heel to knuckles.

A finger ends at its skin: long nails are left out. Skin counts where it goes all the way round the finger, and the glove
with it where it doesn't. A finger with no mesh at all gets an average build. The palm leaves out the ball of the thumb,
which gives way, and its heel is never deeper than on the game's bare hands: more is a sleeve's cuff.

A finger is one round limb a part, as thick as from front to back. Where a glove is thicker than wide, the limb stands 3 to
8 mm out at the sides. The palm reads about 2 mm deep, on Roegadyn and Hrothgar men 4 to 7.

## Shape

`body.Shape()` measures the build once at rest and keeps it: call it on a background thread the first time (up to about
0.15 s). What it gives are spots and balls that go with the live bones, so they follow the pose, Customize+, the bust slider
and physics without measuring again. All of them together take about 0.02 ms a frame and make no garbage.

```csharp
var shape = body.Shape();
var (middle, radius) = shape.Breast(left: true)!.At(model);   // each frame, bones in model space, in body.Bones' order
var (side, facing) = shape.Waist!.Left.At(model);
```

- **Limbs**: upper arm, forearm, thigh and shin as cuts square to the bone, at 10, 25, 40, 55, 70 and 85 % of it. A cut the
  skin doesn't go round, near the armpit or the crotch, is left out. With fewer than three the limb isn't there.
- **Torso**: cuts square to the spine, from above the crotch up to the topmost spine bone. `Waist` is the narrowest between
  hips and ribs, `Hips` the widest below it, which on most bodies is the lowest cut. Under a skirt or dress that hides one of
  them it is null.
- A **cut** has four spots, straight out from its middle. At the hips `Back` lies between the cheeks and at the chest `Front`
  between the breasts, but `Width` and `Depth` are the whole cut's.
- **Shoulder**: the skin straight over the joint.
- **Neck**: one cut, a fifth of the way from the neck's bone to the head's. Only skin counts: over a collar it is taken higher,
  up to a third of the way. Under a higher one it is null.
- **Breast** and **butt**: the ball that lies closest to the skin that is mostly the part's own (least squares, by area; what
  both sides' bones carry about alike, such as a neck cloth in front of both breasts, is neither's), and
  the front of the part. A breast's front is the middle of the outer 3 %, or the skin of the nipple's own bone. A cheek is
  nearly flat, so a free ball would be 10 to 13 cm in radius and reach past the body's middle: it is half the hips wide at
  most, and its front is straight behind its middle. The ball's middle lies inside and can't be found again on another body
  with `Rebind`: measure that one. Its size grows with the bones that carry it. A body without butt bones, as all vanilla
  ones, has its cheeks found by their place: the back of the hips and the top of the thighs, each side.
- **Nipple**: where bare skin stands out the most over the ring of skin 8 to 14 mm round it. It has to be 3 mm at least and 1.3
  times the next best place's; real ones are 3.5 to 6.7 mm. It is looked for within 35 mm of the breast's front. Without a breast
  the search on that side of the chest starts at the ribs. If the search would end below them, it returns null.
  Null on most of the game's own chests, which are smooth, where the skin ends beside it, and under cloth, even if the
  whole skin is there below it. A piercing doesn't count as cloth over it. `Breast.Front` stays what it was, up to 11 mm away.

`On` says what a measure rests on. Skin counts where it goes all the way round, whatever is worn over it. Where it doesn't,
`Cloth`: the innermost piece of cloth that goes round, with the skin beside it, so a belt, a cuff or a long top doesn't count
as long as it is a piece of its own. A wide sleeve with no skin under it measures as wide as it is. Skirts, tails, hair, fur,
nails, accessories and what follows a bone the reader doesn't know are never counted.

`Missing` says what couldn't be measured and why. Neck, breasts, nipples and butt are never measured on Lalafell and children (xx04). The
game's men have no skin that goes with the breast bones, so they have no breasts here.

Checked on 48 bodies against exact cuts and fits made another way: every spot on the skin within 3 mm, breasts within 1 to 3 mm
in radius on most, a cheek's front within 5 mm of where a modded body goes furthest back. Instant Edit's physics fit gives the
same breasts within 2 mm on modded bodies, larger ones on vanilla women (flat chest counts with them there), and
butts 15 to 20 mm smaller that stand out behind the cheek: the best place lies outside the range it searches.

## Parts

`body.Parts()` measures the openings, shaft, testicles, tail, ears, lips and tongue, once at rest as `Shape` does: a background thread the first
time (10 to 150 ms), and afterwards about 0.01 ms a frame for all of it, without garbage. The skeleton says nothing about
what a body has: every IVCS skeleton has shaft bones and some races without a tail have tail bones. Only skin that goes with
the bones counts. What isn't there is null, and `Missing` says why. Nothing here is ever measured on Lalafell and children
(xx04).

```csharp
var parts = body.Parts();
var (at, radius) = parts.Tail!.Rings[3].At(model);            // each frame, bones in model space, in body.Bones' order
float half = parts.Front!.HalfWidth(model, at, way);          // how far its sides stand off that line now
```

- A **tube** (`Shaft`, `Tail`, `Ear`, `Tongue`) is a part along a row of bones. It is cut square to the bones' line four times a bone,
  and past the last bone to where the skin ends; an ear on one bone six times. A ring has the middle of its cut and the mean
  distance from there, both by length, so few or uneven corners don't matter. Fur that stands out in cards counts by its
  length too: a Miqo'te's tail reads 21 mm, between its body (about 19) and the ends of the cards (about 36). Where the skin isn't closed
  because the part goes over into the body there is no ring: a shaft's and an Elezen ear's first one can lie well past
  `Along` 0. `Tip` is the furthest skin along the last bone's way. `Run` is how far it is along the bones' line, so a ring lies
  `Along` times `Run` from the first bone.
- A shaft's **`Root`** is where it leaves the body: the cut nearest the first bone that its own skin still goes at least half round, a
  ring of its own beside `Rings`. Its middle and radius are the circle's through that skin, since the middle of an open cut leans to
  its closed side. Null when the rings begin at the first bone, and for every other part.
- The **shaft** is on the row of bones that carries more skin, `ShaftSoft` when that is the soft one. It needs skin. Cloth on
  the same bones counts only as its end piece: if it goes round the line where the skin doesn't, and mostly there. Clothes go
  round further out than the skin all along, and a piercing goes round nothing. `On` is `Cloth` when there is an end piece.
- The **tail** has to be a tail model's. **Ears** are found wherever they lie: a Miqo'te's in the hair's model with a small
  part in the face, a Viera's in one of their own, an Elezen's in the face. Other races have none of their own bones.
- The **tongue** is the face's, from where it leaves the bottom of the mouth to its tip: 42 to 80 mm long. It is flat, so its radius
  (8 to 16 mm) is more than half its thickness. Null when it is wider than long.
- A **testicle** is a ball like a breast, on the skin its own bones carry. That skin has to lie on the ball and go round at least 30 % of
  it: other bodies hang a flat patch on these bones, or trousers. Not measured in clothes.
- An **opening** is no hole in the mesh. Weights say roughly where it is: the middle of the skin its bone carries at least three
  quarters as much of as at its peak, by area. That can lie a centimetre beside it, so the body is cut down its middle there, and a
  disc of 20 mm radius rolled along the outside of the cut. Where it doesn't get in, at least 3 mm deep, the skin goes in:
  `Spot` is halfway between the two places the disc rests on, and not on the skin. Without such a fold it is the middle of the
  bone's skin. `Inner` is the middle between the canal's walls at three quarters of its depth: from `Spot` to there is the way it
  runs. Null when it goes in less than 10 mm. `Into(bones)` is the way in for any opening, posed: along the canal, and where `Inner`
  is null straight in, against the way the skin round the mouth faces. In a cleft that narrows slowly the mouth is the cleft's (Hrothgar rear: about 2 cm outside its end). `Left` and `Right`
  have up to 24 spots on the skin its side bones carry (three quarters of each side's peak), each for as much skin as the
  others. `HalfWidth` takes of each side the distance a fifth of the spots are nearer than, within 3 cm along the line and
  7 cm off it, and the mean of both. NaN: under four spots on a side. Sides
  more than 4 cm apart at rest are a wide patch some body hangs on those bones, and no opening.
- The **clit** is the middle of the skin its bone carries at least three quarters as much of as at its peak. Only beside a measured front
  opening, in front of it, at most 6 cm away and 15 mm in reach: elsewhere a coat or half the groin hangs on that bone.
- **Lips** are looked for on what is seen first from the front: the face runs on into the mouth, and its teeth are often skin by
  their name. `Upper` and `Lower` are the middle of the skin each lip's bones carry at least half of, in the middle third of
  the mouth. The corners are where both lips' bones hold the skin alike. `Middle` is at the height where the lips meet, as far
  forward as they are, and isn't on the skin. Beards and brows don't count. `Back` is the back of the mouth, where the tongue is
  rooted (`j_f_bero_01` at rest): the inside runs straight back to there, 52 to 100 mm behind the lips. It goes with the head
  alone, however the mouth opens or the tongue moves, and is null on a face without a tongue's bone.

## Tests

`readertests` runs on made-up files, damaged ones included. It checks the exact output for a model worn with
different masks and shapes, including a broken mesh hidden by its attribute. It also checks concurrent reads, retries
and replacing a file while it is being read. Made-up draws check slot visibility, gaps in the partials, group
pose copies, replacement and the allocations of the frame checks. `crowdtests` covers eviction and which files stay alive.

`readertests <root>` adds the 54 outfits in `reader`, `reader-builds` and `reader-tops` under that folder. The drawn
meshes, body and both ways of measuring it must match the results from before the reader was split to the bit.
For these outfits and three made-up cases it also checks the exact hit surface and the first touch on 120 paths
from the front. It makes the surface from the body, together with the measures and on its own after measuring.
It asks a shared outfit for hits first, then checks the measures and body against the same references.
The copied input for a measurement alone must give those same measures and hits too.

`reader <folder>` reads real characters kept outside the
repository, as they hold game meshes: all 18 races in smallclothes, in men's gloves
and shoes, and one modded character. It checks the labels and the solid, and measures how well the wrists of separate
models meet (0.02 mm at most in vanilla) and how well the race file takes one race's bones onto another's.
`races <folder>` uses the same cases to [compare the possible moves for missing bones](races.md).

`shapetests` measures made-up bodies of known build, `shape <folder>` the real ones: one line a body with the sizes. It fails
when a limb, a woman's breast or a cheek is missing, the torso has a hole, the waist isn't narrower than the hips (Lalafell
aside), a cheek's front lies near the body's middle, left and right differ by over 3 mm on the game's own bodies, or a spot is
off the mesh or faces in. A grown body needs a neck, and nipples have to be there on the bare chests and nowhere else. A second folder has 11 more: body mods of other sizes, men, a coat, a skirt.
A third has one body in six of the game's tops.

`crowdtests` measures made-up bodies the light way and runs `LiveCrowd`'s rules on a made-up game. It checks
pending requests, failure and retry, late surfaces, shared clothes, redraw during a job, file changes and disposal.
`crowd <folder>...` compares both
ways on the real ones to the bit and measures a crowd. `crowddigest <folder>...` prints a number for everything read, to compare
two versions of the library.

`partstests` and `parts <folder>` do the same for the parts. It fails when one of the game's own bodies lacks the tail or ears
its race has or has one it hasn't, a woman has a shaft, one that goes over into the body has no root, a face no lips, left and right ears differ by over 2 mm on the game's own
bodies, a face with a tongue's bones has no tongue, testicles or a clit are missing on the bodies that have them or found on others, a spot is off the mesh or faces in, the lips aren't in order from top to bottom, the corners not left and right of them, or the back of the mouth not
straight in from them.
