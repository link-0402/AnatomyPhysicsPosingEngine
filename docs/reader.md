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
one with 200,000 vertices; surface and clearance take 15 ms and about 300 ms. A second read with one changed glove reads
one file. A mod's file is read again once its size or write time has changed.

## In the game

`LinkIk.Game` fills these records from a drawn character and gives its live pose. It is the only project here that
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

`CharacterCapture` has the parts for doing it otherwise: `Copy`, `Signature` and `Pose`. A copy takes a third of a
millisecond, and a few when there are files Penumbra has to be asked about.

## What the caller gives

- **Race**: the skeleton's, 801 for a Miqo'te woman.
- **Skeletons**: the partial skeletons in their reference pose, the body's first. They become one list of bones by name.
  A bone several of them have is taken from the first.
- **Models**: per model the file the game loaded (a path on disk, or in the game's files), the game path it was asked for
  as, and the masks of enabled attributes and shapes. Set `Hidden` for gear that another piece hides: the game keeps such
  models loaded.
- **RaceFile**: the `human.pbd` the character's collection serves. Skeleton mods replace it.

## What comes out

`Rest` and `Normals` in the character's own reference pose, metres. Models made for another race are reshaped as the game
does it, the oldest race's step first. Up to eight bones a vertex, weights adding up to 255. `Meshes` says for each run of
vertices which file and material it came from.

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
## Tests

`readertests` runs on made-up files, damaged ones included. `reader <folder>` reads real characters kept outside the
repository, as they hold game meshes: all 18 races in smallclothes, in men's gloves
and shoes, and one modded character. It checks the labels and the solid, and measures how well the wrists of separate
models meet (0.02 mm at most in vanilla) and how well the race file takes one race's bones onto another's (under 1 mm).

The race file is wrong for a Hyur man's models on Roegadyn and Hrothgar men (30 mm) and Lalafell (15 mm). The file's own
numbers are off, not the reading. The game has models of their own for these races and doesn't need them.
