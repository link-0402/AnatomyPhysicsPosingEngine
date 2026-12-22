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

## Tests

`readertests` runs on made-up files, damaged ones included. `reader <folder>` reads real characters kept outside the
repository, as they hold game meshes: all 18 races in smallclothes, in men's gloves
and shoes, and one modded character. It checks the labels and the solid, and measures how well the wrists of separate
models meet (0.02 mm at most in vanilla) and how well the race file takes one race's bones onto another's (under 1 mm).

The race file is wrong for a Hyur man's models on Roegadyn and Hrothgar men (30 mm) and Lalafell (15 mm). The file's own
numbers are off, not the reading. The game has models of their own for these races and doesn't need them.
