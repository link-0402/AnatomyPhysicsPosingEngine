# APE: Anatomy, Physics & Posing Engine

Reads and measures characters' bodies, keeps hands and limbs on them instead of in them, and solves poses a person could make.
Physics is planned (hair against the body), not built yet.

A C# library, shared by the plugins that need it as a git submodule with a `ProjectReference`, the way LinkUi is. Two
projects: `Ape` is pure (`System.Numerics` only: no Dalamud, no game types), and `Ape.Game` is the only part that
touches the game.

## What it holds

- **The solver core.** Exact two-bone arm maths with the collarbone, the hand's turn on the skin and the elbow
  solved together. Joint limits and the body are hard limits; a preference only chooses among poses that pass.
  The pose that is checked is the pose that is returned, and it is applied once. See [docs/arm.md](docs/arm.md).
- **The limit model.** One definition of a valid arm pose, used by solver, tests and callers alike.
- **Two interfaces to the caller's skin system.** *Body clearance* (is this part of the arm clear of the body,
  by how much, how sure) and *contact* (where is the spot now, which way does the skin face, what is next to
  it). The library knows nothing of triangles, capsules or point clouds beyond the providers it ships.
- **Body providers** behind the clearance interface: points on the skin posed with its own weights (the live
  test), a surface with proven bounds, and capsules. See [docs/clearance.md](docs/clearance.md).
- **The skin as a surface**, for picking a spot and landing a hand on it: the triangle under the cursor, the
  nearest skin, the skin round a spot, seating the hand. See [docs/surface.md](docs/surface.md).
- **The body reader**: a character's whole surface from its model files, with bones, labels and lasting spots. It feeds
  the surface and the clearance. See [docs/reader.md](docs/reader.md).
- **The game side** (`Ape.Game`): copies a drawn character for the body reader, follows its changes and gives its live
  pose, of one with the whole body or of a crowd with only what was measured. See [docs/reader.md](docs/reader.md#in-the-game).
- **The posing solvers**, for an editor: a hand, elbow, foot, hips, head or any bone dragged or turned by hand on a still pose. And the
  arm for a hand that is put somewhere on a live body.
  See [docs/posing.md](docs/posing.md).
- **A hold between two bodies** (`Ape.Holding`): somebody held by the throat, both posed whole for a frame, the hands on the neck and the
  other one's hands on the arm. See [docs/holding.md](docs/holding.md).
- **Fixtures.** A recording format (rig, mesh, weights once; bones and hand records per frame), its loader, an
  offline reference measure against the skinned mesh, and a bench that replays recordings.

## What stays in each plugin

Writing the accepted pose back, the contact adapter over that plugin's skin system, the recorder that writes
fixtures, and the plugin's own interaction.

## Build and test

```powershell
dotnet build Ape/Ape.csproj -c Debug
dotnet build Ape.Game/Ape.Game.csproj -c Debug   # needs Dalamud's files (XIVLauncher's, or DALAMUD_HOME)
dotnet run --project Ape.Tests/Ape.Tests.csproj -c Debug
```

The suite prints one `ok` / `FAIL` line per test and ends with `all passed` or `N failed`.

## Used by

- **Slappy**: the arm that holds a hand on a body, on yourself and on somebody else, the arms of signs, toys, props and the phone, elbows dragged by hand, and
  spots measured on the body.
- **Instant Pose**: all posing solvers, hands that settle on bodies, limbs kept out of them, places on the body.
- **Instant Edit**: the same solvers for the timeline's layers, Fix clipping on yourself and one partner, the hair fit's chest and butt.

## Licence

GPL-3.0, see [LICENSE](LICENSE).
