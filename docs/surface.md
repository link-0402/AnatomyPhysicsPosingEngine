# The skin as a surface

For picking a spot on the skin and landing a hand on it. Whether the arm is clear of the body is a separate question,
answered by `IBodyClearance` ([clearance.md](clearance.md)); the two don't share data yet.

Came from Slappy's `source/SkinSurface.cs` and `source/HandWay.cs` on 2026-12-22, unchanged but for comments and
visibility. **Slappy keeps its own copy until it references this library**, so a fix in one goes into the other.
Slappy's `BodyCapsules` stayed behind: `PointSurface` replaces it here.

## What is in it

| Type | What it does |
| --- | --- |
| `SurfaceSource` | The caller's input: vertices at rest with up to 8 bones each, labels and triangles. `Decimate` thins it by cells of a few millimetres and keeps layers and meshes apart. |
| `SurfaceMesh` | `Build` welds vertices, finds connected pieces, turns each outward and makes patches for culling. |
| `SurfaceMesh.HitAt` | The triangle under a spot on the screen nearest the camera. |
| `SurfaceMesh.Closest` | The nearest point of the surface. |
| `SurfaceMesh.Flood`, `Thin` | The skin round a spot, by distance along the surface, so never the far side of a thin part. |
| `SurfaceMesh.LandingSign`, `NearestReached` | Which side a hand lands on; the nearest spot round a landing that the arm reaches. |
| `HandSeat` | Tilts a hand onto the skin round it, then lifts it out of what's left. |
| `HandWay` | Which way the fingers point, kept steady while the hand slides. |

`Build` belongs on a background thread. Everything on a built `SurfaceMesh` can be called from any thread.

## What the caller does

- Reads the models into a `SurfaceSource`. Every drawn vertex goes in, also skin that can't be picked (`NoKind`): a
  vertex left out is a hole, and spots on the far side of the body are picked through it.
- Poses the vertices each frame and projects them for `HitAt`. The mesh holds rest positions only. Patches and bone
  balls are there to pose no more than a query needs.
- Gives `Kind`, `Area`, `ArmSide`, `Model` and `Point` their meaning. Two of them matter here: `Decimate` keeps `Model`s
  apart and prefers vertices with a `Kind`.

## Tests

`dotnet run --project LinkIk.Tests/LinkIk.Tests.csproj -c Debug -- skintests` runs only these.
