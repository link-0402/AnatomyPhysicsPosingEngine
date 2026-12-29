# The skin as a surface

For picking a spot on the skin and landing a hand on it. Whether the arm is clear of the body is a separate question,
answered by `IBodyClearance` ([clearance.md](clearance.md)); the two don't share data yet.

## What is in it

| Type | What it does |
| --- | --- |
| `SurfaceSource` | The caller's input: vertices at rest with up to 8 bones each, labels and triangles. `Decimate` thins it by cells of a few millimetres and keeps layers and meshes apart. |
| `SurfaceMesh` | `Build` welds vertices, finds connected pieces, turns each outward and makes patches for culling. |
| `SurfaceMesh.HitAt` | The triangle under a spot on the screen nearest the camera. |
| `SurfaceMesh.Closest` | The nearest point of the surface. |
| `SurfaceMesh.Flood`, `Thin` | The skin round a spot, by distance along the surface, so never the far side of a thin part. |
| `SurfaceMesh.LandingSign`, `OpenSide`, `NearestReached` | Which side a hand lands on, on cloth always away from the body, by the walls a line crosses each way (0.3 ms on 100,000 triangles); the nearest spot round a landing that the arm reaches. |
| `OuterSurface` | The outside of skin and cloth as one surface: `Flood` walks over a hem from one onto the other, never into a lining or under the cloth, `ToOutside` moves a covered spot onto what covers it. Made once a surface, on a background thread. |
| `HandSeat` | Tilts a hand onto the skin round it, then lifts it out of what's left. |
| `HandWay` | Which way the fingers point, kept steady while the hand slides. |

`Build` belongs on a background thread. Everything on a built `SurfaceMesh` can be called from any thread.

## What the caller does

- Reads the models into a `SurfaceSource`. Every drawn vertex goes in, also skin that can't be picked (`NoKind`): a
  vertex left out is a hole, and spots on the far side of the body are picked through it.
- Poses the vertices each frame and projects them for `HitAt`. The mesh holds rest positions only. Patches and bone
  balls are there to pose no more than a query needs.
- For a held spot, pass the blended corner normals and the posed triangle's cross product to `PosedNormal`.
  It keeps the smooth normal on a body and respects the winding on a sheet. Zero means both directions were lost.
- Gives `Kind`, `Area`, `ArmSide`, `Model` and `Point` their meaning. Two of them matter here: `Decimate` keeps `Model`s
  apart and prefers vertices with a `Kind`.

## Something flying against a body

`HitSurface` is a read body as something can hit it, `PosedHits` one person's as they stand now. For drops, not for hands: it answers
where a moving ball first touches the drawn skin or clothes.

```csharp
var surface = HitSurface.From(body);                          // once an outfit, on a background thread. Null: Lalafell, children, nothing solid
bool[] take = surface.Where(p => p.Area != BodyArea.Hand);    // once an outfit, what counts. The rest is passed through
var hits = new PosedHits();                                   // one a person, used again

hits.Set(surface, model);                                     // each frame, bones in model space, in body.Bones' order: only surface.Bones are read. False: too few
if (hits.Hit(from, to, .01f, take, out var hit)) {            // as often as needed
    var part = surface.Parts[hit.Part];                       // cover, area, side, the bone it follows most
    int count = surface.Holding(hit, bones);                  // the bones that carry the place, by share, to let a drop follow it
}
```

- **In it**: everything drawn but hair, body hair, lashes and eyes, thinned to cells of 10 mm. The inside of the mouth and the tongue are
  there. In a crowd `LiveCrowd.WantHits` makes it, see [reader.md](reader.md#many-people).
- **The first touch wins**, on a face, an edge or a corner of a triangle. `Along` is how far on the path. A ball that touches already gives
  the nearest place, `Along` 0.
- **From inside** skin counts only within 2.5 cm of the path's start: a tip pressed onto the skin is a little way in. Clothes
  (`Cover.Cloth`) and anything flat (`Sheet`) are met from both sides, so a drop from below stays in the skirt; `Facing` is then the
  side the ball is on.
- **`Facing` is smooth**, and right on skin that is stretched more one way than another.
- **What belongs to another surface is refused, never thrown on.** A new surface can come under the same `Measures`, with other `Parts`
  and `Bones`: make `take` anew with it. `Hit` with a `take` of another length finds nothing, `Set` with fewer bones than the surface needs
  returns false and nothing is hit until the next one, `Holding` gives 0 for a hit the surface can't have had. A `take` that is
  as long by chance isn't noticed.
- **Threads**: a `HitSurface` never changes, any thread may read it. A `PosedHits` belongs to one thread at a time.

Measured with `hits` on 50 real characters in made-up poses against all of their triangles: 0.4 % of the hits missed, 0.1 % over 1 cm late, half of the places the same, 95 % within
3 mm along the skin and within 0.6 mm of it. `Set` takes 10 to 30 microseconds and a path near the skin 7 to 26; 186 moving points and 24 people took 2 to 3.5 ms a frame,
without garbage. A surface takes 0.3 MB for the game's own clothes and 0.6 to 2 for a mod's, a `PosedHits` 0.1 to 0.5, making one 10 ms and 30 to 170.

## Tests

`dotnet run --project Ape.Tests/Ape.Tests.csproj -c Debug -- skintests` runs only these, `-- hittests` those of `HitSurface` and `PosedHits`.
`-- hits <folder>` throws 2,000 balls at each real character (folders: see [reader.md](reader.md#tests)), at clothes from both sides, from wherever the ball has a clear way
out. What it should hit is the first triangle in its way, whichever way that faces. It fails at 1 % missed, when the worst twentieth of the
places is over 1 mm off the skin, and on garbage. Its times are printed, not judged.
