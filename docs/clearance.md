# Body clearance

All points, distances, radii, errors and compression allowances use metres in one shared rigid frame.
Place its origin near the actors to keep floating-point precision. Each provider binds to one
snapshot. Concurrent readers are safe between frame writes. Queries and live rebinds allocate
no managed memory. Building a body, a snapshot or a provider can allocate.

## Query

```csharp
public interface IBodyClearance {
    BodySnapshot Snapshot { get; }
    Clearance Query(in Sweep sweep, ReadOnlySpan<Part> exclude = default, float compression = 0);
}

public readonly record struct Part(int Actor, int Piece, int Region = 0);
public readonly record struct Sweep(Vector3 A, Vector3 B, float RadiusA, float RadiusB);
public readonly record struct Clearance(float Gap, float Error, Part Part, Quality Quality);
```

Use `Sweep.Ball(Vector3 center, float radius = 0)` for a single point or ball. For a sweep,
linearly interpolate both centre and radius over the closed interval [0, 1]. At each centre
compute signed distance to each eligible region, positive outside and negative inside, then
subtract the radius. The target gap is the minimum over regions and over the entire interval.
For overlapping solids this measures the deepest individual violation. Depth to the outside of
their union can be larger. A sheet designated as a barrier contributes unsigned distance minus radius.

Exclude exact actor, piece and region triples **before** minimizing. A mask for one actor's
left arm leaves that actor's right arm and the second actor's left arm in play. Zero is a
specific region. To skip a piece, name every region in it.
A mask lasts for the entire sweep. Split queries to allow different exclusions or compression
along the arm. Rebuild masks when a body's geometry changes.

For finite estimates the interval is [Gap − Error, Gap + Error]. The error belongs to this
answer and includes sampling uncertainty. Part identifies the obstacle giving the minimum
estimate. Overlapping intervals can leave the true closest part uncertain. There is no contact
normal or attachment implied by this result. With allowed press-in c ≥ 0, the rules are

| Quality | Meaning |
| --- | --- |
| ProvenClear | Gap − Error ≥ −c |
| ProvenInside | Gap + Error < −c |
| Unknown | Bounds straddle the threshold, the sign is unreliable or refinement failed |
| Unavailable | Incomplete scene or coverage, invalid query or no eligible obstacle |

Only ProvenClear permits acceptance. Unknown can have a useful estimate, even with infinite
error. Ignore the numeric fields of unavailable results and the part of any nonfinite gap.
Quality is relative to c. Positive compression can accept a negative gap. An exact touch
with nonzero error can be unknown. This test covers a single frozen scene, not motion between
frames. On one scene with a fixed mask the true ball gap changes by at most the centre motion
plus the radius change. Allow both reported errors when comparing estimates.

## Building the scene

- Reuse one `BodyData` per rig and geometry generation. Supply bones with names, parent indices
  (−1 for roots) and invertible **model-space** reference matrices. Provide rest model positions,
  nonnegative bone influences for each vertex, pieces and indexed triangles per piece. The
  constructor copies arrays and normalizes weights. Broken indices, invalid weights and invalid
  rigs are input errors. Mark unavailable recordings incomplete instead of inventing missing data.
- A `BodyPose` takes the actor ID, body, every bone's **model-space** transform at the chosen stage,
  root scale per axis and rigid placement into the common frame. Include candidate changes in those
  matrices. System.Numerics uses row vectors. A vertex contribution is transformed by
  `inverse(reference) * model * Scale(rootScale) * root`. The latter two factors occur once.
  Reflections are allowed. Nonuniform scales affect geometry before measuring distances.
- Create a `BodySnapshot` for one stamp, time in seconds and named pose stage, including all
  actors. Pass `complete: false` for stale or missing actors. Empty scenes, duplicate actor IDs,
  incomplete pose arrays and singular transforms cannot prove a clearance. The caller checks
  synchronization and freshness. For changing poses, reuse the frame buffers below.
- Record stable actor IDs, generation keys, units, matrix convention, coordinate frame, the static
  arrays above, piece order, free labels, skin or clothing layer, body/arm/hand region, mode and
  any backing vertex. Preserve indexed adjacency and winding, including across rendering seams.
  Record per-frame metadata, placements, scales and poses. To replay a particular query also
  keep the bone-to-region map, capsule fits and bounds, endpoints, radii, excluded triples
  and compression. Preserve bone influence order and triangle corner order for ties.

## Removing one arm from one skin

Pass one integer per bone as the optional final `boneRegions` argument to `BodyData`. The
default is all zero. These IDs are distinct from the coarse body/arm/hand label on the piece.
Each corner selects its largest weight, first on ties. The triangle rides the majority bone,
or its first corner's bone if all three differ. Group the resulting faces by that bone's ID
in the caller's map. No skeleton preset is assumed.

For solids, edges between groups must form disjoint simple loops across the **whole piece**.
A three-way junction can look valid from each region alone. The shared cut graph must have
degree two at every cut vertex. Each region reverses its exposed directed edges, follows
each rim, projects it along its strongest area axis and clips ears in the rest pose. Prefer
the shortest valid diagonal and break ties by original vertex index. Both sides therefore
use the same cap with opposite winding. The triangles reuse the original skin indices, so
their vertices keep the shoulder blend and cannot pull away from the boundary.

Branched cuts, crossing or collapsed projections and untriangulable loops cannot certify
clearance. This conservative policy can reject a simple 3D loop with a poor projection.
Barrier regions retain their open boundaries. Each capped region is a separate obstacle
even without exclusions. A cut face participates in its interior depth measurement.
The offline implementation regroups the original triangles, checks adjacent face owners
and constructs its own caps independently of the live region mesh.

## Reusing a frame

Build the static body and an initial complete snapshot once. For example, with region 1
assigned to the reaching arm, the setup and one update look like this.

```csharp
var frame = new ClearanceFrame(initial);
var surface = new RigidSurface(frame.Snapshot, useGrid: true);
Part[] skip = [new(actor, 0, 1)];
PoseInput[] inputs = new PoseInput[1];

// After all readers of the previous frame finish
inputs[0] = new(actor, modelMatrices, rootScale, root);
frame.Bind(inputs, stamp, time, stage);
surface.Rebind(skip);
var answer = surface.Query(new Sweep(elbow, wrist, .041f, .022f), skip);
```

Keep the actor order and body generations fixed. Bind copies the input matrices. Supply all
actors on every update. An invalid frame yields Unavailable. The frame lends its snapshot
and poses only until the next Bind. Finish all reads before writing, or alternate between two
frame instances. Ordinary public snapshots own frozen copies. Rebuild on membership or
geometry changes. After Bind, stale providers return Unavailable. Call `CapsuleBody.Rebind()`
and `RigidSurface.Rebind()` on the providers used by a composite. Recreate MeshReference.
Skipping an arm at rebind saves the work of posing it. Queries must then explicitly skip it
too. A later full rebind restores it.

## Which side is occupied

Choose the mode per piece when building the body. Geometry and sign rules are then fixed for all
poses. A nearby garment cannot change the sign of a torso.

| Mode | Geometry used for clearance |
| --- | --- |
| Closed | A consistently wound watertight solid. Either global orientation works. |
| Ignore | The sheet contributes nothing. |
| Barrier | A two-sided sheet of zero thickness. Crossing it with a positive radius gives a negative gap. |
| BodySurface | Close a single boundary loop with triangles to the supplied skinned BackVertex behind the sheet. Include the sides and back in distance tests. |

An open patch alone gives no reliable depth behind it. Use BodySurface only when the caller
can supply a valid backing point and the resulting fan is the intended occupied volume. A
missing backing vertex, branched or multiple rims, holes remaining after closure, inconsistent
edge orientations, degenerate faces or zero signed rest volume make the solid unreliable.
Every solid edge must occur twice in opposite directions. A barrier needs nondegenerate faces
but no closure. An unmasked unreliable piece prevents a mesh clearance proof.

The input contract assumes simple solid boundaries that remain valid when posed. There is no
general self-intersection or manifold repair. The live triangle rebind checks deformed faces
for collapse and rejects solids with negligible remaining signed volume. The offline measure
also checks posed volume. The caller must invalidate poses with known folds, coincident layers or
other failures of the solid assumption. The 2 µm floating-point allowances in the live providers
assume well-conditioned actor-scale inputs near the origin. They are engineering margins, not
formal bounds for arbitrary matrices or coordinate magnitudes.

## Providers and bounds

**CapsuleBody** takes caller-supplied pairs of bone-local points and radii in model metres before
root scale. Bone transforms move the points. Include any local radius changes in the fit. The
hull of two balls supports taper, including the case where one contains the other. The nearest
centre minimizes distance minus interpolated radius, so the closest parameter shifts toward
the wider end. For root scale magnitudes in [s, S], a transformed ball lies between balls scaled
by s and S. The estimate uses their midpoint and adds (S − s) / 2 times the larger radius to
the error. Supply a conservative world-metre FitError for the signed field of the whole fitted
region, including deformation, closure and fit mismatch. The default is infinity. A percentile measured
on probes is insufficient. Every eligible region needs coverage. The maximum error over eligible
capsules covers taking their minimum.

**RigidSurface** caches a rest triangle hierarchy for each region. The highest total weight
selects its principal bone. Transform the query once into that bone's rest frame when the
transform preserves distances. Otherwise refit directly in world metres. Bone masks select
subtrees with relative motion. Refit their bounds and blend their vertices, sharing a matrix
across runs of equal weights. A nearest-first search measures triangle distance. Signed
positive-Z ray crossings with half-open edges decide containment, even deep inside. Cost grows
when many bones move independently or boxes overlap.

**Optional grid** uses pairs of signed distance samples on opposite sides of the rest
surface. It runs on solid regions with at least 1,000 faces and a bounded grid size. Each
12 mm cell stores a candidate pair. For a point p, an outside sample at a gives the lower
bound d(a) − |p − a|. An inside sample at b gives the upper bound d(b) + |p − b|.
The grid accepts the midpoint only when the half-width including roundoff is below 2 mm
and the interval decides the requested threshold. The box enclosing the original and new
positions of changing triangles must miss both empty sample balls. Otherwise the grid
cannot guarantee the bounds survive motion. Missing or uncertain entries use the triangle
search. Building the grid off-thread costs two signed triangle queries per occupied surface
cell plus distributing the pairs to nearby cells. This can take more than 100 ms.

**Tapered segments** first try a geometric bound. The smaller-radius endpoint gives an
upper bound g on the minimum gap. For a positive reduced radius, try to separate the entire
segment with radii shifted by g − 3.9 mm from every eligible triangle. Check separating
directions against both end balls and the box or triangle. The hull then stays outside
because it starts outside and never crosses a face. Success bounds the minimum between
g − 3.9 mm and g, so the estimate carries 1.95 mm plus roundoff. A failed separation
test falls through to signed subdivision. This includes sweeps starting deep inside.

The fallback and capsule sweeps use at most 65 sample locations. Let L be centre travel plus absolute radius change,
and N be ceil(L / 0.002) clamped to 1 through 64. If one endpoint ball contains the other,
only the larger is needed. Otherwise a step can lose at most L/N and the nearest endpoint is
at most half a step away. The returned error adds L/(2N) to the largest ball error. Over k steps
the endpoint estimates a and b give a lower bound (a + b − kL/N)/2 minus the ball error, by
averaging the two endpoint bounds. Bisection skips intervals that cannot lower the current
estimate by more than half a step after accounting for that common error.

**RefinedClearance** requires the identical snapshot object for both providers. Only a proven
clear within `maxCullError` (default 5 mm) ends the cheap test. A wider interval can be safe
while giving a poor distance estimate. Pass positive infinity to keep every certified clear.
All other cases use the finer answer with its own error, including any unknown or unavailable
result. A capsule alone never rejects a candidate through this composition.

**MeshReference** independently skins all vertices, evaluates double-precision triangle
distances by closest feature and sums oriented solid angles for generalized winding. Absolute
winding below 0.25 is outside, above 0.75 inside. Intermediate values are ambiguous. A point on
a triangle has zero distance. For a segment, recursive subdivision bounds the unsampled minimum
using the intersection of the two endpoint distance bounds with linear radius change. The
returned gap is the best sample within the requested tolerance (default 10 µm) plus a reported
float conversion allowance. One million subdivisions per region is the ceiling. Exhaustion
returns unknown. Skinning uses System.Numerics float matrices. The reference measures that
posed triangle mesh, including any explicit backing fan.

## Offline check

Run the console suite in Debug and Release. The table reports absolute p95 and maximum gap
error against MeshReference, number of unknowns, median of five warmed batch averages in
microseconds per query and total managed bytes allocated on the querying thread. There are
64 near-surface balls per scene and eight tapered crossings. Unknown finite estimates are
included in the error statistics. These measurements exclude construction and pose refresh.

The final table covers one 40,432-triangle body with six regions, 150 bones, 40 weighted
bones and up to four influences. It pools absolute errors for 96 balls and 12 tapered
30 cm sweeps in the raised pose with one arm excluded. Unknown counts include all queries.
The timing columns give the median and maximum across locations, using the median of
three timed batches at each location. These are warmed per-query costs, not a bound on
individual frame latency. Live bind includes copying the 150 transforms and refreshing
providers while alternating between raised and across poses. It reports both skipping
the reaching arm and posing all regions. The third live bind time is a stress case with
different rotations on all 40 weighted bones and no exclusions. The reference always rebuilds
and allocates offline, so its three columns repeat the cost of one reconstruction.
Add the common body construction time to the provider build column.

The library is optimized with portable symbols in both builds. The console runner disables
tiered compilation to keep JIT transitions out of the comparison. A host controls its own JIT
policy. The synthetic checks do not establish accuracy or frame cost for a recorded character.
