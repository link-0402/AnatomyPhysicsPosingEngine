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
compute signed distance to each eligible piece, positive outside and negative inside, then
subtract the radius. The regions of one piece left in play count as one solid, their union
(see below). The target gap is the minimum over pieces and over the entire interval. For
overlapping pieces this measures the deepest individual violation. Depth to the outside of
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

The regions of a piece left in play are measured as **one solid, their union**, clipped to the
original skin. With nothing excluded that is exactly the original mesh: a point next to a cut is
as deep as the skin says, not as deep as the nearest cap. The boundary in play is the skin of the
regions in play plus the caps of cuts with exactly one side excluded, each cap facing away from
the side in play. A point is inside when it is inside that boundary and inside the original
skin, and its depth there is the distance to the nearer of the two surfaces, which is exact.

Outside the body in play, a distance to skin in play is exact, because that skin is part of the
body. A cap is not always: a cap of a non-planar loop can leave the skin, and where it does it
is no part of the body. So whenever the centre is outside the body in play and the nearest
surface is a cap, or the centre sits in such a cap's excursion, **Gap is a lower bound only**: the
larger of the distances to the boundary in play and, outside the skin, to the original skin. The
true gap can exceed Gap + Error there. A lower bound can prove a ball clear and never proves it
inside: such an answer is ProvenClear or Unknown, and a sweep is ProvenInside only when one of
its samples is. In practice this is the space within a ball's radius of the cap of an excluded
limb, where that limb's own root always sits; a solver has to leave that stretch of the limb out
of its test in any case. With a region excluded the grid accepts only the clear side, for the
same reason.

A piece with more than 64 regions is unknown unless every one of its regions is excluded.

Each pair of neighbouring regions has one cut, capped once. Its loops must be simple: every
vertex on that pair's rim needs exactly two rim edges of that pair. Each loop is projected
along its strongest area axis and its ears are clipped in the rest pose, preferring the shortest
valid diagonal and breaking ties by original vertex index. Orientation tests sort the three
corners by index before evaluating, so the same corners always give exactly opposite turns in
the opposite order. The cap triangles reuse the original skin indices, so their vertices keep
the shoulder blend and cannot pull away from the boundary. The lower region ID owns the cap.

Validity is per pair. A branched, crossing, collapsed or untriangulable cut only matters when
exactly one of its two regions is excluded; then the query is unknown. With both sides in play
or both excluded the cut is irrelevant, so a bowtie between two regions leaves the whole piece
and every other cut certain. This conservative policy can reject a simple 3D loop with a poor
projection. Barrier regions retain their open boundaries. The offline implementation regroups
the original triangles, finds the rims, checks loop validity and constructs its own caps
independently of the live split, then measures the union rule above by brute force.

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
general self-intersection or manifold repair. The live rebind checks the faces of groups it skins
vertex by vertex for collapse, and the remaining signed volume only when every skin group was
skinned that way; groups on the fast path rely on the fold bound above. The offline measure
also checks posed volume. The caller must invalidate poses with known folds, coincident layers or
other failures of the solid assumption. The 2 µm floating-point allowances in the live providers
assume well-conditioned actor-scale inputs near the origin. They are engineering margins, not
formal bounds for arbitrary matrices or coordinate magnitudes. The inside test's box slack does
grow with the coordinates (1e-5 times the largest coordinate, at least 1e-5 m, and the same
length in each group's frame), so its sign holds hundreds of metres from the origin and at root
scales of 0.01; distances there are still only as fine as single precision.

## Providers and bounds

**CapsuleBody** takes caller-supplied pairs of bone-local points and radii in model metres at unit
bone scale, before root scale. Bone transforms move the points. Include any local radius changes
in the fit. The hull of two balls supports taper, including the case where one contains the
other. The nearest centre minimizes distance minus interpolated radius, so the closest parameter
shifts toward the wider end. Each end ball maps to an ellipsoid between balls scaled by the least
and largest singular values s and S of its bone's full linear map, bone scale and root scale
included. The estimate uses their midpoint and adds (S − s) / 2 times the larger radius to the
error. Supply a conservative world-metre FitError at unit bone scale for the signed field of the
whole fitted region, including deformation, closure and fit mismatch; it is multiplied by the
largest bone stretch. The default is infinity. A percentile measured on probes is insufficient.
A capsule follows its two end bones only, so its fit holds only while every bone with weight on
its region's skin carries the same single scale relative to rest (within 1e-5). If one of them
is scaled on its own, or unevenly, the skin moves without the capsule by an amount no fit error
bounds: the region's capsules then report infinite error and the composite asks the finer
provider. A body with scaled bones needs capsules fitted to that body to be culled by them.
Every eligible region needs coverage. The maximum error over eligible capsules covers taking
their minimum. Because a piece's regions form one union, a centre that may lie inside one region
while another region of the same piece comes nearer than that depth has no lower bound and is
unknown, and so is any query that needs an invalid cut.

**RigidSurface** keeps one obstacle per actor and piece. Its faces fall into groups by region,
ride bone and the set of bones on their corners, each split spatially into chunks of at most
256 faces, and each cap is one group. A group lives in its ride bone's rest frame with its own
triangle hierarchy, and a top hierarchy over the groups is refit on every bind. A bind needs no
per-vertex work when the ride bone's transform is a similarity, which covers any uniform root
scale with a rotated, translated root: queries move into the group's frame and distances are
scaled back. A group whose other bones all move with its ride bone is rigid. Otherwise its
vertices are blended on demand during a query and its boxes grow by the largest weight of each
other bone times how far that bone's relative motion can move a point of the group's box. When
the ride bone is not a similarity (a non-uniform bone or root scale), or the blend's distance from
the identity could reach one, where it might fold, the group is skinned vertex by vertex in world
metres and its faces checked for collapse, the slow path. The fold bound uses the exact norm of a scaled
rotation minus the identity and the smaller of the per-bone sum and the largest total other
weight on any vertex. A nearest-first search measures triangle distance. Signed positive-Z ray
crossings with half-open edges decide containment, with every group skinning its crossing
vertices identically in world metres so that the surface stays watertight across groups.
Cost grows when many bones move independently or grown boxes overlap; the slowest queries
are points inside the trunk beside an excluded arm, where the test against the original skin
casts its ray through the arm's blended shoulder groups.

**Optional grid** uses pairs of signed distance samples on opposite sides of the rest
surface of each region's closed solid, its caps included, in its principal bone's frame. It
runs on solid regions with at least 1,000 faces and a bounded grid size. Each
12 mm cell stores a candidate pair. For a point p, an outside sample at a gives the lower
bound d(a) − |p − a|. An inside sample at b gives the upper bound d(b) + |p − b|.
The grid accepts the midpoint only when the half-width including roundoff is below 2 mm
and the interval decides the requested threshold. The box enclosing the original and new
positions of changing triangles must miss both empty sample balls. Otherwise the grid
cannot guarantee the bounds survive motion. A grid only proves a point outside its region,
and outside every region in play the union's distance is the least region distance: regions
whose box holds the point are bounded first, then the others from the nearest box out, until
a box is farther than the best upper bound. Missing or uncertain entries use the triangle
search. Building the grid off-thread costs two signed triangle queries per occupied surface
cell plus distributing the pairs to nearby cells. This can take more than 100 ms.

**Tapered segments** first try a geometric bound. The smaller-radius endpoint gives an
upper bound g on the minimum gap. For a positive reduced radius, try to separate the entire
segment with radii shifted by g − 3.9 mm from every eligible triangle. Check separating
directions against both end balls and the box or triangle. The hull then stays outside
because it starts outside and never crosses a face. Success bounds the minimum between
g − 3.9 mm and g, so the estimate carries 1.95 mm plus roundoff. The fast answer is used only
when that interval decides the threshold and the start is not in a clipped cap excursion. Otherwise
the sweep falls through to signed subdivision, which includes sweeps starting deep inside. If
subdivision cannot decide either, the threshold itself is certified when the path with its radii
shifted by the compression separates from every eligible triangle.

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

Run the console suite in Debug and Release (`-- round3` and `-- round4` run only the edge cases). The
first table reports absolute p95 and maximum gap error against MeshReference, number of
unknowns, median of five warmed batch averages in microseconds per query and total managed
bytes allocated on the querying thread. There are 64 near-surface balls per scene and eight
tapered crossings. Unknown finite estimates are included in the error statistics. These
measurements exclude construction and pose refresh.

The Human tables cover one 40,432-triangle body with six regions, 150 bones, 40 weighted
bones and up to four influences, in three scenes: root scale 1; root scale 1.05 with a turned,
moved root; and the left arm scaled (1, 1.15, 1.15) about its shoulder. Each pools absolute
errors for 96 balls and 12 tapered 30 cm sweeps in the raised pose with one arm excluded.
Errors count decided answers only. Unknowns count every probe the reference decides, whatever
the gap; the surface providers fail the suite above 5% unknown or 2 mm (times the root scale)
of error. The timing columns give the median and maximum across locations, using the median of
three timed batches at each location. These are warmed per-query costs, not a bound on
individual frame latency. Live bind includes copying the 150 transforms and refreshing
providers while alternating between raised and across poses, skipping the reaching arm and
posing all regions. The last two live bind times alternate the raised pose with one where all
40 weighted bones turn slightly, again skipping the arm and with nothing excluded. The scenes
also check that no group leaves the fast path at either root scale, and that the scaled limb
does. The reference always rebuilds and allocates offline, so its columns repeat the cost of
one reconstruction. Add the common body construction time to the provider build column.

The library is optimized with portable symbols in both builds. The console runner disables
tiered compilation to keep JIT transitions out of the comparison. A host controls its own JIT
policy. The synthetic checks do not establish accuracy or frame cost for a recorded character.
