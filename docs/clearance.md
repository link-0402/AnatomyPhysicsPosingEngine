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
error. Near a hole in an open skin (see "Which side is occupied") the side of a point is
ambiguous: that piece's signed distance then lies anywhere in [−d, +d] for its distance d,
and the answer carries that interval. Another piece that proves the query inside still makes it
ProvenInside; an ambiguous piece can never make it ProvenClear. Ignore the numeric fields of unavailable results and the part of any nonfinite gap.
Quality is relative to c. Positive compression can accept a negative gap. An exact touch
with nonzero error can be unknown. This test covers a single frozen scene, not motion between
frames. On one scene with a fixed mask the true ball gap changes by at most the centre motion
plus the radius change. Allow both reported errors when comparing estimates.

### Separating two capsules

`Clearance.Separate(a, b, fallback, most)` returns a translation for **b** away from **a**,
limited to `most` metres. Use the same space for both sweeps and the fallback direction.
It finds the nearest points on the finite centrelines, including parallel lines and points,
and interpolates the radii there. Within `ambiguous` metres (default .01) it uses the supplied
direction because a small change can reverse the line between the centres. A zero fallback
uses +Z. This is a local correction. For tapered sweeps or several obstacles, check the
result with the scene provider.

## Which provider

| Provider | Use |
| --- | --- |
| PointSurface | The live test of a limb. Fast, few undecided answers. Its error is a measured allowance, **not a proven bound**. |
| RigidSurface | Proven intervals. Live only where a millisecond per body is affordable. PointSurface is built with it. |
| CapsuleBody, RefinedClearance | A cheap proven cull in front of RigidSurface. |
| MeshReference | The offline truth, by brute force. |

Everything below about proofs and bounds describes the other providers. What `PointSurface`
promises is in its own section under "Providers and bounds".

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

## Skin and clothes as one body

An arm meets the outermost layer of mesh, and outfits leave out the skin they cover (48 to 100 % of
it from neck to ankles on 14 vanilla outfits). Neither skin nor cloth closes such a body alone.
`BodyData.Joined()` returns the same body with everything worn and the skin as one solid, piece 0.
Build the providers on it; masks are then `Part(actor, 0, region)`.

- A piece in mode Ignore stays out. The fixture loader maps hair to Ignore: an arm may pass through it.
- Sheets take part. Faces must be wound outward. A few that aren't only disturb the winding number
  around them; the piece isn't checked for them and always counts as reliable.
- The arm stops at loose cloth where it hangs, not at the body inside it.

`-- outfits <folder>` checks the live points on such bodies in the rest pose, judged by the bare body
of the same race. Of about 4,500 limbs per outfit that are inside it, 0 to 6 read clear, none
deeper than 8 mm. Skin alone lets 40 to 99 % through. Not checked: outfits in other poses, modded
outfits. The folder holds game meshes and stays out of the repository.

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
vertex on that pair's rim needs exactly two rim edges of that pair. Each loop is projected, in
double, onto the plane across its area vector, where it shows its largest area; if that
projection is not simple, along its strongest area axis instead. A loop gets a cap only when one
of these projections is simple: then its ears are clipped in the rest pose, preferring the
shortest valid diagonal and breaking ties by original vertex index. A simple projection in any
plane gives a disk that cannot cross itself. (A shoulder loop that folds a few millimetres under
the armpit can cross itself seen along an axis and still be simple across its area vector.) Orientation tests sort the three
corners by index before evaluating, so the same corners always give exactly opposite turns in
the opposite order. The cap triangles reuse the original skin indices, so their vertices keep
the shoulder blend and cannot pull away from the boundary. The lower region ID owns the cap.

A cut edge is an edge of exactly two faces in two regions. A hole in an open skin is not on any
cut, so a cut that runs into a hole is an open path and invalid. An edge of three or more faces
whose faces lie in more than one region makes every pair of those regions invalid. The holes of
the regions in play stay holes of the boundary in play.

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
| Closed | A consistently wound skin, open or closed, signed by its winding number. Either global orientation works. |
| Ignore | The sheet contributes nothing. |
| Barrier | A two-sided sheet of zero thickness. Crossing it with a positive radius gives a negative gap. |
| BodySurface | Close a single boundary loop with triangles to the supplied skinned BackVertex behind the sheet. Include the sides and back in distance tests. |

The side of a point comes from the generalized winding number w of the piece's boundary: the
sum of its faces' oriented solid angles over 4π. A point is inside when |w| ≥ 0.75, outside when
|w| ≤ 0.25 and ambiguous in between. On a closed skin w is exactly an integer, so nothing is
ambiguous and overlapping closed shells (w = 2) count as inside. A recorded body skin is not
closed where other models join it (neck, wrists, toes, crotch) and has edges of more than two
faces. Such a skin is still Closed: holes and edges of more faces are allowed. Faces must be
nondegenerate, and two faces sharing an edge must run it in opposite directions, with vertices at
one rest position counted as one so that a rendering seam hides nothing; an edge two
faces run the same way (a flipped patch, which could pull w across a band edge) makes the piece
unreliable as Closed, and the fixture loader maps such a piece to Barrier. There is no
signed-volume test. What open skin costs: answers are ambiguous within roughly a hole's size
of the hole, where w passes from 0 to 1 continuously.

An open patch alone gives little reliable depth behind it. Use BodySurface only when the caller
can supply a valid backing point and the resulting fan is the intended occupied volume. A
missing backing vertex, branched or multiple rims, holes remaining after closure, inconsistent
edge orientations or degenerate faces make the backed solid unreliable. A barrier needs
nondegenerate faces but no closure. An unmasked unreliable piece prevents a mesh clearance proof.

The input contract assumes simple solid boundaries that remain valid when posed. There is no
general self-intersection or manifold repair. The live rebind checks the faces of groups it skins
vertex by vertex for collapse; groups on the fast path rely on the fold bound above. The offline
measure checks every posed face for collapse. Neither checks a posed volume, which means nothing
for an open skin. The caller must invalidate poses with known folds, coincident layers or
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

**PointSurface** tests against samples of the skin, about `spacing` apart (default 1 cm), posed on
every rebind with the skin's own weights. A sample inside a face stores the weighted sum of its
corners per bone, so it lies exactly on the posed face. What it needs once per body is built in the
rest pose and shared by all providers on that body. That takes 0.6 to 0.9 seconds of processor time for a
recorded body with its clothes. An estimate of the winding number (`RestWinding`) sorts the spots, and a closer one
settles the close calls. A candidate's sides are only looked at once nothing beside it makes it redundant, and a
grid point's only where the skin is far enough: those two tests are nearly all of the cost, and nine in ten
candidates and three in four grid points never need them. Those that do are asked together, several at a time in one walk
down the tree and on the layout's threads. That counts most for skin under clothes: a hidden sample says nothing about the
spots beside it, which may be bare past a hem, so each of them is asked. Build the first provider on a body away from the
frame thread. A `CancellationToken` given to it stops that: it throws, and the next one starts over. The last twelve
layouts are kept by what they were built of (`KeptLayouts`), so a body made anew of the same skin costs only the
comparison, one or two milliseconds:

- Candidates are the vertices plus a grid inside faces longer than the spacing. One is dropped
  when a kept one of the same layer that faces its way lies within the spacing. Borders and
  creases sharper than 45 degrees are sampled first and twice as close: beside a rim the nearest
  skin is the rim itself.
- The winding number 2 mm to either side of a candidate says which way is out. A sample with
  body on both sides, of its own piece or another solid of its layer, tells no side and counts as
  a sheet: another pose, or a mask that excludes the solid over it, can lay it bare.
- Each sample keeps how far the body reaches behind it, up to ten spacings.
- Guard balls together hold about every spot deeper than 1.5 spacings. A spot belongs to the region
  of its nearest skin, and a ball reaches at most 1.5 spacings past its own region.
- Every 16 guard balls in a row share a box, made in `Rebind`. Without it two thirds of a limb's query went into
  balls far from it.

A sweep is one pass over the samples near it, without steps along the axis, so tapering costs
nothing extra. The distance to a sample is taken along its normal while the sample is within its
cover, the spacing times the local scale, of the nearest spot. A point is inside when it lies
behind the nearest sample, no deeper than the body reaches there, or in a guard ball. A sweep's
side is tested at both ends and the middle, and every centimetre when its axis comes within 4 mm
of the skin or one of the three is inside.

Answers differ from the other providers' in four ways:

- **The error is the constructor's `allowance`** (default 2 mm), plus half a step for a sweep whose
  axis is inside. ProvenClear means clear by more than the allowance.
- Gaps are measured up to `Range` (default 5 cm). A gap past it is reported as the range, a lower
  bound with no part.
- A sweep proven inside ends the search, so its gap may be shallower than the truth. To measure a
  depth, up to the range, ask with a compression of a metre.
- With a region excluded there are no caps. The first centimetres of an excluded limb still read
  as inside, about 6 cm of the upper arm on the recorded body. Leave that stretch out of the test.

Measured against MeshReference on the first and last frame of recordings of one character standing
with folded arms: two recordings for its own skin, one for every piece.

| | Own skin (9 pieces, 27,000 triangles) | Every piece (85 pieces, 69,000 triangles) |
| --- | --- | --- |
| Limbs of 25 cm at the skin | 1,592 | 396 |
| of them falsely clear / falsely inside | 0 / 0 | 0 / 0 |
| undecided | 5 % | 5 % |
| reads too clear, at most | 0.5 mm | 0.5 mm |
| reads too near, 95 % / at most | 2.2 mm / 3.6 mm | 3.6 mm / 7.3 mm |
| Limbs of 8 and 25 cm sunk 3 to 12 cm | 160,000, none falsely clear | 40,000, none falsely clear |
| Single points on the wrong side by over 5 mm | 0.2 to 0.5 %, up to 34 mm | 0.8 %, up to 34 mm |
| Rebind, reaching arm and shins excluded | about 200 µs | about 630 µs |
| Sweep of 25 cm, 4 mm off the skin, median / 90 % | 3 to 7 µs / 14 µs | 2 µs / 16 µs |

Times are from a Release run, one thread. The exact provider needs about 1,060 µs a bind and 190 µs
a sweep on every piece of the same recording.

A single point is judged less surely than a limb. A **ball** of a radius under about 3 cm whose centre
is deep inside can read as outside where skin presses on skin or near a hole. Use this provider
for limbs, and RigidSurface or the reference for single points. The cover follows root and bone
scales, but the allowance was measured at 1 cm on a body of normal size: measure it again for
another spacing or a much larger body.

`-- points <folder>` repeats the measurement on a recording; `own` or `every` after it picks one body.
`-- fixture <folder>` includes the own skin.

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
weight on any vertex. A nearest-first search measures triangle distance.

The winding number is computed exactly, not estimated. At build the piece's boundary chain is
found: per region, the edges its faces leave uncancelled, after merging vertices with the same
rest position and weights (so rendering seams cancel); cut edges are left to the caps. It falls
into connected rims. At bind each rim's points are skinned exactly as the faces' crossing
vertices are, and a cone from the rim's centroid over its edges closes the faces into a closed
chain. Signed positive-Z ray crossings with half-open edges count that chain's winding number
exactly, with every group skinning its crossing vertices identically in world metres; the cones'
own solid angle is then subtracted. Near a rim that solid angle is summed exactly in double;
far from it the cone's dipole term is used with the remainder bound 2 a r / (4π (R − r)³), for
cone area a and radius r at distance R, taken only below 0.001 per rim. The side is decided only
when the winding number with its summed bound lies on one side of a band edge. A centre on or
within rounding of a cone triangle retries with the apex lifted off it, and is ambiguous if
that fails too. A closed skin has no rims, so it costs a ray cast as before. Outside a piece's
box only the cones count, so a far piece is skipped when its cones bound |w| below 0.25.
Cost grows when many bones move independently or grown boxes overlap; the slowest queries
are points inside the trunk beside an excluded arm, where the test against the original skin
casts its ray through the arm's blended shoulder groups.

**Optional grid** uses pairs of signed distance samples on opposite sides of the rest
surface of each region's closed solid, its caps included, in its principal bone's frame. It
runs on solid regions with at least 1,000 faces and a bounded grid size, and only on pieces
whose skin is closed: on an open skin the winding number varies off the surface, so an empty
sample ball no longer keeps its side. Each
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
because it starts outside and never crosses a face, provided no open rim can wind its centres in
on the way: off the faces, |∇w| is at most the sum over rim edges of weight · length / (4π d²)
(Biot–Savart over the boundary), so the change of w along the centre segment is bounded by its
length times that sum, and it must stay below the start's margin (0.25 minus the distance of w
to the nearest integer); across a face w jumps by an integer, where the distance is zero. Success bounds the minimum between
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
estimate by more than half a step after accounting for that common error. Those bounds need the
signed distance to be 1-Lipschitz between samples, which holds when the side holds: on an open
skin each skipped interval and each final step must pass the same winding drift test as the
tapered fast path, or it is bisected further; a final step that fails makes the sweep Unknown
with infinite error.

**RefinedClearance** requires the identical snapshot object for both providers. Only a proven
clear within `maxCullError` (default 5 mm) ends the cheap test. A wider interval can be safe
while giving a poor distance estimate. Pass positive infinity to keep every certified clear.
All other cases use the finer answer with its own error, including any unknown or unavailable
result. A capsule alone never rejects a candidate through this composition.

**MeshReference** independently skins all vertices, evaluates double-precision triangle
distances by closest feature and sums oriented solid angles for generalized winding over every
face. Absolute winding at most 0.25 is outside, at least 0.75 inside. Intermediate values are
ambiguous and give the interval [−d, +d]. A point on a triangle has zero distance. For a
segment, recursive subdivision bounds the unsampled minimum using the intersection of the two
endpoint distance bounds with linear radius change. On an open skin that bound uses the sampled
signed values only where the side holds between the samples by the drift test above, computed
brute force over the posed boundary edges (coincident points merged); elsewhere it uses the
negated distances, which are 1-Lipschitz too. A far open piece is skipped only when its area
over 4π times the squared box distance bounds |w| below 0.2. The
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
