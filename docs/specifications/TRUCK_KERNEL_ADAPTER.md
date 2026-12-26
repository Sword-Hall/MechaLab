# Truck Geometry Kernel Adapter

**Status:** Initial adapter implementation; not a selected default kernel.  
**Adapter crate:** `mecha-geometry-truck`  
**Contract crate:** `mecha-geometry`

## Purpose and boundary

MechaLab uses the upstream Rust Truck CAD kernel instead of implementing a second B-rep kernel. The adapter translates MechaLab's neutral requests into Truck's native modeling/topology types and returns neutral measurements/meshes or an explicitly tagged Truck serialization payload.

Truck topology stays inside the adapter's worker-confined `BackendShape`. The domain model stores design intent and project asset references, not Truck-native handles. A cached viewport mesh is not a substitute for the native solid.

## Dependencies and build features

The adapter pins these upstream library versions:

| Upstream crate | Version | Purpose |
|---|---:|---|
| `truck-modeling` | `0.6.0` | Analytic geometry, topology construction and sweeps/extrusion |
| `truck-meshalgo` | `0.4.0` | Display tessellation |
| `truck-shapeops` | `0.4.0` | Boolean operations; optional feature only |

Build the base adapter and its tests:

```bash
cargo test -p mecha-geometry-truck
cargo check -p mechalab-desktop --features truck-kernel
```

Enable the additional Boolean dependency only when needed. Upstream `truck-shapeops` itself depends on `truck-meshalgo` with its default feature set, which enables more than tessellation (including VTK support in the current upstream manifest). Cargo feature unification means that dependency expansion is present in the Boolean-enabled build, even though the direct MechaLab meshing dependency disables defaults:

```bash
cargo test -p mecha-geometry-truck --features boolean-ops
cargo check -p mechalab-desktop --features truck-boolean
```

The default desktop build does not enable Truck. The `truck-kernel` feature makes the adapter available to application code. `truck-boolean` enables both the adapter and Boolean stack. These are build-time features, not a runtime backend selector.

## Current operations

- **Profile extrusion:** Builds a planar profile from ordered line segments and circular arcs, including inner loops, then sweeps it along the requested unit direction and distance.
- **Solid checks:** Verifies Truck's closed/manifold topology construction and its geometric-consistency predicate.
- **Tessellation:** Uses Truck's chordal-deviation triangulator and converts triangle positions/indices into the neutral `TriangleMesh`.
- **Native serialization:** Encodes Truck's serde-backed compressed-solid representation as JSON and tags it as backend `truck`, format `truck-solid-json-v1`, and the adapter's pinned version string.
- **Boolean operations (optional):** Maps union and intersection to Truck's `or`/`and`; difference intersects the left solid with an inverted right solid. Requests fail with diagnostics when Truck cannot construct a valid result.

The adapter tests cover a rectangular extrusion, an analytic full-circle profile, a circular inner loop, validation, tessellation, serialization round-trip, foreign-backend rejection, and (when enabled) Boolean operations on overlapping solids.

## Known limitations

1. **No STEP import through Truck yet.** Existing STEP/IGES import remains on the optional OCCT/XCAF route. Do not represent STEP import as a Truck capability until there is a supported published input implementation and interoperability tests.
2. **Boolean robustness is limited.** Truck's upstream shape-operations algorithm requires transversal face intersections; tangent or coincident faces may fail. These failures are returned instead of silently approximated.
3. **Tessellation settings differ.** Truck consumes chordal deviation; the neutral angular-deflection hint is currently not consumed. The configured maximum-triangle count is checked after tessellation, not as an allocation-time safety guarantee.
4. **Validation measurements are incomplete.** The adapter currently reports topological/geometric consistency, but does not provide volume or exact bounds.
5. **No runtime dispatcher yet.** The adapter is not wired to persistent `ExtrudeFeature` recomputation or a user-selectable runtime kernel. This must be completed before describing the desktop as using Truck for authored CAD.
6. **No performance claim yet.** Low-end CPU time, peak memory, mesh quality, and serialization size must be benchmarked against OCCT on a named 4 GB-class reference machine before choosing a default.

## Persistent asset metadata

Native Truck shape payloads use:

- `brep_kernel_id = "truck"`
- `brep_format = "truck-solid-json-v1"`
- `brep_kernel_version = "truck-modeling/0.6.0;truck-meshalgo/0.4.0"` for the base adapter.
- `brep_kernel_version = "truck-modeling/0.6.0;truck-shapeops/0.4.0;truck-meshalgo/0.4.0"` when `boolean-ops` is compiled in.

The version string identifies the actual adapter dependency set used to create the payload. A payload must never be relabelled as an OCCT BREP. Backend conversion must be explicit and create a new immutable asset.

## Next conformance gate

Before runtime integration, extend the common backend suite to cover non-rectangular arcs, multiple holes, reversed extrusion, Boolean failure cases, serialization corruption/version rejection, tessellation deviation/limits, and STEP interop through the actual supported importer. Then compare CPU/RAM against OCCT and route only successful Truck capabilities through the application service.

## Upstream references

- [Truck source](https://github.com/ricosjp/truck)
- [Truck modeling crate](https://docs.rs/truck-modeling/0.6.0/truck_modeling/)
- [Truck mesh algorithm crate](https://docs.rs/truck-meshalgo/0.4.0/truck_meshalgo/)
- [Truck shape operations crate](https://docs.rs/truck-shapeops/0.4.0/truck_shapeops/)

### Native topology addresses (v1)

The adapter now exposes a separate **TopologyInspection** capability. Its
owned catalog enumerates the validated solid's shells, native vertex
positions, edges (vertex indices and curve class), and oriented face wires
(including holes and shared edges). It is independent of render-triangle
ordering or tessellation. The neutral catalog checks index bounds, closed
wires, and opposite oriented edge incidence. The Truck decoder checks
compressed edge and vertex indices before calling the upstream extractor.

`NativeTopologyReview` reads the verified immutable native sidecar (or
staged native object) for an up-to-date feature result. The address envelope
includes project, feature and result asset UUID, input fingerprint,
evaluator, actual B-rep SHA-256 and byte length, backend/format/version,
plus shell, kind and catalog index. A reference survives saving and
reopening that exact result. Stale features, changed result assets,
different projects, missing elements and mismatching object bytes are
rejected. No reference is automatically remapped after recomputation,
including Boolean split/merge: semantic topology naming is a separate
milestone. These are definition-local addresses, not component placements.

Read-only command (requires the matching Truck feature configuration):
```sh
cargo run -p mecha-application --features truck-kernel --example inspect_native_topology -- project.json FEATURE_UUID
```
Use `truck-boolean` instead of `truck-kernel` when inspecting a project whose
payload was produced by the Boolean-enabled kernel. This command lists
native face references and shell counts. Persistent feature references
across recompute are not yet implemented.

### Desktop native topology workbench

In a Truck-enabled desktop build, open **Extrude Feature → Feature history
→ Inspect native topology** on an up-to-date feature. A bounded background
worker reads the staged result or its verified saved sidecar (32 MiB native
payload limit); a stale session/revision/result is discarded. The panel
browses shells, face/edge/vertex indices and can copy the verified native
reference JSON. A selected visible occurrence displays an X-ray purple
outline using its actual component world transform. Straight edges use their
native vertices, and curved edges use up to 33 native parametric samples
(display only, global sample budget). If curve sampling is unavailable,
only endpoints are shown and the outline is explicitly marked partial.
Upstream hidden solid results remain catalog-only. The overlay does not
replace display meshes or determine dimensions. For direct edge or vertex selection, choose that category, choose a visible
occurrence, and enable **Pick in viewport (X-ray)** (close Sketch Workbench
first). The picker uses projected vertices/straight edges and sampled native
curves, not display triangle IDs. It is bounded to 32,768 pick primitives and
an eight-logical-pixel search radius. Multiple different addresses within one
pixel of the nearest candidate are deliberately refused; rotate/zoom or use the
catalog. Multiple segments of one curve count as one edge. Unavailable curved
edges are excluded and counted. Native picking supersedes ordinary component
picking, and stale session/result/category/occurrence events are rejected.
For faces, select **Face → Pick front face of selected occurrence**. The
kernel tessellates individual trimmed B-rep faces in compressed topology
order at the same 0.5 mm chord tolerance used by the desktop feature worker;
each tessellated face's oriented wire indices are checked against the native
face. A global 32,768-triangle retained-data budget and a topology complexity
preflight withhold picking for large or incomplete results. If any face lacks
valid trimmed triangles, face picking is disabled for the whole occurrence
rather than selecting a rear face behind a missing front face. Screen-space
triangle containment and interpolated camera depth select the frontmost
native face of the inspected occurrence. Coincident depth candidates are
refused. Through holes have no cap triangles across the opening; no
pixel-radius dilation is applied to face picks. Other components are not
occlusion-tested, and tessellated boundaries remain approximate. Full
scene-depth-aware selection remains separate work.

The exact Top camera now derives its horizontal basis directly from yaw;
it no longer normalizes a nearly-zero horizontal view vector at a vertical
pitch. Regression tests check an orthonormal basis and actual face clicks
through the desktop viewport.

### Fixed planar-face sketch datum

A verified planar native face exposes its analytic plane origin, unit local
basis and oriented normal (not a fitted mesh normal). In Native topology,
select one visible occurrence with an existing rigid assembly body. Choose
outward or inward normal and an optional outward offset in millimetres.
**Create fixed datum and sketch** creates the body-local reference frame
and empty sketch in one undoable transaction, then opens Sketch.

This is an **authored fixed datum**. It follows the body's rigid placement,
not an extrusion thickness change or a face's new position after rebuild.
Reinspect and author a new datum if the intended surface moves. A shared
generated asset, superseded occurrence, curved face, missing body, non-rigid
placement or stale document revision cannot create the datum. The selected
occurrence is displayed explicitly; picking still does not check occlusion
by other components. For a blind Pocket with inward orientation, include
the outside-start offset in the total cutter length. Trimmed-profile
clearance and Boolean validity are checked by the existing feature workflow;
the plane alone does not guarantee a legal cut. No general topological
naming or semantic cap attachment is claimed.

Regression fixture: a 60 × 35 × 6 mm native plate, rotated 90° about Z
and translated in its assembly. A 0.2 mm outward start and inward normal,
with a 2.2 mm cutter, produce a 12 × 8 mm off-center relief with a floor
at target-local Z = 4 mm. The native result includes all four expected
floor corners. The datum/sketch transaction survives undo and redo,
the project and native sidecars reopen, and a stale transaction is refused.
A translated twin sharing the generated asset, a missing rigid body,
an edge selection and nonfinite offset all refuse datum creation.

### Authored extrusion end-cap support (schema v16)

The optional **Create sketch following end cap** action supports a narrow
parametric workflow: the unique positive terminal face of a global-XY
New Solid extrusion, a unique rigid occurrence, and an inward-facing sketch
with at least 0.01 mm outward offset. The sketch stores the source feature,
source sketch, profile signature, occurrence and offset, not a transient
face index. Existing fixed datums migrate unchanged from v15; an authored
cap sketch can only drive a direct Pocket of its supporting extrusion.
The reference frame itself remains fixed for assembly consumers.

The sketch resolver derives target-local Z from the current authored
extrusion distance plus offset; its original in-plane coordinates are
unchanged. The geometry worker independently verifies the positive analytic
cap against the fresh upstream native B-rep before evaluating the Pocket.
An unsupported profile identity, shared target, non-rigid transform,
ambiguous/missing cap, stale geometry or mismatched cutter plane is refused.
Whole-batch publication retains last-good results on failure. The viewport
uses the same authored plane while editing the cap sketch. This is not
general persistent naming or remapping of arbitrary Boolean-generated faces.
Sources with authored frame attachments are not supported by this slice.

Regression: the existing rotated 60 × 35 mm plate changes from 6 to 8 mm;
the 12 × 8 mm recess remains open at Z=8 mm, with floor at Z=6 mm and
unchanged XY corners. The top native face includes the inner opening wire.
The old 6 mm B-rep must fail the new 8 mm cap check even when supplied with
the analytically shifted plane. Undo/redo and saved reopen preserve the
dependency; the original fixed-frame regression remains a separate control.

### Tilted and translated extrusion end caps (schema v17)

End-cap attachment also supports an extrusion authored on a rigid body-local
source reference frame. The source plane is the frame baked into the root's
native B-rep coordinate system, distinct from the generated occurrence's
assembly placement. The new optional source-plane receipt records the source
frame identity and exact rigid plane at selection. Legacy v16 cap sketches
retain implicit global XY; ordinary fixed datums are unchanged.

For thickness-only editing, the resolver shifts the original cutter plane
along the recorded source normal, preserving its in-plane coordinates and
inward orientation. The same signed plane-coordinate check verifies the
actual positive cap and cutter placement in the worker before subtraction.
The viewport and feature worker use the same resolved sketch plane. A moved,
rotated, reattached or non-rigid source frame is deliberately refused rather
than guessing how to remap the sketch. The old dependent Pocket/sketch must
be removed or re-authored before rebuilding with the changed source plane;
inspect the new face to create another attachment. This is still a direct
Pocket, not general topology naming.

Regression: a source plane translated (17, −11, 25) mm and tilted 0.7 rad
about X, followed by an independently rotated and translated assembly
occurrence. A 6-to-8 mm plate edit must preserve all four 12 × 8 mm opening
and 2 mm floor corners in source-plane coordinates, with a real native inner
wire on the end cap. Old native geometry, changed source-plane placement,
and shared targets are negative controls. Save/reopen and undo/redo are
checked, including migration of a v16 global cap.

### Explicit moving source-frame support (schema v18)

A separate **Create sketch following movable source** option opts a framed
extrusion's direct Pocket into following its source datum's rigid motion.
The source owner UUID and original source plane are retained. Existing v17
framed receipts remain fixed-source attachments; global-XY and fixed datum
behavior is unchanged. The source frame and owning component must remain
the same, the source chain must be rigid and independent of the generated
target occurrence (no shared ancestry or generated source components).
Reattachment, shared targets, changed profile identity, and non-rigid
sources are refused. The original body-local reference frame stays fixed.

The resolver converts the original picked cutter frame to the original
source's local coordinates, replaces its normal coordinate with the
authored distance plus offset, then maps that frame through the current
source plane and independent occurrence placement. The geometry batch
passes the current root plane to the downstream worker with the newly
staged upstream B-rep; the worker verifies the actual analytic end cap and
cutter direction/offset in that plane before subtraction. Whole-batch atomic
publication and revision checks still apply.

Regression uses the tilted and translated 60 × 35 mm plate with independent
occurrence placement: after the 6→8 mm edit, move its source owner by
(13, 7, −4) mm and rotate it 0.44 rad around Y. The opening and floor must
retain their original source-local 12 × 8 mm footprint and 2 mm depth,
and the sketch axes must stay aligned in source-local coordinates. The old
native plate at the previous source pose must fail the current cap check.
Save/reopen and undo/redo preserve the moved result; legacy v17 fixed-source
behavior and refusal of non-rigid or coupled sources remain separate controls.

### Direct analytic through-hole on an original extrusion

The Native topology panel's **Add through-hole to source profile** command
uses the unique positive terminal cap of a visible original New Solid
extrusion. Enter X/Y in the original source sketch coordinates and diameter
in millimetres. No simulated rigid body is required. The command explicitly
edits the original sketch and its selected profile signature in one
revision-bound undoable transaction, then uses normal native extrusion
recompute. A new exact circular inner wire is swept through the whole
solid; no polygonized circle or arbitrary curved Boolean is substituted.

Preflight runs analytic profile classification on the proposed new circle,
requires exactly one additional Hole loop and preserves all existing
entities. Outside, crossing, tangent, overlapping and enclosing circles
are rejected rather than cutting an unexpected region. Shared occurrences,
shared source sketch consumers, downstream features/cap dependencies,
non-rigid placement, stale references and non-terminal faces are refused.
This is a profile edit, not an independent Hole history operation. The
feature retains its original ID; existing publication preserves last-good
geometry if a rebuild fails. Existing persistence now recognizes a closed
single circular/full-turn-arc profile or two curved boundaries rather than
requiring at least three sketch entities for every feature.

The curved Boolean path is not qualified for blind holes: in local probes
of a 60 × 35 × 6 mm plate and 4 mm circular cutter, both blind and through
subtractions returned topology that failed the adapter's independent
closed-manifold/geometric-consistency validation. This workflow therefore
uses the supported exact extrusion-with-inner-wire operation, not relaxed
validation. General circular blind pockets, arbitrary target holes and
independent hole history remain future work.

The direct-hole desktop regressions use a rectangular 60 × 35 mm plate and a
single-circle 60 mm diameter extrusion with an off-center 4 mm hole. Both
open rims retain native rational circular curves with measured 2 mm
radius; the face picker misses the hole center and hits nearby material.
Thickness 6→8 mm, same occurrence ID, undo/redo, saved B-rep reopening,
duplicate hole, tangent/outside input, stale receipt and shared-profile
refusals are exercised. No assembly body is added to either fixture.

### Separate blind circular Pocket on a verified convex straight prism

The generic curved Boolean limitation remains. The explicit adapter
capability `ConvexPrismBlindCircle` extends the original rectangular-only
`RectangularPrismBlindCircle` contract to straight, strictly convex polygon
prisms (3–256 sides), without pre-existing cuts. Native topology preflight
matches opposite cap vertices, verifies corresponding straight edges and
each oriented planar side, and checks every other corner against every
edge's inward half-plane. Circle containment is a signed distance to the
actual sides, not an AABB. Slanted, concave, collinear, curved, previously cut
and ambiguous prisms are refused. The circle must clear all sides and leave
a floor (at least 0.01 mm nominal clearance/floor, minimum diameter 0.2 mm).
The original rectangular-only capability still enforces its original scope.

The worker deep-clones the validated target, constructs a circular cutter
with exact rational arcs, trims only the positive cap with its reversed
entrance wire, and joins the inverted cylindrical side and floor faces with
shared edges. Both closed-manifold and native geometric consistency checks
must pass. This is not a mesh cut or a relaxed Boolean fallback. Native
serde JSON parsing now explicitly enables full float round-trip precision
for curved control points; native topology survives serialization exactly
in the kernel regressions.

The Native topology workbench exposes **Create blind circular Pocket** using
X/Y in the original source sketch, diameter and physical blind depth. This
requires an existing rigid body and a unique verified positive cap. The
command authors a separate cap-supported circle sketch, reference frame and
Pocket in one transaction, then uses the normal atomic feature rebuild.
The cutter travels 0.2 mm beyond its physical depth to start outside the
surface. The existing cap worker checks the current root plane and native
cap before dispatching a single-circle blind Pocket through this explicit
capability; other profiles still use the original Boolean path. The
original source-profile through-hole workflow is unchanged. No arbitrary
curved Boolean or multi-cut/cylindrical target claim.

Regression: a 60 × 35 × 6 mm rectangular prism, 4 mm diameter and 2 mm
depth, on both global and tilted/translated native planes. Exact native
opening and floor circle radii, preserved outer boundaries, valid closed
solid, immutable target bytes, saved/reopened geometry and invalid
tangent/deep/mismatched target rejection are verified by the kernel.
The desktop test creates a separate Pocket on a rotated occurrence,
checks actual opening versus floor by projected picking, changes plate
thickness from 6 to 8 mm while preserving the 2 mm recess, exercises
undo/redo and saved reopen, and rejects a later too-thin plate without
publishing a partial batch.

Additional convex regression: triangle, rotated rectangle and hexagon on a tilted/translated source plane, verified exact opening/floor radii, closed native shell, immutable original and exact native serialization. Diagonal-side escape, concave and slanted targets and repeat cuts are refused. The desktop hexagon exercises the same thickness-following, undo/redo, save/reopen and rollback checks as the rectangle.

### Multiple disjoint blind circular cavities

`ConvexPrismBlindCircles` accepts 1–16 requests on the same original
convex prism cap. Each circle is proven inside the native polygon and
every pair must have more than 0.01 mm between their disks, regardless of
depth. The full set is checked before construction. Each cutter supplies
its own exact circular entrance, cylinder and floor; all entrance wires
are trimmed into the native cap at once. The original shape is immutable.
The backend supports different cavity depths; the desktop workbench
authors a single separate Pocket with multiple editable circle entities
and independently adjustable depths. **Add another blind circle** adds
a row; the feature is created atomically, with one history entry. This uses existing cap support/profile identity; schema v19 records individual physical depths by stable sketch-entity UUID.
Ordinary New Solid and non-cap Pocket still refuse disconnected profiles.
Separate chained cut features, arbitrary pre-cut base solids and mixed arbitrary
profiles are not claimed supported.

Kernel regression uses three distinct diameters/depths, verifies all
native opening and floor rims and exact serialization, and refuses
overlap, tangency, invalid floors, mismatched heights and invalid counts.
The desktop regression authors two disjoint circles on a hexagonal
plate, checks native floor picking at both centers and the untouched cap,
rebuilds from 6 to 8 mm, tests undo/redo and save/reopen, and verifies
that invalid thickness cannot partially publish any result.

Schema v19 stores an optional `blind_circle_depths` list in the Pocket
feature, never a face index. An empty list retains all v18 shared-depth
semantics. For an explicit list the entity IDs must exactly cover the
selected circles, without duplicates; the cutter travel is the greatest
physical depth plus cap offset. Legacy schema inputs containing the field
are rejected rather than silently changing intent. Individual edits mark
the feature stale and participate in its evaluation fingerprint even when
the greatest depth stays unchanged. In the feature history, each mapped
circle has its own physical-depth editor; a valid legacy multi-circle
Pocket can opt into individual depths. The worker rejects stale, invalid
or non-circular mappings and preserves previous geometry on failure.

### Edit an existing circular Pocket group
In feature history, **Edit hole group on original cap** opens the original
native root catalog, even though that root is hidden behind its terminal
Pocket. **Load existing hole group** retrieves the authored circle IDs,
local sketch coordinates, diameters and physical depths. Add, move,
resize, remove or change depth, then **Apply hole group and rebuild**.
Existing circles preserve UUIDs; new rows receive new UUIDs. The Pocket
and source sketch IDs remain unchanged. A single atomic sketch/feature
transaction updates the profile signature and depth map, with undo/redo
and standard atomic geometry regeneration. Removing every hole is not
supported here (use feature deletion); constrained sketches, shared
results, extra feature consumers, stale or ambiguous native results and
non-circular groups are refused. The original verified native convex
prism preflights all proposed cavities before committing an edit. The
editor is not a general curved Boolean or chained Pocket operation.

### Combine original circular through-holes with blind Pockets

`PerforatedPrismBlindCircles` permits a strictly convex, straight polygon
extrusion with 1–16 original full-circle inner profile loops and up to 16
disjoint blind cavities. The exact original authored extrusion request
and current source plane must reconstruct **byte-identical native B-rep**
to the immutable upstream solid, including after deserialization. The
worker carries the matching root source sketch, not just its cap height.
The topology review only offers the qualified path after the backend
certifies that equality. No circle is inferred from display samples or
bounding boxes. Analytic signed distances to every polygon side and
center-distance margins between every through/blind disk are checked.
The original through-hole wires and cylindrical faces are left intact;
the new cavity wires are added to the positive cap with their own exact
walls and floors. Concave or curved outer profiles, noncircular inner
loops, prior arbitrary cuts or mismatched source receipts remain refused.

The existing direct blind Pocket and existing group edit controls work
on this qualified original extrusion, without changing project schema.
Kernel regression verifies exact through rims and two distinct blind
floors on both global and tilted/translated source planes, and rejects an
altered authored source or touching/overlapping disks. Desktop regression
adds and edits blind circles on a hexagonal plate already containing an
original through-circle, checks the through-hole remains open at both
caps, then exercises depth/ thickness changes, undo/redo and save/reopen.
