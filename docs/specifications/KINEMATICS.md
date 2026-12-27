# Kinematics and Assembly Analysis

**Status:** Deterministic mobility, four-bar position analysis, project-aware mobility and mating-frame diagnostics, plus revision-checked single-joint mating correction preview/apply with connected-joint impact reporting, are implemented. General nonlinear constraint solving and driven motion remain future work.

## 1. Purpose and boundary

Kinematics answers geometric motion questions: which relative motions are permitted, how many independent motions nominally remain, and where connected links move for a prescribed input. It is separate from dynamics, which calculates the effects of mass, force, torque, contact, and time integration.

The mecha-kinematics crate is backend-independent. It does not depend on egui, a CAD kernel, Rapier, a renderer, or any model provider. It accepts stable body/joint IDs and explicit dimensions/angles. The desktop, test harnesses, and future external clients can call the same functions.

Implemented contracts:

- Planar and spatial Grübler–Kutzbach nominal mobility estimates.
- Validation of body/joint identities, grounded-body count, references, and analysis-mode compatibility.
- Application queries that adapt persisted project bodies/joints into the deterministic mobility service.
- Project-aware mating-frame checks that compose nested component-parent transforms with body-local reference-frame transforms, then report translation, orientation, axis, and permitted axial-offset residuals for each saved joint.
- Absolute user-configurable translation and angular tolerances; compatibility checks are read-only and never move components or frames.
- Diagnostics for disconnected bodies and positive/negative nominal mobility.
- A planar four-bar linkage position solver that returns both circle-intersection branches for a crank input angle.
- Link-length closure residual and a toggle/singularity indicator.

The desktop also provides a standalone Kinematics Workbench for the planar four-bar example (see Section 5). It is exploratory analysis only and does not create or modify saved project components.

Not implemented: general 3D loop closure, a general nonlinear constraint solver, collision/interference checks, joint-limit enforcement, motion laws, velocity/acceleration analysis, or dynamic simulation.

## 2. Coordinate and unit contract

- Lengths are meters.
- Angles are radians.
- The persistent project convention remains right-handed, +Z-up, with component transforms stored as active local-to-world quaternions in [x, y, z, w] order.
- The current four-bar solver is a local planar 2D calculation in the XY plane. Its ground pivots are (0, 0) and (ground_m, 0). It does not modify project component transforms.
- Callers must convert degrees/mm and assembly-local coordinates at the UI or import boundary. The numerical core must not guess units.

## 3. Mobility model

The kinematics crate accepts an AssemblyModel containing rigid Body entries, ideal Joint entries, and a KinematicMode. The project layer persists the corresponding AssemblyBody, AssemblyJoint, and ReferenceFrame records. The application service validates the project snapshot and maps saved bodies/joints into the numerical input model; the desktop does not reconstruct a second solver model.

Exactly one body must be grounded. Every joint must have a unique ID, non-empty name, two distinct body references that exist in the model, and a type supported by the selected mode. Body and joint IDs share one uniqueness set.

Supported ideal joint freedoms:

| Joint | Planar DOF | Spatial DOF |
|---|---:|---:|
| Fixed | 0 | 0 |
| Revolute | 1 | 1 |
| Prismatic | 1 | 1 |
| Cylindrical | Not supported | 2 |
| Universal | Not supported | 2 |
| Spherical | Not supported | 3 |

The first mobility estimate uses the classical Grübler–Kutzbach forms:

- Planar: M = 3 (n - 1 - j) + Σ fᵢ
- Spatial: M = 6 (n - 1 - j) + Σ fᵢ

n is the number of bodies, j is the number of joints, and fᵢ is the relative DOF of each joint. One grounded body is included in n. The report labels positive results Underconstrained, zero NominallyConstrained, and negative NominallyOverconstrained.

This is a topological estimate under the formula's independence assumptions. It is not proof that a physical mechanism has that many independent motions. Special geometry, dependent constraints, redundant loops, singular positions, and non-generic joint-axis arrangements can change actual mobility. A negative result is a diagnostic for further analysis, not an automatic rejection.

Graph connectivity is checked independently. Bodies not reachable from the grounded body are returned explicitly; the service does not auto-ground or delete them.

## 4. Mating-frame compatibility checks

The application service validates the saved project before evaluating each joint. It composes the component's parent chain from root to leaf, then composes the reference-frame transform in body-local coordinates. The resulting world poses use meters and active [x,y,z,w] quaternions.

Scaled components or reference frames are rejected for rigid-body analysis. The current rigid-body solver does not model scale in the body transform. Invalid project topology, missing body/frame references, and frame ownership mismatches are reported as errors; a geometrically incompatible but structurally valid pair returns a residual report.

The implemented ideal-geometry checks are:

| Joint | Required alignment |
|---|---|
| Fixed | Origins coincide and full orientations coincide |
| Revolute | Origins coincide and local +Z axes are collinear; spin about the axis is free |
| Prismatic | Local +Z axes are collinear and the origins lie on the same axis line; axial separation is free |
| Cylindrical | Same axis-line requirement as prismatic; spin and axial translation are free |
| Spherical | Origins coincide; relative orientation is free |
| Universal | Origins coincide and the local +Z axes are perpendicular |

Axis-line alignment treats parallel and anti-parallel directions as equivalent. The report includes translation residual, orientation/axis angular residual, and permitted axial separation where relevant. The Assembly Workbench exposes independent translation tolerance in millimeters and angular tolerance in degrees, converts them to SI/radians at the boundary, and labels every joint as compatible or needing adjustment.

The compatibility service is read-only. It does not infer a joint from touching geometry, move a component, or snap a frame.

### 4.1 Single-joint correction preview

`preview_mating_frame_correction` creates a deterministic, read-only proposal for one selected joint. The caller selects a non-grounded endpoint body; the opposite endpoint is held stationary. If the selected body belongs to a part nested inside an assembly, the application repositions the nearest containing assembly as a rigid subassembly. If the selected body is attached directly to an assembly component, that assembly itself is repositioned. Descendant-local transforms are preserved. The proposed correction preserves the joint's permitted freedoms (for example, axial separation for prismatic/cylindrical joints and spin about the revolute axis).

The proposal is not just a transform. It is bound to the project revision and mating-frame tolerance used to calculate it. It includes:
- The identity and original/proposed component-local transforms of the component being repositioned (which may be a containing assembly rather than the leaf part).
- The selected joint's before/after mating-frame residual report.
- Every descendant component that moves with the selected component.
- Every joint connected to a body on that descendant set, with before/after compatibility, constrained translation residual, and angular residuals where applicable.

The Assembly Workbench displays this impact report and discards the preview when the document revision or tolerance changes. The user sees which component/subassembly will move and is warned that the entire descendant subtree moves rigidly. Universal joints whose current axes do not define a unique minimum-change perpendicular target are rejected as ambiguous; grounded bodies and non-endpoint bodies cannot be selected for movement.

This is a one-joint geometric proposal, not a simultaneous assembly solver. A joint may improve while another connected joint becomes incompatible; that effect is shown in the impact list and is not optimized away. Preview is read-only. Applying a proposal is a separate operation that requires explicit user confirmation, recomputes the proposal against the current document revision, rejects tampered/stale previews, and commits one undoable component-transform command. Apply does not alter bodies, frames, joints, or geometry assets.

### 4.2 Deterministic geometric candidate screening

The kinematics crate exposes an initial `suggest_coaxial_joint_candidates` service. It accepts analytic cylindrical-feature descriptors supplied by a CAD adapter, expressed in one MechaLab assembly frame in meters. It screens pairs on distinct occurrences using four explicit measurements:

- Axis angular residual, treating parallel and anti-parallel axes as equivalent.
- Distance between the two infinite axis lines.
- Difference between the two cylinder radii.
- Overlap of their finite axial intervals.

Candidates are ranked by normalized geometric residuals and overlap, with hard limits on feature count, pair evaluations and retained candidate count. A bounded heap retains the best-ranked results without storing every possible pair. Each feature carries the persisted MechaLab component UUID plus the exact source-asset SHA-256; source occurrence/definition/feature IDs remain provenance only. The result records both component UUIDs, source digests, CAD IDs, and the exact tolerances and residuals used. This keeps two separate imports of the same source file distinct. Feature IDs are ephemeral and scoped to the exact source asset; they are not persistent component identities or re-import matching keys.

A coaxial cylindrical pair does not determine whether the intended joint is revolute, prismatic or cylindrical. The service therefore returns those as possible joint kinds without selecting one. It does not create a joint, infer a mating frame, ground a body, or mutate the project. The user must choose the intended relationship and review a separate mating-frame/constraint preview.

This is an initial deterministic screening API. The native XCAF protocol-v3 helper now extracts analytic cylindrical faces into definition-local import staging; the remaining integration is to compose each occurrence path, bind the feature to the reconciled project component UUID, and present candidates in the desktop. Triangle meshes are not reverse-engineered into analytic cylinders for this feature, and names, face-array order, centroids or approximate proximity are not accepted as identity evidence.

## 5. Four-bar position solver

FourBarSolver accepts four positive finite lengths:

- Ground link between fixed pivots.
- Input crank.
- Coupler.
- Output rocker.

The four lengths must satisfy the strict polygon inequality so that a non-degenerate loop is geometrically possible at some pose. For a supplied crank angle, the solver intersects a circle centered on the crank pin (radius = coupler length) and a circle centered on the fixed output pivot (radius = rocker length).

Both PositiveNormal and NegativeNormal configurations are available. The branch is a geometric circle-intersection choice, not a claim about which assembly branch is physically installed. A caller should preserve a chosen branch across a motion sequence and handle branch merging at a toggle configuration.

Each solution returns crank/coupler/rocker angles, the two moving pin positions, a maximum link-length closure residual, and is_singular when the two intersection points merge within the numerical tolerance.

Errors are explicit for invalid lengths, impossible link sets, non-finite input, coincident circle centers, and an input angle with no closed configuration. The solver never fabricates a nearby pose to hide a failed closure.

## 6. Desktop Kinematics Workbench

The desktop toolbar's **Kinematics** action opens a standalone four-bar analysis window. It accepts ground, crank, coupler, and rocker lengths in millimeters plus a crank input angle in degrees. The UI converts these values at the boundary to meters/radians; the numerical core remains SI/radian-only.

The user can select the positive- or negative-normal circle-intersection branch. The workbench displays nominal planar mobility for the four-link/four-revolute topology, solved coupler and rocker angles, rocker-pin coordinates, maximum link-closure error, and a warning at a toggle/singular pose. A schematic preview draws the four links and pivots.

The Kinematics Workbench itself remains a standalone four-bar calculator and does not modify saved component geometry. The separate Assembly Workbench persists bodies, reference frames, and joints. It uses application-layer project queries for nominal mobility and mating-frame residuals, with configurable tolerances, and offers single-joint correction preview and explicit revision-checked apply with connected-joint impact reporting. Neither workbench currently solves general loop closure. The standalone four-bar has a 0.1–60 second driven-motion timeline with play, pause, reset, and scrub. The input law is constant angular acceleration; the core differentiates loop closure analytically to report crank, coupler, and rocker angular rates and accelerations, plus rocker-pin linear motion. The desktop reports rocker rates and pin speed and pauses at sampled failed or singular poses; it does not substitute another branch or certify reachability between samples. The schematic is not a saved assembly preview. GUI interaction has compile/CI coverage but has not yet received manual interactive Ubuntu testing.

## 7. Engineering-assistance boundary

A small language model may eventually help translate a natural-language request into a typed proposal, for example: “make a four-bar with a 40 mm crank and estimate its mobility.” It must not be the source of numerical truth.

The safe flow is:

1. An optional external client/model reads a versioned tool description and submits a structured proposal.
2. MechaLab validates units, IDs, references, and the current document revision.
3. Deterministic kinematics services calculate mobility or linkage positions.
4. The application returns numeric results, assumptions, diagnostics, and unsupported conditions.
5. Any document-changing proposal is shown to the user and only becomes a command after explicit confirmation.

Models must not create a constraint solution, silently infer unspecified dimensions, or label an unverified result as safe/certified. Core kinematics must remain fully usable with no model or network connection. The product does not bundle a model runtime in this milestone.

## 8. Verification and next solver gate

The tests cover a planar four-bar mobility count, joint freedom mapping, missing/multiple grounds, disconnected bodies, invalid joint references, unsupported planar joint types, both four-bar assembly branches, link-length closure residuals, impossible poses, and invalid dimensions/angles. Project-adapter tests cover nested transform composition, mating-frame translation/axis residuals, scaled rigid-body rejection, frame ownership, and non-mutating mobility reports. Correction tests cover grounded-body guards, fixed and prismatic alignment, preserved axial freedoms, leaf-body correction through a containing assembly, direct assembly-owned bodies, preserved descendant-local transforms, connected-joint impact reports, revision/tampering rejection, undo/redo, and ambiguous universal-axis rejection.

Before adding a general loop solver, benchmark and compare a small position-constraint implementation against independently computed mechanisms, including a four-bar through toggle positions. Add analytic Jacobians or automatic differentiation only after the target mechanism set and numerical tolerances are specified. A CAD kernel is not a substitute for a constraint solver.

## Local spatial constraint-state review

The Assembly Workbench now provides **Analyze current spatial constraints**,
separate from the existing nominal mobility count. It uses saved rigid
component and mating-frame poses, grouping bodies by connected joint islands.
In each compatible island the unknowns are independent world-space twists
of ungrounded bodies (six per body). Constraint rows are the differentiated
relative anchor positions and allowed orientation constraints: fixed (6),
revolute/prismatic (5), cylindrical/universal (4), spherical (3).
Axial translation rows account for rotation of the owning axis and the
actual anchor lever arms. Translation columns are scaled by a characteristic
length and rows normalized before SVD. A relative singular-value threshold
of 1e-8 estimates rank; near-threshold results are marked uncertain rather
than presented as confidently locked/mobile. The projection of the
nullspace onto each body gives its local twist dimension, not a sum of
independent generalized coordinates.

The result reports remaining local spatial DOF, dependent equations,
grounded/free/locked/mobile bodies, and floating islands. Incompatible
mating-frame islands withhold rank and identify the offending joints
while other islands are still evaluated. Limits, drives, contacts, masses
and finite-motion feasibility remain outside this review. A straight
four-bar toggle can have extra infinitesimal mobility without admitting
additional finite motion. Analysis is bounded to 48 bodies and 128 joints,
read-only, explicitly requested, and cached only for the current revision
and tolerance in the workbench. Select a reported body to inspect it.

**Suggest compatible mating frames** checks up to 1,024 pairs of existing
authored frames on the selected two bodies for the selected joint type.
It ranks compatible pairs by normalized geometric residual, omits already
used frame pairs in either order, and shows translation, angular and
permitted axial offset. Selecting a pair fills the existing joint form;
it never mutates geometry or creates a joint until the user explicitly
uses that form. No global constraint solve or CAD face-to-mate inference
is claimed.

Regressions: every supported joint type, a grounded locked body with
duplicate constraints, floating fixed pair and isolated free body,
incompatible island withholding, nonstraight closed four-bar (nominal
spatial count -2, rank 17 of 20 rows, actual local mobility 1), straight
toggle (rank 16, two instantaneous DOF), and candidate ranking with
duplicate exclusion and unchanged source document.

## Bounded finite assembly positioning

The Assembly Workbench's **Finite position preview** is a separate
position-only operation, not a replacement for the local rank review.
Select an unlimited revolute or prismatic joint from grounded A to moving B,
enter a relative angle in degrees or offset in millimetres along frame A's
positive Z axis, and explicitly preview. The solver holds ground fixed, sets
the driven frame's relative pose, and solves the remaining passive body
poses with normalized spatial residuals and damped least squares. It uses
central-difference world-twist Jacobians, a decreasing-residual line search,
small drive increments, and a bound on each passive pose change to avoid
accepting a remote solution. A final independent mating-frame validation
checks all joints in the selected island (0.0001 mm and 0.000001 rad).
A converged result lists each moving component's proposed pose for review.
Apply recomputes the revision-bound preview and commits all transforms as
one undoable batch. Failure, stale data, or altered previews do not edit the
project.

The first slice requires an initially compatible, nonfloating one-local-DOF
island with one ground, distinct rigid root body components, no descendants
on moving roots, and unlimited fixed, hinge and slider joints only. Limits,
other joint kinds, nested assemblies, collisions, external loads, finite
velocity through a singularity, and branch enumeration are not solved.
Budgets: 8 bodies and 16 joints per island, 120 increments (at most 1 degree
or 2% of characteristic length each), 480 nonlinear iterations total.
Nonconvergence is a refusal, not a proof of impossibility. The independent
planar analytic solver is used only as a test oracle, not in this solver.

Four-bar verification: 60 mm ground, 25 mm crank, 20 mm coupler, 20 mm rocker;
starting at 15 degrees. Both initial branches, in the XY plane and under a
common tilted/translated rigid placement, are compared against the analytic
circle intersection at each requested endpoint:

| Crank angle | Analytic closed positions | Finite solver result |
|---|---:|---|
| arccos(0.875) - 1° (27.955°) | 2 | each starting branch retained; rocker pin error < 0.0001 mm |
| arccos(0.875) (28.955°) | 1 tangent | both starts converge within 0.002 mm of oracle; no finite-velocity claim |
| arccos(0.875) + 1° (29.955°) | 0 | refusal; original document unchanged |

A tilted slider with a fixed follower also matches the prescribed 4 mm
world-axis translation, while a joint limit is refused. Tests cover
tampering, stale preview, fixed ground and atomic undo/redo.

## Assembly constraint states on the CAD viewport

The **Analyze assembly states** toolbar button and **Analyze current spatial
constraints** inside Assembly Workbench share one revision-bound local review.
The **Body states** switch shows or hides its annotations independently of
the workbench window. Each mark is keyed by the body and component occurrence
IDs, never by shared geometry asset. Its dot is the authored body origin,
projected through the same hierarchy and camera as the scene, with a colored
leader badge when space permits. Grounded (teal), locked (green), free (blue),
mobile (amber), violated (red), and numerically uncertain (violet) have
explicit text; reported local DOF and floating-island information appear when
available. This is an X-ray overlay, not an assertion of surface visibility,
physical contact, or finite-motion feasibility.

The viewport and workbench use the same cached calculation. Changes to
session, document revision (including undo/redo), or either mating tolerance
invalidate all old marks and require a new explicit analysis. An analysis
error also clears the marks. Ordinary camera/hover operations never run
the rank decomposition. Badges persist when the pointer leaves the view;
selected bodies receive an origin ring. On small or crowded views, some
badges are omitted to keep labels from overlapping, while visible origin
dots remain; **Select body by state** lists the full reviewed occurrences
and selects by ID. The shared CPU/GPU annotation pass also supports
origin-only projects while meshes load. Sketch editing and native geometry
picking suppress the scene labels to avoid conflicting editing cues.

This is read-only display/navigation: no mate, pose, material, geometry,
selection of a new reference frame, or hardware action is generated by
the marks. The local finite-position preview and Apply remain separate.

## Native planar mating datums

In the native topology panel, inspect the current native B-rep, choose the
exact component occurrence and select a planar face. **Assembly mating
datum** previews an independent fixed reference frame on an existing rigid
body. The backing plane's analytic origin and U/V/normal basis are used,
not the display triangles or a guessed face center. Signed U/V/normal
offsets (±1000 mm) shift the anchor in the original face basis; reversing
the normal also reverses V to retain handedness. A reviewed twist
(±360 degrees) rotates X/Y around the selected +Z without shifting the
anchor. The panel displays world origin, +X and +Z before **Create reviewed
fixed mating datum**. This is not a trimmed-face membership or fit test;
an explicit offset can put the datum outside the face.

The action creates a single frame, opens Assembly Workbench and selects its
owning body. It never creates a rigid body, sketch or joint, changes the
shared B-rep, or moves a part. Shared geometry is permitted only when the
specific current visible occurrence has its own unambiguous rigid body.
The session/revision-bound receipt is invalidated by any edit, including
undo; a newly published native result invalidates the old topology reference.
Saved frames follow their rigid body only, not later changes to the face.
Curved-face circular axes, edge-based in-plane direction and associative
mating datums are future work.

Slider frame suggestions preserve the existing geometric axis-line validator,
but list the **full orientation** separately and rank orientation-aligned
pairs first. A 90-degree twist or 180-degree reversed normal can share the
axis line yet conflict with finite slider positioning, which locks rotation;
the solver explicitly refuses this starting orientation rather than
silently realigning it. A cylindrical mate permits axial spin and keeps its
existing geometric rule. A positive orientation check is not a guarantee
of finite positioning, collision clearance or hardware motion.

## Native circular rim datums

In Native Topology choose **Edge**, pick the desired native rim (not a
whole cylindrical face), and select its exact body occurrence. Supported
Truck rational quadratic curves are certified by proposing a circle
from three native evaluations, then checking all homogeneous quadratic
Bezier spans. The plane residual and degree-four Bernstein coefficients
of the centered circle identity are bounded relative to the minimum
positive homogeneous weight. This is numerical analytic certification,
not display-mesh sampling. Unsupported, degenerate, noncircular or
endpoint-inconsistent curves withhold the optional datum; the rest of
the catalog remains available. The current bounds are degree 2,
clamped, at most 32 control points and spans, radius 1 micrometre to
1000 m, relative equation coefficient tolerance 1e-10 and topological
endpoint tolerance 1e-8 m.

An edge retains the actual rim center, radius, station and canonical
axis line. Split arcs of a rim independently produce the same center
and axis; mouth and floor of a blind hole stay separate. Axis direction
uses the dominant component sign (near ties choose the first axis).
The perpendicular basis is a canonical local-coordinate choice, not
a mechanically keyed direction. **Circular rim axis datum** previews
the radius, center, signed axial anchor offset, optional normal reversal
and twist, and world origin and +X/+Z. Review these before creating a
fixed frame; no body, joint, geometry or placement is silently changed.
A stale receipt cannot apply. A cylindrical mate can allow axial travel;
a revolute mate needs coincident anchors. Radius does not establish
clearance, cylinder surface validity, or shaft/bore interference.

## Edge-defined mating orientation

The native face and circular-rim datum panels now offer an **In-plane +X
direction** selector. Select one verified native straight line edge from the
same shell: for a planar datum it must belong to the actual face boundary
(including inner wires), and for a rim it must be perpendicular to the
certified axis. The selector lists the exact edge address, length and
body-local endpoints, not a tessellation edge. It shows up to 128 eligible
directions in stable catalog order. Curved edges, unrelated face edges,
degenerate lines below 10 nm and oblique directions (absolute axis dot
product greater than 1e-8) are refused, not silently projected to the plane.
The selected edge is checked against the same immutable native result as
the datum, and the selected occurrence is unchanged. Changing the datum
or occurrence resets the selection.

The ordered native endpoints define +X. The user may reverse the edge,
reverse +Z, or add a reviewed twist. The original face/rim origin and
offset basis remain unchanged, so choosing an edge never silently relocates
a hinge anchor; radial offsets on rim datums are still refused. World
origin and +X/+Z are previewed before the single fixed frame is applied.
A right-angle edge choice can therefore distinguish two geometrically
coaxial slider mates with different locked orientations. This does not
automatically move a body, create a joint, establish physical clearance,
or promise associative edge naming through rebuilds.

## Align and create a reviewed joint

In Assembly Workbench choose body A/B, their existing reference frames,
joint type and name. **Create joint at current pose** remains the existing
no-movement action. In **Align before creating a joint**, explicitly choose
one ungrounded root leaf occurrence and click **Preview alignment (no joint
yet)**. The service creates the proposed joint only in a scratch document,
reuses the existing mating correction geometry, and reports the world
anchors, original/proposed component origin, rotation delta and connected
joint residuals. The stationary body and all other components remain fixed.
The CAD viewport also displays an X-ray ghost of the exact moving
occurrence in its proposed pose, with the original and proposed mating
anchors. Teal means geometrically applicable; red means blocked by the
review, not a collision. A small complete mesh is drawn as wireframe;
dense or decimated meshes use oriented local mesh bounds, and missing or
stale mesh data shows anchors only. The displacement line is not a swept
path. Ghosts never enter render/picking targets or alter the document;
they are hidden during sketch/native picking, busy work, closed Assembly
Workbench, and stale form/session/revision/tolerance. The viewport
illustration uses the same projection on CPU and GPU.
For example a moving component initially rotated 90 degrees about +Z with a
10 mm local X anchor has world anchor (0,10,0) mm; aligning it to an identity
fixed datum at world zero places the component origin at (-10,0,0) mm,
not at world zero. A prismatic mate preserves its axial separation while
aligning the full orientation.

This first mode refuses nested moving components, descendants, grounded
moving bodies, duplicate frame pairs, new limited joints, and any affected
existing joint that would be outside geometric tolerance. Connected limited
joints are withheld for a separate limit review; connected prismatic joints
also require the full orientation check, not just axial collinearity. A
proposed mate that passes cannot override a blocked existing connection.
The scratch command batch must produce exactly the intended one-transform
and one-joint document; implicit changes to CAD dependencies are refused.
**Align and create joint (one undo)** recomputes the preview against the
current session, revision, tolerance and source records and commits both
commands as one history step. Discard, changed form selections, stale
receipts or failed checks leave the live project unchanged. The old
post-joint correction remains a distinct explicitly reviewed workflow.
The combined desktop alignment action now additionally requires **Check
alignment path**. Each supported motion segment uses linear interpolation of the
body origin plus shortest-arc rigid rotation; ambiguous half-turns remain
unverified. The optional **Use offset detour** route adds an explicit world
XYZ translation (0.001–1000 mm in total), aligns while offset, then returns
to the same reviewed destination. All three segments share the interval
budget and check every stationary occurrence; warnings report the segment
as a fraction of the entire three-segment route, not elapsed time.
Changing the detour or gap invalidates the review; Apply rechecks the exact
selected route. This is a bounded user-authored detour, not automatic
pathfinding. A blue trace of the full local bounds center
illustrates this path (not a collision sample). Review transforms complete,
digest-verified source mesh bounds for every stationary occurrence, including
the intended mate; at each interval midpoint the moving box is inflated by
half the interval translation plus the rotational chord bound
\(2r\sin(	heta/4)\), where r is the maximum distance of the local bounds
corners from the body origin. Disjoint inflated boxes certify the required
gap for the whole interval; undecided intervals subdivide with bounded work.
Endpoint touching, insufficient separation or overlap is a possible warning,
not exact collision evidence. Missing/stale meshes, meshless leaves, half
turns or exhausted interval budgets are unverified. Apply is disabled
without a clear current review and rechecks on click; the original geometric
transaction still validates the mate. This is not a general search for alternative paths, an exact
surface/contact test, or load or real hardware verification.
Create joint at current pose remains separate.
