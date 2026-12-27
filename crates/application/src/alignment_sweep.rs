//! Continuous conservative clearance for a single reviewed root-leaf alignment.
//! Only the declared body-origin linear / shortest-arc rotation path is checked.
use crate::{
    DocumentSession,
    clearance::{ClearanceTolerance, MAX_CLEARANCE_COMPONENTS, WorldAabb},
    geometry_query::build_world_transforms,
    live_measurement::CachedMeshBounds,
    pre_joint_alignment::NewJointAlignmentPreview,
    saved_clearance::world_bounds,
    sketch_placement::RigidTransform,
};
use mecha_domain::Transform;
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

pub const PATH_LABEL: &str = "Linear body origin + shortest-arc rotation";
/// Both routes use identical rigid interpolation within each segment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum AlignmentRoute {
    #[default]
    Direct,
    /// Translate away in world coordinates, align at that offset, return.
    Offset { world_m: [f64; 3] },
}
impl AlignmentRoute {
    pub fn label(self) -> &'static str {
        match self {
            Self::Direct => PATH_LABEL,
            Self::Offset { .. } => "Offset → align → return (world axes)",
        }
    }
    fn paths(self, start: &Transform, end: &Transform) -> Result<Vec<Path>, String> {
        match self {
            Self::Direct => Ok(vec![Path::new(start, end)?]),
            Self::Offset { world_m } => {
                let length = Vector3::from(world_m).norm();
                if !length.is_finite() || !(1e-6..=1.).contains(&length) {
                    return Err("Detour offset must be 0.001–1000 mm in length.".into());
                }
                let mut away = start.clone();
                let mut approach = end.clone();
                for i in 0..3 {
                    away.position_m[i] += world_m[i];
                    approach.position_m[i] += world_m[i];
                }
                Ok(vec![
                    Path::new(start, &away)?,
                    Path::new(&away, &approach)?,
                    Path::new(&approach, end)?,
                ])
            }
        }
    }
}
const MAX_INTERVALS: usize = 16_384;
const MAX_DEPTH: u8 = 16;

#[derive(Clone, Debug, PartialEq)]
pub enum SweepStatus {
    Clear,
    PossibleInterference {
        occurrence: Uuid,
        name: String,
        interval: [f64; 2],
    },
    Indeterminate {
        occurrence: Uuid,
        name: String,
        interval: [f64; 2],
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct SweepReview {
    pub status: SweepStatus,
    pub gap_m: f64,
    pub checked_occurrences: usize,
    pub intervals: usize,
}
impl SweepReview {
    pub fn clear(&self) -> bool {
        self.status == SweepStatus::Clear
    }
}

struct Path {
    start: Vector3<f64>,
    delta: Vector3<f64>,
    orientation: UnitQuaternion<f64>,
    rotation: Vector3<f64>,
}
impl Path {
    fn new(start: &Transform, end: &Transform) -> Result<Self, String> {
        let a = RigidTransform::from_transform(start).map_err(|e| e.to_string())?;
        let b = RigidTransform::from_transform(end).map_err(|e| e.to_string())?;
        // The sweep normalizes quaternions; refuse a materially non-unit
        // authored pose rather than silently checking different geometry.
        for r in [a.rotation_xyzw, b.rotation_xyzw] {
            if (r.iter().map(|v| v * v).sum::<f64>() - 1.).abs() > 64. * f64::EPSILON {
                return Err("Alignment sweep requires unit rotations.".into());
            }
        }
        let q = |[x, y, z, w]: [f64; 4]| UnitQuaternion::new_normalize(Quaternion::new(w, x, y, z));
        let orientation = q(a.rotation_xyzw);
        let rotation = (orientation.inverse() * q(b.rotation_xyzw)).scaled_axis();
        if rotation.norm() >= std::f64::consts::PI - 1e-8 {
            return Err("Ambiguous half-turn: choose an intermediate pose first.".into());
        }
        let start = Vector3::from(a.translation_m);
        let delta = Vector3::from(b.translation_m) - start;
        Ok(Self {
            start,
            delta,
            orientation,
            rotation,
        })
    }
    fn bounds(&self, local: WorldAabb, t: f64) -> Result<WorldAabb, String> {
        let q = self.orientation * UnitQuaternion::from_scaled_axis(self.rotation * t);
        let origin = self.start + self.delta * t;
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in corners(local) {
            let v = origin + q * Vector3::from(p);
            for i in 0..3 {
                lo[i] = lo[i].min(v[i]);
                hi[i] = hi[i].max(v[i]);
            }
        }
        WorldAabb::new(lo, hi).map_err(|e| e.to_string())
    }
}

/// Display-only trace of a selected local point on the exact declared path.
pub fn alignment_trace(
    preview: &NewJointAlignmentPreview,
    point: [f64; 3],
) -> Result<[[f64; 3]; 17], String> {
    let path = Path::new(
        &preview.correction.original_component_transform,
        &preview.correction.proposed_component_transform,
    )?;
    Ok(std::array::from_fn(|i| {
        let t = i as f64 / 16.;
        let q = path.orientation * UnitQuaternion::from_scaled_axis(path.rotation * t);
        (path.start + path.delta * t + q * Vector3::from(point)).into()
    }))
}

/// Sample the same route for display; this is not the clearance algorithm.
pub fn alignment_route_trace(
    preview: &NewJointAlignmentPreview,
    route: AlignmentRoute,
    point: [f64; 3],
) -> Result<Vec<[f64; 3]>, String> {
    let paths = route.paths(
        &preview.correction.original_component_transform,
        &preview.correction.proposed_component_transform,
    )?;
    let mut trace = Vec::with_capacity(paths.len() * 16 + 1);
    for (index, path) in paths.iter().enumerate() {
        for i in if index == 0 { 0..17 } else { 1..17 } {
            let t = i as f64 / 16.;
            let q = path.orientation * UnitQuaternion::from_scaled_axis(path.rotation * t);
            trace.push((path.start + path.delta * t + q * Vector3::from(point)).into());
        }
    }
    Ok(trace)
}

fn corners(b: WorldAabb) -> [[f64; 3]; 8] {
    std::array::from_fn(|i| {
        std::array::from_fn(|a| {
            if i & (1 << a) == 0 {
                b.min_m()[a]
            } else {
                b.max_m()[a]
            }
        })
    })
}
fn separation(a: WorldAabb, b: WorldAabb) -> f64 {
    let g: [f64; 3] = std::array::from_fn(|i| {
        (a.min_m()[i] - b.max_m()[i])
            .max(b.min_m()[i] - a.max_m()[i])
            .max(0.)
    });
    g[0].hypot(g[1]).hypot(g[2])
}
fn inflated(b: WorldAabb, d: f64) -> Result<WorldAabb, String> {
    WorldAabb::new(b.min_m().map(|v| v - d), b.max_m().map(|v| v + d)).map_err(|e| e.to_string())
}
#[derive(Debug, PartialEq)]
enum PairResult {
    Clear,
    Possible([f64; 2]),
    Uncertain([f64; 2]),
}

fn check_pair(
    path: &Path,
    local: WorldAabb,
    obstacle: WorldAabb,
    gap: f64,
    budget: &mut usize,
) -> Result<PairResult, String> {
    let radius = corners(local)
        .iter()
        .map(|p| Vector3::from(*p).norm())
        .fold(0., f64::max);
    // Conservative floating-point allowance relative to the complete geometry
    // and origin magnitudes; touching never counts as a positive separation.
    let magnitude = path.start.norm()
        + path.delta.norm()
        + radius
        + Vector3::from(obstacle.min_m()).norm()
        + Vector3::from(obstacle.max_m()).norm();
    let eps = (256. * f64::EPSILON * magnitude).max(1e-9);
    let margin = gap + eps;
    for t in [0., 1.] {
        if separation(path.bounds(local, t)?, obstacle) <= margin {
            return Ok(PairResult::Possible([t, t]));
        }
    }
    let mut stack = vec![(0., 1., 0u8)];
    while let Some((a, b, depth)) = stack.pop() {
        if *budget == 0 {
            return Ok(PairResult::Uncertain([a, b]));
        }
        *budget -= 1;
        let middle = (a + b) * 0.5;
        let bounds = path.bounds(local, middle)?;
        if separation(bounds, obstacle) <= margin {
            return Ok(PairResult::Possible([middle, middle]));
        }
        let duration = b - a;
        // Any local point stays within this distance of its midpoint pose.
        // Expand the entire midpoint world box, covering the interval, not samples.
        let displacement = path.delta.norm() * duration * 0.5
            + 2. * radius * (path.rotation.norm() * duration * 0.25).sin()
            + eps;
        if separation(inflated(bounds, displacement)?, obstacle) > margin {
            continue;
        }
        if depth >= MAX_DEPTH {
            return Ok(PairResult::Uncertain([a, b]));
        }
        stack.push((middle, b, depth + 1));
        stack.push((a, middle, depth + 1));
    }
    Ok(PairResult::Clear)
}

/// Read-only, revision-bound proposal and complete current mesh bounds. All
/// stationary occurrences (including the intended mate) are checked; missing
/// leaf geometry is unverified. No physical contact or exact B-rep claim.
pub fn review_alignment_sweep<'a>(
    session: &DocumentSession,
    preview: &NewJointAlignmentPreview,
    gap_m: f64,
    lookup: impl FnMut(Uuid) -> Option<CachedMeshBounds<'a>>,
) -> Result<SweepReview, String> {
    review_alignment_route(session, preview, gap_m, AlignmentRoute::Direct, lookup)
}

pub fn review_alignment_route<'a>(
    session: &DocumentSession,
    preview: &NewJointAlignmentPreview,
    gap_m: f64,
    route: AlignmentRoute,
    mut lookup: impl FnMut(Uuid) -> Option<CachedMeshBounds<'a>>,
) -> Result<SweepReview, String> {
    ClearanceTolerance::new(gap_m).map_err(|e| e.to_string())?;
    if !preview.current(session) {
        return Err("Alignment preview expired.".into());
    }
    let c = &preview.correction;
    let fresh = crate::pre_joint_alignment::preview_new_joint_alignment(
        session,
        preview.joint.clone(),
        c.moving_body_id,
        c.tolerance,
    )
    .map_err(|e| e.to_string())?;
    if fresh != *preview || !fresh.can_apply() {
        return Err("Alignment proposal is blocked or changed.".into());
    }
    let doc = session.document();
    if doc.components.len() > MAX_CLEARANCE_COMPONENTS {
        return Err("Assembly exceeds the sweep occurrence budget.".into());
    }
    let moving = doc
        .components
        .iter()
        .find(|p| p.id == c.moving_component_id)
        .ok_or("Moving occurrence missing.")?;
    if moving.transform != c.original_component_transform
        || moving.parent_component_id.is_some()
        || doc
            .components
            .iter()
            .any(|p| p.parent_component_id == Some(moving.id))
    {
        return Err("Moving occurrence is no longer an independent root leaf.".into());
    }
    let paths = route.paths(
        &c.original_component_transform,
        &c.proposed_component_transform,
    )?;
    let components: HashMap<_, _> = doc.components.iter().map(|p| (p.id, p)).collect();
    let parents: HashSet<_> = doc
        .components
        .iter()
        .filter_map(|p| p.parent_component_id)
        .collect();
    let world = build_world_transforms(doc, &components).map_err(|e| e.to_string())?;
    let digests: HashMap<_, _> = doc
        .geometry_assets
        .iter()
        .map(|a| (a.id, a.mesh_sha256.as_str()))
        .chain(
            doc.generated_geometry_assets
                .iter()
                .map(|a| (a.id, a.mesh_sha256.as_str())),
        )
        .collect();
    let mut local = None;
    let mut obstacles = Vec::new();
    for occurrence in &doc.components {
        let Some(asset) = occurrence.geometry_asset_id else {
            if parents.contains(&occurrence.id) && occurrence.id != moving.id {
                continue;
            }
            return Err(format!(
                "No geometry for {}: sweep unverified.",
                occurrence.name
            ));
        };
        let b = lookup(asset)
            .filter(|b| digests.get(&asset).is_some_and(|d| *d == b.mesh_sha256))
            .ok_or_else(|| format!("Full current mesh bounds missing for {}.", occurrence.name))?;
        let bounds = WorldAabb::new(b.min_m, b.max_m).map_err(|e| e.to_string())?;
        if occurrence.id == moving.id {
            local = Some(bounds);
        } else {
            obstacles.push((
                occurrence,
                world_bounds(bounds, world[&occurrence.id]).map_err(|e| e.to_string())?,
            ));
        }
    }
    let local = local.ok_or("Moving mesh unavailable.")?;
    if obstacles.is_empty() {
        return Err("No stationary mesh to check.".into());
    }
    let mut budget = MAX_INTERVALS;
    let mut checked = 0;
    let mut status = SweepStatus::Clear;
    'pairs: for (occurrence, obstacle) in obstacles {
        checked += 1;
        for (segment, path) in paths.iter().enumerate() {
            let result = check_pair(path, local, obstacle, gap_m, &mut budget)?;
            let global =
                |interval: [f64; 2]| interval.map(|t| (segment as f64 + t) / paths.len() as f64);
            match result {
                PairResult::Clear => {}
                PairResult::Possible(interval) => {
                    status = SweepStatus::PossibleInterference {
                        occurrence: occurrence.id,
                        name: occurrence.name.clone(),
                        interval: global(interval),
                    };
                    break 'pairs;
                }
                PairResult::Uncertain(interval) => {
                    status = SweepStatus::Indeterminate {
                        occurrence: occurrence.id,
                        name: occurrence.name.clone(),
                        interval: global(interval),
                    };
                    break 'pairs;
                }
            }
        }
    }
    Ok(SweepReview {
        status,
        gap_m,
        checked_occurrences: checked,
        intervals: MAX_INTERVALS - budget,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cube(c: [f64; 3]) -> WorldAabb {
        WorldAabb::new(c.map(|x| x - 0.0005), c.map(|x| x + 0.0005)).unwrap()
    }
    #[test]
    fn quarter_arc_obstacle_missed_by_three_samples_and_inside_arc_clear() {
        let a = Transform::identity();
        let mut b = a.clone();
        b.rotation_xyzw = [
            0.,
            0.,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        let path = Path::new(&a, &b).unwrap();
        let moving = cube([0.04, 0., 0.]);
        let blocker = cube([0.0369551813, 0.0153073373, 0.]);
        for t in [0., 0.5, 1.] {
            assert!(separation(path.bounds(moving, t).unwrap(), blocker) > 0.01);
        }
        assert_eq!(
            check_pair(&path, moving, blocker, 0., &mut MAX_INTERVALS.clone()).unwrap(),
            PairResult::Possible([0.25, 0.25])
        );
        assert_eq!(
            check_pair(
                &path,
                moving,
                cube([0.015, 0.015, 0.]),
                0.,
                &mut MAX_INTERVALS.clone()
            )
            .unwrap(),
            PairResult::Clear
        );
        assert!(matches!(
            check_pair(&path, moving, blocker, 0., &mut 0).unwrap(),
            PairResult::Uncertain(_)
        ));
    }
    #[test]
    fn current_shared_asset_mate_is_not_exempt_from_sweep() {
        use crate::pre_joint_alignment::preview_new_joint_alignment;
        use mecha_domain::{
            AssemblyBody, AssemblyJoint, Component, ComponentKind, GeometryAsset, GeometryFormat,
            JointType, LengthUnit, ProjectDocument, ReferenceFrame, UpAxis,
        };
        use mecha_kinematics::MatingFrameTolerance;
        for blocked in [false, true] {
            let mut doc = ProjectDocument::new("Arc mate");
            let asset = GeometryAsset {
                id: Uuid::new_v4(),
                name: "Offset cube".into(),
                source_file_name: "cube.obj".into(),
                source_format: GeometryFormat::Obj,
                source_sha256: "a".repeat(64),
                source_byte_length: 1,
                mesh_sha256: "b".repeat(64),
                mesh_byte_length: 72,
                brep_sha256: None,
                brep_byte_length: None,
                brep_kernel_id: None,
                brep_format: None,
                brep_kernel_version: None,
                vertex_count: 3,
                index_count: 3,
                source_unit: LengthUnit::Meter,
                source_up_axis: UpAxis::Z,
                importer: "test".into(),
                importer_version: "1".into(),
                warnings: vec![],
                face_appearances: vec![],
                cylindrical_features: vec![],
            };
            let mut a = Component::placeholder("Stationary mate");
            let mut b = Component::placeholder("Moving copy");
            for c in [&mut a, &mut b] {
                c.kind = ComponentKind::Part;
                c.geometry_asset_id = Some(asset.id);
            }
            a.transform.position_m = if blocked {
                [-0.0030448187, 0.0153073373, 0.]
            } else {
                [0.1, 0., 0.]
            };
            let fixed_id = a.id;
            let ba = AssemblyBody::new("Fixed", a.id, true);
            let bb = AssemblyBody::new("Moving", b.id, false);
            let fa = ReferenceFrame::new(
                "Target",
                ba.id,
                Transform {
                    position_m: a.transform.position_m.map(|v| -v),
                    rotation_xyzw: [
                        0.,
                        0.,
                        std::f64::consts::FRAC_1_SQRT_2,
                        std::f64::consts::FRAC_1_SQRT_2,
                    ],
                    ..Transform::identity()
                },
            );
            let fb = ReferenceFrame::new("Moving", bb.id, Transform::identity());
            let joint = AssemblyJoint::new("Mate", JointType::Fixed, ba.id, bb.id, fa.id, fb.id);
            let moving = bb.id;
            doc.geometry_assets.push(asset);
            doc.components.extend([a, b]);
            doc.bodies.extend([ba, bb]);
            doc.reference_frames.extend([fa, fb]);
            let session = DocumentSession::new_clean(doc.clone()).unwrap();
            let p = preview_new_joint_alignment(
                &session,
                joint,
                moving,
                MatingFrameTolerance::new(1e-7, 1e-6),
            )
            .unwrap();
            assert!(p.can_apply());
            let bounds = cube([0.04, 0., 0.]);
            let lookup = |_| {
                Some(CachedMeshBounds {
                    mesh_sha256: doc.geometry_assets[0].mesh_sha256.as_str(),
                    min_m: bounds.min_m(),
                    max_m: bounds.max_m(),
                })
            };
            let r = review_alignment_sweep(&session, &p, 0., lookup).unwrap();
            if blocked {
                assert!(
                    matches!(r.status,SweepStatus::PossibleInterference{occurrence,..} if occurrence==fixed_id)
                );
            } else {
                assert!(r.clear());
            }
            let route = AlignmentRoute::Offset {
                world_m: [0., 0., 0.01],
            };
            let detour = review_alignment_route(&session, &p, 0.001, route, lookup).unwrap();
            assert!(detour.clear());
            let via = alignment_route_trace(&p, route, [0.04, 0., 0.]).unwrap();
            assert_eq!(via.len(), 49);
            assert!((via[16][2] - 0.01).abs() < 1e-12 && (via[32][2] - 0.01).abs() < 1e-12);
            assert!(via[48][2].abs() < 1e-12);
            assert!(
                review_alignment_route(
                    &session,
                    &p,
                    0.,
                    AlignmentRoute::Offset { world_m: [0.; 3] },
                    lookup
                )
                .is_err()
            );
            let trace = alignment_trace(&p, [0.04, 0., 0.]).unwrap();
            assert!((trace[4][0] - 0.0369551813).abs() < 1e-9);
            assert!(review_alignment_sweep(&session, &p, 0., |_| None).is_err());
            let other = DocumentSession::new_clean(doc.clone()).unwrap();
            assert!(review_alignment_sweep(&other, &p, 0., lookup).is_err());
            assert_eq!(session.document(), &doc);
        }
    }

    #[test]
    fn offset_route_checks_all_three_segments_and_rejects_invalid_offsets() {
        let a = Transform::identity();
        let mut b = a.clone();
        b.position_m = [0.04, 0., 0.];
        let moving = cube([0.; 3]);
        let route = AlignmentRoute::Offset {
            world_m: [0., 0.01, 0.],
        };
        let paths = route.paths(&a, &b).unwrap();
        assert_eq!(paths.len(), 3);
        for (i, center) in [[0., 0.005, 0.], [0.02, 0.01, 0.], [0.04, 0.005, 0.]]
            .into_iter()
            .enumerate()
        {
            for (j, path) in paths.iter().enumerate() {
                let result =
                    check_pair(path, moving, cube(center), 0., &mut MAX_INTERVALS.clone()).unwrap();
                assert_eq!(
                    result == PairResult::Clear,
                    i != j,
                    "segment {j} blocker {i}"
                );
            }
        }
        // Direct center obstacle is bypassed by the offset route.
        let obstacle = cube([0.02, 0., 0.]);
        assert!(matches!(
            check_pair(
                &Path::new(&a, &b).unwrap(),
                moving,
                obstacle,
                0.,
                &mut MAX_INTERVALS.clone()
            )
            .unwrap(),
            PairResult::Possible(_)
        ));
        assert!(paths.iter().all(|p| {
            check_pair(p, moving, obstacle, 0.001, &mut MAX_INTERVALS.clone()).unwrap()
                == PairResult::Clear
        }));
        for world_m in [[0.; 3], [f64::NAN, 0., 0.], [2., 0., 0.]] {
            assert!(AlignmentRoute::Offset { world_m }.paths(&a, &b).is_err());
        }
    }

    #[test]
    fn linear_path_and_endpoint_touch_and_half_turn() {
        let a = Transform::identity();
        let mut b = a.clone();
        b.position_m = [0.04, 0., 0.];
        let path = Path::new(&a, &b).unwrap();
        let moving = cube([0.; 3]);
        assert!(matches!(
            check_pair(
                &path,
                moving,
                cube([0.02, 0., 0.]),
                0.,
                &mut MAX_INTERVALS.clone()
            )
            .unwrap(),
            PairResult::Possible(_)
        ));
        assert_eq!(
            check_pair(
                &path,
                moving,
                cube([0.02, 0.01, 0.]),
                0.002,
                &mut MAX_INTERVALS.clone()
            )
            .unwrap(),
            PairResult::Clear
        );
        assert_eq!(
            check_pair(
                &path,
                moving,
                cube([0.041, 0., 0.]),
                0.,
                &mut MAX_INTERVALS.clone()
            )
            .unwrap(),
            PairResult::Possible([1., 1.])
        );
        b.rotation_xyzw = [0., 0., 1., 0.];
        assert!(Path::new(&a, &b).is_err());
    }
}
