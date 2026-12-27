//! Local spatial assembly mobility at the authored pose. This is a velocity
//! Jacobian rank review, not a nonlinear position solve or a dynamics test.
use crate::{
    kinematics::validate_project_mating_frames,
    sketch_placement::{RigidTransform, resolve_rigid_component_transform},
};
use mecha_domain::{JointType, ProjectDocument};
use mecha_kinematics::MatingFrameTolerance;
use nalgebra::{DMatrix, Vector3, linalg::SVD};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

const MAX_BODIES: usize = 48;
const MAX_JOINTS: usize = 128;
const RANK_REL: f64 = 1e-8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AssemblyBodyConstraintState {
    Grounded,
    Free,
    Mobile,
    Locked,
    Violated,
    NumericallyUncertain,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyBodyConstraintReview {
    pub body_id: Uuid,
    pub component_id: Uuid,
    pub name: String,
    pub state: AssemblyBodyConstraintState,
    /// Dimension of feasible infinitesimal twists projected onto this body.
    /// These are not independent coordinates across the whole assembly.
    pub local_dof: Option<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyConstraintGroupReview {
    pub bodies: Vec<AssemblyBodyConstraintReview>,
    pub floating: bool,
    pub joint_ids: Vec<Uuid>,
    pub incompatible_joint_ids: Vec<Uuid>,
    pub equation_count: usize,
    pub rank: Option<usize>,
    pub remaining_dof: Option<usize>,
    pub dependent_equations: Option<usize>,
    pub near_rank_threshold: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyConstraintReview {
    pub groups: Vec<AssemblyConstraintGroupReview>,
    pub total_dof: Option<usize>,
}

#[derive(Debug, thiserror::Error)]
pub enum AssemblyConstraintReviewError {
    #[error("spatial constraint review is limited to {MAX_BODIES} bodies and {MAX_JOINTS} joints")]
    Budget,
    #[error("mate suggestion is limited to 1024 candidate frame pairs")]
    CandidateBudget,
    #[error(transparent)]
    Project(#[from] crate::kinematics::ProjectKinematicsError),
    #[error(transparent)]
    Placement(#[from] crate::sketch_placement::SketchPlacementError),
    #[error("non-finite assembly frame geometry or numerical rank decomposition failed")]
    Numerical,
}

fn v(p: [f64; 3]) -> Vector3<f64> {
    Vector3::from(p)
}

struct JointPose {
    id: Uuid,
    a: Uuid,
    b: Uuid,
    kind: JointType,
    a_origin: Vector3<f64>,
    b_origin: Vector3<f64>,
    ax: Vector3<f64>,
    ay: Vector3<f64>,
    az: Vector3<f64>,
    bz: Vector3<f64>,
    ra: Vector3<f64>,
    rb: Vector3<f64>,
}
impl JointPose {
    fn equation_count(&self) -> usize {
        match self.kind {
            JointType::Fixed => 6,
            JointType::Revolute | JointType::Prismatic => 5,
            JointType::Cylindrical | JointType::Universal => 4,
            JointType::Spherical => 3,
        }
    }
    fn append_rows(
        &self,
        columns: &HashMap<Uuid, usize>,
        n: usize,
        length: f64,
        rows: &mut Vec<Vec<f64>>,
    ) {
        let mut append = |linear_a: Vector3<f64>,
                          angular_a: Vector3<f64>,
                          linear_b: Vector3<f64>,
                          angular_b: Vector3<f64>| {
            let mut row = vec![0.; n];
            for (body, lin, ang) in [(self.a, linear_a, angular_a), (self.b, linear_b, angular_b)] {
                if let Some(&i) = columns.get(&body) {
                    for k in 0..3 {
                        row[i + k] = lin[k];
                        row[i + k + 3] = ang[k];
                    }
                }
            }
            // Normalize equations; grounded-grounded rows remain zero.
            let norm = row.iter().map(|x| x * x).sum::<f64>().sqrt();
            if norm > 0. {
                for x in &mut row {
                    *x /= norm;
                }
            }
            rows.push(row);
        };
        let delta = self.b_origin - self.a_origin;
        let axial = matches!(self.kind, JointType::Prismatic | JointType::Cylindrical);
        let axes = if axial {
            vec![self.ax, self.ay]
        } else {
            vec![self.ax, self.ay, self.az]
        };
        for axis in axes {
            // Differentiate projected anchor separation in A's rotating
            // frame. For sliders the permitted axial offset rotates with A.
            // Use A's lever to B's anchor (ra + delta) for transverse rows.
            // The same rotating-frame expression applies to coincident anchors.
            append(
                -axis,
                -(self.ra + delta).cross(&axis) / length,
                axis,
                self.rb.cross(&axis) / length,
            );
        }
        let angular_axes = match self.kind {
            JointType::Fixed | JointType::Prismatic => vec![self.ax, self.ay, self.az],
            JointType::Revolute | JointType::Cylindrical => vec![self.ax, self.ay],
            JointType::Universal => vec![self.az.cross(&self.bz)],
            JointType::Spherical => vec![],
        };
        for axis in angular_axes {
            append(Vector3::zeros(), -axis, Vector3::zeros(), axis);
        }
    }
}

/// Review independent world-space rigid-body twists in connected islands.
/// Incompatible mating poses withhold the rank of their island. Drives,
/// unilateral joint limits, contact, mass and hierarchy edits are excluded.
pub fn review_assembly_constraints(
    project: &ProjectDocument,
    tolerance: MatingFrameTolerance,
) -> Result<AssemblyConstraintReview, AssemblyConstraintReviewError> {
    if project.bodies.len() > MAX_BODIES || project.joints.len() > MAX_JOINTS {
        return Err(AssemblyConstraintReviewError::Budget);
    }
    let reports = validate_project_mating_frames(project, tolerance)?;
    let bad: HashSet<_> = reports
        .iter()
        .filter(|r| !r.report.is_compatible())
        .map(|r| r.joint_id)
        .collect();
    let body_by_id: HashMap<_, _> = project.bodies.iter().map(|b| (b.id, b)).collect();
    let frame_by_id: HashMap<_, _> = project.reference_frames.iter().map(|f| (f.id, f)).collect();
    let mut world = HashMap::new();
    let mut adjacency: HashMap<_, Vec<_>> = HashMap::new();
    for body in &project.bodies {
        world.insert(
            body.id,
            resolve_rigid_component_transform(project, body.component_id)?,
        );
        adjacency.insert(body.id, Vec::new());
    }
    let mut poses = Vec::new();
    for joint in &project.joints {
        adjacency
            .get_mut(&joint.body_a_id)
            .unwrap()
            .push(joint.body_b_id);
        adjacency
            .get_mut(&joint.body_b_id)
            .unwrap()
            .push(joint.body_a_id);
        let a = world[&joint.body_a_id];
        let b = world[&joint.body_b_id];
        let fa = a.compose(RigidTransform::from_transform(
            &frame_by_id[&joint.frame_a_id].transform,
        )?);
        let fb = b.compose(RigidTransform::from_transform(
            &frame_by_id[&joint.frame_b_id].transform,
        )?);
        poses.push(JointPose {
            id: joint.id,
            a: joint.body_a_id,
            b: joint.body_b_id,
            kind: joint.kind,
            a_origin: v(fa.translation_m),
            b_origin: v(fb.translation_m),
            ax: v(fa.transform_vector([1., 0., 0.])),
            ay: v(fa.transform_vector([0., 1., 0.])),
            az: v(fa.transform_vector([0., 0., 1.])),
            bz: v(fb.transform_vector([0., 0., 1.])),
            ra: v(fa.translation_m) - v(a.translation_m),
            rb: v(fb.translation_m) - v(b.translation_m),
        });
    }
    let mut seen = HashSet::new();
    let mut groups = Vec::new();
    for body in &project.bodies {
        if !seen.insert(body.id) {
            continue;
        }
        let mut pending = vec![body.id];
        let mut ids = Vec::new();
        while let Some(id) = pending.pop() {
            ids.push(id);
            for &other in &adjacency[&id] {
                if seen.insert(other) {
                    pending.push(other);
                }
            }
        }
        ids.sort_unstable();
        let members: HashSet<_> = ids.iter().copied().collect();
        let joints = poses
            .iter()
            .filter(|p| members.contains(&p.a))
            .collect::<Vec<_>>();
        let incompatible = joints
            .iter()
            .filter(|p| bad.contains(&p.id))
            .map(|p| p.id)
            .collect::<Vec<_>>();
        let free = ids
            .iter()
            .copied()
            .filter(|id| !body_by_id[id].grounded)
            .collect::<Vec<_>>();
        let floating = free.len() == ids.len();
        let columns: HashMap<_, _> = free
            .iter()
            .enumerate()
            .map(|(i, id)| (*id, 6 * i))
            .collect();
        let n = 6 * free.len();
        let m = joints.iter().map(|p| p.equation_count()).sum::<usize>();
        let mut rank = None;
        let mut remaining = None;
        let mut dependent = None;
        let mut uncertain = false;
        let mut mobility = HashMap::new();
        if incompatible.is_empty() {
            if n == 0 {
                rank = Some(0);
                remaining = Some(0);
                dependent = Some(m);
            } else if m == 0 {
                rank = Some(0);
                remaining = Some(n);
                dependent = Some(0);
                for id in &free {
                    mobility.insert(*id, 6);
                }
            } else {
                let length = joints
                    .iter()
                    .flat_map(|p| [p.ra.norm(), p.rb.norm(), (p.b_origin - p.a_origin).norm()])
                    .fold(0.001, f64::max);
                if !length.is_finite() {
                    return Err(AssemblyConstraintReviewError::Numerical);
                }
                let mut rows = Vec::with_capacity(m);
                for joint in &joints {
                    joint.append_rows(&columns, n, length, &mut rows);
                }
                let matrix = DMatrix::from_fn(m, n, |i, j| rows[i][j]);
                if !matrix.iter().all(|x| x.is_finite()) {
                    return Err(AssemblyConstraintReviewError::Numerical);
                }
                let svd = SVD::try_new(matrix, false, true, 1e-12, 1000)
                    .ok_or(AssemblyConstraintReviewError::Numerical)?;
                let max = svd.singular_values.iter().copied().fold(0., f64::max);
                let cut = max * RANK_REL;
                let r = svd.singular_values.iter().filter(|&&s| s > cut).count();
                uncertain = max > 0.
                    && svd
                        .singular_values
                        .iter()
                        .any(|&s| s > cut * 0.1 && s < cut * 10.);
                let vt = svd.v_t.ok_or(AssemblyConstraintReviewError::Numerical)?;
                rank = Some(r);
                remaining = Some(n - r);
                dependent = Some(m - r);
                // P = I - Vr^T Vr, using only the nonzero right singular
                // vectors. Its body principal block is a Gram matrix for
                // the projected nullspace; its rank is local body DOF.
                for id in &free {
                    let start = columns[id];
                    let block = DMatrix::from_fn(6, 6, |i, j| {
                        f64::from(i == j)
                            - (0..r)
                                .map(|k| vt[(k, start + i)] * vt[(k, start + j)])
                                .sum::<f64>()
                    });
                    let sv = SVD::try_new(block, false, false, 1e-12, 1000)
                        .ok_or(AssemblyConstraintReviewError::Numerical)?
                        .singular_values;
                    if sv.iter().any(|&s| s > 1e-8 && s < 1e-6) {
                        uncertain = true;
                    }
                    mobility.insert(*id, sv.iter().filter(|&&s| s > 1e-7).count());
                }
            }
        }
        let bodies = ids
            .iter()
            .map(|id| {
                let b = body_by_id[id];
                let local = if incompatible.is_empty() && !uncertain {
                    if b.grounded {
                        Some(0)
                    } else {
                        mobility.get(id).copied()
                    }
                } else {
                    None
                };
                let state = if !incompatible.is_empty() {
                    AssemblyBodyConstraintState::Violated
                } else if uncertain {
                    AssemblyBodyConstraintState::NumericallyUncertain
                } else if b.grounded {
                    AssemblyBodyConstraintState::Grounded
                } else if joints.is_empty() {
                    AssemblyBodyConstraintState::Free
                } else if local == Some(0) {
                    AssemblyBodyConstraintState::Locked
                } else {
                    AssemblyBodyConstraintState::Mobile
                };
                AssemblyBodyConstraintReview {
                    body_id: *id,
                    component_id: b.component_id,
                    name: b.name.clone(),
                    state,
                    local_dof: local,
                }
            })
            .collect();
        groups.push(AssemblyConstraintGroupReview {
            bodies,
            floating,
            joint_ids: joints.iter().map(|p| p.id).collect(),
            incompatible_joint_ids: incompatible,
            equation_count: m,
            rank,
            remaining_dof: remaining,
            dependent_equations: dependent,
            near_rank_threshold: uncertain,
        });
    }
    let total_dof = groups.iter().try_fold(0usize, |sum, g| {
        if g.near_rank_threshold {
            None
        } else {
            g.remaining_dof.map(|r| sum + r)
        }
    });
    Ok(AssemblyConstraintReview { groups, total_dof })
}

/// A compatible pair of authored frame IDs for the user's chosen joint.
#[derive(Clone, Debug, PartialEq)]
pub struct MateFrameCandidate {
    pub frame_a_id: Uuid,
    pub frame_b_id: Uuid,
    pub frame_a_name: String,
    pub frame_b_name: String,
    pub translation_residual_m: f64,
    pub angular_residual_rad: Option<f64>,
    pub axial_offset_m: Option<f64>,
    /// Full frame rotation for a slider. Axis-line compatibility alone
    /// cannot certify the initial orientation required by finite positioning.
    pub slider_orientation_residual_rad: Option<f64>,
    pub slider_orientation_aligned: Option<bool>,
}

/// Rank only fresh compatible authored frame pairs. This never creates
/// frames, chooses a joint automatically or proposes a component move.
pub fn suggest_mate_frame_pairs(
    project: &ProjectDocument,
    body_a: Uuid,
    body_b: Uuid,
    kind: JointType,
    tolerance: MatingFrameTolerance,
) -> Result<Vec<MateFrameCandidate>, AssemblyConstraintReviewError> {
    use mecha_kinematics::{JointKind, MatingFramePose, validate_mating_frames};
    validate_project_mating_frames(project, tolerance)?;
    if body_a == body_b {
        return Ok(vec![]);
    }
    let Some(a) = project.bodies.iter().find(|b| b.id == body_a) else {
        return Ok(vec![]);
    };
    let Some(b) = project.bodies.iter().find(|b| b.id == body_b) else {
        return Ok(vec![]);
    };
    let frames_a = project
        .reference_frames
        .iter()
        .filter(|f| f.body_id == body_a)
        .collect::<Vec<_>>();
    let frames_b = project
        .reference_frames
        .iter()
        .filter(|f| f.body_id == body_b)
        .collect::<Vec<_>>();
    if frames_a.len().saturating_mul(frames_b.len()) > 1024 {
        return Err(AssemblyConstraintReviewError::CandidateBudget);
    }
    let wa = resolve_rigid_component_transform(project, a.component_id)?;
    let wb = resolve_rigid_component_transform(project, b.component_id)?;
    let kind = match kind {
        JointType::Fixed => JointKind::Fixed,
        JointType::Revolute => JointKind::Revolute,
        JointType::Prismatic => JointKind::Prismatic,
        JointType::Cylindrical => JointKind::Cylindrical,
        JointType::Universal => JointKind::Universal,
        JointType::Spherical => JointKind::Spherical,
    };
    let mut candidates = Vec::new();
    for fa in frames_a {
        let pa = wa.compose(RigidTransform::from_transform(&fa.transform)?);
        for fb in &frames_b {
            if project.joints.iter().any(|j| {
                (j.frame_a_id == fa.id && j.frame_b_id == fb.id)
                    || (j.frame_a_id == fb.id && j.frame_b_id == fa.id)
            }) {
                continue;
            }
            let pb = wb.compose(RigidTransform::from_transform(&fb.transform)?);
            let r = validate_mating_frames(
                kind,
                MatingFramePose::new(pa.translation_m, pa.rotation_xyzw),
                MatingFramePose::new(pb.translation_m, pb.rotation_xyzw),
                tolerance,
            )
            .map_err(crate::kinematics::ProjectKinematicsError::from)?;
            if r.is_compatible() {
                let slider_orientation_residual_rad = if kind == JointKind::Prismatic {
                    validate_mating_frames(
                        JointKind::Fixed,
                        MatingFramePose::new(pa.translation_m, pa.rotation_xyzw),
                        MatingFramePose::new(pb.translation_m, pb.rotation_xyzw),
                        tolerance,
                    )
                    .map_err(crate::kinematics::ProjectKinematicsError::from)?
                    .orientation_residual_rad
                } else {
                    None
                };
                candidates.push(MateFrameCandidate {
                    frame_a_id: fa.id,
                    frame_b_id: fb.id,
                    frame_a_name: fa.name.clone(),
                    frame_b_name: fb.name.clone(),
                    translation_residual_m: r.translation_residual_m,
                    angular_residual_rad: r.orientation_residual_rad.or(r.axis_residual_rad),
                    axial_offset_m: r.translation_along_axis_m,
                    slider_orientation_residual_rad,
                    slider_orientation_aligned: slider_orientation_residual_rad
                        .map(|angle| angle <= crate::assembly_position::PROOF_TOL.angle_rad),
                });
            }
        }
    }
    let score = |c: &MateFrameCandidate| {
        c.translation_residual_m / tolerance.translation_m.max(1e-12)
            + c.angular_residual_rad.unwrap_or(0.) / tolerance.angle_rad.max(1e-12)
    };
    candidates.sort_by(|a, b| {
        (a.slider_orientation_aligned == Some(false))
            .cmp(&(b.slider_orientation_aligned == Some(false)))
            .then_with(|| score(a).total_cmp(&score(b)))
            .then_with(|| a.frame_a_id.cmp(&b.frame_a_id))
            .then_with(|| a.frame_b_id.cmp(&b.frame_b_id))
    });
    Ok(candidates)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{AssemblyBody, AssemblyJoint, Component, ReferenceFrame, Transform};

    fn add_body(
        project: &mut ProjectDocument,
        name: &str,
        grounded: bool,
        origin: [f64; 3],
    ) -> Uuid {
        let mut c = Component::placeholder(name);
        c.transform.position_m = origin;
        let body = AssemblyBody::new(name, c.id, grounded);
        let id = body.id;
        project.components.push(c);
        project.bodies.push(body);
        id
    }
    fn add_joint(
        project: &mut ProjectDocument,
        a: Uuid,
        b: Uuid,
        kind: JointType,
        p: [f64; 3],
        q: [f64; 3],
        rotation_b: [f64; 4],
    ) -> Uuid {
        let local = |id: Uuid, point: [f64; 3]| {
            let body = project.bodies.iter().find(|x| x.id == id).unwrap();
            let c = project
                .components
                .iter()
                .find(|x| x.id == body.component_id)
                .unwrap();
            std::array::from_fn(|i| point[i] - c.transform.position_m[i])
        };
        let fa = ReferenceFrame::new(
            "A",
            a,
            Transform {
                position_m: local(a, p),
                ..Transform::identity()
            },
        );
        let fb = ReferenceFrame::new(
            "B",
            b,
            Transform {
                position_m: local(b, q),
                rotation_xyzw: rotation_b,
                ..Transform::identity()
            },
        );
        let joint = AssemblyJoint::new("Mate", kind, a, b, fa.id, fb.id);
        let id = joint.id;
        project.reference_frames.extend([fa, fb]);
        project.joints.push(joint);
        id
    }
    fn tol() -> MatingFrameTolerance {
        MatingFrameTolerance::new(1e-7, 1e-6)
    }
    fn identity() -> [f64; 4] {
        [0., 0., 0., 1.]
    }

    #[test]
    fn suggestions_rank_compatible_pairs_and_skip_existing_without_edits() {
        let mut p = ProjectDocument::new("Candidate pairs");
        let a = add_body(&mut p, "A", true, [0.02, 0., 0.]);
        let b = add_body(&mut p, "B", false, [0.04, 0., 0.]);
        let fa = ReferenceFrame::new(
            "Anchor",
            a,
            Transform {
                position_m: [0.01, 0., 0.],
                ..Transform::identity()
            },
        );
        let exact = ReferenceFrame::new(
            "Exact",
            b,
            Transform {
                position_m: [-0.01, 0., 0.],
                ..Transform::identity()
            },
        );
        let near = ReferenceFrame::new(
            "Near",
            b,
            Transform {
                position_m: [-0.00999, 0., 0.],
                ..Transform::identity()
            },
        );
        let distant = ReferenceFrame::new("Distant", b, Transform::identity());
        let wrong_axis = ReferenceFrame::new(
            "Wrong axis",
            b,
            Transform {
                position_m: [-0.01, 0., 0.],
                rotation_xyzw: [
                    std::f64::consts::FRAC_1_SQRT_2,
                    0.,
                    0.,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                scale: [1.; 3],
            },
        );
        let (aid, eid, nid) = (fa.id, exact.id, near.id);
        p.reference_frames
            .extend([fa, exact, near, distant, wrong_axis]);
        let tolerance = MatingFrameTolerance::new(0.0001, 0.001);
        let before = p.clone();
        let result = suggest_mate_frame_pairs(&p, a, b, JointType::Revolute, tolerance).unwrap();
        assert_eq!(
            result.iter().map(|r| r.frame_b_id).collect::<Vec<_>>(),
            vec![eid, nid]
        );
        assert_eq!(p, before);
        p.joints.push(AssemblyJoint::new(
            "Existing",
            JointType::Revolute,
            a,
            b,
            aid,
            eid,
        ));
        let result = suggest_mate_frame_pairs(&p, a, b, JointType::Revolute, tolerance).unwrap();
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].frame_b_id, nid);
    }

    #[test]
    fn slider_suggestions_distinguish_axis_line_from_locked_orientation() {
        for (q, expected, full_angle) in [
            (identity(), true, 0.),
            (
                [
                    0.,
                    0.,
                    std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                false,
                std::f64::consts::FRAC_PI_2,
            ),
            ([1., 0., 0., 0.], false, std::f64::consts::PI),
        ] {
            let mut p = ProjectDocument::new("Slider orientation");
            let a = add_body(&mut p, "Ground", true, [0.; 3]);
            let b = add_body(&mut p, "Slider", false, [0.; 3]);
            let anchor = [0.02, 0., 0.];
            let j = add_joint(&mut p, a, b, JointType::Prismatic, anchor, anchor, q);
            let joint = p.joints.remove(0);
            let before = p.clone();
            let pairs = suggest_mate_frame_pairs(&p, a, b, JointType::Prismatic, tol()).unwrap();
            assert_eq!(pairs.len(), 1);
            assert_eq!(pairs[0].slider_orientation_aligned, Some(expected));
            assert!((pairs[0].slider_orientation_residual_rad.unwrap() - full_angle).abs() < 1e-6);
            let cylindrical =
                suggest_mate_frame_pairs(&p, a, b, JointType::Cylindrical, tol()).unwrap();
            assert_eq!(cylindrical.len(), 1);
            assert_eq!(cylindrical[0].slider_orientation_aligned, None);
            assert_eq!(p, before);
            p.joints.push(joint);
            let before = p.clone();
            let result = crate::assembly_position::preview_assembly_position(&p, 0, j, 0.004);
            if expected {
                let preview = result.unwrap();
                assert_eq!(preview.changes.len(), 1);
                assert!((preview.changes[0].proposed.position_m[2] - 0.004).abs() < 1e-8);
                assert_eq!(preview.changes[0].proposed.rotation_xyzw, identity());
            } else {
                assert!(
                    result
                        .unwrap_err()
                        .to_string()
                        .contains("full orientations differ")
                );
            }
            assert_eq!(p, before);
        }
    }

    #[test]
    fn all_six_joint_kinds_have_geometric_rank_at_compatible_pose() {
        for (kind, dof) in [
            (JointType::Fixed, 0),
            (JointType::Revolute, 1),
            (JointType::Prismatic, 1),
            (JointType::Cylindrical, 2),
            (JointType::Universal, 2),
            (JointType::Spherical, 3),
        ] {
            let mut p = ProjectDocument::new("Joint");
            let a = add_body(&mut p, "Ground", true, [0.02, -0.01, 0.]);
            let b = add_body(&mut p, "Moving", false, [0.03, 0.04, 0.02]);
            let pivot = [0.05, 0.06, 0.07];
            let q = if matches!(kind, JointType::Prismatic | JointType::Cylindrical) {
                [pivot[0], pivot[1], 0.1]
            } else {
                pivot
            };
            let rot = if kind == JointType::Universal {
                [
                    std::f64::consts::FRAC_1_SQRT_2,
                    0.,
                    0.,
                    std::f64::consts::FRAC_1_SQRT_2,
                ]
            } else {
                identity()
            };
            add_joint(&mut p, a, b, kind, pivot, q, rot);
            let before = p.clone();
            let review = review_assembly_constraints(&p, tol()).unwrap();
            assert_eq!(review.total_dof, Some(dof), "{kind:?}");
            let group = &review.groups[0];
            assert_eq!(group.rank, Some(6 - dof));
            assert_eq!(
                group
                    .bodies
                    .iter()
                    .find(|x| x.body_id == b)
                    .unwrap()
                    .local_dof,
                Some(dof)
            );
            assert_eq!(p, before);
        }
    }

    #[test]
    fn closed_four_bar_geometry_distinguishes_nominal_count_and_toggle() {
        for straight in [false, true] {
            let mut p = ProjectDocument::new("Four bar");
            let g = add_body(&mut p, "Ground", true, [0., 0., 0.]);
            let a = add_body(&mut p, "Left link", false, [0.01, 0.01, 0.]);
            let b = add_body(&mut p, "Coupler", false, [0.03, 0.03, 0.]);
            let c = add_body(&mut p, "Right link", false, [0.05, 0.01, 0.]);
            let pivots = if straight {
                [[0., 0., 0.], [0.02, 0., 0.], [0.04, 0., 0.], [0.06, 0., 0.]]
            } else {
                [
                    [0., 0., 0.],
                    [0., 0.03, 0.],
                    [0.06, 0.03, 0.],
                    [0.06, 0., 0.],
                ]
            };
            for ((a, b), point) in [(g, a), (a, b), (b, c), (c, g)].into_iter().zip(pivots) {
                add_joint(&mut p, a, b, JointType::Revolute, point, point, identity());
            }
            let r = review_assembly_constraints(&p, tol()).unwrap();
            let expected = if straight { 2 } else { 1 };
            assert_eq!(r.total_dof, Some(expected));
            assert_eq!(r.groups[0].rank, Some(18 - expected));
            assert_eq!(r.groups[0].dependent_equations, Some(20 - (18 - expected)));
        }
    }

    #[test]
    fn redundancy_floating_island_and_violated_pose_are_separate() {
        let mut p = ProjectDocument::new("Islands");
        let ground = add_body(&mut p, "Fixed", true, [0., 0., 0.]);
        let locked = add_body(&mut p, "Locked", false, [0., 0., 0.]);
        let floating_a = add_body(&mut p, "Floating A", false, [0., 0., 0.]);
        let floating_b = add_body(&mut p, "Floating B", false, [0., 0., 0.]);
        let free = add_body(&mut p, "Free", false, [0., 0., 0.]);
        for _ in 0..2 {
            add_joint(
                &mut p,
                ground,
                locked,
                JointType::Fixed,
                [0.; 3],
                [0.; 3],
                identity(),
            );
        }
        add_joint(
            &mut p,
            floating_a,
            floating_b,
            JointType::Fixed,
            [0.; 3],
            [0.; 3],
            identity(),
        );
        let before = p.clone();
        let r = review_assembly_constraints(&p, tol()).unwrap();
        assert_eq!(r.total_dof, Some(12));
        let group = r
            .groups
            .iter()
            .find(|g| g.bodies.iter().any(|b| b.body_id == locked))
            .unwrap();
        assert_eq!(group.dependent_equations, Some(6));
        assert_eq!(
            group
                .bodies
                .iter()
                .find(|b| b.body_id == locked)
                .unwrap()
                .state,
            AssemblyBodyConstraintState::Locked
        );
        let floated = r
            .groups
            .iter()
            .find(|g| g.bodies.iter().any(|b| b.body_id == floating_a))
            .unwrap();
        assert!(floated.floating);
        assert_eq!(floated.remaining_dof, Some(6));
        assert!(floated.bodies.iter().all(|b| b.local_dof == Some(6)));
        assert_eq!(p, before);
        let bad = p.joints[0].id;
        let frame = p.joints[0].frame_b_id;
        p.reference_frames
            .iter_mut()
            .find(|f| f.id == frame)
            .unwrap()
            .transform
            .position_m[0] = 0.002;
        let r = review_assembly_constraints(&p, tol()).unwrap();
        assert_eq!(r.total_dof, None);
        let group = r
            .groups
            .iter()
            .find(|g| g.incompatible_joint_ids.contains(&bad))
            .unwrap();
        assert_eq!(group.rank, None);
        assert!(
            group
                .bodies
                .iter()
                .all(|b| b.state == AssemblyBodyConstraintState::Violated)
        );
        assert_eq!(
            r.groups
                .iter()
                .find(|g| g.bodies.iter().any(|b| b.body_id == free))
                .unwrap()
                .remaining_dof,
            Some(6)
        );
    }
}
