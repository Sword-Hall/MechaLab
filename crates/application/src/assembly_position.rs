//! Bounded finite position continuation for an initially compatible, grounded
//! one-DOF island. Not a dynamics, contact, limit or general CAD solver.
use crate::{
    CommandReceipt, DocumentCommand, DocumentSession,
    assembly_constraint_review::review_assembly_constraints,
    kinematics::validate_project_mating_frames, sketch_placement::RigidTransform,
};
use mecha_domain::{JointType, ProjectDocument, Transform};
use mecha_kinematics::MatingFrameTolerance;
use nalgebra::{DMatrix, DVector, Isometry3, Quaternion, Translation3, UnitQuaternion, Vector3};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

const MAX_BODIES: usize = 8;
const MAX_JOINTS: usize = 16;
const MAX_STEPS: usize = 120;
const MAX_ITERATIONS: usize = 480;
const RESIDUAL: f64 = 1e-10;
pub(crate) const PROOF_TOL: MatingFrameTolerance = MatingFrameTolerance {
    translation_m: 1e-7,
    angle_rad: 1e-6,
};

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyPositionChange {
    pub component_id: Uuid,
    pub original: Transform,
    pub proposed: Transform,
}
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyPositionPreview {
    pub revision: u64,
    pub joint_id: Uuid,
    /// Relative movement from the authored pose: rad or m along frame A +Z.
    pub delta: f64,
    pub steps: usize,
    pub changes: Vec<AssemblyPositionChange>,
    pub max_scaled_residual: f64,
}
#[derive(Debug, thiserror::Error)]
pub enum AssemblyPositionError {
    #[error("position solve: {0}")]
    Unsupported(&'static str),
    #[error(
        "position solve could not establish closure within its bounds at step {0}; no pose was applied"
    )]
    NoClosure(usize),
    #[error("position preview is stale or changed; preview again")]
    Stale,
    #[error(transparent)]
    Session(#[from] crate::SessionError),
}

type Pose = Isometry3<f64>;

fn pose(t: &Transform) -> Result<Pose, AssemblyPositionError> {
    RigidTransform::from_transform(t)
        .map_err(|_| AssemblyPositionError::Unsupported("rigid transforms required"))?;
    let [x, y, z, w] = t.rotation_xyzw;
    Ok(Pose::from_parts(
        Translation3::from(Vector3::from(t.position_m)),
        UnitQuaternion::new_normalize(Quaternion::new(w, x, y, z)),
    ))
}
fn transform(p: &Pose) -> Transform {
    let q = p.rotation.quaternion();
    Transform {
        position_m: p.translation.vector.into(),
        rotation_xyzw: [q.i, q.j, q.k, q.w],
        scale: [1.; 3],
    }
}

struct Mate {
    a: usize,
    b: usize,
    fa: Pose,
    fb: Pose,
    kind: JointType,
    axis_sign: f64,
}
fn residual(poses: &[Pose], mates: &[Mate], length: f64) -> DVector<f64> {
    let mut r = Vec::with_capacity(mates.len() * 6);
    for m in mates {
        let a = poses[m.a] * m.fa;
        let b = poses[m.b] * m.fb;
        let rel = a.inverse() * b;
        let mut d = rel.translation.vector / length;
        if m.kind == JointType::Prismatic {
            d.z = 0.;
        }
        r.extend(d.iter().copied());
        let rot = if m.kind == JointType::Revolute {
            rel.rotation * Vector3::z() * m.axis_sign - Vector3::z()
        } else {
            rel.rotation.scaled_axis()
        };
        r.extend(rot.iter().copied());
    }
    DVector::from_vec(r)
}
fn nudge(p: &mut Pose, x: &[f64], length: f64) {
    p.translation.vector += Vector3::new(x[0], x[1], x[2]) * length;
    p.rotation = UnitQuaternion::from_scaled_axis(Vector3::new(x[3], x[4], x[5])) * p.rotation;
}
fn max_abs(v: &DVector<f64>) -> f64 {
    v.iter().fold(0.0_f64, |a, x| {
        if x.is_finite() {
            a.max(x.abs())
        } else {
            f64::INFINITY
        }
    })
}
fn close(
    poses: &mut [Pose],
    mates: &[Mate],
    free: &[usize],
    length: f64,
    budget: &mut usize,
) -> Option<f64> {
    // Central differences in normalized world twists. Damped least squares +
    // backtracking only accepts decreases, never a partial unconverged pose.
    let n = free.len() * 6;
    for _ in 0..80 {
        let r = residual(poses, mates, length);
        let err = max_abs(&r);
        if err <= RESIDUAL {
            return Some(err);
        }
        if n == 0 || !err.is_finite() || *budget == 0 {
            return None;
        }
        *budget -= 1;
        let mut j = DMatrix::zeros(r.len(), n);
        for (i, &body) in free.iter().enumerate() {
            for k in 0..6 {
                let mut d = [0.; 6];
                d[k] = 1e-6;
                let mut plus = poses.to_vec();
                nudge(&mut plus[body], &d, length);
                d[k] = -1e-6;
                let mut minus = poses.to_vec();
                nudge(&mut minus[body], &d, length);
                j.set_column(
                    i * 6 + k,
                    &((residual(&plus, mates, length) - residual(&minus, mates, length)) / 2e-6),
                );
            }
        }
        let jt = j.transpose();
        let rhs = -&jt * &r;
        let gram = &jt * j;
        let norm = r.norm_squared();
        let mut accepted = false;
        for damp in [1e-12, 1e-10, 1e-8, 1e-6, 1e-4, 1e-2] {
            let Some(dx) = (&gram + DMatrix::identity(n, n) * damp).lu().solve(&rhs) else {
                continue;
            };
            if !dx.iter().all(|x| x.is_finite()) {
                continue;
            }
            let peak = max_abs(&dx);
            for shrink in [1., 0.5, 0.25, 0.125, 0.0625] {
                let step = dx.clone() * (shrink * 0.2_f64.min(peak) / peak.max(1e-30));
                let mut candidate = poses.to_vec();
                for (i, &body) in free.iter().enumerate() {
                    nudge(
                        &mut candidate[body],
                        &step.as_slice()[i * 6..i * 6 + 6],
                        length,
                    );
                }
                let cost = residual(&candidate, mates, length).norm_squared();
                if cost.is_finite() && cost < norm {
                    poses.clone_from_slice(&candidate);
                    accepted = true;
                    break;
                }
            }
            if accepted {
                break;
            }
        }
        if !accepted {
            return None;
        }
    }
    None
}

/// Only one grounded endpoint A may drive the island. All bodies must have
/// distinct root components, unlimited fixed/hinge/slider joints and one local
/// DOF initially; other islands remain unchanged. No mutation on failure.
pub fn preview_assembly_position(
    project: &ProjectDocument,
    revision: u64,
    joint_id: Uuid,
    delta: f64,
) -> Result<AssemblyPositionPreview, AssemblyPositionError> {
    use AssemblyPositionError::Unsupported as U;
    if !delta.is_finite() || delta == 0. {
        return Err(U("enter a finite nonzero movement"));
    }
    let review = review_assembly_constraints(project, PROOF_TOL)
        .map_err(|_| U("initial assembly review failed"))?;
    let group = review
        .groups
        .iter()
        .find(|g| g.joint_ids.contains(&joint_id))
        .ok_or(U("select a joint"))?;
    if group.floating
        || group.remaining_dof != Some(1)
        || group.near_rank_threshold
        || !group.incompatible_joint_ids.is_empty()
    {
        return Err(U(
            "requires an initially compatible grounded one-DOF island",
        ));
    }
    if group.bodies.len() > MAX_BODIES || group.joint_ids.len() > MAX_JOINTS {
        return Err(U("island exceeds position solve budget"));
    }
    let drive = project
        .joints
        .iter()
        .find(|j| j.id == joint_id)
        .ok_or(U("missing drive"))?;
    if !matches!(drive.kind, JointType::Revolute | JointType::Prismatic) {
        return Err(U("drive must be a hinge or slider"));
    }
    let body_ids: Vec<_> = group.bodies.iter().map(|b| b.body_id).collect();
    let body_index: HashMap<_, _> = body_ids
        .iter()
        .enumerate()
        .map(|(i, id)| (*id, i))
        .collect();
    let mut component_ids = HashSet::new();
    // Reject body nesting globally, including a grounded body in another island.
    for b in &project.bodies {
        let c = project
            .components
            .iter()
            .find(|c| c.id == b.component_id)
            .ok_or(U("missing body component"))?;
        if c.parent_component_id.is_some() || !component_ids.insert(c.id) {
            return Err(U("body components must be distinct roots"));
        }
    }
    let mut initial = Vec::new();
    let mut components = Vec::new();
    let mut grounded = Vec::new();
    for id in &body_ids {
        let b = project
            .bodies
            .iter()
            .find(|b| b.id == *id)
            .ok_or(U("missing body"))?;
        let c = project
            .components
            .iter()
            .find(|c| c.id == b.component_id)
            .ok_or(U("missing component"))?;
        if !b.grounded
            && project
                .components
                .iter()
                .any(|child| child.parent_component_id == Some(c.id))
        {
            return Err(U(
                "moving component has descendants; nested movement is not yet supported",
            ));
        }
        initial.push(pose(&c.transform)?);
        components.push(c);
        grounded.push(b.grounded);
    }
    let ai = body_index[&drive.body_a_id];
    let bi = body_index[&drive.body_b_id];
    if !grounded[ai] || grounded[bi] || grounded.iter().filter(|x| **x).count() != 1 {
        return Err(U(
            "drive must connect a grounded A to moving B, with one ground",
        ));
    }
    let mut mates = Vec::new();
    let mut length = 1e-3_f64;
    for j in project
        .joints
        .iter()
        .filter(|j| group.joint_ids.contains(&j.id))
    {
        if j.limits.is_some()
            || !matches!(
                j.kind,
                JointType::Fixed | JointType::Revolute | JointType::Prismatic
            )
        {
            return Err(U(
                "only unlimited fixed, revolute and prismatic joints are supported",
            ));
        }
        let a = body_index[&j.body_a_id];
        let b = body_index[&j.body_b_id];
        let fa = pose(
            &project
                .reference_frames
                .iter()
                .find(|f| f.id == j.frame_a_id)
                .ok_or(U("missing frame"))?
                .transform,
        )?;
        let fb = pose(
            &project
                .reference_frames
                .iter()
                .find(|f| f.id == j.frame_b_id)
                .ok_or(U("missing frame"))?
                .transform,
        )?;
        let wa = initial[a] * fa;
        let wb = initial[b] * fb;
        // The geometric mate check accepts a shared axis line. The finite
        // solver's prismatic residual also locks the relative frame rotation.
        // Do not silently untwist an authored slider during positioning.
        if j.kind == JointType::Prismatic
            && wa.rotation.angle_to(&wb.rotation) > PROOF_TOL.angle_rad
        {
            return Err(U(
                "slider frames share an axis but their full orientations differ; review the frame normal and twist",
            ));
        }
        length = length
            .max(fa.translation.vector.norm())
            .max(fb.translation.vector.norm())
            .max((wa.translation.vector - wb.translation.vector).norm())
            .max((initial[a].translation.vector - initial[b].translation.vector).norm());
        let axis_sign = if (wa.rotation * Vector3::z()).dot(&(wb.rotation * Vector3::z())) < 0. {
            -1.
        } else {
            1.
        };
        mates.push(Mate {
            a,
            b,
            fa,
            fb,
            kind: j.kind,
            axis_sign,
        });
    }
    if !length.is_finite() || length > 100. {
        return Err(U("unsupported characteristic scale"));
    }
    let max_step = if drive.kind == JointType::Revolute {
        1_f64.to_radians()
    } else {
        length * 0.02
    };
    let count = (delta.abs() / max_step).ceil();
    if count > MAX_STEPS as f64 {
        return Err(U("movement exceeds continuation budget; use smaller steps"));
    }
    let steps = count as usize;
    let da = pose(
        &project
            .reference_frames
            .iter()
            .find(|f| f.id == drive.frame_a_id)
            .unwrap()
            .transform,
    )?;
    let db = pose(
        &project
            .reference_frames
            .iter()
            .find(|f| f.id == drive.frame_b_id)
            .unwrap()
            .transform,
    )?;
    let anchor = initial[ai] * da;
    let relative = anchor.inverse() * initial[bi] * db;
    let free: Vec<_> = (0..initial.len())
        .filter(|&i| !grounded[i] && i != bi)
        .collect();
    let mut poses = initial.clone();
    let mut err = 0.;
    let mut budget = MAX_ITERATIONS;
    for step in 1..=steps {
        let before = poses.clone();
        let d = delta * (step as f64 / steps as f64);
        let motion = if drive.kind == JointType::Revolute {
            Pose::from_parts(
                Translation3::identity(),
                UnitQuaternion::from_axis_angle(&Vector3::z_axis(), d),
            )
        } else {
            Pose::translation(0., 0., d)
        };
        poses[bi] = anchor * motion * relative * db.inverse();
        err = close(&mut poses, &mates, &free, length, &mut budget)
            .ok_or(AssemblyPositionError::NoClosure(step))?;
        // Limit continuation jumps rather than accepting a remote branch.
        if free.iter().any(|&i| {
            before[i].rotation.angle_to(&poses[i].rotation) > 0.5
                || (before[i].translation.vector - poses[i].translation.vector).norm()
                    > length * 0.5
        }) {
            return Err(AssemblyPositionError::NoClosure(step));
        }
    }
    let mut candidate = project.clone();
    let mut changes = Vec::new();
    for (i, c) in components.iter().enumerate().filter(|(i, _)| !grounded[*i]) {
        let proposed = transform(&poses[i]);
        candidate
            .components
            .iter_mut()
            .find(|x| x.id == c.id)
            .unwrap()
            .transform = proposed.clone();
        changes.push(AssemblyPositionChange {
            component_id: c.id,
            original: c.transform.clone(),
            proposed,
        });
    }
    let reports = validate_project_mating_frames(&candidate, PROOF_TOL)
        .map_err(|_| U("final project validation failed"))?;
    if reports
        .iter()
        .any(|r| group.joint_ids.contains(&r.joint_id) && !r.report.is_compatible())
    {
        return Err(AssemblyPositionError::NoClosure(steps));
    }
    Ok(AssemblyPositionPreview {
        revision,
        joint_id,
        delta,
        steps,
        changes,
        max_scaled_residual: err,
    })
}

/// Recompute before accepting the reviewed multi-body pose and commit as one
/// undoable transaction. A stale or altered preview cannot move any body.
pub fn apply_assembly_position(
    session: &mut DocumentSession,
    approved: &AssemblyPositionPreview,
) -> Result<CommandReceipt, AssemblyPositionError> {
    if session.revision() != approved.revision {
        return Err(AssemblyPositionError::Stale);
    }
    let recomputed = preview_assembly_position(
        session.document(),
        session.revision(),
        approved.joint_id,
        approved.delta,
    )?;
    if recomputed != *approved {
        return Err(AssemblyPositionError::Stale);
    }
    Ok(session.execute_batch(
        recomputed
            .changes
            .into_iter()
            .map(|c| DocumentCommand::SetComponentTransform {
                component_id: c.component_id,
                transform: c.proposed,
            })
            .collect(),
        approved.revision,
    )?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{AssemblyBody, AssemblyJoint, Component, ReferenceFrame};
    use mecha_kinematics::{AssemblyBranch, FourBarDimensions, FourBarSolver};

    fn add_body(
        p: &mut ProjectDocument,
        name: &str,
        xyz: Vector3<f64>,
        world: Pose,
        ground: bool,
    ) -> Uuid {
        let mut c = Component::placeholder(name);
        c.transform = transform(&(world * Pose::translation(xyz.x, xyz.y, xyz.z)));
        let b = AssemblyBody::new(name, c.id, ground);
        let id = b.id;
        p.components.push(c);
        p.bodies.push(b);
        id
    }
    fn joint(
        p: &mut ProjectDocument,
        a: Uuid,
        b: Uuid,
        point: Vector3<f64>,
        world: Pose,
        kind: JointType,
    ) -> Uuid {
        let frame = |id| {
            let c = p
                .components
                .iter()
                .find(|c| c.id == p.bodies.iter().find(|b| b.id == id).unwrap().component_id)
                .unwrap();
            let local = pose(&c.transform).unwrap().inverse()
                * world
                * Pose::translation(point.x, point.y, point.z);
            ReferenceFrame::new("Pivot", id, transform(&local))
        };
        let fa = frame(a);
        let fb = frame(b);
        let j = AssemblyJoint::new("Mate", kind, a, b, fa.id, fb.id);
        let id = j.id;
        p.reference_frames.extend([fa, fb]);
        p.joints.push(j);
        id
    }
    fn fixture(
        branch: AssemblyBranch,
        world: Pose,
    ) -> (ProjectDocument, Uuid, Uuid, FourBarSolver) {
        let solver = FourBarSolver::new(FourBarDimensions::new(0.06, 0.025, 0.02, 0.02)).unwrap();
        let s = solver.solve(15_f64.to_radians(), branch).unwrap();
        let v = |x: [f64; 2]| Vector3::new(x[0], x[1], 0.);
        let a = Vector3::zeros();
        let b = v(s.crank_pin_m);
        let c = v(s.rocker_pin_m);
        let d = Vector3::new(0.06, 0., 0.);
        let mut p = ProjectDocument::new("Four bar finite");
        let g = add_body(&mut p, "ground", a, world, true);
        let crank = add_body(&mut p, "crank", a, world, false);
        let coupler = add_body(&mut p, "coupler", b, world, false);
        let rocker = add_body(&mut p, "rocker", d, world, false);
        let drive = joint(&mut p, g, crank, a, world, JointType::Revolute);
        joint(&mut p, crank, coupler, b, world, JointType::Revolute);
        let pin = joint(&mut p, coupler, rocker, c, world, JointType::Revolute);
        joint(&mut p, rocker, g, d, world, JointType::Revolute);
        (p, drive, pin, solver)
    }
    fn measured_pin(
        p: &ProjectDocument,
        joint_id: Uuid,
        preview: &AssemblyPositionPreview,
    ) -> Vector3<f64> {
        let j = p.joints.iter().find(|j| j.id == joint_id).unwrap();
        let id = p
            .bodies
            .iter()
            .find(|b| b.id == j.body_b_id)
            .unwrap()
            .component_id;
        let t = &preview
            .changes
            .iter()
            .find(|c| c.component_id == id)
            .unwrap()
            .proposed;
        let f = &p
            .reference_frames
            .iter()
            .find(|f| f.id == j.frame_b_id)
            .unwrap()
            .transform;
        (pose(t).unwrap() * pose(f).unwrap()).translation.vector
    }

    #[test]
    fn four_bar_retains_both_branches_and_refuses_beyond_tangency() {
        let limit = 0.875_f64.acos();
        for world in [
            Pose::identity(),
            Pose::from_parts(
                Translation3::new(0.12, -0.2, 0.09),
                UnitQuaternion::from_euler_angles(0.4, 0.5, -0.3),
            ),
        ] {
            for branch in [
                AssemblyBranch::PositiveNormal,
                AssemblyBranch::NegativeNormal,
            ] {
                let (p, drive, pin, oracle) = fixture(branch, world);
                let before = p.clone();
                let target = limit - 1_f64.to_radians();
                let preview =
                    preview_assembly_position(&p, 0, drive, target - 15_f64.to_radians()).unwrap();
                let s = oracle.solve(target, branch).unwrap();
                let expected = world
                    .transform_point(&nalgebra::Point3::new(
                        s.rocker_pin_m[0],
                        s.rocker_pin_m[1],
                        0.,
                    ))
                    .coords;
                assert!((measured_pin(&p, pin, &preview) - expected).norm() < 1e-7);
                let tangent =
                    preview_assembly_position(&p, 0, drive, limit - 15_f64.to_radians()).unwrap();
                let s = oracle.solve(limit, branch).unwrap();
                let expected = world
                    .transform_point(&nalgebra::Point3::new(
                        s.rocker_pin_m[0],
                        s.rocker_pin_m[1],
                        0.,
                    ))
                    .coords;
                // At tangency pose error has square-root sensitivity to closure residual.
                assert!((measured_pin(&p, pin, &tangent) - expected).norm() < 2e-6);
                assert!(oracle.solve(limit + 1_f64.to_radians(), branch).is_err());
                assert!(matches!(
                    preview_assembly_position(
                        &p,
                        0,
                        drive,
                        limit + 1_f64.to_radians() - 15_f64.to_radians()
                    ),
                    Err(AssemblyPositionError::NoClosure(_))
                ));
                assert_eq!(p, before);
            }
        }
    }

    #[test]
    fn reviewed_batch_undo_and_stale_or_tampered_preview_are_atomic() {
        let (p, drive, _, _) = fixture(AssemblyBranch::PositiveNormal, Pose::identity());
        let mut s = DocumentSession::new_unsaved(p.clone()).unwrap();
        let preview =
            preview_assembly_position(s.document(), s.revision(), drive, 5_f64.to_radians())
                .unwrap();
        let mut bad = preview.clone();
        bad.changes[0].proposed.position_m[0] += 0.01;
        assert!(apply_assembly_position(&mut s, &bad).is_err());
        assert_eq!(s.document(), &p);
        apply_assembly_position(&mut s, &preview).unwrap();
        assert_eq!(s.document().components[0], p.components[0]);
        for c in &preview.changes {
            assert_eq!(
                s.document()
                    .components
                    .iter()
                    .find(|x| x.id == c.component_id)
                    .unwrap()
                    .transform,
                c.proposed
            );
        }
        assert!(apply_assembly_position(&mut s, &preview).is_err());
        s.undo(s.revision()).unwrap();
        assert_eq!(s.document(), &p);
        s.redo(s.revision()).unwrap();
        assert_ne!(s.document(), &p);
        // Move near the toggle in a new transaction, then request an
        // impossible position from that last valid authored state.
        let target = 0.875_f64.acos() - 1_f64.to_radians();
        let near = preview_assembly_position(
            s.document(),
            s.revision(),
            drive,
            target - 20_f64.to_radians(),
        )
        .unwrap();
        apply_assembly_position(&mut s, &near).unwrap();
        let last_valid = s.document().clone();
        let revision = s.revision();
        assert!(
            preview_assembly_position(s.document(), revision, drive, 2_f64.to_radians()).is_err()
        );
        assert_eq!(s.document(), &last_valid);
        assert_eq!(s.revision(), revision);
    }

    #[test]
    fn grounded_slider_and_fixed_follower_move_together_and_limits_refuse() {
        let mut p = ProjectDocument::new("Slider");
        let w = Pose::from_parts(
            Translation3::new(0.1, 0.2, 0.3),
            UnitQuaternion::from_euler_angles(0.2, 0.5, 0.1),
        );
        let g = add_body(&mut p, "ground", Vector3::zeros(), w, true);
        let a = add_body(&mut p, "slider", Vector3::zeros(), w, false);
        let b = add_body(&mut p, "follower", Vector3::new(0.02, 0., 0.), w, false);
        let drive = joint(&mut p, g, a, Vector3::zeros(), w, JointType::Prismatic);
        joint(
            &mut p,
            a,
            b,
            Vector3::new(0.02, 0., 0.),
            w,
            JointType::Fixed,
        );
        let preview = preview_assembly_position(&p, 0, drive, 0.004).unwrap();
        for c in &preview.changes {
            let actual =
                Vector3::from(c.proposed.position_m) - Vector3::from(c.original.position_m);
            assert!((actual - w.rotation * Vector3::new(0., 0., 0.004)).norm() < 1e-8);
        }
        p.joints[0].limits = Some(mecha_domain::JointLimits {
            minimum: -0.01,
            maximum: 0.01,
        });
        assert!(preview_assembly_position(&p, 0, drive, 0.001).is_err());
    }

    #[test]
    fn isolated_island_and_hierarchy_guards() {
        let (mut p, drive, _, _) = fixture(AssemblyBranch::PositiveNormal, Pose::identity());
        let other = add_body(
            &mut p,
            "Other island",
            Vector3::new(0.2, 0.1, 0.),
            Pose::identity(),
            false,
        );
        let other_component = p
            .bodies
            .iter()
            .find(|b| b.id == other)
            .unwrap()
            .component_id;
        let mut session = DocumentSession::new_unsaved(p.clone()).unwrap();
        let preview =
            preview_assembly_position(&p, session.revision(), drive, 5_f64.to_radians()).unwrap();
        assert!(
            !preview
                .changes
                .iter()
                .any(|x| x.component_id == other_component)
        );
        apply_assembly_position(&mut session, &preview).unwrap();
        assert_eq!(session.document().components.last(), p.components.last());
        // An unowned descendant would move with its parent and is not yet
        // accounted for in this bounded root-only preview.
        let mut child = Component::placeholder("Attached part");
        child.parent_component_id = Some(preview.changes[0].component_id);
        p.components.push(child);
        assert!(matches!(
            preview_assembly_position(&p, 0, drive, 5_f64.to_radians()),
            Err(AssemblyPositionError::Unsupported(_))
        ));
        p.components.pop();
        assert!(preview_assembly_position(&p, 0, drive, f64::NAN).is_err());
        assert!(preview_assembly_position(&p, 0, drive, 121_f64.to_radians()).is_err());
        let f = p
            .reference_frames
            .iter_mut()
            .find(|f| f.id == p.joints[0].frame_b_id)
            .unwrap();
        f.transform.position_m[0] += 0.001;
        assert!(preview_assembly_position(&p, 0, drive, 5_f64.to_radians()).is_err());
    }
}
