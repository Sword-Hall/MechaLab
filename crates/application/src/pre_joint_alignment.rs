//! Preview a proposed mate before its joint exists. The live document is
//! never used as scratch space. Single moving root leaf only.
use crate::{
    CommandReceipt, DocumentCommand, DocumentSession, SessionError,
    kinematics::{
        MatingFrameCorrectionError, MatingFrameCorrectionProposal, ProjectKinematicsError,
        preview_mating_frame_correction,
    },
    sketch_placement::{RigidTransform, SketchPlacementError, resolve_rigid_component_transform},
};
use mecha_domain::{AssemblyJoint, JointType, ProjectDocument};
use mecha_kinematics::{JointKind, MatingFramePose, MatingFrameTolerance, validate_mating_frames};
use uuid::Uuid;

#[derive(Clone, Debug, PartialEq)]
pub struct AlignmentBlocker {
    pub joint_id: Uuid,
    pub name: String,
    pub reason: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct NewJointAlignmentPreview {
    session_id: Uuid,
    pub joint: AssemblyJoint,
    pub correction: MatingFrameCorrectionProposal,
    /// Ordered world anchors of A and B, before/after.
    pub original_anchors_m: [[f64; 3]; 2],
    pub proposed_anchors_m: [[f64; 3]; 2],
    pub blockers: Vec<AlignmentBlocker>,
}
impl NewJointAlignmentPreview {
    pub fn current(&self, session: &DocumentSession) -> bool {
        self.session_id == session.session_id()
            && self.correction.project_revision == session.revision()
    }
    pub fn can_apply(&self) -> bool {
        self.blockers.is_empty() && self.correction.proposed_report.is_compatible()
    }
}

#[derive(Debug, thiserror::Error)]
pub enum NewJointAlignmentError {
    #[error("new joint alignment: {0}")]
    Unsupported(&'static str),
    #[error("alignment preview is stale or was changed; preview again")]
    Stale,
    #[error(
        "alignment would leave a connected joint or proposed mate outside the supported checks"
    )]
    Blocked,
    #[error(transparent)]
    Correction(#[from] MatingFrameCorrectionError),
    #[error(transparent)]
    Analysis(#[from] ProjectKinematicsError),
    #[error(transparent)]
    Placement(#[from] SketchPlacementError),
    #[error(transparent)]
    Session(#[from] SessionError),
}

fn frames(
    project: &ProjectDocument,
    joint: &AssemblyJoint,
) -> Result<[RigidTransform; 2], NewJointAlignmentError> {
    let mut result = [RigidTransform::IDENTITY; 2];
    for (i, (body_id, frame_id)) in [
        (joint.body_a_id, joint.frame_a_id),
        (joint.body_b_id, joint.frame_b_id),
    ]
    .into_iter()
    .enumerate()
    {
        let body = project
            .bodies
            .iter()
            .find(|b| b.id == body_id)
            .ok_or(NewJointAlignmentError::Unsupported("missing body"))?;
        let frame = project
            .reference_frames
            .iter()
            .find(|f| f.id == frame_id && f.body_id == body_id)
            .ok_or(NewJointAlignmentError::Unsupported(
                "missing or incorrectly owned frame",
            ))?;
        result[i] = resolve_rigid_component_transform(project, body.component_id)?
            .compose(RigidTransform::from_transform(&frame.transform)?);
    }
    Ok(result)
}

fn orientation_error(
    project: &ProjectDocument,
    joint: &AssemblyJoint,
    tolerance: MatingFrameTolerance,
) -> Result<f64, NewJointAlignmentError> {
    let [a, b] = frames(project, joint)?;
    let report = validate_mating_frames(
        JointKind::Fixed,
        MatingFramePose::new(a.translation_m, a.rotation_xyzw),
        MatingFramePose::new(b.translation_m, b.rotation_xyzw),
        tolerance,
    )
    .map_err(ProjectKinematicsError::from)?;
    report
        .orientation_residual_rad
        .ok_or(NewJointAlignmentError::Unsupported(
            "missing full orientation check",
        ))
}

fn commands(
    joint: &AssemblyJoint,
    correction: &MatingFrameCorrectionProposal,
) -> Vec<DocumentCommand> {
    vec![
        DocumentCommand::SetComponentTransform {
            component_id: correction.moving_component_id,
            transform: correction.proposed_component_transform.clone(),
        },
        DocumentCommand::AddAssemblyJoint {
            joint: joint.clone(),
        },
    ]
}

pub fn preview_new_joint_alignment(
    session: &DocumentSession,
    mut joint: AssemblyJoint,
    moving_body: Uuid,
    tolerance: MatingFrameTolerance,
) -> Result<NewJointAlignmentPreview, NewJointAlignmentError> {
    use NewJointAlignmentError::Unsupported as U;
    let project = session.document();
    joint.name = joint.name.trim().to_owned();
    if joint.name.is_empty() || joint.body_a_id == joint.body_b_id || joint.limits.is_some() {
        return Err(U("use a named, unlimited joint between different bodies"));
    }
    if project.joints.iter().any(|j| {
        j.id == joint.id
            || (j.frame_a_id == joint.frame_a_id && j.frame_b_id == joint.frame_b_id)
            || (j.frame_a_id == joint.frame_b_id && j.frame_b_id == joint.frame_a_id)
    }) {
        return Err(U("joint or selected frame pair already exists"));
    }
    if ![joint.body_a_id, joint.body_b_id].contains(&moving_body) {
        return Err(U("explicitly choose a moving endpoint"));
    }
    let moving = project
        .bodies
        .iter()
        .find(|b| b.id == moving_body)
        .ok_or(U("missing moving body"))?;
    let component = project
        .components
        .iter()
        .find(|c| c.id == moving.component_id)
        .ok_or(U("missing moving occurrence"))?;
    if moving.grounded
        || component.parent_component_id.is_some()
        || project
            .components
            .iter()
            .any(|c| c.parent_component_id == Some(component.id))
        || project
            .bodies
            .iter()
            .any(|b| b.id != moving.id && b.component_id == component.id)
    {
        return Err(U(
            "only an ungrounded, independent root leaf occurrence can move",
        ));
    }
    let original_anchors_m = frames(project, &joint)?.map(|p| p.translation_m);
    let mut scratch = project.clone();
    scratch.joints.push(joint.clone());
    let correction = preview_mating_frame_correction(
        &scratch,
        session.revision(),
        joint.id,
        moving_body,
        tolerance,
    )?;
    if correction.moving_component_id != component.id
        || correction.affected_component_ids != [component.id]
    {
        return Err(U("alignment would move additional occurrences"));
    }
    let mut candidate = scratch;
    candidate
        .components
        .iter_mut()
        .find(|c| c.id == component.id)
        .ok_or(U("missing moving occurrence"))?
        .transform = correction.proposed_component_transform.clone();
    let proposed_anchors_m = frames(&candidate, &joint)?.map(|p| p.translation_m);
    let mut blockers = Vec::new();
    for impact in &correction.affected_joint_impacts {
        let other = candidate
            .joints
            .iter()
            .find(|j| j.id == impact.joint_id)
            .ok_or(U("missing affected joint"))?;
        let reason = if !impact.proposed_report.is_compatible() {
            Some("Geometric residual outside tolerance")
        } else if other.id != joint.id && other.limits.is_some() {
            Some("Existing limited joint requires a separate position-limit review")
        } else if other.kind == JointType::Prismatic
            && orientation_error(&candidate, other, tolerance)?
                > tolerance
                    .angle_rad
                    .min(crate::assembly_position::PROOF_TOL.angle_rad)
        {
            Some("Slider full orientation differs, even though its axis line aligns")
        } else {
            None
        };
        if let Some(reason) = reason {
            blockers.push(AlignmentBlocker {
                joint_id: other.id,
                name: other.name.clone(),
                reason: reason.into(),
            });
        }
    }
    // Use the real command path on an isolated session. Refuse any implicit
    // CAD dependency/recompute/history change instead of promising only a
    // single rigid pose and a new joint when more records would change.
    let mut transaction = DocumentSession::new_unsaved(project.clone())?;
    transaction.execute_batch(commands(&joint, &correction), transaction.revision())?;
    if transaction.document() != &candidate {
        return Err(U(
            "transaction would also change CAD dependencies; review separately",
        ));
    }
    Ok(NewJointAlignmentPreview {
        session_id: session.session_id(),
        joint,
        correction,
        original_anchors_m,
        proposed_anchors_m,
        blockers,
    })
}

pub fn apply_new_joint_alignment(
    session: &mut DocumentSession,
    approved: &NewJointAlignmentPreview,
) -> Result<CommandReceipt, NewJointAlignmentError> {
    if !approved.current(session) {
        return Err(NewJointAlignmentError::Stale);
    }
    let recomputed = preview_new_joint_alignment(
        session,
        approved.joint.clone(),
        approved.correction.moving_body_id,
        approved.correction.tolerance,
    )?;
    if recomputed != *approved {
        return Err(NewJointAlignmentError::Stale);
    }
    if !recomputed.can_apply() {
        return Err(NewJointAlignmentError::Blocked);
    }
    Ok(session.execute_batch(
        commands(&recomputed.joint, &recomputed.correction),
        session.revision(),
    )?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{AssemblyBody, Component, JointLimits, ReferenceFrame, Transform};

    fn fixture() -> (ProjectDocument, AssemblyJoint, Uuid, Uuid) {
        let mut p = ProjectDocument::new("Off-origin mate");
        let a = Component::placeholder("Ground");
        let mut b = Component::placeholder("Moving");
        b.transform.rotation_xyzw = [
            0.,
            0.,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        let b_id = b.id;
        let ba = AssemblyBody::new("Ground", a.id, true);
        let bb = AssemblyBody::new("Moving", b.id, false);
        let moving = bb.id;
        let fa = ReferenceFrame::new("Ground anchor", ba.id, Transform::identity());
        let fb = ReferenceFrame::new(
            "Moving anchor",
            bb.id,
            Transform {
                position_m: [0.01, 0., 0.],
                ..Transform::identity()
            },
        );
        let j = AssemblyJoint::new(
            "Proposed mate",
            JointType::Fixed,
            ba.id,
            bb.id,
            fa.id,
            fb.id,
        );
        p.components.extend([a, b]);
        p.bodies.extend([ba, bb]);
        p.reference_frames.extend([fa, fb]);
        (p, j, moving, b_id)
    }
    fn tol() -> MatingFrameTolerance {
        MatingFrameTolerance::new(1e-8, 1e-6)
    }
    fn close(a: [f64; 3], b: [f64; 3]) {
        for i in 0..3 {
            assert!((a[i] - b[i]).abs() < 1e-9, "{a:?} != {b:?}");
        }
    }
    #[test]
    fn off_origin_alignment_is_read_only_and_one_atomic_undo() {
        let (p, j, moving, component) = fixture();
        let mut s = DocumentSession::new_clean(p.clone()).unwrap();
        let preview = preview_new_joint_alignment(&s, j.clone(), moving, tol()).unwrap();
        assert!(preview.can_apply());
        close(preview.original_anchors_m[1], [0., 0.01, 0.]);
        close(preview.proposed_anchors_m[0], [0.; 3]);
        close(preview.proposed_anchors_m[1], [0.; 3]);
        close(
            preview.correction.proposed_component_transform.position_m,
            [-0.01, 0., 0.],
        );
        assert_eq!(
            preview
                .correction
                .proposed_component_transform
                .rotation_xyzw,
            [0., 0., 0., 1.]
        );
        assert_eq!(s.document(), &p);
        assert_eq!(s.revision(), 0);
        assert!(!s.can_undo());
        assert!(!s.is_dirty());
        let mut tampered = preview.clone();
        tampered.correction.proposed_component_transform.position_m[0] = 0.;
        assert!(matches!(
            apply_new_joint_alignment(&mut s, &tampered),
            Err(NewJointAlignmentError::Stale)
        ));
        let mut another = DocumentSession::new_clean(p.clone()).unwrap();
        assert!(matches!(
            apply_new_joint_alignment(&mut another, &preview),
            Err(NewJointAlignmentError::Stale)
        ));
        assert_eq!(s.document(), &p);
        let receipt = apply_new_joint_alignment(&mut s, &preview).unwrap();
        assert_eq!(receipt.revision, 1);
        let mut expected = p.clone();
        expected
            .components
            .iter_mut()
            .find(|c| c.id == component)
            .unwrap()
            .transform = preview.correction.proposed_component_transform.clone();
        expected.joints.push(j);
        assert_eq!(s.document(), &expected);
        assert!(apply_new_joint_alignment(&mut s, &preview).is_err());
        s.undo(s.revision()).unwrap();
        assert_eq!(s.document(), &p);
        assert!(!s.can_undo());
        assert!(!s.is_dirty());
        s.redo(s.revision()).unwrap();
        assert_eq!(s.document(), &expected);
    }

    #[test]
    fn prismatic_alignment_preserves_axial_station_and_allows_finite_motion() {
        let (mut p, mut j, moving, _) = fixture();
        j.kind = JointType::Prismatic;
        p.components[1].transform.position_m[2] = 0.004;
        let mut s = DocumentSession::new_clean(p.clone()).unwrap();
        let preview = preview_new_joint_alignment(&s, j.clone(), moving, tol()).unwrap();
        assert!(preview.can_apply());
        close(preview.original_anchors_m[1], [0., 0.01, 0.004]);
        close(preview.proposed_anchors_m[1], [0., 0., 0.004]);
        close(
            preview.correction.proposed_component_transform.position_m,
            [-0.01, 0., 0.004],
        );
        apply_new_joint_alignment(&mut s, &preview).unwrap();
        let motion = crate::assembly_position::preview_assembly_position(
            s.document(),
            s.revision(),
            j.id,
            0.004,
        )
        .unwrap();
        assert_eq!(motion.changes.len(), 1);
        close(motion.changes[0].proposed.position_m, [-0.01, 0., 0.008]);
    }

    #[test]
    fn existing_fixed_neighbor_blocks_new_joint_even_when_new_mate_passes() {
        let (mut p, j, moving, _) = fixture();
        let c = Component::placeholder("Stationary neighbor");
        let bc = AssemblyBody::new("Neighbor", c.id, false);
        let fc = ReferenceFrame::new("Neighbor origin", bc.id, Transform::identity());
        let fb = ReferenceFrame::new(
            "Old moving origin",
            moving,
            Transform {
                rotation_xyzw: [
                    0.,
                    0.,
                    -std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                ..Transform::identity()
            },
        );
        let old = AssemblyJoint::new(
            "Existing fixed",
            JointType::Fixed,
            bc.id,
            moving,
            fc.id,
            fb.id,
        );
        let old_id = old.id;
        p.components.push(c);
        p.bodies.push(bc);
        p.reference_frames.extend([fc, fb]);
        p.joints.push(old);
        let mut s = DocumentSession::new_clean(p.clone()).unwrap();
        let preview = preview_new_joint_alignment(&s, j, moving, tol()).unwrap();
        assert!(preview.correction.proposed_report.is_compatible());
        let impact = preview
            .correction
            .affected_joint_impacts
            .iter()
            .find(|i| i.joint_id == old_id)
            .unwrap();
        assert!(impact.original_report.is_compatible());
        assert!((impact.proposed_report.translation_residual_m - 0.01).abs() < 1e-9);
        assert!(
            (impact.proposed_report.orientation_residual_rad.unwrap()
                - std::f64::consts::FRAC_PI_2)
                .abs()
                < 1e-9
        );
        assert!(!preview.can_apply());
        assert_eq!(preview.blockers[0].joint_id, old_id);
        assert!(matches!(
            apply_new_joint_alignment(&mut s, &preview),
            Err(NewJointAlignmentError::Blocked)
        ));
        assert_eq!(s.document(), &p);
        assert_eq!(s.revision(), 0);
        assert!(!s.can_undo());
    }

    #[test]
    fn slider_neighbor_with_axis_only_match_or_limits_is_blocked() {
        for limited in [false, true] {
            let (mut p, mut j, moving, _) = fixture();
            // Put new frame at origin, causing rotation only. Existing
            // slider remains coaxial at the origin but loses full X/Y alignment.
            p.reference_frames
                .iter_mut()
                .find(|f| f.id == j.frame_b_id)
                .unwrap()
                .transform
                .position_m = [0.; 3];
            j.kind = JointType::Fixed;
            let c = Component::placeholder("Neighbor");
            let bc = AssemblyBody::new("Neighbor", c.id, false);
            let fc = ReferenceFrame::new("C", bc.id, Transform::identity());
            let fb = ReferenceFrame::new(
                "Old B",
                moving,
                Transform {
                    rotation_xyzw: [
                        0.,
                        0.,
                        -std::f64::consts::FRAC_1_SQRT_2,
                        std::f64::consts::FRAC_1_SQRT_2,
                    ],
                    ..Transform::identity()
                },
            );
            let mut old = AssemblyJoint::new(
                "Existing slider",
                JointType::Prismatic,
                bc.id,
                moving,
                fc.id,
                fb.id,
            );
            if limited {
                old.limits = Some(JointLimits {
                    minimum: -0.01,
                    maximum: 0.01,
                });
            }
            let old_id = old.id;
            p.components.push(c);
            p.bodies.push(bc);
            p.reference_frames.extend([fc, fb]);
            p.joints.push(old);
            let s = DocumentSession::new_clean(p.clone()).unwrap();
            let preview = preview_new_joint_alignment(&s, j, moving, tol()).unwrap();
            let impact = preview
                .correction
                .affected_joint_impacts
                .iter()
                .find(|i| i.joint_id == old_id)
                .unwrap();
            assert!(
                impact.original_report.is_compatible() && impact.proposed_report.is_compatible()
            );
            assert!(!preview.can_apply());
            assert!(preview.blockers[0].reason.contains(if limited {
                "limited"
            } else {
                "full orientation"
            }));
            assert_eq!(s.document(), &p);
        }
    }

    #[test]
    fn rejects_wrong_owner_grounded_nested_and_stale_preview() {
        let (p, j, moving, component) = fixture();
        let mut s = DocumentSession::new_clean(p.clone()).unwrap();
        let mut wrong = j.clone();
        wrong.frame_b_id = j.frame_a_id;
        assert!(preview_new_joint_alignment(&s, wrong, moving, tol()).is_err());
        assert!(preview_new_joint_alignment(&s, j.clone(), j.body_a_id, tol()).is_err());
        let preview = preview_new_joint_alignment(&s, j.clone(), moving, tol()).unwrap();
        let mut t = p.components[1].transform.clone();
        t.position_m[2] = 0.003;
        s.execute(
            DocumentCommand::SetComponentTransform {
                component_id: component,
                transform: t,
            },
            s.revision(),
        )
        .unwrap();
        let prior = s.document().clone();
        assert!(apply_new_joint_alignment(&mut s, &preview).is_err());
        assert_eq!(s.document(), &prior);
        let mut nested = p;
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(component);
        // Parent for a child must be an assembly; explicitly set it.
        nested.components[1].kind = mecha_domain::ComponentKind::Assembly;
        nested.components.push(child);
        let s = DocumentSession::new_clean(nested).unwrap();
        assert!(preview_new_joint_alignment(&s, j, moving, tol()).is_err());
    }
}
