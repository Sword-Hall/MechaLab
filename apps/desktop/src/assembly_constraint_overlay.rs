//! Read-only, revision-bound assembly review shared by the workbench and
//! viewport. No rank decomposition is performed during ordinary painting.
use eframe::egui::Color32;
use mecha_application::{
    DocumentSession,
    assembly_constraint_review::{
        AssemblyBodyConstraintState as State, AssemblyConstraintReview, review_assembly_constraints,
    },
};
use mecha_kinematics::MatingFrameTolerance;
use uuid::Uuid;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Key {
    session: Uuid,
    revision: u64,
    translation: u64,
    angle: u64,
}
impl Key {
    fn new(session: &DocumentSession, tolerance: MatingFrameTolerance) -> Self {
        Self {
            session: session.session_id(),
            revision: session.revision(),
            translation: tolerance.translation_m.to_bits(),
            angle: tolerance.angle_rad.to_bits(),
        }
    }
}

pub(crate) const FREE: Color32 = Color32::from_rgb(103, 190, 255);
pub(crate) const MOBILE: Color32 = Color32::from_rgb(255, 194, 80);
pub(crate) const LOCKED: Color32 = Color32::from_rgb(91, 224, 143);
pub(crate) const VIOLATED: Color32 = Color32::from_rgb(255, 99, 108);
pub(crate) const UNCERTAIN: Color32 = Color32::from_rgb(196, 161, 255);
pub(crate) const GROUNDED: Color32 = Color32::from_rgb(96, 232, 208);

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Mark {
    pub component_id: Uuid,
    pub body_id: Uuid,
    pub name: String,
    pub state: State,
    pub local_dof: Option<usize>,
    pub floating: bool,
}
impl Mark {
    pub fn color(&self) -> Color32 {
        match self.state {
            State::Grounded => GROUNDED,
            State::Locked => LOCKED,
            State::Free => FREE,
            State::Mobile => MOBILE,
            State::Violated => VIOLATED,
            State::NumericallyUncertain => UNCERTAIN,
        }
    }
    pub fn status(&self) -> String {
        let mut label = match self.state {
            State::Grounded => "GROUNDED",
            State::Locked => "LOCKED",
            State::Free => "FREE",
            State::Mobile => "MOBILE",
            State::Violated => "VIOLATED",
            State::NumericallyUncertain => "UNCERTAIN",
        }
        .to_owned();
        if let Some(n) = self.local_dof {
            label.push_str(&format!(" · {n} DOF"));
        }
        if self.floating {
            label.push_str(" · FLOATING");
        }
        label
    }
    // Warnings first when labels compete for screen area.
    pub fn priority(&self) -> u8 {
        match self.state {
            State::Violated => 0,
            State::NumericallyUncertain => 1,
            _ if self.floating => 2,
            State::Mobile | State::Free => 3,
            State::Locked | State::Grounded => 4,
        }
    }
}

type Review = Result<AssemblyConstraintReview, String>;
#[derive(Default)]
pub(crate) struct Overlay {
    cached: Option<(Key, Review)>,
    pub visible: bool,
    marks: Vec<Mark>,
}
impl Overlay {
    /// Explicit user analysis only. The exact same result serves both UI paths.
    pub fn analyze(&mut self, session: &DocumentSession, tolerance: MatingFrameTolerance) {
        let key = Key::new(session, tolerance);
        if self.cached.as_ref().is_some_and(|(k, _)| *k == key) {
            self.visible = true;
            return;
        }
        let report = review_assembly_constraints(session.document(), tolerance)
            .map_err(|err| err.to_string());
        self.marks.clear();
        if let Ok(report) = &report {
            self.marks.extend(report.groups.iter().flat_map(|group| {
                group.bodies.iter().map(|body| Mark {
                    component_id: body.component_id,
                    body_id: body.body_id,
                    name: body.name.clone(),
                    state: body.state,
                    local_dof: body.local_dof,
                    floating: group.floating,
                })
            }));
            self.marks.sort_by_key(|m| (m.priority(), m.body_id));
        }
        self.cached = Some((key, report));
        self.visible = true;
    }
    pub fn report(
        &self,
        session: &DocumentSession,
        tolerance: MatingFrameTolerance,
    ) -> Option<&Review> {
        self.cached
            .as_ref()
            .filter(|(key, _)| *key == Key::new(session, tolerance))
            .map(|(_, report)| report)
    }
    pub fn marks(&self, session: &DocumentSession, tolerance: MatingFrameTolerance) -> &[Mark] {
        if self.visible && self.report(session, tolerance).is_some_and(Result::is_ok) {
            &self.marks
        } else {
            &[]
        }
    }
    pub fn is_stale(&self, session: &DocumentSession, tolerance: MatingFrameTolerance) -> bool {
        self.cached.is_some() && self.report(session, tolerance).is_none()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use mecha_application::DocumentCommand;
    use mecha_domain::{
        AssemblyBody, AssemblyJoint, Component, JointType, ProjectDocument, ReferenceFrame,
        Transform,
    };

    fn body(
        project: &mut ProjectDocument,
        name: &str,
        grounded: bool,
        origin: [f64; 3],
    ) -> (Uuid, Uuid) {
        let mut c = Component::placeholder(name);
        c.transform.position_m = origin;
        let b = AssemblyBody::new(name, c.id, grounded);
        let ids = (b.id, c.id);
        project.components.push(c);
        project.bodies.push(b);
        ids
    }
    fn mate(p: &mut ProjectDocument, a: Uuid, b: Uuid, kind: JointType, offset: [f64; 3]) {
        let fa = ReferenceFrame::new("A", a, Transform::identity());
        let fb = ReferenceFrame::new(
            "B",
            b,
            Transform {
                position_m: offset,
                ..Transform::identity()
            },
        );
        let j = AssemblyJoint::new("Joint", kind, a, b, fa.id, fb.id);
        p.reference_frames.extend([fa, fb]);
        p.joints.push(j);
    }
    pub(crate) fn fixture() -> (ProjectDocument, Vec<(Uuid, State)>) {
        let mut p = ProjectDocument::new("Assembly markers");
        let (g, gid) = body(&mut p, "Ground", true, [0., 0., 0.]);
        let (a, aid) = body(&mut p, "Locked", false, [0.02, 0., 0.]);
        mate(&mut p, g, a, JointType::Fixed, [-0.02, 0., 0.]);
        let (b, bid) = body(&mut p, "Mobile", false, [0., 0.04, 0.]);
        mate(&mut p, g, b, JointType::Revolute, [0., -0.04, 0.]);
        let (_, free) = body(&mut p, "Free", false, [0.08, 0.07, 0.]);
        let (bad_a, bad_aid) = body(&mut p, "Bad A", false, [0.09, 0., 0.]);
        let (bad_b, bad_bid) = body(&mut p, "Bad mate", false, [0.12, 0.04, 0.]);
        mate(&mut p, bad_a, bad_b, JointType::Fixed, [0.; 3]);
        (
            p,
            vec![
                (gid, State::Grounded),
                (aid, State::Locked),
                (bid, State::Mobile),
                (free, State::Free),
                (bad_aid, State::Violated),
                (bad_bid, State::Violated),
            ],
        )
    }
    #[test]
    fn cache_tracks_revision_session_tolerance_and_visibility() {
        let (p, expected) = fixture();
        let mut s = DocumentSession::new_unsaved(p.clone()).unwrap();
        let tol = MatingFrameTolerance::new(1e-7, 1e-6);
        let mut overlay = Overlay::default();
        overlay.analyze(&s, tol);
        let marks = overlay.marks(&s, tol);
        assert_eq!(marks.len(), expected.len());
        for (id, state) in expected {
            let mark = marks.iter().find(|m| m.component_id == id).unwrap();
            assert_eq!(mark.state, state);
            assert_eq!(
                mark.floating,
                matches!(state, State::Free | State::Violated)
            );
            if state == State::Violated {
                assert!(mark.local_dof.is_none());
            }
        }
        assert_eq!(s.document(), &p);
        overlay.visible = false;
        assert!(overlay.marks(&s, tol).is_empty());
        overlay.visible = true;
        let different = MatingFrameTolerance::new(1e-6, 1e-6);
        assert!(overlay.is_stale(&s, different));
        assert!(overlay.marks(&s, different).is_empty());
        let mut transform = p.components[1].transform.clone();
        transform.position_m[0] += 0.001;
        s.execute(
            DocumentCommand::SetComponentTransform {
                component_id: p.components[1].id,
                transform,
            },
            s.revision(),
        )
        .unwrap();
        assert!(overlay.is_stale(&s, tol));
        assert!(overlay.marks(&s, tol).is_empty());
        overlay.analyze(&s, tol);
        assert!(
            overlay
                .marks(&s, tol)
                .iter()
                .find(|m| m.component_id == p.components[1].id)
                .is_some_and(|m| m.state == State::Violated)
        );
        s.undo(s.revision()).unwrap();
        assert!(overlay.marks(&s, tol).is_empty());
        overlay.analyze(&s, tol);
        assert!(
            overlay
                .marks(&s, tol)
                .iter()
                .find(|m| m.component_id == p.components[1].id)
                .is_some_and(|m| m.state == State::Locked)
        );
        let replacement = DocumentSession::new_unsaved(p).unwrap();
        assert!(overlay.marks(&replacement, tol).is_empty());
    }

    #[test]
    fn failed_analysis_clears_previous_markers() {
        let (p, _) = fixture();
        let s = DocumentSession::new_unsaved(p).unwrap();
        let mut overlay = Overlay::default();
        overlay.analyze(&s, MatingFrameTolerance::default());
        assert!(
            !overlay
                .marks(&s, MatingFrameTolerance::default())
                .is_empty()
        );
        let tol = MatingFrameTolerance::new(-1., 1e-6);
        overlay.analyze(&s, tol);
        assert!(overlay.report(&s, tol).is_some_and(Result::is_err));
        assert!(overlay.marks(&s, tol).is_empty());
    }
}
