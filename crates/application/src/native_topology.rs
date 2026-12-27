//! Read-only native feature topology and immutable feature-result references.
//! Never interpret a viewport triangle number as a B-rep face or edge.

use mecha_domain::{ExtrudeFeatureState, ProjectDocument};
use mecha_geometry::{
    BackendId, GeometryKernel, KernelCapability, KernelError, SerializedShape,
    topology::{TopologyAddress, TopologyCatalog, TopologyElement},
};
use mecha_project::{AssetObject, sha256_hex};
use serde::{Deserialize, Serialize};
use thiserror::Error;
use uuid::Uuid;

const ADDRESS_VERSION: u32 = 1;

/// Persistent-address envelope for a specific immutable result, not a
/// topological naming guarantee across parameter edits or Boolean operations.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct ResultIdentity {
    address_version: u32,
    project_id: Uuid,
    feature_id: Uuid,
    asset_id: Uuid,
    input_fingerprint_sha256: String,
    evaluator_version: String,
    brep_sha256: String,
    byte_length: u64,
    backend_id: BackendId,
    backend_version: String,
    format: String,
}

#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NativeTopologyReference {
    identity: ResultIdentity,
    pub address: TopologyAddress,
}

#[derive(Clone, Debug)]
pub struct NativeTopologyReview {
    identity: ResultIdentity,
    catalog: TopologyCatalog,
    // Present only after the backend certifies exact native/source equality.
    perforated_profile: Option<(mecha_geometry::ExtrudeRequest, mecha_geometry::PlaneFrame3)>,
}

/// Editable hole geometry in the existing Pocket sketch's local basis.
#[derive(Clone, Debug, PartialEq)]
pub struct BlindCircleEditRow {
    pub entity_id: Option<Uuid>,
    pub center_m: [f64; 2],
    pub diameter_m: f64,
    pub depth_m: f64,
}

/// Explicit offsets in the native face's unflipped U/V/normal basis.
/// Twist is around the chosen signed normal and does not move the origin.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FaceMateOptions {
    pub offset_m: [f64; 3],
    pub inward: bool,
    pub twist_rad: f64,
}

/// Native straight-edge direction, tied to a catalog address.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MateEdgeDirection {
    pub address: TopologyAddress,
    pub start_m: [f64; 3],
    pub end_m: [f64; 3],
    pub direction_unit: [f64; 3],
    pub length_m: f64,
}

/// A fixed body-local datum, not an associative link or a solved mate.
/// Private receipt fields ensure only a reviewed, current session can apply it.
#[derive(Clone, Debug)]
pub struct FaceMatePreview {
    session_id: Uuid,
    revision: u64,
    occurrence: Uuid,
    frame: mecha_domain::ReferenceFrame,
    world: crate::sketch_placement::RigidTransform,
}

impl FaceMatePreview {
    pub fn occurrence(&self) -> Uuid {
        self.occurrence
    }

    pub fn frame(&self) -> &mecha_domain::ReferenceFrame {
        &self.frame
    }

    pub fn world(&self) -> crate::sketch_placement::RigidTransform {
        self.world
    }

    pub fn apply(
        self,
        session: &mut crate::DocumentSession,
    ) -> Result<crate::CommandReceipt, String> {
        if session.session_id() != self.session_id || session.revision() != self.revision {
            return Err("Mating datum is stale; inspect and review again.".into());
        }
        session
            .execute(
                crate::DocumentCommand::AddReferenceFrame { frame: self.frame },
                self.revision,
            )
            .map_err(|error| error.to_string())
    }
}

#[derive(Debug, Error, PartialEq)]
pub enum NativeTopologyError {
    #[error("feature has no current, provenance-matched native B-rep result")]
    NoCurrentResult,
    #[error("native topology object does not match its declared digest and length")]
    ObjectMismatch,
    #[error("native topology reference belongs to another or outdated feature result")]
    StaleReference,
    #[error("native topology address is outside the verified catalog")]
    MissingElement,
    #[error("Select an analytic planar native face")]
    NotPlanar,
    #[error("Select a certified native circular rim edge")]
    NotCircularRim,
    #[error(
        "Choose a finite straight boundary edge perpendicular to the datum normal/axis, from the same native shell"
    )]
    InvalidMateDirection,
    #[error(
        "Select the single visible occurrence of this result; shared or superseded results are not editable here"
    )]
    AmbiguousOccurrence,
    #[error("Add a rigid assembly body to this occurrence before creating a datum")]
    MissingBody,
    #[error("Face offset must be finite and between 0 and 1000 mm")]
    InvalidOffset,
    #[error("Mating offsets must be finite within ±1000 mm and twist within ±360 degrees")]
    InvalidMateOptions,
    #[error(
        "Follow cap requires a unique positive New Solid end cap on a fixed source plane and outside offset at least 0.01 mm"
    )]
    UnsupportedCap,
    #[error("Hole profile edit refused: {0}")]
    HoleEdit(String),
    #[error(transparent)]
    Placement(#[from] crate::sketch_placement::SketchPlacementError),
    #[error(transparent)]
    Kernel(#[from] KernelError),
}

fn current_identity(
    document: &ProjectDocument,
    feature_id: Uuid,
) -> Result<ResultIdentity, NativeTopologyError> {
    let missing = || NativeTopologyError::NoCurrentResult;
    let feature = document
        .extrude_features
        .iter()
        .find(|f| f.id == feature_id && f.state == ExtrudeFeatureState::UpToDate)
        .ok_or_else(missing)?;
    let asset_id = feature.result_geometry_asset_id.ok_or_else(missing)?;
    let asset = document
        .generated_geometry_assets
        .iter()
        .find(|a| a.id == asset_id)
        .ok_or_else(missing)?;
    let fingerprint = feature
        .input_fingerprint_sha256
        .as_ref()
        .ok_or_else(missing)?;
    let evaluator = feature.evaluator_version.as_ref().ok_or_else(missing)?;
    if !document.generated_geometry_provenance.iter().any(|p| {
        p.geometry_asset_id == asset_id
            && p.feature_id == feature_id
            && &p.input_fingerprint_sha256 == fingerprint
            && &p.evaluator_version == evaluator
    }) {
        return Err(missing());
    }
    Ok(ResultIdentity {
        address_version: ADDRESS_VERSION,
        project_id: document.project_id,
        feature_id,
        asset_id,
        input_fingerprint_sha256: fingerprint.clone(),
        evaluator_version: evaluator.clone(),
        brep_sha256: asset.brep_sha256.clone().ok_or_else(missing)?,
        byte_length: asset.brep_byte_length.ok_or_else(missing)?,
        backend_id: BackendId::new(asset.brep_kernel_id.clone().ok_or_else(missing)?)?,
        backend_version: asset.brep_kernel_version.clone().ok_or_else(missing)?,
        format: asset.brep_format.clone().ok_or_else(missing)?,
    })
}

impl NativeTopologyReview {
    /// Perform on a geometry worker, using the actual native object loaded
    /// from the sidecar or staged publication. Verify it again even if the
    /// caller says it was loaded through the verified object store.
    pub fn inspect(
        document: &ProjectDocument,
        feature_id: Uuid,
        object: &AssetObject,
        kernel: &dyn GeometryKernel,
    ) -> Result<Self, NativeTopologyError> {
        let identity = current_identity(document, feature_id)?;
        if object.sha256 != identity.brep_sha256
            || object.bytes.len() as u64 != identity.byte_length
            || sha256_hex(&object.bytes) != identity.brep_sha256
        {
            return Err(NativeTopologyError::ObjectMismatch);
        }
        let desc = kernel.descriptor();
        desc.validate()?;
        if !desc.supports(KernelCapability::TopologyInspection) {
            return Err(
                KernelError::UnsupportedCapability(KernelCapability::TopologyInspection).into(),
            );
        }
        if desc.backend_id != identity.backend_id
            || desc.backend_version != identity.backend_version
        {
            return Err(KernelError::InvalidSerializedShape.into());
        }
        let native = SerializedShape {
            backend_id: identity.backend_id.clone(),
            format: identity.format.clone(),
            backend_version: identity.backend_version.clone(),
            bytes: object.bytes.clone(),
        };
        native.validate()?;
        let shape = kernel.deserialize_shape(&native)?;
        let report = kernel.validate_shape(&shape)?;
        report.validate()?;
        if !report.is_valid || report.solid_count != 1 {
            return Err(KernelError::InvalidKernelResult.into());
        }
        let catalog = kernel.inspect_topology(&shape)?;
        catalog.validate()?;
        let perforated_profile = (|| {
            let feature = document
                .extrude_features
                .iter()
                .find(|f| f.id == feature_id)?;
            let sketch = document
                .sketches
                .iter()
                .find(|s| s.id == feature.source_sketch_id)?;
            let profile = crate::extrude_feature::authored_extrusion_request(
                sketch,
                feature,
                Default::default(),
            )
            .ok()?;
            if profile.hole_boundaries.is_empty() {
                return None;
            }
            let plane = crate::sketch_placement::resolve_sketch_plane(
                document,
                feature.source_reference_frame_id,
            )
            .ok()?;
            kernel
                .verify_perforated_prism(&shape, &profile, &plane)
                .ok()?;
            Some((profile, plane))
        })();
        Ok(Self {
            identity,
            catalog,
            perforated_profile,
        })
    }

    fn preflight_blind_circles(
        &self,
        requests: &[mecha_geometry::ConvexPrismBlindCircleRequest],
    ) -> Result<(), KernelError> {
        if requests.is_empty() {
            return Err(KernelError::InvalidRequest("no blind circles".into()));
        }
        if let Some((profile, plane)) = &self.perforated_profile {
            if requests.iter().any(|r| r.source_plane != *plane) {
                return Err(KernelError::InvalidRequest(
                    "perforated native source plane changed".into(),
                ));
            }
            mecha_geometry::topology::validate_perforated_prism_profile(profile, requests)
        } else {
            mecha_geometry::topology::validate_convex_prism_blind_circles_target(
                &self.catalog,
                requests,
            )
        }
    }

    pub fn catalog(&self) -> &TopologyCatalog {
        &self.catalog
    }

    fn ensure_current(&self, document: &ProjectDocument) -> Result<(), NativeTopologyError> {
        if current_identity(document, self.identity.feature_id)
            .ok()
            .as_ref()
            != Some(&self.identity)
        {
            return Err(NativeTopologyError::StaleReference);
        }
        Ok(())
    }

    pub fn reference(
        &self,
        document: &ProjectDocument,
        address: TopologyAddress,
    ) -> Result<NativeTopologyReference, NativeTopologyError> {
        self.ensure_current(document)?;
        self.catalog
            .resolve(address)
            .ok_or(NativeTopologyError::MissingElement)?;
        Ok(NativeTopologyReference {
            identity: self.identity.clone(),
            address,
        })
    }

    /// Preview an exact native planar backing-plane datum for an explicitly
    /// identified occurrence. Shared geometry is safe here: the only eventual
    /// edit is an independent reference frame on the selected body.
    pub fn preview_face_mate(
        &self,
        session: &crate::DocumentSession,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        options: FaceMateOptions,
    ) -> Result<FaceMatePreview, NativeTopologyError> {
        let TopologyElement::Face(face) = self.resolve(session.document(), reference)? else {
            return Err(NativeTopologyError::NotPlanar);
        };
        let plane = face.planar_frame.ok_or(NativeTopologyError::NotPlanar)?;
        self.preview_mate_on_plane(session, reference, occurrence, options, plane, None)
    }

    /// Create a fixed axis datum at a certified native rim's center/station.
    /// Only axial offset is allowed; the radius is not a fit verdict.
    pub fn preview_rim_mate(
        &self,
        session: &crate::DocumentSession,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        axial_offset_m: f64,
        reverse: bool,
        twist_rad: f64,
    ) -> Result<FaceMatePreview, NativeTopologyError> {
        let TopologyElement::Edge(edge) = self.resolve(session.document(), reference)? else {
            return Err(NativeTopologyError::NotCircularRim);
        };
        let rim = edge
            .circular_rim
            .ok_or(NativeTopologyError::NotCircularRim)?;
        self.preview_mate_on_plane(
            session,
            reference,
            occurrence,
            FaceMateOptions {
                offset_m: [0., 0., axial_offset_m],
                inward: reverse,
                twist_rad,
            },
            rim.frame,
            None,
        )
    }

    fn mate_datum_plane(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
    ) -> Result<mecha_geometry::PlaneFrame3, NativeTopologyError> {
        match self.resolve(document, reference)? {
            TopologyElement::Face(face) => face.planar_frame.ok_or(NativeTopologyError::NotPlanar),
            TopologyElement::Edge(edge) => edge
                .circular_rim
                .map(|r| r.frame)
                .ok_or(NativeTopologyError::NotCircularRim),
            _ => Err(NativeTopologyError::InvalidMateDirection),
        }
    }

    fn exact_edge_direction(
        &self,
        datum: TopologyAddress,
        address: TopologyAddress,
        normal: [f64; 3],
    ) -> Result<MateEdgeDirection, NativeTopologyError> {
        use mecha_geometry::topology::{CurveKind, TopologyKind};
        let invalid = || NativeTopologyError::InvalidMateDirection;
        if address.kind != TopologyKind::Edge || datum.shell != address.shell || datum == address {
            return Err(invalid());
        }
        if datum.kind == TopologyKind::Face {
            let Some(TopologyElement::Face(face)) = self.catalog.resolve(datum) else {
                return Err(invalid());
            };
            if !face.wires.iter().flatten().any(|e| e.edge == address.index) {
                return Err(invalid());
            }
        }
        let Some(TopologyElement::Edge(edge)) = self.catalog.resolve(address) else {
            return Err(invalid());
        };
        if edge.curve != CurveKind::Line {
            return Err(invalid());
        }
        let shell = &self.catalog.shells[address.shell as usize];
        let start_m = shell.vertices_m[edge.vertices[0] as usize];
        let end_m = shell.vertices_m[edge.vertices[1] as usize];
        let delta = std::array::from_fn::<_, 3, _>(|i| end_m[i] - start_m[i]);
        let length = delta.iter().map(|x| x * x).sum::<f64>().sqrt();
        if !length.is_finite() || length < 1e-8 {
            return Err(invalid());
        }
        let raw = delta.map(|v| v / length);
        let dot = (0..3).map(|i| raw[i] * normal[i]).sum::<f64>();
        // Only remove round-off. An oblique edge is NOT an in-plane direction.
        if !dot.is_finite() || dot.abs() > 1e-8 {
            return Err(invalid());
        }
        let projected = std::array::from_fn::<_, 3, _>(|i| raw[i] - dot * normal[i]);
        let norm = projected.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !norm.is_finite() || norm < 0.9 {
            return Err(invalid());
        }
        Ok(MateEdgeDirection {
            address,
            start_m,
            end_m,
            direction_unit: projected.map(|v| v / norm),
            length_m: length,
        })
    }

    /// Deterministic, bounded list for the reviewed selector. For a planar
    /// face, only its native boundary; for a rim, perpendicular line edges
    /// of the same shell. No data from tessellated curves.
    pub fn mate_edge_directions(
        &self,
        document: &ProjectDocument,
        datum: &NativeTopologyReference,
    ) -> Result<Vec<MateEdgeDirection>, NativeTopologyError> {
        let plane = self.mate_datum_plane(document, datum)?;
        let shell = &self.catalog.shells[datum.address.shell as usize];
        Ok((0..shell.edges.len())
            .filter_map(|i| {
                self.exact_edge_direction(
                    datum.address,
                    TopologyAddress {
                        shell: datum.address.shell,
                        kind: mecha_geometry::topology::TopologyKind::Edge,
                        index: i as u32,
                    },
                    plane.normal_unit,
                )
                .ok()
            })
            .take(128)
            .collect())
    }

    /// Preserve the original datum anchor/offset basis, replacing only the
    /// in-plane orientation. Both references are checked against this exact
    /// result; the direction edge never selects another occurrence.
    pub fn preview_edge_oriented_mate(
        &self,
        session: &crate::DocumentSession,
        datum: &NativeTopologyReference,
        direction: &NativeTopologyReference,
        occurrence: Uuid,
        options: FaceMateOptions,
        reverse_edge: bool,
    ) -> Result<FaceMatePreview, NativeTopologyError> {
        let plane = self.mate_datum_plane(session.document(), datum)?;
        self.resolve(session.document(), direction)?;
        let edge =
            self.exact_edge_direction(datum.address, direction.address, plane.normal_unit)?;
        if datum.address.kind == mecha_geometry::topology::TopologyKind::Edge
            && options.offset_m[..2] != [0., 0.]
        {
            return Err(NativeTopologyError::InvalidMateOptions);
        }
        let x = edge
            .direction_unit
            .map(|v| if reverse_edge { -v } else { v });
        self.preview_mate_on_plane(session, datum, occurrence, options, plane, Some(x))
    }

    fn preview_mate_on_plane(
        &self,
        session: &crate::DocumentSession,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        options: FaceMateOptions,
        mut plane: mecha_geometry::PlaneFrame3,
        edge_x: Option<[f64; 3]>,
    ) -> Result<FaceMatePreview, NativeTopologyError> {
        use crate::sketch_placement::{RigidTransform, resolve_rigid_component_transform};
        use mecha_domain::{ReferenceFrame, Transform};
        let document = session.document();
        if options
            .offset_m
            .iter()
            .any(|x| !x.is_finite() || x.abs() > 1.0)
            || !options.twist_rad.is_finite()
            || options.twist_rad.abs() > std::f64::consts::TAU
        {
            return Err(NativeTopologyError::InvalidMateOptions);
        }
        let mut copies = document.components.iter().filter(|c| c.id == occurrence);
        if copies
            .next()
            .is_none_or(|c| c.geometry_asset_id != Some(self.identity.asset_id))
            || copies.next().is_some()
            || document
                .generated_geometry_provenance
                .iter()
                .any(|p| p.upstream_geometry_asset_id == Some(self.identity.asset_id))
        {
            return Err(NativeTopologyError::AmbiguousOccurrence);
        }
        let mut bodies = document
            .bodies
            .iter()
            .filter(|b| b.component_id == occurrence);
        let body = bodies.next().ok_or(NativeTopologyError::MissingBody)?;
        if bodies.next().is_some() {
            return Err(NativeTopologyError::MissingBody);
        }
        let world_body = resolve_rigid_component_transform(document, occurrence)?;
        let [u, v, n] = options.offset_m;
        for i in 0..3 {
            plane.origin_m[i] +=
                u * plane.x_axis_unit[i] + v * plane.y_axis_unit[i] + n * plane.normal_unit[i];
        }
        if let Some(x) = edge_x {
            let z = plane.normal_unit;
            plane.x_axis_unit = x;
            plane.y_axis_unit = [
                z[1] * x[2] - z[2] * x[1],
                z[2] * x[0] - z[0] * x[2],
                z[0] * x[1] - z[1] * x[0],
            ];
        }
        if options.inward {
            plane.y_axis_unit = plane.y_axis_unit.map(|v| -v);
            plane.normal_unit = plane.normal_unit.map(|v| -v);
        }
        let (sin, cos) = options.twist_rad.sin_cos();
        let (x, y) = (plane.x_axis_unit, plane.y_axis_unit);
        plane.x_axis_unit = std::array::from_fn(|i| cos * x[i] + sin * y[i]);
        plane.y_axis_unit = std::array::from_fn(|i| -sin * x[i] + cos * y[i]);
        let local = RigidTransform::from_plane(plane)?;
        let frame = ReferenceFrame::new(
            format!(
                "Fixed mate datum S{} {}{}",
                reference.address.shell,
                if reference.address.kind == mecha_geometry::topology::TopologyKind::Edge {
                    "E"
                } else {
                    "F"
                },
                reference.address.index
            ),
            body.id,
            Transform {
                position_m: local.translation_m,
                rotation_xyzw: local.rotation_xyzw,
                scale: [1.; 3],
            },
        );
        Ok(FaceMatePreview {
            session_id: session.session_id(),
            revision: session.revision(),
            occurrence,
            frame,
            world: world_body.compose(local),
        })
    }

    /// Snapshot a verified planar face in the selected body's local coordinates.
    /// This is an authored fixed datum, NOT a semantic face attachment after rebuild.
    pub fn fixed_face_sketch(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        inward: bool,
        offset_m: f64,
    ) -> Result<(mecha_domain::ReferenceFrame, mecha_domain::Sketch), NativeTopologyError> {
        use crate::sketch_placement::{RigidTransform, resolve_rigid_component_transform};
        use mecha_domain::{ReferenceFrame, Sketch, Transform};
        let TopologyElement::Face(face) = self.resolve(document, reference)? else {
            return Err(NativeTopologyError::NotPlanar);
        };
        let mut plane = face.planar_frame.ok_or(NativeTopologyError::NotPlanar)?;
        if !offset_m.is_finite() || !(0.0..=1.0).contains(&offset_m) {
            return Err(NativeTopologyError::InvalidOffset);
        }
        let mut copies = document
            .components
            .iter()
            .filter(|c| c.geometry_asset_id == Some(self.identity.asset_id));
        if copies.next().is_none_or(|c| c.id != occurrence)
            || copies.next().is_some()
            || document
                .generated_geometry_provenance
                .iter()
                .any(|p| p.upstream_geometry_asset_id == Some(self.identity.asset_id))
        {
            return Err(NativeTopologyError::AmbiguousOccurrence);
        }
        let mut bodies = document
            .bodies
            .iter()
            .filter(|b| b.component_id == occurrence);
        let body = bodies.next().ok_or(NativeTopologyError::MissingBody)?;
        if bodies.next().is_some() {
            return Err(NativeTopologyError::MissingBody);
        }
        // Verify the entire occurrence transform is rigid. The owning body
        // and native geometry have the same local coordinate system.
        resolve_rigid_component_transform(document, occurrence)?;
        for i in 0..3 {
            plane.origin_m[i] += offset_m * plane.normal_unit[i];
        }
        if inward {
            plane.y_axis_unit = plane.y_axis_unit.map(|v| -v);
            plane.normal_unit = plane.normal_unit.map(|v| -v);
        }
        let placement = RigidTransform::from_plane(plane)?;
        let frame = ReferenceFrame::new(
            format!("Fixed face datum {}", reference.address.index),
            body.id,
            Transform {
                position_m: placement.translation_m,
                rotation_xyzw: placement.rotation_xyzw,
                scale: [1.0; 3],
            },
        );
        let sketch = Sketch::new("Face sketch (fixed datum)", Some(frame.id));
        Ok((frame, sketch))
    }

    /// Author an explicit depth-following support, not a promise to remap
    /// arbitrary native face indices after Boolean operations.
    pub fn following_cap_sketch(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        offset_m: f64,
    ) -> Result<(mecha_domain::ReferenceFrame, mecha_domain::Sketch), NativeTopologyError> {
        let (frame, mut sketch) =
            self.fixed_face_sketch(document, reference, occurrence, true, offset_m)?;
        let target = document
            .extrude_features
            .iter()
            .find(|f| f.id == self.identity.feature_id)
            .ok_or(NativeTopologyError::UnsupportedCap)?;
        if target.operation != mecha_domain::ExtrudeOperation::NewSolid || offset_m < 0.00001 {
            return Err(NativeTopologyError::UnsupportedCap);
        }
        let source = document
            .sketches
            .iter()
            .find(|s| {
                s.id == target.source_sketch_id
                    && s.reference_frame_id == target.source_reference_frame_id
                    && s.extrusion_cap_support.is_none()
            })
            .ok_or(NativeTopologyError::UnsupportedCap)?;
        let plane =
            crate::sketch_placement::resolve_sketch_plane(document, source.reference_frame_id)?;
        let address = crate::feature_recompute::unique_positive_end_cap(
            &self.catalog,
            plane,
            target.distance_m,
        )
        .ok_or(NativeTopologyError::UnsupportedCap)?;
        if reference.address != address {
            return Err(NativeTopologyError::UnsupportedCap);
        }
        let source_plane = if let Some(reference_frame_id) = source.reference_frame_id {
            let native = crate::sketch_placement::RigidTransform::from_plane(plane)?;
            Some(mecha_domain::ExtrusionCapSourcePlane {
                reference_frame_id,
                motion_owner_component_id: None,
                native_transform: mecha_domain::Transform {
                    position_m: native.translation_m,
                    rotation_xyzw: native.rotation_xyzw,
                    scale: [1.; 3],
                },
            })
        } else {
            None
        };
        sketch.extrusion_cap_support = Some(mecha_domain::ExtrusionCapSupport {
            feature_id: target.id,
            source_sketch_id: target.source_sketch_id,
            profile_signature_sha256: target.profile_signature_sha256.clone(),
            occurrence_id: occurrence,
            outside_offset_m: offset_m,
            source_plane,
        });
        sketch.name = "Sketch following extrusion end cap".into();
        Ok((frame, sketch))
    }

    /// Explicitly opt into rigid source-plane movement, only for its
    /// independent original owner. The original fixed datum remains intact.
    pub fn following_moving_cap_sketch(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        offset_m: f64,
    ) -> Result<(mecha_domain::ReferenceFrame, mecha_domain::Sketch), NativeTopologyError> {
        let (frame, mut sketch) =
            self.following_cap_sketch(document, reference, occurrence, offset_m)?;
        let receipt = sketch
            .extrusion_cap_support
            .as_mut()
            .and_then(|s| s.source_plane.as_mut())
            .ok_or(NativeTopologyError::UnsupportedCap)?;
        receipt.motion_owner_component_id = Some(crate::sketch_placement::cap_motion_owner(
            document,
            receipt.reference_frame_id,
            occurrence,
        )?);
        sketch.name = "Sketch following movable extrusion source".into();
        Ok((frame, sketch))
    }

    /// Direct analytic through-hole edit of an isolated New Solid's source
    /// profile. This deliberately does NOT use Truck's unreliable curved
    /// Boolean intersection result, and does not change another occurrence.
    /// The existing extrusion kernel sweeps the amended exact inner wire.
    /// Center coordinates are in the original source sketch (SI metres).
    pub fn through_hole_profile_edit(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        center_m: [f64; 2],
        diameter_m: f64,
    ) -> Result<(mecha_domain::Sketch, mecha_domain::ExtrudeFeature), NativeTopologyError> {
        use crate::{
            ProfileLoopRole, SketchProfileTolerance, analyze_sketch_profiles,
            create_extrude_feature,
        };
        use mecha_domain::{ExtrudeOperation, SketchEntity, SketchGeometry};
        let refuse = |message: &str| NativeTopologyError::HoleEdit(message.to_owned());
        self.resolve(document, reference)?;
        let target = document
            .extrude_features
            .iter()
            .find(|f| f.id == self.identity.feature_id)
            .ok_or(NativeTopologyError::NoCurrentResult)?;
        if target.operation != ExtrudeOperation::NewSolid {
            return Err(refuse("select an original New Solid extrusion end cap"));
        }
        let mut copies = document
            .components
            .iter()
            .filter(|c| c.geometry_asset_id == Some(self.identity.asset_id));
        if copies.next().is_none_or(|c| c.id != occurrence) || copies.next().is_some() {
            return Err(NativeTopologyError::AmbiguousOccurrence);
        }
        crate::sketch_placement::resolve_rigid_component_transform(document, occurrence)?;
        if document.extrude_features.iter().any(|f| {
            f.id != target.id
                && (f.source_sketch_id == target.source_sketch_id
                    || f.operation
                        == (ExtrudeOperation::Pocket {
                            target_feature_id: target.id,
                        }))
        }) || document.sketches.iter().any(|s| {
            s.extrusion_cap_support
                .as_ref()
                .is_some_and(|a| a.feature_id == target.id)
        }) || document
            .generated_geometry_provenance
            .iter()
            .any(|p| p.upstream_geometry_asset_id == Some(self.identity.asset_id))
        {
            return Err(refuse(
                "source profile or extrusion already has dependent features or cap sketches; do not change shared design intent",
            ));
        }
        if center_m.iter().any(|v| !v.is_finite())
            || !diameter_m.is_finite()
            || !(0.0002..=2.0).contains(&diameter_m)
        {
            return Err(refuse(
                "finite center and diameter between 0.2 and 2000 mm required",
            ));
        }
        let source = document
            .sketches
            .iter()
            .find(|s| {
                s.id == target.source_sketch_id
                    && s.reference_frame_id == target.source_reference_frame_id
                    && s.extrusion_cap_support.is_none()
            })
            .ok_or_else(|| refuse("source sketch is missing or unsupported"))?;
        let plane =
            crate::sketch_placement::resolve_sketch_plane(document, source.reference_frame_id)?;
        if crate::feature_recompute::unique_positive_end_cap(
            &self.catalog,
            plane,
            target.distance_m,
        ) != Some(reference.address)
        {
            return Err(refuse(
                "pick the unique positive terminal cap, not a side or start face",
            ));
        }
        let tolerance = SketchProfileTolerance::default();
        let before =
            create_extrude_feature(source, target.name.clone(), target.distance_m, tolerance)
                .map_err(|e| refuse(&e.to_string()))?;
        if before.profile_entity_ids != target.profile_entity_ids
            || before.profile_signature_sha256 != target.profile_signature_sha256
        {
            return Err(refuse(
                "source profile identity changed; recompute before adding a hole",
            ));
        }
        let prior =
            analyze_sketch_profiles(source, tolerance).map_err(|e| refuse(&e.to_string()))?;
        let mut sketch = source.clone();
        let circle = SketchEntity::new(SketchGeometry::Circle {
            center_m,
            radius_m: diameter_m * 0.5,
        });
        let circle_id = circle.id;
        sketch.entities.push(circle);
        let analysis =
            analyze_sketch_profiles(&sketch, tolerance).map_err(|e| refuse(&e.to_string()))?;
        if !analysis.has_valid_region_topology()
            || analysis.hole_count() != prior.hole_count() + 1
            || !analysis.loops.iter().any(|l| {
                l.role == ProfileLoopRole::Hole
                    && l.edges.len() == 1
                    && l.edges[0].entity_id == circle_id
            })
        {
            return Err(refuse(
                "circle must lie strictly inside material without touching, crossing or enclosing an existing boundary",
            ));
        }
        let next =
            create_extrude_feature(&sketch, target.name.clone(), target.distance_m, tolerance)
                .map_err(|e| refuse(&e.to_string()))?;
        let mut feature = target.clone();
        feature.profile_entity_ids = next.profile_entity_ids;
        feature.profile_signature_sha256 = next.profile_signature_sha256;
        Ok((sketch, feature))
    }

    /// Author a separate, depth-following blind circular Pocket from an
    /// isolated convex polygon extrusion cap. Positive depth is measured from
    /// the cap, not from the cutter's noncoincident outside start.
    pub fn blind_circle_feature_edit(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        center_m: [f64; 2],
        diameter_m: f64,
        depth_m: f64,
    ) -> Result<
        (
            mecha_domain::ReferenceFrame,
            mecha_domain::Sketch,
            mecha_domain::ExtrudeFeature,
        ),
        NativeTopologyError,
    > {
        self.blind_circles_feature_edit(
            document,
            reference,
            occurrence,
            &[(center_m, diameter_m)],
            depth_m,
        )
    }

    /// Multiple disjoint circles in a single editable Pocket at one depth.
    pub fn blind_circles_feature_edit(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        holes: &[([f64; 2], f64)],
        depth_m: f64,
    ) -> Result<
        (
            mecha_domain::ReferenceFrame,
            mecha_domain::Sketch,
            mecha_domain::ExtrudeFeature,
        ),
        NativeTopologyError,
    > {
        let independent = holes
            .iter()
            .map(|&(center, diameter)| (center, diameter, depth_m))
            .collect::<Vec<_>>();
        self.blind_circles_with_depths_feature_edit(
            document,
            reference,
            occurrence,
            &independent,
            false,
        )
    }

    /// Author a group with an explicit depth per source circle ID.
    pub fn blind_circles_independent_depths_edit(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        holes: &[([f64; 2], f64, f64)],
    ) -> Result<
        (
            mecha_domain::ReferenceFrame,
            mecha_domain::Sketch,
            mecha_domain::ExtrudeFeature,
        ),
        NativeTopologyError,
    > {
        self.blind_circles_with_depths_feature_edit(
            document,
            reference,
            occurrence,
            holes,
            holes.len() > 1,
        )
    }

    fn blind_circles_with_depths_feature_edit(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        holes: &[([f64; 2], f64, f64)],
        individual: bool,
    ) -> Result<
        (
            mecha_domain::ReferenceFrame,
            mecha_domain::Sketch,
            mecha_domain::ExtrudeFeature,
        ),
        NativeTopologyError,
    > {
        const OFFSET: f64 = 0.0002;
        let (frame, mut sketch) =
            self.following_cap_sketch(document, reference, occurrence, OFFSET)?;
        let target = document
            .extrude_features
            .iter()
            .find(|f| f.id == self.identity.feature_id)
            .ok_or(NativeTopologyError::NoCurrentResult)?;
        if document.extrude_features.iter().any(|f| {
            f.operation
                == (mecha_domain::ExtrudeOperation::Pocket {
                    target_feature_id: target.id,
                })
        }) {
            return Err(NativeTopologyError::HoleEdit(
                "target already has downstream cut intent".into(),
            ));
        }
        let source_plane = crate::sketch_placement::resolve_sketch_plane(
            document,
            target.source_reference_frame_id,
        )?;
        let requests = holes
            .iter()
            .map(
                |&(center_m, diameter_m, depth_m)| mecha_geometry::ConvexPrismBlindCircleRequest {
                    source_plane,
                    prism_height_m: target.distance_m,
                    center_m,
                    radius_m: diameter_m * 0.5,
                    depth_m,
                },
            )
            .collect::<Vec<_>>();
        self.preflight_blind_circles(&requests)?;
        sketch.name = "Blind circular Pocket profile".into();
        let inverse =
            crate::sketch_placement::RigidTransform::from_transform(&frame.transform)?.inverse();
        for request in &requests {
            let mut point = source_plane.map_point(request.center_m);
            for i in 0..3 {
                point[i] += source_plane.normal_unit[i] * (target.distance_m + OFFSET);
            }
            let local = inverse.transform_point(point);
            if local[2].abs() > 1e-8 {
                return Err(NativeTopologyError::UnsupportedCap);
            }
            sketch.entities.push(mecha_domain::SketchEntity::new(
                mecha_domain::SketchGeometry::Circle {
                    center_m: [local[0], local[1]],
                    radius_m: request.radius_m,
                },
            ));
        }
        let mut feature = crate::create_pocket_feature(
            &sketch,
            if holes.len() == 1 {
                format!("Blind hole Ø{:.3} mm", holes[0].1 * 1000.)
            } else {
                format!("Blind Pocket ({} holes)", holes.len())
            },
            requests.iter().map(|r| r.depth_m).fold(0., f64::max) + OFFSET,
            target.id,
            Default::default(),
        )
        .map_err(|e| NativeTopologyError::HoleEdit(e.to_string()))?;
        if individual {
            feature.blind_circle_depths = sketch
                .entities
                .iter()
                .zip(requests.iter())
                .map(|(e, r)| mecha_domain::BlindCircleDepth {
                    entity_id: e.id,
                    depth_m: r.depth_m,
                })
                .collect();
            if !feature.valid_blind_circle_depths(&sketch) {
                return Err(NativeTopologyError::HoleEdit(
                    "invalid per-circle depth mapping".into(),
                ));
            }
        }
        Ok((frame, sketch, feature))
    }

    /// Resolve the one existing direct terminal circular Pocket attached
    /// to this original extrusion. Hidden upstream result is intentional;
    /// its immutable native geometry is the reference, not the visible cut.
    fn editable_blind_group<'a>(
        &self,
        document: &'a ProjectDocument,
    ) -> Result<
        (
            &'a mecha_domain::ExtrudeFeature,
            &'a mecha_domain::Sketch,
            mecha_geometry::PlaneFrame3,
            mecha_geometry::PlaneFrame3,
            f64,
        ),
        NativeTopologyError,
    > {
        use crate::sketch_placement::{
            plane_axes_match, resolve_authored_sketch_plane, resolve_rigid_component_transform,
            resolve_sketch_plane, signed_plane_height,
        };
        use mecha_domain::{ExtrudeOperation, SketchGeometry};
        let refuse = || {
            NativeTopologyError::HoleEdit("requires a current isolated circular Pocket with one unshared terminal result and an unconstrained source sketch".into())
        };
        self.ensure_current(document)?;
        let root = document
            .extrude_features
            .iter()
            .find(|f| f.id == self.identity.feature_id && f.operation == ExtrudeOperation::NewSolid)
            .ok_or_else(refuse)?;
        let mut children = document.extrude_features.iter().filter(|f| {
            f.operation
                == (ExtrudeOperation::Pocket {
                    target_feature_id: root.id,
                })
        });
        let pocket = children.next().ok_or_else(refuse)?;
        if children.next().is_some()
            || document.extrude_features.iter().any(|f| {
                f.operation
                    == (ExtrudeOperation::Pocket {
                        target_feature_id: pocket.id,
                    })
            })
        {
            return Err(refuse());
        }
        let child_identity = current_identity(document, pocket.id)?;
        if !document.generated_geometry_provenance.iter().any(|p| {
            p.geometry_asset_id == child_identity.asset_id
                && p.upstream_geometry_asset_id == Some(self.identity.asset_id)
        }) {
            return Err(refuse());
        }
        let sketch = document
            .sketches
            .iter()
            .find(|s| s.id == pocket.source_sketch_id)
            .ok_or_else(refuse)?;
        let support = sketch.extrusion_cap_support.as_ref().ok_or_else(refuse)?;
        if support.feature_id != root.id
            || !sketch.constraints.is_empty()
            || document
                .extrude_features
                .iter()
                .filter(|f| f.source_sketch_id == sketch.id)
                .count()
                != 1
            || !pocket.valid_blind_circle_depths(sketch)
            || sketch
                .entities
                .iter()
                .any(|e| !e.construction && !matches!(e.geometry, SketchGeometry::Circle { .. }))
        {
            return Err(refuse());
        }
        let mut root_parts = document
            .components
            .iter()
            .filter(|c| c.geometry_asset_id == Some(self.identity.asset_id));
        let root_part = root_parts.next().ok_or_else(refuse)?;
        let mut result_parts = document
            .components
            .iter()
            .filter(|c| c.geometry_asset_id == Some(child_identity.asset_id));
        let result_part = result_parts.next().ok_or_else(refuse)?;
        if root_parts.next().is_some()
            || result_parts.next().is_some()
            || root_part.id != support.occurrence_id
            || root_part.transform != result_part.transform
            || root_part.parent_component_id != result_part.parent_component_id
        {
            return Err(refuse());
        }
        let source = resolve_sketch_plane(document, root.source_reference_frame_id)?;
        let world = resolve_authored_sketch_plane(document, sketch)?;
        let inverse = resolve_rigid_component_transform(document, root_part.id)?.inverse();
        let plane = mecha_geometry::PlaneFrame3 {
            origin_m: inverse.transform_point(world.origin_m),
            x_axis_unit: inverse.transform_vector(world.x_axis_unit),
            y_axis_unit: inverse.transform_vector(world.y_axis_unit),
            normal_unit: inverse.transform_vector(world.normal_unit),
        };
        plane.validate()?;
        if crate::feature_recompute::unique_positive_end_cap(&self.catalog, source, root.distance_m)
            .is_none()
            || !plane_axes_match(plane.normal_unit, source.normal_unit.map(|v| -v))
            || (signed_plane_height(source, plane.origin_m)
                - root.distance_m
                - support.outside_offset_m)
                .abs()
                > 1e-8
        {
            return Err(refuse());
        }
        Ok((pocket, sketch, source, plane, root.distance_m))
    }

    fn group_requests(
        source: mecha_geometry::PlaneFrame3,
        plane: mecha_geometry::PlaneFrame3,
        height: f64,
        rows: &[BlindCircleEditRow],
    ) -> Vec<mecha_geometry::ConvexPrismBlindCircleRequest> {
        rows.iter()
            .map(|row| {
                let p = plane.map_point(row.center_m);
                let d = std::array::from_fn::<_, 3, _>(|i| p[i] - source.origin_m[i]);
                mecha_geometry::ConvexPrismBlindCircleRequest {
                    source_plane: source,
                    prism_height_m: height,
                    center_m: [source.x_axis_unit, source.y_axis_unit]
                        .map(|axis| (0..3).map(|i| axis[i] * d[i]).sum()),
                    radius_m: row.diameter_m * 0.5,
                    depth_m: row.depth_m,
                }
            })
            .collect()
    }

    /// Load existing design intent, proving all old circles qualify for
    /// constructive blind cutting before offering a replacement editor.
    pub fn existing_blind_group_rows(
        &self,
        document: &ProjectDocument,
    ) -> Result<Vec<BlindCircleEditRow>, NativeTopologyError> {
        let (feature, sketch, source, plane, height) = self.editable_blind_group(document)?;
        let offset = sketch
            .extrusion_cap_support
            .as_ref()
            .unwrap()
            .outside_offset_m;
        let rows = sketch
            .entities
            .iter()
            .filter(|e| !e.construction)
            .map(|e| {
                let mecha_domain::SketchGeometry::Circle { center_m, radius_m } = e.geometry else {
                    unreachable!()
                };
                Ok(BlindCircleEditRow {
                    entity_id: Some(e.id),
                    center_m,
                    diameter_m: radius_m * 2.,
                    depth_m: feature.blind_circle_depth_m(e.id, offset).ok_or_else(|| {
                        NativeTopologyError::HoleEdit("missing circle depth".into())
                    })?,
                })
            })
            .collect::<Result<Vec<_>, NativeTopologyError>>()?;
        if rows.len() != feature.profile_entity_ids.len()
            || rows
                .iter()
                .any(|r| !feature.profile_entity_ids.contains(&r.entity_id.unwrap()))
        {
            return Err(NativeTopologyError::HoleEdit(
                "circle profile identity does not match history".into(),
            ));
        }
        self.preflight_blind_circles(&Self::group_requests(source, plane, height, &rows))?;
        Ok(rows)
    }

    /// Replace the group definition in a single document transaction. Existing
    /// IDs survive geometry edits; only explicit new rows receive new IDs.
    /// Native base and previous published Pocket are never modified here.
    pub fn edit_existing_blind_group(
        &self,
        document: &ProjectDocument,
        rows: &[BlindCircleEditRow],
    ) -> Result<(mecha_domain::Sketch, mecha_domain::ExtrudeFeature), NativeTopologyError> {
        self.existing_blind_group_rows(document)?;
        let (old, sketch, source, plane, height) = self.editable_blind_group(document)?;
        self.preflight_blind_circles(&Self::group_requests(source, plane, height, rows))?;
        let offset = sketch
            .extrusion_cap_support
            .as_ref()
            .unwrap()
            .outside_offset_m;
        let mut next = sketch.clone();
        next.entities.retain(|e| e.construction);
        let mut depths = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for row in rows {
            let geometry = mecha_domain::SketchGeometry::Circle {
                center_m: row.center_m,
                radius_m: row.diameter_m * 0.5,
            };
            let entity = if let Some(id) = row.entity_id {
                let mut e = sketch
                    .entities
                    .iter()
                    .find(|e| e.id == id && !e.construction && seen.insert(id))
                    .cloned()
                    .ok_or_else(|| {
                        NativeTopologyError::HoleEdit("unknown or duplicate circle ID".into())
                    })?;
                e.geometry = geometry;
                e
            } else {
                mecha_domain::SketchEntity::new(geometry)
            };
            depths.push(mecha_domain::BlindCircleDepth {
                entity_id: entity.id,
                depth_m: row.depth_m,
            });
            next.entities.push(entity);
        }
        let travel = offset + rows.iter().map(|r| r.depth_m).fold(0., f64::max);
        let definition = crate::create_pocket_feature(
            &next,
            old.name.clone(),
            travel,
            self.identity.feature_id,
            Default::default(),
        )
        .map_err(|e| NativeTopologyError::HoleEdit(e.to_string()))?;
        let mut feature = old.clone();
        feature.profile_entity_ids = definition.profile_entity_ids;
        feature.profile_signature_sha256 = definition.profile_signature_sha256;
        feature.distance_m = travel;
        feature.blind_circle_depths = if rows.len() > 1 { depths } else { vec![] };
        if !feature.valid_blind_circle_depths(&next) {
            return Err(NativeTopologyError::HoleEdit(
                "invalid edited depth mapping".into(),
            ));
        }
        Ok((next, feature))
    }

    pub fn resolve(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
    ) -> Result<TopologyElement<'_>, NativeTopologyError> {
        self.ensure_current(document)?;
        if reference.identity != self.identity {
            return Err(NativeTopologyError::StaleReference);
        }
        self.catalog
            .resolve(reference.address)
            .ok_or(NativeTopologyError::MissingElement)
    }
}
