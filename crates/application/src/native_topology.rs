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
    #[error(
        "Select the single visible occurrence of this result; shared or superseded results are not editable here"
    )]
    AmbiguousOccurrence,
    #[error("Add a rigid assembly body to this occurrence before creating a face datum")]
    MissingBody,
    #[error("Face offset must be finite and between 0 and 1000 mm")]
    InvalidOffset,
    #[error(
        "Follow cap requires a unique positive New Solid end cap on a fixed source plane and outside offset at least 0.01 mm"
    )]
    UnsupportedCap,
    #[error("Through-hole profile edit refused: {0}")]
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
        Ok(Self { identity, catalog })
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
        mecha_geometry::topology::validate_convex_prism_blind_circles_target(
            &self.catalog,
            &requests,
        )?;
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
