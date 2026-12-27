//! Owned, kernel-native topology inventory. Addresses are catalog-local, not
//! persistent names across recomputation. The application binds them to a
//! verified immutable B-rep asset before presenting them as references.

use crate::{
    ConvexPrismBlindCircleRequest, KernelError, PlaneFrame3, RectangularPrismBlindCircleRequest,
};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TopologyKind {
    Vertex,
    Edge,
    Face,
}

#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TopologyAddress {
    pub shell: u32,
    pub kind: TopologyKind,
    pub index: u32,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveKind {
    Line,
    Spline,
    Intersection,
    Other,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SurfaceKind {
    Plane,
    Spline,
    Revolution,
    Other,
}

/// Certified circular native edge, with the center at the picked rim station.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CircularRim {
    pub frame: PlaneFrame3,
    pub radius_m: f64,
}
impl CircularRim {
    /// Verify the native topological vertex agrees with the certified curve.
    pub fn contains_vertex(&self, vertex: [f64; 3]) -> bool {
        let delta = std::array::from_fn::<_, 3, _>(|i| vertex[i] - self.frame.origin_m[i]);
        let length = delta.iter().map(|v| v * v).sum::<f64>().sqrt();
        let height = (0..3)
            .map(|i| delta[i] * self.frame.normal_unit[i])
            .sum::<f64>();
        length.is_finite() && height.abs() <= 1e-8 && (length - self.radius_m).abs() <= 1e-8
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyEdge {
    pub vertices: [u32; 2],
    pub curve: CurveKind,
    pub circular_rim: Option<CircularRim>,
    /// Optional bounded native-curve samples for display only. A straight
    /// edge uses its exact vertices instead. Do not use samples for metrology.
    pub display_samples_m: Option<Vec<[f64; 3]>>,
}

/// Orientation describes traversal of the stored edge in this wire.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TopologyEdgeUse {
    pub edge: u32,
    pub forward: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyFace {
    pub surface: SurfaceKind,
    pub forward: bool,
    pub wires: Vec<Vec<TopologyEdgeUse>>,
    /// Exact oriented native plane, never inferred from display triangles.
    pub planar_frame: Option<crate::PlaneFrame3>,
    /// Trimmed kernel tessellation for display picking, indexed by this
    /// actual face, not an inferred range in the whole-solid display mesh.
    /// None withholds picking when tessellation is unavailable or too large.
    pub display_triangles_m: Option<Vec<[[f64; 3]; 3]>>,
}

/// Shared cap for optional face-picking data, separate from shape validity.
pub const MAX_FACE_PICK_TRIANGLES: usize = 32_768;

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyShell {
    pub vertices_m: Vec<[f64; 3]>,
    pub edges: Vec<TopologyEdge>,
    pub faces: Vec<TopologyFace>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyCatalog {
    pub shells: Vec<TopologyShell>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TopologyElement<'a> {
    Vertex(&'a [f64; 3]),
    Edge(&'a TopologyEdge),
    Face(&'a TopologyFace),
}

impl TopologyCatalog {
    /// Check neutral connectivity, finite vertices, and closed face wires.
    /// This complements (does not replace) native manifold/geometry validation.
    pub fn validate(&self) -> Result<(), KernelError> {
        let invalid = || KernelError::InvalidKernelResult;
        if self.shells.is_empty() {
            return Err(invalid());
        }
        let mut triangle_count = 0usize;
        for shell in &self.shells {
            if shell.vertices_m.is_empty()
                || shell.edges.is_empty()
                || shell.faces.is_empty()
                || shell.vertices_m.iter().flatten().any(|v| !v.is_finite())
                || [shell.vertices_m.len(), shell.edges.len(), shell.faces.len()]
                    .iter()
                    .any(|&n| u32::try_from(n).is_err())
            {
                return Err(invalid());
            }
            if shell.edges.iter().any(|e| {
                e.vertices
                    .iter()
                    .any(|&v| v as usize >= shell.vertices_m.len())
            }) {
                return Err(invalid());
            }
            for edge in &shell.edges {
                if let Some(rim) = edge.circular_rim {
                    if edge.curve != CurveKind::Spline
                        || rim.frame.validate().is_err()
                        || !rim.radius_m.is_finite()
                        || rim.radius_m <= 0.0
                    {
                        return Err(invalid());
                    }
                    for vertex in edge.vertices {
                        if !rim.contains_vertex(shell.vertices_m[vertex as usize]) {
                            return Err(invalid());
                        }
                    }
                }
                if let Some(samples) = &edge.display_samples_m {
                    if samples.len() < 3
                        || samples.len() > 65
                        || samples.iter().flatten().any(|v| !v.is_finite())
                        || samples.first() != shell.vertices_m.get(edge.vertices[0] as usize)
                        || samples.last() != shell.vertices_m.get(edge.vertices[1] as usize)
                    {
                        return Err(invalid());
                    }
                }
            }
            let mut incidence = vec![(0u32, 0u32); shell.edges.len()];
            for face in &shell.faces {
                if let Some(frame) = &face.planar_frame {
                    if face.surface != SurfaceKind::Plane || frame.validate().is_err() {
                        return Err(invalid());
                    }
                }
                if let Some(triangles) = &face.display_triangles_m {
                    triangle_count = triangle_count
                        .checked_add(triangles.len())
                        .ok_or_else(invalid)?;
                    if triangles.is_empty()
                        || triangle_count > MAX_FACE_PICK_TRIANGLES
                        || triangles.iter().flatten().flatten().any(|v| !v.is_finite())
                    {
                        return Err(invalid());
                    }
                }
                if face.wires.is_empty() {
                    return Err(invalid());
                }
                for wire in &face.wires {
                    if wire.is_empty() {
                        return Err(invalid());
                    }
                    let mut first = None;
                    let mut previous = None;
                    for edge_use in wire {
                        let edge = shell
                            .edges
                            .get(edge_use.edge as usize)
                            .ok_or_else(invalid)?;
                        let (start, end) = if edge_use.forward {
                            (edge.vertices[0], edge.vertices[1])
                        } else {
                            (edge.vertices[1], edge.vertices[0])
                        };
                        if previous.is_some_and(|p| p != start) {
                            return Err(invalid());
                        }
                        first.get_or_insert(start);
                        previous = Some(end);
                        let entry = &mut incidence[edge_use.edge as usize];
                        let count = if edge_use.forward == face.forward {
                            &mut entry.0
                        } else {
                            &mut entry.1
                        };
                        *count = count.checked_add(1).ok_or_else(invalid)?;
                    }
                    if first != previous {
                        return Err(invalid());
                    }
                }
            }
            // A closed oriented manifold shell uses each edge once in each direction.
            if incidence.iter().any(|&pair| pair != (1, 1)) {
                return Err(invalid());
            }
        }
        Ok(())
    }

    pub fn resolve(&self, address: TopologyAddress) -> Option<TopologyElement<'_>> {
        let shell = self.shells.get(address.shell as usize)?;
        let index = address.index as usize;
        match address.kind {
            TopologyKind::Vertex => shell.vertices_m.get(index).map(TopologyElement::Vertex),
            TopologyKind::Edge => shell.edges.get(index).map(TopologyElement::Edge),
            TopologyKind::Face => shell.faces.get(index).map(TopologyElement::Face),
        }
    }
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}
fn plane_coordinates(p: [f64; 3], plane: PlaneFrame3) -> [f64; 3] {
    let d = std::array::from_fn(|i| p[i] - plane.origin_m[i]);
    [
        dot3(d, plane.x_axis_unit),
        dot3(d, plane.y_axis_unit),
        dot3(d, plane.normal_unit),
    ]
}
fn near3(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() < 1e-8)
}
/// Verify a single, straight, strictly convex polygon extrusion using the
/// native vertices, edge incidence and oriented planes. No mesh bounds or
/// sampled curves participate. Every side must connect matching cap edges.
pub fn validate_convex_prism_blind_circle_target(
    catalog: &TopologyCatalog,
    request: &ConvexPrismBlindCircleRequest,
) -> Result<(), KernelError> {
    use std::collections::HashSet;
    const EPS: f64 = 1e-8;
    const CLEARANCE: f64 = 1e-5;
    request.validate()?;
    catalog.validate()?;
    let fail = || {
        KernelError::InvalidRequest(
        "blind circle requires a verified strictly convex straight polygon prism without existing cuts".into()
    )
    };
    let [shell] = catalog.shells.as_slice() else {
        return Err(fail());
    };
    let n = shell.vertices_m.len() / 2;
    if !(3..=256).contains(&n)
        || shell.vertices_m.len() != 2 * n
        || shell.edges.len() != 3 * n
        || shell.faces.len() != n + 2
        || shell.edges.iter().any(|e| e.curve != CurveKind::Line)
        || shell
            .faces
            .iter()
            .any(|f| f.wires.len() != 1 || f.planar_frame.is_none())
    {
        return Err(fail());
    }
    let source = request.source_plane;
    let height = request.prism_height_m;
    let vertices = shell
        .vertices_m
        .iter()
        .map(|p| plane_coordinates(*p, source))
        .collect::<Vec<_>>();
    if vertices.iter().flatten().any(|v| !v.is_finite()) {
        return Err(fail());
    }
    let local_normal = |p: PlaneFrame3| {
        [
            dot3(p.normal_unit, source.x_axis_unit),
            dot3(p.normal_unit, source.y_axis_unit),
            dot3(p.normal_unit, source.normal_unit),
        ]
    };
    let mut caps = [None, None];
    for (i, f) in shell.faces.iter().enumerate() {
        let p = f.planar_frame.ok_or_else(fail)?;
        let normal = local_normal(p);
        let origin = plane_coordinates(p.origin_m, source);
        for (slot, (z, expected)) in [(0., [0., 0., -1.]), (height, [0., 0., 1.])]
            .into_iter()
            .enumerate()
        {
            if near3(normal, expected) && (origin[2] - z).abs() < EPS {
                if f.wires[0].len() != n || caps[slot].replace(i).is_some() {
                    return Err(fail());
                }
            }
        }
    }
    let [Some(bottom), Some(top)] = caps else {
        return Err(fail());
    };
    let cycle = |face: &TopologyFace| {
        face.wires[0]
            .iter()
            .map(|e| {
                let edge = &shell.edges[e.edge as usize];
                edge.vertices[usize::from(!e.forward)] as usize
            })
            .collect::<Vec<_>>()
    };
    let mut lower = cycle(&shell.faces[bottom]);
    let upper = cycle(&shell.faces[top]);
    let unique = |ids: &[usize]| ids.iter().copied().collect::<HashSet<_>>().len() == n;
    if !unique(&lower)
        || !unique(&upper)
        || lower
            .iter()
            .any(|i| vertices[*i][2].abs() >= EPS || upper.contains(i))
        || upper
            .iter()
            .any(|i| (vertices[*i][2] - height).abs() >= EPS)
    {
        return Err(fail());
    }
    let xy = |i: usize| [vertices[i][0], vertices[i][1]];
    let mut paired = Vec::with_capacity(n);
    for &i in &lower {
        let a = xy(i);
        let matches = upper
            .iter()
            .copied()
            .filter(|j| {
                let b = xy(*j);
                (a[0] - b[0]).abs() < EPS && (a[1] - b[1]).abs() < EPS
            })
            .collect::<Vec<_>>();
        if matches.len() != 1 || paired.contains(&matches[0]) {
            return Err(fail());
        }
        paired.push(matches[0]);
    }
    // Canonical CCW order independent of native face/wire orientation.
    let area2: f64 = (0..n)
        .map(|i| {
            let a = xy(lower[i]);
            let b = xy(lower[(i + 1) % n]);
            a[0] * b[1] - a[1] * b[0]
        })
        .sum();
    if !area2.is_finite() || area2.abs() < EPS * EPS {
        return Err(fail());
    }
    if area2 < 0. {
        lower.reverse();
        paired.reverse();
    }
    let mut sides = HashSet::new();
    let edge_exists = |a: usize, b: usize| {
        shell
            .edges
            .iter()
            .filter(|e| {
                let [u, v] = e.vertices.map(|x| x as usize);
                (u == a && v == b) || (u == b && v == a)
            })
            .count()
            == 1
    };
    for i in 0..n {
        let j = (i + 1) % n;
        let a = xy(lower[i]);
        let b = xy(lower[j]);
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let length = dx.hypot(dy);
        if !length.is_finite() || length < CLEARANCE {
            return Err(fail());
        }
        let inward = [-dy / length, dx / length];
        let signed_distance = |p: [f64; 2]| inward[0] * (p[0] - a[0]) + inward[1] * (p[1] - a[1]);
        // All other corners must be strictly inside each oriented edge.
        // This rejects concavity, self-crossings, collinearity and duplicates.
        if (0..n).any(|k| {
            let d = signed_distance(xy(lower[k]));
            k != i && k != j && (!d.is_finite() || d <= EPS)
        }) {
            return Err(fail());
        }
        let margin = signed_distance(request.center_m);
        if !margin.is_finite() || margin <= request.radius_m + CLEARANCE {
            return Err(KernelError::InvalidRequest(
                "blind circle must clear all prism sides".into(),
            ));
        }
        if !edge_exists(lower[i], lower[j])
            || !edge_exists(paired[i], paired[j])
            || !edge_exists(lower[i], paired[i])
        {
            return Err(fail());
        }
        let expected = HashSet::from([lower[i], lower[j], paired[i], paired[j]]);
        let mut found = None;
        for (idx, f) in shell.faces.iter().enumerate() {
            if idx == bottom || idx == top || f.wires[0].len() != 4 {
                continue;
            }
            if cycle(f).into_iter().collect::<HashSet<_>>() != expected {
                continue;
            }
            let p = f.planar_frame.ok_or_else(fail)?;
            let o = plane_coordinates(p.origin_m, source);
            let d = signed_distance([o[0], o[1]]);
            if !near3(local_normal(p), [-inward[0], -inward[1], 0.])
                || !d.is_finite()
                || d.abs() >= EPS
            {
                return Err(fail());
            }
            // A face must use the four perimeter edges, not diagonal links.
            if f.wires[0].iter().any(|e| {
                let [u, v] = shell.edges[e.edge as usize].vertices.map(|x| x as usize);
                ![
                    (lower[i], lower[j]),
                    (paired[i], paired[j]),
                    (lower[i], paired[i]),
                    (lower[j], paired[j]),
                ]
                .iter()
                .any(|&(a, b)| (u == a && v == b) || (u == b && v == a))
            }) || found.replace(idx).is_some()
            {
                return Err(fail());
            }
        }
        if !sides.insert(found.ok_or_else(fail)?) {
            return Err(fail());
        }
    }
    Ok(())
}

/// Preflight all cavities before constructing any topology. A common
/// source-plane/height receipt and disjoint XY disks prove separation even
/// when depths differ. Limit request count to bound native tessellation.
pub fn validate_convex_prism_blind_circles_target(
    catalog: &TopologyCatalog,
    requests: &[ConvexPrismBlindCircleRequest],
) -> Result<(), KernelError> {
    let invalid = || {
        KernelError::InvalidRequest(
            "blind holes require 1–16 disjoint circles on the same original cap".into(),
        )
    };
    if requests.is_empty() || requests.len() > 16 {
        return Err(invalid());
    }
    let first = requests[0];
    for (i, request) in requests.iter().enumerate() {
        if request.source_plane != first.source_plane
            || request.prism_height_m != first.prism_height_m
        {
            return Err(invalid());
        }
        validate_convex_prism_blind_circle_target(catalog, request)?;
        for other in &requests[..i] {
            let distance = (request.center_m[0] - other.center_m[0])
                .hypot(request.center_m[1] - other.center_m[1]);
            if !distance.is_finite() || distance <= request.radius_m + other.radius_m + 0.00001 {
                return Err(KernelError::InvalidRequest(
                    "blind circles must clear one another by more than 0.01 mm".into(),
                ));
            }
        }
    }
    Ok(())
}

/// Analytic profile proof for perforated convex prisms. This does not
/// certify the native target; the backend must independently compare it
/// to a freshly constructed native solid from the exact profile and plane.
/// Return only disjoint strictly interior disks; no sampled edge fitting.
pub fn validate_perforated_prism_profile(
    profile: &crate::ExtrudeRequest,
    requests: &[ConvexPrismBlindCircleRequest],
) -> Result<(), KernelError> {
    use crate::ProfileSegment2d;
    let fail = || {
        KernelError::InvalidRequest("requires a straight strictly convex polygon with 1–16 circular through-holes and disjoint blind circles".into())
    };
    profile.validate()?;
    if profile.direction_unit != [0., 0., 1.]
        || !(1..=16).contains(&profile.hole_boundaries.len())
        || !(3..=256).contains(&profile.outer_boundary.segments.len())
        || requests.len() > 16
    {
        return Err(fail());
    }
    let vertices = profile
        .outer_boundary
        .segments
        .iter()
        .map(|seg| match seg {
            ProfileSegment2d::Line { start_m, end_m } => Ok((*start_m, *end_m)),
            _ => Err(fail()),
        })
        .collect::<Result<Vec<_>, _>>()?;
    let n = vertices.len();
    // Profile validation may accept tolerance-closed joints. This
    // constructive special case demands essentially exact endpoints.
    for i in 0..n {
        let a = vertices[i].1;
        let b = vertices[(i + 1) % n].0;
        if (a[0] - b[0]).hypot(a[1] - b[1]) >= 1e-8 {
            return Err(fail());
        }
    }
    let mut points = vertices.iter().map(|(a, _)| *a).collect::<Vec<_>>();
    let area: f64 = (0..n)
        .map(|i| {
            let a = points[i];
            let b = points[(i + 1) % n];
            a[0] * b[1] - a[1] * b[0]
        })
        .sum();
    if !area.is_finite() || area.abs() < 1e-16 {
        return Err(fail());
    }
    if area < 0. {
        points.reverse();
    }
    let mut disks = Vec::new();
    for hole in &profile.hole_boundaries {
        let [
            ProfileSegment2d::CircularArc {
                center_m,
                radius_m,
                sweep_angle_rad,
                ..
            },
        ] = hole.segments.as_slice()
        else {
            return Err(fail());
        };
        if (sweep_angle_rad.abs() - std::f64::consts::TAU).abs() > 1e-9 || *radius_m < 0.0001 {
            return Err(fail());
        }
        disks.push((*center_m, *radius_m));
    }
    for r in requests {
        r.validate()?;
        if r.prism_height_m != profile.distance_m
            || requests
                .first()
                .is_some_and(|first| first.source_plane != r.source_plane)
        {
            return Err(fail());
        }
        disks.push((r.center_m, r.radius_m));
    }
    for i in 0..n {
        let a = points[i];
        let j = (i + 1) % n;
        let b = points[j];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = dx.hypot(dy);
        if !len.is_finite() || len < 1e-5 {
            return Err(fail());
        }
        let distance = |p: [f64; 2]| (-dy / len) * (p[0] - a[0]) + (dx / len) * (p[1] - a[1]);
        if (0..n).any(|k| {
            let d = distance(points[k]);
            k != i && k != j && (!d.is_finite() || d <= 1e-8)
        }) {
            return Err(fail());
        }
        for &(c, r) in &disks {
            let d = distance(c);
            if !d.is_finite() || d <= r + 1e-5 {
                return Err(KernelError::InvalidRequest(
                    "all through and blind circles must clear the actual polygon sides".into(),
                ));
            }
        }
    }
    for (i, (c, r)) in disks.iter().enumerate() {
        for (other, r2) in &disks[..i] {
            let d = (c[0] - other[0]).hypot(c[1] - other[1]);
            if !d.is_finite() || d <= r + r2 + 1e-5 {
                return Err(KernelError::InvalidRequest(
                    "through and blind circles must not overlap or touch".into(),
                ));
            }
        }
    }
    Ok(())
}

/// Shared analytic preflight for the direct tool and geometry backend.
/// The target is deliberately restricted to six planar rectangular sides,
/// eight distinct corners and twelve straight edges in the source basis.
pub fn validate_rectangular_prism_blind_circle_target(
    catalog: &TopologyCatalog,
    request: &RectangularPrismBlindCircleRequest,
) -> Result<(), KernelError> {
    request.validate()?;
    catalog.validate()?;
    let fail = || {
        KernelError::InvalidRequest("blind circle supports only a verified straight rectangular prism without existing cuts".into())
    };
    let [shell] = catalog.shells.as_slice() else {
        return Err(fail());
    };
    if shell.vertices_m.len() != 8
        || shell.edges.len() != 12
        || shell.faces.len() != 6
        || shell.edges.iter().any(|e| e.curve != CurveKind::Line)
    {
        return Err(fail());
    }
    let source = request.source_plane;
    let vertices = shell
        .vertices_m
        .iter()
        .map(|p| plane_coordinates(*p, source))
        .collect::<Vec<_>>();
    let lo = [
        vertices.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min),
        vertices.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min),
        0.,
    ];
    let hi = [
        vertices
            .iter()
            .map(|p| p[0])
            .fold(f64::NEG_INFINITY, f64::max),
        vertices
            .iter()
            .map(|p| p[1])
            .fold(f64::NEG_INFINITY, f64::max),
        request.prism_height_m,
    ];
    if (0..3).any(|i| hi[i] - lo[i] < 1e-5) {
        return Err(fail());
    }
    let mut corners = std::collections::HashSet::new();
    let bits = vertices
        .iter()
        .map(|p| {
            let mut b = 0u8;
            for i in 0..3 {
                if (p[i] - hi[i]).abs() < 1e-8 {
                    b |= 1 << i;
                } else if (p[i] - lo[i]).abs() >= 1e-8 {
                    return Err(fail());
                }
            }
            if !corners.insert(b) {
                return Err(fail());
            }
            Ok(b)
        })
        .collect::<Result<Vec<_>, KernelError>>()?;
    if shell
        .edges
        .iter()
        .any(|e| (bits[e.vertices[0] as usize] ^ bits[e.vertices[1] as usize]).count_ones() != 1)
    {
        return Err(fail());
    }
    let mut sides = std::collections::HashSet::new();
    for f in &shell.faces {
        if f.wires.len() != 1 || f.wires[0].len() != 4 {
            return Err(fail());
        }
        let p = f.planar_frame.ok_or_else(fail)?;
        let local_n = [
            dot3(p.normal_unit, source.x_axis_unit),
            dot3(p.normal_unit, source.y_axis_unit),
            dot3(p.normal_unit, source.normal_unit),
        ];
        let o = plane_coordinates(p.origin_m, source);
        let mut found = false;
        for i in 0..3 {
            for high in [false, true] {
                let mut n = [0.; 3];
                n[i] = if high { 1. } else { -1. };
                let bound = if high { hi[i] } else { lo[i] };
                if near3(local_n, n) && (o[i] - bound).abs() < 1e-8 {
                    if !sides.insert((i, high)) {
                        return Err(fail());
                    }
                    // Every edge vertex on this face belongs to the same nominal side.
                    for e in &f.wires[0] {
                        for v in shell.edges[e.edge as usize].vertices {
                            if (vertices[v as usize][i] - bound).abs() >= 1e-8 {
                                return Err(fail());
                            }
                        }
                    }
                    found = true;
                }
            }
        }
        if !found {
            return Err(fail());
        }
    }
    // A strictly interior analytic circle cannot meet an outer side or floor.
    for i in 0..2 {
        if request.center_m[i] - request.radius_m <= lo[i] + 1e-5
            || request.center_m[i] + request.radius_m >= hi[i] - 1e-5
        {
            return Err(KernelError::InvalidRequest(
                "blind circle must clear all prism sides".into(),
            ));
        }
    }
    Ok(())
}
