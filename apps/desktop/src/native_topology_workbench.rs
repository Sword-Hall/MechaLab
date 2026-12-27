//! Read-only native-result inspection. Worker loads a staged/verified sidecar,
//! builds a neutral catalog, and drops native topology before returning.

use eframe::egui;
use mecha_application::{
    DocumentSession, TruckKernel,
    geometry::topology::{
        CurveKind, TopologyAddress, TopologyCatalog, TopologyElement, TopologyKind,
    },
    native_topology::{BlindCircleEditRow, FaceMateOptions, FaceMatePreview, NativeTopologyReview},
};
use mecha_domain::{ExtrudeFeatureState, ProjectDocument};
use mecha_project::AssetObject;
use std::{
    path::Path,
    sync::{
        Arc,
        mpsc::{self, Receiver, TryRecvError},
    },
    time::Duration,
};
use uuid::Uuid;

const MAX_BREP_BYTES: u64 = 32 * 1024 * 1024;
const MAX_OVERLAY_SEGMENTS: usize = 8192;
pub(crate) const HIGHLIGHT_COLOR: egui::Color32 = egui::Color32::from_rgb(228, 116, 255);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Key {
    session: Uuid,
    revision: u64,
    feature: Uuid,
    asset: Uuid,
}

struct Pending {
    key: Key,
    receiver: Receiver<Result<NativeTopologyReview, String>>,
}

struct Ready {
    key: Key,
    review: NativeTopologyReview,
}

#[derive(Clone, Debug)]
pub(crate) struct TopologyOverlay {
    pub component_id: Uuid,
    pub asset_id: Uuid,
    pub points: Vec<[f64; 3]>,
    pub lines: Vec<[[f64; 3]; 2]>,
    pub label: String,
}

const MAX_PICK_PRIMITIVES: usize = 32_768;
const PICK_RADIUS_PX: f32 = 8.0;
const AMBIGUITY_MARGIN_PX: f32 = 1.0;
pub(crate) const PICK_HOVER_COLOR: egui::Color32 = egui::Color32::from_rgb(117, 245, 244);

#[derive(Clone, Copy, Debug)]
struct PickPrimitive {
    address: TopologyAddress,
    endpoints: [[f64; 3]; 2],
}

#[derive(Clone, Debug)]
struct PickGeometry {
    primitives: Arc<[PickPrimitive]>,
    triangles: Arc<[PickTriangle]>,
    omitted: usize,
}
#[derive(Clone, Copy, Debug)]
struct PickTriangle {
    address: TopologyAddress,
    points_m: [[f64; 3]; 3],
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum PickOutcome {
    Hit(TopologyAddress),
    Ambiguous,
    Miss,
}

#[derive(Clone, Debug)]
pub(crate) struct PickScene {
    key: Key,
    pub component_id: Uuid,
    pub asset_id: Uuid,
    pub kind: TopologyKind,
    geometry: PickGeometry,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct PickEvent {
    key: Key,
    component_id: Uuid,
    kind: TopologyKind,
    outcome: PickOutcome,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct PickResult {
    pub outcome: PickOutcome,
    pub nearest: Option<egui::Pos2>,
}

impl PickScene {
    /// Screen-space X-ray selection. Repeated samples of one native edge are
    /// ONE candidate; different addresses within the ambiguity margin are
    /// intentionally not resolved by arbitrary index or mesh triangle order.
    pub fn pick(
        &self,
        pointer: egui::Pos2,
        project: impl Fn([f64; 3]) -> Option<(egui::Pos2, f64)>,
    ) -> PickResult {
        if self.kind == TopologyKind::Face {
            pick_face_triangles(&self.geometry.triangles, pointer, project)
        } else {
            pick_primitives(&self.geometry.primitives, pointer, |p| {
                project(p).map(|(screen, _)| screen)
            })
        }
    }
    pub fn event(&self, result: PickResult) -> PickEvent {
        PickEvent {
            key: self.key,
            component_id: self.component_id,
            kind: self.kind,
            outcome: result.outcome,
        }
    }
    pub fn omitted(&self) -> usize {
        self.geometry.omitted
    }
}

fn pick_primitives(
    primitives: &[PickPrimitive],
    pointer: egui::Pos2,
    project: impl Fn([f64; 3]) -> Option<egui::Pos2>,
) -> PickResult {
    let mut hits = std::collections::HashMap::<TopologyAddress, (f32, egui::Pos2)>::new();
    for primitive in primitives {
        let (Some(a), Some(b)) = (
            project(primitive.endpoints[0]),
            project(primitive.endpoints[1]),
        ) else {
            continue;
        };
        let ab = b - a;
        let denominator = ab.length_sq();
        let t = if denominator > 0.0 {
            ((pointer - a).dot(ab) / denominator).clamp(0., 1.)
        } else {
            0.
        };
        let nearest = a + ab * t;
        let distance = pointer.distance(nearest);
        if !distance.is_finite() || distance > PICK_RADIUS_PX {
            continue;
        }
        let prior = hits.entry(primitive.address).or_insert((distance, nearest));
        if distance < prior.0 {
            *prior = (distance, nearest);
        }
    }
    let Some((&address, &(distance, nearest))) = hits.iter().min_by(|a, b| a.1.0.total_cmp(&b.1.0))
    else {
        return PickResult {
            outcome: PickOutcome::Miss,
            nearest: None,
        };
    };
    if hits
        .iter()
        .any(|(&other, (d, _))| other != address && *d - distance <= AMBIGUITY_MARGIN_PX)
    {
        return PickResult {
            outcome: PickOutcome::Ambiguous,
            nearest: None,
        };
    }
    PickResult {
        outcome: PickOutcome::Hit(address),
        nearest: Some(nearest),
    }
}

/// Orthographic face picking against individually trimmed native face
/// triangles. Greater camera-space depth is closest to the eye.
/// Compare distinct face addresses, not triangles on one face.
fn pick_face_triangles(
    triangles: &[PickTriangle],
    pointer: egui::Pos2,
    project: impl Fn([f64; 3]) -> Option<(egui::Pos2, f64)>,
) -> PickResult {
    let mut hits = std::collections::HashMap::<TopologyAddress, f64>::new();
    for triangle in triangles {
        let [Some((a, da)), Some((b, db)), Some((c, dc))] = triangle.points_m.map(&project) else {
            continue;
        };
        let sub = |a: egui::Pos2, b: egui::Pos2| {
            [
                f64::from(a.x) - f64::from(b.x),
                f64::from(a.y) - f64::from(b.y),
            ]
        };
        let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
        let ab = sub(b, a);
        let ac = sub(c, a);
        let ap = sub(pointer, a);
        let den = cross(ab, ac);
        if !den.is_finite() || den.abs() <= 1e-6 {
            continue;
        }
        let u = cross(ap, ac) / den;
        let v = cross(ab, ap) / den;
        let w = 1. - u - v;
        // No pixel-radius dilation: holes and trimmed boundaries remain
        // holes. The small barycentric tolerance is numerical only.
        if [u, v, w].iter().any(|x| !x.is_finite() || *x < -1e-7) {
            continue;
        }
        let depth = w * da + u * db + v * dc;
        if !depth.is_finite() {
            continue;
        }
        let best = hits.entry(triangle.address).or_insert(depth);
        *best = best.max(depth);
    }
    let Some((&address, &depth)) = hits.iter().max_by(|a, b| a.1.total_cmp(b.1)) else {
        return PickResult {
            outcome: PickOutcome::Miss,
            nearest: None,
        };
    };
    if hits
        .iter()
        .any(|(&other, &d)| other != address && depth - d <= 1e-8)
    {
        return PickResult {
            outcome: PickOutcome::Ambiguous,
            nearest: None,
        };
    }
    PickResult {
        outcome: PickOutcome::Hit(address),
        nearest: Some(pointer),
    }
}

fn build_pick_geometry(
    catalog: &TopologyCatalog,
    kind: TopologyKind,
) -> Result<PickGeometry, String> {
    let mut primitives = Vec::new();
    let mut triangles = Vec::new();
    let mut omitted = 0;
    for (shell_index, shell) in catalog.shells.iter().enumerate() {
        let shell_index = u32::try_from(shell_index).map_err(|_| "Shell index overflow.")?;
        match kind {
            TopologyKind::Vertex => {
                if shell.vertices_m.len() > MAX_PICK_PRIMITIVES.saturating_sub(primitives.len()) {
                    return Err("Vertex picking budget exceeded. Use catalog selection.".into());
                }
                for (index, &point) in shell.vertices_m.iter().enumerate() {
                    primitives.push(PickPrimitive {
                        address: topo_address(shell_index, kind, index)?,
                        endpoints: [point, point],
                    });
                }
            }
            TopologyKind::Edge => {
                for (index, edge) in shell.edges.iter().enumerate() {
                    let address = topo_address(shell_index, kind, index)?;
                    if edge.curve == CurveKind::Line {
                        if primitives.len() >= MAX_PICK_PRIMITIVES {
                            return Err(
                                "Edge picking budget exceeded. Use catalog selection.".into()
                            );
                        }
                        primitives.push(PickPrimitive {
                            address,
                            endpoints: [
                                *shell
                                    .vertices_m
                                    .get(edge.vertices[0] as usize)
                                    .ok_or("Invalid edge vertex.")?,
                                *shell
                                    .vertices_m
                                    .get(edge.vertices[1] as usize)
                                    .ok_or("Invalid edge vertex.")?,
                            ],
                        });
                    } else if let Some(samples) = &edge.display_samples_m {
                        if samples.len().saturating_sub(1)
                            > MAX_PICK_PRIMITIVES.saturating_sub(primitives.len())
                        {
                            return Err(
                                "Edge picking budget exceeded. Use catalog selection.".into()
                            );
                        }
                        primitives.extend(samples.windows(2).map(|p| PickPrimitive {
                            address,
                            endpoints: [p[0], p[1]],
                        }));
                    } else {
                        omitted += 1;
                    }
                }
            }
            TopologyKind::Face => {
                for (index, face) in shell.faces.iter().enumerate() {
                    let address = topo_address(shell_index, kind, index)?;
                    // If a front face is missing, selecting a rear face would
                    // be misleading: withhold picking for the entire solid.
                    let mesh = face
                        .display_triangles_m
                        .as_ref()
                        .ok_or("Incomplete native face tessellation. Use catalog selection.")?;
                    if mesh.len() > MAX_PICK_PRIMITIVES.saturating_sub(triangles.len()) {
                        return Err("Face picking budget exceeded. Use catalog selection.".into());
                    }
                    triangles.extend(
                        mesh.iter()
                            .map(|&points_m| PickTriangle { address, points_m }),
                    );
                }
            }
        }
    }
    if primitives.is_empty() && triangles.is_empty() {
        return Err("No supported native pick primitives. Use catalog selection.".into());
    }
    Ok(PickGeometry {
        primitives: Arc::from(primitives),
        triangles: Arc::from(triangles),
        omitted,
    })
}

fn topo_address(shell: u32, kind: TopologyKind, index: usize) -> Result<TopologyAddress, String> {
    Ok(TopologyAddress {
        shell,
        kind,
        index: u32::try_from(index).map_err(|_| "Topology index overflow.")?,
    })
}

pub(crate) enum NativeTopologyAction {
    MateDatum(FaceMatePreview),
    Sketch {
        revision: u64,
        frame: mecha_domain::ReferenceFrame,
        sketch: mecha_domain::Sketch,
    },
    BlindHole {
        revision: u64,
        frame: mecha_domain::ReferenceFrame,
        sketch: mecha_domain::Sketch,
        feature: mecha_domain::ExtrudeFeature,
    },
    EditBlindGroup {
        revision: u64,
        sketch: mecha_domain::Sketch,
        feature: mecha_domain::ExtrudeFeature,
    },
    ThroughHole {
        revision: u64,
        sketch: mecha_domain::Sketch,
        feature: mecha_domain::ExtrudeFeature,
    },
}

#[derive(Default)]
pub(crate) struct NativeTopologyWorkbench {
    open: bool,
    pending: Option<Pending>,
    ready: Option<Ready>,
    error: Option<String>,
    address: Option<TopologyAddress>,
    occurrence: Option<Uuid>,
    pick_enabled: bool,
    pick_cache: Option<(Key, TopologyKind, PickGeometry)>,
    pick_notice: Option<String>,
    datum_inward: bool,
    datum_offset_mm: f64,
    mate_offset_mm: [f64; 3],
    mate_inward: bool,
    mate_twist_deg: f64,
    rim_axial_mm: f64,
    rim_reverse: bool,
    rim_twist_deg: f64,
    mate_direction_key: Option<(TopologyAddress, Option<Uuid>)>,
    mate_direction: Option<TopologyAddress>,
    mate_direction_reverse: bool,
    hole_center_mm: [f64; 2],
    hole_diameter_mm: f64,
    blind_depth_mm: f64,
    extra_blind_holes_mm: Vec<([f64; 2], f64, f64)>,
    blind_group_draft: Option<Vec<BlindCircleEditRow>>,
}

fn draw_mate_edge_selector(
    ui:&mut egui::Ui, review:&NativeTopologyReview, doc:&ProjectDocument,
    datum:TopologyAddress, selected:&mut Option<TopologyAddress>, reverse:&mut bool,
) {
    let Ok(candidates)=review.reference(doc,datum).and_then(|r|review.mate_edge_directions(doc,&r)) else {
        *selected=None;return;
    };
    if selected.is_some_and(|id|!candidates.iter().any(|c|c.address==id)){*selected=None;}
    if candidates.is_empty(){ui.weak("No eligible straight edges for the in-plane direction.");return;}
    let label=|c:&mecha_application::native_topology::MateEdgeDirection| {
        let a=c.start_m.map(|v|v*1000.);let b=c.end_m.map(|v|v*1000.);
        format!("E{} · {:.2} mm · [{:.2},{:.2},{:.2}] → [{:.2},{:.2},{:.2}]",c.address.index,c.length_m*1000.,a[0],a[1],a[2],b[0],b[1],b[2])
    };
    egui::ComboBox::from_label("In-plane +X direction").selected_text(
        candidates.iter().find(|c|Some(c.address)==*selected).map(&label).unwrap_or_else(||"Native basis (manual twist)".into())
    ).show_ui(ui,|ui|{
        ui.selectable_value(selected,None,"Native basis (manual twist)");
        for c in &candidates {ui.selectable_value(selected,Some(c.address),label(c));}
    });
    if selected.is_some(){
        ui.checkbox(reverse,"Reverse selected edge direction");
        ui.weak("Edge determines +X before optional twist. Anchor and offsets stay in the original datum basis.");
    }
}

impl Key {
    fn for_feature(session: &DocumentSession, feature: Uuid) -> Option<Self> {
        let result = session
            .document()
            .extrude_features
            .iter()
            .find(|f| f.id == feature && f.state == ExtrudeFeatureState::UpToDate)?;
        Some(Self {
            session: session.session_id(),
            revision: session.revision(),
            feature,
            asset: result.result_geometry_asset_id?,
        })
    }
    fn current(self, session: &DocumentSession) -> bool {
        Self::for_feature(session, self.feature) == Some(self)
    }
}

fn occurrences(
    doc: &ProjectDocument,
    asset: Uuid,
) -> impl Iterator<Item = &mecha_domain::Component> {
    // Upstream result is deliberately hidden by the normal feature viewport.
    let visible = !doc
        .generated_geometry_provenance
        .iter()
        .any(|p| p.upstream_geometry_asset_id == Some(asset));
    doc.components
        .iter()
        .filter(move |c| visible && c.geometry_asset_id == Some(asset))
}

impl NativeTopologyWorkbench {
    pub fn is_busy(&self) -> bool {
        self.pending.is_some()
    }

    pub fn request(
        &mut self,
        session: &DocumentSession,
        feature: Uuid,
        staged: &[Arc<AssetObject>],
        path: Option<&Path>,
        selected_component: Option<Uuid>,
    ) -> Result<(), String> {
        if self.pending.is_some() {
            return Err("Native topology inspection still running.".into());
        }
        let key = Key::for_feature(session, feature)
            .ok_or("Recompute this feature before inspecting topology.")?;
        let asset = session
            .document()
            .generated_geometry_assets
            .iter()
            .find(|a| a.id == key.asset)
            .ok_or("Generated asset missing.")?;
        let digest = asset
            .brep_sha256
            .as_deref()
            .ok_or("Native B-rep not available.")?;
        let length = asset
            .brep_byte_length
            .ok_or("Native B-rep length missing.")?;
        if length > MAX_BREP_BYTES {
            return Err("Native result exceeds the 32 MiB inspection budget.".into());
        }
        let staged = staged.iter().find(|o| o.sha256 == digest).cloned();
        let path = path.map(Path::to_owned);
        if staged.is_none() && path.is_none() {
            return Err("Save or recompute the native feature first.".into());
        }
        // Use the immutable input document; the returned result is accepted
        // only if the *same* session/revision/current result still exists.
        let doc = session.document().clone();
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("native-topology-review".into())
            .spawn(move || {
                let result = (|| -> Result<NativeTopologyReview, String> {
                    let object = match staged {
                        Some(obj) => obj,
                        None => {
                            let (_, obj) = mecha_project::load_project_generated_geometry_brep(
                                path.as_deref().ok_or("Project path missing.")?,
                                key.asset,
                            )
                            .map_err(|e| e.to_string())?;
                            Arc::new(obj)
                        }
                    };
                    if object.bytes.len() as u64 > MAX_BREP_BYTES {
                        return Err("Native B-rep exceeds inspection budget.".into());
                    }
                    NativeTopologyReview::inspect(&doc, key.feature, &object, &TruckKernel::new())
                        .map_err(|e| e.to_string())
                })();
                let _ = tx.send(result);
            })
            .map_err(|e| e.to_string())?;
        self.open = true;
        self.pending = Some(Pending { key, receiver: rx });
        self.ready = None;
        self.error = None;
        self.address = None;
        self.pick_enabled = false;
        self.pick_cache = None;
        self.pick_notice = None;
        self.datum_inward = false;
        self.datum_offset_mm = 0.0;
        self.mate_offset_mm = [0.; 3];
        self.mate_inward = false;
        self.mate_twist_deg = 0.;
        self.rim_axial_mm=0.;
        self.rim_reverse=false;
        self.rim_twist_deg=0.;
        self.mate_direction_key=None;
        self.mate_direction=None;
        self.mate_direction_reverse=false;
        self.hole_center_mm = [10.0, 10.0];
        self.hole_diameter_mm = 4.0;
        self.blind_depth_mm = 2.0;
        self.extra_blind_holes_mm.clear();
        self.blind_group_draft = None;
        let mut candidates = occurrences(session.document(), key.asset);
        self.occurrence = selected_component
            .filter(|id| occurrences(session.document(), key.asset).any(|c| c.id == *id))
            .or_else(|| {
                let first = candidates.next()?.id;
                candidates.next().is_none().then_some(first)
            });
        Ok(())
    }

    pub fn poll(&mut self, session: &DocumentSession, ctx: &egui::Context) {
        if self.ready.as_ref().is_some_and(|r| !r.key.current(session)) {
            self.ready = None;
            self.address = None;
            self.pick_enabled = false;
            self.pick_cache = None;
            self.pick_notice = None;
            self.error = Some("Document changed. Inspect the current feature result again.".into());
        }
        if let Some(pending) = self.pending.as_ref() {
            match pending.receiver.try_recv() {
                Ok(result) => {
                    let key = pending.key;
                    self.pending = None;
                    if !key.current(session) {
                        self.error = Some("Discarded an outdated topology result.".into());
                        return;
                    }
                    match result {
                        Ok(review) => {
                            self.address = Some(TopologyAddress {
                                shell: 0,
                                kind: TopologyKind::Face,
                                index: 0,
                            });
                            self.ready = Some(Ready { key, review });
                        }
                        Err(error) => self.error = Some(error),
                    }
                }
                Err(TryRecvError::Empty) => ctx.request_repaint_after(Duration::from_millis(50)),
                Err(TryRecvError::Disconnected) => {
                    self.pending = None;
                    self.error = Some("Native topology worker stopped.".into());
                }
            }
        }
    }

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &DocumentSession,
        locked: bool,
    ) -> Option<NativeTopologyAction> {
        self.poll(session, ctx);
        if !self.open {
            return None;
        }
        let mut draft = None;
        let mut open = self.open;
        egui::Window::new("Native topology").open(&mut open).default_width(400.).vscroll(true).show(ctx, |ui| {
            ui.weak("Inspect the native result. Purple highlights are X-ray outlines, sampled for curved edges; not measurements or depth-occluded picking.");
            if self.pending.is_some() { ui.spinner(); ui.label("Inspecting native B-rep…"); }
            if let Some(error) = &self.error { ui.colored_label(egui::Color32::YELLOW, error); }
            let Some(ready) = &self.ready else { return; };
            let doc = session.document();
            let name = doc.extrude_features.iter().find(|f| f.id == ready.key.feature).map(|f| f.name.as_str()).unwrap_or("Feature");
            ui.strong(name);
            if cfg!(feature="truck-boolean") && doc.extrude_features.iter().any(|f| f.operation == (mecha_domain::ExtrudeOperation::Pocket{target_feature_id:ready.key.feature})) {
                ui.separator();
                ui.strong("Edit existing blind Pocket");
                ui.weak("Use the original solid; the displayed cut stays unchanged until a valid rebuild. Coordinates are in the existing Pocket sketch.");
                if ui.add_enabled(!locked,egui::Button::new("Load existing hole group")).clicked(){
                    match ready.review.existing_blind_group_rows(doc) {
                        Ok(rows)=>{self.blind_group_draft=Some(rows);self.error=None;},
                        Err(e)=>{self.blind_group_draft=None;self.error=Some(e.to_string());}
                    }
                }
                if let Some(rows)=&mut self.blind_group_draft {
                    let mut remove=None;
                    for (i,row) in rows.iter_mut().enumerate() {
                        ui.horizontal_wrapped(|ui|{
                            ui.label(if row.entity_id.is_some(){format!("Hole {}",i+1)}else{format!("New hole {}",i+1)});
                            for (axis,label) in [(0,"X "),(1,"Y ")]{
                                let mut mm=row.center_m[axis]*1000.;
                                if ui.add_enabled(!locked,egui::DragValue::new(&mut mm).prefix(label).suffix(" mm")).changed(){row.center_m[axis]=mm*0.001;}
                            }
                            let mut diameter=row.diameter_m*1000.;
                            if ui.add_enabled(!locked,egui::DragValue::new(&mut diameter).prefix("Ø ").suffix(" mm").range(0.2..=2000.)).changed(){row.diameter_m=diameter*0.001;}
                            let mut depth=row.depth_m*1000.;
                            if ui.add_enabled(!locked,egui::DragValue::new(&mut depth).prefix("Depth ").suffix(" mm").range(0.01..=1000.)).changed(){row.depth_m=depth*0.001;}
                            if ui.add_enabled(!locked,egui::Button::new("Remove")).clicked(){remove=Some(i);}
                        });
                    }
                    if let Some(i)=remove{rows.remove(i);}
                    if ui.add_enabled(!locked && rows.len()<16,egui::Button::new("Add hole")).clicked(){
                        let row=rows.last().cloned().unwrap_or(BlindCircleEditRow{entity_id:None,center_m:[0.01,0.01],diameter_m:0.004,depth_m:0.002});
                        rows.push(BlindCircleEditRow{entity_id:None,center_m:[row.center_m[0]+row.diameter_m+0.001,row.center_m[1]],..row});
                    }
                    if ui.add_enabled(!locked && !rows.is_empty(),egui::Button::new("Apply hole group and rebuild")).clicked(){
                        match ready.review.edit_existing_blind_group(doc,rows) {
                            Ok((sketch,feature))=>draft=Some(NativeTopologyAction::EditBlindGroup{revision:ready.key.revision,sketch,feature}),
                            Err(e)=>self.error=Some(e.to_string())
                        }
                    }
                }
                ui.separator();
            }
            let catalog = ready.review.catalog();
            let mut address = self.address.unwrap_or(TopologyAddress { shell: 0, kind: TopologyKind::Face, index: 0 });
            ui.horizontal_wrapped(|ui| {
                ui.label(format!("{} shells", catalog.shells.len()));
                let old_shell = address.shell;
                ui.add(egui::DragValue::new(&mut address.shell).prefix("Shell ").range(0..=catalog.shells.len().saturating_sub(1) as u32));
                if address.shell != old_shell { address.index = 0; }
            });
            let Some(shell) = catalog.shells.get(address.shell as usize) else { return; };
            ui.label(format!("{} faces · {} edges · {} vertices", shell.faces.len(), shell.edges.len(), shell.vertices_m.len()));
            let old_kind = address.kind;
            ui.horizontal(|ui| {
                ui.selectable_value(&mut address.kind, TopologyKind::Face, "Face");
                ui.selectable_value(&mut address.kind, TopologyKind::Edge, "Edge");
                ui.selectable_value(&mut address.kind, TopologyKind::Vertex, "Vertex");
            });
            if old_kind != address.kind { address.index = 0; }
            ui.add_enabled_ui(self.occurrence.is_some(), |ui| {
                ui.checkbox(&mut self.pick_enabled, if address.kind==TopologyKind::Face {"Pick front face of selected occurrence"} else {"Pick in viewport (X-ray)"});
            });
            if self.pick_enabled {
                if address.kind==TopologyKind::Face {
                    ui.weak("Click inside a trimmed native face. Nearest face of this occurrence wins; other components are not occlusion-tested. Equal-depth faces are refused.");
                } else {
                    ui.weak("Click near a native edge or vertex. Overlapping candidates are refused; rotate or zoom to separate them. Curved edge picking uses display samples.");
                }
            }
            if let Some(notice) = &self.pick_notice { ui.weak(notice); }

            let count = match address.kind { TopologyKind::Face => shell.faces.len(), TopologyKind::Edge => shell.edges.len(), TopologyKind::Vertex => shell.vertices_m.len() };
            address.index = address.index.min(count.saturating_sub(1) as u32);
            ui.horizontal(|ui| {
                if ui.add_enabled(address.index > 0, egui::Button::new("Previous")).clicked() { address.index -= 1; }
                ui.add(egui::DragValue::new(&mut address.index).prefix("Index ").range(0..=count.saturating_sub(1) as u32));
                if ui.add_enabled((address.index as usize)+1 < count, egui::Button::new("Next")).clicked() { address.index += 1; }
            });
            self.address = Some(address);
            if let Ok(reference) = ready.review.reference(doc, address) {
                if let Ok(element) = ready.review.resolve(doc, &reference) {
                    match element {
                        TopologyElement::Vertex(v) => { ui.label(format!("Native XYZ: {:.3}, {:.3}, {:.3} mm", v[0]*1000.,v[1]*1000.,v[2]*1000.)); },
                        TopologyElement::Edge(e) => { ui.label(format!("{:?} · vertices {} / {}", e.curve, e.vertices[0], e.vertices[1])); },
                        TopologyElement::Face(f) => { ui.label(format!("{:?} · {} boundary wires · {} edge uses", f.surface, f.wires.len(), f.wires.iter().map(Vec::len).sum::<usize>())); },
                    }
                }
                if ui.button("Copy verified topology reference").clicked() {
                    if let Ok(json) = serde_json::to_string_pretty(&reference) { ctx.copy_text(json); }
                }
            }
            let candidates: Vec<_> = occurrences(doc, ready.key.asset).collect();
            if candidates.is_empty() {
                self.occurrence = None;
                ui.weak("No visible occurrence (possibly an upstream feature). Catalog only.");
            } else {
                egui::ComboBox::from_label("Highlight occurrence").selected_text(candidates.iter().find(|c| Some(c.id) == self.occurrence).map(|c| c.name.as_str()).unwrap_or("Choose occurrence")).show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.occurrence, None, "No highlight");
                    for c in candidates { ui.selectable_value(&mut self.occurrence, Some(c.id), c.name.as_str()); }
                });
            }
            let direction_key=(address,self.occurrence);
            if self.mate_direction_key!=Some(direction_key){
                self.mate_direction_key=Some(direction_key);
                self.mate_direction=None;
                self.mate_direction_reverse=false;
            }
            if address.kind == TopologyKind::Edge {
                ui.separator();
                ui.strong("Circular rim axis datum");
                if let Some(TopologyElement::Edge(edge))=ready.review.catalog().resolve(address) {
                    if let Some(rim)=edge.circular_rim {
                        let p=rim.frame.origin_m.map(|v|v*1000.);
                        ui.label(format!("Certified rim radius {:.3} mm · local center [{:.3}, {:.3}, {:.3}] mm",rim.radius_m*1000.,p[0],p[1],p[2]));
                        ui.weak("Fixed axis at this picked rim station. Not a cylinder or physical-fit check. Offset along canonical axis before reversal.");
                        ui.add(egui::DragValue::new(&mut self.rim_axial_mm).prefix("Axial anchor ").suffix(" mm").range(-1000.0..=1000.0).speed(0.1));
                        ui.checkbox(&mut self.rim_reverse,"Reverse +Z");
                        draw_mate_edge_selector(ui,&ready.review,doc,address,&mut self.mate_direction,&mut self.mate_direction_reverse);
                        ui.add(egui::DragValue::new(&mut self.rim_twist_deg).prefix("Additional twist ").suffix("°").range(-360.0..=360.0));
                        if let Some(occurrence)=self.occurrence {
                            match ready.review.reference(doc,address).and_then(|r|{
                                if let Some(edge)=self.mate_direction{
                                    let direction=ready.review.reference(doc,edge)?;
                                    ready.review.preview_edge_oriented_mate(session,&r,&direction,occurrence,FaceMateOptions{offset_m:[0.,0.,self.rim_axial_mm*0.001],inward:self.rim_reverse,twist_rad:self.rim_twist_deg.to_radians()},self.mate_direction_reverse)
                                }else{ready.review.preview_rim_mate(session,&r,occurrence,self.rim_axial_mm*0.001,self.rim_reverse,self.rim_twist_deg.to_radians())}
                            }){
                                Ok(preview)=>{
                                    let world=preview.world();let p=world.translation_m.map(|v|v*1000.);
                                    let x=world.transform_vector([1.,0.,0.]);let z=world.transform_vector([0.,0.,1.]);
                                    ui.label(format!("World anchor [{:.3}, {:.3}, {:.3}] mm",p[0],p[1],p[2]));
                                    ui.label(format!("World +X [{:.4}, {:.4}, {:.4}] · +Z [{:.4}, {:.4}, {:.4}]",x[0],x[1],x[2],z[0],z[1],z[2]));
                                    if ui.add_enabled(!locked,egui::Button::new("Create reviewed rim mating datum")).clicked(){
                                        draft=Some(NativeTopologyAction::MateDatum(preview));
                                    }
                                }
                                Err(e)=>{ui.weak(e.to_string());}
                            }
                        } else {ui.weak("Choose the exact occurrence first.");}
                    } else {ui.weak("This edge is not a certified circular rim.");}
                }
            }
            if address.kind == TopologyKind::Face {
                ui.separator();
                ui.strong("Assembly mating datum");
                ui.weak("Exact planar backing plane, fixed to this occurrence. Not an automatic face center or associative attachment. No body or joint is created and no part moves.");
                if let Some(occurrence) = self.occurrence {
                    ui.horizontal_wrapped(|ui| {
                        for (i, label) in ["U ", "V ", "Normal "].into_iter().enumerate() {
                            ui.add(egui::DragValue::new(&mut self.mate_offset_mm[i]).prefix(label).suffix(" mm").range(-1000.0..=1000.0).speed(0.1));
                        }
                    });
                    ui.checkbox(&mut self.mate_inward, "Reverse normal (+Z)");
                    draw_mate_edge_selector(ui,&ready.review,doc,address,&mut self.mate_direction,&mut self.mate_direction_reverse);
                    ui.add(egui::DragValue::new(&mut self.mate_twist_deg).prefix("Additional twist ").suffix("°").range(-360.0..=360.0).speed(1.0));
                    ui.weak("Offsets use original native U/V/normal; twist uses the chosen +Z. Review X as well as Z for sliders.");
                    let options=FaceMateOptions {offset_m:self.mate_offset_mm.map(|v|v*0.001),inward:self.mate_inward,twist_rad:self.mate_twist_deg.to_radians()};
                    match ready.review.reference(doc,address).and_then(|r|{
                        if let Some(edge)=self.mate_direction{
                            let direction=ready.review.reference(doc,edge)?;
                            ready.review.preview_edge_oriented_mate(session,&r,&direction,occurrence,options,self.mate_direction_reverse)
                        }else{ready.review.preview_face_mate(session,&r,occurrence,options)}
                    }){
                        Ok(preview)=>{
                            let world=preview.world();
                            let p=world.translation_m.map(|v|v*1000.);
                            let x=world.transform_vector([1.,0.,0.]);
                            let z=world.transform_vector([0.,0.,1.]);
                            ui.label(format!("World origin [{:.3}, {:.3}, {:.3}] mm",p[0],p[1],p[2]));
                            ui.label(format!("World +X [{:.4}, {:.4}, {:.4}] · +Z [{:.4}, {:.4}, {:.4}]",x[0],x[1],x[2],z[0],z[1],z[2]));
                            if ui.add_enabled(!locked,egui::Button::new("Create reviewed fixed mating datum")).clicked(){
                                draft=Some(NativeTopologyAction::MateDatum(preview));
                            }
                        }
                        Err(e)=>{ui.weak(e.to_string());}
                    }
                } else {ui.weak("Choose the exact occurrence first.");}
                ui.separator();
                ui.strong("Sketch on face");
                ui.weak("Fixed datum follows the component only. For a positive extrusion end cap on a fixed source plane, choose inward normal and an outside offset of at least 0.01 mm to enable thickness following.");
                ui.checkbox(&mut self.datum_inward, "Inward sketch normal (for cutting)");
                ui.add(egui::DragValue::new(&mut self.datum_offset_mm).range(0.0..=1000.0).suffix(" mm outside face").speed(0.1));
                if let Some(occurrence) = self.occurrence {
                    if let Some(c) = doc.components.iter().find(|c| c.id == occurrence) {
                        ui.label(format!("Target: {} ({})", c.name, c.id));
                    }
                    ui.separator();
                    ui.strong("Direct through-hole");
                    ui.weak("Edits the original extrusion profile, not a separate Boolean cut. Center X/Y is in the original source sketch. Only an isolated, unique New Solid end cap is supported.");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut self.hole_center_mm[0]).prefix("X ").suffix(" mm"));
                        ui.add(egui::DragValue::new(&mut self.hole_center_mm[1]).prefix("Y ").suffix(" mm"));
                    });
                    ui.add(egui::DragValue::new(&mut self.hole_diameter_mm).prefix("Diameter ").suffix(" mm").range(0.2..=2000.0));
                    if ui.add_enabled(!locked,egui::Button::new("Add through-hole to source profile")).clicked(){
                        match ready.review.reference(doc,address).and_then(|reference|
                            ready.review.through_hole_profile_edit(doc,&reference,occurrence,self.hole_center_mm.map(|v|v*0.001),self.hole_diameter_mm*0.001)) {
                            Ok((sketch,feature))=>draft=Some(NativeTopologyAction::ThroughHole{revision:ready.key.revision,sketch,feature}),
                            Err(e)=>self.error=Some(e.to_string()),
                        }
                    }
                    if cfg!(feature="truck-boolean"){
                        ui.strong("Separate blind circular Pocket");
                        ui.weak("Exact straight convex polygon prism (including verified circular through-holes), with an existing rigid body. Each blind circle has its own depth.");
                        ui.add(egui::DragValue::new(&mut self.blind_depth_mm).prefix("Blind depth ").suffix(" mm").range(0.01..=1000.0));
                        let mut remove = None;
                        for (i,(center,diameter,depth)) in self.extra_blind_holes_mm.iter_mut().enumerate() {
                            ui.horizontal(|ui| {
                                ui.label(format!("Hole {}",i+2));
                                ui.add(egui::DragValue::new(&mut center[0]).prefix("X ").suffix(" mm"));
                                ui.add(egui::DragValue::new(&mut center[1]).prefix("Y ").suffix(" mm"));
                                ui.add(egui::DragValue::new(diameter).prefix("Ø ").suffix(" mm").range(0.2..=2000.));
                                ui.add(egui::DragValue::new(depth).prefix("Depth ").suffix(" mm").range(0.01..=1000.));
                                if ui.button("Remove").clicked(){remove=Some(i);}
                            });
                        }
                        if let Some(i)=remove{self.extra_blind_holes_mm.remove(i);}
                        if ui.add_enabled(!locked && self.extra_blind_holes_mm.len()<15,egui::Button::new("Add another blind circle")).clicked(){
                            let last=self.extra_blind_holes_mm.last().copied().unwrap_or((self.hole_center_mm,self.hole_diameter_mm,self.blind_depth_mm));
                            self.extra_blind_holes_mm.push(([last.0[0]+last.1+1.,last.0[1]],last.1,last.2));
                        }
                        if ui.add_enabled(!locked,egui::Button::new("Create blind circular Pocket")).clicked(){
                            let holes=std::iter::once((self.hole_center_mm,self.hole_diameter_mm,self.blind_depth_mm)).chain(self.extra_blind_holes_mm.iter().copied()).map(|(center,diameter,depth)|(center.map(|v|v*0.001),diameter*0.001,depth*0.001)).collect::<Vec<_>>();
                            match ready.review.reference(doc,address).and_then(|reference|
                                ready.review.blind_circles_independent_depths_edit(doc,&reference,occurrence,&holes)){
                                Ok((frame,sketch,feature))=>draft=Some(NativeTopologyAction::BlindHole{revision:ready.key.revision,frame,sketch,feature}),
                                Err(e)=>self.error=Some(e.to_string()),
                            }
                        }
                    }
                    ui.separator();
                    let proposal = ready.review.reference(doc, address).and_then(|reference|
                        ready.review.fixed_face_sketch(doc, &reference, occurrence, self.datum_inward, self.datum_offset_mm * 0.001));
                    if self.datum_inward && cfg!(feature="truck-boolean") {
                        if let Ok((frame, sketch)) = ready.review.reference(doc,address).and_then(|r|
                            ready.review.following_cap_sketch(doc,&r,occurrence,self.datum_offset_mm*0.001)) {
                            ui.weak("For a direct Pocket: keep the XY location and follow the positive extrusion end cap as thickness changes.");
                            if ui.add_enabled(!locked,egui::Button::new("Create sketch following end cap")).clicked() {
                                draft = Some(NativeTopologyAction::Sketch{revision:ready.key.revision,frame,sketch});
                            }
                            if let Ok((frame,sketch))=ready.review.reference(doc,address).and_then(|r|
                                ready.review.following_moving_cap_sketch(doc,&r,occurrence,self.datum_offset_mm*0.001)) {
                                ui.weak("Also follow rigid translation and rotation of this independent source frame.");
                                if ui.add_enabled(!locked,egui::Button::new("Create sketch following movable source")).clicked() {
                                    draft=Some(NativeTopologyAction::Sketch{revision:ready.key.revision,frame,sketch});
                                }
                            }

                        }
                    }
                    match proposal {
                        Ok((frame, sketch)) => {
                            let p = frame.transform.position_m.map(|v| v*1000.0);
                            ui.label(format!("Body-local origin: {:.3}, {:.3}, {:.3} mm", p[0], p[1], p[2]));
                            if ui.add_enabled(!locked, egui::Button::new("Create fixed datum and sketch")).clicked() {
                                draft = Some(NativeTopologyAction::Sketch{revision:ready.key.revision,frame,sketch});
                            }
                        }
                        Err(error) => { ui.weak(error.to_string()); }
                    }
                } else {
                    ui.weak("Choose a visible occurrence first.");
                }
            }
            ui.weak("References are bound to this exact native result; recompute requires reinspection.");
        });
        self.open = open;
        if draft.is_some() {
            self.open = false;
            self.pick_enabled = false;
        }
        draft
    }

    pub fn pick_scene(&mut self, session: &DocumentSession) -> Option<PickScene> {
        if !self.open || !self.pick_enabled {
            return None;
        }
        let ready = self.ready.as_ref().filter(|r| r.key.current(session))?;
        let component_id = self
            .occurrence
            .filter(|id| occurrences(session.document(), ready.key.asset).any(|c| c.id == *id))?;
        let kind = self.address?.kind;
        if self
            .pick_cache
            .as_ref()
            .is_none_or(|(key, k, _)| *key != ready.key || *k != kind)
        {
            match build_pick_geometry(ready.review.catalog(), kind) {
                Ok(geometry) => self.pick_cache = Some((ready.key, kind, geometry)),
                Err(error) => {
                    self.pick_enabled = false;
                    self.pick_notice = Some(error);
                    return None;
                }
            }
        }
        let (_, _, geometry) = self.pick_cache.as_ref()?;
        Some(PickScene {
            key: ready.key,
            component_id,
            asset_id: ready.key.asset,
            kind,
            geometry: geometry.clone(),
        })
    }

    pub fn accept_pick(&mut self, session: &DocumentSession, event: PickEvent) {
        // A viewport event is valid only for the same exact review, selected
        // occurrence, active category and currently enabled interaction.
        if !self.open
            || !self.pick_enabled
            || !event.key.current(session)
            || self.occurrence != Some(event.component_id)
            || self.address.is_none_or(|a| a.kind != event.kind)
        {
            return;
        }
        let Some(ready) = self.ready.as_ref().filter(|r| r.key == event.key) else {
            return;
        };
        match event.outcome {
            PickOutcome::Hit(address)
                if address.kind == event.kind
                    && ready.review.reference(session.document(), address).is_ok() =>
            {
                self.address = Some(address);
                self.pick_notice = None;
            }
            PickOutcome::Ambiguous => {
                self.pick_notice = Some(
                    "Overlapping native candidates: rotate/zoom or select from the catalog.".into(),
                )
            }
            PickOutcome::Miss => {
                self.pick_notice = Some(
                    if event.kind == TopologyKind::Face {
                        "No trimmed native face under this pointer."
                    } else {
                        "No supported native element within 8 pixels."
                    }
                    .into(),
                )
            }
            _ => {}
        }
    }

    pub fn overlay(&self, session: &DocumentSession) -> Option<TopologyOverlay> {
        if !self.open {
            return None;
        }
        let ready = self.ready.as_ref().filter(|r| r.key.current(session))?;
        let component_id = self
            .occurrence
            .filter(|id| occurrences(session.document(), ready.key.asset).any(|c| c.id == *id))?;
        let address = self.address?;
        let reference = ready.review.reference(session.document(), address).ok()?;
        let element = ready.review.resolve(session.document(), &reference).ok()?;
        let shell = ready.review.catalog().shells.get(address.shell as usize)?;
        let mut overlay = TopologyOverlay {
            component_id,
            asset_id: ready.key.asset,
            points: Vec::new(),
            lines: Vec::new(),
            label: format!(
                "Native {:?} {}:{}",
                address.kind, address.shell, address.index
            ),
        };
        let mut incomplete = false;
        let mut add_edge = |index: usize| -> Option<()> {
            let edge = shell.edges.get(index)?;
            let a = *shell.vertices_m.get(edge.vertices[0] as usize)?;
            let b = *shell.vertices_m.get(edge.vertices[1] as usize)?;
            if edge.curve == CurveKind::Line {
                if overlay.lines.len() >= MAX_OVERLAY_SEGMENTS {
                    incomplete = true;
                    return Some(());
                }
                overlay.lines.push([a, b]);
            } else if let Some(samples) = &edge.display_samples_m {
                if overlay.lines.len() + samples.len().saturating_sub(1) > MAX_OVERLAY_SEGMENTS {
                    incomplete = true;
                    return Some(());
                }
                overlay
                    .lines
                    .extend(samples.windows(2).map(|p| [p[0], p[1]]));
            } else {
                // Never draw a straight chord pretending to be the curve.
                if overlay.points.len() < MAX_OVERLAY_SEGMENTS {
                    overlay.points.extend([a, b]);
                }
                incomplete = true;
            }
            Some(())
        };
        match element {
            TopologyElement::Vertex(v) => overlay.points.push(*v),
            TopologyElement::Edge(_) => add_edge(address.index as usize)?,
            TopologyElement::Face(f) => {
                for wire in &f.wires {
                    for edge in wire {
                        add_edge(edge.edge as usize)?;
                    }
                }
            }
        }
        if incomplete {
            overlay.label.push_str(" · partial outline");
        }
        Some(overlay)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MechaLabApp, viewport};
    use mecha_application::{DocumentCommand, create_extrude_feature};
    use mecha_domain::{Sketch, SketchEntity, SketchGeometry};
    use std::{collections::HashMap, time::Instant};

    fn wait_for_review(
        panel: &mut NativeTopologyWorkbench,
        session: &DocumentSession,
        ctx: &egui::Context,
    ) {
        let deadline = Instant::now() + Duration::from_secs(15);
        while panel.is_busy() {
            panel.poll(session, ctx);
            assert!(Instant::now() < deadline, "topology worker timed out");
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn pick_distinguishes_native_addresses_and_refuses_ambiguous_projection() {
        let a = TopologyAddress {
            shell: 0,
            kind: TopologyKind::Edge,
            index: 2,
        };
        let b = TopologyAddress {
            shell: 0,
            kind: TopologyKind::Edge,
            index: 3,
        };
        let vertex = TopologyAddress {
            kind: TopologyKind::Vertex,
            index: 0,
            ..a
        };
        let p = |x, y| [x, y, 0.];
        let mut primitives = vec![
            PickPrimitive {
                address: a,
                endpoints: [p(0., 0.), p(20., 0.)],
            },
            PickPrimitive {
                address: a,
                endpoints: [p(20., 0.), p(40., 0.)],
            },
        ];
        let project = |p: [f64; 3]| Some(egui::pos2(p[0] as f32, p[1] as f32));
        let pointer = egui::pos2(20., 0.);
        // Two segments of one curve are a single address, not an ambiguity.
        assert_eq!(
            pick_primitives(&primitives, pointer, project).outcome,
            PickOutcome::Hit(a)
        );
        primitives.push(PickPrimitive {
            address: b,
            endpoints: [p(0., 0.5), p(40., 0.5)],
        });
        assert_eq!(
            pick_primitives(&primitives, pointer, project).outcome,
            PickOutcome::Ambiguous
        );
        primitives.reverse();
        assert_eq!(
            pick_primitives(&primitives, pointer, project).outcome,
            PickOutcome::Ambiguous
        );
        assert_eq!(
            pick_primitives(&primitives, egui::pos2(20., 30.), project).outcome,
            PickOutcome::Miss
        );
        let points = [PickPrimitive {
            address: vertex,
            endpoints: [p(3., 4.), p(3., 4.)],
        }];
        assert_eq!(
            pick_primitives(&points, egui::pos2(4., 5.), project).outcome,
            PickOutcome::Hit(vertex)
        );
        assert_eq!(
            pick_primitives(&points, egui::pos2(20., 20.), project).outcome,
            PickOutcome::Miss
        );
    }

    #[test]
    fn trimmed_kernel_face_picking_leaves_through_hole_empty_and_chooses_front_cap() {
        use mecha_application::geometry::{
            ExtrudeRequest, GeometryKernel, ProfileLoop2d, ProfileSegment2d,
        };
        let points = [[0., 0.], [0.1, 0.], [0.1, 0.1], [0., 0.1], [0., 0.]];
        let kernel = TruckKernel::new();
        let solid = kernel
            .create_extrusion(&ExtrudeRequest {
                outer_boundary: ProfileLoop2d {
                    segments: points
                        .windows(2)
                        .map(|p| ProfileSegment2d::Line {
                            start_m: p[0],
                            end_m: p[1],
                        })
                        .collect(),
                },
                hole_boundaries: vec![ProfileLoop2d {
                    segments: vec![ProfileSegment2d::CircularArc {
                        center_m: [0.05, 0.05],
                        radius_m: 0.02,
                        start_angle_rad: 0.,
                        sweep_angle_rad: -std::f64::consts::TAU,
                    }],
                }],
                direction_unit: [0., 0., 1.],
                distance_m: 0.05,
                linear_tolerance_m: 1e-9,
            })
            .unwrap();
        let native = kernel.serialize_shape(&solid).unwrap();
        let catalog = kernel
            .inspect_topology(&kernel.deserialize_shape(&native).unwrap())
            .unwrap();
        let geom = build_pick_geometry(&catalog, TopologyKind::Face).unwrap();
        assert!(!geom.triangles.is_empty());
        let top = catalog.shells[0]
            .faces
            .iter()
            .position(|f| {
                f.wires.len() == 2
                    && f.display_triangles_m
                        .as_ref()
                        .unwrap()
                        .iter()
                        .flatten()
                        .all(|p| (p[2] - 0.05).abs() < 1e-8)
            })
            .unwrap();
        let bottom = catalog.shells[0]
            .faces
            .iter()
            .position(|f| {
                f.wires.len() == 2
                    && f.display_triangles_m
                        .as_ref()
                        .unwrap()
                        .iter()
                        .flatten()
                        .all(|p| p[2].abs() < 1e-8)
            })
            .unwrap();
        let projection = |p: [f64; 3]| {
            Some((
                egui::pos2((p[0] * 1000.) as f32, (p[1] * 1000.) as f32),
                p[2],
            ))
        };
        let pointer = egui::pos2(20., 20.);
        assert_eq!(
            pick_face_triangles(&geom.triangles, pointer, projection).outcome,
            PickOutcome::Hit(topo_address(0, TopologyKind::Face, top).unwrap())
        );
        assert_eq!(
            pick_face_triangles(&geom.triangles, pointer, |p| projection(p)
                .map(|(s, d)| (s, -d)))
            .outcome,
            PickOutcome::Hit(topo_address(0, TopologyKind::Face, bottom).unwrap())
        );
        assert_eq!(
            pick_face_triangles(&geom.triangles, egui::pos2(50., 50.), projection).outcome,
            PickOutcome::Miss
        );
        // An unavailable front-face mesh must never expose the rear face.
        let mut incomplete = catalog.clone();
        incomplete.shells[0].faces[top].display_triangles_m = None;
        assert!(build_pick_geometry(&incomplete, TopologyKind::Face).is_err());
        // A distinct face sharing the same front triangle is ambiguous.
        let mut overlap = geom.triangles.to_vec();
        let mut front = overlap
            .iter()
            .find(|t| {
                t.address.index == top as u32
                    && pick_face_triangles(std::slice::from_ref(t), pointer, projection).outcome
                        == PickOutcome::Hit(t.address)
            })
            .copied()
            .unwrap();
        front.address.index = 999;
        overlap.push(front);
        assert_eq!(
            pick_face_triangles(&overlap, pointer, projection).outcome,
            PickOutcome::Ambiguous
        );
    }

    #[test]
    fn direct_profile_through_hole_is_analytic_and_follows_thickness() {
        exercise_direct_hole(false);
    }

    #[test]
    fn direct_profile_through_hole_on_single_circle_extrusion() {
        exercise_direct_hole(true);
    }

    fn exercise_direct_hole(circular: bool) {
        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        let mut sketch = Sketch::new("Plate outline", None);
        if circular {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m: [0.03, 0.0175],
                    radius_m: 0.03,
                }));
        } else {
            let p = [[0., 0.], [0.06, 0.], [0.06, 0.035], [0., 0.035], [0., 0.]];
            sketch.entities.extend(p.windows(2).map(|p| {
                SketchEntity::new(SketchGeometry::LineSegment {
                    start_m: p[0],
                    end_m: p[1],
                })
            }));
        }
        let original_sketch = sketch.clone();
        let feature = create_extrude_feature(&sketch, "Plate", 0.006, Default::default()).unwrap();
        let id = feature.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddSketch {
                        sketch: Box::new(sketch),
                        index: None,
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(feature),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        let finish = |app: &mut MechaLabApp| {
            let deadline = Instant::now() + Duration::from_secs(20);
            loop {
                app.poll_feature_recompute();
                if app.session.document().extrude_features[0].state == ExtrudeFeatureState::UpToDate
                {
                    break;
                }
                assert!(
                    Instant::now() < deadline && app.pending_feature_recompute.is_some(),
                    "{}",
                    app.status
                );
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        app.request_feature_recompute(id, true);
        finish(&mut app);
        let before = app.session.document().clone();
        let asset_id = before.extrude_features[0].result_geometry_asset_id.unwrap();
        let component = before
            .components
            .iter()
            .find(|c| c.geometry_asset_id == Some(asset_id))
            .unwrap()
            .clone();
        assert!(
            before.bodies.is_empty(),
            "solid-only edit must not introduce an assembly body"
        );
        let mut panel = NativeTopologyWorkbench::default();
        panel
            .request(
                &app.session,
                id,
                &app.staged_asset_objects,
                None,
                Some(component.id),
            )
            .unwrap();
        wait_for_review(&mut panel, &app.session, &ctx);
        let ready = panel.ready.as_ref().unwrap();
        let cap = ready.review.catalog().shells[0]
            .faces
            .iter()
            .position(|f| {
                f.planar_frame.is_some_and(|p| {
                    p.normal_unit[2] > 0.999 && (p.origin_m[2] - 0.006).abs() < 1e-9
                })
            })
            .unwrap();
        let address = topo_address(0, TopologyKind::Face, cap).unwrap();
        let reference = ready.review.reference(&before, address).unwrap();
        let center = [0.020, 0.015];
        let diameter = 0.004;
        for bad in [
            [-0.1, 0.],
            [
                if circular { 0.058 } else { 0.002 },
                if circular { 0.0175 } else { 0.015 },
            ],
        ] {
            assert!(
                ready
                    .review
                    .through_hole_profile_edit(&before, &reference, component.id, bad, diameter)
                    .is_err()
            );
        }
        assert!(
            ready
                .review
                .through_hole_profile_edit(&before, &reference, component.id, center, 0.)
                .is_err()
        );
        let edge = ready
            .review
            .reference(&before, topo_address(0, TopologyKind::Edge, 0).unwrap())
            .unwrap();
        assert!(
            ready
                .review
                .through_hole_profile_edit(&before, &edge, component.id, center, diameter)
                .is_err()
        );
        let mut shared = before.clone();
        let mut twin = component.clone();
        twin.id = Uuid::new_v4();
        twin.transform.position_m = [0.1, 0., 0.];
        shared.components.push(twin);
        assert!(
            ready
                .review
                .through_hole_profile_edit(&shared, &reference, component.id, center, diameter)
                .is_err()
        );
        let mut shared_source = before.clone();
        let mut second = before.extrude_features[0].clone();
        second.id = Uuid::new_v4();
        shared_source.extrude_features.push(second);
        assert!(
            ready
                .review
                .through_hole_profile_edit(
                    &shared_source,
                    &reference,
                    component.id,
                    center,
                    diameter
                )
                .is_err()
        );
        let (sketch, feature) = ready
            .review
            .through_hole_profile_edit(&before, &reference, component.id, center, diameter)
            .unwrap();
        assert_eq!(feature.id, id);
        assert_eq!(sketch.id, original_sketch.id);
        assert_eq!(
            &sketch.entities[..original_sketch.entities.len()],
            original_sketch.entities.as_slice()
        );
        assert_eq!(
            sketch.entities.last().unwrap().geometry,
            SketchGeometry::Circle {
                center_m: center,
                radius_m: 0.002
            }
        );
        let revision = app.session.revision();
        // Stale revision must not modify the authored sketch.
        app.apply_through_hole_profile_edit(revision - 1, sketch.clone(), feature.clone());
        assert_eq!(app.session.document(), &before);
        app.apply_through_hole_profile_edit(revision, sketch, feature);
        let dirty = app.session.document().clone();
        assert_eq!(dirty.extrude_features[0].state, ExtrudeFeatureState::Stale);
        assert_eq!(
            dirty.extrude_features[0].result_geometry_asset_id,
            Some(asset_id)
        );
        finish(&mut app);
        let check = |app: &MechaLabApp, height: f64| {
            let doc = app.session.document();
            assert_eq!(doc.components.len(), 1);
            assert_eq!(doc.components[0].id, component.id);
            assert!(doc.bodies.is_empty());
            let asset = doc
                .generated_geometry_assets
                .iter()
                .find(|a| Some(a.id) == doc.extrude_features[0].result_geometry_asset_id)
                .unwrap();
            let object = app
                .staged_asset_objects
                .iter()
                .find(|o| Some(&o.sha256) == asset.brep_sha256.as_ref())
                .unwrap();
            let review =
                NativeTopologyReview::inspect(doc, id, object, &TruckKernel::new()).unwrap();
            let shell = &review.catalog().shells[0];
            assert_eq!(shell.faces.iter().filter(|f| f.wires.len() == 2).count(), 2);
            for z in [0., height] {
                assert!(shell.faces.iter().any(|f| {
                    f.wires.len() == 2
                        && f.planar_frame
                            .is_some_and(|p| (p.origin_m[2] - z).abs() < 1e-8)
                }));
                let samples = shell
                    .edges
                    .iter()
                    .filter_map(|e| e.display_samples_m.as_ref())
                    .filter(|p| {
                        p.iter().all(|v| {
                            (v[2] - z).abs() < 1e-8
                                && (((v[0] - center[0]).powi(2) + (v[1] - center[1]).powi(2))
                                    .sqrt()
                                    - 0.002)
                                    .abs()
                                    < 1e-9
                        })
                    })
                    .count();
                assert!(
                    samples >= 2,
                    "exact circular native rim must exist at both caps"
                );
            }
            let geom = build_pick_geometry(review.catalog(), TopologyKind::Face).unwrap();
            let projection = |p: [f64; 3]| {
                Some((
                    egui::pos2((p[0] * 10000.) as f32, (p[1] * 10000.) as f32),
                    p[2],
                ))
            };
            assert_eq!(
                pick_face_triangles(&geom.triangles, egui::pos2(200., 150.), projection).outcome,
                PickOutcome::Miss
            );
            assert!(matches!(
                pick_face_triangles(&geom.triangles, egui::pos2(300., 200.), projection).outcome,
                PickOutcome::Hit(_)
            ));
        };
        check(&app, 0.006);
        let result = app.session.document().clone();
        assert!(
            ready
                .review
                .through_hole_profile_edit(&result, &reference, component.id, center, diameter)
                .is_err()
        );
        app.session.undo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &dirty);
        app.session.undo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &before);
        app.session.redo(app.session.revision()).unwrap();
        app.session.redo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &result);
        check(&app, 0.006);
        let mut thicker = result.extrude_features[0].clone();
        thicker.distance_m = 0.008;
        app.session
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(thicker),
                },
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(id, true);
        finish(&mut app);
        check(&app, 0.008);
        // A fresh review must refuse a second overlapping hole.
        let mut panel = NativeTopologyWorkbench::default();
        panel
            .request(
                &app.session,
                id,
                &app.staged_asset_objects,
                None,
                Some(component.id),
            )
            .unwrap();
        wait_for_review(&mut panel, &app.session, &ctx);
        let ready = panel.ready.as_ref().unwrap();
        let cap = ready.review.catalog().shells[0]
            .faces
            .iter()
            .position(|f| {
                f.planar_frame.is_some_and(|p| {
                    p.normal_unit[2] > 0.999 && (p.origin_m[2] - 0.008).abs() < 1e-9
                })
            })
            .unwrap();
        let reference = ready
            .review
            .reference(
                app.session.document(),
                topo_address(0, TopologyKind::Face, cap).unwrap(),
            )
            .unwrap();
        assert!(
            ready
                .review
                .through_hole_profile_edit(
                    app.session.document(),
                    &reference,
                    component.id,
                    center,
                    diameter
                )
                .is_err()
        );
        let dir = std::env::temp_dir().join(Uuid::new_v4().to_string());
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("hole.json");
        let objects = app
            .staged_asset_objects
            .iter()
            .map(|o| (**o).clone())
            .collect::<Vec<_>>();
        mecha_project::save_project_with_assets(&path, app.session.document(), &objects).unwrap();
        let reopened = mecha_project::load_project(&path).unwrap();
        assert_eq!(reopened, *app.session.document());
        let (_, brep) = mecha_project::load_project_generated_geometry_brep(
            &path,
            reopened.extrude_features[0]
                .result_geometry_asset_id
                .unwrap(),
        )
        .unwrap();
        let review =
            NativeTopologyReview::inspect(&reopened, id, &brep, &TruckKernel::new()).unwrap();
        assert_eq!(review.catalog(), ready.review.catalog());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn direct_blind_circular_pocket_preserves_exact_floor_and_parametric_depth() {
        exercise_blind_circular_pocket(
            &[[0., 0.], [0.06, 0.], [0.06, 0.035], [0., 0.035], [0., 0.]],
            false,
            false,
            false,
            false,
        );
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn direct_blind_circle_on_hexagonal_plate_follows_thickness() {
        exercise_blind_circular_pocket(
            &[
                [0.005, 0.],
                [0.055, 0.],
                [0.06, 0.015],
                [0.055, 0.035],
                [0.005, 0.035],
                [0., 0.015],
                [0.005, 0.],
            ],
            false,
            false,
            false,
            false,
        );
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn grouped_blind_circular_pocket_on_hexagonal_plate_survives_rebuild() {
        exercise_blind_circular_pocket(
            &[
                [0.005, 0.],
                [0.055, 0.],
                [0.06, 0.015],
                [0.055, 0.035],
                [0.005, 0.035],
                [0., 0.015],
                [0.005, 0.],
            ],
            true,
            false,
            false,
            false,
        );
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn independent_blind_circle_depths_preserve_entity_identity_and_rebuild() {
        exercise_blind_circular_pocket(
            &[
                [0.005, 0.],
                [0.055, 0.],
                [0.06, 0.015],
                [0.055, 0.035],
                [0.005, 0.035],
                [0., 0.015],
                [0.005, 0.],
            ],
            true,
            true,
            false,
            false,
        );
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn existing_blind_group_add_move_remove_preserves_feature_and_undo() {
        exercise_blind_circular_pocket(
            &[
                [0.005, 0.],
                [0.055, 0.],
                [0.06, 0.015],
                [0.055, 0.035],
                [0.005, 0.035],
                [0., 0.015],
                [0.005, 0.],
            ],
            true,
            true,
            true,
            false,
        );
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn through_and_blind_holes_on_same_prism_survive_group_edit() {
        exercise_blind_circular_pocket(
            &[
                [0.005, 0.],
                [0.055, 0.],
                [0.06, 0.015],
                [0.055, 0.035],
                [0.005, 0.035],
                [0., 0.015],
                [0.005, 0.],
            ],
            true,
            true,
            true,
            true,
        );
    }

    #[cfg(feature = "truck-boolean")]
    fn exercise_blind_circular_pocket(
        points: &[[f64; 2]],
        grouped: bool,
        independent: bool,
        edit_group: bool,
        perforated: bool,
    ) {
        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        let mut profile = Sketch::new("Blind circle plate", None);
        profile.entities.extend(points.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        if perforated {
            profile
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m: [0.012, 0.013],
                    radius_m: 0.002,
                }));
        }
        let original = profile.clone();
        let base = create_extrude_feature(&profile, "Plate", 0.006, Default::default()).unwrap();
        let base_id = base.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddSketch {
                        sketch: Box::new(profile),
                        index: None,
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(base),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        let finish = |app: &mut MechaLabApp, id| {
            let deadline = Instant::now() + Duration::from_secs(20);
            loop {
                app.poll_feature_recompute();
                if app
                    .session
                    .document()
                    .extrude_features
                    .iter()
                    .find(|f| f.id == id)
                    .unwrap()
                    .state
                    == ExtrudeFeatureState::UpToDate
                {
                    break;
                }
                assert!(
                    Instant::now() < deadline && app.pending_feature_recompute.is_some(),
                    "{}",
                    app.status
                );
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        app.request_feature_recompute(base_id, true);
        finish(&mut app, base_id);
        let part = app.session.document().components[0].clone();
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddAssemblyBody {
                        body: mecha_domain::AssemblyBody::new("Plate body", part.id, true),
                    },
                    DocumentCommand::SetComponentTransform {
                        component_id: part.id,
                        transform: mecha_domain::Transform {
                            position_m: [0.11, -0.03, 0.02],
                            rotation_xyzw: [
                                0.,
                                0.,
                                std::f64::consts::FRAC_1_SQRT_2,
                                std::f64::consts::FRAC_1_SQRT_2,
                            ],
                            scale: [1.; 3],
                        },
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        let before = app.session.document().clone();
        let mut panel = NativeTopologyWorkbench::default();
        panel
            .request(
                &app.session,
                base_id,
                &app.staged_asset_objects,
                None,
                Some(part.id),
            )
            .unwrap();
        wait_for_review(&mut panel, &app.session, &ctx);
        let ready = panel.ready.as_ref().unwrap();
        let cap = ready.review.catalog().shells[0]
            .faces
            .iter()
            .position(|f| {
                f.planar_frame.is_some_and(|p| {
                    p.normal_unit[2] > 0.999 && (p.origin_m[2] - 0.006).abs() < 1e-9
                })
            })
            .unwrap();
        let reference = ready
            .review
            .reference(&before, topo_address(0, TopologyKind::Face, cap).unwrap())
            .unwrap();
        let center = [0.02, 0.015];
        assert!(
            ready
                .review
                .blind_circle_feature_edit(
                    &before,
                    &reference,
                    part.id,
                    [0.002, 0.015],
                    0.004,
                    0.002
                )
                .is_err()
        );
        assert!(
            ready
                .review
                .blind_circle_feature_edit(&before, &reference, part.id, center, 0.004, 0.006)
                .is_err()
        );
        if perforated {
            assert!(
                ready
                    .review
                    .blind_circle_feature_edit(
                        &before,
                        &reference,
                        part.id,
                        [0.014, 0.013],
                        0.004,
                        0.002
                    )
                    .is_err()
            );
        }
        let mut holes = vec![(center, 0.004)];
        if grouped {
            holes.push(([0.04, 0.025], 0.006));
        }
        assert!(
            ready
                .review
                .blind_circles_feature_edit(
                    &before,
                    &reference,
                    part.id,
                    &[(center, 0.004), ([0.024, 0.015], 0.004)],
                    0.002
                )
                .is_err()
        );
        let mut depths = vec![0.002; holes.len()];
        if independent {
            depths[1] = 0.003;
        }
        let (frame, sketch, feature) = if independent {
            let specs = holes
                .iter()
                .zip(depths.iter())
                .map(|(&(c, d), &depth)| (c, d, depth))
                .collect::<Vec<_>>();
            ready
                .review
                .blind_circles_independent_depths_edit(&before, &reference, part.id, &specs)
                .unwrap()
        } else {
            ready
                .review
                .blind_circles_feature_edit(&before, &reference, part.id, &holes, 0.002)
                .unwrap()
        };
        let pocket_id = feature.id;
        let first_id = sketch.entities[0].id;
        assert!((feature.distance_m - (if independent { 0.0032 } else { 0.0022 })).abs() < 1e-12);
        assert_eq!(sketch.entities.len(), holes.len());
        if grouped {
            assert!(
                create_extrude_feature(&sketch, "not a new solid", 0.0022, Default::default())
                    .is_err()
            );
        }
        if independent {
            assert_eq!(feature.blind_circle_depth_m(first_id, 0.0002), Some(0.002));
        }
        let revision = app.session.revision();
        app.apply_blind_circle_feature_edit(
            revision - 1,
            frame.clone(),
            sketch.clone(),
            feature.clone(),
        );
        assert_eq!(app.session.document(), &before);
        app.apply_blind_circle_feature_edit(revision, frame, sketch, feature);
        let dirty = app.session.document().clone();
        assert_eq!(dirty.sketches[0], original);
        finish(&mut app, pocket_id);
        let check = |app: &MechaLabApp, z: f64, holes: &[([f64; 2], f64)], depths: &[f64]| {
            let doc = app.session.document();
            let feature = doc
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap();
            let asset = doc
                .generated_geometry_assets
                .iter()
                .find(|a| Some(a.id) == feature.result_geometry_asset_id)
                .unwrap();
            let native = app
                .staged_asset_objects
                .iter()
                .find(|o| Some(&o.sha256) == asset.brep_sha256.as_ref())
                .unwrap();
            let review =
                NativeTopologyReview::inspect(doc, pocket_id, native, &TruckKernel::new()).unwrap();
            let shell = &review.catalog().shells[0];
            assert_eq!(doc.sketches[0], original);
            assert!(shell.faces.iter().any(|f| {
                f.wires.len() == holes.len() + 1 + usize::from(perforated)
                    && f.planar_frame
                        .is_some_and(|p| (p.origin_m[2] - z).abs() < 1e-8)
            }));
            assert!(shell.faces.iter().any(|f| {
                f.wires.len() == 1
                    && f.wires[0].len() == 2
                    && f.planar_frame.is_some_and(|p| {
                        (p.origin_m[2] - (z - depths[0])).abs() < 1e-8 && p.normal_unit[2] > 0.999
                    })
            }));
            let geom = build_pick_geometry(review.catalog(), TopologyKind::Face).unwrap();
            let project = |p: [f64; 3]| {
                Some((
                    egui::pos2((p[0] * 10000.) as f32, (p[1] * 10000.) as f32),
                    p[2],
                ))
            };
            if perforated {
                assert_eq!(
                    pick_face_triangles(&geom.triangles, egui::pos2(120., 130.), project).outcome,
                    PickOutcome::Miss
                );
                for level in [0., z] {
                    assert!(
                        shell
                            .edges
                            .iter()
                            .filter_map(|e| e.display_samples_m.as_ref())
                            .filter(|samples| samples.iter().all(|p| (p[2] - level).abs() < 1e-8
                                && ((p[0] - 0.012).hypot(p[1] - 0.013) - 0.002).abs() < 1e-9))
                            .count()
                            >= 2
                    );
                }
            }
            let pick = |pos| match pick_face_triangles(&geom.triangles, pos, project).outcome {
                PickOutcome::Hit(address) => {
                    shell.faces[address.index as usize]
                        .planar_frame
                        .unwrap()
                        .origin_m[2]
                }
                other => panic!("expected planar hit: {other:?}"),
            };
            for ((center, diameter), depth) in holes.iter().zip(depths) {
                let mut stations=Vec::new();
                let occurrence=doc.components.iter().find(|c|c.geometry_asset_id==Some(asset.id)).unwrap().id;
                // A Pocket result is a new occurrence, not the upstream body's
                // occurrence. Explicitly add a body on an isolated test copy.
                let mut test_doc=doc.clone();
                if !test_doc.bodies.iter().any(|b|b.component_id==occurrence) {
                    let no_body=DocumentSession::new_unsaved(test_doc.clone()).unwrap();
                    let edge=shell.edges.iter().position(|e|e.circular_rim.is_some()).unwrap();
                    let r=review.reference(doc,topo_address(0,TopologyKind::Edge,edge).unwrap()).unwrap();
                    assert!(matches!(review.preview_rim_mate(&no_body,&r,occurrence,0.,false,0.),Err(mecha_application::native_topology::NativeTopologyError::MissingBody)));
                    test_doc.bodies.push(mecha_domain::AssemblyBody::new("Pocket result",occurrence,false));
                }
                let c=test_doc.components.iter_mut().find(|c|c.id==occurrence).unwrap();
                assert!(c.parent_component_id.is_none());
                c.transform=mecha_domain::Transform{position_m:[0.11,-0.03,0.02],rotation_xyzw:[0.,0.,std::f64::consts::FRAC_1_SQRT_2,std::f64::consts::FRAC_1_SQRT_2],scale:[1.;3]};
                let mut session=DocumentSession::new_unsaved(test_doc).unwrap();
                for level in [z,z-depth] {
                    let ids=shell.edges.iter().enumerate().filter_map(|(i,e)|e.circular_rim.map(|r|(i,r)))
                        .filter(|(_,r)|(r.radius_m-diameter*0.5).abs()<1e-9 && (r.frame.origin_m[0]-center[0]).abs()<1e-9 && (r.frame.origin_m[1]-center[1]).abs()<1e-9 && (r.frame.origin_m[2]-level).abs()<1e-9)
                        .map(|(i,_)|i).collect::<Vec<_>>();
                    assert_eq!(ids.len(),2);
                    let previews=ids.iter().map(|&i|{
                        let reference=review.reference(doc,topo_address(0,TopologyKind::Edge,i).unwrap()).unwrap();
                        review.preview_rim_mate(&session,&reference,occurrence,0.,false,0.).unwrap()
                    }).collect::<Vec<_>>();
                    for p in &previews {
                        let actual=p.world().translation_m;
                        let expected=[0.11-center[1],-0.03+center[0],0.02+level];
                        for i in 0..3 {assert!((actual[i]-expected[i]).abs()<1e-9);}
                        assert_eq!(p.occurrence(),occurrence);
                    }
                    let reference=review.reference(doc,topo_address(0,TopologyKind::Edge,ids[0]).unwrap()).unwrap();
                    let dirs=review.mate_edge_directions(session.document(),&reference).unwrap();
                    assert!(!dirs.is_empty());
                    let chosen=dirs[0];
                    let edge_ref=review.reference(session.document(),chosen.address).unwrap();
                    let anchor=review.preview_edge_oriented_mate(&session,&reference,&edge_ref,occurrence,FaceMateOptions{offset_m:[0.,0.,z-level],inward:true,twist_rad:0.},false).unwrap();
                    let x=anchor.world().transform_vector([1.,0.,0.]);
                    assert!((x[0]+chosen.direction_unit[1]).abs()<1e-9 && (x[1]-chosen.direction_unit[0]).abs()<1e-9 && x[2].abs()<1e-9);
                    let bad=shell.edges.iter().enumerate().find(|(_,e)|e.curve==CurveKind::Line && {
                        let a=shell.vertices_m[e.vertices[0] as usize];let b=shell.vertices_m[e.vertices[1] as usize];(a[2]-b[2]).abs()>0.001
                    }).unwrap().0;
                    let bad=review.reference(session.document(),topo_address(0,TopologyKind::Edge,bad).unwrap()).unwrap();
                    assert!(review.preview_edge_oriented_mate(&session,&reference,&bad,occurrence,Default::default(),false).is_err());
                    assert!(review.preview_edge_oriented_mate(&session,&reference,&edge_ref,occurrence,FaceMateOptions{offset_m:[0.001,0.,0.],..Default::default()},false).is_err());
                    assert!((anchor.world().translation_m[2]-(0.02+z)).abs()<1e-9);
                    assert!((anchor.world().transform_vector([0.,0.,1.])[2]+1.).abs()<1e-9);
                    stations.push(previews[0].clone());
                }
                let before=session.document().clone();
                let frame=stations[0].frame().clone();
                stations[0].clone().apply(&mut session).unwrap();
                assert!(stations[1].clone().apply(&mut session).is_err());
                let mut expected=before.clone();expected.reference_frames.push(frame);
                assert_eq!(session.document(),&expected);
                session.undo(session.revision()).unwrap();
                assert_eq!(session.document(),&before);
                assert!(
                    (pick(egui::pos2(
                        (center[0] * 10000.) as f32,
                        (center[1] * 10000.) as f32
                    )) - (z - depth))
                        .abs()
                        < 1e-8
                );
                for level in [z, z - depth] {
                    assert!(
                        shell
                            .edges
                            .iter()
                            .filter_map(|e| e.display_samples_m.as_ref())
                            .filter(|samples| samples.iter().all(|p| (p[2] - level).abs() < 1e-8
                                && ((p[0] - center[0]).hypot(p[1] - center[1]) - diameter * 0.5)
                                    .abs()
                                    < 1e-9))
                            .count()
                            >= 2
                    );
                }
            }
            assert!((pick(egui::pos2(300., 70.)) - z).abs() < 1e-8);
        };
        check(&app, 0.006, &holes, &depths);
        let complete = app.session.document().clone();
        app.session.undo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &dirty);
        app.session.undo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &before);
        app.session.redo(app.session.revision()).unwrap();
        app.session.redo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &complete);
        let mut thicker = complete.extrude_features[0].clone();
        thicker.distance_m = 0.008;
        app.session
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(thicker),
                },
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(base_id, true);
        finish(&mut app, pocket_id);
        check(&app, 0.008, &holes, &depths);
        if independent {
            let previous = app
                .session
                .document()
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap()
                .clone();
            let mut edited = previous.clone();
            assert!(edited.set_blind_circle_depth_m(first_id, 0.0025, 0.0002));
            assert_eq!(edited.distance_m, previous.distance_m); // deepest hole unchanged
            app.session
                .execute(
                    DocumentCommand::UpdateExtrudeFeature {
                        feature: Box::new(edited),
                    },
                    app.session.revision(),
                )
                .unwrap();
            let stale = app
                .session
                .document()
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap();
            assert_ne!(stale.state, ExtrudeFeatureState::UpToDate);
            assert_eq!(
                stale.result_geometry_asset_id,
                previous.result_geometry_asset_id
            );
            app.request_feature_recompute(pocket_id, true);
            finish(&mut app, pocket_id);
            depths[0] = 0.0025;
            check(&app, 0.008, &holes, &depths);
            let current = app
                .session
                .document()
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap();
            assert_ne!(
                current.input_fingerprint_sha256,
                previous.input_fingerprint_sha256
            );
        }
        if edit_group {
            let review_base = |app: &MechaLabApp| {
                let doc = app.session.document();
                let base = doc
                    .extrude_features
                    .iter()
                    .find(|f| f.id == base_id)
                    .unwrap();
                let asset = doc
                    .generated_geometry_assets
                    .iter()
                    .find(|a| Some(a.id) == base.result_geometry_asset_id)
                    .unwrap();
                let native = app
                    .staged_asset_objects
                    .iter()
                    .find(|o| Some(&o.sha256) == asset.brep_sha256.as_ref())
                    .unwrap();
                NativeTopologyReview::inspect(doc, base_id, native, &TruckKernel::new()).unwrap()
            };
            let before_edit = app.session.document().clone();
            let review = review_base(&app);
            let mut rows = review.existing_blind_group_rows(&before_edit).unwrap();
            let second_id = rows[1].entity_id.unwrap();
            let mut duplicate = rows.clone();
            duplicate[1].entity_id = Some(first_id);
            assert!(
                review
                    .edit_existing_blind_group(&before_edit, &duplicate)
                    .is_err()
            );
            let mut overlap = rows.clone();
            overlap[1].center_m = overlap[0].center_m;
            assert!(
                review
                    .edit_existing_blind_group(&before_edit, &overlap)
                    .is_err()
            );
            let midpoint =
                std::array::from_fn(|i| (rows[0].center_m[i] + rows[1].center_m[i]) * 0.5);
            rows.push(BlindCircleEditRow {
                entity_id: None,
                center_m: midpoint,
                diameter_m: 0.004,
                depth_m: 0.0015,
            });
            let (sketch, feature) = review
                .edit_existing_blind_group(&before_edit, &rows)
                .unwrap();
            let third_id = sketch.entities.last().unwrap().id;
            assert_eq!(feature.id, pocket_id);
            assert_eq!(
                feature.source_sketch_id,
                before_edit
                    .extrude_features
                    .iter()
                    .find(|f| f.id == pocket_id)
                    .unwrap()
                    .source_sketch_id
            );
            assert!(
                feature.profile_entity_ids.contains(&first_id)
                    && feature.profile_entity_ids.contains(&second_id)
            );
            let revision = app.session.revision();
            app.apply_existing_blind_group_edit(revision - 1, sketch.clone(), feature.clone());
            assert_eq!(app.session.document(), &before_edit);
            app.apply_existing_blind_group_edit(revision, sketch, feature);
            finish(&mut app, pocket_id);
            holes.push(([0.03, 0.02], 0.004));
            depths.push(0.0015);
            check(&app, 0.008, &holes, &depths);
            let added = app.session.document().clone();
            app.session.undo(app.session.revision()).unwrap();
            app.session.undo(app.session.revision()).unwrap();
            assert_eq!(app.session.document(), &before_edit);
            app.session.redo(app.session.revision()).unwrap();
            app.session.redo(app.session.revision()).unwrap();
            assert_eq!(app.session.document(), &added);
            let review = review_base(&app);
            let mut rows = review
                .existing_blind_group_rows(app.session.document())
                .unwrap();
            assert!(rows.iter().any(|r| r.entity_id == Some(third_id)));
            let first = rows
                .iter_mut()
                .find(|r| r.entity_id == Some(first_id))
                .unwrap();
            first.center_m = std::array::from_fn(|i| {
                first.center_m[i] + (midpoint[i] - first.center_m[i]) * 0.2
            });
            first.diameter_m = 0.005;
            rows.retain(|r| r.entity_id != Some(second_id));
            let (sketch, feature) = review
                .edit_existing_blind_group(app.session.document(), &rows)
                .unwrap();
            assert!(
                feature.profile_entity_ids.contains(&first_id)
                    && feature.profile_entity_ids.contains(&third_id)
            );
            assert!(!feature.profile_entity_ids.contains(&second_id));
            app.apply_existing_blind_group_edit(app.session.revision(), sketch, feature);
            finish(&mut app, pocket_id);
            holes[0] = ([0.022, 0.016], 0.005);
            holes.remove(1);
            depths.remove(1);
            check(&app, 0.008, &holes, &depths);
            let current = app.session.document();
            let f = current
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap();
            let a = current
                .generated_geometry_assets
                .iter()
                .find(|a| Some(a.id) == f.result_geometry_asset_id)
                .unwrap();
            let native = app
                .staged_asset_objects
                .iter()
                .find(|o| Some(&o.sha256) == a.brep_sha256.as_ref())
                .unwrap();
            let edited =
                NativeTopologyReview::inspect(current, pocket_id, native, &TruckKernel::new())
                    .unwrap();
            let geom = build_pick_geometry(edited.catalog(), TopologyKind::Face).unwrap();
            let pick = pick_face_triangles(&geom.triangles, egui::pos2(400., 250.), |p| {
                Some((
                    egui::pos2((p[0] * 10000.) as f32, (p[1] * 10000.) as f32),
                    p[2],
                ))
            });
            let PickOutcome::Hit(addr) = pick.outcome else {
                panic!("removed hole must be filled")
            };
            assert!(
                (edited.catalog().shells[0].faces[addr.index as usize]
                    .planar_frame
                    .unwrap()
                    .origin_m[2]
                    - 0.008)
                    .abs()
                    < 1e-8
            );
        }
        let updated = app.session.document().clone();
        let dir = std::env::temp_dir().join(Uuid::new_v4().to_string());
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("blind-hole.json");
        let objects = app
            .staged_asset_objects
            .iter()
            .map(|o| (**o).clone())
            .collect::<Vec<_>>();
        mecha_project::save_project_with_assets(&path, &updated, &objects).unwrap();
        let loaded = mecha_project::load_project(&path).unwrap();
        assert_eq!(loaded, updated);
        if independent {
            let mut malicious = serde_json::to_value(&loaded).unwrap();
            malicious["schema_version"] = serde_json::json!(18);
            assert!(mecha_project::deserialize_project(&malicious.to_string()).is_err());
            let mut duplicate = loaded.clone();
            let f = duplicate
                .extrude_features
                .iter_mut()
                .find(|f| f.id == pocket_id)
                .unwrap();
            f.blind_circle_depths[1].entity_id = f.blind_circle_depths[0].entity_id;
            assert!(mecha_project::validate_project(&duplicate).is_err());
        } else {
            let mut legacy = serde_json::to_value(&loaded).unwrap();
            legacy["schema_version"] = serde_json::json!(18);
            assert_eq!(
                mecha_project::deserialize_project(&legacy.to_string()).unwrap(),
                loaded
            );
        }
        let id = loaded
            .extrude_features
            .iter()
            .find(|f| f.id == pocket_id)
            .unwrap()
            .result_geometry_asset_id
            .unwrap();
        let (_, native) = mecha_project::load_project_generated_geometry_brep(&path, id).unwrap();
        NativeTopologyReview::inspect(&loaded, pocket_id, &native, &TruckKernel::new()).unwrap();
        std::fs::remove_dir_all(dir).unwrap();
        // A later thickness reduction would consume the whole floor. No
        // updated asset can be published, not even the newly staged base.
        let mut thin = updated.extrude_features[0].clone();
        thin.distance_m = 0.001;
        app.session
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(thin),
                },
                app.session.revision(),
            )
            .unwrap();
        let invalid = app.session.document().clone();
        let mut service = crate::feature_worker::FeatureRecomputeService::start().unwrap();
        let mut batch =
            crate::feature_worker::FeatureBatch::start(&app.session, base_id, &mut service)
                .unwrap();
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            match batch.poll(&app.session, &mut service) {
                Err(_) => break,
                Ok(false) => {
                    assert!(Instant::now() < deadline);
                    std::thread::sleep(Duration::from_millis(5));
                }
                Ok(true) => panic!("invalid blind hole was evaluated"),
            }
        }
        assert_eq!(app.session.document(), &invalid);
        assert_eq!(
            invalid.generated_geometry_assets,
            updated.generated_geometry_assets
        );
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn verified_face_creates_fixed_datum_and_real_blind_recess() {
        exercise_face_recess(false, false, false);
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn authored_end_cap_keeps_pocket_open_after_thickness_edit() {
        exercise_face_recess(true, false, false);
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn tilted_translated_source_cap_keeps_pocket_open_after_thickness_edit() {
        exercise_face_recess(true, true, false);
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn moving_source_cap_preserves_profile_through_translation_and_rotation() {
        exercise_face_recess(true, true, true);
    }

    #[cfg(feature = "truck-boolean")]
    fn exercise_face_recess(follow: bool, tilted: bool, moving_source: bool) {
        use mecha_application::{
            create_pocket_feature,
            sketch_placement::{
                RigidTransform, resolve_authored_sketch_plane, resolve_sketch_plane,
            },
        };
        use mecha_domain::{AssemblyBody, Transform};
        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        let source_transform = if tilted {
            let a = 0.35_f64;
            Transform {
                position_m: [0.017, -0.011, 0.025],
                rotation_xyzw: [a.sin(), 0., 0., a.cos()],
                scale: [1.; 3],
            }
        } else {
            Transform::identity()
        };
        let native = RigidTransform::from_transform(&source_transform).unwrap();
        let native_to_source = native.inverse();
        let source_component = if tilted {
            let component =
                mecha_domain::Component::placeholder("Independent extrusion datum owner");
            let body = AssemblyBody::new("Datum body", component.id, true);
            let frame =
                mecha_domain::ReferenceFrame::new("Tilted plane", body.id, source_transform);
            let ids = (component.id, frame.id);
            app.session
                .execute_batch(
                    vec![
                        DocumentCommand::AddComponent {
                            component,
                            index: None,
                        },
                        DocumentCommand::AddAssemblyBody { body },
                        DocumentCommand::AddReferenceFrame { frame },
                    ],
                    app.session.revision(),
                )
                .unwrap();
            Some(ids)
        } else {
            None
        };
        let mut profile = Sketch::new("60 x 35 plate", source_component.map(|(_, id)| id));
        let pts = [[0., 0.], [0.06, 0.], [0.06, 0.035], [0., 0.035], [0., 0.]];
        profile.entities.extend(pts.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        let base =
            create_extrude_feature(&profile, "6 mm plate", 0.006, Default::default()).unwrap();
        let base_id = base.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddSketch {
                        sketch: Box::new(profile),
                        index: None,
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(base),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(base_id, true);
        let finish = |app: &mut MechaLabApp, id| {
            let deadline = Instant::now() + Duration::from_secs(30);
            while app
                .session
                .document()
                .extrude_features
                .iter()
                .find(|f| f.id == id)
                .unwrap()
                .state
                != ExtrudeFeatureState::UpToDate
            {
                app.poll_feature_recompute();
                assert!(Instant::now() < deadline, "{}", app.status);
                std::thread::sleep(Duration::from_millis(10));
            }
        };
        finish(&mut app, base_id);
        let asset_id = app
            .session
            .document()
            .extrude_features
            .iter()
            .find(|f| f.id == base_id)
            .unwrap()
            .result_geometry_asset_id
            .unwrap();
        let component = app
            .session
            .document()
            .components
            .iter()
            .find(|c| c.geometry_asset_id == Some(asset_id))
            .unwrap()
            .clone();
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddAssemblyBody {
                        body: AssemblyBody::new("Plate body", component.id, !tilted),
                    },
                    DocumentCommand::SetComponentTransform {
                        component_id: component.id,
                        transform: Transform {
                            position_m: [0.1, -0.02, 0.03],
                            rotation_xyzw: [
                                0.,
                                0.,
                                std::f64::consts::FRAC_1_SQRT_2,
                                std::f64::consts::FRAC_1_SQRT_2,
                            ],
                            scale: [1.; 3],
                        },
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        let placement = RigidTransform::from_transform(
            &app.session
                .document()
                .components
                .iter()
                .find(|c| c.id == component.id)
                .unwrap()
                .transform,
        )
        .unwrap();
        let world_to_source = native_to_source.compose(placement.inverse());
        let world_normal = placement.transform_vector(native.transform_vector([0., 0., 1.]));
        let mut panel = NativeTopologyWorkbench::default();
        panel
            .request(
                &app.session,
                base_id,
                &app.staged_asset_objects,
                None,
                Some(component.id),
            )
            .unwrap();
        wait_for_review(&mut panel, &app.session, &ctx);
        let ready = panel.ready.as_ref().unwrap();
        let top = ready.review.catalog().shells[0]
            .faces
            .iter()
            .position(|f| {
                f.planar_frame.is_some_and(|p| {
                    native_to_source.transform_vector(p.normal_unit)[2] > 0.999
                        && (native_to_source.transform_point(p.origin_m)[2] - 0.006).abs() < 1e-9
                })
            })
            .unwrap();
        let address = topo_address(0, TopologyKind::Face, top).unwrap();
        let reference = ready
            .review
            .reference(app.session.document(), address)
            .unwrap();
        // Real desktop callback adds a fixed datum, not a sketch or mate.
        let before_mate=app.session.document().clone();
        let directions=ready.review.mate_edge_directions(app.session.document(),&reference).unwrap();
        assert_eq!(directions.len(),4);
        let direction=ready.review.reference(app.session.document(),directions[0].address).unwrap();
        let datum=ready.review.preview_edge_oriented_mate(&app.session,&reference,&direction,component.id,FaceMateOptions{inward:true,..Default::default()},false).unwrap();
        let world_x=placement.transform_vector(directions[0].direction_unit);
        for i in 0..3{assert!((datum.world().transform_vector([1.,0.,0.])[i]-world_x[i]).abs()<1e-9);}
        let frame=datum.frame().clone();
        app.create_face_mate_datum(datum.clone());
        let mut expected_mate=before_mate.clone();
        expected_mate.reference_frames.push(frame.clone());
        assert_eq!(app.session.document(),&expected_mate);
        assert!(app.show_assembly_workbench);
        assert_eq!(app.assembly_frame_body_id,Some(frame.body_id));
        assert_eq!(app.selected_component,Some(component.id));
        app.create_face_mate_datum(datum);
        assert_eq!(app.session.document(),&expected_mate);
        app.session.undo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(),&before_mate);
        app.show_assembly_workbench=false;
        // Shared occurrence cannot be interpreted as a one-copy change.
        let mut shared = app.session.document().clone();
        let mut twin = component.clone();
        twin.id = Uuid::new_v4();
        twin.transform.position_m = [0.2, 0.2, 0.];
        let twin_id = twin.id;
        shared.components.push(twin);
        for id in [component.id, twin_id] {
            assert!(
                ready
                    .review
                    .fixed_face_sketch(&shared, &reference, id, true, 0.0002)
                    .is_err()
            );
        }
        let mut no_body = app.session.document().clone();
        no_body.bodies.clear();
        assert!(
            ready
                .review
                .fixed_face_sketch(&no_body, &reference, component.id, true, 0.)
                .is_err()
        );
        assert!(
            ready
                .review
                .fixed_face_sketch(
                    app.session.document(),
                    &reference,
                    component.id,
                    true,
                    f64::NAN
                )
                .is_err()
        );
        let edge = ready
            .review
            .reference(
                app.session.document(),
                topo_address(0, TopologyKind::Edge, 0).unwrap(),
            )
            .unwrap();
        assert!(
            ready
                .review
                .fixed_face_sketch(app.session.document(), &edge, component.id, true, 0.)
                .is_err()
        );
        let (frame, mut sketch) = if follow {
            assert!(
                ready
                    .review
                    .following_cap_sketch(&shared, &reference, component.id, 0.0002)
                    .is_err()
            );
            let bottom = ready.review.catalog().shells[0]
                .faces
                .iter()
                .position(|f| {
                    f.planar_frame.is_some_and(|p| {
                        native_to_source.transform_vector(p.normal_unit)[2] < -0.999
                    })
                })
                .unwrap();
            let bottom_ref = ready
                .review
                .reference(
                    app.session.document(),
                    topo_address(0, TopologyKind::Face, bottom).unwrap(),
                )
                .unwrap();
            assert!(
                ready
                    .review
                    .following_cap_sketch(app.session.document(), &bottom_ref, component.id, 0.0002)
                    .is_err()
            );
            assert!(
                ready
                    .review
                    .following_cap_sketch(app.session.document(), &reference, component.id, 0.)
                    .is_err()
            );
            if moving_source {
                ready
                    .review
                    .following_moving_cap_sketch(
                        app.session.document(),
                        &reference,
                        component.id,
                        0.0002,
                    )
                    .unwrap()
            } else {
                ready
                    .review
                    .following_cap_sketch(app.session.document(), &reference, component.id, 0.0002)
                    .unwrap()
            }
        } else {
            ready
                .review
                .fixed_face_sketch(
                    app.session.document(),
                    &reference,
                    component.id,
                    true,
                    0.0002,
                )
                .unwrap()
        };
        let frame_id = frame.id;
        let sketch_id = sketch.id;
        let local = RigidTransform::from_transform(&frame.transform)
            .unwrap()
            .inverse();
        // Establish exact target-local in-plane location independently of native U/V orientation.
        let corners = [
            [0.012, 0.009],
            [0.024, 0.009],
            [0.024, 0.017],
            [0.012, 0.017],
            [0.012, 0.009],
        ];
        let corners = corners.map(|p| {
            let q = local.transform_point(native.transform_point([p[0], p[1], 0.0062]));
            assert!(q[2].abs() < 1e-9);
            [q[0], q[1]]
        });
        // Create an empty sketch exactly as the UI does; draw the cutter afterward.
        let rev = app.session.revision();
        let before = app.session.document().clone();
        app.create_fixed_face_sketch(rev, frame, sketch.clone());
        assert_eq!(app.sketch_selected_id, Some(sketch_id));
        assert!(app.show_sketch_workbench);
        let after = app.session.document().clone();
        let plane = resolve_sketch_plane(&after, Some(frame_id)).unwrap();
        assert!((world_to_source.transform_point(plane.origin_m)[2] - 0.0062).abs() < 1e-9);
        assert!((world_to_source.transform_vector(plane.normal_unit)[2] + 1.).abs() < 1e-9);
        app.session.undo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &before);
        app.session.redo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &after);
        // A pending draft from an older revision must not create another sketch.
        let (f, s) = ready
            .review
            .fixed_face_sketch(app.session.document(), &reference, component.id, true, 0.)
            .unwrap();
        app.create_fixed_face_sketch(rev, f, s);
        assert_eq!(app.session.document(), &after);
        sketch.entities.extend(corners.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        let pocket = create_pocket_feature(
            &sketch,
            "12 x 8 x 2 mm blind relief",
            0.0022,
            base_id,
            Default::default(),
        )
        .unwrap();
        let pocket_id = pocket.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::UpdateSketch {
                        sketch: Box::new(sketch),
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(pocket),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(pocket_id, true);
        finish(&mut app, pocket_id);
        let check_recess = |app: &MechaLabApp, depth: f64, native_to_source: RigidTransform| {
            let result = app
                .session
                .document()
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap()
                .result_geometry_asset_id
                .unwrap();
            let asset = app
                .session
                .document()
                .generated_geometry_assets
                .iter()
                .find(|a| a.id == result)
                .unwrap();
            let object = app
                .staged_asset_objects
                .iter()
                .find(|o| Some(&o.sha256) == asset.brep_sha256.as_ref())
                .unwrap();
            let review = NativeTopologyReview::inspect(
                app.session.document(),
                pocket_id,
                object,
                &TruckKernel::new(),
            )
            .unwrap();
            let shell = &review.catalog().shells[0];
            for [x, y] in [
                [0.012, 0.009],
                [0.024, 0.009],
                [0.024, 0.017],
                [0.012, 0.017],
            ] {
                for z in [depth, depth - 0.002] {
                    assert!(
                        shell.vertices_m.iter().any(|p| {
                            let q = native_to_source.transform_point(*p);
                            (q[0] - x).abs() < 1e-8
                                && (q[1] - y).abs() < 1e-8
                                && (q[2] - z).abs() < 1e-8
                        }),
                        "missing recess opening/floor vertex at {z}"
                    );
                }
            }
            assert!(
                shell.faces.iter().any(|f| f.wires.len() == 2
                    && f.planar_frame.is_some_and(|p| (native_to_source
                        .transform_point(p.origin_m)[2]
                        - depth)
                        .abs()
                        < 1e-8
                        && native_to_source.transform_vector(p.normal_unit)[2] > 0.999)),
                "top cap must have a hole, not an enclosed void"
            );
        };
        check_recess(&app, 0.006, native_to_source);
        if follow {
            let prior = app.session.document().clone();
            let mut thicker = prior
                .extrude_features
                .iter()
                .find(|f| f.id == base_id)
                .unwrap()
                .clone();
            thicker.distance_m = 0.008;
            app.session
                .execute(
                    DocumentCommand::UpdateExtrudeFeature {
                        feature: Box::new(thicker),
                    },
                    app.session.revision(),
                )
                .unwrap();
            let dirty = app.session.document().clone();
            // A mathematically shifted plane alone is insufficient. Feed the
            // stale 6 mm BREP with the new 8 mm authored intent to the actual
            // geometry worker evaluator; it must refuse before subtraction.
            let prior_asset = prior
                .extrude_features
                .iter()
                .find(|f| f.id == base_id)
                .unwrap()
                .result_geometry_asset_id
                .unwrap();
            let old_asset = prior
                .generated_geometry_assets
                .iter()
                .find(|a| a.id == prior_asset)
                .unwrap();
            let old_native = app
                .staged_asset_objects
                .iter()
                .find(|o| Some(&o.sha256) == old_asset.brep_sha256.as_ref())
                .unwrap();
            let knife = dirty
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap()
                .clone();
            let changed_target = dirty
                .extrude_features
                .iter()
                .find(|f| f.id == base_id)
                .unwrap()
                .clone();
            let source = dirty
                .sketches
                .iter()
                .find(|s| s.id == sketch_id)
                .unwrap()
                .clone();
            let mut local_plane = local.inverse().sketch_plane().to_kernel_frame().unwrap();
            let normal = native.transform_vector([0., 0., 1.]);
            for i in 0..3 {
                local_plane.origin_m[i] += 0.002 * normal[i];
            }
            let snapshot = mecha_application::FeatureEvaluationSnapshot {
                document_revision: app.session.revision(),
                input_fingerprint_sha256: "a".repeat(64),
                feature: knife,
                sketch: source,
                plane: local_plane,
                target_feature: Some(changed_target),
                target_plane: Some(native.sketch_plane().to_kernel_frame().unwrap()),
                target_source_sketch: None,
                target_brep: Some(mecha_application::geometry::SerializedShape {
                    backend_id: mecha_application::geometry::BackendId::new(
                        old_asset.brep_kernel_id.clone().unwrap(),
                    )
                    .unwrap(),
                    backend_version: old_asset.brep_kernel_version.clone().unwrap(),
                    format: old_asset.brep_format.clone().unwrap(),
                    bytes: old_native.bytes.clone(),
                }),
            };
            assert!(matches!(
                mecha_application::evaluate_feature_snapshot(
                    &TruckKernel::new(),
                    snapshot,
                    Default::default(),
                    mecha_application::geometry::TessellationOptions {
                        chordal_deviation_m: 0.0005,
                        angular_deflection_rad: 0.35,
                        max_triangles: 10000
                    }
                ),
                Err(mecha_application::FeatureEvaluationError::InvalidCapSupport)
            ));
            assert_eq!(
                dirty
                    .extrude_features
                    .iter()
                    .find(|f| f.id == pocket_id)
                    .unwrap()
                    .state,
                ExtrudeFeatureState::Stale
            );
            let sketch = dirty.sketches.iter().find(|s| s.id == sketch_id).unwrap();
            let mut changed_profile = dirty.clone();
            changed_profile
                .extrude_features
                .iter_mut()
                .find(|f| f.id == base_id)
                .unwrap()
                .profile_signature_sha256 = "b".repeat(64);
            assert!(resolve_authored_sketch_plane(&changed_profile, sketch).is_err());
            let moved = resolve_authored_sketch_plane(&dirty, sketch).unwrap();
            assert!((world_to_source.transform_point(moved.origin_m)[2] - 0.0082).abs() < 1e-9);
            for i in 0..3 {
                assert!(
                    (moved.origin_m[i] - plane.origin_m[i] - 0.002 * world_normal[i]).abs() < 1e-9
                );
            }
            if let Some((owner, _)) = source_component {
                let mut altered = dirty.clone();
                altered
                    .components
                    .iter_mut()
                    .find(|c| c.id == owner)
                    .unwrap()
                    .transform
                    .position_m[0] += 0.01;
                assert_eq!(
                    resolve_authored_sketch_plane(&altered, sketch).is_ok(),
                    moving_source
                );
                if moving_source {
                    altered
                        .components
                        .iter_mut()
                        .find(|c| c.id == owner)
                        .unwrap()
                        .parent_component_id = Some(component.id);
                    assert!(resolve_authored_sketch_plane(&altered, sketch).is_err());
                }
            }
            // Raw frame, and therefore fixed-datum and assembly users, never moves.
            assert_eq!(resolve_sketch_plane(&dirty, Some(frame_id)).unwrap(), plane);
            assert!(
                ready
                    .review
                    .following_cap_sketch(&dirty, &reference, component.id, 0.0002)
                    .is_err()
            );
            app.request_feature_recompute(base_id, true);
            finish(&mut app, pocket_id);
            check_recess(&app, 0.008, native_to_source);
            let updated = app.session.document().clone();
            assert_eq!(
                resolve_authored_sketch_plane(
                    &updated,
                    updated.sketches.iter().find(|s| s.id == sketch_id).unwrap()
                )
                .unwrap(),
                moved
            );
            app.session.undo(app.session.revision()).unwrap();
            assert_eq!(app.session.document(), &dirty);
            app.session.undo(app.session.revision()).unwrap();
            assert_eq!(app.session.document(), &prior);
            app.session.redo(app.session.revision()).unwrap();
            app.session.redo(app.session.revision()).unwrap();
            assert_eq!(app.session.document(), &updated);
            check_recess(&app, 0.008, native_to_source);
        }
        let dir = std::env::temp_dir().join(Uuid::new_v4().to_string());
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("face-sketch.json");
        let objects = app
            .staged_asset_objects
            .iter()
            .map(|o| (**o).clone())
            .collect::<Vec<_>>();
        mecha_project::save_project_with_assets(&path, app.session.document(), &objects).unwrap();
        let reopened = mecha_project::load_project(&path).unwrap();
        assert_eq!(reopened, *app.session.document());
        assert_eq!(
            resolve_sketch_plane(&reopened, Some(frame_id)).unwrap(),
            plane
        );
        if follow {
            let p = resolve_authored_sketch_plane(
                &reopened,
                reopened
                    .sketches
                    .iter()
                    .find(|s| s.id == sketch_id)
                    .unwrap(),
            )
            .unwrap();
            assert!((world_to_source.transform_point(p.origin_m)[2] - 0.0082).abs() < 1e-9);
            let id = reopened
                .extrude_features
                .iter()
                .find(|f| f.id == pocket_id)
                .unwrap()
                .result_geometry_asset_id
                .unwrap();
            let (_, native) =
                mecha_project::load_project_generated_geometry_brep(&path, id).unwrap();
            NativeTopologyReview::inspect(&reopened, pocket_id, &native, &TruckKernel::new())
                .unwrap();
            if tilted {
                let mut legacy = serde_json::to_value(&reopened).unwrap();
                legacy["schema_version"] = serde_json::json!(17);
                if moving_source {
                    assert!(mecha_project::deserialize_project(&legacy.to_string()).is_err());
                } else {
                    assert_eq!(
                        mecha_project::deserialize_project(&legacy.to_string()).unwrap(),
                        reopened
                    );
                }
            }
            if !tilted {
                // A real v16 global-cap project still loads as the same v17
                // project. A new framed receipt is not invented or accepted
                // under the old version marker.
                let mut legacy = serde_json::to_value(&reopened).unwrap();
                legacy["schema_version"] = serde_json::json!(16);
                assert_eq!(
                    mecha_project::deserialize_project(&legacy.to_string()).unwrap(),
                    reopened
                );
                let i = reopened
                    .sketches
                    .iter()
                    .position(|s| s.id == sketch_id)
                    .unwrap();
                legacy["sketches"][i]["extrusion_cap_support"]["source_plane"] =
                    serde_json::Value::Null;
                assert!(mecha_project::deserialize_project(&legacy.to_string()).is_err());
            }
        }
        if let Some((owner, _)) = source_component {
            let prior = app.session.document().clone();
            let a = 0.22_f64;
            let transform = Transform {
                position_m: [0.013, 0.007, -0.004],
                rotation_xyzw: [0., a.sin(), 0., a.cos()],
                scale: [1.; 3],
            };
            let new_source = RigidTransform::from_transform(&transform)
                .unwrap()
                .compose(native);
            let new_world_to_source = new_source.inverse().compose(placement.inverse());
            app.session
                .execute(
                    DocumentCommand::SetComponentTransform {
                        component_id: owner,
                        transform,
                    },
                    app.session.revision(),
                )
                .unwrap();
            let dirty = app.session.document().clone();
            assert_eq!(
                dirty.generated_geometry_assets,
                prior.generated_geometry_assets
            );
            if !moving_source {
                let mut service = crate::feature_worker::FeatureRecomputeService::start().unwrap();
                assert!(
                    crate::feature_worker::FeatureBatch::start(&app.session, base_id, &mut service)
                        .is_err()
                );
                assert_eq!(app.session.document(), &dirty);
                app.session.undo(app.session.revision()).unwrap();
                assert_eq!(app.session.document(), &prior);
            } else {
                let cutter = dirty.sketches.iter().find(|s| s.id == sketch_id).unwrap();
                let authored = resolve_authored_sketch_plane(&dirty, cutter).unwrap();
                let original = resolve_authored_sketch_plane(
                    &prior,
                    prior.sketches.iter().find(|s| s.id == sketch_id).unwrap(),
                )
                .unwrap();
                let a = new_world_to_source.transform_point(authored.origin_m);
                let b = world_to_source.transform_point(original.origin_m);
                for i in 0..3 {
                    assert!((a[i] - b[i]).abs() < 1e-9);
                }
                assert!((a[2] - 0.0082).abs() < 1e-9);
                for (a, b) in [
                    (authored.x_axis_unit, original.x_axis_unit),
                    (authored.y_axis_unit, original.y_axis_unit),
                    (authored.normal_unit, original.normal_unit),
                ] {
                    let a = new_world_to_source.transform_vector(a);
                    let b = world_to_source.transform_vector(b);
                    for i in 0..3 {
                        assert!((a[i] - b[i]).abs() < 1e-9);
                    }
                }
                let mut nonrigid = dirty.clone();
                nonrigid
                    .components
                    .iter_mut()
                    .find(|c| c.id == owner)
                    .unwrap()
                    .transform
                    .scale[0] = 1.1;
                assert!(resolve_authored_sketch_plane(&nonrigid, cutter).is_err());
                let mut coupled = dirty.clone();
                coupled
                    .components
                    .iter_mut()
                    .find(|c| c.id == owner)
                    .unwrap()
                    .parent_component_id = Some(component.id);
                assert!(resolve_authored_sketch_plane(&coupled, cutter).is_err());
                // Rebuilt intent requires a new native cap; an otherwise valid
                // old 8 mm plate at the old source frame must not be reused.
                let root = dirty
                    .extrude_features
                    .iter()
                    .find(|f| f.id == base_id)
                    .unwrap()
                    .clone();
                let asset = prior
                    .generated_geometry_assets
                    .iter()
                    .find(|a| Some(a.id) == root.result_geometry_asset_id)
                    .unwrap();
                let object = app
                    .staged_asset_objects
                    .iter()
                    .find(|o| Some(&o.sha256) == asset.brep_sha256.as_ref())
                    .unwrap();
                let native_plane = RigidTransform::from_plane(authored)
                    .unwrap()
                    .relative_to(placement)
                    .sketch_plane()
                    .to_kernel_frame()
                    .unwrap();
                let snapshot = mecha_application::FeatureEvaluationSnapshot {
                    document_revision: app.session.revision(),
                    input_fingerprint_sha256: "c".repeat(64),
                    feature: dirty
                        .extrude_features
                        .iter()
                        .find(|f| f.id == pocket_id)
                        .unwrap()
                        .clone(),
                    sketch: cutter.clone(),
                    plane: native_plane,
                    target_feature: Some(root),
                    target_plane: Some(new_source.sketch_plane().to_kernel_frame().unwrap()),
                    target_source_sketch: None,
                    target_brep: Some(mecha_application::geometry::SerializedShape {
                        backend_id: mecha_application::geometry::BackendId::new(
                            asset.brep_kernel_id.clone().unwrap(),
                        )
                        .unwrap(),
                        backend_version: asset.brep_kernel_version.clone().unwrap(),
                        format: asset.brep_format.clone().unwrap(),
                        bytes: object.bytes.clone(),
                    }),
                };
                assert!(matches!(
                    mecha_application::evaluate_feature_snapshot(
                        &TruckKernel::new(),
                        snapshot,
                        Default::default(),
                        mecha_application::geometry::TessellationOptions {
                            chordal_deviation_m: 0.0005,
                            angular_deflection_rad: 0.35,
                            max_triangles: 10000
                        }
                    ),
                    Err(mecha_application::FeatureEvaluationError::InvalidCapSupport)
                ));
                app.request_feature_recompute(base_id, true);
                finish(&mut app, pocket_id);
                check_recess(&app, 0.008, new_source.inverse());
                let updated = app.session.document().clone();
                app.session.undo(app.session.revision()).unwrap();
                assert_eq!(app.session.document(), &dirty);
                app.session.undo(app.session.revision()).unwrap();
                assert_eq!(app.session.document(), &prior);
                app.session.redo(app.session.revision()).unwrap();
                app.session.redo(app.session.revision()).unwrap();
                assert_eq!(app.session.document(), &updated);
                check_recess(&app, 0.008, new_source.inverse());
                let moved_path = dir.join("moved-source.json");
                let objects = app
                    .staged_asset_objects
                    .iter()
                    .map(|o| (**o).clone())
                    .collect::<Vec<_>>();
                mecha_project::save_project_with_assets(&moved_path, &updated, &objects).unwrap();
                let reopened = mecha_project::load_project(&moved_path).unwrap();
                assert_eq!(reopened, updated);
                let final_plane = resolve_authored_sketch_plane(
                    &reopened,
                    reopened
                        .sketches
                        .iter()
                        .find(|s| s.id == sketch_id)
                        .unwrap(),
                )
                .unwrap();
                assert_eq!(final_plane, authored);
                let result = reopened
                    .extrude_features
                    .iter()
                    .find(|f| f.id == pocket_id)
                    .unwrap()
                    .result_geometry_asset_id
                    .unwrap();
                let (_, native) =
                    mecha_project::load_project_generated_geometry_brep(&moved_path, result)
                        .unwrap();
                NativeTopologyReview::inspect(&reopened, pocket_id, &native, &TruckKernel::new())
                    .unwrap();
            }
        }
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn native_workbench_draws_verified_topology_and_discards_stale_worker_results() {
        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        let mut sketch = Sketch::new("Native outline rectangle", None);
        let points = [[0., 0.], [0.1, 0.], [0.1, 0.07], [0., 0.07], [0., 0.]];
        sketch.entities.extend(points.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        let feature =
            create_extrude_feature(&sketch, "Outline box", 0.1, Default::default()).unwrap();
        let feature_id = feature.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddSketch {
                        sketch: Box::new(sketch),
                        index: None,
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(feature),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(feature_id, true);
        let deadline = Instant::now() + Duration::from_secs(20);
        while app.session.document().extrude_features[0].state != ExtrudeFeatureState::UpToDate {
            app.poll_feature_recompute();
            assert!(Instant::now() < deadline, "{}", app.status);
            std::thread::sleep(Duration::from_millis(10));
        }
        let doc = app.session.document().clone();
        let revision = app.session.revision();
        let asset = doc.generated_geometry_assets[0].clone();
        let component = doc
            .components
            .iter()
            .find(|c| c.geometry_asset_id == Some(asset.id))
            .unwrap();
        let mut panel = NativeTopologyWorkbench::default();
        panel
            .request(
                &app.session,
                feature_id,
                &app.staged_asset_objects,
                None,
                Some(component.id),
            )
            .unwrap();
        wait_for_review(&mut panel, &app.session, &ctx);
        let overlay = panel.overlay(&app.session).expect("native face outline");
        assert_eq!(overlay.component_id, component.id);
        assert_eq!(overlay.lines.len(), 4);

        let mesh_object = app
            .staged_asset_objects
            .iter()
            .find(|o| o.sha256 == asset.mesh_sha256)
            .unwrap();
        let mut cache = HashMap::new();
        cache.insert(
            asset.id,
            viewport::ViewportMesh::decode_generated_with_budget(
                &asset,
                &mesh_object.bytes,
                100_000,
            )
            .unwrap(),
        );
        let mut scratch = viewport::ViewportScratch::default();
        scratch.native_topology_overlay = Some(overlay);
        let mut camera = viewport::ViewportCamera::default();
        let mut selection = Some(component.id);
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960., 640.),
                )),
                ..Default::default()
            },
            |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    viewport::draw_with_scratch(
                        ui,
                        &doc,
                        &cache,
                        &mut camera,
                        &mut selection,
                        &mut scratch,
                    );
                });
            },
        );
        assert!(output.shapes.iter().any(|s| matches!(&s.shape, egui::Shape::LineSegment { stroke, .. } if stroke.color == HIGHLIGHT_COLOR)), "native outline line was not submitted");
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            shell: 0,
            kind: TopologyKind::Edge,
            index: 0,
        });
        assert_eq!(panel.overlay(&app.session).unwrap().lines.len(), 1);
        // Drive a genuine viewport pointer press/release at the projected
        // native edge, not a fabricated triangle or picked list index.
        let edge_zero = panel.address.unwrap();
        panel.pick_enabled = true;
        scratch.native_topology_overlay = panel.overlay(&app.session);
        scratch.native_topology_pick_scene = panel.pick_scene(&app.session);
        let mut frame = |events: Vec<egui::Event>,
                         scratch: &mut viewport::ViewportScratch,
                         selection: &mut Option<Uuid>| {
            ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(960., 640.),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| {
                    egui::CentralPanel::default().show(ui, |ui| {
                        viewport::draw_with_scratch(
                            ui,
                            &doc,
                            &cache,
                            &mut camera,
                            selection,
                            scratch,
                        );
                    });
                },
            )
        };
        let mut output = frame(vec![], &mut scratch, &mut selection);
        let point = output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                egui::Shape::LineSegment { points, stroke } if stroke.color == HIGHLIGHT_COLOR => {
                    Some(points[0].lerp(points[1], 0.5))
                }
                _ => None,
            })
            .expect("projected edge outline");
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            index: 1,
            ..edge_zero
        });
        // Start with no component selection: a native click must not
        // silently trigger the ordinary component picker.
        selection = None;
        for pressed in [true, false] {
            let mut output = frame(
                vec![
                    egui::Event::PointerMoved(point),
                    egui::Event::PointerButton {
                        pos: point,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::default(),
                    },
                ],
                &mut scratch,
                &mut selection,
            );
            output.textures_delta.clear();
        }
        let event = scratch
            .native_topology_pick_event
            .take()
            .expect("native viewport click event");
        assert_eq!(event.outcome, PickOutcome::Hit(edge_zero));
        panel.accept_pick(&app.session, event);
        assert_eq!(panel.address, Some(edge_zero));
        assert_eq!(selection, None);
        let old_event = event;
        panel.address = Some(TopologyAddress {
            shell: 0,
            kind: TopologyKind::Vertex,
            index: 0,
        });
        assert_eq!(panel.overlay(&app.session).unwrap().points.len(), 1);
        let vertex_address = panel.address;
        panel.accept_pick(&app.session, old_event);
        assert_eq!(panel.address, vertex_address); // Old pick category is rejected.
        scratch.native_topology_overlay = panel.overlay(&app.session);
        scratch.native_topology_pick_scene = panel.pick_scene(&app.session);
        let mut output = frame(vec![], &mut scratch, &mut selection);
        let point = output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                egui::Shape::Circle(circle) if circle.fill == HIGHLIGHT_COLOR => {
                    Some(circle.center)
                }
                _ => None,
            })
            .expect("projected native vertex");
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            index: 1,
            ..vertex_address.unwrap()
        });
        for pressed in [true, false] {
            let mut output = frame(
                vec![
                    egui::Event::PointerMoved(point),
                    egui::Event::PointerButton {
                        pos: point,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::default(),
                    },
                ],
                &mut scratch,
                &mut selection,
            );
            output.textures_delta.clear();
        }
        let event = scratch
            .native_topology_pick_event
            .take()
            .expect("native vertex click event");
        assert_eq!(event.outcome, PickOutcome::Hit(vertex_address.unwrap()));
        panel.accept_pick(&app.session, event);
        assert_eq!(panel.address, vertex_address);
        assert_eq!(selection, None);
        // Top view projects the two caps over the same pixels. The real
        // viewport must pick the front native cap, not the rear triangle.
        drop(frame);
        camera.set_preset(viewport::CameraPreset::Top);
        let catalog = panel.ready.as_ref().unwrap().review.catalog();
        let top = catalog.shells[0]
            .faces
            .iter()
            .position(|f| {
                f.display_triangles_m
                    .as_ref()
                    .unwrap()
                    .iter()
                    .flatten()
                    .all(|p| (p[2] - 0.1).abs() < 1e-8)
            })
            .unwrap();
        let top_address = topo_address(0, TopologyKind::Face, top).unwrap();
        panel.address = Some(top_address);
        scratch.native_topology_overlay = panel.overlay(&app.session);
        scratch.native_topology_pick_scene = panel.pick_scene(&app.session);
        let mut frame = |events: Vec<egui::Event>,
                         scratch: &mut viewport::ViewportScratch,
                         selection: &mut Option<Uuid>| {
            ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(960., 640.),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| {
                    egui::CentralPanel::default().show(ui, |ui| {
                        viewport::draw_with_scratch(
                            ui,
                            &doc,
                            &cache,
                            &mut camera,
                            selection,
                            scratch,
                        );
                    });
                },
            )
        };
        let mut output = frame(vec![], &mut scratch, &mut selection);
        let positions: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::LineSegment { points, stroke } if stroke.color == HIGHLIGHT_COLOR => {
                    Some(*points)
                }
                _ => None,
            })
            .flatten()
            .collect();
        assert_eq!(positions.len(), 8);
        let center = egui::pos2(
            positions.iter().map(|p| p.x).sum::<f32>() / 8.,
            positions.iter().map(|p| p.y).sum::<f32>() / 8.,
        );
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            index: ((top + 1) % 6) as u32,
            ..top_address
        });
        for pressed in [true, false] {
            let mut output = frame(
                vec![
                    egui::Event::PointerMoved(center),
                    egui::Event::PointerButton {
                        pos: center,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::default(),
                    },
                ],
                &mut scratch,
                &mut selection,
            );
            output.textures_delta.clear();
        }
        let event = scratch
            .native_topology_pick_event
            .take()
            .expect("native face click event");
        assert_eq!(event.outcome, PickOutcome::Hit(top_address));
        panel.accept_pick(&app.session, event);
        assert_eq!(panel.address, Some(top_address));
        assert_eq!(selection, None);
        assert_eq!(app.session.document(), &doc);
        assert_eq!(app.session.revision(), revision);

        let dir = std::env::temp_dir().join(format!("mecha-topology-workbench-{}", Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("outline.json");
        let objects: Vec<_> = app
            .staged_asset_objects
            .iter()
            .map(|o| o.as_ref().clone())
            .collect();
        mecha_project::save_project_with_assets(&path, &doc, &objects).unwrap();
        let reopened =
            DocumentSession::new_clean(mecha_project::load_project(&path).unwrap()).unwrap();
        assert!(panel.overlay(&reopened).is_none()); // Different session.
        panel
            .request(&reopened, feature_id, &[], Some(&path), Some(component.id))
            .unwrap();
        wait_for_review(&mut panel, &reopened, &ctx);
        assert_eq!(panel.overlay(&reopened).unwrap().lines.len(), 4);
        panel.address = Some(TopologyAddress {
            kind: TopologyKind::Edge,
            index: 1,
            shell: 0,
        });
        panel.pick_enabled = true;
        panel.accept_pick(&reopened, old_event);
        assert_eq!(panel.address.unwrap().index, 1); // Old session is rejected.

        assert_eq!(reopened.document(), &doc);
        let mut edited = reopened.document().extrude_features[0].clone();
        edited.distance_m = 0.15;
        let mut reopened = reopened;
        // Start another request, change the feature before accepting the answer.
        panel
            .request(&reopened, feature_id, &[], Some(&path), Some(component.id))
            .unwrap();
        reopened
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(edited),
                },
                reopened.revision(),
            )
            .unwrap();
        wait_for_review(&mut panel, &reopened, &ctx);
        assert!(panel.overlay(&reopened).is_none());
        assert!(panel.ready.is_none());
        assert!(panel.error.as_deref().unwrap().contains("outdated"));
        assert_eq!(mecha_project::load_project(&path).unwrap(), doc);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
