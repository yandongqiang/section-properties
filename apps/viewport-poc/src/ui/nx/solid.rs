//! Solid elements and structured mesh generation (solids & mesh round):
//! create solids by node list, map-mesh a 4-node area into plates, box
//! mesh into hexes, extrude / revolve plates into solids, face pressure
//! loads, solid properties, result contour + table, mesh-quality check
//! and the free-face display.  Dialogs only; the data and the elements
//! live in `viewport_poc::solid` / `structural_analysis`, generation in
//! `EditModel` (`generate_area_mesh`, `generate_box_mesh`,
//! `extrude_plates_to_solids`, `revolve_plates_to_solids`,
//! `mesh_quality`).
//!
//! Mesh-deepening round: *Auto-Mesh Planar Area* is now a free
//! Delaunay triangular mesh of an arbitrary polygon with holes
//! (point/line refinement zones = minimal Domain/Sub-Domain),
//! the Quality dialog assesses triangle plates, shows a
//! minimum-angle histogram, optimises triangle meshes
//! (flips + smoothing) and exports Markdown/CSV, and *Adaptive
//! Mesh Refinement* marks elements by a ZZ-style indicator and
//! refines them conformingly (no hanging nodes). Honest limits:
//! triangles only (no free quad paving), region input is a
//! coordinate table in a working plane (no viewport polygon
//! picking), boundary nodes do not slide during smoothing, wedges
//! are counted only in quality; the box mesh dialog is axis-aligned
//! (general axes exist in the model API).

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use structural_analysis::SolidComponent;
use structural_model::free_mesh::{
    FreeMesh, FreeMeshInput, FreeMeshSettings, RefinementLine, RefinementPoint,
};
use structural_model::mesh_gen::QualityThresholds;
use viewport_poc::app_state::AnalysisStatus;
use viewport_poc::display::solid_component_label;
use viewport_poc::edit_model::{AdaptiveRow, ModelMeshQuality, NodeId};
use viewport_poc::i18n::{tr, trs};
use viewport_poc::plate::{DEFAULT_THICKNESS, PlateKind};
use viewport_poc::properties::MaterialId;
use viewport_poc::selection::{PlateId, SelectionState, SolidId};
use viewport_poc::solid::{SolidFacePressure, SolidIntegration, SolidKind};
use viewport_poc::trf;
use viewport_poc::units::{Quantity, UnitSystem};

use super::super::theme;
use super::p2::{fmt_num, unit_drag};
use super::p7::parse_ids;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SolidTool {
    /// One solid from a node list (4 / 6 / 8 / 10 nodes).
    Create,
    /// Structured quad / triangle mesh between four corner nodes.
    AreaMesh,
    /// Free Delaunay triangular mesh of a polygon with holes.
    FreeMesh,
    /// ZZ-style adaptive marking + conforming refinement.
    Adaptive,
    /// Structured hex mesh of an axis-aligned box.
    BoxMesh,
    /// Extrude / revolve plates into solids.
    Extrude,
    /// Face pressure loads.
    Pressure,
    /// Material / integration of solids.
    Properties,
    /// Solid stresses: contour + centroid table.
    Results,
    /// Mesh-quality report (plates + solids).
    Quality,
    /// Toggle the free-face display.
    FreeFace,
}

impl SolidTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [SolidTool; 11] = [
        SolidTool::Create,
        SolidTool::AreaMesh,
        SolidTool::FreeMesh,
        SolidTool::Adaptive,
        SolidTool::BoxMesh,
        SolidTool::Extrude,
        SolidTool::Pressure,
        SolidTool::Properties,
        SolidTool::Results,
        SolidTool::Quality,
        SolidTool::FreeFace,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            SolidTool::Create => "Create Solid Elements",
            SolidTool::AreaMesh => "Map-Mesh 4-Node Area",
            SolidTool::FreeMesh => "Auto-Mesh Planar Area",
            SolidTool::Adaptive => "Adaptive Mesh Refinement",
            SolidTool::BoxMesh => "Solid Box Mesh",
            SolidTool::Extrude => "Extrude Plate to Solid",
            SolidTool::Pressure => "Assign Solid Face Pressure",
            SolidTool::Properties => "Solid Properties",
            SolidTool::Results => "Solid Stresses",
            SolidTool::Quality => "Mesh Quality Check",
            SolidTool::FreeFace => "Display Free Face",
        }
    }
}

#[derive(Debug, Clone)]
pub struct SolidDraft {
    pub tool: SolidTool,
    /// Solid numbers (Pressure / Properties); empty = selected, else all.
    pub ids_text: String,
    /// Node numbers of the new solid (Create).
    pub nodes_text: String,
    /// Four corner node numbers (AreaMesh).
    pub corners_text: String,
    /// Plate numbers (Extrude); empty = selected plates.
    pub plates_text: String,
    pub material: Option<MaterialId>,
    pub integration: SolidIntegration,
    pub case: u32,
    /// Face pressure (positive into the solid).
    pub p: f64,
    /// Face index within the solid kind's face list.
    pub face: u32,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    /// Geometric grading ratios (1 = uniform); u / v for the area mesh.
    pub bias: [f64; 3],
    pub thickness: f64,
    pub plate_kind: PlateKind,
    pub triangles: bool,
    pub origin: [f64; 3],
    /// Box sizes Lx / Ly / Lz (axis-aligned).
    pub size: [f64; 3],
    /// Extrude: total sweep vector and layer count.
    pub step: [f64; 3],
    pub layers: usize,
    /// Extrude mode: false = extrude along `step`, true = revolve.
    pub revolve: bool,
    pub axis_point: [f64; 3],
    pub axis_dir: [f64; 3],
    pub angle_deg: f64,
    pub divisions: usize,
    pub component: SolidComponent,
    /// Last mesh-quality report (Quality dialog).
    pub report: Option<ModelMeshQuality>,
    /// Edited quality thresholds (Quality dialog; persisted in the
    /// project file's views block, defaults not written).
    pub thresholds: QualityThresholds,
    // ── Free mesh / adaptive (mesh-deepening round) ──
    /// Outer polygon, one `x, y` per line (working-plane coords).
    pub polygon_text: String,
    /// Holes: rings of `x, y` lines separated by a blank line.
    pub holes_text: String,
    /// Refinement points, one `x, y, size, radius` per line.
    pub refine_points_text: String,
    /// Refinement lines, one `x1, y1, x2, y2, size, radius` per line.
    pub refine_lines_text: String,
    /// Working plane: 0 = XY, 1 = XZ, 2 = YZ.
    pub plane: usize,
    /// Working-plane offset along its normal.
    pub plane_offset: f64,
    /// Free-mesh / adaptive settings (persisted in views block).
    pub mesh_settings: FreeMeshSettings,
    /// Last preview mesh (FreeMesh dialog).
    pub preview: Option<FreeMesh>,
    /// Adaptive indicator rows (Adaptive dialog).
    pub adaptive_rows: Vec<AdaptiveRow>,
    /// Report export path (Quality / Adaptive dialogs).
    pub report_path: String,
    /// Status message (optimise / refine / export outcome).
    pub message: Option<String>,
    pub error: Option<String>,
}

impl SolidDraft {
    fn new(tool: SolidTool, case: u32, component: SolidComponent) -> Self {
        SolidDraft {
            tool,
            ids_text: String::new(),
            nodes_text: String::new(),
            corners_text: String::new(),
            plates_text: String::new(),
            material: None,
            integration: SolidIntegration::Full,
            case,
            p: 10_000.0,
            face: 0,
            nx: 4,
            ny: 2,
            nz: 2,
            bias: [1.0, 1.0, 1.0],
            thickness: DEFAULT_THICKNESS,
            plate_kind: PlateKind::Thin,
            triangles: false,
            origin: [0.0, 0.0, 0.0],
            size: [2.0, 0.5, 0.5],
            step: [0.0, 0.0, 0.5],
            layers: 2,
            revolve: false,
            axis_point: [0.0, 0.0, 0.0],
            axis_dir: [0.0, 0.0, 1.0],
            angle_deg: 90.0,
            divisions: 8,
            component,
            report: None,
            thresholds: QualityThresholds::default(),
            polygon_text: "0, 0\n4, 0\n4, 3\n0, 3".into(),
            holes_text: String::new(),
            refine_points_text: String::new(),
            refine_lines_text: String::new(),
            plane: 0,
            plane_offset: 0.0,
            mesh_settings: FreeMeshSettings::default(),
            preview: None,
            adaptive_rows: Vec::new(),
            report_path: "mesh-quality.md".into(),
            message: None,
            error: None,
        }
    }
}

#[derive(Default)]
pub struct SolidState {
    pub draft: Option<SolidDraft>,
}

/// Parse `x, y` lines into a ring (blank lines and `#` comments
/// skipped). Errors name the offending line.
fn parse_ring(text: &str) -> Result<Vec<[f64; 2]>, String> {
    let mut out = Vec::new();
    for (i, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let parts: Vec<&str> = line
            .split([',', ' ', '\t'])
            .filter(|s| !s.is_empty())
            .collect();
        if parts.len() != 2 {
            return Err(trf!(
                "line {}: expected \"x, y\"",
                "第 {} 行：应为 \"x, y\"",
                i + 1
            ));
        }
        let x: f64 = parts[0]
            .parse()
            .map_err(|_| trf!("line {}: bad number", "第 {} 行：数字无效", i + 1))?;
        let y: f64 = parts[1]
            .parse()
            .map_err(|_| trf!("line {}: bad number", "第 {} 行：数字无效", i + 1))?;
        out.push([x, y]);
    }
    Ok(out)
}

/// Parse hole rings: `x, y` lines, rings separated by a blank line.
fn parse_holes(text: &str) -> Result<Vec<Vec<[f64; 2]>>, String> {
    let mut holes = Vec::new();
    for chunk in text.split("\n\n") {
        if chunk.trim().is_empty() {
            continue;
        }
        holes.push(parse_ring(chunk)?);
    }
    Ok(holes)
}

fn parse_numbers(line: &str, count: usize, lineno: usize) -> Result<Vec<f64>, String> {
    let parts: Vec<&str> = line
        .split([',', ' ', '\t'])
        .filter(|s| !s.is_empty())
        .collect();
    if parts.len() != count {
        return Err(trf!(
            "line {}: expected {} numbers",
            "第 {} 行：应为 {} 个数字",
            lineno,
            count
        ));
    }
    parts
        .iter()
        .map(|p| {
            p.parse::<f64>()
                .map_err(|_| trf!("line {}: bad number", "第 {} 行：数字无效", lineno))
        })
        .collect()
}

/// Build the free-mesh input from the draft's coordinate tables.
fn free_mesh_input(d: &SolidDraft) -> Result<FreeMeshInput, String> {
    let outer = parse_ring(&d.polygon_text)?;
    let holes = parse_holes(&d.holes_text)?;
    let mut refinement_points = Vec::new();
    for (i, line) in d.refine_points_text.lines().enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let v = parse_numbers(line, 4, i + 1)?;
        refinement_points.push(RefinementPoint {
            at: [v[0], v[1]],
            size: v[2],
            radius: v[3],
        });
    }
    let mut refinement_lines = Vec::new();
    for (i, line) in d.refine_lines_text.lines().enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let v = parse_numbers(line, 6, i + 1)?;
        refinement_lines.push(RefinementLine {
            a: [v[0], v[1]],
            b: [v[2], v[3]],
            size: v[4],
            radius: v[5],
        });
    }
    Ok(FreeMeshInput {
        outer,
        holes,
        refinement_points,
        refinement_lines,
    })
}

/// Working plane `(origin, u, v)` for the draft's plane choice.
fn working_plane(d: &SolidDraft) -> ([f64; 3], [f64; 3], [f64; 3]) {
    match d.plane {
        1 => ([0.0, d.plane_offset, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        2 => ([d.plane_offset, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        _ => ([0.0, 0.0, d.plane_offset], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    }
}

impl ViewportApp {
    pub(crate) fn open_solid_tool(&mut self, tool: SolidTool) {
        if tool == SolidTool::FreeFace {
            self.solid_display.free_faces = !self.solid_display.free_faces;
            return;
        }
        let case = self.project.model.as_ref().map_or(0, |m| m.active_case().0);
        let component = self
            .solid_display
            .contour
            .unwrap_or(SolidComponent::VonMises);
        match self.solids_ui.draft.as_mut() {
            Some(d) => {
                d.tool = tool;
                d.case = case;
                d.error = None;
            }
            None => self.solids_ui.draft = Some(SolidDraft::new(tool, case, component)),
        }
        if tool == SolidTool::Quality {
            // Thresholds come from the project file (views block).
            if let Some(d) = self.solids_ui.draft.as_mut() {
                d.thresholds = self.snapview.named.mesh_quality;
            }
            self.refresh_mesh_quality();
        }
        if matches!(tool, SolidTool::FreeMesh | SolidTool::Adaptive)
            && let Some(d) = self.solids_ui.draft.as_mut()
        {
            d.mesh_settings = self.snapview.named.free_mesh;
            d.message = None;
        }
        if tool == SolidTool::Adaptive {
            self.refresh_adaptive();
        }
    }

    /// Recompute adaptive indicator rows from the current result.
    fn refresh_adaptive(&mut self) {
        let fraction = self
            .solids_ui
            .draft
            .as_ref()
            .map_or(0.3, |d| d.mesh_settings.adaptive_fraction);
        let rows = match (self.project.model.as_ref(), self.analysis_result()) {
            (Some(m), Some(r)) if self.project.analysis_status() == AnalysisStatus::Current => m
                .adaptive_indicators(&r.shell_results, fraction)
                .unwrap_or_default(),
            _ => Vec::new(),
        };
        if let Some(d) = self.solids_ui.draft.as_mut() {
            d.adaptive_rows = rows;
        }
    }

    fn refresh_mesh_quality(&mut self) {
        let th = self
            .solids_ui
            .draft
            .as_ref()
            .map_or_else(QualityThresholds::default, |d| d.thresholds);
        let report = self
            .project
            .model
            .as_ref()
            .map(|m| m.mesh_quality_with(20, th));
        if let Some(d) = self.solids_ui.draft.as_mut() {
            d.report = report;
        }
    }

    /// Solid numbers addressed by an ID list (empty = the selected
    /// solids, or all solids when nothing is selected).
    fn solid_targets(&self, text: &str) -> Result<Vec<u32>, String> {
        let m = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let all: Vec<u32> = m.solids().solids.iter().map(|s| s.id).collect();
        if text.trim().is_empty() {
            let sel: Vec<u32> = self
                .selected
                .solids()
                .iter()
                .map(|s| s.0)
                .filter(|id| all.contains(id))
                .collect();
            return Ok(if sel.is_empty() { all } else { sel });
        }
        let ids = parse_ids(text)?;
        if let Some(bad) = ids.iter().find(|i| !all.contains(i)) {
            return Err(trf!("solid {} does not exist", "实体单元 {} 不存在", bad));
        }
        Ok(ids)
    }

    /// Plate numbers addressed by an ID list (empty = selected plates).
    fn extrude_plate_targets(&self, text: &str) -> Result<Vec<u32>, String> {
        let m = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let all: Vec<u32> = m.plates().plates.iter().map(|p| p.id).collect();
        if text.trim().is_empty() {
            let sel: Vec<u32> = self
                .selected
                .plates()
                .iter()
                .map(|p| p.0)
                .filter(|id| all.contains(id))
                .collect();
            if sel.is_empty() {
                return Err(
                    tr("no plates selected — enter plate numbers or select plates first")
                        .to_string(),
                );
            }
            return Ok(sel);
        }
        let ids = parse_ids(text)?;
        if let Some(bad) = ids.iter().find(|i| !all.contains(i)) {
            return Err(trf!("plate {} does not exist", "板单元 {} 不存在", bad));
        }
        Ok(ids)
    }

    fn apply_solid_draft(&mut self, d: &SolidDraft, delete: bool) -> Result<(), String> {
        let d2 = d.clone();
        let mat = d.material.map(|x| x.0);
        let ok = match d.tool {
            SolidTool::Create => {
                let ids = parse_ids(&d.nodes_text)?;
                let kind = SolidKind::from_node_count(ids.len()).ok_or_else(|| {
                    tr("a solid needs 4 (tet), 6 (wedge), 8 (hex) or 10 (tet10) nodes").to_string()
                })?;
                let nodes: Vec<NodeId> = ids.iter().map(|i| NodeId(*i)).collect();
                let label = trf!(
                    "Solid element created: {} ({} nodes)",
                    "已创建实体单元：{}（{} 个节点）",
                    trs(kind.label()),
                    ids.len()
                );
                let ok = self.commit_prop(label.clone(), |m| {
                    let id = m.add_solid(&nodes)?;
                    if mat.is_some() || d2.integration != SolidIntegration::Full {
                        m.edit_solids(|sd| {
                            if let Some(s) = sd.solids.iter_mut().find(|s| s.id == id) {
                                s.material = mat;
                                s.integration = d2.integration;
                            }
                        })?;
                    }
                    Ok(())
                });
                ok
            }
            SolidTool::AreaMesh => {
                let ids = parse_ids(&d.corners_text)?;
                if ids.len() != 4 {
                    return Err(
                        tr("enter exactly 4 corner node numbers, counter-clockwise").to_string()
                    );
                }
                let corners = [
                    NodeId(ids[0]),
                    NodeId(ids[1]),
                    NodeId(ids[2]),
                    NodeId(ids[3]),
                ];
                let n = d.nx.saturating_mul(d.ny) * if d.triangles { 2 } else { 1 };
                let label = trf!(
                    "Map-mesh area: {} plates ({} × {})",
                    "映射网格区域：{} 个板单元（{} × {}）",
                    n,
                    d.nx,
                    d.ny
                );
                let ok = self.commit_prop(label.clone(), |m| {
                    m.generate_area_mesh(
                        corners,
                        d2.nx,
                        d2.ny,
                        d2.bias[0],
                        d2.bias[1],
                        d2.thickness,
                        d2.plate_kind,
                        mat,
                        d2.triangles,
                    )
                    .map(|_| ())
                });
                ok
            }
            SolidTool::BoxMesh => {
                if d.size.iter().any(|v| !v.is_finite() || *v <= 0.0) {
                    return Err(tr("box sizes Lx / Ly / Lz must be positive").to_string());
                }
                let n = d.nx.saturating_mul(d.ny).saturating_mul(d.nz);
                let label = trf!(
                    "Solid box mesh: {} hex elements ({} × {} × {})",
                    "实体长方体网格：{} 个六面体单元（{} × {} × {}）",
                    n,
                    d.nx,
                    d.ny,
                    d.nz
                );
                let axes = [
                    [d.size[0], 0.0, 0.0],
                    [0.0, d.size[1], 0.0],
                    [0.0, 0.0, d.size[2]],
                ];
                let ok = self.commit_prop(label.clone(), |m| {
                    m.generate_box_mesh(
                        d2.origin,
                        axes,
                        [d2.nx, d2.ny, d2.nz],
                        d2.bias,
                        mat,
                        d2.integration,
                    )
                    .map(|_| ())
                });
                ok
            }
            SolidTool::Extrude => {
                let plates = self.extrude_plate_targets(&d.plates_text)?;
                let steps = if d.revolve { d.divisions } else { d.layers };
                let label = if d.revolve {
                    trf!(
                        "Revolve plates to solids: {} plates × {} divisions",
                        "板旋转成实体：{} 个板单元 × {} 等分",
                        plates.len(),
                        steps
                    )
                } else {
                    trf!(
                        "Extrude plates to solids: {} plates × {} layers",
                        "板拉伸成实体：{} 个板单元 × {} 层",
                        plates.len(),
                        steps
                    )
                };
                let ok = self.commit_prop(label.clone(), |m| {
                    if d2.revolve {
                        m.revolve_plates_to_solids(
                            &plates,
                            d2.axis_point,
                            d2.axis_dir,
                            d2.angle_deg,
                            d2.divisions,
                            mat,
                            d2.integration,
                        )
                    } else {
                        m.extrude_plates_to_solids(&plates, d2.step, d2.layers, mat, d2.integration)
                    }
                    .map(|_| ())
                });
                ok
            }
            SolidTool::Pressure => {
                let ids = self.solid_targets(&d.ids_text)?;
                if ids.is_empty() {
                    return Err(tr("no solid elements").to_string());
                }
                if let Some(m) = self.project.model.as_ref() {
                    for id in &ids {
                        if let Some(s) = m.solids().solid(*id)
                            && d.face as usize >= s.kind.faces().len()
                        {
                            return Err(trf!(
                                "solid {} ({}) has {} faces (0–{}); face {} is out of range",
                                "实体单元 {}（{}）共 {} 个面（0–{}）；面 {} 超出范围",
                                id,
                                trs(s.kind.label()),
                                s.kind.faces().len(),
                                s.kind.faces().len() - 1,
                                d.face
                            ));
                        }
                    }
                }
                let label = if delete {
                    trf!(
                        "Solid face pressure deleted: {} solids, face {}",
                        "已删除实体面压力：{} 个实体单元，面 {}",
                        ids.len(),
                        d.face
                    )
                } else {
                    trf!(
                        "Solid face pressure: {} solids, face {}",
                        "实体面压力：{} 个实体单元，面 {}",
                        ids.len(),
                        d.face
                    )
                };
                let ok = self.commit_prop(label.clone(), |m| {
                    m.edit_solids(|sd| {
                        sd.pressures.retain(|l| {
                            !(l.case == d2.case && l.face == d2.face && ids.contains(&l.solid))
                        });
                        if !delete {
                            for id in &ids {
                                sd.pressures.push(SolidFacePressure {
                                    solid: *id,
                                    face: d2.face,
                                    case: d2.case,
                                    p: d2.p,
                                });
                            }
                        }
                    })
                });
                ok
            }
            SolidTool::Properties => {
                let ids = self.solid_targets(&d.ids_text)?;
                if ids.is_empty() {
                    return Err(tr("no solid elements").to_string());
                }
                let label = trf!(
                    "Solid properties: {} solids",
                    "实体单元属性：{} 个实体单元",
                    ids.len()
                );
                let ok = self.commit_prop(label.clone(), |m| {
                    m.edit_solids(|sd| {
                        for s in sd.solids.iter_mut().filter(|s| ids.contains(&s.id)) {
                            s.material = mat;
                            s.integration = d2.integration;
                        }
                    })
                });
                ok
            }
            SolidTool::FreeMesh => {
                let input = free_mesh_input(d)?;
                let (origin, u, v) = working_plane(d);
                // Preview first for the label / error surface; the
                // commit regenerates deterministically (same input).
                let mesh =
                    structural_model::free_mesh::generate_free_mesh(&input, &d.mesh_settings)
                        .map_err(|e| e.to_string())?;
                let label = trf!(
                    "Auto-mesh planar area: {} triangle plates, {} nodes",
                    "平面区域自动网格：{} 个三角形板单元，{} 个节点",
                    mesh.stats.elements,
                    mesh.stats.nodes
                );
                self.commit_prop(label, |m| {
                    m.generate_free_mesh_plates(
                        origin,
                        u,
                        v,
                        &input,
                        &d2.mesh_settings,
                        d2.thickness,
                        d2.plate_kind,
                        mat,
                    )
                    .map(|_| ())
                })
            }
            SolidTool::Results | SolidTool::Quality | SolidTool::Adaptive | SolidTool::FreeFace => {
                return Ok(());
            }
        };
        if ok {
            Ok(())
        } else {
            Err(tr("invalid input — see messages").to_string())
        }
    }
}

fn reset_btn(ui: &mut egui::Ui, differs: bool) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr("Reset to the default"))
        .clicked()
}

fn material_row(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    ui.label(tr("Material"));
    let cur = d
        .material
        .and_then(|id| m.materials().iter().find(|x| x.id == id))
        .map(|x| x.name.clone());
    egui::ComboBox::from_id_salt("solid_mat")
        .selected_text(cur.unwrap_or_else(|| tr("(default)").to_string()))
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut d.material, None, tr("(default)"));
            for x in m.materials() {
                ui.selectable_value(&mut d.material, Some(x.id), &x.name);
            }
        });
    if reset_btn(ui, d.material.is_some()) {
        d.material = None;
    }
    ui.end_row();
}

fn integration_row(ui: &mut egui::Ui, d: &mut SolidDraft) {
    ui.label(tr("Integration"));
    egui::ComboBox::from_id_salt("solid_integration")
        .selected_text(trs(d.integration.label()))
        .show_ui(ui, |ui| {
            for k in SolidIntegration::ALL {
                ui.selectable_value(&mut d.integration, k, trs(k.label()));
            }
        });
    if reset_btn(ui, d.integration != SolidIntegration::Full) {
        d.integration = SolidIntegration::Full;
    }
    ui.end_row();
}

fn case_row(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    ui.label(tr("Load case"));
    let name = m
        .load_cases()
        .iter()
        .find(|c| c.id.0 == d.case)
        .map(|c| c.name.clone())
        .unwrap_or_default();
    egui::ComboBox::from_id_salt("solid_case")
        .selected_text(name)
        .show_ui(ui, |ui| {
            for c in m.load_cases() {
                ui.selectable_value(&mut d.case, c.id.0, &c.name);
            }
        });
    ui.label("");
    ui.end_row();
}

/// Label + three length drags (X / Y / Z) + reset, inside a 3-column grid.
fn vec3_row(
    ui: &mut egui::Ui,
    label: &str,
    v: &mut [f64; 3],
    default: [f64; 3],
    units: UnitSystem,
) {
    ui.label(trs(label));
    ui.horizontal(|ui| {
        for c in v.iter_mut() {
            ui.add_sized(
                egui::vec2(84.0, 18.0),
                unit_drag(c, units, Quantity::Length).speed(0.01 * units.factor(Quantity::Length)),
            );
        }
    });
    if reset_btn(ui, *v != default) {
        *v = default;
    }
    ui.end_row();
}

fn count_row(ui: &mut egui::Ui, label: &str, v: &mut usize, default: usize, max: usize) {
    ui.label(trs(label));
    ui.add(egui::DragValue::new(v).range(1..=max).speed(0.2));
    if reset_btn(ui, *v != default) {
        *v = default;
    }
    ui.end_row();
}

fn bias_row(ui: &mut egui::Ui, label: &str, v: &mut f64) {
    ui.label(trs(label));
    ui.add(
        egui::DragValue::new(v)
            .range(0.05..=20.0)
            .speed(0.01)
            .max_decimals(3),
    );
    if reset_btn(ui, *v != 1.0) {
        *v = 1.0;
    }
    ui.end_row();
}

fn solid_ids_row(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp) {
    let n = app
        .project
        .model
        .as_ref()
        .map_or(0, |m| m.solids().solids.len());
    ui.label(tr("Solids"));
    ui.add(
        egui::TextEdit::singleline(&mut d.ids_text)
            .desired_width(180.0)
            .hint_text(tr("empty = selected solids, else all")),
    );
    ui.label(theme::small(trf!(
        "{} solids in the model, {} selected",
        "模型中共 {} 个实体单元，已选 {} 个",
        n,
        app.selected.solid_count()
    )));
    ui.end_row();
}

fn default_material_note(ui: &mut egui::Ui) {
    ui.label(theme::small(tr(
        "Default material (none assigned): E = 200 GPa, ν = 0.25, ρ = 7850 kg/m³. Reduced integration is hourglass-stabilised (partial); full integration is the safe default.",
    )));
}

fn create_ui(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp) {
    egui::Grid::new("solid_create")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Nodes"));
            ui.add(
                egui::TextEdit::singleline(&mut d.nodes_text)
                    .desired_width(220.0)
                    .hint_text(tr("4, 6, 8 or 10 node numbers")),
            );
            let kind = parse_ids(&d.nodes_text)
                .ok()
                .and_then(|ids| SolidKind::from_node_count(ids.len()));
            ui.label(theme::small(match kind {
                Some(k) => trs(k.label()).to_string(),
                None => tr("kind follows the node count").to_string(),
            }));
            ui.end_row();
            material_row(ui, d, app);
            integration_row(ui, d);
        });
    ui.label(theme::small(tr(
        "Node order: hex = bottom quad counter-clockwise from above, then the top quad; wedge = bottom triangle, then the top; tet = base triangle counter-clockwise from the apex side, apex last; tet10 adds the six mid-edge nodes. For a whole block use Solid Box Mesh instead.",
    )));
    default_material_note(ui);
}

fn area_mesh_ui(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp, units: UnitSystem) {
    egui::Grid::new("solid_area")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Corner nodes"));
            ui.add(
                egui::TextEdit::singleline(&mut d.corners_text)
                    .desired_width(220.0)
                    .hint_text(tr("4 node numbers, counter-clockwise")),
            );
            ui.label("");
            ui.end_row();
            count_row(ui, "Divisions u (nx)", &mut d.nx, 4, 500);
            count_row(ui, "Divisions v (ny)", &mut d.ny, 2, 500);
            bias_row(ui, "Bias u", &mut d.bias[0]);
            bias_row(ui, "Bias v", &mut d.bias[1]);
            ui.label(tr("Thickness"));
            ui.add(
                unit_drag(&mut d.thickness, units, Quantity::Length)
                    .speed(0.001 * units.factor(Quantity::Length))
                    .range(1e-6..=100.0),
            );
            if reset_btn(ui, d.thickness != DEFAULT_THICKNESS) {
                d.thickness = DEFAULT_THICKNESS;
            }
            ui.end_row();
            ui.label(tr("Plate type"));
            egui::ComboBox::from_id_salt("solid_plate_kind")
                .selected_text(trs(d.plate_kind.label()))
                .show_ui(ui, |ui| {
                    for k in PlateKind::ALL {
                        ui.selectable_value(&mut d.plate_kind, k, trs(k.label()));
                    }
                });
            if reset_btn(ui, d.plate_kind != PlateKind::Thin) {
                d.plate_kind = PlateKind::Thin;
            }
            ui.end_row();
            material_row(ui, d, app);
            ui.label(tr("Triangles"));
            ui.checkbox(&mut d.triangles, tr("Split quads into triangles"));
            ui.label("");
            ui.end_row();
        });
    let plates = d.nx.saturating_mul(d.ny) * if d.triangles { 2 } else { 1 };
    let nodes = (d.nx + 1).saturating_mul(d.ny + 1);
    ui.label(theme::small(trf!(
        "Preview: {} plates on a {} × {} grid ({} grid points; existing nodes at grid positions are reused)",
        "预览：{} 个板单元，{} × {} 网格（{} 个网格点；与既有节点重合处复用）",
        plates,
        d.nx,
        d.ny,
        nodes
    )));
    ui.label(theme::small(tr(
        "Structured map-mesh (bilinear interpolation between the four corners, bias = geometric grading ratio, 1 = uniform). For arbitrary polygons with holes use Auto-Mesh Planar Area (free Delaunay triangles).",
    )));
}

fn box_mesh_ui(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp, units: UnitSystem) {
    egui::Grid::new("solid_box")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            vec3_row(ui, "Origin", &mut d.origin, [0.0, 0.0, 0.0], units);
            vec3_row(ui, "Size Lx / Ly / Lz", &mut d.size, [2.0, 0.5, 0.5], units);
            count_row(ui, "Divisions x (nx)", &mut d.nx, 4, 500);
            count_row(ui, "Divisions y (ny)", &mut d.ny, 2, 500);
            count_row(ui, "Divisions z (nz)", &mut d.nz, 2, 500);
            bias_row(ui, "Bias x", &mut d.bias[0]);
            bias_row(ui, "Bias y", &mut d.bias[1]);
            bias_row(ui, "Bias z", &mut d.bias[2]);
            material_row(ui, d, app);
            integration_row(ui, d);
        });
    let solids = d.nx.saturating_mul(d.ny).saturating_mul(d.nz);
    let nodes = (d.nx + 1).saturating_mul(d.ny + 1).saturating_mul(d.nz + 1);
    ui.label(theme::small(trf!(
        "Preview: {} hex elements, {} grid points (existing nodes at grid positions are reused)",
        "预览：{} 个六面体单元，{} 个网格点（与既有节点重合处复用）",
        solids,
        nodes
    )));
    ui.label(theme::small(tr(
        "Axis-aligned box only in this dialog (general axis vectors exist in the model API); bias = geometric grading ratio per axis, 1 = uniform.",
    )));
    default_material_note(ui);
}

fn extrude_ui(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp, units: UnitSystem) {
    let n_plates = app
        .project
        .model
        .as_ref()
        .map_or(0, |m| m.plates().plates.len());
    egui::Grid::new("solid_extrude")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Plates"));
            ui.add(
                egui::TextEdit::singleline(&mut d.plates_text)
                    .desired_width(180.0)
                    .hint_text(tr("empty = selected plates")),
            );
            ui.label(theme::small(trf!(
                "{} plates in the model, {} selected",
                "模型中共 {} 个板单元，已选 {} 个",
                n_plates,
                app.selected.plate_count()
            )));
            ui.end_row();
            ui.label(tr("Mode"));
            ui.horizontal(|ui| {
                ui.radio_value(&mut d.revolve, false, tr("Extrude"));
                ui.radio_value(&mut d.revolve, true, tr("Revolve"));
            });
            ui.label("");
            ui.end_row();
            if d.revolve {
                vec3_row(ui, "Axis point", &mut d.axis_point, [0.0, 0.0, 0.0], units);
                ui.label(tr("Axis direction"));
                ui.horizontal(|ui| {
                    for c in d.axis_dir.iter_mut() {
                        ui.add_sized(
                            egui::vec2(84.0, 18.0),
                            egui::DragValue::new(c).speed(0.05).max_decimals(3),
                        );
                    }
                });
                if reset_btn(ui, d.axis_dir != [0.0, 0.0, 1.0]) {
                    d.axis_dir = [0.0, 0.0, 1.0];
                }
                ui.end_row();
                ui.label(tr("Angle (deg)"));
                ui.add(
                    egui::DragValue::new(&mut d.angle_deg)
                        .range(-360.0..=360.0)
                        .speed(1.0),
                );
                if reset_btn(ui, d.angle_deg != 90.0) {
                    d.angle_deg = 90.0;
                }
                ui.end_row();
                count_row(ui, "Divisions", &mut d.divisions, 8, 1000);
            } else {
                vec3_row(ui, "Step (total)", &mut d.step, [0.0, 0.0, 0.5], units);
                count_row(ui, "Layers", &mut d.layers, 2, 1000);
            }
            material_row(ui, d, app);
            integration_row(ui, d);
        });
    let plates = if d.plates_text.trim().is_empty() {
        app.selected.plate_count()
    } else {
        parse_ids(&d.plates_text).map_or(0, |v| v.len())
    };
    let steps = if d.revolve { d.divisions } else { d.layers };
    ui.label(theme::small(trf!(
        "Preview: {} plates × {} steps = {} solids (quads become hexes, triangles wedges; the plates stay)",
        "预览：{} 个板单元 × {} 步 = {} 个实体单元（四边形→六面体，三角形→楔形体；原板保留）",
        plates,
        steps,
        plates.saturating_mul(steps)
    )));
    default_material_note(ui);
}

fn pressure_ui(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp, units: UnitSystem) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    egui::Grid::new("solid_press")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            solid_ids_row(ui, d, app);
            ui.label(tr("Face"));
            ui.add(egui::DragValue::new(&mut d.face).range(0..=5).speed(0.1));
            ui.label(theme::small(tr(
                "hex 0–5, wedge 0–4, tet 0–3 (face i is opposite corner i)",
            )));
            ui.end_row();
            case_row(ui, d, app);
            ui.label(tr("Pressure"));
            ui.add(
                unit_drag(&mut d.p, units, Quantity::Stress)
                    .speed(10.0 * units.factor(Quantity::Stress)),
            );
            if reset_btn(ui, d.p != 10_000.0) {
                d.p = 10_000.0;
            }
            ui.end_row();
        });
    ui.label(theme::small(tr(
        "Uniform pressure on the chosen face of each solid; positive pressure acts into the solid (against the outward face normal), so a compressive end load is positive. Hex faces: 0 bottom, 1 top, 2–5 sides in node order. Solid self weight follows the load case's self-weight option.",
    )));
    let n = m
        .solids()
        .pressures
        .iter()
        .filter(|l| l.case == d.case)
        .count();
    ui.label(theme::small(trf!(
        "{} face pressure loads in this case",
        "该工况中共 {} 个面压力荷载",
        n
    )));
}

fn properties_ui(ui: &mut egui::Ui, d: &mut SolidDraft, app: &ViewportApp) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    egui::Grid::new("solid_props")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            solid_ids_row(ui, d, app);
            material_row(ui, d, app);
            integration_row(ui, d);
        });
    default_material_note(ui);
    let solids = &m.solids().solids;
    if solids.is_empty() {
        return;
    }
    egui::CollapsingHeader::new(tr("Solid table"))
        .default_open(false)
        .show(ui, |ui| {
            egui::ScrollArea::vertical()
                .max_height(180.0)
                .id_salt("solid_list")
                .show(ui, |ui| {
                    egui::Grid::new("solid_list_g")
                        .striped(true)
                        .show(ui, |ui| {
                            for h in ["No.", "Kind", "Nodes", "Material", "Integration"] {
                                ui.strong(trs(h));
                            }
                            ui.end_row();
                            for s in solids.iter().take(500) {
                                ui.label(s.id.to_string());
                                ui.label(trs(s.kind.label()));
                                ui.label(
                                    s.nodes
                                        .iter()
                                        .map(|n| n.to_string())
                                        .collect::<Vec<_>>()
                                        .join(" "),
                                );
                                ui.label(s.material.map_or_else(
                                    || tr("(default)").to_string(),
                                    |x| x.to_string(),
                                ));
                                ui.label(trs(s.integration.label()));
                                ui.end_row();
                            }
                        });
                });
        });
}

fn results_ui(
    ui: &mut egui::Ui,
    d: &mut SolidDraft,
    app: &ViewportApp,
    contour: &mut bool,
    units: UnitSystem,
) {
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(contour, tr("Show contour"));
        egui::ComboBox::from_id_salt("solid_comp")
            .selected_text(trs(solid_component_label(d.component)))
            .show_ui(ui, |ui| {
                for c in SolidComponent::ALL {
                    ui.selectable_value(&mut d.component, c, trs(solid_component_label(c)));
                }
            });
    });
    ui.label(theme::small(tr(
        "Stresses are in global axes at the element centroid; contours are nodal averages. Beam section stresses are in the Results CSV export (beam section stress table).",
    )));
    if app.project.analysis_status() != AnalysisStatus::Current {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("Run the analysis to see solid results."),
        );
        return;
    }
    let Some(r) = app.analysis_result() else {
        return;
    };
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    if r.solid_results.len() != m.solids().solids.len() || r.solid_results.is_empty() {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("No solid results for this result (envelopes, spectra, moving load and construction stages are not available for solids)."),
        );
        return;
    }
    ui.label(
        egui::RichText::new(tr("Solid Force & Stress Result Table (element centroid)")).strong(),
    );
    egui::ScrollArea::both()
        .max_height(220.0)
        .id_salt("solid_res")
        .show(ui, |ui| {
            egui::Grid::new("solid_res_g").striped(true).show(ui, |ui| {
                ui.strong(tr("No."));
                ui.strong(tr("Kind"));
                for c in SolidComponent::ALL {
                    ui.strong(format!(
                        "{} ({})",
                        trs(solid_component_label(c)),
                        units.label(Quantity::Stress)
                    ));
                }
                ui.end_row();
                for (s, sr) in m.solids().solids.iter().zip(&r.solid_results).take(1000) {
                    ui.label(s.id.to_string());
                    ui.label(trs(s.kind.label()));
                    for c in SolidComponent::ALL {
                        ui.label(fmt_num(
                            units.to_display(Quantity::Stress, sr.at_centroid.value(c)),
                        ));
                    }
                    ui.end_row();
                }
            });
        });
}

/// Free-mesh body; returns `true` when Preview was clicked.
fn free_mesh_ui(
    ui: &mut egui::Ui,
    d: &mut SolidDraft,
    app: &ViewportApp,
    units: UnitSystem,
) -> bool {
    let mut preview = false;
    ui.label(theme::small(tr(
        "Region in working-plane coordinates, one \"x, y\" per line. Holes: rings separated by a blank line. Refinement points \"x, y, size, radius\" and lines \"x1, y1, x2, y2, size, radius\" give local size fields (minimal Domain / Sub-Domain).",
    )));
    egui::Grid::new("solid_free_text")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Outer polygon"));
            ui.add(
                egui::TextEdit::multiline(&mut d.polygon_text)
                    .desired_width(220.0)
                    .desired_rows(4),
            );
            ui.end_row();
            ui.label(tr("Holes"));
            ui.add(
                egui::TextEdit::multiline(&mut d.holes_text)
                    .desired_width(220.0)
                    .desired_rows(3)
                    .hint_text(tr("empty = no holes")),
            );
            ui.end_row();
            ui.label(tr("Refinement points"));
            ui.add(
                egui::TextEdit::multiline(&mut d.refine_points_text)
                    .desired_width(220.0)
                    .desired_rows(2)
                    .hint_text(tr("x, y, size, radius")),
            );
            ui.end_row();
            ui.label(tr("Refinement lines"));
            ui.add(
                egui::TextEdit::multiline(&mut d.refine_lines_text)
                    .desired_width(220.0)
                    .desired_rows(2)
                    .hint_text(tr("x1, y1, x2, y2, size, radius")),
            );
            ui.end_row();
        });
    let def = FreeMeshSettings::default();
    egui::Grid::new("solid_free_settings")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Working plane"));
            ui.horizontal(|ui| {
                for (i, label) in ["XY", "XZ", "YZ"].iter().enumerate() {
                    ui.radio_value(&mut d.plane, i, *label);
                }
            });
            ui.label("");
            ui.end_row();
            ui.label(tr("Plane offset"));
            ui.add(
                unit_drag(&mut d.plane_offset, units, Quantity::Length)
                    .speed(0.01 * units.factor(Quantity::Length)),
            );
            if reset_btn(ui, d.plane_offset != 0.0) {
                d.plane_offset = 0.0;
            }
            ui.end_row();
            ui.label(tr("Target size"));
            ui.add(
                unit_drag(&mut d.mesh_settings.target_size, units, Quantity::Length)
                    .speed(0.01 * units.factor(Quantity::Length))
                    .range(1e-6..=1e6),
            );
            if reset_btn(ui, d.mesh_settings.target_size != def.target_size) {
                d.mesh_settings.target_size = def.target_size;
            }
            ui.end_row();
            ui.label(tr("Min angle target (deg)"));
            ui.add(
                egui::DragValue::new(&mut d.mesh_settings.min_angle_deg)
                    .range(0.0..=35.0)
                    .speed(0.5),
            );
            if reset_btn(ui, d.mesh_settings.min_angle_deg != def.min_angle_deg) {
                d.mesh_settings.min_angle_deg = def.min_angle_deg;
            }
            ui.end_row();
            count_row(
                ui,
                "Max nodes",
                &mut d.mesh_settings.max_nodes,
                def.max_nodes,
                500_000,
            );
            count_row(
                ui,
                "Smooth iterations",
                &mut d.mesh_settings.smooth_iterations,
                def.smooth_iterations,
                200,
            );
            ui.label(tr("Thickness"));
            ui.add(
                unit_drag(&mut d.thickness, units, Quantity::Length)
                    .speed(0.001 * units.factor(Quantity::Length))
                    .range(1e-6..=100.0),
            );
            if reset_btn(ui, d.thickness != DEFAULT_THICKNESS) {
                d.thickness = DEFAULT_THICKNESS;
            }
            ui.end_row();
            ui.label(tr("Plate type"));
            egui::ComboBox::from_id_salt("solid_free_plate_kind")
                .selected_text(trs(d.plate_kind.label()))
                .show_ui(ui, |ui| {
                    for k in PlateKind::ALL {
                        ui.selectable_value(&mut d.plate_kind, k, trs(k.label()));
                    }
                });
            if reset_btn(ui, d.plate_kind != PlateKind::Thin) {
                d.plate_kind = PlateKind::Thin;
            }
            ui.end_row();
            material_row(ui, d, app);
        });
    if ui.button(tr("Preview")).clicked() {
        preview = true;
    }
    if let Some(mesh) = &d.preview {
        let s = &mesh.stats;
        let b = &mesh.stats_before;
        ui.label(theme::small(trf!(
            "Preview: {} nodes, {} triangles, area {}; min angle {:.1}° → {:.1}° after flip/smooth, mean ratio min {:.3} → {:.3}",
            "预览：{} 个节点，{} 个三角形，面积 {}；最小角 {:.1}° → 翻边/光顺后 {:.1}°，平均比最小值 {:.3} → {:.3}",
            s.nodes,
            s.elements,
            fmt_num(s.area),
            b.min_angle_deg,
            s.min_angle_deg,
            b.mean_ratio_min,
            s.mean_ratio_min
        )));
        if mesh.node_cap_reached || !mesh.quality_target_met {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                tr("Quality target not fully met (node cap or sharp corners) — partial; raise Max nodes or lower the angle target."),
            );
        }
        // 2D preview drawing.
        let (rect, _) = ui.allocate_exact_size(egui::vec2(420.0, 240.0), egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_stroke(
            rect,
            2.0,
            egui::Stroke::new(1.0_f32, ui.visuals().weak_text_color()),
            egui::StrokeKind::Inside,
        );
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in &mesh.points {
            lo = [lo[0].min(p[0]), lo[1].min(p[1])];
            hi = [hi[0].max(p[0]), hi[1].max(p[1])];
        }
        let span = [(hi[0] - lo[0]).max(1e-12), (hi[1] - lo[1]).max(1e-12)];
        let scale =
            ((rect.width() - 16.0) as f64 / span[0]).min((rect.height() - 16.0) as f64 / span[1]);
        let to_screen = |p: [f64; 2]| {
            egui::pos2(
                rect.left() + 8.0 + ((p[0] - lo[0]) * scale) as f32,
                rect.bottom() - 8.0 - ((p[1] - lo[1]) * scale) as f32,
            )
        };
        let stroke = egui::Stroke::new(0.7_f32, ui.visuals().weak_text_color());
        for t in &mesh.tris {
            for k in 0..3 {
                painter.line_segment(
                    [
                        to_screen(mesh.points[t[k]]),
                        to_screen(mesh.points[t[(k + 1) % 3]]),
                    ],
                    stroke,
                );
            }
        }
    }
    ui.label(theme::small(tr(
        "Free Delaunay triangles only (no quad paving); boundary nodes stay fixed during smoothing. Apply creates the plates as one undo step; settings are saved with the project.",
    )));
    preview
}

/// Adaptive body; returns `(refresh, refine, export_csv, select)`.
fn adaptive_ui(
    ui: &mut egui::Ui,
    d: &mut SolidDraft,
    app: &ViewportApp,
) -> (bool, bool, bool, Option<SelectionState>) {
    let (mut refresh, mut refine, mut export) = (false, false, false);
    let mut select = None;
    ui.label(theme::small(tr(
        "Zienkiewicz-Zhu style indicator from the von Mises field (simplified recovery — a marking indicator, not an error bound; partial). Marked plates are refined conformingly (longest-edge bisection with closure, no hanging nodes); neighbours caught by the closure are subdivided too, marked quads are split into triangles first.",
    )));
    let def = FreeMeshSettings::default();
    egui::Grid::new("solid_adaptive_settings")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Mark above fraction of max"));
            ui.add(
                egui::DragValue::new(&mut d.mesh_settings.adaptive_fraction)
                    .range(0.0..=1.0)
                    .speed(0.01)
                    .max_decimals(3),
            );
            if reset_btn(
                ui,
                d.mesh_settings.adaptive_fraction != def.adaptive_fraction,
            ) {
                d.mesh_settings.adaptive_fraction = def.adaptive_fraction;
            }
            ui.end_row();
            ui.label(tr("Report path"));
            ui.add(egui::TextEdit::singleline(&mut d.report_path).desired_width(220.0));
            ui.label("");
            ui.end_row();
        });
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Refresh")).clicked() {
            refresh = true;
        }
        if ui.button(tr("Refine marked")).clicked() {
            refine = true;
        }
        if ui.button(tr("Export CSV")).clicked() {
            export = true;
        }
    });
    if let Some(msg) = &d.message {
        ui.label(theme::small(msg.clone()));
    }
    if app.project.analysis_status() != AnalysisStatus::Current {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("Run the analysis to compute error indicators."),
        );
        return (refresh, refine, export, select);
    }
    if d.adaptive_rows.is_empty() {
        ui.label(theme::small(tr(
            "No plate results — run the analysis with plates in the model.",
        )));
        return (refresh, refine, export, select);
    }
    let marked = d.adaptive_rows.iter().filter(|r| r.marked).count();
    ui.label(theme::small(trf!(
        "{} plates, {} marked for refinement (click a row to select)",
        "共 {} 个板单元，{} 个已标记加密（点击行选中）",
        d.adaptive_rows.len(),
        marked
    )));
    egui::ScrollArea::both()
        .max_height(260.0)
        .id_salt("solid_adaptive")
        .show(ui, |ui| {
            egui::Grid::new("solid_adaptive_g")
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Plate", "Indicator", "von Mises (centroid)", "Marked"] {
                        ui.strong(trs(h));
                    }
                    ui.end_row();
                    for r in d.adaptive_rows.iter().take(200) {
                        let selected = app.selected.contains_plate(PlateId(r.plate));
                        if ui
                            .selectable_label(selected, format!("{} {}", tr("Plate"), r.plate))
                            .clicked()
                        {
                            select = Some(SelectionState::Plate(PlateId(r.plate)));
                        }
                        ui.label(format!("{:.5}", r.indicator));
                        ui.label(fmt_num(r.centroid_von_mises));
                        ui.label(if r.marked { tr("Yes") } else { tr("No") });
                        ui.end_row();
                    }
                });
        });
    (refresh, refine, export, select)
}

/// Quality body; returns `(refresh, select)` requests for the caller.
fn quality_ui(
    ui: &mut egui::Ui,
    d: &mut SolidDraft,
    app: &ViewportApp,
) -> (bool, Option<SelectionState>, bool, bool, bool) {
    let mut refresh = false;
    let mut select = None;
    let (mut optimize, mut export_md, mut export_csv) = (false, false, false);
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Refresh")).clicked() {
            refresh = true;
        }
        if ui.button(tr("Optimize triangle mesh")).clicked() {
            optimize = true;
        }
        if ui.button(tr("Export report (Markdown)")).clicked() {
            export_md = true;
        }
        if ui.button(tr("Export CSV")).clicked() {
            export_csv = true;
        }
        ui.label(theme::small(tr(
            "Click a row to select the element in the viewport.",
        )));
    });
    // Editable thresholds (quick-wins round): judged live, persisted
    // with the project (views block; defaults are not written).
    let before = d.thresholds;
    egui::Grid::new("solid_quality_thresholds")
        .num_columns(4)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            let th = &mut d.thresholds;
            ui.label(tr("Max aspect ratio"));
            ui.add(
                egui::DragValue::new(&mut th.max_aspect_ratio)
                    .range(1.0..=1000.0)
                    .speed(0.1),
            );
            ui.label(tr("Max quad skewness"));
            ui.add(
                egui::DragValue::new(&mut th.max_skewness)
                    .range(0.0..=1.0)
                    .speed(0.01),
            );
            ui.end_row();
            ui.label(tr("Max warpage ratio"));
            ui.add(
                egui::DragValue::new(&mut th.max_warpage_ratio)
                    .range(0.0..=10.0)
                    .speed(0.01),
            );
            ui.label(tr("Min quad Jacobian"));
            ui.add(
                egui::DragValue::new(&mut th.min_normalized_jacobian)
                    .range(-1.0..=1.0)
                    .speed(0.01),
            );
            ui.end_row();
            ui.label(tr("Min hex scaled Jacobian"));
            ui.add(
                egui::DragValue::new(&mut th.min_scaled_jacobian)
                    .range(-1.0..=1.0)
                    .speed(0.01),
            );
            ui.label(tr("Min tri angle (deg)"));
            ui.add(
                egui::DragValue::new(&mut th.min_tri_angle_deg)
                    .range(0.0..=60.0)
                    .speed(0.5),
            );
            ui.end_row();
            ui.label(tr("Min tri mean ratio"));
            ui.add(
                egui::DragValue::new(&mut th.min_tri_mean_ratio)
                    .range(0.0..=1.0)
                    .speed(0.01),
            );
            if ui
                .add_enabled(!th.is_default(), egui::Button::new(tr("Reset thresholds")))
                .clicked()
            {
                *th = QualityThresholds::default();
            }
            ui.end_row();
        });
    egui::Grid::new("solid_quality_export")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(tr("Report path"));
            ui.add(egui::TextEdit::singleline(&mut d.report_path).desired_width(220.0));
            ui.end_row();
        });
    if let Some(msg) = &d.message {
        ui.label(theme::small(msg.clone()));
    }
    if d.thresholds != before {
        refresh = true;
    }
    let Some(q) = &d.report else {
        ui.colored_label(ui.visuals().warn_fg_color, tr("No model loaded"));
        return (refresh, select, optimize, export_md, export_csv);
    };
    if q.quad_total + q.tri_total + q.hex_total + q.tet_total == 0 {
        ui.label(theme::small(tr(
            "No plate or solid elements to check (wedges are counted only, not assessed).",
        )));
        return (refresh, select, optimize, export_md, export_csv);
    }
    for (label, total, failing) in [
        ("Quad plates", q.quad_total, q.quad_failing),
        ("Triangle plates", q.tri_total, q.tri_failing),
        ("Hex solids", q.hex_total, q.hex_failing),
        ("Tet solids", q.tet_total, q.tet_failing),
    ] {
        ui.label(theme::small(trf!(
            "{}: {} elements, {} failing",
            "{}：{} 个单元，{} 个不合格",
            trs(label),
            total,
            failing
        )));
    }
    ui.label(theme::small(trf!(
        "Plate minimum angle: min {:.1}°, mean {:.1}°. Thresholds are saved with the project; wedges are counted only, not assessed (partial).",
        "板最小角：最小 {:.1}°，平均 {:.1}°。阈值随项目保存；楔形体仅计数未评估（partial）。",
        q.min_angle_deg,
        q.mean_min_angle_deg
    )));
    // Minimum-angle histogram (10° bins).
    let max_bin = q.angle_histogram.iter().copied().max().unwrap_or(0).max(1);
    ui.label(theme::small(tr("Minimum-angle histogram (deg)")));
    let (rect, _) = ui.allocate_exact_size(egui::vec2(420.0, 90.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let bin_w = rect.width() / 9.0;
    for (i, &n) in q.angle_histogram.iter().enumerate() {
        let h = (n as f32 / max_bin as f32) * (rect.height() - 22.0);
        let bar = egui::Rect::from_min_size(
            egui::pos2(
                rect.left() + i as f32 * bin_w + 2.0,
                rect.bottom() - 16.0 - h,
            ),
            egui::vec2(bin_w - 4.0, h),
        );
        painter.rect_filled(bar, 1.0, ui.visuals().selection.bg_fill);
        painter.text(
            egui::pos2(
                rect.left() + i as f32 * bin_w + bin_w / 2.0,
                rect.bottom() - 14.0,
            ),
            egui::Align2::CENTER_TOP,
            format!("{}", i * 10),
            egui::FontId::proportional(10.0),
            ui.visuals().weak_text_color(),
        );
        if n > 0 {
            painter.text(
                egui::pos2(bar.center().x, bar.top() - 2.0),
                egui::Align2::CENTER_BOTTOM,
                format!("{n}"),
                egui::FontId::proportional(10.0),
                ui.visuals().text_color(),
            );
        }
    }
    let mut rows: Vec<_> = q
        .quad_worst
        .iter()
        .chain(&q.tri_worst)
        .chain(&q.hex_worst)
        .chain(&q.tet_worst)
        .collect();
    rows.sort_by(|a, b| {
        a.valid.cmp(&b.valid).then(
            b.aspect
                .partial_cmp(&a.aspect)
                .unwrap_or(std::cmp::Ordering::Equal),
        )
    });
    let fmt = |v: f64| {
        if v.is_finite() {
            fmt_num(v)
        } else {
            "—".to_string()
        }
    };
    egui::ScrollArea::both()
        .max_height(260.0)
        .id_salt("solid_quality")
        .show(ui, |ui| {
            egui::Grid::new("solid_quality_g")
                .striped(true)
                .show(ui, |ui| {
                    for h in [
                        "Element",
                        "Aspect ratio",
                        "Skewness",
                        "Jacobian",
                        "Warpage",
                        "Min angle (deg)",
                        "Valid",
                        "Threshold",
                    ] {
                        ui.strong(trs(h));
                    }
                    ui.end_row();
                    for r in rows {
                        let text = format!("{} {}", trs(r.kind), r.id);
                        let is_plate = r.kind.starts_with("Plate");
                        let selected = if is_plate {
                            app.selected.contains_plate(PlateId(r.id))
                        } else {
                            app.selected.contains_solid(SolidId(r.id))
                        };
                        if ui.selectable_label(selected, text).clicked() {
                            select = Some(if is_plate {
                                SelectionState::Plate(PlateId(r.id))
                            } else {
                                SelectionState::Solid(SolidId(r.id))
                            });
                        }
                        ui.label(fmt(r.aspect));
                        ui.label(fmt(r.skewness));
                        ui.label(fmt(r.jacobian));
                        ui.label(fmt(r.warpage));
                        ui.label(fmt(r.min_angle_deg));
                        if r.valid {
                            ui.label("OK");
                        } else {
                            ui.colored_label(ui.visuals().error_fg_color, "NG");
                        }
                        if r.failing {
                            ui.colored_label(ui.visuals().error_fg_color, "NG");
                        } else {
                            ui.label("OK");
                        }
                        ui.end_row();
                    }
                });
        });
    (refresh, select, optimize, export_md, export_csv)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.solids_ui.draft.take() else {
        return;
    };
    if d.tool == SolidTool::Quality && d.report.is_none() {
        d.thresholds = app.snapview.named.mesh_quality;
        d.report = app
            .project
            .model
            .as_ref()
            .map(|m| m.mesh_quality_with(20, d.thresholds));
    }
    let units = app.display_units();
    let mut open = true;
    let (mut apply, mut delete, mut close) = (false, false, false);
    let mut contour = app.solid_display.contour.is_some();
    let (mut refresh, mut select) = (false, None);
    let (mut preview, mut optimize, mut export_md, mut export_csv) = (false, false, false, false);
    let (mut adaptive_refresh, mut refine, mut adaptive_export) = (false, false, false);
    let id = egui::Id::unique(("nx_solid", d.tool.label()));
    let read_only = matches!(
        d.tool,
        SolidTool::Results | SolidTool::Quality | SolidTool::Adaptive
    );
    egui::Window::new(trs(d.tool.label()))
        .id(id)
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(760.0, 300.0))
        .default_width(520.0)
        .dockable(ctx, id, trs(d.tool.label()))
        .open(&mut open)
        .show_scrolled_with(ctx, read_only, |ui| {
            ui.set_max_width(640.0);
            match d.tool {
                SolidTool::Create => create_ui(ui, &mut d, app),
                SolidTool::AreaMesh => area_mesh_ui(ui, &mut d, app, units),
                SolidTool::BoxMesh => box_mesh_ui(ui, &mut d, app, units),
                SolidTool::Extrude => extrude_ui(ui, &mut d, app, units),
                SolidTool::Pressure => pressure_ui(ui, &mut d, app, units),
                SolidTool::Properties => properties_ui(ui, &mut d, app),
                SolidTool::Results => results_ui(ui, &mut d, app, &mut contour, units),
                SolidTool::Quality => {
                    let (r, s, o, md, csv) = quality_ui(ui, &mut d, app);
                    refresh = r;
                    select = s;
                    optimize = o;
                    export_md = md;
                    export_csv = csv;
                }
                SolidTool::FreeMesh => {
                    preview = free_mesh_ui(ui, &mut d, app, units);
                }
                SolidTool::Adaptive => {
                    let (r, rf, ex, s) = adaptive_ui(ui, &mut d, app);
                    adaptive_refresh = r;
                    refine = rf;
                    adaptive_export = ex;
                    select = s;
                }
                SolidTool::FreeFace => {}
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e.as_str());
            }
            ui.separator();
            ui.horizontal(|ui| {
                if !read_only && ui.button(tr("Apply")).clicked() {
                    apply = true;
                }
                if d.tool == SolidTool::Pressure && ui.button(tr("Delete")).clicked() {
                    delete = true;
                }
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if d.tool == SolidTool::Results {
        app.solid_display.contour = contour.then_some(d.component);
    }
    if let Some(state) = select {
        app.selected.set_single(state);
    }
    if apply || delete {
        d.error = app.apply_solid_draft(&d, delete).err();
    }
    if preview {
        match free_mesh_input(&d).and_then(|input| {
            structural_model::free_mesh::generate_free_mesh(&input, &d.mesh_settings)
                .map_err(|e| e.to_string())
        }) {
            Ok(mesh) => {
                d.preview = Some(mesh);
                d.error = None;
            }
            Err(e) => d.error = Some(e),
        }
    }
    if optimize {
        let iterations = d.mesh_settings.smooth_iterations;
        let mut outcome = None;
        let ok = app.commit_prop(tr("Optimize triangle mesh").to_string(), |m| {
            let report = m.optimize_triangle_plates(iterations)?;
            outcome = Some(report);
            Ok(())
        });
        if ok {
            if let Some(r) = outcome {
                d.message = Some(trf!(
                    "Optimised {} triangle plates: {} flips, {} nodes moved; min angle {:.1}° → {:.1}°, mean ratio min {:.3} → {:.3}",
                    "已优化 {} 个三角形板单元：{} 次翻边，移动 {} 个节点；最小角 {:.1}° → {:.1}°，平均比最小值 {:.3} → {:.3}",
                    r.plates,
                    r.flips,
                    r.moved_nodes,
                    r.before.min_angle_deg,
                    r.after.min_angle_deg,
                    r.before.mean_ratio_min,
                    r.after.mean_ratio_min
                ));
            }
            d.error = None;
            refresh = true;
        } else {
            d.error = Some(tr("no triangle plates to optimise").to_string());
        }
    }
    if refine {
        let marked: Vec<u32> = d
            .adaptive_rows
            .iter()
            .filter(|r| r.marked)
            .map(|r| r.plate)
            .collect();
        if marked.is_empty() {
            d.error = Some(tr("no plates marked for refinement").to_string());
        } else {
            let mut outcome = None;
            let label = trf!(
                "Adaptive refinement: {} marked plates",
                "自适应加密：{} 个标记板单元",
                marked.len()
            );
            let ok = app.commit_prop(label, |m| {
                let report = m.refine_plates(&marked)?;
                outcome = Some(report);
                Ok(())
            });
            if ok {
                if let Some(r) = outcome {
                    d.message = Some(trf!(
                        "Refined: {} plates removed, {} created, {} new nodes, {} edges split. Re-run the analysis.",
                        "加密完成：删除 {} 个板单元，新建 {} 个，新增 {} 个节点，剖分 {} 条边。请重新运行分析。",
                        r.removed_plates.len(),
                        r.new_plates.len(),
                        r.created_nodes.len(),
                        r.split_edges
                    ));
                }
                d.error = None;
                d.adaptive_rows.clear();
            } else {
                d.error = Some(tr("refinement failed — see messages").to_string());
            }
        }
    }
    if export_md || export_csv {
        let text = d.report.as_ref().map(|q| {
            if export_md {
                q.to_markdown()
            } else {
                q.to_csv()
            }
        });
        match text {
            Some(text) => match std::fs::write(&d.report_path, &text) {
                Ok(()) => {
                    d.message = Some(trf!(
                        "Written {} ({} bytes)",
                        "已写入 {}（{} 字节）",
                        d.report_path,
                        text.len()
                    ));
                    d.error = None;
                }
                Err(e) => {
                    d.error = Some(trf!("write failed: {e}", "写入失败：{e}"));
                }
            },
            None => d.error = Some(tr("No model loaded").to_string()),
        }
    }
    if adaptive_export {
        let mut text = String::from("plate,indicator,centroid_von_mises,marked\n");
        for r in &d.adaptive_rows {
            text.push_str(&format!(
                "{},{:.8},{:.6},{}\n",
                r.plate, r.indicator, r.centroid_von_mises, r.marked
            ));
        }
        match std::fs::write(&d.report_path, &text) {
            Ok(()) => {
                d.message = Some(trf!(
                    "Written {} ({} bytes)",
                    "已写入 {}（{} 字节）",
                    d.report_path,
                    text.len()
                ));
                d.error = None;
            }
            Err(e) => {
                d.error = Some(trf!("write failed: {e}", "写入失败：{e}"));
            }
        }
    }
    if d.tool == SolidTool::Quality {
        // Persist edited thresholds with the project (dirty via the
        // views comparison; defaults are not written).
        app.snapview.named.mesh_quality = d.thresholds;
    }
    if matches!(
        d.tool,
        SolidTool::FreeMesh | SolidTool::Adaptive | SolidTool::Quality
    ) {
        app.snapview.named.free_mesh = d.mesh_settings;
    }
    if open && !close {
        app.solids_ui.draft = Some(d);
        if refresh {
            app.refresh_mesh_quality();
        }
        if adaptive_refresh {
            app.refresh_adaptive();
        }
    }
}

/// Debug screenshot hook: `NX_SOLID_DEMO=1` builds a box-mesh cantilever
/// block (fixed at x = 0, face pressure on the end face), solves it and
/// shows the von Mises contour with the Solid Stresses dialog open
/// (`NX_SOLID_COMP=<label or variant>` picks the component,
/// `NX_SOLID_FACES=1` also highlights free faces).
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    // NX_QUALITY_DEMO=1: distorted plates + an edited aspect threshold,
    // Mesh Quality dialog open (quick-wins screenshot).
    if std::env::var("NX_QUALITY_DEMO").is_ok() {
        let mut m = viewport_poc::edit_model::EditModel::new();
        let pts = [
            [0.0, 0.0, 0.0],
            [6.0, 0.0, 0.0],
            [6.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 2.0, 0.0],
            [1.0, 2.0, 0.0],
            [1.9, 2.1, 0.0],
            [0.9, 2.1, 0.0],
        ];
        let ids: Vec<NodeId> = pts
            .iter()
            .map(|p| m.add_node(p[0], p[1], p[2]).unwrap())
            .collect();
        let _ = m.add_plate(&ids[0..4]);
        let _ = m.add_plate(&ids[4..8]);
        app.project.load_model("Mesh quality demo".into(), m);
        app.history.clear();
        app.rebuild_scene();
        app.snapview.named.mesh_quality = QualityThresholds {
            max_aspect_ratio: 8.0,
            ..Default::default()
        };
        app.snapview.mark_views_saved();
        app.open_solid_tool(SolidTool::Quality);
        return;
    }
    // NX_FREEMESH_DEMO=1: free mesh of a plate with a hole +
    // refinement point, generated into the model, Auto-Mesh dialog
    // open with the preview computed (mesh-deepening screenshot).
    // NX_ADAPTIVE_DEMO=1: cantilever free mesh solved, Adaptive
    // dialog open with marked root elements.
    if std::env::var("NX_FREEMESH_DEMO").is_ok() || std::env::var("NX_ADAPTIVE_DEMO").is_ok() {
        let adaptive = std::env::var("NX_ADAPTIVE_DEMO").is_ok();
        let mut m = viewport_poc::edit_model::EditModel::new();
        let input = if adaptive {
            FreeMeshInput {
                outer: vec![[0.0, 0.0], [3.0, 0.0], [3.0, 1.5], [0.0, 1.5]],
                ..Default::default()
            }
        } else {
            FreeMeshInput {
                outer: vec![[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 3.0]],
                holes: vec![vec![[1.5, 1.0], [2.5, 1.0], [2.5, 2.0], [1.5, 2.0]]],
                refinement_points: vec![RefinementPoint {
                    at: [0.5, 0.5],
                    size: 0.15,
                    radius: 1.2,
                }],
                ..Default::default()
            }
        };
        let settings = FreeMeshSettings {
            target_size: if adaptive { 0.4 } else { 0.45 },
            ..Default::default()
        };
        let Ok((_, plates, mesh)) = m.generate_free_mesh_plates(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            &input,
            &settings,
            0.1,
            PlateKind::Thin,
            None,
        ) else {
            return;
        };
        if adaptive {
            for n in m.nodes().to_vec() {
                if n.x.abs() < 1e-12 {
                    let _ = m.set_support(n.id, viewport_poc::edit_model::SupportSpec::fixed());
                }
            }
            let case = m.active_case().0;
            let _ = m.edit_plates(|d| {
                for &pid in &plates {
                    d.pressures.push(viewport_poc::plate::PlatePressure {
                        plate: pid,
                        case,
                        p: -20_000.0,
                        dir: viewport_poc::plate::PressureDir::GlobalZ,
                    });
                }
            });
        }
        app.project.load_model("Free mesh demo".into(), m);
        app.history.clear();
        app.rebuild_scene();
        app.snapview.named.free_mesh = settings;
        app.snapview.mark_views_saved();
        if adaptive {
            app.run_solve();
            app.open_solid_tool(SolidTool::Adaptive);
        } else {
            app.open_solid_tool(SolidTool::FreeMesh);
            if let Some(d) = app.solids_ui.draft.as_mut() {
                d.holes_text = "1.5, 1\n2.5, 1\n2.5, 2\n1.5, 2".into();
                d.refine_points_text = "0.5, 0.5, 0.15, 1.2".into();
                d.preview = Some(mesh);
            }
        }
        app.camera.set_view(viewport_poc::camera::StandardView::Iso);
        app.demo_frame_left();
        return;
    }
    if std::env::var("NX_SOLID_DEMO").is_err() {
        return;
    }
    let mut m = viewport_poc::edit_model::EditModel::new();
    let Ok((_, solids)) = m.generate_box_mesh(
        [0.0, 0.0, 0.0],
        [[3.0, 0.0, 0.0], [0.0, 0.6, 0.0], [0.0, 0.0, 0.6]],
        [12, 3, 3],
        [1.0, 1.0, 1.0],
        None,
        SolidIntegration::Full,
    ) else {
        return;
    };
    for n in m.nodes().to_vec() {
        if n.x == 0.0 {
            let _ = m.set_support(n.id, viewport_poc::edit_model::SupportSpec::fixed());
        }
    }
    // End-layer hexes (x in [2.75, 3]): face 3 is the x = 3 end face.
    let case = m.active_case().0;
    let end: Vec<u32> = solids
        .iter()
        .copied()
        .filter(|id| {
            m.solids().solid(*id).is_some_and(|s| {
                s.nodes
                    .iter()
                    .all(|n| m.node(NodeId(*n)).is_some_and(|nd| nd.x >= 2.75 - 1e-9))
            })
        })
        .collect();
    let _ = m.edit_solids(|sd| {
        for id in &end {
            sd.pressures.push(SolidFacePressure {
                solid: *id,
                face: 3,
                case,
                p: 1.0e6,
            });
        }
    });
    app.commit_edit(m, "solid demo");
    app.run_solve();
    let comp = std::env::var("NX_SOLID_COMP")
        .ok()
        .and_then(|s| {
            SolidComponent::ALL
                .into_iter()
                .find(|c| solid_component_label(*c) == s || format!("{c:?}") == s)
        })
        .unwrap_or(SolidComponent::VonMises);
    app.solid_display.contour = Some(comp);
    app.solid_display.free_faces = std::env::var("NX_SOLID_FACES").is_ok();
    app.camera.set_view(viewport_poc::camera::StandardView::Iso);
    app.demo_frame_left();
    app.open_solid_tool(SolidTool::Results);
    if let Some(d) = app.solids_ui.draft.as_mut() {
        d.component = comp;
    }
    app.module = crate::ui::module::WorkModule::Results;
    if let Some(t) = crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Results)
    {
        app.nx_tab = t;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every literal passed to `tr` / `trs` in this file has a Chinese entry.
    #[test]
    fn solid_dialog_strings_have_zh_entries() {
        let src = include_str!("solid.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            let mut from = 0;
            while let Some(p) = src[from..].find(pat) {
                let s = from + p + pat.len();
                let e = s + src[s..].find('"').unwrap();
                let lit = &src[s..e];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
                from = e;
            }
        }
        let mut extra: Vec<&str> = vec![
            "No.",
            "Kind",
            "Nodes",
            "Material",
            "Integration",
            "Plate",
            "Solid (hex)",
            "Solid (tet)",
            "Quad plates",
            "Triangle plates",
            "Plate (tri)",
            "Min angle (deg)",
            "Indicator",
            "von Mises (centroid)",
            "Marked",
            "Max nodes",
            "Smooth iterations",
            "Hex solids",
            "Tet solids",
            "Element",
            "Aspect ratio",
            "Skewness",
            "Jacobian",
            "Warpage",
            "Valid",
            "Divisions u (nx)",
            "Divisions v (ny)",
            "Divisions x (nx)",
            "Divisions y (ny)",
            "Divisions z (nz)",
            "Bias u",
            "Bias v",
            "Bias x",
            "Bias y",
            "Bias z",
            "Origin",
            "Size Lx / Ly / Lz",
            "Step (total)",
            "Axis point",
        ];
        extra.extend(SolidTool::ALL.iter().map(|t| t.label()));
        extra.extend(SolidKind::ALL.iter().map(|t| t.label()));
        extra.extend(SolidIntegration::ALL.iter().map(|t| t.label()));
        extra.extend(PlateKind::ALL.iter().map(|t| t.label()));
        extra.extend(
            SolidComponent::ALL
                .iter()
                .map(|c| solid_component_label(*c)),
        );
        for s in extra {
            if viewport_poc::i18n::zh(s).is_none() {
                missing.push(s.to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }

    fn test_app() -> ViewportApp {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-solid-test-settings.json"),
            None,
        );
        let mut m = viewport_poc::edit_model::EditModel::new();
        m.generate_box_mesh(
            [0.0, 0.0, 0.0],
            [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [2, 1, 1],
            [1.0, 1.0, 1.0],
            None,
            SolidIntegration::Full,
        )
        .unwrap();
        app.project.load_model("t".into(), m);
        app
    }

    fn model(app: &ViewportApp) -> &viewport_poc::edit_model::EditModel {
        app.project.model.as_ref().unwrap()
    }

    #[test]
    fn create_properties_pressure_apply_undoably() {
        let mut app = test_app();
        assert_eq!(model(&app).solids().solids.len(), 2);
        // Properties on solid 1 only.
        app.open_solid_tool(SolidTool::Properties);
        let mut d = app.solids_ui.draft.clone().unwrap();
        d.ids_text = "1".into();
        d.integration = SolidIntegration::Reduced;
        app.apply_solid_draft(&d, false).unwrap();
        let sd = &model(&app).solids().solids;
        assert_eq!(sd[0].integration, SolidIntegration::Reduced);
        assert_eq!(sd[1].integration, SolidIntegration::Full);
        // Pressure apply + delete + undo.
        d.tool = SolidTool::Pressure;
        d.face = 3;
        d.p = 5_000.0;
        app.apply_solid_draft(&d, false).unwrap();
        assert_eq!(model(&app).solids().pressures.len(), 1);
        app.apply_solid_draft(&d, true).unwrap();
        assert!(model(&app).solids().pressures.is_empty());
        app.do_undo();
        assert_eq!(model(&app).solids().pressures.len(), 1);
        // Face out of range and unknown solid are errors, not commits.
        d.face = 6;
        assert!(app.apply_solid_draft(&d, false).is_err());
        d.face = 0;
        d.ids_text = "99".into();
        assert!(app.apply_solid_draft(&d, false).is_err());
        // Create a second hex on solid 1's nodes.
        let nodes = model(&app).solids().solids[0].nodes.clone();
        d.tool = SolidTool::Create;
        d.nodes_text = nodes
            .iter()
            .map(|n| n.to_string())
            .collect::<Vec<_>>()
            .join(" ");
        d.integration = SolidIntegration::Full;
        app.apply_solid_draft(&d, false).unwrap();
        assert_eq!(model(&app).solids().solids.len(), 3);
        app.do_undo();
        assert_eq!(model(&app).solids().solids.len(), 2);
        d.nodes_text = "1 2 3".into();
        assert!(app.apply_solid_draft(&d, false).is_err());
        // Free-face toggle opens no dialog.
        app.solids_ui.draft = None;
        app.open_solid_tool(SolidTool::FreeFace);
        assert!(app.solid_display.free_faces);
        assert!(app.solids_ui.draft.is_none());
    }

    #[test]
    fn mesh_generators_apply_undoably() {
        let mut app = test_app();
        // Box mesh elsewhere.
        app.open_solid_tool(SolidTool::BoxMesh);
        let mut d = app.solids_ui.draft.clone().unwrap();
        d.origin = [5.0, 0.0, 0.0];
        d.size = [1.0, 1.0, 1.0];
        d.nx = 2;
        d.ny = 1;
        d.nz = 1;
        app.apply_solid_draft(&d, false).unwrap();
        assert_eq!(model(&app).solids().solids.len(), 4);
        app.do_undo();
        assert_eq!(model(&app).solids().solids.len(), 2);
        // Area mesh on the bottom corners, then extrude the plates.
        let corner = |app: &ViewportApp, x: f64, y: f64| {
            model(app)
                .nodes()
                .iter()
                .find(|n| n.x == x && n.y == y && n.z == 0.0)
                .unwrap()
                .id
                .0
        };
        let corners = [
            corner(&app, 0.0, 0.0),
            corner(&app, 2.0, 0.0),
            corner(&app, 2.0, 1.0),
            corner(&app, 0.0, 1.0),
        ];
        d.tool = SolidTool::AreaMesh;
        d.corners_text = corners
            .iter()
            .map(|n| n.to_string())
            .collect::<Vec<_>>()
            .join(" ");
        d.nx = 2;
        d.ny = 1;
        app.apply_solid_draft(&d, false).unwrap();
        assert_eq!(model(&app).plates().plates.len(), 2);
        // Extrude with empty ID list = selected plates.
        for p in model(&app).plates().plates.clone() {
            app.selected.add_plate(PlateId(p.id));
        }
        d.tool = SolidTool::Extrude;
        d.plates_text.clear();
        d.step = [0.0, 0.0, 0.5];
        d.layers = 2;
        app.apply_solid_draft(&d, false).unwrap();
        assert_eq!(model(&app).solids().solids.len(), 2 + 4);
        app.do_undo();
        assert_eq!(model(&app).solids().solids.len(), 2);
        // Revolve the same plates about the x = 0 edge.
        d.revolve = true;
        d.axis_point = [0.0, 0.0, 0.0];
        d.axis_dir = [0.0, 1.0, 0.0];
        d.angle_deg = 90.0;
        d.divisions = 3;
        app.apply_solid_draft(&d, false).unwrap();
        assert!(model(&app).solids().solids.len() > 2);
        // Quality report is computed on open.
        app.solids_ui.draft = None;
        app.open_solid_tool(SolidTool::Quality);
        let q = app
            .solids_ui
            .draft
            .as_ref()
            .unwrap()
            .report
            .clone()
            .unwrap();
        assert!(q.hex_total >= 2);
        assert_eq!(q.quad_total, 2);
    }

    /// Mesh-deepening round: free-mesh generation applies undoably,
    /// quality assesses the triangles, adaptive rows mark elements.
    #[test]
    fn free_mesh_apply_quality_and_adaptive() {
        let mut app = test_app();
        let mut m = viewport_poc::edit_model::EditModel::new();
        m.add_node(0.0, 0.0, 0.0).unwrap();
        app.project.load_model("t".into(), m);
        app.open_solid_tool(SolidTool::FreeMesh);
        let mut d = app.solids_ui.draft.clone().unwrap();
        d.polygon_text = "0, 0\n3, 0\n3, 1.5\n0, 1.5".into();
        d.mesh_settings.target_size = 0.5;
        app.apply_solid_draft(&d, false).unwrap();
        let plates = model(&app).plates().plates.len();
        assert!(plates > 10, "plates {plates}");
        assert!(
            model(&app)
                .plates()
                .plates
                .iter()
                .all(|p| p.nodes.len() == 3)
        );
        app.do_undo();
        assert!(model(&app).plates().plates.is_empty());
        app.do_redo();
        assert_eq!(model(&app).plates().plates.len(), plates);
        // Quality dialog assesses triangles + histogram.
        app.open_solid_tool(SolidTool::Quality);
        let q = app
            .solids_ui
            .draft
            .as_ref()
            .unwrap()
            .report
            .clone()
            .unwrap();
        assert_eq!(q.tri_total, plates);
        assert_eq!(q.angle_histogram.iter().sum::<usize>(), plates);
        assert!(q.min_angle_deg > 10.0);
        // Bad polygon text is an error, not a commit.
        d.polygon_text = "0, 0\n1".into();
        assert!(app.apply_solid_draft(&d, false).is_err());
    }

    /// Quick-wins round: the Quality dialog loads thresholds from the
    /// project views; relaxing the aspect limit flips the failing count
    /// of a distorted 6:1 plate.
    #[test]
    fn quality_dialog_thresholds_from_project_views() {
        let mut app = test_app();
        let mut m = viewport_poc::edit_model::EditModel::new();
        let ids: Vec<NodeId> = [
            [0.0, 0.0, 0.0],
            [6.0, 0.0, 0.0],
            [6.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
        .iter()
        .map(|p| m.add_node(p[0], p[1], p[2]).unwrap())
        .collect();
        m.add_plate(&ids).unwrap();
        app.project.load_model("t".into(), m);
        app.open_solid_tool(SolidTool::Quality);
        let q = app
            .solids_ui
            .draft
            .as_ref()
            .unwrap()
            .report
            .clone()
            .unwrap();
        assert_eq!(q.quad_failing, 1, "aspect 6 > default 5");
        app.snapview.named.mesh_quality = QualityThresholds {
            max_aspect_ratio: 8.0,
            ..Default::default()
        };
        app.open_solid_tool(SolidTool::Quality);
        let d = app.solids_ui.draft.as_ref().unwrap();
        assert_eq!(d.thresholds.max_aspect_ratio, 8.0);
        let q = d.report.clone().unwrap();
        assert_eq!(q.quad_failing, 0);
        assert!(!q.quad_worst[0].failing);
    }
}
