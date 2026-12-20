//! Selection tools (interaction & selection round, 2026-12): polygon
//! select, select by number, select by property (material / section /
//! structure group / boundary group / plate thickness), select by plane,
//! invert — plus the plate inspector panel and the plate context menu.
//!
//! The geometry and the model filters are GUI-free and unit-tested in
//! `structural_model::select`; this module only collects input and combines
//! the hits into the selection (replace / add / remove).

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use structural_model::select::{
    self as sel, CoordPlane, Matched, MemberOrientation, Plane, PropertyFilter, RuleFilter,
};
use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::NodeId;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::plate::{DEFAULT_THICKNESS, PlateKind};
use viewport_poc::properties::{MaterialId, SectionId};
use viewport_poc::selection::{CombineMode, PlateId, ScreenRegion, SelectionState, SolidId};
use viewport_poc::trf;
use viewport_poc::units::{Quantity, UnitSystem};

use super::super::theme;
use super::p2::{fmt_num, unit_drag};

/// Default plane-select tolerance (m).  A GUI default, not a code value;
/// editable with Reset in the dialog.
pub const DEFAULT_PLANE_TOL: f64 = 1e-3;
/// Default plate-thickness match tolerance (m).
pub const DEFAULT_THICKNESS_TOL: f64 = 1e-4;
/// Screen distance (points) at which a polygon click on the first vertex
/// closes the polygon.
pub const POLYGON_CLOSE_PX: f64 = 8.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SelectTool {
    /// Polygon select in the viewport.
    Polygon,
    /// Select by node / element / plate numbers.
    ById,
    /// Select by material, section, group or plate thickness.
    ByProperty,
    /// Select everything on a plane.
    ByPlane,
    /// Select by rule: storey / grid line / orientation / length
    /// (MODELING M3; feeds Batch Modify and the M2 edit operations).
    ByRule,
    /// Invert the selection among the visible entities.
    Invert,
}

impl SelectTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [SelectTool; 6] = [
        SelectTool::Polygon,
        SelectTool::ById,
        SelectTool::ByProperty,
        SelectTool::ByPlane,
        SelectTool::ByRule,
        SelectTool::Invert,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            SelectTool::Polygon => "Select Polygon",
            SelectTool::ById => "Select by Number",
            SelectTool::ByProperty => "Select by Property",
            SelectTool::ByPlane => "Select Plane",
            SelectTool::ByRule => "Select by Rule",
            SelectTool::Invert => "Invert Selection",
        }
    }
}

/// Polygon being drawn (viewport-local points).
#[derive(Debug, Clone, Default)]
pub struct PolygonPick {
    pub pts: Vec<[f64; 2]>,
}

impl PolygonPick {
    /// Add a vertex; returns `true` when the click closes the polygon (on the
    /// first vertex with ≥ 3 vertices).  Clicks on the last vertex (the
    /// second click of a double-click) are ignored.
    pub fn click(&mut self, p: [f64; 2]) -> bool {
        let near = |a: [f64; 2], d: f64| (a[0] - p[0]).hypot(a[1] - p[1]) <= d;
        if self.pts.len() >= 3 && near(self.pts[0], POLYGON_CLOSE_PX) {
            return true;
        }
        if self.pts.last().is_some_and(|&l| near(l, 3.0)) {
            return false;
        }
        self.pts.push(p);
        false
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PropKind {
    #[default]
    Material,
    Section,
    StructureGroup,
    BoundaryGroup,
    PlateThickness,
}

impl PropKind {
    pub const ALL: [PropKind; 5] = [
        PropKind::Material,
        PropKind::Section,
        PropKind::StructureGroup,
        PropKind::BoundaryGroup,
        PropKind::PlateThickness,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            PropKind::Material => "Material (members + plates)",
            PropKind::Section => "Section (members)",
            PropKind::StructureGroup => "Structure group (elements)",
            PropKind::BoundaryGroup => "Boundary group (nodes)",
            PropKind::PlateThickness => "Plate thickness",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PlaneDef {
    #[default]
    Coordinate,
    ThreeNodes,
}

#[derive(Debug, Clone, Default)]
pub struct ByIdDraft {
    pub nodes: String,
    pub members: String,
    pub plates: String,
    pub mode: CombineMode,
    pub report: Option<String>,
    pub error: Option<String>,
}

#[derive(Debug, Clone)]
pub struct ByPropDraft {
    pub kind: PropKind,
    pub material: Option<MaterialId>,
    pub section: Option<SectionId>,
    pub group: String,
    pub thickness: f64,
    pub tol: f64,
    pub mode: CombineMode,
    pub report: Option<String>,
    pub error: Option<String>,
}

#[derive(Debug, Clone)]
pub struct ByPlaneDraft {
    pub def: PlaneDef,
    pub plane: CoordPlane,
    pub offset: f64,
    pub nodes: [String; 3],
    pub tol: f64,
    pub want_nodes: bool,
    pub want_members: bool,
    pub want_plates: bool,
    pub mode: CombineMode,
    pub report: Option<String>,
    pub error: Option<String>,
}

/// Rule-selector draft (MODELING M3): each criterion can be switched
/// on/off; enabled criteria combine with AND.
#[derive(Debug, Clone)]
pub struct ByRuleDraft {
    pub use_storey: bool,
    pub storey: u32,
    pub use_grid: bool,
    pub grid: u32,
    pub use_orientation: bool,
    pub orientation: MemberOrientation,
    pub orientation_tol_deg: f64,
    pub use_length: bool,
    pub min_length: f64,
    pub max_length: f64,
    pub tol: f64,
    pub mode: CombineMode,
    pub report: Option<String>,
    pub error: Option<String>,
}

impl ByRuleDraft {
    fn filter(&self) -> RuleFilter {
        RuleFilter {
            storey: self.use_storey.then_some(self.storey),
            grid: self.use_grid.then_some(self.grid),
            orientation: self.use_orientation.then_some(self.orientation),
            min_length: self.use_length.then_some(self.min_length),
            max_length: self.use_length.then_some(self.max_length),
            tol: self.tol,
            orientation_tol_deg: self.orientation_tol_deg,
        }
    }
}

/// Inspector edit buffer for a single selected plate.
#[derive(Debug, Clone, PartialEq)]
pub struct PlateEdit {
    pub id: u32,
    pub thickness: f64,
    pub material: Option<u32>,
    pub kind: PlateKind,
}

#[derive(Default)]
pub struct SelectUi {
    pub polygon: Option<PolygonPick>,
    pub by_id: Option<ByIdDraft>,
    pub by_prop: Option<ByPropDraft>,
    pub by_plane: Option<ByPlaneDraft>,
    pub by_rule: Option<ByRuleDraft>,
    pub plate_edit: Option<PlateEdit>,
}

impl SelectUi {
    pub fn any_dialog_open(&self) -> bool {
        self.by_id.is_some()
            || self.by_prop.is_some()
            || self.by_plane.is_some()
            || self.by_rule.is_some()
    }
    pub fn close_dialogs(&mut self) {
        self.by_id = None;
        self.by_prop = None;
        self.by_plane = None;
        self.by_rule = None;
    }
}

fn matched_states(m: Matched) -> Vec<SelectionState> {
    let mut v: Vec<SelectionState> = m.nodes.into_iter().map(SelectionState::Node).collect();
    v.extend(m.members.into_iter().map(SelectionState::Member));
    v.extend(
        m.plates
            .into_iter()
            .map(|p| SelectionState::Plate(PlateId(p))),
    );
    v
}

fn summary(m: &Matched) -> String {
    trf!(
        "Matched {} node(s), {} member(s), {} plate(s)",
        "匹配 {} 个节点、{} 个构件、{} 个板单元",
        m.nodes.len(),
        m.members.len(),
        m.plates.len()
    )
}

impl ViewportApp {
    pub(crate) fn open_select_tool(&mut self, tool: SelectTool) {
        match tool {
            SelectTool::Polygon => {
                // Modal tools are exclusive with M1 modeling mode.
                self.draw.modeling = false;
                self.draw.points.clear();
                self.select_ui.polygon = Some(PolygonPick::default());
                self.messages.push(AppMessage::info(tr(
                    "Polygon select: click vertices; click the first vertex, double-click, Enter or right-click to close; Backspace removes the last vertex; Esc cancels.",
                )));
            }
            SelectTool::ById => {
                if self.select_ui.by_id.is_none() {
                    self.select_ui.by_id = Some(ByIdDraft::default());
                }
            }
            SelectTool::ByProperty => {
                if self.select_ui.by_prop.is_none() {
                    self.select_ui.by_prop = Some(ByPropDraft {
                        kind: PropKind::Material,
                        material: None,
                        section: None,
                        group: String::new(),
                        thickness: DEFAULT_THICKNESS,
                        tol: DEFAULT_THICKNESS_TOL,
                        mode: CombineMode::Replace,
                        report: None,
                        error: None,
                    });
                }
            }
            SelectTool::ByPlane => {
                if self.select_ui.by_plane.is_none() {
                    self.select_ui.by_plane = Some(ByPlaneDraft {
                        def: PlaneDef::Coordinate,
                        plane: CoordPlane::XY,
                        offset: 0.0,
                        nodes: Default::default(),
                        tol: DEFAULT_PLANE_TOL,
                        want_nodes: true,
                        want_members: true,
                        want_plates: true,
                        mode: CombineMode::Replace,
                        report: None,
                        error: None,
                    });
                }
            }
            SelectTool::ByRule => {
                if self.select_ui.by_rule.is_none() {
                    let (storey, grid) = self
                        .project
                        .model
                        .as_ref()
                        .map(|m| {
                            let d = &m.loads().storey;
                            (
                                d.storeys.first().map(|s| s.id).unwrap_or(0),
                                d.grids.first().map(|g| g.id).unwrap_or(0),
                            )
                        })
                        .unwrap_or((0, 0));
                    self.select_ui.by_rule = Some(ByRuleDraft {
                        use_storey: storey != 0,
                        storey,
                        use_grid: false,
                        grid,
                        use_orientation: false,
                        orientation: MemberOrientation::Column,
                        orientation_tol_deg: sel::DEFAULT_ORIENTATION_TOL_DEG,
                        use_length: false,
                        min_length: 0.0,
                        max_length: 10.0,
                        tol: self.param_prefs.drive_tol,
                        mode: CombineMode::Replace,
                        report: None,
                        error: None,
                    });
                }
            }
            SelectTool::Invert => self.invert_selection(),
        }
    }

    /// Close the polygon and select (`mode` from the modifiers held).
    pub(crate) fn finish_polygon(&mut self, screen: [f64; 2], mode: CombineMode) {
        let Some(poly) = self.select_ui.polygon.take() else {
            return;
        };
        match ScreenRegion::polygon(poly.pts) {
            Some(region) => self.region_select(&region, screen, mode),
            None => self.messages.push(AppMessage::warning(tr(
                "Polygon select needs at least 3 vertices — cancelled.",
            ))),
        }
    }

    fn apply_by_id(&mut self, d: &ByIdDraft) -> Result<String, String> {
        let parse = |s: &str| sel::parse_id_list(s).map_err(|e| e.message());
        let (n, e, p) = (parse(&d.nodes)?, parse(&d.members)?, parse(&d.plates)?);
        let m = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let r = sel::by_ids(m, &n, &e, &p);
        let mut msg = summary(&r.matched);
        let missing = r.missing_nodes.len() + r.missing_members.len() + r.missing_plates.len();
        if missing > 0 {
            let mut parts = Vec::new();
            for (ids, en, zh) in [
                (&r.missing_nodes, "nodes", "节点"),
                (&r.missing_members, "elements", "单元"),
                (&r.missing_plates, "plates", "板"),
            ] {
                if !ids.is_empty() {
                    parts.push(format!(
                        "{} {}",
                        if viewport_poc::i18n::is_zh() { zh } else { en },
                        sel::format_id_list(ids)
                    ));
                }
            }
            msg.push_str(&trf!(
                "; not in the model: {}",
                "；模型中不存在：{}",
                parts.join(", ")
            ));
        }
        self.apply_selection_hits(d.mode, matched_states(r.matched));
        Ok(msg)
    }

    fn apply_by_prop(&mut self, d: &ByPropDraft) -> Result<String, String> {
        let f = match d.kind {
            PropKind::Material => PropertyFilter::Material(d.material),
            PropKind::Section => PropertyFilter::Section(
                d.section
                    .ok_or_else(|| tr("Choose a section").to_string())?,
            ),
            PropKind::StructureGroup | PropKind::BoundaryGroup if d.group.is_empty() => {
                return Err(tr("Choose a group").to_string());
            }
            PropKind::StructureGroup => PropertyFilter::StructureGroup(d.group.clone()),
            PropKind::BoundaryGroup => PropertyFilter::BoundaryGroup(d.group.clone()),
            PropKind::PlateThickness => PropertyFilter::PlateThickness {
                thickness: d.thickness,
                tol: d.tol,
            },
        };
        let m = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let r = sel::by_property(m, &f);
        let msg = summary(&r);
        self.apply_selection_hits(d.mode, matched_states(r));
        Ok(msg)
    }

    fn apply_by_plane(&mut self, d: &ByPlaneDraft) -> Result<String, String> {
        let m = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let plane = match d.def {
            PlaneDef::Coordinate => Plane::coord(d.plane, d.offset),
            PlaneDef::ThreeNodes => {
                let mut p = [[0.0; 3]; 3];
                for (k, t) in d.nodes.iter().enumerate() {
                    let id: u32 = t.trim().parse().map_err(|_| {
                        trf!(
                            "node {}: enter a node number",
                            "节点 {}：请输入节点号",
                            k + 1
                        )
                    })?;
                    let n = m
                        .node(NodeId(id))
                        .ok_or_else(|| trf!("node {} does not exist", "节点 {} 不存在", id))?;
                    p[k] = [n.x, n.y, n.z];
                }
                Plane::through(p[0], p[1], p[2])
                    .map_err(|_| tr("The three nodes are collinear — no plane").to_string())?
            }
        };
        let mut r = sel::on_plane(m, &plane, d.tol);
        if !d.want_nodes {
            r.nodes.clear();
        }
        if !d.want_members {
            r.members.clear();
        }
        if !d.want_plates {
            r.plates.clear();
        }
        let msg = summary(&r);
        self.apply_selection_hits(d.mode, matched_states(r));
        Ok(msg)
    }

    fn apply_by_rule(&mut self, d: &ByRuleDraft) -> Result<String, String> {
        let m = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let r = sel::by_rule(m, &d.filter())?;
        let msg = summary(&r);
        self.apply_selection_hits(d.mode, matched_states(r));
        Ok(msg)
    }

    /// Open *Plate Thickness / Type* for the given plates (inspector, context
    /// menu, double-click).
    pub(crate) fn open_plate_props_for(&mut self, ids: &[u32]) {
        self.open_plate_tool(super::plate::PlateTool::Properties);
        let first = ids
            .first()
            .and_then(|&id| self.project.model.as_ref()?.plates().plate(id).cloned());
        if let Some(d) = self.plates_ui.draft.as_mut() {
            d.ids_text = sel::format_id_list(ids);
            if let Some(p) = first {
                d.thickness = p.thickness;
                d.material = p.material.map(MaterialId);
                d.kind = p.kind;
            }
        }
    }

    /// Open *Assign Pressure Loads* for the given plates.
    pub(crate) fn open_plate_pressure_for(&mut self, ids: &[u32]) {
        self.open_plate_tool(super::plate::PlateTool::Pressure);
        if let Some(d) = self.plates_ui.draft.as_mut() {
            d.ids_text = sel::format_id_list(ids);
        }
    }

    /// Selected plate numbers (or just `target` when it is not part of the
    /// selection).
    pub(crate) fn plate_targets_of(&self, target: PlateId) -> Vec<u32> {
        if self.selected.contains_plate(target) {
            self.selected.plates().iter().map(|p| p.0).collect()
        } else {
            vec![target.0]
        }
    }
}

fn mode_row(ui: &mut egui::Ui, mode: &mut CombineMode) {
    ui.horizontal_wrapped(|ui| {
        for m in CombineMode::ALL {
            ui.radio_value(mode, m, trs(m.label()));
        }
    });
}

fn report_ui(ui: &mut egui::Ui, report: &Option<String>, error: &Option<String>) {
    if let Some(e) = error {
        ui.colored_label(ui.visuals().error_fg_color, e.as_str());
    } else if let Some(r) = report {
        ui.label(theme::small(r.as_str()));
    }
}

/// Footer buttons; returns `(apply, close)`.
fn footer(ui: &mut egui::Ui) -> (bool, bool) {
    let mut out = (false, false);
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button(tr("Select")).clicked() {
            out.0 = true;
        }
        if ui.button(tr("Close")).clicked() {
            out.1 = true;
        }
    });
    out
}

fn by_id_ui(ui: &mut egui::Ui, d: &mut ByIdDraft, app: &ViewportApp) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    ui.label(theme::small(tr(
        "Numbers and ranges separated by commas or blanks, e.g. 1,3,5-9 · 10to20 · 1to9by2. Leave a field empty to skip it.",
    )));
    egui::Grid::new("sel_by_id")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            let rows: [(&str, &mut String, usize); 3] = [
                ("Nodes", &mut d.nodes, m.nodes().len()),
                ("Elements", &mut d.members, m.members().len()),
                ("Plates", &mut d.plates, m.plates().plates.len()),
            ];
            for (label, text, n) in rows {
                ui.label(trs(label));
                ui.add_sized(
                    [220.0, 20.0],
                    egui::TextEdit::singleline(text).hint_text("1,3,5-9"),
                );
                ui.label(theme::small(trf!("{} in the model", "模型中共 {} 个", n)));
                ui.end_row();
            }
        });
    mode_row(ui, &mut d.mode);
}

fn by_prop_ui(ui: &mut egui::Ui, d: &mut ByPropDraft, app: &ViewportApp, units: UnitSystem) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    egui::Grid::new("sel_by_prop")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Select by"));
            egui::ComboBox::from_id_salt("sel_prop_kind")
                .selected_text(trs(d.kind.label()))
                .show_ui(ui, |ui| {
                    for k in PropKind::ALL {
                        ui.selectable_value(&mut d.kind, k, trs(k.label()));
                    }
                });
            ui.label("");
            ui.end_row();
            match d.kind {
                PropKind::Material => {
                    ui.label(tr("Material"));
                    let cur = d
                        .material
                        .and_then(|id| m.materials().iter().find(|x| x.id == id))
                        .map(|x| x.name.clone());
                    egui::ComboBox::from_id_salt("sel_prop_mat")
                        .selected_text(cur.unwrap_or_else(|| tr("(none assigned)").to_string()))
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut d.material, None, tr("(none assigned)"));
                            for x in m.materials() {
                                ui.selectable_value(&mut d.material, Some(x.id), &x.name);
                            }
                        });
                    ui.label("");
                    ui.end_row();
                }
                PropKind::Section => {
                    ui.label(tr("Section"));
                    let cur = d
                        .section
                        .and_then(|id| m.sections().iter().find(|x| x.id == id))
                        .map(|x| x.name.clone());
                    egui::ComboBox::from_id_salt("sel_prop_sec")
                        .selected_text(cur.unwrap_or_else(|| tr("(choose)").to_string()))
                        .show_ui(ui, |ui| {
                            for x in m.sections() {
                                ui.selectable_value(&mut d.section, Some(x.id), &x.name);
                            }
                        });
                    ui.label("");
                    ui.end_row();
                }
                PropKind::StructureGroup | PropKind::BoundaryGroup => {
                    let cs = m.construction();
                    let groups = if d.kind == PropKind::StructureGroup {
                        &cs.structure_groups
                    } else {
                        &cs.boundary_groups
                    };
                    ui.label(tr("Group"));
                    let text = if d.group.is_empty() {
                        tr("(choose)").to_string()
                    } else {
                        d.group.clone()
                    };
                    egui::ComboBox::from_id_salt("sel_prop_grp")
                        .selected_text(text)
                        .show_ui(ui, |ui| {
                            for g in groups {
                                ui.selectable_value(&mut d.group, g.name.clone(), &g.name);
                            }
                        });
                    ui.label(theme::small(trf!("{} group(s)", "{} 个组", groups.len())));
                    ui.end_row();
                }
                PropKind::PlateThickness => {
                    ui.label(tr("Thickness"));
                    ui.add(
                        unit_drag(&mut d.thickness, units, Quantity::Length)
                            .speed(0.001 * units.factor(Quantity::Length))
                            .range(0.0..=100.0),
                    );
                    let list = sel::plate_thicknesses(m);
                    ui.menu_button(tr("From model…"), |ui| {
                        for t in list {
                            let l = format!(
                                "{} {}",
                                fmt_num(units.to_display(Quantity::Length, t)),
                                units.label(Quantity::Length)
                            );
                            if ui.button(l).clicked() {
                                d.thickness = t;
                                ui.close();
                            }
                        }
                    });
                    ui.end_row();
                    ui.label(tr("Tolerance"));
                    ui.add(
                        unit_drag(&mut d.tol, units, Quantity::Length)
                            .speed(1e-5 * units.factor(Quantity::Length))
                            .range(0.0..=1.0),
                    );
                    if theme::reset_button(ui, d.tol != DEFAULT_THICKNESS_TOL) {
                        d.tol = DEFAULT_THICKNESS_TOL;
                    }
                    ui.end_row();
                }
            }
        });
    if d.kind == PropKind::StructureGroup {
        ui.label(theme::small(tr("Structure groups list beam / truss / cable elements (Construction Stage › Define Groups).")));
    }
    mode_row(ui, &mut d.mode);
}

fn by_plane_ui(ui: &mut egui::Ui, d: &mut ByPlaneDraft, app: &ViewportApp, units: UnitSystem) {
    if app.project.model.is_none() {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.radio_value(&mut d.def, PlaneDef::Coordinate, tr("Coordinate plane"));
        ui.radio_value(&mut d.def, PlaneDef::ThreeNodes, tr("Through 3 nodes"));
    });
    egui::Grid::new("sel_by_plane")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            match d.def {
                PlaneDef::Coordinate => {
                    ui.label(tr("Plane"));
                    egui::ComboBox::from_id_salt("sel_plane_kind")
                        .selected_text(trs(d.plane.label()))
                        .show_ui(ui, |ui| {
                            for p in CoordPlane::ALL {
                                ui.selectable_value(&mut d.plane, p, trs(p.label()));
                            }
                        });
                    ui.label("");
                    ui.end_row();
                    ui.label(tr("Offset (global)"));
                    ui.add(
                        unit_drag(&mut d.offset, units, Quantity::Length)
                            .speed(0.01 * units.factor(Quantity::Length)),
                    );
                    if theme::reset_button(ui, d.offset != 0.0) {
                        d.offset = 0.0;
                    }
                    ui.end_row();
                }
                PlaneDef::ThreeNodes => {
                    ui.label(tr("Nodes"));
                    ui.horizontal(|ui| {
                        for t in d.nodes.iter_mut() {
                            ui.add(egui::TextEdit::singleline(t).desired_width(56.0));
                        }
                        // Snap & views round: pick the three nodes in the
                        // viewport (node snap, one after another).
                        super::snapview::pick_button(ui, super::snapview::PickTarget::PlaneNode(0));
                    });
                    let sel_nodes = app.selected.nodes();
                    if ui
                        .add_enabled(
                            sel_nodes.len() >= 3,
                            egui::Button::new(tr("From selection")).small(),
                        )
                        .on_hover_text(tr("Use the first three selected nodes"))
                        .clicked()
                    {
                        for (k, n) in sel_nodes.iter().take(3).enumerate() {
                            d.nodes[k] = n.0.to_string();
                        }
                    }
                    ui.end_row();
                }
            }
            ui.label(tr("Tolerance"));
            ui.add(
                unit_drag(&mut d.tol, units, Quantity::Length)
                    .speed(1e-4 * units.factor(Quantity::Length))
                    .range(0.0..=1e3),
            );
            if theme::reset_button(ui, d.tol != DEFAULT_PLANE_TOL) {
                d.tol = DEFAULT_PLANE_TOL;
            }
            ui.end_row();
        });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Select:"));
        ui.checkbox(&mut d.want_nodes, tr("Nodes"));
        ui.checkbox(&mut d.want_members, tr("Elements"));
        ui.checkbox(&mut d.want_plates, tr("Plates"));
    });
    ui.label(theme::small(tr(
        "Elements are selected when both end nodes lie on the plane, plates when all corner nodes do (distance ≤ tolerance).",
    )));
    mode_row(ui, &mut d.mode);
}

fn by_rule_ui(ui: &mut egui::Ui, d: &mut ByRuleDraft, app: &ViewportApp, units: UnitSystem) {
    let Some(m) = app.project.model.as_ref() else {
        ui.label(tr("No model loaded"));
        return;
    };
    ui.label(theme::small(tr(
        "Enabled rules combine with AND. The result is a selection set for Batch Modify and the edit operations.",
    )));
    let data = &m.loads().storey;
    egui::Grid::new("sel_by_rule")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.checkbox(&mut d.use_storey, tr("Storey"));
            let sname = data
                .storey(d.storey)
                .map(|s| s.name.clone())
                .unwrap_or_else(|| tr("(none)").to_string());
            egui::ComboBox::from_id_salt("sel_rule_storey")
                .selected_text(sname)
                .show_ui(ui, |ui| {
                    for s in &data.storeys {
                        ui.selectable_value(&mut d.storey, s.id, &s.name);
                    }
                });
            ui.label(theme::small(trf!(
                "{} storey(s) defined",
                "已定义 {} 个楼层",
                data.storeys.len()
            )));
            ui.end_row();
            ui.checkbox(&mut d.use_grid, tr("Grid line"));
            let gname = data
                .grids
                .iter()
                .find(|g| g.id == d.grid)
                .map(|g| {
                    format!(
                        "{} ({}, {})",
                        g.label,
                        trs(g.kind.label()),
                        fmt_num(g.position)
                    )
                })
                .unwrap_or_else(|| tr("(none)").to_string());
            egui::ComboBox::from_id_salt("sel_rule_grid")
                .selected_text(gname)
                .show_ui(ui, |ui| {
                    for g in &data.grids {
                        ui.selectable_value(
                            &mut d.grid,
                            g.id,
                            format!(
                                "{} ({}, {})",
                                g.label,
                                trs(g.kind.label()),
                                fmt_num(g.position)
                            ),
                        );
                    }
                });
            ui.label(theme::small(trf!(
                "{} grid line(s) defined",
                "已定义 {} 条轴线",
                data.grids.len()
            )));
            ui.end_row();
            ui.checkbox(&mut d.use_orientation, tr("Orientation"));
            egui::ComboBox::from_id_salt("sel_rule_orientation")
                .selected_text(trs(d.orientation.label()))
                .show_ui(ui, |ui| {
                    for o in MemberOrientation::ALL {
                        ui.selectable_value(&mut d.orientation, o, trs(o.label()));
                    }
                });
            ui.horizontal(|ui| {
                ui.label(tr("Angle tol. (deg)"));
                ui.add(
                    egui::DragValue::new(&mut d.orientation_tol_deg)
                        .speed(0.5)
                        .range(0.0..=44.0),
                );
                if theme::reset_button(
                    ui,
                    d.orientation_tol_deg != sel::DEFAULT_ORIENTATION_TOL_DEG,
                ) {
                    d.orientation_tol_deg = sel::DEFAULT_ORIENTATION_TOL_DEG;
                }
            });
            ui.end_row();
            ui.checkbox(&mut d.use_length, tr("Length range"));
            ui.horizontal(|ui| {
                ui.label(tr("Min"));
                ui.add(
                    unit_drag(&mut d.min_length, units, Quantity::Length)
                        .speed(0.05 * units.factor(Quantity::Length))
                        .range(0.0..=1e5),
                );
                ui.label(tr("Max"));
                ui.add(
                    unit_drag(&mut d.max_length, units, Quantity::Length)
                        .speed(0.05 * units.factor(Quantity::Length))
                        .range(0.0..=1e5),
                );
            });
            ui.label(theme::small(tr("Members only")));
            ui.end_row();
            ui.label(tr("Tolerance"));
            ui.add(
                unit_drag(&mut d.tol, units, Quantity::Length)
                    .speed(1e-4 * units.factor(Quantity::Length))
                    .range(0.0..=1.0),
            );
            if theme::reset_button(ui, d.tol != structural_model::storey::DEFAULT_DRIVE_TOL) {
                d.tol = structural_model::storey::DEFAULT_DRIVE_TOL;
            }
            ui.end_row();
        });
    // Live preview count (same filter as Apply).
    match sel::by_rule(m, &d.filter()) {
        Ok(r) => {
            ui.label(theme::small(summary(&r)));
        }
        Err(e) => {
            ui.label(theme::small(&e));
        }
    }
    ui.label(theme::small(tr(
        "Orientation / length rules match members only. Storey assignment includes manual overrides; grid capture uses the tolerance.",
    )));
    mode_row(ui, &mut d.mode);
}

macro_rules! dialog {
    ($app:expr, $ctx:expr, $field:ident, $title:expr, $body:expr, $apply:ident) => {{
        if let Some(mut d) = $app.select_ui.$field.take() {
            let units = $app.display_units();
            let title = trs($title);
            let id = egui::Id::unique(("nx_select", $title));
            let mut open = true;
            let (mut apply, mut close) = (false, false);
            egui::Window::new(title.clone())
                .id(id)
                .collapsible(true)
                .resizable(false)
                .default_pos(egui::pos2(760.0, 260.0))
                .default_width(460.0)
                .dockable($ctx, id, title)
                .open(&mut open)
                .show_scrolled_ro($ctx, |ui| {
                    ui.set_max_width(560.0);
                    #[allow(clippy::redundant_closure_call)]
                    ($body)(ui, &mut d, &*$app, units);
                    report_ui(ui, &d.report, &d.error);
                    (apply, close) = footer(ui);
                });
            if apply {
                match $app.$apply(&d) {
                    Ok(r) => {
                        d.report = Some(r);
                        d.error = None;
                    }
                    Err(e) => d.error = Some(e),
                }
            }
            if open && !close {
                $app.select_ui.$field = Some(d);
            }
        }
    }};
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    dialog!(
        app,
        ctx,
        by_id,
        SelectTool::ById.label(),
        |ui: &mut egui::Ui, d: &mut ByIdDraft, a: &ViewportApp, _u: UnitSystem| by_id_ui(ui, d, a),
        apply_by_id
    );
    dialog!(
        app,
        ctx,
        by_prop,
        SelectTool::ByProperty.label(),
        |ui: &mut egui::Ui, d: &mut ByPropDraft, a: &ViewportApp, u: UnitSystem| by_prop_ui(
            ui, d, a, u
        ),
        apply_by_prop
    );
    dialog!(
        app,
        ctx,
        by_rule,
        SelectTool::ByRule.label(),
        |ui: &mut egui::Ui, d: &mut ByRuleDraft, a: &ViewportApp, u: UnitSystem| by_rule_ui(
            ui, d, a, u
        ),
        apply_by_rule
    );
    dialog!(
        app,
        ctx,
        by_plane,
        SelectTool::ByPlane.label(),
        |ui: &mut egui::Ui, d: &mut ByPlaneDraft, a: &ViewportApp, u: UnitSystem| by_plane_ui(
            ui, d, a, u
        ),
        apply_by_plane
    );
}

// ── Plate inspector (single plate selected) ─────────────────────────────

pub(crate) fn show_plate_panel(app: &mut ViewportApp, ui: &mut egui::Ui, id: PlateId) {
    let units = app.display_units();
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let Some(p) = model.plates().plate(id.0).cloned() else {
        ui.label(trf!(
            "Plate {} no longer exists",
            "板单元 {} 已不存在",
            id.0
        ));
        return;
    };
    let n_press = model
        .plates()
        .pressures
        .iter()
        .filter(|l| l.plate == id.0)
        .count();
    let materials: Vec<(u32, String)> = model
        .materials()
        .iter()
        .map(|x| (x.id.0, x.name.clone()))
        .collect();
    let stored = PlateEdit {
        id: p.id,
        thickness: p.thickness,
        material: p.material,
        kind: p.kind,
    };
    if app
        .select_ui
        .plate_edit
        .as_ref()
        .is_none_or(|e| e.id != id.0)
    {
        app.select_ui.plate_edit = Some(stored.clone());
    }
    let Some(mut e) = app.select_ui.plate_edit.take() else {
        return;
    };
    ui.strong(trf!("Plate P{}", "板单元 P{}", p.id));
    ui.label(theme::small(trf!(
        "Nodes: {} · pressure loads: {}",
        "节点：{} · 压力荷载：{} 个",
        p.nodes
            .iter()
            .map(|n| n.to_string())
            .collect::<Vec<_>>()
            .join(", "),
        n_press
    )));
    egui::Grid::new("plate_inspector")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Thickness"));
            ui.add(
                unit_drag(&mut e.thickness, units, Quantity::Length)
                    .speed(0.001 * units.factor(Quantity::Length))
                    .range(1e-6..=100.0),
            );
            if theme::reset_button(ui, e.thickness != DEFAULT_THICKNESS) {
                e.thickness = DEFAULT_THICKNESS;
            }
            ui.end_row();
            ui.label(tr("Material"));
            let cur = e
                .material
                .and_then(|m| materials.iter().find(|x| x.0 == m))
                .map(|x| x.1.clone());
            egui::ComboBox::from_id_salt("plate_insp_mat")
                .selected_text(cur.unwrap_or_else(|| tr("(default)").to_string()))
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut e.material, None, tr("(default)"));
                    for (mid, name) in &materials {
                        ui.selectable_value(&mut e.material, Some(*mid), name);
                    }
                });
            if theme::reset_button(ui, e.material.is_some()) {
                e.material = None;
            }
            ui.end_row();
            ui.label(tr("Plate type"));
            egui::ComboBox::from_id_salt("plate_insp_kind")
                .selected_text(trs(e.kind.label()))
                .show_ui(ui, |ui| {
                    for k in PlateKind::ALL {
                        ui.selectable_value(&mut e.kind, k, trs(k.label()));
                    }
                });
            if theme::reset_button(ui, e.kind != PlateKind::Thin) {
                e.kind = PlateKind::Thin;
            }
            ui.end_row();
        });
    let dirty = e != stored;
    let mut apply = false;
    let mut revert = false;
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(dirty, egui::Button::new(tr("Apply")))
            .on_hover_text(tr("Apply to this plate (undoable)"))
            .clicked()
        {
            apply = true;
        }
        if ui
            .add_enabled(dirty, egui::Button::new(tr("Revert")))
            .clicked()
        {
            revert = true;
        }
        if ui.button(tr("Pressure loads…")).clicked() {
            app.open_plate_pressure_for(&[p.id]);
        }
    });
    ui.horizontal_wrapped(|ui| {
        if ui
            .button(tr("Delete"))
            .on_hover_text(tr(
                "Delete the plate and its pressure loads (single undo step)",
            ))
            .clicked()
        {
            app.delete_selection();
        }
        if ui.button(tr("Hide")).clicked() {
            app.hide_selected();
        }
    });
    if revert {
        e = stored;
    } else if apply {
        let e2 = e.clone();
        let label = trf!(
            "Plate P{}: thickness / material / type",
            "板单元 P{}：厚度 / 材料 / 类型",
            e2.id
        );
        let ok = app.commit_prop(label, |m| {
            m.edit_plates(|pd| {
                if let Some(q) = pd.plates.iter_mut().find(|q| q.id == e2.id) {
                    q.thickness = e2.thickness;
                    q.material = e2.material;
                    q.kind = e2.kind;
                }
            })
        });
        if !ok {
            e = stored;
        }
    }
    app.select_ui.plate_edit = Some(e);
}

// ── Context menu: plate ──────────────────────────────────────────────────

pub(crate) fn plate_context_menu(app: &mut ViewportApp, ui: &mut egui::Ui, id: PlateId) {
    ui.label(egui::RichText::new(trf!("Plate P{}", "板单元 P{}", id.0)).strong());
    ui.separator();
    let target = SelectionState::Plate(id);
    let multi = app.selected.contains_state(target) && app.selected.len() > 1;
    let del = if multi {
        trf!(
            "Delete selection ({})",
            "删除选择（{}）",
            app.selected.len()
        )
    } else {
        tr("Delete plate (with its pressure loads)").to_string()
    };
    if ui.button(del).clicked() {
        app.delete_target_or_selection(target);
        ui.close();
    }
    if ui
        .button(trs(if multi {
            "Hide selection"
        } else {
            "Hide plate"
        }))
        .clicked()
    {
        app.hide_target_or_selection(target);
        ui.close();
    }
    if ui.button(tr("Hide others")).clicked() {
        if !app.selected.contains_state(target) {
            app.select_only(target);
        }
        app.hide_others_for_selection();
        ui.close();
    }
    if ui.button(tr("Show all")).clicked() {
        app.show_all_hidden();
        ui.close();
    }
    super::batch::context_menu_item(app, ui, target);
    ui.separator();
    if ui.button(tr("Plate thickness / type…")).clicked() {
        let ids = app.plate_targets_of(id);
        app.open_plate_props_for(&ids);
        ui.close();
    }
    if ui.button(tr("Assign pressure loads…")).clicked() {
        let ids = app.plate_targets_of(id);
        app.open_plate_pressure_for(&ids);
        ui.close();
    }
    if ui.button(tr("Select plates with this thickness")).clicked() {
        let t = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.plates().plate(id.0).map(|p| p.thickness));
        if let Some(t) = t
            && let Some(m) = app.project.model.as_ref()
        {
            let r = sel::by_property(
                m,
                &PropertyFilter::PlateThickness {
                    thickness: t,
                    tol: DEFAULT_THICKNESS_TOL,
                },
            );
            app.apply_selection_hits(CombineMode::Replace, matched_states(r));
        }
        ui.close();
    }
}

// ── Solid inspector (single solid selected; minimal, dialogs round adds
// editing) ───────────────────────────────────────────────────────────────

pub(crate) fn show_solid_panel(app: &mut ViewportApp, ui: &mut egui::Ui, id: SolidId) {
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let Some(sd) = model.solids().solid(id.0).cloned() else {
        ui.label(trf!(
            "Solid {} no longer exists",
            "实体单元 {} 已不存在",
            id.0
        ));
        return;
    };
    let n_press = model
        .solids()
        .pressures
        .iter()
        .filter(|l| l.solid == id.0)
        .count();
    let material = sd
        .material
        .and_then(|m| model.materials().iter().find(|x| x.id.0 == m))
        .map(|x| x.name.clone());
    ui.strong(trf!("Solid S{}", "实体单元 S{}", sd.id));
    ui.label(theme::small(trs(sd.kind.label())));
    ui.label(theme::small(trf!(
        "Nodes: {} · face pressure loads: {}",
        "节点：{} · 面压力荷载：{} 个",
        sd.nodes
            .iter()
            .map(|n| n.to_string())
            .collect::<Vec<_>>()
            .join(", "),
        n_press
    )));
    egui::Grid::new("solid_inspector")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Material"));
            ui.label(material.unwrap_or_else(|| tr("(default)").to_string()));
            ui.end_row();
            ui.label(tr("Integration"));
            ui.label(trs(sd.integration.label()));
            ui.end_row();
        });
    ui.horizontal_wrapped(|ui| {
        if ui
            .button(tr("Delete"))
            .on_hover_text(tr(
                "Delete the solid and its face pressure loads (single undo step)",
            ))
            .clicked()
        {
            app.delete_selection();
        }
        if ui.button(tr("Hide")).clicked() {
            app.hide_selected();
        }
    });
}

// ── Context menu: solid ──────────────────────────────────────────────────

pub(crate) fn solid_context_menu(app: &mut ViewportApp, ui: &mut egui::Ui, id: SolidId) {
    ui.label(egui::RichText::new(trf!("Solid S{}", "实体单元 S{}", id.0)).strong());
    ui.separator();
    let target = SelectionState::Solid(id);
    let multi = app.selected.contains_state(target) && app.selected.len() > 1;
    let del = if multi {
        trf!(
            "Delete selection ({})",
            "删除选择（{}）",
            app.selected.len()
        )
    } else {
        tr("Delete solid (with its face pressure loads)").to_string()
    };
    if ui.button(del).clicked() {
        app.delete_target_or_selection(target);
        ui.close();
    }
    if ui
        .button(trs(if multi {
            "Hide selection"
        } else {
            "Hide solid"
        }))
        .clicked()
    {
        app.hide_target_or_selection(target);
        ui.close();
    }
    if ui.button(tr("Hide others")).clicked() {
        if !app.selected.contains_state(target) {
            app.select_only(target);
        }
        app.hide_others_for_selection();
        ui.close();
    }
    if ui.button(tr("Show all")).clicked() {
        app.show_all_hidden();
        ui.close();
    }
}

/// Selection entries for the empty-space context menu.
pub(crate) fn selection_menu_items(app: &mut ViewportApp, ui: &mut egui::Ui) {
    if ui.button(tr("Select all")).clicked() {
        app.select_all_visible();
        ui.close();
    }
    if ui
        .add_enabled(
            app.scene.is_some(),
            egui::Button::new(trs(SelectTool::Invert.label())),
        )
        .clicked()
    {
        app.invert_selection();
        ui.close();
    }
    {
        use super::snapview::SvCmd;
        let c = SvCmd::SelectPrevious;
        if ui
            .add_enabled(
                app.sv_command_enabled(c).is_ok(),
                egui::Button::new(trs(c.label())),
            )
            .clicked()
        {
            app.execute_sv(c);
            ui.close();
        }
    }
    for t in [
        SelectTool::Polygon,
        SelectTool::ById,
        SelectTool::ByProperty,
        SelectTool::ByPlane,
    ] {
        let label = if t == SelectTool::Polygon {
            trs(t.label()).to_string()
        } else {
            format!("{}\u{2026}", trs(t.label()))
        };
        if ui.button(label).clicked() {
            app.open_select_tool(t);
            ui.close();
        }
    }
}

/// Debug screenshot hook (interaction & selection round):
/// `NX_SELECT_DEMO=plate[:k]` selects plate index `k` (default: middle) and
/// shows the inspector; `byid` / `prop` / `plane` open and apply the
/// dialogs (`NX_SELECT_IDS=<plates list>`, `NX_SELECT_PLANE=XY|XZ|YZ:<offset>`);
/// `polygon` enters polygon mode.
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    if std::env::var("NX_SELECT_NOCONTOUR").is_ok() {
        app.plate_display.contour = None;
        app.plates_ui.draft = None;
    }
    let Ok(v) = std::env::var("NX_SELECT_DEMO") else {
        return;
    };
    if app.scene.is_none() {
        app.rebuild_scene();
        app.fit_view();
    }
    let (what, arg) = v.split_once(':').unwrap_or((v.as_str(), ""));
    match what {
        "plate" => {
            let n = app.plate_scene.ids.len();
            let k = arg.parse::<usize>().unwrap_or(n / 2);
            if let Some(&id) = app.plate_scene.ids.get(k) {
                app.select_only(SelectionState::Plate(PlateId(id)));
                app.inspector_collapsed = false;
                app.module = super::super::module::WorkModule::Model;
            }
        }
        "byid" => {
            app.open_select_tool(SelectTool::ById);
            if let Some(mut d) = app.select_ui.by_id.take() {
                d.plates = std::env::var("NX_SELECT_IDS").unwrap_or_else(|_| "1-12, 40, 99".into());
                d.nodes = std::env::var("NX_SELECT_NODES").unwrap_or_default();
                d.report = app.apply_by_id(&d).ok();
                app.select_ui.by_id = Some(d);
            }
        }
        "prop" => {
            app.open_select_tool(SelectTool::ByProperty);
        }
        "plane" => {
            app.open_select_tool(SelectTool::ByPlane);
            if let Some(mut d) = app.select_ui.by_plane.take() {
                let spec = std::env::var("NX_SELECT_PLANE").unwrap_or_else(|_| "XZ:0".into());
                let (pl, off) = spec.split_once(':').unwrap_or((spec.as_str(), "0"));
                d.plane = match pl {
                    "XY" => CoordPlane::XY,
                    "YZ" => CoordPlane::YZ,
                    _ => CoordPlane::XZ,
                };
                d.offset = off.parse().unwrap_or(0.0);
                d.report = app.apply_by_plane(&d).ok();
                app.select_ui.by_plane = Some(d);
            }
        }
        "rule" => {
            // MODELING M3 screenshot: storey + orientation rule on the
            // storey demo (NX_STOREY_DEMO=model), applied for the report.
            app.open_select_tool(SelectTool::ByRule);
            if let Some(mut d) = app.select_ui.by_rule.take() {
                d.use_storey = true;
                d.storey = 3;
                d.use_orientation = true;
                d.orientation = MemberOrientation::Column;
                d.report = app.apply_by_rule(&d).ok();
                app.select_ui.by_rule = Some(d);
            }
        }
        "polygon" => app.open_select_tool(SelectTool::Polygon),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_click_rules() {
        let mut p = PolygonPick::default();
        assert!(!p.click([0.0, 0.0]));
        assert!(!p.click([0.5, 0.5])); // double-click duplicate ignored
        assert_eq!(p.pts.len(), 1);
        assert!(!p.click([100.0, 0.0]));
        // Near the first vertex with only 2 vertices: just another vertex.
        assert!(!p.click([100.0, 100.0]));
        assert!(p.click([4.0, 4.0])); // closes (3 vertices, within 8 px)
        assert_eq!(p.pts.len(), 3);
    }

    /// Every literal passed to `tr` / `trs` here, and every enum label,
    /// has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("select.rs");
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
            "Nodes",
            "Elements",
            "Plates",
            "Hide selection",
            "Hide plate",
        ];
        extra.extend(SelectTool::ALL.iter().map(|t| t.label()));
        extra.extend(PropKind::ALL.iter().map(|t| t.label()));
        extra.extend(CoordPlane::ALL.iter().map(|t| t.label()));
        extra.extend(CombineMode::ALL.iter().map(|t| t.label()));
        for s in extra {
            if viewport_poc::i18n::zh(s).is_none() {
                missing.push(s.to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }

    // ── App-level behaviour (plates in the selection) ───────────────────

    use viewport_poc::camera::StandardView;
    use viewport_poc::plate::{PlatePressure, PressureDir};
    use viewport_poc::selection::{ScreenRect, SelectionSet};

    const SCREEN: [f64; 2] = [1200.0, 800.0];

    /// App with an `n × n` plate mesh (wizard), framed face-on.
    fn plate_app(n: u32, lx: f64) -> ViewportApp {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-select-test-settings.json"),
            None,
        );
        let g = viewport_poc::wizards::plate(&viewport_poc::wizards::PlateInput {
            nx: n,
            nz: n,
            lx,
            lz: lx,
            ..Default::default()
        })
        .unwrap();
        let (m, _) = viewport_poc::wizards::place(
            &viewport_poc::edit_model::EditModel::new(),
            &g,
            &Default::default(),
            viewport_poc::ucs::Ucs::GLOBAL,
        )
        .unwrap();
        app.project.load_model("t".into(), m);
        app.rebuild_scene();
        // Face-on view: plate normal along Z → Top, along Y → Front.
        let m = app.project.model.as_ref().unwrap();
        let p0 = &m.plates().plates[0];
        let c: Vec<[f64; 3]> = p0
            .nodes
            .iter()
            .map(|&id| m.node(NodeId(id)).map(|n| [n.x, n.y, n.z]).unwrap())
            .collect();
        let plane = Plane::through(c[0], c[1], c[2]).unwrap();
        let view = if plane.normal[2].abs() > 0.9 {
            StandardView::Top
        } else {
            StandardView::Front
        };
        app.camera.set_view(view);
        app.camera.ortho = true;
        app.fit_view();
        app
    }

    /// Flat `n × n` plate grid in the XY plane built directly (the wizard's
    /// node merging is quadratic — minutes in debug at this size), top view.
    fn grid_app(n: u32) -> ViewportApp {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-select-test-settings.json"),
            None,
        );
        let mut m = viewport_poc::edit_model::EditModel::new();
        let mut ids = Vec::new();
        for j in 0..=n {
            for i in 0..=n {
                ids.push(m.add_node(i as f64, j as f64, 0.0).unwrap());
            }
        }
        let at = |i: u32, j: u32| ids[(j * (n + 1) + i) as usize];
        m.edit_plates(|d| {
            for j in 0..n {
                for i in 0..n {
                    let id = d.alloc_id();
                    d.plates.push(viewport_poc::plate::EditPlate {
                        id,
                        nodes: vec![
                            at(i, j).0,
                            at(i + 1, j).0,
                            at(i + 1, j + 1).0,
                            at(i, j + 1).0,
                        ],
                        thickness: DEFAULT_THICKNESS,
                        material: None,
                        kind: PlateKind::Thin,
                    });
                }
            }
        })
        .unwrap();
        app.project.load_model("grid".into(), m);
        app.rebuild_scene();
        app.camera.set_view(StandardView::Top);
        app.camera.ortho = true;
        app.fit_view();
        app
    }

    fn plate_centre(app: &ViewportApp, k: usize) -> [f64; 2] {
        let scene = app.scene.as_ref().unwrap();
        let idx = &app.plate_scene.plates[k];
        let mut c = [0.0; 3];
        for &n in idx {
            for a in 0..3 {
                c[a] += scene.node_positions[n][a] / idx.len() as f64;
            }
        }
        let p = app.camera.project(c, SCREEN[0], SCREEN[1]).unwrap();
        [p.x, p.y]
    }

    #[test]
    fn click_picks_plate_face_but_node_wins_within_radius() {
        let app = plate_app(2, 6.0);
        let c = plate_centre(&app, 0);
        let hit = app.pick(c, SCREEN);
        assert_eq!(hit, SelectionState::Plate(PlateId(app.plate_scene.ids[0])));
        // On a corner node: the node wins over the plate face.
        let scene = app.scene.as_ref().unwrap();
        let n0 = app.plate_scene.plates[0][0];
        let p = app
            .camera
            .project(scene.node_positions[n0], SCREEN[0], SCREEN[1])
            .unwrap();
        assert_eq!(
            app.pick([p.x + 3.0, p.y + 2.0], SCREEN),
            SelectionState::Node(scene.node_ids[n0])
        );
        // Far outside the mesh: nothing.
        assert_eq!(app.pick([2.0, 2.0], SCREEN), SelectionState::None);
    }

    /// G3: type filter applies to box selection (plates only) but not
    /// to select-all (explicit command).
    #[test]
    fn type_filter_applies_to_box_not_select_all() {
        let mut app = plate_app(2, 6.0);
        app.sel_filter.nodes = false;
        app.sel_filter.members = false;
        app.sel_filter.solids = false;
        let whole = ScreenRegion::Rect(ScreenRect::from_corners([0.0, 0.0], SCREEN));
        app.region_select(&whole, SCREEN, CombineMode::Replace);
        assert_eq!(app.selected.plate_count(), 4);
        assert_eq!(app.selected.node_count(), 0);
        // Click path predicate.
        assert!(!app.filter_allows(SelectionState::Node(
            app.scene.as_ref().unwrap().node_ids[0]
        )));
        assert!(app.filter_allows(SelectionState::Plate(PlateId(app.plate_scene.ids[0]))));
        // Select-all is not filtered.
        app.select_all_visible();
        assert_eq!(app.selected.node_count(), 9);
        // Default filter allows everything.
        app.sel_filter = Default::default();
        assert!(app.sel_filter.is_default());
        app.region_select(&whole, SCREEN, CombineMode::Replace);
        assert_eq!(app.selected.node_count(), 9);
    }

    /// G3: pick radius is GUI-editable; node absolute priority retained
    /// at the default 12 px, and a smaller radius stops picking a node
    /// 8 px away (the plate face under the cursor wins then).
    #[test]
    fn pick_radius_editable_node_priority_retained() {
        let mut app = plate_app(2, 6.0);
        let scene = app.scene.as_ref().unwrap();
        let n0 = app.plate_scene.plates[0][0];
        let p = app
            .camera
            .project(scene.node_positions[n0], SCREEN[0], SCREEN[1])
            .unwrap();
        // 8 px from the corner node toward the plate centre, over the
        // plate: default 12 px radius → node wins (absolute priority).
        let c = plate_centre(&app, 0);
        let d = [c[0] - p.x, c[1] - p.y];
        let dl = d[0].hypot(d[1]);
        let at = [p.x + 8.0 * d[0] / dl, p.y + 8.0 * d[1] / dl];
        assert_eq!(
            app.pick(at, SCREEN),
            SelectionState::Node(scene.node_ids[n0])
        );
        // Radius 4 px → node out of range, plate face picked.
        app.view_prefs.pick_radius_px = 4.0;
        assert!(
            app.pick(at, SCREEN).is_plate(),
            "{:?}",
            app.pick(at, SCREEN)
        );
        // Radius 24 px → node again.
        app.view_prefs.pick_radius_px = 24.0;
        assert_eq!(
            app.pick(at, SCREEN),
            SelectionState::Node(scene.node_ids[n0])
        );
    }

    #[test]
    fn hidden_plate_is_not_picked_or_selected() {
        let mut app = plate_app(2, 6.0);
        let id = app.plate_scene.ids[0];
        app.display.hide_plate(id);
        let c = plate_centre(&app, 0);
        assert_eq!(app.pick(c, SCREEN), SelectionState::None);
        app.select_all_visible();
        assert_eq!(app.selected.plate_count(), 3);
        assert!(!app.selected.contains_plate(PlateId(id)));
        app.show_all_hidden();
        app.select_all_visible();
        assert_eq!(app.selected.plate_count(), 4);
    }

    #[test]
    fn box_and_polygon_use_the_all_nodes_rule() {
        let mut app = plate_app(2, 6.0);
        let whole = ScreenRegion::Rect(ScreenRect::from_corners([0.0, 0.0], SCREEN));
        app.region_select(&whole, SCREEN, CombineMode::Replace);
        assert_eq!(app.selected.plate_count(), 4);
        assert_eq!(app.selected.node_count(), 9);
        // A box around one plate's centre only (no corner inside): nothing.
        let c = plate_centre(&app, 0);
        let small = ScreenRegion::Rect(ScreenRect::from_corners(
            [c[0] - 5.0, c[1] - 5.0],
            [c[0] + 5.0, c[1] + 5.0],
        ));
        app.region_select(&small, SCREEN, CombineMode::Replace);
        assert!(app.selected.is_empty());
        // Polygon around exactly plate 0's corners (+ margin): plate 0 + its 4 nodes.
        let scene = app.scene.as_ref().unwrap();
        let pts: Vec<[f64; 2]> = app.plate_scene.plates[0]
            .iter()
            .map(|&n| {
                let p = app
                    .camera
                    .project(scene.node_positions[n], SCREEN[0], SCREEN[1])
                    .unwrap();
                // Push each corner 4 px away from the centre.
                let (dx, dy) = (p.x - c[0], p.y - c[1]);
                let l = dx.hypot(dy).max(1e-9);
                [p.x + 4.0 * dx / l, p.y + 4.0 * dy / l]
            })
            .collect();
        let poly = ScreenRegion::polygon(pts).unwrap();
        app.region_select(&poly, SCREEN, CombineMode::Replace);
        assert_eq!(app.selected.plates(), &[PlateId(app.plate_scene.ids[0])]);
        assert_eq!(app.selected.node_count(), 4);
        // Ctrl+Shift polygon removes them again.
        app.region_select(&poly, SCREEN, CombineMode::Subtract);
        assert!(app.selected.is_empty());
    }

    #[test]
    fn invert_includes_plates() {
        let mut app = plate_app(2, 6.0);
        app.select_only(SelectionState::Plate(PlateId(app.plate_scene.ids[0])));
        app.invert_selection();
        assert_eq!(app.selected.plate_count(), 3);
        assert_eq!(app.selected.node_count(), 9);
        app.invert_selection();
        assert_eq!(
            app.selected.single(),
            Some(SelectionState::Plate(PlateId(app.plate_scene.ids[0])))
        );
    }

    #[test]
    fn delete_plate_takes_its_pressures_in_one_undo_step() {
        let mut app = plate_app(2, 6.0);
        let mut m = app.project.model.clone().unwrap();
        let case = m.active_case().0;
        let ids: Vec<u32> = m.plates().plates.iter().map(|p| p.id).collect();
        m.edit_plates(|d| {
            for &id in &ids {
                d.pressures.push(PlatePressure {
                    plate: id,
                    case,
                    p: -1.0,
                    dir: PressureDir::GlobalZ,
                });
            }
        })
        .unwrap();
        app.commit_edit(m, "loads");
        let mut set = SelectionSet::default();
        set.add_plate(PlateId(ids[0]));
        set.add_plate(PlateId(ids[1]));
        app.set_selection(set);
        assert!(app.delete_selection());
        let m = app.project.model.as_ref().unwrap();
        assert_eq!(m.plates().plates.len(), 2);
        assert_eq!(m.plates().pressures.len(), 2);
        assert_eq!(m.nodes().len(), 9, "plate delete keeps the nodes");
        assert!(app.selected.is_empty());
        app.do_undo();
        let m = app.project.model.as_ref().unwrap();
        assert_eq!(
            (m.plates().plates.len(), m.plates().pressures.len()),
            (4, 4)
        );
    }

    #[test]
    fn plate_inspector_edit_is_undoable_and_hide_others_isolates() {
        let mut app = plate_app(2, 6.0);
        let id = app.plate_scene.ids[1];
        let ok = app.commit_prop("t".into(), |m| {
            m.edit_plates(|pd| {
                let p = pd.plates.iter_mut().find(|p| p.id == id).unwrap();
                p.thickness = 0.45;
                p.kind = PlateKind::Thick;
            })
        });
        assert!(ok);
        // Select by thickness finds exactly that plate.
        app.open_select_tool(SelectTool::ByProperty);
        let mut d = app.select_ui.by_prop.clone().unwrap();
        d.kind = PropKind::PlateThickness;
        d.thickness = 0.45;
        app.apply_by_prop(&d).unwrap();
        assert_eq!(
            app.selected.single(),
            Some(SelectionState::Plate(PlateId(id)))
        );
        app.hide_others_for_selection();
        assert_eq!(app.display.hidden_plates.len(), 3);
        assert_eq!(
            app.display.hidden_nodes.len(),
            5,
            "the plate's 4 corner nodes stay visible"
        );
        app.do_undo();
        let p = app
            .project
            .model
            .as_ref()
            .unwrap()
            .plates()
            .plate(id)
            .cloned()
            .unwrap();
        assert_eq!((p.thickness, p.kind), (DEFAULT_THICKNESS, PlateKind::Thin));
    }

    #[test]
    fn by_number_and_plane_dialogs() {
        let mut app = plate_app(2, 6.0);
        app.open_select_tool(SelectTool::ById);
        let mut d = app.select_ui.by_id.clone().unwrap();
        d.nodes = "1-3".into();
        d.plates = "2, 99".into();
        let msg = app.apply_by_id(&d).unwrap();
        assert_eq!(
            (app.selected.node_count(), app.selected.plate_count()),
            (3, 1)
        );
        assert!(msg.contains("99"), "{msg}");
        d.mode = CombineMode::Subtract;
        d.nodes = "2".into();
        d.plates.clear();
        app.apply_by_id(&d).unwrap();
        assert_eq!(app.selected.len(), 3);
        d.nodes = "1-x".into();
        assert!(app.apply_by_id(&d).is_err());
        // Plane through three corner nodes: the whole flat mesh.
        app.open_select_tool(SelectTool::ByPlane);
        let mut pd = app.select_ui.by_plane.clone().unwrap();
        pd.def = PlaneDef::ThreeNodes;
        let m = app.project.model.as_ref().unwrap();
        let corner = |k: usize| m.plates().plates[0].nodes[k].to_string();
        pd.nodes = [corner(0), corner(1), corner(2)];
        app.apply_by_plane(&pd).unwrap();
        assert_eq!(
            (app.selected.node_count(), app.selected.plate_count()),
            (9, 4)
        );
        pd.want_nodes = false;
        app.apply_by_plane(&pd).unwrap();
        assert_eq!(
            (app.selected.node_count(), app.selected.plate_count()),
            (0, 4)
        );
        pd.nodes[2] = pd.nodes[1].clone();
        assert!(app.apply_by_plane(&pd).is_err());
    }

    /// CPU time of a pick / box select on ~5000 nodes + ~4900 plates (the
    /// interaction round's performance check; numbers are printed, the
    /// bounds are loose so debug builds pass).
    #[test]
    fn pick_and_box_timing_5000_nodes() {
        let t = std::time::Instant::now();
        let mut app = grid_app(70);
        let build_ms = t.elapsed().as_secs_f64() * 1e3;
        assert_eq!(app.scene.as_ref().unwrap().node_positions.len(), 71 * 71);
        assert_eq!(app.plate_scene.plates.len(), 4900);
        let whole = ScreenRegion::Rect(ScreenRect::from_corners([0.0, 0.0], SCREEN));
        let t = std::time::Instant::now();
        app.region_select(&whole, SCREEN, CombineMode::Replace);
        let box_ms = t.elapsed().as_secs_f64() * 1e3;
        assert_eq!(app.selected.plate_count(), 4900);
        let poly = ScreenRegion::polygon(vec![
            [0.0, 0.0],
            [SCREEN[0], 0.0],
            [SCREEN[0], SCREEN[1]],
            [0.0, SCREEN[1]],
            [SCREEN[0] * 0.5, SCREEN[1] * 0.5],
        ])
        .unwrap();
        let t = std::time::Instant::now();
        app.region_select(&poly, SCREEN, CombineMode::Replace);
        let poly_ms = t.elapsed().as_secs_f64() * 1e3;
        let t = std::time::Instant::now();
        app.invert_selection();
        let inv_ms = t.elapsed().as_secs_f64() * 1e3;
        // Zoom in so a plate is much wider than the 12 px node radius; the
        // pick still scans all 5041 nodes and 4900 plates.
        app.camera.distance /= 8.0;
        let c = plate_centre(&app, 2450);
        let t = std::time::Instant::now();
        let mut hit = SelectionState::None;
        for _ in 0..10 {
            hit = app.pick(c, SCREEN);
        }
        let pick_ms = t.elapsed().as_secs_f64() * 1e3 / 10.0;
        assert!(hit.is_plate(), "{hit:?}");
        eprintln!("SELECT-TIMING build {build_ms:.0} ms");
        eprintln!(
            "SELECT-TIMING pick {pick_ms:.3} ms, box(all) {box_ms:.3} ms, polygon {poly_ms:.3} ms, invert {inv_ms:.3} ms"
        );
        assert!(pick_ms < 500.0 && box_ms < 2000.0);
    }
}
