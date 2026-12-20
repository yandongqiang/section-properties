//! Storey / grid + load completion dialogs (roadmap round 3):
//! Define Grid, Storeys, floor load types / assignment, plane /
//! pressure / hydrostatic / earth loads, group temperature,
//! settlement groups and Bill of Material.  Data and arithmetic live
//! in [`viewport_poc::storey`]; every Apply is one undo step, classic
//! menu untouched (ribbon + command palette only).

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::EditModel;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::storey::{
    BomParams, DEFAULT_DRIVE_TOL, FloorDistribution, FloorLoadAssign, FloorLoadType, FloorPart,
    GridKind, GridLine, ParamPrefs, PlaneKind, PlaneLoad, SettlementGroup, StoreyData, StoreyDef,
    StoreyDriveMode, TempGroup, apply_grid_move, apply_storey_change, bill_of_material, bom_csv,
    copy_storey, copy_storeys, generate_grids, generate_pattern_cases, grid_move_preview,
    plane_load_resultant, storey_change_preview, storey_table,
};
use viewport_poc::trf;

use super::super::theme;
use super::p2::fmt_num;

/// Round-3 tools (one per registry entry).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StoreyTool {
    DefineGrid,
    Storeys,
    FloorLoadType,
    AssignFloorLoads,
    PlaneLoadType,
    AssignPlaneLoads,
    Hydrostatic,
    PressureLoadType,
    Bom,
    TempGroup,
    SettlementGroup,
}

impl StoreyTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [StoreyTool; 11] = [
        StoreyTool::DefineGrid,
        StoreyTool::Storeys,
        StoreyTool::FloorLoadType,
        StoreyTool::AssignFloorLoads,
        StoreyTool::PlaneLoadType,
        StoreyTool::AssignPlaneLoads,
        StoreyTool::Hydrostatic,
        StoreyTool::PressureLoadType,
        StoreyTool::Bom,
        StoreyTool::TempGroup,
        StoreyTool::SettlementGroup,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            StoreyTool::DefineGrid => "Define Grid",
            StoreyTool::Storeys => "Storeys",
            StoreyTool::FloorLoadType => "Define Floor Load Type",
            StoreyTool::AssignFloorLoads => "Assign Floor Loads",
            StoreyTool::PlaneLoadType => "Define Plane Load Type",
            StoreyTool::AssignPlaneLoads => "Assign Plane Loads",
            StoreyTool::Hydrostatic => "Hydrostatic Pressure",
            StoreyTool::PressureLoadType => "Define Pressure Load Type",
            StoreyTool::Bom => "Bill of Material",
            StoreyTool::TempGroup => "Group Temperature",
            StoreyTool::SettlementGroup => "Settlement Group",
        }
    }

    fn tab(self) -> usize {
        match self {
            StoreyTool::Storeys => 0,
            StoreyTool::DefineGrid => 1,
            StoreyTool::FloorLoadType | StoreyTool::AssignFloorLoads => 2,
            StoreyTool::PlaneLoadType
            | StoreyTool::AssignPlaneLoads
            | StoreyTool::Hydrostatic
            | StoreyTool::PressureLoadType => 3,
            StoreyTool::TempGroup | StoreyTool::SettlementGroup => 4,
            StoreyTool::Bom => 5,
        }
    }
}

const TABS: [&str; 6] = [
    "Storeys",
    "Grids",
    "Floor loads",
    "Plane loads",
    "Temperature / settlement",
    "Bill of Material",
];

#[derive(Debug, Clone)]
pub struct StoreyDraft {
    pub tool: StoreyTool,
    pub tab: usize,
    pub data: StoreyData,
    pub error: Option<String>,
    // Grid generator fields.
    pub gen_nx: u32,
    pub gen_dx: f64,
    pub gen_ny: u32,
    pub gen_dy: f64,
    // New floor panel fields.
    pub panel_storey: u32,
    pub panel_type: u32,
    pub panel_rect: [f64; 4],
    pub panel_dist: FloorDistribution,
    pub dead_case: u32,
    pub live_case: u32,
    // Parametric drive (MODELING M3; seeded from the persisted
    // ParamPrefs, written back on Apply).
    pub drive_tol: f64,
    pub move_nodes: bool,
    pub storey_mode: StoreyDriveMode,
    // Batch storey copy (MODELING M3).
    pub batch_source: u32,
    pub batch_heights: String,
}

#[derive(Default)]
pub struct StoreyState {
    pub draft: Option<StoreyDraft>,
    pub pin_right: bool,
}

impl ViewportApp {
    pub(crate) fn open_storey_tool(&mut self, tool: StoreyTool) {
        let data = self
            .project
            .model
            .as_ref()
            .map(|m| m.loads().storey.clone())
            .unwrap_or_default();
        let cases: Vec<u32> = self
            .project
            .model
            .as_ref()
            .map(|m| m.load_cases().iter().map(|c| c.id.0).collect())
            .unwrap_or_default();
        self.storey.draft = Some(StoreyDraft {
            tool,
            tab: tool.tab(),
            panel_storey: data.storeys.first().map(|s| s.id).unwrap_or(0),
            panel_type: data.floor_types.first().map(|t| t.id).unwrap_or(0),
            panel_rect: [0.0, 0.0, 6.0, 6.0],
            panel_dist: FloorDistribution::Tributary,
            dead_case: cases.first().copied().unwrap_or(0),
            live_case: cases.get(1).copied().unwrap_or(0),
            batch_source: data.storeys.last().map(|s| s.id).unwrap_or(0),
            batch_heights: {
                let h = data.storeys.last().map(|s| s.height).unwrap_or(3.6);
                format!("{h} {h} {h}")
            },
            drive_tol: self.param_prefs.drive_tol,
            move_nodes: self.param_prefs.move_nodes_with_grid,
            storey_mode: self.param_prefs.storey_mode,
            data,
            error: None,
            gen_nx: 3,
            gen_dx: 6.0,
            gen_ny: 3,
            gen_dy: 6.0,
        });
    }

    /// Commit the draft data as one undo step.  MODELING M3: grid /
    /// storey definition changes first drive the model (nodes within
    /// tolerance translate, storeys above shift) on a clone, then the
    /// draft data is merged over the driven definitions — so Apply is
    /// still exactly one undo step, and a failed drive changes
    /// nothing.
    fn commit_storey_draft(&mut self, d: &mut StoreyDraft) -> bool {
        let prefs = ParamPrefs {
            drive_tol: d.drive_tol,
            move_nodes_with_grid: d.move_nodes,
            storey_mode: d.storey_mode,
        }
        .sanitized();
        if prefs != self.param_prefs {
            self.param_prefs = prefs;
            self.persist_settings();
        }
        let Some(base) = self.project.model.clone() else {
            d.error = Some(tr("No model loaded").to_string());
            return false;
        };
        let committed = base.loads().storey.clone();
        let mut model = base.clone();
        let mut moved = 0usize;
        // Grid drive (axis position edits only; kind changes edit the
        // axis without driving).
        for g in &d.data.grids {
            let Some(old) = committed.grids.iter().find(|x| x.id == g.id) else {
                continue;
            };
            if old.kind != g.kind || old.position == g.position {
                continue;
            }
            match apply_grid_move(&mut model, g.id, g.position, d.drive_tol, d.move_nodes) {
                Ok(p) => {
                    if d.move_nodes {
                        moved += p.nodes.len();
                    }
                }
                Err(e) => {
                    d.error = Some(e);
                    return false;
                }
            }
        }
        // Storey drive, bottom-up, delta-based (a lower storey's
        // shift must not eat a higher storey's own typed change).
        let mut changed: Vec<(f64, u32, f64, f64)> = d
            .data
            .storeys
            .iter()
            .filter_map(|s| {
                committed.storey(s.id).and_then(|old| {
                    (s.elevation != old.elevation || s.height != old.height).then_some((
                        old.elevation,
                        s.id,
                        s.elevation - old.elevation,
                        s.height - old.height,
                    ))
                })
            })
            .collect();
        changed.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        for (_, id, d_elev, d_height) in changed {
            match apply_storey_change(&mut model, id, d_elev, d_height, d.storey_mode, d.drive_tol)
            {
                Ok(p) => moved += p.nodes.len(),
                Err(e) => {
                    d.error = Some(e);
                    return false;
                }
            }
        }
        // Merge the draft over the driven model: definitions that the
        // drive shifted keep their driven elevation / height / panel
        // z; everything else (names, types, loads, overrides) is the
        // draft's.
        let driven = model.loads().storey.clone();
        let mut data = d.data.clone();
        for s in &mut data.storeys {
            if let Some(ds) = driven.storey(s.id)
                && committed.storey(s.id).is_some()
            {
                s.elevation = ds.elevation;
                s.height = ds.height;
            }
        }
        for f in &mut data.floor_loads {
            if let Some(df) = driven.floor_loads.iter().find(|x| x.id == f.id) {
                f.z = df.z;
            } else if let Some(sid) = f.storey
                && let (Some(ds), Some(cs)) = (driven.storey(sid), committed.storey(sid))
            {
                // Panel added in this draft on a shifted storey.
                f.z += ds.floor_z() - cs.floor_z();
            }
        }
        if let Err(e) = model.edit_loads(|l| l.storey = data) {
            d.error = Some(e.message());
            return false;
        }
        let label = trs(d.tool.label()).to_string();
        if model.revision() == base.revision() {
            d.error = None;
            return true;
        }
        if self.commit_edit(model, label.clone()) {
            if moved > 0 {
                self.messages.push(AppMessage::info(trf!(
                    "{}: parametric drive moved {} node(s) (one undo step)",
                    "{}：参数驱动移动了 {} 个节点（一步撤销）",
                    label,
                    moved
                )));
            } else {
                self.messages.push(AppMessage::info(label));
            }
            if let Some(m) = self.project.model.as_ref() {
                d.data = m.loads().storey.clone();
            }
            d.error = None;
            true
        } else {
            false
        }
    }
}

fn num(ui: &mut egui::Ui, v: &mut f64, speed: f64, suffix: &str) {
    ui.add(
        egui::DragValue::new(v)
            .speed(speed)
            .range(-1e9..=1e9)
            .suffix(suffix),
    );
}

fn case_combo(ui: &mut egui::Ui, id: &str, v: &mut u32, model: Option<&EditModel>) {
    let cases: Vec<(u32, String)> = model
        .map(|m| {
            m.load_cases()
                .iter()
                .map(|c| (c.id.0, c.name.clone()))
                .collect()
        })
        .unwrap_or_default();
    let text = cases
        .iter()
        .find(|(id, _)| id == v)
        .map(|(_, n)| n.clone())
        .unwrap_or_else(|| format!("#{v}"));
    egui::ComboBox::from_id_salt(id)
        .selected_text(text)
        .show_ui(ui, |ui| {
            for (id, name) in cases {
                ui.selectable_value(v, id, name);
            }
        });
}

#[derive(Default)]
struct Actions {
    apply: bool,
    close: bool,
    copy_storey: Option<u32>,
    batch_copy: bool,
    select_storey: Option<u32>,
    pattern: bool,
    export_bom: bool,
    open_table: Option<super::panes::TableKind>,
    solve: bool,
}

/// Drive preview lines for the draft vs the committed model
/// (MODELING M3): what Apply would move, before it moves.
fn grid_drive_lines(d: &StoreyDraft, model: Option<&EditModel>) -> Vec<String> {
    let Some(m) = model else {
        return Vec::new();
    };
    let committed = &m.loads().storey;
    let mut out = Vec::new();
    for g in &d.data.grids {
        let Some(old) = committed.grids.iter().find(|x| x.id == g.id) else {
            continue;
        };
        if old.kind != g.kind || old.position == g.position {
            continue;
        }
        if g.kind == GridKind::Radial {
            out.push(trf!(
                "Grid {} (radial): angle {} to {} degrees — nodes do not move (partial)",
                "轴线 {}（放射）：角度 {} → {}°——节点不移动（partial）",
                g.label,
                fmt_num(old.position),
                fmt_num(g.position)
            ));
        } else if let Ok(p) = grid_move_preview(m, g.id, g.position, d.drive_tol) {
            out.push(if d.move_nodes {
                trf!(
                    "Grid {}: {} to {} m — {} node(s) within tolerance will translate (delta {} m)",
                    "轴线 {}：{} → {} m——容差内 {} 个节点将平移（Δ {} m）",
                    g.label,
                    fmt_num(p.old_position),
                    fmt_num(p.new_position),
                    p.nodes.len(),
                    fmt_num(p.delta)
                )
            } else {
                trf!(
                    "Grid {}: {} to {} m — node drive off, axis only ({} node(s) on the axis stay)",
                    "轴线 {}：{} → {} m——节点驱动已关，仅改轴线（轴线上 {} 个节点不动）",
                    g.label,
                    fmt_num(p.old_position),
                    fmt_num(p.new_position),
                    p.nodes.len()
                )
            });
        }
    }
    out
}

fn storey_drive_lines(d: &StoreyDraft, model: Option<&EditModel>) -> Vec<String> {
    let Some(m) = model else {
        return Vec::new();
    };
    let committed = &m.loads().storey;
    let mut out = Vec::new();
    for s in &d.data.storeys {
        let Some(old) = committed.storey(s.id) else {
            continue;
        };
        let (d_elev, d_height) = (s.elevation - old.elevation, s.height - old.height);
        if d_elev == 0.0 && d_height == 0.0 {
            continue;
        }
        match storey_change_preview(m, s.id, d_elev, d_height, d.storey_mode, d.drive_tol) {
            Ok(p) => out.push(trf!(
                "Storey {}: elevation delta {} m, height delta {} m — {} node(s) will move, {} storey definition(s) shift",
                "楼层 {}：标高 Δ {} m，层高 Δ {} m——{} 个节点将移动，{} 个楼层定义随之调整",
                s.name,
                fmt_num(d_elev),
                fmt_num(d_height),
                p.nodes.len(),
                p.shifted_storeys.len()
            )),
            Err(e) => out.push(e),
        }
    }
    out
}

/// Tolerance row shared by the grid / storey drive sections.
fn drive_tol_row(ui: &mut egui::Ui, d: &mut StoreyDraft) {
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Drive tolerance (m)"));
        ui.add(
            egui::DragValue::new(&mut d.drive_tol)
                .speed(0.0005)
                .range(0.0..=1.0),
        );
        if ui
            .add_enabled(
                d.drive_tol != DEFAULT_DRIVE_TOL,
                egui::Button::new(tr("Reset")).small(),
            )
            .clicked()
        {
            d.drive_tol = DEFAULT_DRIVE_TOL;
        }
        ui.label(theme::small(tr(
            "Nodes within this distance of the old axis / floor level are captured.",
        )));
    });
}

fn storeys_ui(
    ui: &mut egui::Ui,
    d: &mut StoreyDraft,
    model: Option<&EditModel>,
    act: &mut Actions,
) {
    ui.label(theme::small(tr(
        "Base elevation + height; floor level = elevation + height. Rigid diaphragm couples floor nodes in-plane (UX/UY/RZ, partial).",
    )));
    let mut delete: Option<u32> = None;
    egui::Grid::new("storey_defs")
        .num_columns(7)
        .striped(true)
        .show(ui, |ui| {
            for h in [
                "Name",
                "Base elevation (m)",
                "Height (m)",
                "Rigid diaphragm",
                "Floor (m)",
                "",
                "",
            ] {
                ui.label(theme::header(trs(h)));
            }
            ui.end_row();
            for s in &mut d.data.storeys {
                ui.add(egui::TextEdit::singleline(&mut s.name).desired_width(90.0));
                num(ui, &mut s.elevation, 0.1, "");
                num(ui, &mut s.height, 0.1, "");
                ui.checkbox(&mut s.rigid_diaphragm, "");
                ui.label(fmt_num(s.floor_z()));
                if ui.small_button(tr("Copy up")).clicked() {
                    act.copy_storey = Some(s.id);
                }
                ui.horizontal(|ui| {
                    if ui.small_button(tr("Select")).clicked() {
                        act.select_storey = Some(s.id);
                    }
                    if ui.small_button(tr("Delete")).clicked() {
                        delete = Some(s.id);
                    }
                });
                ui.end_row();
            }
        });
    if let Some(id) = delete {
        d.data.storeys.retain(|s| s.id != id);
        d.data.node_storey.retain(|(_, s)| *s != id);
        d.data.member_storey.retain(|(_, s)| *s != id);
    }
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add storey")).clicked() {
            let id = d.data.next_storey_id();
            let (elev, height) = d
                .data
                .sorted_storeys()
                .last()
                .map(|s| (s.floor_z(), s.height))
                .unwrap_or((0.0, 3.6));
            d.data.storeys.push(StoreyDef {
                id,
                name: format!("F{id}"),
                elevation: elev,
                height,
                rigid_diaphragm: true,
            });
        }
        if ui.button(tr("Generate from node levels")).clicked()
            && let Some(m) = model
        {
            let mut zs: Vec<f64> = m.nodes().iter().map(|n| n.z).collect();
            zs.sort_by(|a, b| a.partial_cmp(b).unwrap());
            zs.dedup_by(|a, b| (*a - *b).abs() < 0.01);
            d.data.storeys.clear();
            for (i, w) in zs.windows(2).enumerate() {
                d.data.storeys.push(StoreyDef {
                    id: i as u32 + 1,
                    name: format!("F{}", i + 1),
                    elevation: w[0],
                    height: w[1] - w[0],
                    rigid_diaphragm: true,
                });
            }
        }
        if ui.button(tr("Open table")).clicked() {
            act.open_table = Some(super::panes::TableKind::Storey);
        }
    });
    // Parametric drive + batch copy (MODELING M3).
    ui.separator();
    ui.label(theme::header(tr("Parametric drive (height / elevation)")));
    ui.horizontal_wrapped(|ui| {
        for mode in StoreyDriveMode::ALL {
            ui.radio_value(&mut d.storey_mode, mode, trs(mode.label()));
        }
    });
    drive_tol_row(ui, d);
    for line in storey_drive_lines(d, model) {
        ui.label(theme::small(&line));
    }
    ui.label(theme::small(tr(
        "Changing a height / elevation above moves the model with it on Apply (one undo step). This-storey-only can leave a gap or overlap and change band assignment.",
    )));
    ui.separator();
    ui.label(theme::header(tr("Batch copy storeys")));
    ui.label(theme::small(tr(
        "Heights list (m), e.g. 3.6 3.6 4.2 — one new storey per height, chained upward from the source; the whole batch is one undo step.",
    )));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Source storey"));
        let sname = d
            .data
            .storey(d.batch_source)
            .map(|s| s.name.clone())
            .unwrap_or_else(|| tr("(none)").to_string());
        egui::ComboBox::from_id_salt("batch_source")
            .selected_text(sname)
            .show_ui(ui, |ui| {
                for s in &d.data.storeys {
                    ui.selectable_value(&mut d.batch_source, s.id, &s.name);
                }
            });
        ui.label(tr("Heights (m)"));
        ui.add(
            egui::TextEdit::singleline(&mut d.batch_heights)
                .desired_width(180.0)
                .hint_text("3.6 3.6 4.2"),
        );
        match viewport_poc::wizards::parse_lengths(&d.batch_heights) {
            Ok(v) => {
                ui.label(theme::small(trf!(
                    "{} storey(s), total {} m",
                    "共 {} 层，总高 {} m",
                    v.len(),
                    fmt_num(v.iter().sum::<f64>())
                )));
                if ui.button(tr("Copy storeys (batch)")).clicked() {
                    act.batch_copy = true;
                }
            }
            Err(e) => {
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    trf!("Invalid heights list ({})", "层高列表无效（{}）", e),
                );
            }
        }
    });
    // Storey table preview (mass / stiffness estimate; drift/shear
    // need results — shown in the Table window).
    if let Some(m) = model
        && !d.data.storeys.is_empty()
    {
        ui.separator();
        ui.label(theme::header(tr("Storey table (preview)")));
        egui::Grid::new("storey_preview")
            .num_columns(6)
            .striped(true)
            .show(ui, |ui| {
                for h in [
                    "Storey",
                    "Nodes",
                    "Elements",
                    "Mass (t)",
                    "Stiffness est. (kN/m)",
                    "Rigid",
                ] {
                    ui.label(theme::header(trs(h)));
                }
                ui.end_row();
                // Preview against the draft data via a scratch model.
                let mut scratch = m.clone();
                let _ = scratch.edit_loads(|l| l.storey = d.data.clone());
                for r in storey_table(&scratch, None, None) {
                    ui.label(&r.name);
                    ui.label(r.n_nodes.to_string());
                    ui.label(r.n_members.to_string());
                    ui.label(fmt_num(r.mass / 1000.0));
                    ui.label(fmt_num(r.stiffness_est / 1000.0));
                    ui.label(if r.rigid { tr("Yes") } else { tr("No") });
                    ui.end_row();
                }
            });
        ui.label(theme::small(tr(
            "Stiffness is a fixed-fixed column estimate (partial); drift and shear appear after solving.",
        )));
    }
}

fn grids_ui(ui: &mut egui::Ui, d: &mut StoreyDraft, model: Option<&EditModel>) {
    ui.label(theme::small(tr(
        "X grids are lines x = const, Y grids y = const, radial grids are rays from the origin (snap only, partial). Point picking snaps to grid lines within half the point-grid spacing.",
    )));
    // Parametric drive (MODELING M3).
    ui.checkbox(
        &mut d.move_nodes,
        tr("Move nodes with grid lines (parametric drive)"),
    );
    drive_tol_row(ui, d);
    for line in grid_drive_lines(d, model) {
        ui.label(theme::small(&line));
    }
    ui.label(theme::small(tr(
        "No persistent node-axis binding: nodes on the old axis translate to the new one on Apply (one undo step). Radial grids are not driven (partial).",
    )));
    ui.separator();
    let mut delete: Option<u32> = None;
    egui::Grid::new("grid_defs")
        .num_columns(5)
        .striped(true)
        .show(ui, |ui| {
            for h in ["Label", "Kind", "Position", "", ""] {
                ui.label(theme::header(trs(h)));
            }
            ui.end_row();
            for g in &mut d.data.grids {
                ui.add(egui::TextEdit::singleline(&mut g.label).desired_width(70.0));
                egui::ComboBox::from_id_salt(("grid_kind", g.id))
                    .selected_text(trs(g.kind.label()))
                    .show_ui(ui, |ui| {
                        for k in GridKind::ALL {
                            ui.selectable_value(&mut g.kind, k, trs(k.label()));
                        }
                    });
                num(ui, &mut g.position, 0.1, "");
                ui.label(theme::small(if g.kind == GridKind::Radial {
                    tr("degrees")
                } else {
                    tr("m")
                }));
                if ui.small_button(tr("Delete")).clicked() {
                    delete = Some(g.id);
                }
                ui.end_row();
            }
        });
    if let Some(id) = delete {
        d.data.grids.retain(|g| g.id != id);
    }
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add grid line")).clicked() {
            let id = d.data.next_grid_id();
            d.data.grids.push(GridLine {
                id,
                label: format!("G{id}"),
                kind: GridKind::X,
                position: 0.0,
            });
        }
    });
    ui.separator();
    ui.label(theme::header(tr("Generate equally spaced grids")));
    egui::Grid::new("grid_gen")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("X grids (count / spacing m)"));
            ui.add(egui::DragValue::new(&mut d.gen_nx).range(0..=100));
            num(ui, &mut d.gen_dx, 0.1, "");
            ui.end_row();
            ui.label(tr("Y grids (count / spacing m)"));
            ui.add(egui::DragValue::new(&mut d.gen_ny).range(0..=100));
            num(ui, &mut d.gen_dy, 0.1, "");
            ui.end_row();
        });
    if ui.button(tr("Generate (replace grids)")).clicked() {
        d.data.grids = generate_grids(
            d.gen_nx as usize,
            d.gen_dx,
            0.0,
            d.gen_ny as usize,
            d.gen_dy,
            0.0,
            1,
        );
    }
}

fn floor_ui(ui: &mut egui::Ui, d: &mut StoreyDraft, model: Option<&EditModel>, act: &mut Actions) {
    ui.label(theme::header(tr("Floor load types")));
    ui.label(theme::small(tr(
        "Dead = finishing material load. Use-category values are editable GUI defaults (partial — verify against the governing load code).",
    )));
    let mut delete_type: Option<u32> = None;
    egui::Grid::new("floor_types")
        .num_columns(6)
        .striped(true)
        .show(ui, |ui| {
            for h in [
                "Name",
                "Use category",
                "Dead (kN/m2)",
                "Live (kN/m2)",
                "",
                "",
            ] {
                ui.label(theme::header(trs(h)));
            }
            ui.end_row();
            for t in &mut d.data.floor_types {
                ui.add(egui::TextEdit::singleline(&mut t.name).desired_width(110.0));
                ui.add(egui::TextEdit::singleline(&mut t.use_category).desired_width(110.0));
                let mut dead = t.dead / 1000.0;
                num(ui, &mut dead, 0.05, "");
                t.dead = dead * 1000.0;
                let mut live = t.live / 1000.0;
                num(ui, &mut live, 0.05, "");
                t.live = live * 1000.0;
                theme::partial_badge(ui);
                if ui.small_button(tr("Delete")).clicked() {
                    delete_type = Some(t.id);
                }
                ui.end_row();
            }
        });
    if let Some(id) = delete_type {
        d.data.floor_types.retain(|t| t.id != id);
    }
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add type")).clicked() {
            let id = d.data.next_floor_type_id();
            d.data.floor_types.push(FloorLoadType {
                id,
                name: format!("Type {id}"),
                use_category: "Office".into(),
                dead: 1500.0,
                live: 2000.0,
            });
        }
        if ui.button(tr("Load use-category presets")).clicked() {
            d.data.floor_types = FloorLoadType::presets();
        }
        if ui.button(tr("Open table")).clicked() {
            act.open_table = Some(super::panes::TableKind::FloorLoad);
        }
    });
    ui.separator();
    ui.label(theme::header(tr("Assign floor loads (panels)")));
    ui.label(theme::small(tr(
        "Panel rectangle at the storey floor level; distribution to edge beams conserves the total load (yield-line is a partial estimate).",
    )));
    egui::Grid::new("panel_new")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            ui.label(tr("Storey"));
            let sname = d
                .data
                .storey(d.panel_storey)
                .map(|s| s.name.clone())
                .unwrap_or_else(|| tr("(none)").to_string());
            egui::ComboBox::from_id_salt("panel_storey")
                .selected_text(sname)
                .show_ui(ui, |ui| {
                    for s in &d.data.storeys {
                        ui.selectable_value(&mut d.panel_storey, s.id, &s.name);
                    }
                });
            ui.label(tr("Type"));
            let tname = d
                .data
                .floor_type(d.panel_type)
                .map(|t| t.name.clone())
                .unwrap_or_else(|| tr("(none)").to_string());
            egui::ComboBox::from_id_salt("panel_type")
                .selected_text(tname)
                .show_ui(ui, |ui| {
                    for t in &d.data.floor_types {
                        ui.selectable_value(&mut d.panel_type, t.id, &t.name);
                    }
                });
            ui.end_row();
            ui.label(tr("Rectangle x1, y1, x2, y2 (m)"));
            ui.horizontal(|ui| {
                for v in &mut d.panel_rect {
                    num(ui, v, 0.1, "");
                }
            });
            ui.label(tr("Distribution"));
            egui::ComboBox::from_id_salt("panel_dist")
                .selected_text(trs(d.panel_dist.label()))
                .show_ui(ui, |ui| {
                    for k in FloorDistribution::ALL {
                        ui.selectable_value(&mut d.panel_dist, k, trs(k.label()));
                    }
                });
            ui.end_row();
            ui.label(tr("Dead case"));
            case_combo(ui, "panel_dead_case", &mut d.dead_case, model);
            ui.label(tr("Live case"));
            case_combo(ui, "panel_live_case", &mut d.live_case, model);
            ui.end_row();
            ui.label(tr("Yield-line factor (partial)"));
            num(ui, &mut d.data.yield_factor, 0.01, "");
            if ui.small_button(tr("Reset")).clicked() {
                d.data.yield_factor = 1.0;
            }
            theme::partial_badge(ui);
            ui.end_row();
        });
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add panel")).clicked() {
            let z = d
                .data
                .storey(d.panel_storey)
                .map(|s| s.floor_z())
                .unwrap_or(0.0);
            let id = d.data.next_floor_load_id();
            d.data.floor_loads.push(FloorLoadAssign {
                id,
                type_id: d.panel_type,
                storey: if d.panel_storey == 0 {
                    None
                } else {
                    Some(d.panel_storey)
                },
                rect: d.panel_rect,
                z,
                distribution: d.panel_dist,
                dead_case: d.dead_case,
                live_case: d.live_case,
                part: FloorPart::Both,
            });
        }
        if ui
            .button(tr("Add panels for all storeys (grid bays)"))
            .clicked()
        {
            // Panels between consecutive X/Y grid lines on every storey.
            let xs: Vec<f64> = {
                let mut v: Vec<f64> = d
                    .data
                    .grids
                    .iter()
                    .filter(|g| g.kind == GridKind::X)
                    .map(|g| g.position)
                    .collect();
                v.sort_by(|a, b| a.partial_cmp(b).unwrap());
                v
            };
            let ys: Vec<f64> = {
                let mut v: Vec<f64> = d
                    .data
                    .grids
                    .iter()
                    .filter(|g| g.kind == GridKind::Y)
                    .map(|g| g.position)
                    .collect();
                v.sort_by(|a, b| a.partial_cmp(b).unwrap());
                v
            };
            let storeys = d.data.storeys.clone();
            for s in &storeys {
                for xw in xs.windows(2) {
                    for yw in ys.windows(2) {
                        let id = d.data.next_floor_load_id();
                        d.data.floor_loads.push(FloorLoadAssign {
                            id,
                            type_id: d.panel_type,
                            storey: Some(s.id),
                            rect: [xw[0], yw[0], xw[1], yw[1]],
                            z: s.floor_z(),
                            distribution: d.panel_dist,
                            dead_case: d.dead_case,
                            live_case: d.live_case,
                            part: FloorPart::Both,
                        });
                    }
                }
            }
        }
        if ui
            .button(tr("Generate pattern cases (alternate spans)"))
            .clicked()
        {
            act.pattern = true;
        }
    });
    // Existing panels.
    let mut delete: Option<u32> = None;
    egui::Grid::new("floor_panels")
        .num_columns(7)
        .striped(true)
        .show(ui, |ui| {
            for h in ["Panel", "Type", "Storey", "Rect (m)", "z (m)", "Part", ""] {
                ui.label(theme::header(trs(h)));
            }
            ui.end_row();
            for f in &d.data.floor_loads {
                ui.label(f.id.to_string());
                ui.label(
                    d.data
                        .floor_type(f.type_id)
                        .map(|t| t.name.clone())
                        .unwrap_or_default(),
                );
                ui.label(
                    f.storey
                        .and_then(|s| d.data.storey(s))
                        .map(|s| s.name.clone())
                        .unwrap_or_else(|| "-".into()),
                );
                ui.label(format!(
                    "{},{} - {},{}",
                    fmt_num(f.rect[0]),
                    fmt_num(f.rect[1]),
                    fmt_num(f.rect[2]),
                    fmt_num(f.rect[3])
                ));
                ui.label(fmt_num(f.z));
                ui.label(trs(f.part.label()));
                if ui.small_button(tr("Delete")).clicked() {
                    delete = Some(f.id);
                }
                ui.end_row();
            }
        });
    if let Some(id) = delete {
        d.data.floor_loads.retain(|f| f.id != id);
    }
}

fn plane_ui(
    ui: &mut egui::Ui,
    d: &mut StoreyDraft,
    model: Option<&EditModel>,
    selected_plates: &[u32],
) {
    ui.label(theme::small(tr(
        "Pressure on selected plates, lumped to plate nodes by tributary area (resultant exact for linear fields, partial). Earth-pressure Ka/gamma are editable partial defaults.",
    )));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add plane load (selected plates)")).clicked() {
            let id = d.data.next_plane_load_id();
            let mut l = PlaneLoad::new(id, d.dead_case);
            l.plates = selected_plates.to_vec();
            d.data.plane_loads.push(l);
        }
        if ui
            .button(tr("Add hydrostatic load (selected plates)"))
            .clicked()
        {
            let id = d.data.next_plane_load_id();
            let mut l = PlaneLoad::new(id, d.dead_case);
            l.kind = PlaneKind::Hydrostatic;
            l.dir = [1.0, 0.0, 0.0];
            l.plates = selected_plates.to_vec();
            d.data.plane_loads.push(l);
        }
        ui.label(trf!(
            "{} plate(s) selected",
            "已选 {} 个板单元",
            selected_plates.len()
        ));
    });
    let mut delete: Option<u32> = None;
    for l in &mut d.data.plane_loads {
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            ui.add(egui::TextEdit::singleline(&mut l.name).desired_width(90.0));
            egui::ComboBox::from_id_salt(("plane_kind", l.id))
                .selected_text(trs(l.kind.label()))
                .show_ui(ui, |ui| {
                    for k in PlaneKind::ALL {
                        ui.selectable_value(&mut l.kind, k, trs(k.label()));
                    }
                });
            ui.label(tr("Case"));
            case_combo(ui, &format!("plane_case_{}", l.id), &mut l.case, model);
            ui.label(trf!("{} plates", "{} 个板", l.plates.len()));
            if ui.small_button(tr("Use selected plates")).clicked() {
                l.plates = selected_plates.to_vec();
            }
            if ui.small_button(tr("Delete")).clicked() {
                delete = Some(l.id);
            }
        });
        egui::Grid::new(("plane_params", l.id))
            .num_columns(4)
            .striped(true)
            .show(ui, |ui| {
                ui.label(tr("Direction (x, y, z)"));
                ui.horizontal(|ui| {
                    for v in &mut l.dir {
                        num(ui, v, 0.05, "");
                    }
                });
                ui.label(tr("p0 / p1 (Pa)"));
                ui.horizontal(|ui| {
                    num(ui, &mut l.p0, 50.0, "");
                    num(ui, &mut l.p1, 50.0, "");
                });
                ui.end_row();
                ui.label(tr("Surface z (m)"));
                num(ui, &mut l.surface_z, 0.1, "");
                ui.label(tr("Density rho (kg/m3)"));
                num(ui, &mut l.rho, 10.0, "");
                ui.end_row();
                ui.label(tr("Ka (partial)"));
                num(ui, &mut l.ka, 0.01, "");
                ui.label(tr("Gamma (N/m3, partial)"));
                num(ui, &mut l.gamma, 100.0, "");
                ui.end_row();
                ui.label(tr("Surcharge (Pa)"));
                num(ui, &mut l.surcharge, 100.0, "");
                ui.label(tr("Trapezoid axis / coords"));
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut l.axis).range(0..=2));
                    num(ui, &mut l.coord0, 0.1, "");
                    num(ui, &mut l.coord1, 0.1, "");
                });
                ui.end_row();
            });
        if let Some(m) = model {
            let f = plane_load_resultant(m, l);
            ui.label(theme::small(trf!(
                "Resultant (kN): {}, {}, {}",
                "合力 (kN)：{}，{}，{}",
                fmt_num(f[0] / 1000.0),
                fmt_num(f[1] / 1000.0),
                fmt_num(f[2] / 1000.0)
            )));
        }
    }
    if let Some(id) = delete {
        d.data.plane_loads.retain(|l| l.id != id);
    }
}

fn temp_settle_ui(
    ui: &mut egui::Ui,
    d: &mut StoreyDraft,
    model: Option<&EditModel>,
    selected_members: &[u32],
    selected_nodes: &[u32],
) {
    ui.label(theme::header(tr("Group temperature")));
    ui.label(theme::small(tr(
        "Uniform dT plus through-depth gradient on the selected elements, in one load case.",
    )));
    ui.horizontal_wrapped(|ui| {
        if ui
            .button(tr("Add temperature group (selected elements)"))
            .clicked()
        {
            let id = d.data.next_temp_group_id();
            d.data.temp_groups.push(TempGroup {
                id,
                name: format!("TG{id}"),
                case: d.dead_case,
                members: selected_members.to_vec(),
                dt: 20.0,
                dt_grad: 0.0,
                h: 0.6,
            });
        }
        ui.label(trf!(
            "{} element(s) selected",
            "已选 {} 个单元",
            selected_members.len()
        ));
    });
    let mut delete: Option<u32> = None;
    for g in &mut d.data.temp_groups {
        ui.horizontal_wrapped(|ui| {
            ui.add(egui::TextEdit::singleline(&mut g.name).desired_width(80.0));
            ui.label(tr("Case"));
            case_combo(ui, &format!("tg_case_{}", g.id), &mut g.case, model);
            ui.label(tr("dT (K)"));
            num(ui, &mut g.dt, 1.0, "");
            ui.label(tr("Gradient dT (K)"));
            num(ui, &mut g.dt_grad, 1.0, "");
            ui.label(tr("Depth h (m)"));
            num(ui, &mut g.h, 0.05, "");
            ui.label(trf!("{} elements", "{} 个单元", g.members.len()));
            if ui.small_button(tr("Use selected")).clicked() {
                g.members = selected_members.to_vec();
            }
            if ui.small_button(tr("Delete")).clicked() {
                delete = Some(g.id);
            }
        });
    }
    if let Some(id) = delete {
        d.data.temp_groups.retain(|g| g.id != id);
    }
    ui.separator();
    ui.label(theme::header(tr("Settlement group")));
    ui.label(theme::small(tr(
        "Specified displacement pattern on the selected support nodes, in one load case (DOFs must be restrained).",
    )));
    ui.horizontal_wrapped(|ui| {
        if ui
            .button(tr("Add settlement group (selected nodes)"))
            .clicked()
        {
            let id = d.data.next_settlement_group_id();
            d.data.settlement_groups.push(SettlementGroup {
                id,
                name: format!("SG{id}"),
                case: d.dead_case,
                nodes: selected_nodes.to_vec(),
                disp: [None, None, Some(-0.01), None, None, None],
            });
        }
        ui.label(trf!(
            "{} node(s) selected",
            "已选 {} 个节点",
            selected_nodes.len()
        ));
    });
    let mut delete: Option<u32> = None;
    for g in &mut d.data.settlement_groups {
        ui.horizontal_wrapped(|ui| {
            ui.add(egui::TextEdit::singleline(&mut g.name).desired_width(80.0));
            ui.label(tr("Case"));
            case_combo(ui, &format!("sg_case_{}", g.id), &mut g.case, model);
            ui.label(tr("Dz (m)"));
            let mut dz = g.disp[2].unwrap_or(0.0);
            num(ui, &mut dz, 0.001, "");
            g.disp[2] = Some(dz);
            ui.label(tr("Dx (m)"));
            let mut dx = g.disp[0].unwrap_or(0.0);
            num(ui, &mut dx, 0.001, "");
            g.disp[0] = if dx == 0.0 { None } else { Some(dx) };
            ui.label(trf!("{} nodes", "{} 个节点", g.nodes.len()));
            if ui.small_button(tr("Use selected")).clicked() {
                g.nodes = selected_nodes.to_vec();
            }
            if ui.small_button(tr("Delete")).clicked() {
                delete = Some(g.id);
            }
        });
    }
    if let Some(id) = delete {
        d.data.settlement_groups.retain(|g| g.id != id);
    }
}

fn bom_ui(ui: &mut egui::Ui, d: &mut StoreyDraft, model: Option<&EditModel>, act: &mut Actions) {
    ui.label(theme::small(tr(
        "Quantities from prismatic members/plates; rebar from design As or an assumed ratio, tendons from profiles, studs from composite layout (partial).",
    )));
    let def = BomParams::default();
    let p = &mut d.data.bom;
    egui::Grid::new("bom_params")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            let rows: [(&str, &mut f64, f64); 9] = [
                (
                    "Steel density (kg/m3)",
                    &mut p.steel_density,
                    def.steel_density,
                ),
                (
                    "Rebar density (kg/m3)",
                    &mut p.rebar_density,
                    def.rebar_density,
                ),
                (
                    "Tendon density (kg/m3)",
                    &mut p.tendon_density,
                    def.tendon_density,
                ),
                (
                    "Rebar lap factor (partial)",
                    &mut p.rebar_lap_factor,
                    def.rebar_lap_factor,
                ),
                (
                    "Stirrup ratio (partial)",
                    &mut p.stirrup_ratio,
                    def.stirrup_ratio,
                ),
                (
                    "Concrete waste factor (partial)",
                    &mut p.concrete_waste,
                    def.concrete_waste,
                ),
                (
                    "Steel waste factor (partial)",
                    &mut p.steel_waste,
                    def.steel_waste,
                ),
                (
                    "Assumed rebar ratio (partial)",
                    &mut p.default_rebar_ratio,
                    def.default_rebar_ratio,
                ),
                (
                    "Stud unit weight kg (partial)",
                    &mut p.stud_weight,
                    def.stud_weight,
                ),
            ];
            for (label, v, dv) in rows {
                ui.label(trs(label));
                num(ui, v, 0.01, "");
                if ui
                    .add_enabled(*v != dv, egui::Button::new(tr("Reset")).small())
                    .clicked()
                {
                    *v = dv;
                }
                theme::partial_badge(ui);
                ui.end_row();
            }
        });
    if let Some(m) = model {
        let mut scratch = m.clone();
        let _ = scratch.edit_loads(|l| l.storey = d.data.clone());
        ui.separator();
        egui::Grid::new("bom_rows")
            .num_columns(5)
            .striped(true)
            .show(ui, |ui| {
                for h in ["Category", "Item", "Unit", "Quantity", "With waste/lap"] {
                    ui.label(theme::header(trs(h)));
                }
                ui.end_row();
                for r in bill_of_material(&scratch) {
                    ui.label(trs(r.category));
                    ui.label(trs(&r.item));
                    ui.label(r.unit);
                    ui.label(fmt_num(r.qty));
                    ui.label(fmt_num(r.qty_gross));
                    ui.end_row();
                }
            });
    }
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Export CSV")).clicked() {
            act.export_bom = true;
        }
        if ui.button(tr("Open table")).clicked() {
            act.open_table = Some(super::panes::TableKind::Bom);
        }
    });
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.storey.draft.take() else {
        return;
    };
    let model_snapshot = app.project.model.clone();
    let selected_plates: Vec<u32> = app.selected.plates().iter().map(|p| p.0).collect();
    let selected_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let selected_nodes: Vec<u32> = app.selected.nodes().iter().map(|n| n.0).collect();
    let mut open = true;
    let mut act = Actions::default();
    let tool = d.tool;
    let foot = std::rc::Rc::new(std::cell::Cell::new((false, false, false)));
    let foot2 = foot.clone();
    let footer = move |ui: &mut egui::Ui| {
        let (mut a, mut s, mut c) = foot2.get();
        let (_, escape) = theme::footer_row(ui, |ui| {
            if theme::footer_button(ui, tr("Apply"), true, true) {
                a = true;
            }
            if theme::footer_button(ui, tr("Apply and solve"), false, true) {
                a = true;
                s = true;
            }
            if theme::footer_button(ui, tr("Close"), false, true) {
                c = true;
            }
        });
        c |= escape;
        foot2.set((a, s, c));
    };
    let mut win = egui::Window::new(trs(tool.label()))
        .id(egui::Id::unique(("nx_storey", tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 90.0));
    if app.storey.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 90.0));
    }
    win.dockable(
        ctx,
        egui::Id::unique(("nx_storey", tool.label())),
        trs(tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            ui.horizontal_wrapped(|ui| {
                for (i, name) in TABS.iter().enumerate() {
                    ui.selectable_value(&mut d.tab, i, trs(name));
                }
            });
            ui.separator();
            if model_snapshot.is_none() {
                ui.label(tr("No model loaded"));
            }
            match d.tab {
                0 => storeys_ui(ui, &mut d, model_snapshot.as_ref(), &mut act),
                1 => grids_ui(ui, &mut d, model_snapshot.as_ref()),
                2 => floor_ui(ui, &mut d, model_snapshot.as_ref(), &mut act),
                3 => plane_ui(ui, &mut d, model_snapshot.as_ref(), &selected_plates),
                4 => temp_settle_ui(
                    ui,
                    &mut d,
                    model_snapshot.as_ref(),
                    &selected_members,
                    &selected_nodes,
                ),
                _ => bom_ui(ui, &mut d, model_snapshot.as_ref(), &mut act),
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );

    let (foot_apply, foot_solve, foot_close) = foot.get();
    act.apply = foot_apply;
    act.solve = foot_solve;
    act.close = foot_close;
    if let Some(storey_id) = act.select_storey
        && let Some(m) = app.project.model.as_ref()
    {
        let data = &m.loads().storey;
        let mut states: Vec<viewport_poc::selection::SelectionState> = data
            .nodes_of_storey(m, storey_id)
            .into_iter()
            .map(|n| {
                viewport_poc::selection::SelectionState::Node(viewport_poc::edit_model::NodeId(n))
            })
            .collect();
        states.extend(data.members_of_storey(m, storey_id).into_iter().map(|mm| {
            viewport_poc::selection::SelectionState::Member(viewport_poc::edit_model::MemberId(mm))
        }));
        app.selected.clear();
        app.selected.extend_states(states);
    }
    if act.copy_storey.is_some() || act.pattern || act.batch_copy {
        // Apply the draft first so copy/pattern see current data, then
        // run as a second undo step on the committed model.  The batch
        // copy itself is one undo step for the whole height list.
        if app.commit_storey_draft(&mut d)
            && let Some(mut model) = app.project.model.clone()
        {
            let r = if act.batch_copy {
                match viewport_poc::wizards::parse_lengths(&d.batch_heights) {
                    Ok(heights) => copy_storeys(&mut model, d.batch_source, &heights).map(|rep| {
                        let rows: Vec<String> = rep
                            .storeys
                            .iter()
                            .map(|c| {
                                trf!(
                                    "{} ({} m): {} nodes, {} elements",
                                    "{}（{} m）：{} 个节点，{} 个单元",
                                    c.name,
                                    fmt_num(c.height),
                                    c.nodes,
                                    c.members
                                )
                            })
                            .collect();
                        trf!(
                            "Batch copy: {} storey(s), {} nodes, {} elements — {}",
                            "批量复制：{} 层，{} 个节点，{} 个单元——{}",
                            rep.storeys.len(),
                            rep.total_nodes,
                            rep.total_members,
                            rows.join("; ")
                        )
                    }),
                    Err(e) => Err(trf!("Invalid heights list ({})", "层高列表无效（{}）", e)),
                }
            } else if let Some(sid) = act.copy_storey {
                copy_storey(&mut model, sid).map(|(id, n, mm)| {
                    trf!(
                        "Storey copied: new storey {}, {} nodes, {} elements",
                        "楼层已复制：新楼层 {}，{} 个节点，{} 个单元",
                        id,
                        n,
                        mm
                    )
                })
            } else {
                generate_pattern_cases(&mut model)
                    .map(|_| tr("Pattern cases LL-PAT-A / LL-PAT-B generated").to_string())
            };
            match r {
                Ok(label) => {
                    if app.commit_edit(model, label.clone()) {
                        app.messages.push(AppMessage::info(label));
                        if let Some(m) = app.project.model.as_ref() {
                            d.data = m.loads().storey.clone();
                        }
                    }
                }
                Err(e) => d.error = Some(e),
            }
        }
    }
    if act.export_bom
        && let Some(m) = app.project.model.as_ref()
    {
        let csv = bom_csv(&bill_of_material(m));
        let path = std::env::temp_dir().join("bill_of_material.csv");
        match std::fs::write(&path, csv) {
            Ok(()) => app.messages.push(AppMessage::info(trf!(
                "Report written to {}",
                "报告已写入 {}",
                path.display()
            ))),
            Err(e) => d.error = Some(trf!("report: {e}", "报告：{e}")),
        }
    }
    if let Some(kind) = act.open_table {
        app.open_table(kind);
    }
    if act.apply && app.commit_storey_draft(&mut d) && act.solve {
        app.run_solve();
    }
    if open && !act.close {
        app.storey.draft = Some(d);
    }
}

/// Debug demo scenes: `NX_STOREY_DEMO=storeys|grids|floor|plane|temp|bom|model|gridmove|storeyheight|batchcopy` (last three: MODELING M3).
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    let Ok(scene) = std::env::var("NX_STOREY_DEMO") else {
        return;
    };
    app.project.load_model(
        "Storey frame demo".into(),
        viewport_poc::storey::storey_demo(),
    );
    app.rebuild_scene();
    app.run_solve();
    app.fit_view();
    let tool = match scene.as_str() {
        "grids" | "gridmove" => StoreyTool::DefineGrid,
        "floor" => StoreyTool::AssignFloorLoads,
        "plane" => StoreyTool::Hydrostatic,
        "temp" => StoreyTool::TempGroup,
        "bom" => StoreyTool::Bom,
        "model" => return,
        _ => StoreyTool::Storeys,
    };
    app.open_storey_tool(tool);
    app.storey.pin_right = true;
    // MODELING M3 screenshot scenes: preset the draft edit so the
    // drive preview / batch fields are visible.
    if let Some(d) = app.storey.draft.as_mut() {
        match scene.as_str() {
            "gridmove" => {
                if let Some(g) = d.data.grids.iter_mut().find(|g| g.id == 2) {
                    g.position = 7.5;
                }
            }
            "storeyheight" => {
                if let Some(s) = d.data.storeys.iter_mut().find(|s| s.id == 1) {
                    s.height = 4.2;
                }
            }
            "batchcopy" => {
                d.batch_source = 3;
                d.batch_heights = "3.6 3.6 4.2".into();
            }
            _ => {}
        }
    }
}

/// Table rows for the new TableKinds (storey / floor load / BOM).
pub(crate) fn table_rows(
    model: &EditModel,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    match kind {
        super::panes::TableKind::Storey => (
            vec![
                s("Storey"),
                s("Base elevation (m)"),
                s("Height (m)"),
                s("Rigid diaphragm"),
                s("Nodes"),
                s("Elements"),
                s("Mass (t)"),
                s("Stiffness est. (kN/m)"),
            ],
            storey_table(model, None, None)
                .into_iter()
                .map(|r| {
                    vec![
                        r.name,
                        fmt_num(r.elevation),
                        fmt_num(r.height),
                        if r.rigid { s("Yes") } else { s("No") },
                        r.n_nodes.to_string(),
                        r.n_members.to_string(),
                        fmt_num(r.mass / 1000.0),
                        fmt_num(r.stiffness_est / 1000.0),
                    ]
                })
                .collect(),
        ),
        super::panes::TableKind::FloorLoad => (
            vec![
                s("Panel"),
                s("Type"),
                s("Storey"),
                s("Rect (m)"),
                s("z (m)"),
                s("Distribution"),
                s("Dead case"),
                s("Live case"),
                s("Part"),
            ],
            model
                .loads()
                .storey
                .floor_loads
                .iter()
                .map(|f| {
                    let d = &model.loads().storey;
                    vec![
                        f.id.to_string(),
                        d.floor_type(f.type_id)
                            .map(|t| t.name.clone())
                            .unwrap_or_default(),
                        f.storey
                            .and_then(|x| d.storey(x))
                            .map(|x| x.name.clone())
                            .unwrap_or_else(|| "-".into()),
                        format!(
                            "{},{} - {},{}",
                            fmt_num(f.rect[0]),
                            fmt_num(f.rect[1]),
                            fmt_num(f.rect[2]),
                            fmt_num(f.rect[3])
                        ),
                        fmt_num(f.z),
                        s(f.distribution.label()),
                        f.dead_case.to_string(),
                        f.live_case.to_string(),
                        s(f.part.label()),
                    ]
                })
                .collect(),
        ),
        super::panes::TableKind::Bom => (
            vec![
                s("Category"),
                s("Item"),
                s("Unit"),
                s("Quantity"),
                s("With waste/lap"),
                s("Note"),
            ],
            bill_of_material(model)
                .into_iter()
                .map(|r| {
                    vec![
                        s(r.category),
                        r.item,
                        s(r.unit),
                        fmt_num(r.qty),
                        fmt_num(r.qty_gross),
                        s(r.note),
                    ]
                })
                .collect(),
        ),
        _ => (Vec::new(), Vec::new()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tool_labels_unique() {
        let mut labels: Vec<&str> = StoreyTool::ALL.iter().map(|t| t.label()).collect();
        labels.sort_unstable();
        labels.dedup();
        assert_eq!(labels.len(), StoreyTool::ALL.len());
    }

    #[test]
    fn zh_coverage() {
        let src = include_str!("storey.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            for cap in src.split(pat).skip(1) {
                if let Some(end) = cap.find('"') {
                    let s = &cap[..end];
                    if !s.is_empty() && viewport_poc::i18n::zh(s).is_none() {
                        missing.push(s.to_string());
                    }
                }
            }
        }
        for t in StoreyTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        for t in TABS {
            if viewport_poc::i18n::zh(t).is_none() {
                missing.push(t.to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
