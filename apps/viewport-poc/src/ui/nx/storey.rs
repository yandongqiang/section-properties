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
    BomParams, FloorDistribution, FloorLoadAssign, FloorLoadType, FloorPart, GridKind, GridLine,
    PlaneKind, PlaneLoad, SettlementGroup, StoreyData, StoreyDef, TempGroup, bill_of_material,
    bom_csv, copy_storey, generate_grids, generate_pattern_cases, plane_load_resultant,
    storey_table,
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
            data,
            error: None,
            gen_nx: 3,
            gen_dx: 6.0,
            gen_ny: 3,
            gen_dy: 6.0,
        });
    }

    /// Commit the draft data as one undo step.
    fn commit_storey_draft(&mut self, d: &mut StoreyDraft) -> bool {
        let data = d.data.clone();
        let label = trs(d.tool.label()).to_string();
        let ok = self.commit_prop(label, |m| m.edit_loads(|l| l.storey = data));
        if ok {
            if let Some(m) = self.project.model.as_ref() {
                d.data = m.loads().storey.clone();
            }
            d.error = None;
        }
        ok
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
    select_storey: Option<u32>,
    pattern: bool,
    export_bom: bool,
    open_table: Option<super::panes::TableKind>,
    solve: bool,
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

fn grids_ui(ui: &mut egui::Ui, d: &mut StoreyDraft) {
    ui.label(theme::small(tr(
        "X grids are lines x = const, Y grids y = const, radial grids are rays from the origin (snap only, partial). Point picking snaps to grid lines within half the point-grid spacing.",
    )));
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
                1 => grids_ui(ui, &mut d),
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
    if act.copy_storey.is_some() || act.pattern {
        // Apply the draft first so copy/pattern see current data, then
        // run as a second undo step on the committed model.
        if app.commit_storey_draft(&mut d)
            && let Some(mut model) = app.project.model.clone()
        {
            let r = if let Some(sid) = act.copy_storey {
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

/// Debug demo scenes: `NX_STOREY_DEMO=storeys|grids|floor|plane|temp|bom|model`.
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
        "grids" => StoreyTool::DefineGrid,
        "floor" => StoreyTool::AssignFloorLoads,
        "plane" => StoreyTool::Hydrostatic,
        "temp" => StoreyTool::TempGroup,
        "bom" => StoreyTool::Bom,
        "model" => return,
        _ => StoreyTool::Storeys,
    };
    app.open_storey_tool(tool);
    app.storey.pin_right = true;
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
