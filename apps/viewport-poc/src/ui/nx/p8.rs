//! Civil NX roadmap phase P8: construction stage analysis — Structure /
//! Boundary / Load Groups, Define Construction Stage, CS Analysis Control,
//! Time Dependent Material (creep / shrinkage, comp. strength) and its
//! material link, Tendon Property / Profile (with the loss table), the
//! Stage/Step History Graph, the stage / tendon overlay and the P8 tables.
//!
//! Input lives in `LoadsData::stage`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).
//! Every code-derived value has its code default, a Reset button and its
//! verification status (hover = source).

use crate::ui::dock::DockableWindow;
use egui;

use structural_analysis::time_dependent::{ParamInfo, VerificationStatus};
use viewport_poc::app_state::{ActiveResult, AnalysisStatus, AppMessage};
use viewport_poc::edit_model::{EditModel, LoadCaseId, MemberId};
use viewport_poc::prestress_data::{
    ANCHOR_TYPES, DUCT_TYPES, ProfileCurve, TdCode, TdMaterial, TendonProfileDef, TendonProperty,
    chain_geometry,
};
use viewport_poc::stage::{
    CS_CASES, ConstructionData, GroupActivation, LoadGroup, NamedGroup, StageDef,
};

use super::super::theme;
use super::p2::fmt_num;
use super::p7::{CompSel, comp_editor, ids_to_text, parse_ids};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::trf;
use viewport_poc::i18n::trs;

/// P8 tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StageTool {
    StructureGroup,
    BoundaryGroup,
    LoadGroup,
    Stages,
    Control,
    TdMaterial,
    TdLink,
    TendonProperty,
    TendonProfile,
    History,
}

impl StageTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [StageTool; 10] = [
        StageTool::StructureGroup,
        StageTool::BoundaryGroup,
        StageTool::LoadGroup,
        StageTool::Stages,
        StageTool::Control,
        StageTool::TdMaterial,
        StageTool::TdLink,
        StageTool::TendonProperty,
        StageTool::TendonProfile,
        StageTool::History,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            StageTool::StructureGroup => "Structure Group",
            StageTool::BoundaryGroup => "Boundary Group",
            StageTool::LoadGroup => "Define Load Group",
            StageTool::Stages => "Define Construction Stage",
            StageTool::Control => "Construction Stage Analysis Control",
            StageTool::TdMaterial => "Time Dependent Material (Creep/Shrinkage)",
            StageTool::TdLink => "Time Dependent Material Link",
            StageTool::TendonProperty => "Tendon Property",
            StageTool::TendonProfile => "Tendon Profile",
            StageTool::History => "Stage/Step History Graph",
        }
    }
}

/// Dialog draft.
#[derive(Debug, Clone)]
pub struct CsDraft {
    pub tool: StageTool,
    pub data: ConstructionData,
    pub sel: usize,
    pub ids_text: String,
    pub points_text: String,
    pub steps_text: String,
    pub error: Option<String>,
    pub comp: CompSel,
}

pub struct P8State {
    pub draft: Option<CsDraft>,
    /// Pin the dialog to the top-right corner (screenshot scenarios).
    pub pin_right: bool,
    /// Draw tendon profiles in the viewport.
    pub show_tendons: bool,
    /// Highlight the active elements of this stage (index) in the viewport.
    pub show_stage: Option<usize>,
    /// Tendon profile exaggeration in the viewport.
    pub tendon_scale: f64,
}

impl Default for P8State {
    fn default() -> Self {
        Self {
            draft: None,
            pin_right: false,
            show_tendons: true,
            show_stage: None,
            tendon_scale: 5.0,
        }
    }
}

fn points_to_text(p: &[[f64; 2]]) -> String {
    p.iter()
        .map(|q| format!("{}, {}", fmt_num(q[0]), fmt_num(q[1])))
        .collect::<Vec<_>>()
        .join("\n")
}

fn steps_to_text(v: &[f64]) -> String {
    v.iter().map(|x| fmt_num(*x)).collect::<Vec<_>>().join(", ")
}

fn parse_steps(t: &str) -> Result<Vec<f64>, String> {
    t.split(|c: char| c == ',' || c == ';' || c.is_whitespace())
        .filter(|s| !s.is_empty())
        .map(|s| {
            s.parse::<f64>()
                .map_err(|_| trf!("'{s}' is not a number of days", "'{s}' 不是有效天数"))
        })
        .collect()
}

fn status_text(s: VerificationStatus) -> &'static str {
    match s {
        VerificationStatus::Verified => "verified",
        VerificationStatus::VerifiedSecondary => "verified (secondary)",
        VerificationStatus::Partial => "partial",
        VerificationStatus::Unverified => "unverified",
    }
}

fn prov_label(ui: &mut egui::Ui, rows: &[ParamInfo], key: &str) {
    match rows.iter().find(|r| r.key == key) {
        Some(r) => {
            ui.label(theme::small(status_text(r.status)))
                .on_hover_text(format!("{} — {}", r.label, r.source));
        }
        None => {
            ui.label(theme::small("—"));
        }
    }
}

fn num(ui: &mut egui::Ui, v: &mut f64, speed: f64) -> bool {
    ui.add(egui::DragValue::new(v).speed(speed).max_decimals(6))
        .changed()
}

fn reset(ui: &mut egui::Ui, differs: bool) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr("Reset to the code value"))
        .clicked()
}

/// One editable code value row: label, value, status, reset.
fn code_row(ui: &mut egui::Ui, rows: &[ParamInfo], key: &str, label: &str, v: &mut f64, def: f64) {
    ui.label(trs(label));
    num(ui, v, (def.abs() * 0.01).max(1e-6));
    prov_label(ui, rows, key);
    if reset(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

/// Generic x–y plot; `vlines` are x positions of stage boundaries.
pub(crate) fn xy_plot(
    ui: &mut egui::Ui,
    series: &[(String, egui::Color32, Vec<[f64; 2]>)],
    xlabel: &str,
    vlines: &[f64],
    size: egui::Vec2,
) {
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let p = ui.painter_at(rect);
    let vis = ui.visuals();
    p.rect_stroke(rect, 2.0, egui::Stroke::new(1.0_f32, vis.weak_text_color()), egui::StrokeKind::Inside);
    let pts: Vec<&[f64; 2]> = series.iter().flat_map(|s| s.2.iter()).collect();
    if pts.len() < 2 {
        return;
    }
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, 0.0f64, 0.0f64);
    for q in &pts {
        x0 = x0.min(q[0]);
        x1 = x1.max(q[0]);
        y0 = y0.min(q[1]);
        y1 = y1.max(q[1]);
    }
    if x1 - x0 < 1e-12 {
        x1 = x0 + 1.0;
    }
    if y1 - y0 < 1e-12 {
        y1 = y0 + 1.0;
    }
    let (ml, mb) = (8.0, 16.0);
    let to = |q: [f64; 2]| {
        egui::pos2(
            rect.left() + ml + (rect.width() - ml - 6.0) * ((q[0] - x0) / (x1 - x0)) as f32,
            rect.bottom() - mb - (rect.height() - mb - 16.0) * ((q[1] - y0) / (y1 - y0)) as f32,
        )
    };
    let weak = vis.weak_text_color();
    for &x in vlines {
        let a = to([x, y0]);
        let b = to([x, y1]);
        p.add(egui::Shape::dashed_line(
            &[a, b],
            egui::Stroke::new(1.0_f32, weak),
            4.0,
            3.0,
        ));
    }
    if y0 < 0.0 && y1 > 0.0 {
        p.line_segment(
            [to([x0, 0.0]), to([x1, 0.0])],
            egui::Stroke::new(1.0_f32, weak),
        );
    }
    let font = egui::FontId::proportional(10.0);
    for (k, (name, col, s)) in series.iter().enumerate() {
        if s.len() >= 2 {
            p.add(egui::Shape::line(
                s.iter().map(|q| to(*q)).collect(),
                egui::Stroke::new(2.0_f32, *col),
            ));
        }
        for q in s {
            p.circle_filled(to(*q), 2.0, *col);
        }
        p.text(
            egui::pos2(rect.right() - 4.0, rect.top() + 3.0 + 12.0 * k as f32),
            egui::Align2::RIGHT_TOP,
            name,
            font.clone(),
            *col,
        );
    }
    p.text(
        egui::pos2(rect.left() + 3.0, rect.top() + 3.0),
        egui::Align2::LEFT_TOP,
        format!("{} … {}", fmt_num(y0), fmt_num(y1)),
        font.clone(),
        vis.text_color(),
    );
    p.text(
        egui::pos2(rect.right() - 3.0, rect.bottom() - 3.0),
        egui::Align2::RIGHT_BOTTOM,
        format!("{xlabel} {} – {}", fmt_num(x0), fmt_num(x1)),
        font,
        vis.text_color(),
    );
}

impl ViewportApp {
    pub(crate) fn open_stage_tool(&mut self, tool: StageTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.construction().clone();
        let mut d = CsDraft {
            tool,
            data,
            sel: 0,
            ids_text: String::new(),
            points_text: String::new(),
            steps_text: String::new(),
            error: None,
            comp: CompSel {
                id: model
                    .members()
                    .get(model.members().len() / 2)
                    .map_or(1, |m| m.id.0),
                ..Default::default()
            },
        };
        d.load_selection();
        if tool == StageTool::History && self.project.analysis_status() != AnalysisStatus::Current {
            self.messages.push(AppMessage::info(
                tr("Run the analysis to see construction-stage results."),
            ));
        }
        self.p8.draft = Some(d);
    }
}

impl CsDraft {
    /// Refresh the text buffers for the selected row.
    fn load_selection(&mut self) {
        let d = &self.data;
        match self.tool {
            StageTool::StructureGroup => {
                self.ids_text = d
                    .structure_groups
                    .get(self.sel)
                    .map(|g| ids_to_text(&g.ids))
                    .unwrap_or_default()
            }
            StageTool::BoundaryGroup => {
                self.ids_text = d
                    .boundary_groups
                    .get(self.sel)
                    .map(|g| ids_to_text(&g.ids))
                    .unwrap_or_default()
            }
            StageTool::Stages => {
                self.steps_text = d
                    .stages
                    .get(self.sel)
                    .map(|s| steps_to_text(&s.extra_steps))
                    .unwrap_or_default()
            }
            StageTool::TendonProfile => {
                if let Some(t) = d.tendons.profiles.get(self.sel) {
                    self.ids_text = ids_to_text(&t.members);
                    self.points_text = points_to_text(&t.points);
                }
            }
            _ => {}
        }
    }

    /// Parse the text buffers back into the data.
    fn store_text(&mut self) -> Result<(), String> {
        match self.tool {
            StageTool::StructureGroup => {
                if let Some(g) = self.data.structure_groups.get_mut(self.sel) {
                    g.ids = parse_ids(&self.ids_text)?;
                }
            }
            StageTool::BoundaryGroup => {
                if let Some(g) = self.data.boundary_groups.get_mut(self.sel) {
                    g.ids = parse_ids(&self.ids_text)?;
                }
            }
            StageTool::Stages => {
                if let Some(s) = self.data.stages.get_mut(self.sel) {
                    s.extra_steps = parse_steps(&self.steps_text)?;
                }
            }
            StageTool::TendonProfile => {
                if let Some(t) = self.data.tendons.profiles.get_mut(self.sel) {
                    t.members = parse_ids(&self.ids_text)?;
                    t.points = super::p6::parse_points(&self.points_text)?;
                }
            }
            _ => {}
        }
        Ok(())
    }
}

fn unique(base: &str, taken: &[&str]) -> String {
    (1..)
        .map(|k| format!("{base}{k}"))
        .find(|n| !taken.contains(&n.as_str()))
        .unwrap_or_else(|| base.to_string())
}

/// Selectable list with New / Delete; returns a new selection index.
fn name_list(ui: &mut egui::Ui, names: &[String], sel: usize) -> Option<usize> {
    let mut out = None;
    egui::ScrollArea::vertical()
        .id_salt("p8_list")
        .max_height(120.0)
        .show(ui, |ui| {
            for (i, n) in names.iter().enumerate() {
                if ui.selectable_label(sel == i, trs(n)).clicked() {
                    out = Some(i);
                }
            }
        });
    out
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p8.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close) = (false, false);
    let mut select: Option<(ActiveResult, u32)> = None;
    let mut show_stage = app.p8.show_stage;
    let mut show_tendons = app.p8.show_tendons;
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let sel_nodes: Vec<u32> = app.selected.nodes().iter().map(|n| n.0).collect();
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    let stage_res = app
        .project
        .analysis
        .as_ref()
        .filter(|_| current)
        .and_then(|a| a.stages.as_ref());
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_p8", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(900.0, 120.0));
    if app.p8.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 120.0));
    }
    win.dockable(ctx, egui::Id::unique(("nx_p8", d.tool.label())), trs(d.tool.label())).open(&mut open).show_scrolled(ctx, |ui| {
        ui.set_max_width(560.0);
        let tool = d.tool;
        match tool {
            StageTool::StructureGroup | StageTool::BoundaryGroup => {
                let structure = tool == StageTool::StructureGroup;
                let names: Vec<String> = if structure {
                    d.data.structure_groups.iter().map(|g| g.name.clone()).collect()
                } else {
                    d.data.boundary_groups.iter().map(|g| g.name.clone()).collect()
                };
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("New")).clicked() {
                        let _ = d.store_text();
                        let taken: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
                        let g = NamedGroup {
                            name: unique(if structure { "SG" } else { "BG" }, &taken),
                            ids: if structure { sel_members.clone() } else { sel_nodes.clone() },
                        };
                        let v = if structure { &mut d.data.structure_groups } else { &mut d.data.boundary_groups };
                        v.push(g);
                        d.sel = v.len() - 1;
                        d.load_selection();
                    }
                    if ui.add_enabled(!names.is_empty(), egui::Button::new(tr("Delete"))).clicked() {
                        let v = if structure { &mut d.data.structure_groups } else { &mut d.data.boundary_groups };
                        if d.sel < v.len() {
                            v.remove(d.sel);
                        }
                        d.sel = d.sel.saturating_sub(1);
                        d.load_selection();
                    }
                });
                if let Some(i) = name_list(ui, &names, d.sel) {
                    let _ = d.store_text();
                    d.sel = i;
                    d.load_selection();
                }
                let v = if structure { &mut d.data.structure_groups } else { &mut d.data.boundary_groups };
                if let Some(g) = v.get_mut(d.sel) {
                    ui.separator();
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Name"));
                        ui.text_edit_singleline(&mut g.name);
                    });
                    ui.label(trs(if structure { "Elements (e.g. 1to6 9)" } else { "Nodes with supports / springs" }));
                    ui.text_edit_multiline(&mut d.ids_text);
                    let pick = if structure { &sel_members } else { &sel_nodes };
                    if ui
                        .add_enabled(!pick.is_empty(), egui::Button::new(trf!("Use selection ({})", "使用选择集（{}）", pick.len())))
                        .clicked()
                    {
                        d.ids_text = ids_to_text(pick);
                    }
                }
                ui.label(theme::small(if structure {
                    "Elements in no structure group are active from the first stage."
                } else {
                    "Supports / springs at nodes in no boundary group are active from the first stage; links always follow their nodes."
                }));
            }
            StageTool::LoadGroup => {
                let names: Vec<String> = d.data.load_groups.iter().map(|g| g.name.clone()).collect();
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("New")).clicked() {
                        let taken: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
                        d.data.load_groups.push(LoadGroup {
                            name: unique("LG", &taken),
                            cases: vec![model.active_case().0],
                        });
                        d.sel = d.data.load_groups.len() - 1;
                    }
                    if ui.add_enabled(!names.is_empty(), egui::Button::new(tr("Delete"))).clicked() && d.sel < d.data.load_groups.len() {
                        d.data.load_groups.remove(d.sel);
                        d.sel = d.sel.saturating_sub(1);
                    }
                });
                if let Some(i) = name_list(ui, &names, d.sel) {
                    d.sel = i;
                }
                if let Some(g) = d.data.load_groups.get_mut(d.sel) {
                    ui.separator();
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Name"));
                        ui.text_edit_singleline(&mut g.name);
                    });
                    ui.label(tr("Loads of the static load cases:"));
                    for c in model.load_cases() {
                        let mut on = g.cases.contains(&c.id.0);
                        let label = if c.self_weight {
                            trf!("{} (incl. self weight, applied per activated element)", "{}（含自重，按激活的单元施加）", c.name)
                        } else {
                            c.name.clone()
                        };
                        if ui.checkbox(&mut on, trs(label)).changed() {
                            if on {
                                g.cases.push(c.id.0);
                            } else {
                                g.cases.retain(|x| *x != c.id.0);
                            }
                        }
                    }
                }
            }
            StageTool::Stages => stages_ui(ui, &mut d, model, stage_res, &mut show_stage, &mut select),
            StageTool::Control => {
                let c = &mut d.data.control;
                ui.checkbox(&mut c.creep, tr("Creep (step-by-step, full stress history)"));
                ui.checkbox(&mut c.shrinkage, tr("Shrinkage (imposed strain increments)"));
                ui.checkbox(&mut c.tendon_time_losses, tr("Tendon time-dependent losses (relaxation σl5, creep/shrinkage σl6)"));
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Auto time steps per stage"));
                    ui.add(egui::DragValue::new(&mut c.auto_steps).range(1..=200));
                });
                ui.label(theme::small(
                    tr("Steps are log-uniform from min(1 d, D/n) to the stage duration D, plus each stage's additional steps. \
                     Method: Bažant step-by-step (midpoint rule), J(t,τ) = 1/E(τ) + φ(t,τ)/E28; first-order in the step size."),
                ));
                ui.label(theme::small(tr("Final-stage results enter load combinations as CS cases: ").to_string() + &CS_CASES.join(", ")));
                ui.label(theme::small(tr("Not implemented: nonlinear / large-displacement CS, tangential installation of new nodes, initial forces of geometric stiffness, re-tensioning.")));
            }
            StageTool::TdMaterial => td_material_ui(ui, &mut d, model),
            StageTool::TdLink => {
                ui.label(tr("Link time-dependent materials to model materials:"));
                let names: Vec<String> = d.data.td_materials.iter().map(|t| t.name.clone()).collect();
                egui::Grid::new("p8_tdlink").num_columns(3).striped(true).show(ui, |ui| {
                    ui.strong(tr("Material"));
                    ui.strong(tr("Creep / Shrinkage + Comp. Strength"));
                    ui.strong(tr("Elements"));
                    ui.end_row();
                    for mat in model.materials() {
                        ui.label(format!("{} {}", mat.id.0, mat.name));
                        let mut cur = d.data.td_links.iter().find(|(id, _)| *id == mat.id.0).map(|(_, n)| n.clone()).unwrap_or_default();
                        let before = cur.clone();
                        egui::ComboBox::from_id_salt(("p8_link", mat.id.0))
                            .selected_text(trs(if cur.is_empty() { "(none)".to_string() } else { cur.clone() }))
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut cur, String::new(), tr("(none)"));
                                for n in &names {
                                    ui.selectable_value(&mut cur, n.clone(), trs(n));
                                }
                            });
                        if cur != before {
                            d.data.td_links.retain(|(id, _)| *id != mat.id.0);
                            if !cur.is_empty() {
                                d.data.td_links.push((mat.id.0, cur));
                            }
                        }
                        ui.label(trs(model.members_with_material(mat.id).len().to_string()));
                        ui.end_row();
                    }
                });
                if model.materials().is_empty() {
                    ui.label(theme::small(tr("No materials: define one in Properties → Material first.")));
                }
            }
            StageTool::TendonProperty => tendon_property_ui(ui, &mut d),
            StageTool::TendonProfile => tendon_profile_ui(ui, &mut d, model, sel_members.as_slice(), stage_res, &mut show_tendons),
            StageTool::History => history_ui(ui, &mut d, model, stage_res, &mut select),
        }
        if let Some(e) = &d.error {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            if tool != StageTool::History && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    });
    app.p8.show_stage = show_stage;
    app.p8.show_tendons = show_tendons;
    if let Some((k, id)) = select {
        app.project.set_active_dynamic(k, id);
    }
    if apply {
        match d.store_text().and_then(|_| {
            let m = app.project.model.as_ref().ok_or("no model")?;
            d.data.validate(m)
        }) {
            Ok(()) => {
                let data = d.data.clone();
                if app.commit_prop(trf!("{}: applied", "{}：已应用", viewport_poc::i18n::trs(d.tool.label())), |m| {
                    m.edit_loads(|l| l.stage = data)
                }) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if open && !close {
        app.p8.draft = Some(d);
    }
}

fn stages_ui(
    ui: &mut egui::Ui,
    d: &mut CsDraft,
    model: &EditModel,
    res: Option<&viewport_poc::stage::StageResults>,
    show_stage: &mut Option<usize>,
    select: &mut Option<(ActiveResult, u32)>,
) {
    let names: Vec<String> = d.data.stages.iter().map(|s| s.name.clone()).collect();
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add")).clicked() {
            let _ = d.store_text();
            let taken: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
            d.data.stages.push(StageDef {
                name: unique("CS", &taken),
                duration: 10.0,
                ..Default::default()
            });
            d.sel = d.data.stages.len() - 1;
            d.load_selection();
        }
        if ui
            .add_enabled(!names.is_empty(), egui::Button::new(tr("Delete")))
            .clicked()
            && d.sel < d.data.stages.len()
        {
            d.data.stages.remove(d.sel);
            d.sel = d.sel.saturating_sub(1);
            d.load_selection();
        }
        if ui.add_enabled(d.sel > 0, egui::Button::new(tr("Up"))).clicked() {
            let _ = d.store_text();
            d.data.stages.swap(d.sel, d.sel - 1);
            d.sel -= 1;
        }
        if ui
            .add_enabled(d.sel + 1 < names.len(), egui::Button::new(tr("Down")))
            .clicked()
        {
            let _ = d.store_text();
            d.data.stages.swap(d.sel, d.sel + 1);
            d.sel += 1;
        }
        let mut hl = show_stage.is_some();
        if ui.checkbox(&mut hl, tr("Show stage in viewport")).changed() {
            *show_stage = hl.then_some(d.sel);
        }
    });
    // Stage table with cumulative time.
    let mut t = 0.0;
    let mut new_sel = None;
    egui::Grid::new("p8_stage_list")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            ui.strong(tr("Stage"));
            ui.strong(tr("Duration (d)"));
            ui.strong(tr("Start (d)"));
            ui.strong(tr("Activates"));
            ui.end_row();
            for (i, s) in d.data.stages.iter().enumerate() {
                if ui.selectable_label(d.sel == i, trs(&s.name)).clicked() {
                    new_sel = Some(i);
                }
                ui.label(trs(fmt_num(s.duration)));
                ui.label(trs(fmt_num(t)));
                let act: Vec<String> = s
                    .elements_on
                    .iter()
                    .map(|a| a.group.clone())
                    .chain(s.boundaries_on.iter().cloned())
                    .chain(s.loads_on.iter().cloned())
                    .chain(s.tendons_on.iter().cloned())
                    .collect();
                ui.label(theme::small(act.join(", ")));
                ui.end_row();
                t += s.duration;
            }
        });
    if let Some(i) = new_sel {
        let _ = d.store_text();
        d.sel = i;
        d.load_selection();
        if show_stage.is_some() {
            *show_stage = Some(i);
        }
    }
    let sg: Vec<String> = d
        .data
        .structure_groups
        .iter()
        .map(|g| g.name.clone())
        .collect();
    let bg: Vec<String> = d
        .data
        .boundary_groups
        .iter()
        .map(|g| g.name.clone())
        .collect();
    let lg: Vec<String> = d.data.load_groups.iter().map(|g| g.name.clone()).collect();
    let tg: Vec<String> = d
        .data
        .tendons
        .profiles
        .iter()
        .map(|g| g.name.clone())
        .collect();
    let sel = d.sel;
    let Some(s) = d.data.stages.get_mut(sel) else {
        ui.label(theme::small(tr("No stage: Add one.")));
        return;
    };
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Name"));
        ui.text_edit_singleline(&mut s.name);
        ui.label(tr("Duration (d)"));
        ui.add(
            egui::DragValue::new(&mut s.duration)
                .range(0.0..=1.0e6)
                .speed(1.0),
        );
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Additional steps (days from stage start)"));
        ui.text_edit_singleline(&mut d.steps_text);
    });
    egui::Grid::new("p8_stage_act")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            ui.strong(tr("Group"));
            ui.strong(tr("Activate"));
            ui.strong(tr("Age (d)"));
            ui.strong(tr("Deactivate"));
            ui.end_row();
            for g in &sg {
                ui.label(trf!("Element: {g}", "单元：{g}"));
                let pos = s.elements_on.iter().position(|a| &a.group == g);
                let mut on = pos.is_some();
                if ui.checkbox(&mut on, "").changed() {
                    if on {
                        s.elements_on.push(GroupActivation {
                            group: g.clone(),
                            age: 7.0,
                        });
                    } else {
                        s.elements_on.retain(|a| &a.group != g);
                    }
                }
                if let Some(a) = s.elements_on.iter_mut().find(|a| &a.group == g) {
                    ui.add(
                        egui::DragValue::new(&mut a.age)
                            .range(0.01..=1.0e5)
                            .speed(0.5),
                    );
                } else {
                    ui.label("");
                }
                toggle(ui, &mut s.elements_off, g);
                ui.end_row();
            }
            for g in &bg {
                ui.label(trf!("Boundary: {g}", "边界：{g}"));
                toggle(ui, &mut s.boundaries_on, g);
                ui.label("");
                toggle(ui, &mut s.boundaries_off, g);
                ui.end_row();
            }
            for g in &lg {
                ui.label(trf!("Load: {g}", "荷载：{g}"));
                toggle(ui, &mut s.loads_on, g);
                ui.label("");
                toggle(ui, &mut s.loads_off, g);
                ui.end_row();
            }
            for g in &tg {
                ui.label(trf!("Tendon: {g}", "钢束：{g}"));
                toggle(ui, &mut s.tendons_on, g);
                ui.label(theme::small(tr("stressed at start")));
                ui.label("");
                ui.end_row();
            }
        });
    ui.label(theme::small(
        tr("Element ages are the concrete age at activation (creep / shrinkage / modulus). Loads, boundaries and tendons act at the stage start (Civil NX 'First')."),
    ));
    if let Some(r) = res {
        let lasts = r.stage_last_steps();
        if let Some(&step) = lasts.get(sel)
            && ui
                .button(trf!(
                    "Show results at the end of {}", "在 {} 结束时显示结果",
                    r.stage_names.get(sel).cloned().unwrap_or_default()
                ))
                .clicked()
        {
            *select = Some((ActiveResult::Stage, step as u32));
        }
    }
    let _ = model;
}

fn toggle(ui: &mut egui::Ui, v: &mut Vec<String>, g: &str) {
    let mut on = v.iter().any(|x| x == g);
    if ui.checkbox(&mut on, "").changed() {
        if on {
            v.push(g.to_string());
        } else {
            v.retain(|x| x != g);
        }
    }
}

fn td_material_ui(ui: &mut egui::Ui, d: &mut CsDraft, model: &EditModel) {
    let names: Vec<String> = d.data.td_materials.iter().map(|t| t.name.clone()).collect();
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add")).clicked() {
            let taken: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
            d.data.td_materials.push(TdMaterial {
                name: unique("TD", &taken),
                ..Default::default()
            });
            d.sel = d.data.td_materials.len() - 1;
        }
        if ui
            .add_enabled(!names.is_empty(), egui::Button::new(tr("Delete")))
            .clicked()
            && d.sel < d.data.td_materials.len()
        {
            d.data.td_materials.remove(d.sel);
            d.sel = d.sel.saturating_sub(1);
        }
    });
    if let Some(i) = name_list(ui, &names, d.sel) {
        d.sel = i;
    }
    let Some(t) = d.data.td_materials.get_mut(d.sel) else {
        return;
    };
    let def = TdMaterial::default();
    let prov = t.provenance();
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Name"));
        ui.text_edit_singleline(&mut t.name);
        egui::ComboBox::from_id_salt("p8_td_code")
            .selected_text(trs(t.code.label()))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut t.code, TdCode::Jtg3362, trs(TdCode::Jtg3362.label()));
                ui.selectable_value(&mut t.code, TdCode::CebFip1990, trs(TdCode::CebFip1990.label()));
            });
    });
    egui::Grid::new("p8_td_main")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            ui.strong(tr("Input"));
            ui.strong(tr("Value"));
            ui.strong(tr("Status"));
            ui.strong("");
            ui.end_row();
            if t.code == TdCode::Jtg3362 {
                code_row(
                    ui,
                    &prov,
                    "fcu_k",
                    "Grade fcu,k (MPa)",
                    &mut t.fcu_k,
                    def.fcu_k,
                );
            }
            code_row(ui, &prov, "fck", "fck (MPa)", &mut t.fck, def.fck);
            code_row(
                ui,
                &prov,
                "rh",
                "Relative humidity RH (%)",
                &mut t.rh,
                def.rh,
            );
            code_row(
                ui,
                &prov,
                "h_mm",
                if t.h_auto {
                    "Notional size h (mm) — elements without section"
                } else {
                    "Notional size h = 2A/u (mm)"
                },
                &mut t.h_mm,
                def.h_mm,
            );
            // P9: automatic h per element section.
            ui.label(tr("h = 2A/u from the element section"));
            ui.checkbox(&mut t.h_auto, tr("auto (manual h = override)"));
            ui.label("");
            ui.label("");
            ui.end_row();
            if t.h_auto {
                let np = viewport_poc::prestress_data::notional_size_provenance();
                code_row(
                    ui,
                    &np,
                    "inner_perimeter_factor",
                    "Inner (cell) perimeter share in u",
                    &mut t.inner_perimeter_factor,
                    1.0,
                );
            }
            code_row(
                ui,
                &prov,
                "ts",
                "Shrinkage starts ts (d)",
                &mut t.ts,
                def.ts,
            );
            if t.code == TdCode::Jtg3362 {
                code_row(
                    ui,
                    &prov,
                    "fly_ash",
                    "Fly ash (%)",
                    &mut t.fly_ash,
                    def.fly_ash,
                );
            }
        });
    if t.h_auto {
        let linked: Vec<u32> = d
            .data
            .td_links
            .iter()
            .filter(|(_, n)| *n == t.name)
            .map(|(m, _)| *m)
            .collect();
        let mut seen: Vec<(String, f64)> = Vec::new();
        for m in model.members().iter().filter(|m| m.material.is_some_and(|x| linked.contains(&x.0))) {
            let name = m
                .section_id
                .and_then(|s| model.section_prop(s))
                .map_or("(no section)".to_string(), |s| s.name.clone());
            let h = viewport_poc::psc_design::member_notional_size(model, m, t.inner_perimeter_factor).unwrap_or(t.h_mm);
            if !seen.iter().any(|(n, _)| *n == name) {
                seen.push((name, h));
            }
        }
        if !seen.is_empty() {
            ui.label(theme::small(trf!(
                "h per section (JTG 3362 Annex C: u = perimeter in contact with the atmosphere; variable sections: mean of the ends): {}", "各截面 h（JTG 3362 附录 C：u = 与大气接触的周长；变截面：取两端平均值）：{}",
                seen.iter().map(|(n, h)| format!("{n}: {h:.0} mm")).collect::<Vec<_>>().join(", ")
            )));
        }
    }
    if t.code == TdCode::Jtg3362 {
        ui.checkbox(
            &mut t.jtg_formula,
            tr("Formula (C.1.1 / C.2.1) instead of the staged Tables C.1.2 / C.2.2"),
        );
    } else {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Cement"));
            for (k, n) in ["SL", "N", "R", "RS"].iter().enumerate() {
                ui.radio_value(&mut t.cement, k as u8, trs(*n));
            }
        });
    }
    ui.checkbox(&mut t.modulus_development, tr("Comp. strength / modulus development E(t) = βcc(t)^0.5·E28 (CEB-FIP 1990 form; JTG gives none — partial)"));
    egui::CollapsingHeader::new(tr("Code coefficients (all editable)"))
        .id_salt("p8_td_coef")
        .show(ui, |ui| {
            egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                egui::Grid::new("p8_td_coef_g").num_columns(4).striped(true).show(ui, |ui| {
                    let dc = def.coeffs;
                    for (k, v) in t.coeffs.fields_mut() {
                        let dv = dc.field(k).unwrap_or(*v);
                        code_row(ui, &prov, k, k, v, dv);
                    }
                    if t.code == TdCode::Jtg3362 {
                        code_row(ui, &prov, "fcm_a", "fcm = a·fcu,k + b: a", &mut t.fcm_a, def.fcm_a);
                        code_row(ui, &prov, "fcm_b", "fcm = a·fcu,k + b: b", &mut t.fcm_b, def.fcm_b);
                        code_row(ui, &prov, "beta_sc", "βsc", &mut t.beta_sc, def.beta_sc);
                        code_row(ui, &prov, "rh_split", "RH bucket split (%)", &mut t.rh_split, def.rh_split);
                        code_row(ui, &prov, "rh_rep_low", "RH bucket low (%)", &mut t.rh_rep_low, def.rh_rep_low);
                        code_row(ui, &prov, "rh_rep_high", "RH bucket high (%)", &mut t.rh_rep_high, def.rh_rep_high);
                        code_row(ui, &prov, "hs_fcu_threshold", "≥C50 reduction from fcu,k", &mut t.hs_fcu_threshold, def.hs_fcu_threshold);
                        code_row(ui, &prov, "hs_ref_fck", "√(ref/fck): ref", &mut t.hs_ref_fck, def.hs_ref_fck);
                        code_row(ui, &prov, "hs_exponent", "√(ref/fck): exponent", &mut t.hs_exponent, def.hs_exponent);
                        for k in 0..2 {
                            code_row(ui, &prov, "eps_cs0_table", &trf!("Table C.1.2 εcs0 ×1e-3 [{}]", "表 C.1.2 εcs0 ×1e-3 [{}]", ["40–70 %", "70–99 %"][k]), &mut t.eps_cs0_table[k], def.eps_cs0_table[k]);
                        }
                    } else {
                        code_row(ui, &prov, "delta_f", "fcm = fck + Δf", &mut t.delta_f, def.delta_f);
                        for k in 0..4 {
                            code_row(ui, &prov, "s_cement", &format!("βcc s [{}]", ["SL", "N", "R", "RS"][k]), &mut t.s_cement[k], def.s_cement[k]);
                        }
                    }
                });
                ui.checkbox(&mut t.hs_correction, tr("Apply the ≥C50 reduction √(32.4/fck)"));
                if t.code == TdCode::Jtg3362 {
                    ui.label(tr("Table C.2.2 φ0 (rows t0 = 3, 7, 14, 28, 60, 90 d; columns h = 100, 200, 300, ≥600 mm for 40–70 % | 70–99 %):"));
                    egui::Grid::new("p8_phi0").num_columns(8).show(ui, |ui| {
                        for (r, row) in t.phi0_table.iter_mut().enumerate() {
                            for (c, v) in row.iter_mut().enumerate() {
                                let dv = def.phi0_table[r][c];
                                let resp = ui.add(egui::DragValue::new(v).speed(0.01).max_decimals(3));
                                if *v != dv {
                                    resp.on_hover_text(trf!("code {dv}", "规范值 {dv}"));
                                }
                            }
                            ui.end_row();
                        }
                    });
                    prov_label(ui, &prov, "phi0_table");
                }
            });
            if ui.button(tr("Reset all coefficients to the code")).clicked() {
                t.reset_coefficients();
            }
        });
    // Preview: φ(t, t0) and εcs(t) at t0 = 7 / 28 d.
    let ts: Vec<f64> = (0..=40).map(|k| 10f64.powf(k as f64 / 10.0)).collect();
    let mut series = Vec::new();
    for (t0, col) in [
        (7.0, egui::Color32::from_rgb(70, 140, 230)),
        (28.0, egui::Color32::from_rgb(230, 140, 40)),
    ] {
        series.push((
            format!("φ(t, {t0} d)"),
            col,
            ts.iter()
                .map(|dt| [(t0 + dt).log10(), t.creep(t0 + dt, t0)])
                .collect(),
        ));
    }
    ui.label(theme::small(tr("Creep coefficient vs log10(t) (days):")));
    xy_plot(ui, &series, "log10 t", &[], egui::vec2(520.0, 120.0));
    let e = t.shrinkage(10000.0);
    ui.label(format!(
        "φ(10000, 7) = {:.4}   φ(10000, 28) = {:.4}   εcs(10000) = {:.4e}   E(7)/E28 = {:.3}",
        t.creep(10000.0, 7.0),
        t.creep(10000.0, 28.0),
        e,
        t.modulus_ratio(7.0)
    ));
}

fn tendon_property_ui(ui: &mut egui::Ui, d: &mut CsDraft) {
    let names: Vec<String> = d
        .data
        .tendons
        .properties
        .iter()
        .map(|t| t.name.clone())
        .collect();
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add")).clicked() {
            let taken: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
            d.data.tendons.properties.push(TendonProperty {
                name: unique("TP", &taken),
                ..Default::default()
            });
            d.sel = d.data.tendons.properties.len() - 1;
        }
        if ui
            .add_enabled(!names.is_empty(), egui::Button::new(tr("Delete")))
            .clicked()
            && d.sel < d.data.tendons.properties.len()
        {
            d.data.tendons.properties.remove(d.sel);
            d.sel = d.sel.saturating_sub(1);
        }
    });
    if let Some(i) = name_list(ui, &names, d.sel) {
        d.sel = i;
    }
    let Some(t) = d.data.tendons.properties.get_mut(d.sel) else {
        return;
    };
    use structural_analysis::prestress::{
        AnchorSlipTable, CreepShrinkageLossParams, ElasticShorteningParams, RelaxationParams,
        StrandProperties,
    };
    let mut prov = StrandProperties::provenance();
    prov.extend(AnchorSlipTable::provenance());
    prov.extend(RelaxationParams::provenance());
    prov.extend(CreepShrinkageLossParams::provenance());
    prov.extend(ElasticShorteningParams::provenance());
    prov.extend(structural_analysis::prestress::DuctFrictionTable::provenance());
    let def = TendonProperty::default();
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Name"));
        ui.text_edit_singleline(&mut t.name);
        ui.label(tr("Type: internal, post-tension"));
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Duct"));
        let before = t.duct;
        egui::ComboBox::from_id_salt("p8_duct")
            .selected_text(trs(DUCT_TYPES[(t.duct as usize).min(6)]))
            .show_ui(ui, |ui| {
                for (k, n) in DUCT_TYPES.iter().enumerate() {
                    ui.selectable_value(&mut t.duct, k as u8, trs(*n));
                }
            });
        if t.duct != before {
            let f = t.table_friction();
            t.mu = f.mu;
            t.kappa = f.k;
        }
        ui.label(tr("Anchor"));
        let before = t.anchor;
        egui::ComboBox::from_id_salt("p8_anchor")
            .selected_text(trs(ANCHOR_TYPES[(t.anchor as usize).min(7)].1))
            .show_ui(ui, |ui| {
                for (k, (_, n)) in ANCHOR_TYPES.iter().enumerate() {
                    ui.selectable_value(&mut t.anchor, k as u8, trs(*n));
                }
            });
        if t.anchor != before {
            t.slip_start = t.table_slip();
            t.slip_end = t.table_slip();
        }
    });
    let ft = t.table_friction();
    let ts = t.table_slip();
    egui::Grid::new("p8_tp")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            ui.strong(tr("Item"));
            ui.strong(tr("Value"));
            ui.strong(tr("Status"));
            ui.strong("");
            ui.end_row();
            ui.label(tr("Strand area Ap (mm²)"));
            let mut a = t.area * 1e6;
            if num(ui, &mut a, 10.0) {
                t.area = a * 1e-6;
            }
            ui.label(theme::small(tr("input")));
            ui.label("");
            ui.end_row();
            ui.label(tr("Duct diameter (m)"));
            num(ui, &mut t.duct_d, 0.005);
            ui.label(theme::small(tr("display")));
            ui.label("");
            ui.end_row();
            code_row(ui, &prov, "fpk", "fpk (MPa)", &mut t.fpk, def.fpk);
            code_row(ui, &prov, "ep", "Ep (MPa)", &mut t.ep, def.ep);
            code_row(
                ui,
                &prov,
                "con_ratio_internal",
                "σcon / fpk",
                &mut t.con_ratio,
                def.con_ratio,
            );
            code_row(
                ui,
                &prov,
                "rows",
                "Friction μ (Table 6.2.2 for the duct)",
                &mut t.mu,
                ft.mu,
            );
            code_row(ui, &prov, "rows", "Wobble κ (1/m)", &mut t.kappa, ft.k);
            let key = [
                "steel_cone",
                "wedge_with_pressure",
                "wedge_without_pressure",
                "button_head",
                "added_pad",
                "nut_gap",
                "cement_joint",
                "epoxy_joint",
            ][(t.anchor as usize).min(7)];
            code_row(
                ui,
                &prov,
                key,
                "Anchorage slip ΣΔl, start (mm)",
                &mut t.slip_start,
                ts,
            );
            code_row(
                ui,
                &prov,
                key,
                "Anchorage slip ΣΔl, end (mm)",
                &mut t.slip_end,
                ts,
            );
            let dr = def.relax;
            code_row(
                ui,
                &prov,
                "psi_one_time",
                "Relaxation ψ (one-time)",
                &mut t.relax.psi_one_time,
                dr.psi_one_time,
            );
            code_row(
                ui,
                &prov,
                "psi_overstress",
                "Relaxation ψ (overstress)",
                &mut t.relax.psi_overstress,
                dr.psi_overstress,
            );
            code_row(
                ui,
                &prov,
                "zeta_normal",
                "Relaxation ζ (normal)",
                &mut t.relax.zeta_normal,
                dr.zeta_normal,
            );
            code_row(
                ui,
                &prov,
                "zeta_low",
                "Relaxation ζ (low)",
                &mut t.relax.zeta_low,
                dr.zeta_low,
            );
            code_row(
                ui,
                &prov,
                "a",
                "σl5 = ψζ(a·σpe/fpk − b)σpe: a",
                &mut t.relax.a,
                dr.a,
            );
            code_row(ui, &prov, "b", "σl5: b", &mut t.relax.b, dr.b);
            for (k, dd) in [2, 10, 20, 30, 40].iter().enumerate() {
                code_row(
                    ui,
                    &prov,
                    "time_ratio",
                    &trf!("σl5 development at {dd} d (Table C.3.1)", "{dd} d 时 σl5 发展系数（表 C.3.1）"),
                    &mut t.relax_time_ratio[k],
                    def.relax_time_ratio[k],
                );
            }
            let dl = def.loss6;
            code_row(
                ui,
                &prov,
                "factor",
                "σl6 factor 0.9",
                &mut t.loss6.factor,
                dl.factor,
            );
            code_row(
                ui,
                &prov,
                "rho_factor",
                "σl6 denominator 1 + n·ρ·ρps: n",
                &mut t.loss6.rho_factor,
                dl.rho_factor,
            );
            code_row(
                ui,
                &prov,
                "sigma_pc_limit_ratio",
                "σpc ≤ r·f'cu: r",
                &mut t.loss6.sigma_pc_limit_ratio,
                dl.sigma_pc_limit_ratio,
            );
            code_row(
                ui,
                &prov,
                "h_divisor",
                "σl4 = (m−1)/d·αEp·Δσpc: d (App. H)",
                &mut t.es_divisor,
                def.es_divisor,
            );
        });
    ui.checkbox(
        &mut t.sigma_pc_permanent,
        tr("σl6: σpc includes the permanent loads (stage load-group cases on the final structure; default prestress only)"),
    )
    .on_hover_text(tr("JTG 3362 §6.2.7: \"the influence of member self-weight may be considered based on the fabrication conditions\""));
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut t.low_relaxation, tr("Low relaxation strand"));
        ui.checkbox(&mut t.overstress, tr("Overstress jacking"));
        ui.label(tr("Batches m"));
        ui.add(egui::DragValue::new(&mut t.batches).range(1..=50));
    });
    ui.label(theme::small(trf!(
        "σcon = {:.1} MPa (limit 0.75·fpk = {:.1}, +0.05·fpk with overstress, §6.1.4)", "σcon = {:.1} MPa（限值 0.75·fpk = {:.1}，超张拉时 +0.05·fpk，§6.1.4）",
        t.sigma_con(),
        0.75 * t.fpk
    )));
}

fn tendon_profile_ui(
    ui: &mut egui::Ui,
    d: &mut CsDraft,
    model: &EditModel,
    sel_members: &[u32],
    res: Option<&viewport_poc::stage::StageResults>,
    show_tendons: &mut bool,
) {
    let names: Vec<String> = d
        .data
        .tendons
        .profiles
        .iter()
        .map(|t| t.name.clone())
        .collect();
    let props: Vec<String> = d
        .data
        .tendons
        .properties
        .iter()
        .map(|t| t.name.clone())
        .collect();
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add")).clicked() {
            let _ = d.store_text();
            let taken: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
            let members = sel_members.to_vec();
            let mut t = TendonProfileDef {
                name: unique("T", &taken),
                property: props.first().cloned().unwrap_or_default(),
                members,
                ..Default::default()
            };
            let tmp = t.clone();
            if let Ok(g) = chain_geometry(model, &tmp) {
                let l: f64 = g.iter().map(|x| x.2).sum();
                t.points = vec![[0.0, 0.0], [l / 2.0, -0.5], [l, 0.0]];
            }
            d.data.tendons.profiles.push(t);
            d.sel = d.data.tendons.profiles.len() - 1;
            d.load_selection();
        }
        if ui
            .add_enabled(!names.is_empty(), egui::Button::new(tr("Delete")))
            .clicked()
            && d.sel < d.data.tendons.profiles.len()
        {
            d.data.tendons.profiles.remove(d.sel);
            d.sel = d.sel.saturating_sub(1);
            d.load_selection();
        }
        ui.checkbox(show_tendons, tr("Show tendons in viewport"));
    });
    if let Some(i) = name_list(ui, &names, d.sel) {
        let _ = d.store_text();
        d.sel = i;
        d.load_selection();
    }
    let sel = d.sel;
    let Some(t) = d.data.tendons.profiles.get_mut(sel) else {
        if props.is_empty() {
            ui.label(theme::small(tr("Define a Tendon Property first.")));
        }
        return;
    };
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Name"));
        ui.text_edit_singleline(&mut t.name);
        ui.label(tr("Property"));
        egui::ComboBox::from_id_salt("p8_tprop")
            .selected_text(trs(t.property.clone()))
            .show_ui(ui, |ui| {
                for p in &props {
                    ui.selectable_value(&mut t.property, p.clone(), trs(p));
                }
            });
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Eccentricity axis"));
        ui.radio_value(&mut t.axis, 1, tr("local y"));
        ui.radio_value(&mut t.axis, 2, tr("local z"));
        ui.label(tr("Curve"));
        ui.radio_value(
            &mut t.curve,
            ProfileCurve::Parabolic,
            tr("Parabolic (point triples)"),
        );
        ui.radio_value(&mut t.curve, ProfileCurve::Straight, tr("Straight"));
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Jacking"));
        ui.radio_value(&mut t.jacking, 0, tr("Begin"));
        ui.radio_value(&mut t.jacking, 1, tr("End"));
        ui.radio_value(&mut t.jacking, 2, tr("Both"));
    });
    ui.label(tr("Assigned elements (ordered chain)"));
    ui.horizontal_wrapped(|ui| {
        ui.text_edit_singleline(&mut d.ids_text);
        if ui
            .add_enabled(
                !sel_members.is_empty(),
                egui::Button::new(trf!("Use selection ({})", "使用选择集（{}）", sel_members.len())),
            )
            .clicked()
        {
            d.ids_text = ids_to_text(sel_members);
        }
    });
    ui.label(tr("Profile points: x along the chain (m), eccentricity e (m) per line"));
    ui.add(egui::TextEdit::multiline(&mut d.points_text).desired_rows(4));
    // Live preview of the profile.
    let mut preview = t.clone();
    if let (Ok(ids), Ok(pts)) = (
        parse_ids(&d.ids_text),
        super::p6::parse_points(&d.points_text),
    ) {
        preview.members = ids;
        preview.points = pts;
    }
    match preview.crate_profile() {
        Ok(p) => {
            let n = 80;
            let (x0, x1) = (p.x_start(), p.x_end());
            let curve: Vec<[f64; 2]> = (0..=n)
                .map(|k| {
                    let x = x0 + (x1 - x0) * k as f64 / n as f64;
                    [x, p.eval(x).y]
                })
                .collect();
            let mut series = vec![(
                "e(x) (m)".to_string(),
                egui::Color32::from_rgb(220, 60, 160),
                curve,
            )];
            if let Some(r) = res {
                let rows: Vec<[f64; 2]> = r
                    .tendon_losses
                    .iter()
                    .filter(|q| q.tendon == t.name)
                    .map(|q| [q.x, q.final_stress / 1e9])
                    .collect();
                if !rows.is_empty() {
                    series.push((
                        "σ final (GPa)".into(),
                        egui::Color32::from_rgb(60, 160, 90),
                        rows,
                    ));
                }
            }
            xy_plot(ui, &series, "x (m)", &[], egui::vec2(520.0, 120.0));
        }
        Err(e) => {
            ui.colored_label(ui.visuals().warn_fg_color, e);
        }
    }
    // Loss table (after the analysis).
    if let Some(r) = res {
        let rows: Vec<_> = r
            .tendon_losses
            .iter()
            .filter(|q| q.tendon == t.name)
            .collect();
        if !rows.is_empty() {
            ui.label(theme::small(
                tr("Tendon loss table (MPa) — see also Tables → Tendon Loss:"),
            ));
            egui::ScrollArea::vertical()
                .id_salt("p8_loss")
                .max_height(140.0)
                .show(ui, |ui| {
                    egui::Grid::new("p8_loss_g")
                        .num_columns(9)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "x (m)",
                                "σ fric.",
                                "σ anch.",
                                "σ el.sh.",
                                "σ final",
                                "σl1",
                                "σl2",
                                "σl4",
                                "σl5+σl6",
                            ] {
                                ui.strong(trs(h));
                            }
                            ui.end_row();
                            for q in rows.iter().step_by(2) {
                                ui.label(trs(fmt_num(q.x)));
                                for v in [
                                    q.after_friction,
                                    q.after_anchorage,
                                    q.after_es,
                                    q.final_stress,
                                    q.losses[0],
                                    q.losses[1],
                                    q.losses[2],
                                    q.losses[3] + q.losses[4],
                                ] {
                                    ui.label(format!("{:.1}", v / 1e6));
                                }
                                ui.end_row();
                            }
                        });
                });
        }
    } else {
        ui.label(theme::small(tr("Run the analysis for the loss table (σl1 friction, σl2 anchorage set, σl4 elastic shortening, σl5 relaxation, σl6 creep/shrinkage).")));
    }
}

fn step_value(
    r: &structural_analysis::stage::StageResponse,
    rc: &structural_analysis::moving::ResponseComponent,
) -> f64 {
    use structural_analysis::moving::ResponseComponent as R;
    match *rc {
        R::Reaction { node, dof } => r.r.get(node * 6 + dof).copied().unwrap_or(0.0),
        R::Displacement { node, dof } => r.u.get(node * 6 + dof).copied().unwrap_or(0.0),
        R::MemberForce { member, index } => r.f.get(member).map_or(0.0, |f| f[index]),
    }
}

fn history_ui(
    ui: &mut egui::Ui,
    d: &mut CsDraft,
    model: &EditModel,
    res: Option<&viewport_poc::stage::StageResults>,
    select: &mut Option<(ActiveResult, u32)>,
) {
    comp_editor(ui, "p8_hist", &mut d.comp);
    let Some(r) = res else {
        ui.label(theme::small(
            tr("No construction-stage result: define stages and run the analysis."),
        ));
        return;
    };
    let Some(rc) = d.comp.resolve(model) else {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            "The node / element does not exist",
        );
        return;
    };
    let steps = &r.result.steps;
    let pts: Vec<[f64; 2]> = steps
        .iter()
        .enumerate()
        .map(|(i, s)| [i as f64, step_value(&s.total, &rc)])
        .collect();
    let lasts = r.stage_last_steps();
    let vlines: Vec<f64> = lasts.iter().map(|&i| i as f64 + 0.5).collect();
    xy_plot(
        ui,
        &[(d.comp.label(), egui::Color32::from_rgb(70, 140, 230), pts)],
        "stage / step",
        &vlines,
        egui::vec2(540.0, 200.0),
    );
    ui.horizontal_wrapped(|ui| {
        for (k, &i) in lasts.iter().enumerate() {
            let v = step_value(&steps[i].total, &rc);
            if ui
                .button(format!(
                    "{}: {}",
                    r.stage_names.get(k).cloned().unwrap_or_default(),
                    fmt_num(v)
                ))
                .on_hover_text(trf!("t = {:.1} d — click to display", "t = {:.1} d — 点击显示", steps[i].time))
                .clicked()
            {
                *select = Some((ActiveResult::Stage, i as u32));
            }
        }
    });
    ui.label(theme::small(tr("x axis: analysis steps (each stage: first step, then its time steps); dashed lines = stage ends. Values are cumulative (SI units).")));
}

// ── Viewport overlay ─────────────────────────────────────────────────────

pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let cs = model.construction();
    let proj = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    let font = egui::FontId::proportional(11.0);
    // Active elements of the shown stage (or of the displayed stage step).
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    let res = app
        .project
        .analysis
        .as_ref()
        .filter(|_| current)
        .and_then(|a| a.stages.as_ref());
    let shown = if app.project.active_result_kind() == ActiveResult::Stage {
        res.and_then(|r| {
            r.result
                .steps
                .get(app.project.active_result_id().0 as usize)
        })
        .map(|s| s.stage)
    } else {
        app.p8.show_stage
    };
    if let Some(si) = shown.filter(|s| *s < cs.stages.len()) {
        let active = stage_active_members(cs, model, si);
        let on = egui::Stroke::new(
            4.0_f32,
            egui::Color32::from_rgba_unmultiplied(40, 200, 120, 170),
        );
        let new_col = egui::Stroke::new(
            5.0_f32,
            egui::Color32::from_rgba_unmultiplied(250, 200, 40, 220),
        );
        let prev = if si > 0 {
            stage_active_members(cs, model, si - 1)
        } else {
            vec![false; active.len()]
        };
        for (i, m) in model.members().iter().enumerate() {
            if !active[i] {
                continue;
            }
            let (Some(a), Some(b)) = (model.node(m.node_i), model.node(m.node_j)) else {
                continue;
            };
            if let (Some(pa), Some(pb)) = (proj([a.x, a.y, a.z]), proj([b.x, b.y, b.z])) {
                painter.line_segment([pa, pb], if prev[i] { on } else { new_col });
            }
        }
        painter.text(
            rect.left_top() + egui::vec2(12.0, 12.0),
            egui::Align2::LEFT_TOP,
            trf!(
                "Stage {} (green: active, yellow: activated in this stage)", "施工阶段 {}（绿：已激活，黄：本阶段新激活）",
                cs.stages[si].name
            ),
            font.clone(),
            egui::Color32::from_rgb(40, 200, 120),
        );
    }
    // Nothing to draw → return before any per-frame model work (this used
    // to build a full frame model every frame: ~120 ms on a 5000-node mesh).
    if !app.p8.show_tendons || cs.tendons.profiles.is_empty() {
        return;
    }
    let col = egui::Color32::from_rgb(220, 60, 160);
    let scale = app.p8.tendon_scale;
    // Local member axes come from the cached viewport scene (same
    // convention as the solver's frame model) instead of rebuilding a frame
    // model each frame.
    let Some(scene) = app.scene.as_ref() else {
        return;
    };
    for t in &cs.tendons.profiles {
        let (Ok(geo), Ok(p)) = (chain_geometry(model, t), t.crate_profile()) else {
            continue;
        };
        let mut pts = Vec::new();
        for &(mi, xs, l) in &geo {
            let m = &model.members()[mi];
            let (Some(a), Some(b)) = (model.node(m.node_i), model.node(m.node_j)) else {
                continue;
            };
            let Some((_, y, z)) = scene.member_index(m.id).and_then(|si| scene.member_local_axes(si))
            else {
                continue;
            };
            let ax = if t.axis == 1 { y } else { z };
            for k in 0..=4 {
                let s = k as f64 / 4.0;
                let x = xs + l * s;
                if x < p.x_start() - 1e-9 || x > p.x_end() + 1e-9 {
                    continue;
                }
                let e = p.eval(x).y * scale;
                let q = [
                    a.x + (b.x - a.x) * s + ax[0] * e,
                    a.y + (b.y - a.y) * s + ax[1] * e,
                    a.z + (b.z - a.z) * s + ax[2] * e,
                ];
                if let Some(sp) = proj(q) {
                    pts.push(sp);
                }
            }
        }
        if pts.len() >= 2 {
            painter.add(egui::Shape::line(
                pts.clone(),
                egui::Stroke::new(2.0_f32, col),
            ));
            crate::ui::labels::text(
                painter,
                pts[pts.len() / 2] + egui::vec2(0.0, 6.0),
                egui::Align2::CENTER_TOP,
                t.name.as_str(),
                font.clone(),
                col,
                crate::ui::labels::PRIO_NAME,
            );
        }
    }
}

/// Members active at the end of stage `si` (model order).
pub(crate) fn stage_active_members(
    cs: &ConstructionData,
    model: &EditModel,
    si: usize,
) -> Vec<bool> {
    let idx = |id: u32| model.member_index(MemberId(id));
    let grouped: std::collections::HashSet<u32> = cs
        .structure_groups
        .iter()
        .flat_map(|g| g.ids.iter().copied())
        .collect();
    let mut on: Vec<bool> = model
        .members()
        .iter()
        .map(|m| !grouped.contains(&m.id.0))
        .collect();
    for s in cs.stages.iter().take(si + 1) {
        for g in &s.elements_off {
            for id in cs
                .structure_groups
                .iter()
                .filter(|x| &x.name == g)
                .flat_map(|x| x.ids.iter())
            {
                if let Some(i) = idx(*id) {
                    on[i] = false;
                }
            }
        }
        for a in &s.elements_on {
            for id in cs
                .structure_groups
                .iter()
                .filter(|x| x.name == a.group)
                .flat_map(|x| x.ids.iter())
            {
                if let Some(i) = idx(*id) {
                    on[i] = true;
                }
            }
        }
    }
    on
}

// ── Tables ───────────────────────────────────────────────────────────────

pub(crate) fn model_rows(
    model: &EditModel,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let cs = model.construction();
    let s = |t: &str| t.to_string();
    match kind {
        T::CsGroup => {
            let mut rows = Vec::new();
            for g in &cs.structure_groups {
                rows.push(vec![s("Structure"), g.name.clone(), ids_to_text(&g.ids)]);
            }
            for g in &cs.boundary_groups {
                rows.push(vec![s("Boundary"), g.name.clone(), ids_to_text(&g.ids)]);
            }
            for g in &cs.load_groups {
                let names: Vec<String> = g
                    .cases
                    .iter()
                    .filter_map(|c| model.load_case(LoadCaseId(*c)).map(|x| x.name.clone()))
                    .collect();
                rows.push(vec![s("Load"), g.name.clone(), names.join(", ")]);
            }
            (
                vec![s("Type"), s("Group"), s("Elements / nodes / load cases")],
                rows,
            )
        }
        T::CsStage => {
            let mut t = 0.0;
            let rows = cs
                .stages
                .iter()
                .map(|st| {
                    let r = vec![
                        st.name.clone(),
                        fmt_num(st.duration),
                        fmt_num(t),
                        st.elements_on
                            .iter()
                            .map(|a| format!("{} ({} d)", a.group, fmt_num(a.age)))
                            .collect::<Vec<_>>()
                            .join(", "),
                        st.elements_off.join(", "),
                        st.boundaries_on.join(", "),
                        st.boundaries_off.join(", "),
                        st.loads_on.join(", "),
                        st.loads_off.join(", "),
                        st.tendons_on.join(", "),
                        steps_to_text(&st.extra_steps),
                    ];
                    t += st.duration;
                    r
                })
                .collect();
            (
                [
                    "Stage",
                    "Duration (d)",
                    "Start (d)",
                    "Elem. on (age)",
                    "Elem. off",
                    "Bndr. on",
                    "Bndr. off",
                    "Load on",
                    "Load off",
                    "Tendons",
                    "Add. steps",
                ]
                .iter()
                .map(|x| s(x))
                .collect(),
                rows,
            )
        }
        T::TimeDependent => {
            let rows = cs
                .td_materials
                .iter()
                .map(|t| {
                    let links: Vec<String> = cs
                        .td_links
                        .iter()
                        .filter(|(_, n)| n == &t.name)
                        .map(|(id, _)| id.to_string())
                        .collect();
                    vec![
                        t.name.clone(),
                        s(t.code.label()),
                        fmt_num(if t.code == TdCode::Jtg3362 {
                            t.fcu_k
                        } else {
                            t.fck
                        }),
                        fmt_num(t.rh),
                        fmt_num(t.h_mm),
                        fmt_num(t.ts),
                        format!("{:.4}", t.creep(10000.0, 28.0)),
                        format!("{:.4e}", t.shrinkage(10000.0)),
                        links.join(", "),
                    ]
                })
                .collect();
            (
                [
                    "Name",
                    "Code",
                    "Grade / fck",
                    "RH (%)",
                    "h (mm)",
                    "ts (d)",
                    "φ(10000,28)",
                    "εcs(10000)",
                    "Materials",
                ]
                .iter()
                .map(|x| s(x))
                .collect(),
                rows,
            )
        }
        T::TendonProperty => {
            let rows = cs
                .tendons
                .properties
                .iter()
                .map(|t| {
                    vec![
                        t.name.clone(),
                        fmt_num(t.area * 1e6),
                        s(DUCT_TYPES[(t.duct as usize).min(6)]),
                        fmt_num(t.fpk),
                        fmt_num(t.sigma_con()),
                        fmt_num(t.mu),
                        fmt_num(t.kappa),
                        format!("{} / {}", fmt_num(t.slip_start), fmt_num(t.slip_end)),
                        s(if t.low_relaxation { "low" } else { "normal" }),
                    ]
                })
                .collect();
            (
                [
                    "Name",
                    "Ap (mm²)",
                    "Duct",
                    "fpk (MPa)",
                    "σcon (MPa)",
                    "μ",
                    "κ (1/m)",
                    "Slip (mm)",
                    "Relaxation",
                ]
                .iter()
                .map(|x| s(x))
                .collect(),
                rows,
            )
        }
        T::TendonProfile => {
            let rows = cs
                .tendons
                .profiles
                .iter()
                .map(|t| {
                    vec![
                        t.name.clone(),
                        t.property.clone(),
                        ids_to_text(&t.members),
                        s(if t.axis == 1 { "y" } else { "z" }),
                        s(match t.curve {
                            ProfileCurve::Parabolic => "parabolic",
                            ProfileCurve::Straight => "straight",
                        }),
                        s(["begin", "end", "both"][(t.jacking as usize).min(2)]),
                        t.points
                            .iter()
                            .map(|p| format!("({}, {})", fmt_num(p[0]), fmt_num(p[1])))
                            .collect::<Vec<_>>()
                            .join(" "),
                    ]
                })
                .collect();
            (
                [
                    "Tendon",
                    "Property",
                    "Elements",
                    "Axis",
                    "Curve",
                    "Jacking",
                    "Points (x, e)",
                ]
                .iter()
                .map(|x| s(x))
                .collect(),
                rows,
            )
        }
        _ => (Vec::new(), Vec::new()),
    }
}

pub(crate) fn result_rows(
    app: &ViewportApp,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let s = |t: &str| t.to_string();
    let Some(st) = app
        .project
        .analysis
        .as_ref()
        .and_then(|a| a.stages.as_ref())
    else {
        return (
            vec![s(
                "(no construction-stage result — define stages and run the analysis)",
            )],
            Vec::new(),
        );
    };
    match kind {
        T::TendonLoss => {
            let rows = st
                .tendon_losses
                .iter()
                .map(|q| {
                    let mut r = vec![q.tendon.clone(), fmt_num(q.x)];
                    for v in [
                        q.after_friction,
                        q.after_anchorage,
                        q.after_es,
                        q.final_stress,
                    ] {
                        r.push(format!("{:.2}", v / 1e6));
                    }
                    for v in q.losses {
                        r.push(format!("{:.2}", v / 1e6));
                    }
                    r
                })
                .collect();
            (
                [
                    "Tendon",
                    "x (m)",
                    "σ friction (MPa)",
                    "σ anchorage (MPa)",
                    "σ el. short. (MPa)",
                    "σ final (MPa)",
                    "σl1",
                    "σl2",
                    "σl4",
                    "σl5",
                    "σl6",
                ]
                .iter()
                .map(|x| s(x))
                .collect(),
                rows,
            )
        }
        T::CsHistory => {
            let rows = st
                .result
                .steps
                .iter()
                .enumerate()
                .map(|(i, step)| {
                    let maxd = step
                        .total
                        .u
                        .chunks(6)
                        .map(|c| c[0].hypot(c[1]).hypot(c[2]))
                        .fold(0.0, f64::max);
                    let maxm = step
                        .total
                        .f
                        .iter()
                        .map(|f| f[4].abs().max(f[5].abs()).max(f[10].abs()).max(f[11].abs()))
                        .fold(0.0, f64::max);
                    vec![
                        i.to_string(),
                        st.stage_names.get(step.stage).cloned().unwrap_or_default(),
                        step.step.to_string(),
                        fmt_num(step.time),
                        format!("{:.4e}", maxd),
                        format!("{:.4e}", maxm),
                    ]
                })
                .collect();
            (
                [
                    "#",
                    "Stage",
                    "Step",
                    "Time (d)",
                    "max |D| (m)",
                    "max |M| (N·m)",
                ]
                .iter()
                .map(|x| s(x))
                .collect(),
                rows,
            )
        }
        _ => (Vec::new(), Vec::new()),
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_P8_DEMO") else {
        return;
    };
    app.project.load_model(
        "P8 demo bridge".into(),
        viewport_poc::stage::p8_demo_bridge(),
    );
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.p8.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.45);
    let tab = |app: &mut ViewportApp, m: crate::ui::module::WorkModule| {
        app.module = m;
        if let Some(t) = crate::ui::nx::registry::tab_for_module(m) {
            app.nx_tab = t;
        }
    };
    match scenario.as_str() {
        "stages" => {
            tab(app, crate::ui::module::WorkModule::Load);
            app.table_kind = TableKind::CsStage;
            app.open_stage_tool(StageTool::Stages);
            if let Some(d) = app.p8.draft.as_mut() {
                d.sel = 1;
                d.load_selection();
            }
            app.p8.show_stage = Some(1);
        }
        "groups" => {
            tab(app, crate::ui::module::WorkModule::Load);
            app.table_kind = TableKind::CsGroup;
            app.open_stage_tool(StageTool::StructureGroup);
            app.p8.show_stage = Some(0);
        }
        "material" => {
            tab(app, crate::ui::module::WorkModule::Load);
            app.table_kind = TableKind::TimeDependent;
            app.open_stage_tool(StageTool::TdMaterial);
        }
        "tendon" | "loss" => {
            app.run_solve();
            tab(app, crate::ui::module::WorkModule::Load);
            app.table_kind = TableKind::TendonLoss;
            app.open_stage_tool(if scenario == "tendon" {
                StageTool::TendonProfile
            } else {
                StageTool::TendonProperty
            });
            if let Some(d) = app.p8.draft.as_mut() {
                d.sel = 1.min(d.data.tendons.profiles.len().saturating_sub(1));
                if scenario == "loss" {
                    d.sel = 0;
                }
                d.load_selection();
            }
        }
        "results" | "history" => {
            app.run_solve();
            tab(app, crate::ui::module::WorkModule::Results);
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.camera.zoom(0.45);
            let step = app
                .project
                .analysis
                .as_ref()
                .and_then(|a| a.stages.as_ref())
                .and_then(|s| s.stage_last_steps().get(1).copied())
                .unwrap_or(0);
            if scenario == "results" {
                app.project
                    .set_active_dynamic(ActiveResult::Stage, step as u32);
                app.table_kind = TableKind::ResultBeamForce;
                app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
            } else {
                app.project.set_active_dynamic(ActiveResult::CsCase, 5);
                app.table_kind = TableKind::CsHistory;
                app.open_stage_tool(StageTool::History);
                if let Some(d) = app.p8.draft.as_mut() {
                    // Displacement Dy at the middle of the 40 m span.
                    if let Some(m) = app.project.model.as_ref() {
                        let n = m
                            .nodes()
                            .iter()
                            .find(|n| (n.x - 50.0).abs() < 1e-6)
                            .map_or(1, |n| n.id.0);
                        d.comp = CompSel {
                            kind: 1,
                            id: n,
                            dof: 1,
                            end_j: false,
                        };
                    }
                }
            }
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_and_parsing() {
        for t in StageTool::ALL {
            assert!(!t.label().is_empty());
        }
        assert_eq!(parse_steps("1, 2.5 10").unwrap(), vec![1.0, 2.5, 10.0]);
        assert!(parse_steps("x").is_err());
        let m = viewport_poc::stage::p8_demo_bridge();
        let cs = m.construction();
        let a0 = stage_active_members(cs, &m, 0);
        assert_eq!(a0.iter().filter(|x| **x).count(), 6);
        assert!(stage_active_members(cs, &m, 3).iter().all(|x| *x));
        for k in [
            super::super::panes::TableKind::CsGroup,
            super::super::panes::TableKind::CsStage,
            super::super::panes::TableKind::TimeDependent,
            super::super::panes::TableKind::TendonProperty,
            super::super::panes::TableKind::TendonProfile,
        ] {
            let (h, rows) = model_rows(&m, k);
            assert!(!h.is_empty() && !rows.is_empty(), "{k:?}");
            assert!(rows.iter().all(|r| r.len() == h.len()), "{k:?}");
        }
    }
}
