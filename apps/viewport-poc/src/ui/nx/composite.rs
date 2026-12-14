//! Civil NX *Design › Composite Design* — steel–concrete composite
//! bridge girder design (composite round), JTG/T D64-01 / GB 50917
//! style: parameters (editable coefficients, all partial), composite
//! section definitions, member assignments, stage-role combinations
//! and Composite Code Check with ratio colour map and result table.
//!
//! Input lives in `LoadsData::composite`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the
//! project).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::composite::CompositeCoefficients;
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::composite_design::{
    CompositeAssign, CompositeData, CompositeResults, CompositeSectionDef,
};
use viewport_poc::edit_model::EditModel;

use super::super::theme;
use super::p2::fmt_num;
use super::steel_intl::{coeff_grid, reset, role_list};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompositeTool {
    Parameters,
    Sections,
    Members,
    Combinations,
    Perform,
}

impl CompositeTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [CompositeTool; 5] = [
        CompositeTool::Parameters,
        CompositeTool::Sections,
        CompositeTool::Members,
        CompositeTool::Combinations,
        CompositeTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            CompositeTool::Parameters => "Composite Design Parameters",
            CompositeTool::Sections => "Composite Sections",
            CompositeTool::Members => "Composite Member Assignment",
            CompositeTool::Combinations => "Composite Stage Combinations",
            CompositeTool::Perform => "Composite Code Check",
        }
    }
}

#[derive(Debug, Clone)]
pub struct CompositeDraft {
    pub tool: CompositeTool,
    pub data: CompositeData,
    pub section: usize,
    pub member: u32,
    pub assign: CompositeAssign,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct CompositeState {
    pub draft: Option<CompositeDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, CompositeResults)>,
    pub show_map: bool,
    pub report: Option<String>,
}

/// English grid labels (provenance labels are Chinese; shown on hover).
fn en_label(key: &str) -> &str {
    match key {
        "eff_width_span_divisor" => "Effective width span divisor L/6",
        "eff_width_deck_thickness_mult" => "Effective width deck-thickness multiple 12 tc",
        "creep_phi" => "Creep coefficient phi",
        "aging_chi" => "Ageing coefficient chi",
        "shrinkage_strain" => "Shrinkage strain eps-sh",
        "thermal_alpha" => "Thermal expansion coefficient alpha (1/C)",
        "stress_block_factor" => "Concrete stress-block factor",
        "partial_connection_exponent" => "Partial-connection interpolation exponent",
        "web_shear_coeff" => "Web shear coefficient",
        "ltb_mcr_coeff" => "LTB moment-gradient factor C1",
        "ltb_alpha" => "LTB reduction-curve imperfection alpha-LT",
        "poisson_ratio" => "Steel Poisson ratio nu",
        "stud_concrete_coeff" => "Stud concrete-mode coefficient 0.43",
        "stud_steel_coeff" => "Stud steel-mode coefficient 0.7",
        "stud_resistance_factor" => "Stud resistance factor",
        "stud_max_spacing_deck_mult" => "Stud max spacing deck-thickness multiple 6 tc",
        "stud_max_spacing_abs" => "Stud max spacing cap (mm)",
        "deck_shear_concrete_coeff" => "Deck longitudinal shear concrete coefficient",
        "deck_shear_reinf_coeff" => "Deck longitudinal shear reinforcement coefficient",
        "fatigue_detail_category" => "Fatigue detail category (MPa)",
        "fatigue_ref_cycles" => "Fatigue reference cycles NC",
        "fatigue_slope_exponent" => "Fatigue S-N slope exponent m",
        "fatigue_gamma" => "Fatigue resistance factor gamma-Mf",
        k => k,
    }
}

impl ViewportApp {
    pub(crate) fn open_composite_tool(&mut self, tool: CompositeTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().composite.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let assign = data.assign_for(member).cloned().unwrap_or(CompositeAssign {
            member,
            ..Default::default()
        });
        self.composite.draft = Some(CompositeDraft {
            tool,
            data,
            section: 0,
            member,
            assign,
            error: None,
        });
    }

    pub(crate) fn perform_composite_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::composite_design::run(model, an)?;
        let n = r.n_ng();
        self.composite.results = Some((model.revision(), r));
        Ok(n)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&CompositeResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.composite
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.composite.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export, mut open_table) =
        (false, false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.composite.show_map;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_composite", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.composite.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != CompositeTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_composite", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                CompositeTool::Parameters => parameters_ui(ui, &mut d),
                CompositeTool::Sections => sections_ui(ui, &mut d),
                CompositeTool::Members => members_ui(ui, &mut d, model, &sel_members),
                CompositeTool::Combinations => combinations_ui(ui, &mut d, model),
                CompositeTool::Perform => perform_ui(
                    ui,
                    res.as_ref(),
                    &mut perform,
                    &mut export,
                    &mut open_table,
                    &mut show_map,
                ),
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );
    app.composite.show_map = show_map;
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.composite = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::CompositeDesign);
    }
    if open_table {
        app.open_table(super::panes::TableKind::CompositeResult);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().composite);
        let path = std::env::temp_dir().join("composite_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.composite.report = Some(path.display().to_string());
                app.messages.push(AppMessage::info(trf!(
                    "Report written to {}",
                    "报告已写入 {}",
                    path.display()
                )));
            }
            Err(e) => d.error = Some(trf!("report: {e}", "报告：{e}")),
        }
    }
    if open && !close {
        app.composite.draft = Some(d);
    }
}

fn num_row(ui: &mut egui::Ui, lw: f32, label: &str, v: &mut f64, speed: f64) {
    theme::form_row(ui, lw, tr(label), |ui| {
        ui.add(egui::DragValue::new(v).speed(speed).max_decimals(6));
    });
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut CompositeDraft) {
    ui.label(theme::small(tr(
        "Steel-concrete composite bridge girder design (JTG/T D64-01 / \
         GB 50917 style): staged stresses with shrinkage and temperature \
         gradient, ULS flexure with partial shear connection, hogging \
         from deck reinforcement, web shear, construction-stage LTB, \
         headed studs, deck longitudinal shear and fatigue. Every \
         coefficient is partial (secondary sources) and editable below; \
         re-check against the printed standards. Longitudinal/transverse \
         stiffeners, curved-bridge and deck-overhang effects are not \
         modelled.",
    )));
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Bending axis"), |ui| {
        ui.radio_value(&mut d.data.axis, 2, tr("Vertical bending (My / Vz)"));
        ui.radio_value(&mut d.data.axis, 1, tr("Depth along local y (Mz / Vy)"));
    });
    let rows = CompositeCoefficients::provenance();
    coeff_grid(
        ui,
        &rows,
        d.data.coeff.fields_mut(),
        "composite_coeff",
        en_label,
    );
}

fn sections_ui(ui: &mut egui::Ui, d: &mut CompositeDraft) {
    ui.label(theme::small(tr(
        "Composite section definitions: steel flange/web plates, deck, \
         materials, headed studs, unbraced length, effective-width \
         inputs, deck longitudinal/transverse reinforcement, shrinkage, \
         temperature gradient and fatigue detail (mm / MPa).",
    )));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add section")).clicked() {
            let def = CompositeSectionDef {
                name: format!("CG{}", d.data.sections.len() + 1),
                ..Default::default()
            };
            d.data.sections.push(def);
            d.section = d.data.sections.len() - 1;
        }
        if !d.data.sections.is_empty() && ui.button(tr("Delete section")).clicked() {
            let idx = d.section.min(d.data.sections.len() - 1);
            d.data.sections.remove(idx);
            d.data.members.retain(|a| a.section != idx);
            for a in &mut d.data.members {
                if a.section > idx {
                    a.section -= 1;
                }
            }
            d.section = d.section.min(d.data.sections.len().saturating_sub(1));
        }
    });
    if d.data.sections.is_empty() {
        ui.label(theme::small(tr("No composite sections yet — add one.")));
        return;
    }
    d.section = d.section.min(d.data.sections.len() - 1);
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Section"), |ui| {
        egui::ComboBox::from_id_salt("composite_section")
            .selected_text(trs(d.data.sections[d.section].name.clone()))
            .show_ui(ui, |ui| {
                for (k, s) in d.data.sections.iter().enumerate() {
                    ui.selectable_value(&mut d.section, k, trs(s.name.clone()));
                }
            });
    });
    let coeff = d.data.coeff.to_crate();
    let s = &mut d.data.sections[d.section];
    theme::form_row(ui, lw, tr("Name"), |ui| {
        ui.add(egui::TextEdit::singleline(&mut s.name).desired_width(160.0));
    });
    num_row(
        ui,
        lw,
        "Top flange width (mm)",
        &mut s.top_flange_width,
        1.0,
    );
    num_row(
        ui,
        lw,
        "Top flange thickness (mm)",
        &mut s.top_flange_thickness,
        0.5,
    );
    num_row(ui, lw, "Web height, clear (mm)", &mut s.web_height, 1.0);
    num_row(ui, lw, "Web thickness (mm)", &mut s.web_thickness, 0.5);
    theme::form_row(ui, lw, tr("Web count (1 = I, 2 = box)"), |ui| {
        ui.add(egui::DragValue::new(&mut s.web_count).range(1..=2));
    });
    num_row(
        ui,
        lw,
        "Bottom flange width (mm)",
        &mut s.bottom_flange_width,
        1.0,
    );
    num_row(
        ui,
        lw,
        "Bottom flange thickness (mm)",
        &mut s.bottom_flange_thickness,
        0.5,
    );
    num_row(
        ui,
        lw,
        "Deck effective width b_eff (mm, 0 = auto)",
        &mut s.deck_beff,
        10.0,
    );
    num_row(ui, lw, "Deck thickness (mm)", &mut s.deck_thickness, 1.0);
    num_row(ui, lw, "Haunch height (mm)", &mut s.haunch_height, 1.0);
    num_row(ui, lw, "Steel E (MPa)", &mut s.es, 100.0);
    num_row(ui, lw, "Steel fy (MPa)", &mut s.fy, 1.0);
    num_row(ui, lw, "Concrete E (MPa)", &mut s.ec, 100.0);
    num_row(ui, lw, "Concrete fck (MPa)", &mut s.fck, 0.1);
    num_row(ui, lw, "Concrete fcd (MPa)", &mut s.fcd, 0.1);
    num_row(ui, lw, "Concrete fcu,k (MPa)", &mut s.fcu_k, 0.5);
    num_row(ui, lw, "Concrete ftd (MPa)", &mut s.ftd, 0.01);
    num_row(ui, lw, "Span for b_eff (mm)", &mut s.span, 100.0);
    num_row(ui, lw, "Girder spacing (mm)", &mut s.girder_spacing, 10.0);
    num_row(
        ui,
        lw,
        "Deck width per girder (mm)",
        &mut s.deck_width,
        10.0,
    );
    num_row(
        ui,
        lw,
        "Unbraced length Lb (mm, 0 = skip LTB)",
        &mut s.unbraced_length,
        100.0,
    );
    num_row(ui, lw, "Stud diameter (mm)", &mut s.stud_diameter, 0.5);
    num_row(ui, lw, "Stud fu (MPa)", &mut s.stud_fu, 5.0);
    theme::form_row(ui, lw, tr("Studs per row (default)"), |ui| {
        ui.add(egui::DragValue::new(&mut s.studs_per_row).range(0..=20));
    });
    num_row(
        ui,
        lw,
        "Stud spacing (mm, default)",
        &mut s.stud_spacing,
        5.0,
    );
    num_row(
        ui,
        lw,
        "Deck longitudinal rebar area (mm2)",
        &mut s.rebar_area,
        50.0,
    );
    num_row(ui, lw, "Rebar fsd (MPa)", &mut s.rebar_fsd, 5.0);
    num_row(
        ui,
        lw,
        "Rebar elevation (mm, 0 = deck top - 40)",
        &mut s.rebar_y,
        5.0,
    );
    num_row(
        ui,
        lw,
        "Transverse rebar per length (mm2/mm)",
        &mut s.transverse_reinf_per_length,
        0.01,
    );
    num_row(
        ui,
        lw,
        "Transverse rebar fsd (MPa)",
        &mut s.transverse_fsd,
        5.0,
    );
    num_row(
        ui,
        lw,
        "Deck longitudinal shear planes",
        &mut s.shear_planes,
        0.5,
    );
    num_row(
        ui,
        lw,
        "Shrinkage strain (0 = coefficient)",
        &mut s.shrinkage_eps,
        0.00001,
    );
    num_row(
        ui,
        lw,
        "Temperature gradient deck-steel (C)",
        &mut s.temp_delta_t,
        0.5,
    );
    theme::form_row(ui, lw, tr("Curvature restraint (0 free - 1 fixed)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut s.temp_restraint)
                .speed(0.01)
                .range(0.0..=1.0),
        );
        if reset(ui, s.temp_restraint != 0.0) {
            s.temp_restraint = 0.0;
        }
    });
    num_row(
        ui,
        lw,
        "Fatigue detail category (MPa, 0 = coefficient)",
        &mut s.fatigue_detail,
        1.0,
    );
    num_row(
        ui,
        lw,
        "Fatigue cycles (0 = detail category)",
        &mut s.fatigue_cycles,
        10000.0,
    );
    match s.to_section(&coeff) {
        Ok((sec, beff)) => {
            ui.label(theme::small(trf!(
                "Resolved: b_eff {} mm · steel depth {} mm · total depth {} mm",
                "当前取值：b_eff {} mm · 钢梁高 {} mm · 总高 {} mm",
                fmt_num(beff),
                fmt_num(sec.steel_depth()),
                fmt_num(sec.total_depth())
            )));
        }
        Err(e) => {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
    }
}

fn sync_assign(d: &mut CompositeDraft) {
    let a = d.assign.clone();
    match d.data.members.iter_mut().find(|x| x.member == a.member) {
        Some(x) => *x = a,
        None => d.data.members.push(a),
    }
}

fn members_ui(ui: &mut egui::Ui, d: &mut CompositeDraft, model: &EditModel, sel: &[u32]) {
    ui.label(theme::small(tr(
        "Assign members to a composite section, with the shear span and \
         the stud layout provided (per-row count / spacing / total count \
         or a degree-of-connection override).",
    )));
    if d.data.sections.is_empty() {
        ui.label(theme::small(tr(
            "No composite sections yet — define one in Composite Sections first.",
        )));
        return;
    }
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Member"), |ui| {
        egui::ComboBox::from_id_salt("composite_member")
            .selected_text(trs(d.member.to_string()))
            .show_ui(ui, |ui| {
                for m in model.members() {
                    ui.selectable_value(&mut d.member, m.id.0, trs(m.id.0.to_string()));
                }
            });
        if d.assign.member != d.member {
            d.assign = d
                .data
                .assign_for(d.member)
                .cloned()
                .unwrap_or(CompositeAssign {
                    member: d.member,
                    ..Default::default()
                });
        }
    });
    d.assign.section = d.assign.section.min(d.data.sections.len() - 1);
    theme::form_row(ui, lw, tr("Composite section"), |ui| {
        egui::ComboBox::from_id_salt("composite_assign_section")
            .selected_text(trs(d.data.sections[d.assign.section].name.clone()))
            .show_ui(ui, |ui| {
                for (k, s) in d.data.sections.iter().enumerate() {
                    ui.selectable_value(&mut d.assign.section, k, trs(s.name.clone()));
                }
            });
    });
    num_row(
        ui,
        lw,
        "Shear span (mm, 0 = half span)",
        &mut d.assign.shear_span,
        100.0,
    );
    theme::form_row(ui, lw, tr("Studs per row (0 = section default)"), |ui| {
        ui.add(egui::DragValue::new(&mut d.assign.studs_per_row).range(0..=20));
    });
    num_row(
        ui,
        lw,
        "Stud spacing provided (mm, 0 = default)",
        &mut d.assign.stud_spacing,
        5.0,
    );
    num_row(
        ui,
        lw,
        "Studs provided in shear span (0 = from spacing)",
        &mut d.assign.provided_studs,
        1.0,
    );
    num_row(
        ui,
        lw,
        "Degree of connection eta (0 = from studs)",
        &mut d.assign.degree_override,
        0.01,
    );
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Save member assignment")).clicked() {
            sync_assign(d);
        }
        if !sel.is_empty() && ui.button(tr("Assign selected members")).clicked() {
            sync_assign(d);
            for &id in sel {
                let mut a = d.assign.clone();
                a.member = id;
                match d.data.members.iter_mut().find(|x| x.member == id) {
                    Some(x) => *x = a,
                    None => d.data.members.push(a),
                }
            }
        }
        if ui.button(tr("Assign all members")).clicked() {
            sync_assign(d);
            for m in model.members() {
                let mut a = d.assign.clone();
                a.member = m.id.0;
                match d.data.members.iter_mut().find(|x| x.member == m.id.0) {
                    Some(x) => *x = a,
                    None => d.data.members.push(a),
                }
            }
        }
        if ui.button(tr("Remove assignment")).clicked() {
            d.data.members.retain(|a| a.member != d.member);
        }
    });
    ui.label(theme::small(trf!(
        "{} member assignment(s) stored",
        "已存 {} 个构件分配",
        d.data.members.len()
    )));
}

fn combinations_ui(ui: &mut egui::Ui, d: &mut CompositeDraft, model: &EditModel) {
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.label(theme::small(tr(
        "Stage-role combinations are incremental stage actions (each \
         role carries only its own stage); the ULS role carries the full \
         factored combination. An empty role means no action and is \
         warned about in the check.",
    )));
    ui.strong(tr("Erection (steel alone)"));
    role_list(ui, model, &mut d.data.combos_erection, "composite_erection");
    ui.strong(tr("Wet deck (steel alone)"));
    role_list(ui, model, &mut d.data.combos_wet_deck, "composite_wet");
    ui.strong(tr("Superimposed dead (long-term composite)"));
    role_list(
        ui,
        model,
        &mut d.data.combos_superimposed,
        "composite_super",
    );
    ui.strong(tr("Live load (short-term composite)"));
    role_list(ui, model, &mut d.data.combos_live, "composite_live");
    ui.strong(tr("ULS (full factored combination)"));
    role_list(ui, model, &mut d.data.combos_uls, "composite_uls");
}

fn perform_ui(
    ui: &mut egui::Ui,
    res: Option<&CompositeResults>,
    perform: &mut bool,
    export: &mut bool,
    open_table: &mut bool,
    show_map: &mut bool,
) {
    ui.label(theme::small(tr(
        "Composite checks per assigned member end: staged stresses \
         (erection / wet deck / superimposed / live + shrinkage + \
         temperature), ULS sagging with partial connection and hogging, \
         web shear, construction LTB, studs, deck longitudinal shear \
         and fatigue. Set sections, assignments and stage combinations \
         first.",
    )));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Composite Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Open result table")))
            .clicked()
        {
            *open_table = true;
        }
        ui.checkbox(show_map, tr("Composite Result Diagram (ratio map)"));
    });
    match res {
        None => {
            ui.label(theme::small(tr(
                "No current composite result (run Composite Code Check).",
            )));
        }
        Some(r) => {
            ui.label(trf!(
                "{} member(s) checked · {} NG · {} skipped",
                "已验算 {} 个构件 · {} 个 NG · 跳过 {} 个",
                r.members.len(),
                r.n_ng(),
                r.n_skipped
            ));
            egui::ScrollArea::vertical()
                .id_salt("composite_members")
                .max_height(260.0)
                .show(ui, |ui| {
                    egui::Grid::new("composite_mem")
                        .num_columns(6)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "Member",
                                "Section",
                                "Governing check",
                                "End",
                                "Ratio",
                                "Result",
                            ] {
                                ui.strong(tr(h));
                            }
                            ui.end_row();
                            for m in &r.members {
                                ui.label(trs(m.member.to_string()));
                                ui.label(trs(&m.section));
                                ui.label(tr(m.governing));
                                ui.label(trs(m.governing_end));
                                let t = egui::RichText::new(trs(format!("{:.3}", m.ratio)));
                                ui.label(trs(if m.ratio > 1.0 {
                                    t.color(egui::Color32::from_rgb(230, 80, 60))
                                } else {
                                    t
                                }));
                                ui.label(trs(if m.ratio <= 1.0 { "OK" } else { "NG" }));
                                ui.end_row();
                            }
                        });
                });
            for w in &r.warnings {
                ui.label(theme::small(format!("⚠ {}", tr(w))));
            }
        }
    }
}

// ── Viewport overlay: ratio colour map ─────────────────────────────────

pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    if !app.composite.show_map {
        return;
    }
    let (Some(model), Some(r)) = (app.project.model.as_ref(), current_results(app)) else {
        return;
    };
    let proj = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    let ratios = r.member_ratios();
    let font = egui::FontId::proportional(11.0);
    let mut last_label: Option<egui::Pos2> = None;
    for m in model.members() {
        let Some(&q) = ratios.get(&m.id.0) else {
            continue;
        };
        let (Some(a), Some(b)) = (model.node(m.node_i), model.node(m.node_j)) else {
            continue;
        };
        if let (Some(pa), Some(pb)) = (proj([a.x, a.y, a.z]), proj([b.x, b.y, b.z])) {
            painter.line_segment(
                [pa, pb],
                egui::Stroke::new(7.0_f32, super::p9::ratio_color(q)),
            );
            let at = pa.lerp(pb, 0.5);
            if last_label.is_some_and(|l| (l - at).length() < 34.0) {
                continue;
            }
            last_label = Some(at);
            crate::ui::labels::text(
                painter,
                at + egui::vec2(0.0, -10.0),
                egui::Align2::CENTER_BOTTOM,
                format!("{q:.2}"),
                font.clone(),
                super::p9::ratio_color(q),
                crate::ui::labels::PRIO_VALUE,
            );
        }
    }
    let x0 = rect.left() + 12.0;
    let y0 = rect.top() + 118.0;
    painter.text(
        egui::pos2(x0, y0),
        egui::Align2::LEFT_TOP,
        tr("Composite design (JTG/T D64-01 / GB 50917 style): governing ratio per member"),
        font.clone(),
        egui::Color32::LIGHT_GRAY,
    );
    for (k, q) in [0.0, 0.4, 0.8, 0.9, 1.0, 1.2].iter().enumerate() {
        let r0 = egui::Rect::from_min_size(
            egui::pos2(x0 + 52.0 * k as f32, y0 + 18.0),
            egui::vec2(50.0, 12.0),
        );
        painter.rect_filled(r0, 0.0, super::p9::ratio_color(*q));
        painter.text(
            r0.center_bottom() + egui::vec2(0.0, 2.0),
            egui::Align2::CENTER_TOP,
            if *q >= 1.2 {
                "NG".to_string()
            } else {
                format!("{q:.1}")
            },
            font.clone(),
            egui::Color32::LIGHT_GRAY,
        );
    }
}

// ── Tables ──────────────────────────────────────────────────────────────

pub(crate) fn model_rows(model: &EditModel) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let data = &model.loads().composite;
    let header = [
        "Member",
        "Section",
        "Shear span (mm)",
        "Studs/row",
        "Spacing (mm)",
        "Provided studs",
        "Degree eta",
    ]
    .map(s)
    .to_vec();
    let rows = model
        .members()
        .iter()
        .map(|m| match data.assign_for(m.id.0) {
            Some(a) => vec![
                m.id.0.to_string(),
                data.sections
                    .get(a.section)
                    .map(|x| x.name.clone())
                    .unwrap_or_else(|| "?".into()),
                if a.shear_span > 0.0 {
                    fmt_num(a.shear_span)
                } else {
                    "auto".into()
                },
                if a.studs_per_row > 0 {
                    a.studs_per_row.to_string()
                } else {
                    "auto".into()
                },
                if a.stud_spacing > 0.0 {
                    fmt_num(a.stud_spacing)
                } else {
                    "auto".into()
                },
                if a.provided_studs > 0.0 {
                    fmt_num(a.provided_studs)
                } else {
                    "auto".into()
                },
                if a.degree_override > 0.0 {
                    fmt_num(a.degree_override)
                } else {
                    "auto".into()
                },
            ],
            None => vec![
                m.id.0.to_string(),
                "-".into(),
                "-".into(),
                "-".into(),
                "-".into(),
                "-".into(),
                "-".into(),
            ],
        })
        .collect();
    (header, rows)
}

pub(crate) fn result_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let Some(r) = current_results(app) else {
        return (
            vec![s(
                "(no current composite design result — Design › Composite Design › Composite Code Check)",
            )],
            Vec::new(),
        );
    };
    let header = [
        "Member",
        "End",
        "Check",
        "Basis",
        "Demand",
        "Capacity",
        "Ratio",
        "Combination",
        "Result",
    ]
    .map(s)
    .to_vec();
    let rows = r
        .rows
        .iter()
        .map(|x| {
            vec![
                x.member.to_string(),
                x.end.into(),
                viewport_poc::i18n::tr(x.label).to_string(),
                x.clause.into(),
                fmt_num(x.demand),
                fmt_num(x.capacity),
                format!("{:.3}", x.ratio),
                x.combo.clone(),
                if x.ok() { "OK".into() } else { "NG".into() },
            ]
        })
        .collect();
    (header, rows)
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_COMPOSITE_DEMO=<scenario>` (debug builds only): `params`,
/// `sections`, `members`, `combos`, `results`, `map`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_COMPOSITE_DEMO") else {
        return;
    };
    let model = viewport_poc::composite_design::composite_demo();
    app.project
        .load_model("Composite demo girder".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.composite.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_composite_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::CompositeDesign;
            app.open_composite_tool(CompositeTool::Parameters);
        }
        "sections" => {
            app.table_kind = TableKind::CompositeDesign;
            app.open_composite_tool(CompositeTool::Sections);
        }
        "members" => {
            app.table_kind = TableKind::CompositeDesign;
            app.open_composite_tool(CompositeTool::Members);
        }
        "combos" => {
            app.table_kind = TableKind::Combination;
            app.open_composite_tool(CompositeTool::Combinations);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::CompositeResult;
            app.open_composite_tool(CompositeTool::Perform);
        }
        "map" => {
            run(app);
            app.composite.show_map = true;
            app.table_kind = TableKind::CompositeResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in CompositeTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::composite_design::composite_demo();
        let (h, rows) = model_rows(&m);
        assert_eq!(rows.len(), 6);
        assert!(rows.iter().all(|r| r.len() == h.len()));
        for r in CompositeCoefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
            assert!(
                viewport_poc::i18n::zh(en_label(r.key)).is_some(),
                "no Chinese label for {}",
                r.key
            );
        }
    }

    /// Every literal passed to `tr` here, and every tool label, has a
    /// Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("composite.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            for (i, _) in src.match_indices(pat) {
                let rest = &src[i + pat.len()..];
                let end = rest.find('"').unwrap();
                let lit = &rest[..end];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
            }
        }
        for t in CompositeTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        // Check-row labels shown via tr(m.governing) / result table.
        for label in [
            "Steel stress (staged)",
            "Deck stress compression",
            "Deck stress tension",
            "Construction LTB",
            "ULS flexure sagging (partial connection)",
            "ULS flexure hogging",
            "Web shear",
            "Studs required vs provided",
            "Stud spacing / shear flow",
            "Deck longitudinal shear",
            "Fatigue steel bottom fibre",
            "Fatigue stud shear",
        ] {
            if viewport_poc::i18n::zh(label).is_none() {
                missing.push(label.to_string());
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }
}
