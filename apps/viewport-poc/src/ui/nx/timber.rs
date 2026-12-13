//! Civil NX *Design › Timber Design* to GB 50005-2017 and
//! EN 1995-1-1 (Eurocode 5) (legacy-rewrite round 4): Design Code
//! parameters (code selector, EC5 service / load-duration class and
//! kmod, adjustment / φ / γM coefficients), Modify Timber Material,
//! member design parameters (K / unbraced lengths / net area /
//! slenderness limit), design combinations and Timber Code Check with
//! the ratio colour map and result table.
//!
//! Input lives in `LoadsData::timber`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).
//! Every code-derived value has its code default, a Reset button and its
//! verification status (hover = source).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::timber::{self, Ec5Coefficients, GbCoefficients, LoadDuration};
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::edit_model::EditModel;
use viewport_poc::timber_design::{
    TimberCode, TimberData, TimberGradeOverride, TimberMemberParam, TimberResults, resolve_grade,
    timber_section,
};

use super::super::theme;
use super::p2::fmt_num;
use super::steel_intl::{MAP_GROUPS, coeff_grid, reset, role_list, status_text};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimberTool {
    Parameters,
    Material,
    MemberParams,
    Combinations,
    Perform,
}

impl TimberTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [TimberTool; 5] = [
        TimberTool::Parameters,
        TimberTool::Material,
        TimberTool::MemberParams,
        TimberTool::Combinations,
        TimberTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            TimberTool::Parameters => "Timber Design Parameters",
            TimberTool::Material => "Modify Timber Material",
            TimberTool::MemberParams => "Timber Member Parameters",
            TimberTool::Combinations => "Timber Design Combinations",
            TimberTool::Perform => "Timber Code Check",
        }
    }
}

#[derive(Debug, Clone)]
pub struct TimberDraft {
    pub tool: TimberTool,
    pub data: TimberData,
    pub member: u32,
    pub param: TimberMemberParam,
    pub material: usize,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct TimberState {
    pub draft: Option<TimberDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, TimberResults)>,
    pub show_map: bool,
    pub report: Option<String>,
    pub map_group: Option<u8>,
}

/// English grid labels (provenance labels are Chinese; shown on hover).
fn en_label(key: &str) -> &str {
    match key {
        // GB 50005
        "adj_permanent" => "Strength adjustment, permanent-load dominated",
        "adj_environment" => "Strength adjustment, environment (outdoor / wet)",
        "adj_duration" => "Strength adjustment, load duration",
        "phi_knee" => "φ formula knee slenderness (2003 form)",
        "phi_den" => "φ formula constant, 1/(1+(λ/80)²)",
        "phi_num" => "φ formula constant, 3000/λ²",
        "phi_form" => "φ formula form (1 = 2017 §5.1.4, 0 = 2003 segmented)",
        "phi_ac" => "φ coefficient ac override (0 = Table 5.1.4)",
        "phi_bc" => "φ coefficient bc override (0 = Table 5.1.4)",
        "phi_cc" => "φ coefficient cc override (0 = Table 5.1.4)",
        "phi_beta" => "Shear-deformation factor β override (0 = Table 5.1.4)",
        "phi_ek_fck" => "Ek/fck override (0 = Table 5.1.4 / Appendix E)",
        "phi_l_m" => "φl knee coefficient (beam lateral stability)",
        "phi_l_a" => "φl coefficient, λB > λm",
        "phi_l_b" => "φl coefficient, λB ≤ λm",
        "e0_ratio" => "Initial eccentricity ratio e0/h (compression + bending)",
        "lambda_limit_comp" => "Slenderness limit, compression members",
        "lambda_limit_tens" => "Slenderness limit, tension / bracing members",
        // EN 1995
        "gamma_m" => "γM partial factor, solid timber (§2.4.1)",
        "beta_c" => "βc straightness factor (§6.3.2)",
        "k_m" => "km biaxial-bending factor (§6.1.6)",
        "k_cr" => "kcr shear crack factor (§6.1.7)",
        "kh_ref_depth" => "kh size-factor reference depth (mm, §3.2)",
        "kh_exponent" => "kh exponent (§3.2)",
        "kh_cap" => "kh upper limit (§3.2)",
        "crit_factor" => "σm,crit constant, rectangular softwood (§6.3.3)",
        "lef_factor" => "lef effective-length factor for LTB (Table 6.1)",
        "lambda_limit" => "Slenderness limit (user value)",
        "creep_mult" => "Deflection creep multiplier (0 = 1 + kdef)",
        // shared
        "defl_limit_den" => "Deflection limit L/n (serviceability)",
        k => k,
    }
}

impl ViewportApp {
    pub(crate) fn open_timber_tool(&mut self, tool: TimberTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().timber.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let param = data.param_for(member);
        self.timber.draft = Some(TimberDraft {
            tool,
            data,
            member,
            param,
            material: 0,
            error: None,
        });
    }

    pub(crate) fn perform_timber_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::timber_design::run(model, an)?;
        let n = r.n_ng();
        self.timber.results = Some((model.revision(), r));
        Ok(n)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&TimberResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.timber
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.timber.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export) = (false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.timber.show_map;
    let mut map_group = app.timber.map_group;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_timber", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.timber.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != TimberTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_timber", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                TimberTool::Parameters => parameters_ui(ui, &mut d),
                TimberTool::Material => material_ui(ui, &mut d, model),
                TimberTool::MemberParams => member_ui(ui, &mut d, model, &sel_members),
                TimberTool::Combinations => combinations_ui(ui, &mut d, model),
                TimberTool::Perform => perform_ui(
                    ui,
                    &d,
                    res.as_ref(),
                    &mut perform,
                    &mut export,
                    &mut show_map,
                    &mut map_group,
                ),
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );
    app.timber.show_map = show_map;
    app.timber.map_group = map_group;
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.timber = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::TimberDesign);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().timber);
        let path = std::env::temp_dir().join("timber_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.timber.report = Some(path.display().to_string());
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
        app.timber.draft = Some(d);
    }
}

fn code_selector(ui: &mut egui::Ui, d: &mut TimberDraft) {
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Design code"), |ui| {
        ui.radio_value(&mut d.data.code, 0, tr("GB 50005-2017"));
        ui.radio_value(&mut d.data.code, 1, tr("EN 1995-1-1 (Eurocode 5)"));
    });
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut TimberDraft) {
    code_selector(ui, d);
    match d.data.timber_code() {
        TimberCode::Gb50005 => {
            ui.label(theme::small(tr(
                "GB 50005-2017: axial tension / compression, compression \
                 stability φ, bending, beam lateral stability φl, shear, \
                 combined tension/compression + bending, slenderness and \
                 deflection. The φ formula defaults to the conservative \
                 GB 50005-2003 segmented form; the 2017 a/b coefficients \
                 are partial (not verified from the printed standard). \
                 Timber connections (Ch. 6), notches beyond An/A and fire \
                 design are not modelled.",
            )));
            let rows = GbCoefficients::provenance();
            coeff_grid(
                ui,
                &rows,
                d.data.gb_coeff.fields_mut(),
                "gb_timber_coeff",
                en_label,
            );
        }
        TimberCode::Ec5 => {
            ui.label(theme::small(tr(
                "EN 1995-1-1: tension / compression parallel to grain, \
                 column buckling kc (§6.3.2), biaxial bending with km, \
                 beam lateral stability kcrit (§6.3.3), shear with kcr, \
                 combined axial + bending (§6.2.3/§6.3.2), kh size \
                 factor, slenderness and deflection with creep. γM is \
                 the recommended value — a National Annex may differ. \
                 Connections (§8), tapered/curved beams (§6.4), fire and \
                 vibration (§7.3) are not modelled.",
            )));
            let lw = theme::form_label_width(ui);
            theme::form_row(ui, lw, tr("Service class"), |ui| {
                for sc in [1u8, 2, 3] {
                    ui.radio_value(&mut d.data.service_class, sc, trs(sc.to_string()));
                }
            });
            theme::form_row(ui, lw, tr("Load-duration class"), |ui| {
                egui::ComboBox::from_id_salt("timber_duration")
                    .selected_text(trs(d.data.duration().label()))
                    .show_ui(ui, |ui| {
                        for (k, dur) in LoadDuration::ALL.iter().enumerate() {
                            ui.selectable_value(
                                &mut d.data.load_duration,
                                k as u8,
                                trs(dur.label()),
                            );
                        }
                    });
            });
            theme::form_row(ui, lw, tr("kmod override (0 = Table 3.1)"), |ui| {
                ui.add(
                    egui::DragValue::new(&mut d.data.kmod_override)
                        .speed(0.01)
                        .range(0.0..=2.0),
                );
                if reset(ui, d.data.kmod_override != 0.0) {
                    d.data.kmod_override = 0.0;
                }
            });
            ui.label(theme::small(trf!(
                "Resolved: kmod = {} · kdef = {} (solid timber, Tables 3.1/3.2)",
                "当前取值：kmod = {} · kdef = {}（实木，表 3.1/3.2）",
                fmt_num(d.data.kmod()),
                fmt_num(timber::kdef_solid(d.data.service_class))
            )));
            let rows = Ec5Coefficients::provenance();
            coeff_grid(
                ui,
                &rows,
                d.data.ec5_coeff.fields_mut(),
                "ec5_coeff",
                en_label,
            );
        }
    }
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Default Kx / Ky"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.data.default_kx)
                .speed(0.01)
                .range(0.01..=10.0),
        );
        ui.add(
            egui::DragValue::new(&mut d.data.default_ky)
                .speed(0.01)
                .range(0.01..=10.0),
        );
        if reset(ui, d.data.default_kx != 1.0 || d.data.default_ky != 1.0) {
            d.data.default_kx = 1.0;
            d.data.default_ky = 1.0;
        }
        ui.label(theme::small(tr("for members without their own entry")));
    });
}

fn material_ui(ui: &mut egui::Ui, d: &mut TimberDraft, model: &EditModel) {
    code_selector(ui, d);
    let mats = model.materials();
    if mats.is_empty() {
        ui.label(theme::small(tr("No materials in the model.")));
        return;
    }
    d.material = d.material.min(mats.len() - 1);
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Material"), |ui| {
        egui::ComboBox::from_id_salt("timber_mat")
            .selected_text(trs(format!(
                "{} {} ({})",
                mats[d.material].id.0, mats[d.material].name, mats[d.material].grade
            )))
            .show_ui(ui, |ui| {
                for (k, m) in mats.iter().enumerate() {
                    ui.selectable_value(
                        &mut d.material,
                        k,
                        trs(format!("{} {} ({})", m.id.0, m.name, m.grade)),
                    );
                }
            });
    });
    let mid = mats[d.material].id.0;
    if !d.data.grades.iter().any(|g| g.material == mid) {
        d.data.grades.push(TimberGradeOverride {
            material: mid,
            ..Default::default()
        });
    }
    let code = d.data.timber_code();
    let ov = d
        .data
        .grades
        .iter_mut()
        .find(|g| g.material == mid)
        .expect("pushed");
    theme::form_row(ui, lw, tr("Timber grade / class"), |ui| {
        egui::ComboBox::from_id_salt("timber_grade")
            .selected_text(trs(if ov.grade.is_empty() {
                tr("From material").to_string()
            } else {
                ov.grade.clone()
            }))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut ov.grade, String::new(), tr("From material"));
                match code {
                    TimberCode::Gb50005 => {
                        for g in timber::GB_GRADES {
                            ui.selectable_value(&mut ov.grade, g.name.to_string(), trs(g.name));
                        }
                    }
                    TimberCode::Ec5 => {
                        for g in timber::EC5_CLASSES {
                            ui.selectable_value(&mut ov.grade, g.name.to_string(), trs(g.name));
                        }
                    }
                }
            });
    });
    for (label, v) in [
        ("fm override (MPa, 0 = table)", &mut ov.fm),
        ("fc override (MPa, 0 = table)", &mut ov.fc),
        ("ft override (MPa, 0 = table)", &mut ov.ft),
        ("fv override (MPa, 0 = table)", &mut ov.fv),
        ("E override (MPa, 0 = table)", &mut ov.e),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(0.1).range(0.0..=100_000.0));
            if reset(ui, *v != 0.0) {
                *v = 0.0;
            }
        });
    }
    ui.label(theme::small(tr(
        "EC5: fm/fc/ft/fv are the characteristic values fm,k / fc,0,k / \
         ft,0,k / fv,k and E is E0,mean (E0,05 follows at 0.67·E).",
    )));
    ui.separator();
    match code {
        TimberCode::Gb50005 => {
            ui.strong(tr("GB 50005 grades, design values (MPa)"));
            egui::Grid::new("gb_timber_grades")
                .num_columns(7)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Grade", "fm", "fc", "ft", "fv", "E", "Status"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for g in timber::GB_GRADES {
                        ui.label(trs(g.name));
                        for v in [g.fm, g.fc, g.ft, g.fv, g.e] {
                            ui.label(trs(fmt_num(v)));
                        }
                        ui.label(theme::small(status_text(g.status)));
                        ui.end_row();
                    }
                });
            ui.label(theme::small(tr(
                "TC = coniferous, TB = broadleaf, A-group values; \
                 glued-laminated grades and B-group values are not \
                 tabulated (partial).",
            )));
        }
        TimberCode::Ec5 => {
            ui.strong(tr("EN 338 strength classes, characteristic values (MPa)"));
            egui::Grid::new("ec5_classes")
                .num_columns(8)
                .striped(true)
                .show(ui, |ui| {
                    for h in [
                        "Class", "fm,k", "ft,0,k", "fc,0,k", "fv,k", "E0,mean", "E0,05", "Status",
                    ] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for g in timber::EC5_CLASSES {
                        ui.label(trs(g.name));
                        for v in [g.fm_k, g.ft0_k, g.fc0_k, g.fv_k, g.e0_mean, g.e0_05] {
                            ui.label(trs(fmt_num(v)));
                        }
                        ui.label(theme::small(status_text(g.status)));
                        ui.end_row();
                    }
                });
        }
    }
}

fn sync_param(d: &mut TimberDraft) {
    d.param.member = d.member;
    d.data.members.retain(|p| p.member != d.member);
    if !d.param.is_default() {
        d.data.members.push(d.param.clone());
    }
}

fn member_ui(ui: &mut egui::Ui, d: &mut TimberDraft, model: &EditModel, sel: &[u32]) {
    code_selector(ui, d);
    if model.members().is_empty() {
        ui.label(theme::small(tr("No members in the model.")));
        return;
    }
    if !model.members().iter().any(|m| m.id.0 == d.member) {
        d.member = model.members()[0].id.0;
        d.param = d.data.param_for(d.member);
    }
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Member"), |ui| {
        let mut cur = d.member;
        egui::ComboBox::from_id_salt("timber_member")
            .selected_text(trs(cur.to_string()))
            .show_ui(ui, |ui| {
                for m in model.members() {
                    ui.selectable_value(&mut cur, m.id.0, trs(m.id.0.to_string()));
                }
            });
        if cur != d.member {
            sync_param(d);
            d.member = cur;
            d.param = d.data.param_for(cur);
        }
        if ui
            .add_enabled(
                !sel.is_empty(),
                egui::Button::new(trf!("Use selection ({})", "使用选择集（{}）", sel.len())),
            )
            .clicked()
        {
            sync_param(d);
            d.member = sel[0];
            d.param = d.data.param_for(sel[0]);
        }
        if ui
            .add_enabled(
                sel.len() > 1,
                egui::Button::new(tr("Copy parameters to selection")),
            )
            .clicked()
        {
            sync_param(d);
            for &id in sel {
                if id != d.member {
                    let mut p = d.param.clone();
                    p.member = id;
                    d.data.members.retain(|x| x.member != id);
                    if !p.is_default() {
                        d.data.members.push(p);
                    }
                }
            }
        }
    });
    if let Some(m) = model.members().iter().find(|m| m.id.0 == d.member) {
        let len = model.member_length(m.id).unwrap_or(0.0);
        match timber_section(model, m) {
            Some(sec) => {
                let gr = resolve_grade(model, &d.data, m);
                let (grade, fm, fc, ft, fv, e) = match gr.as_ref() {
                    Some(g) => {
                        let (fm, fc, ft, fv, e) = if let Some(x) = g.gb {
                            (x.fm, x.fc, x.ft, x.fv, x.e)
                        } else if let Some(x) = g.ec5 {
                            (x.fm_k, x.fc0_k, x.ft0_k, x.fv_k, x.e0_mean)
                        } else {
                            (0.0, 0.0, 0.0, 0.0, 0.0)
                        };
                        (g.grade_name.clone(), fm, fc, ft, fv, e)
                    }
                    None => ("—".into(), 0.0, 0.0, 0.0, 0.0, 0.0),
                };
                ui.label(theme::small(trf!(
                    "{}×{} mm{} · A = {} mm² · r major = {} mm · r minor = {} mm · L = {} m · {} · fm = {} · fc = {} · ft = {} · fv = {} · E = {} MPa",
                    "{}×{} mm{} · A = {} mm² · 强轴 r = {} mm · 弱轴 r = {} mm · L = {} m · {} · fm = {} · fc = {} · ft = {} · fv = {} · E = {} MPa",
                    fmt_num(sec.b),
                    fmt_num(sec.h),
                    if sec.round { tr(" (round)") } else { "" },
                    fmt_num(sec.a),
                    fmt_num(sec.r_major()),
                    fmt_num(sec.r_minor()),
                    fmt_num(len),
                    grade,
                    fmt_num(fm),
                    fmt_num(fc),
                    fmt_num(ft),
                    fmt_num(fv),
                    fmt_num(e)
                )));
                if gr.is_none() {
                    ui.label(theme::small(tr(
                        "No timber grade resolves for this member in the \
                         selected code — assign one in Modify Timber \
                         Material, otherwise the member is skipped.",
                    )));
                }
            }
            None => {
                ui.label(theme::small(tr(
                    "No usable section values — this member is skipped.",
                )));
            }
        }
    }
    let p = &mut d.param;
    let num_row = |ui: &mut egui::Ui, label: &str, v: &mut f64, def: f64, note: &str| {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(0.01).max_decimals(4));
            if reset(ui, *v != def) {
                *v = def;
            }
            if !note.is_empty() {
                ui.label(theme::small(tr(note)));
            }
        });
    };
    num_row(ui, "Kx (major axis)", &mut p.kx, d.data.default_kx, "");
    num_row(ui, "Ky (minor axis)", &mut p.ky, d.data.default_ky, "");
    num_row(
        ui,
        "l0x (m, 0 = Kx·L)",
        &mut p.l0x,
        0.0,
        "buckling length, major axis",
    );
    num_row(
        ui,
        "l0y (m, 0 = Ky·L)",
        &mut p.l0y,
        0.0,
        "buckling length, minor axis",
    );
    num_row(
        ui,
        "Lb (m, 0 = L)",
        &mut p.lb,
        0.0,
        "lateral unbraced length",
    );
    num_row(
        ui,
        "An/A net ratio",
        &mut p.net_ratio,
        1.0,
        "notches / holes at the critical section",
    );
    num_row(
        ui,
        "Slenderness limit (0 = default)",
        &mut p.lambda_limit,
        0.0,
        "per-member λ limit override",
    );
    // GB Table 5.1.5 kl presets feeding Kx / Ky.
    for (label, k) in [
        ("Kx preset (Table 5.1.5 kl)", &mut p.kx),
        ("Ky preset (Table 5.1.5 kl)", &mut p.ky),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            egui::ComboBox::from_id_salt(label)
                .selected_text(trs(format!("kl = {}", fmt_num(*k))))
                .show_ui(ui, |ui| {
                    for kl in timber::GB_KL_PRESETS {
                        ui.selectable_value(k, kl, trs(format!("kl = {}", fmt_num(kl))));
                    }
                });
            ui.label(theme::small(tr("buckling-mode length factor, §5.1.5")));
        });
    }
    theme::form_row(ui, lw, tr("Material category (Table 5.1.4)"), |ui| {
        let cur = timber::GbMaterialCategory::from_u8(p.gb_category);
        egui::ComboBox::from_id_salt("timber_gb_category")
            .selected_text(tr(cur.map_or("Auto from grade", |c| c.label())))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut p.gb_category, 0, tr("Auto from grade"));
                for (i, c) in timber::GbMaterialCategory::ALL.iter().enumerate() {
                    ui.selectable_value(&mut p.gb_category, (i + 1) as u8, tr(c.label()));
                }
            });
    });
    theme::form_row(ui, lw, tr("Notch (§5.1.3)"), |ui| {
        const NOTCH: [&str; 4] = [
            "No notch (A0 = A)",
            "Notch not at edge (A0 = 0.9A)",
            "Edge notch, symmetric (A0 = An)",
            "Edge notch, asymmetric (A0 = An, eccentric)",
        ];
        egui::ComboBox::from_id_salt("timber_notch")
            .selected_text(tr(NOTCH[(p.notch as usize).min(3)]))
            .show_ui(ui, |ui| {
                for (i, label) in NOTCH.iter().enumerate() {
                    ui.selectable_value(&mut p.notch, i as u8, tr(label));
                }
            });
    });
    theme::form_row(ui, lw, tr("Options"), |ui| {
        ui.checkbox(&mut p.exclude, tr("Exclude from timber design"));
    });
    sync_param(d);
}

fn combinations_ui(ui: &mut egui::Ui, d: &mut TimberDraft, model: &EditModel) {
    code_selector(ui, d);
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.columns(2, |c| {
        c[0].strong(tr("Strength combinations"));
        role_list(&mut c[0], model, &mut d.data.combos_uls, "timber_uls");
        c[1].strong(tr("Serviceability combinations (deflection)"));
        role_list(&mut c[1], model, &mut d.data.combos_sls, "timber_sls");
    });
    ui.label(theme::small(tr(
        "Empty strength list = all combinations. Empty serviceability \
         list = no deflection check. Both max and min sides of a \
         combination are checked. Combinations are user-defined and are \
         not generated or verified here — select the combinations of \
         the chosen code (GB 50068 / EN 1990).",
    )));
}

fn perform_ui(
    ui: &mut egui::Ui,
    d: &TimberDraft,
    res: Option<&TimberResults>,
    perform: &mut bool,
    export: &mut bool,
    show_map: &mut bool,
    map_group: &mut Option<u8>,
) {
    ui.label(theme::small(tr(
        "GB 50005-2017 or EN 1995-1-1 member checks at i / mid / j of \
         every timber member; governing check and combination per \
         member. Set the code in Timber Design Parameters.",
    )));
    let _ = d;
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Timber Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        ui.checkbox(show_map, tr("Timber Result Diagram (ratio map)"));
        egui::ComboBox::from_id_salt("timber_mapg")
            .selected_text(trs(
                map_group.map_or("All checks", |g| MAP_GROUPS[g as usize])
            ))
            .show_ui(ui, |ui| {
                ui.selectable_value(map_group, None, tr("All checks"));
                for (k, n) in MAP_GROUPS.iter().enumerate() {
                    ui.selectable_value(map_group, Some(k as u8), trs(*n));
                }
            });
    });
    match res {
        None => {
            ui.label(theme::small(tr(
                "No current design result (run Timber Code Check).",
            )));
        }
        Some(r) => {
            ui.label(trf!(
                "{} · {} member(s) checked · {} NG · {} skipped",
                "{} · 已验算 {} 个构件 · {} 个 NG · 跳过 {} 个",
                r.code_label,
                r.members.len(),
                r.n_ng(),
                r.n_skipped
            ));
            let mut kinds: Vec<(&str, &str, &str)> = Vec::new();
            for row in &r.rows {
                if !kinds.iter().any(|k| k.0 == row.kind) {
                    kinds.push((row.kind, row.label, row.clause));
                }
            }
            egui::Grid::new("timber_sum")
                .num_columns(5)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Check", "Clause", "Rows", "NG", "Max ratio"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for (kind, label, clause) in kinds {
                        let rows: Vec<_> = r.rows.iter().filter(|x| x.kind == kind).collect();
                        let ng = rows.iter().filter(|x| !x.ok()).count();
                        let mx = rows.iter().map(|x| x.ratio).fold(0.0f64, f64::max);
                        ui.label(trs(label));
                        ui.label(trs(clause));
                        ui.label(trs(rows.len().to_string()));
                        let t = egui::RichText::new(trs(ng.to_string()));
                        ui.label(trs(if ng > 0 {
                            t.color(egui::Color32::from_rgb(230, 80, 60))
                        } else {
                            t
                        }));
                        ui.label(trs(format!("{mx:.3}")));
                        ui.end_row();
                    }
                });
            ui.separator();
            egui::ScrollArea::vertical()
                .id_salt("timber_members")
                .max_height(220.0)
                .show(ui, |ui| {
                    egui::Grid::new("timber_mem")
                        .num_columns(6)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "Member",
                                "Grade",
                                "Governing check",
                                "Ratio",
                                "Combination",
                                "Result",
                            ] {
                                ui.strong(tr(h));
                            }
                            ui.end_row();
                            for m in &r.members {
                                ui.label(trs(m.member.to_string()));
                                ui.label(trs(&m.grade));
                                ui.label(trs(&m.governing_label));
                                let t = egui::RichText::new(trs(format!("{:.3}", m.ratio)));
                                ui.label(trs(if m.ratio > 1.0 {
                                    t.color(egui::Color32::from_rgb(230, 80, 60))
                                } else {
                                    t
                                }));
                                ui.label(trs(&m.combo));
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
    if !app.timber.show_map {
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
    let ratios = r.member_ratios_for(app.timber.map_group);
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
        trf!(
            "Timber design ({}): governing demand / capacity per member — {}",
            "木结构设计（{}）：各构件控制需求 / 抗力 — {}",
            r.code_label,
            viewport_poc::i18n::tr(
                app.timber
                    .map_group
                    .map_or("all checks", |g| MAP_GROUPS[g as usize])
            )
        ),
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
    let data = &model.loads().timber;
    let header = [
        "Member",
        "Section",
        "Code",
        "Grade",
        "Kx",
        "Ky",
        "l0x",
        "l0y",
        "Lb",
        "An/A",
        "Lambda limit",
        "Exclude",
    ]
    .map(s)
    .to_vec();
    let rows = model
        .members()
        .iter()
        .map(|m| {
            let p = data.param_for(m.id.0);
            let len = model.member_length(m.id).unwrap_or(0.0);
            let sec_name = m
                .section_id
                .and_then(|id| model.section_prop(id))
                .map_or_else(|| "—".into(), |x| x.name.clone());
            let grade = resolve_grade(model, data, m).map_or_else(|| "—".into(), |g| g.grade_name);
            vec![
                m.id.0.to_string(),
                sec_name,
                data.timber_code().label().into(),
                grade,
                fmt_num(p.kx),
                fmt_num(p.ky),
                fmt_num(if p.l0x > 0.0 { p.l0x } else { p.kx * len }),
                fmt_num(if p.l0y > 0.0 { p.l0y } else { p.ky * len }),
                fmt_num(if p.lb > 0.0 { p.lb } else { len }),
                fmt_num(p.net_ratio),
                if p.lambda_limit > 0.0 {
                    fmt_num(p.lambda_limit)
                } else {
                    "auto".into()
                },
                if p.exclude { "yes".into() } else { "no".into() },
            ]
        })
        .collect();
    (header, rows)
}

pub(crate) fn result_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let Some(r) = current_results(app) else {
        return (
            vec![s(
                "(no current timber design result — Design › Timber Design › Timber Code Check)",
            )],
            Vec::new(),
        );
    };
    let header = [
        "Member",
        "Check",
        "Clause",
        "Demand",
        "Capacity",
        "Ratio",
        "Combination",
        "Position",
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
                viewport_poc::i18n::tr(x.label).to_string(),
                x.clause.into(),
                fmt_num(x.demand),
                fmt_num(x.capacity),
                format!("{:.3}", x.ratio),
                x.combo.clone(),
                ["i", "mid", "j"][x.position as usize].into(),
                if x.ok() { "OK".into() } else { "NG".into() },
            ]
        })
        .collect();
    (header, rows)
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_TIMBER_DEMO=<scenario>` (debug builds only): `params`,
/// `params-ec5`, `material`, `member`, `combos`, `results`,
/// `results-ec5`, `map`, `map-ec5`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_TIMBER_DEMO") else {
        return;
    };
    let mut model = viewport_poc::timber_design::timber_demo_frame();
    if scenario.ends_with("-ec5") {
        // EC5 needs a strength-class override: the demo material grade
        // is TC13 (GB), so point its grade override at C24.
        let mat = model.materials().first().map(|m| m.id.0).unwrap_or(0);
        model
            .edit_loads(|l| {
                l.timber.code = 1;
                match l.timber.grades.iter_mut().find(|g| g.material == mat) {
                    Some(g) => g.grade = "C24".into(),
                    None => l.timber.grades.push(TimberGradeOverride {
                        material: mat,
                        grade: "C24".into(),
                        ..Default::default()
                    }),
                }
            })
            .expect("demo edit");
    }
    app.project.load_model("Timber demo frame".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.timber.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_timber_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" | "params-ec5" => {
            app.table_kind = TableKind::TimberDesign;
            app.open_timber_tool(TimberTool::Parameters);
        }
        "material" => {
            app.table_kind = TableKind::TimberDesign;
            app.open_timber_tool(TimberTool::Material);
        }
        "member" => {
            app.table_kind = TableKind::TimberDesign;
            app.open_timber_tool(TimberTool::MemberParams);
        }
        "combos" => {
            app.table_kind = TableKind::Combination;
            app.open_timber_tool(TimberTool::Combinations);
        }
        "results" | "results-ec5" => {
            run(app);
            app.table_kind = TableKind::TimberResult;
            app.open_timber_tool(TimberTool::Perform);
        }
        "map" | "map-ec5" => {
            run(app);
            app.timber.show_map = true;
            app.table_kind = TableKind::TimberResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in TimberTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::timber_design::timber_demo_frame();
        let (h, rows) = model_rows(&m);
        assert_eq!(rows.len(), 14);
        assert!(rows.iter().all(|r| r.len() == h.len()));
        assert!(rows.iter().all(|r| r[3] == "TC13"));
        for r in GbCoefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
        for r in Ec5Coefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
    }
}
