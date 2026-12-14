//! Civil NX *Design › Steel Design* to ANSI/AISC 360-22 (LRFD + ASD)
//! and EN 1993-1-1 (legacy-rewrite round 3): Design Code parameters
//! (code + method selector, φ/Ω or γM factors), Modify Steel Material,
//! member design parameters (K / Lb / Cb / C1 / Cm / EC3 curves /
//! class / net area / block shear), design combinations and Steel Code
//! Check with the ratio colour map and result table.
//!
//! Input lives in `LoadsData::steel_intl`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).
//! Every code-derived value has its code default, a Reset button and its
//! verification status (hover = source).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::aisc360::{self, Coefficients as AiscCoeff};
use design_codes::en1993::{self, Coefficients as Ec3Coeff};
use design_codes::time_dependent::{ParamInfo, VerificationStatus};
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::edit_model::EditModel;
use viewport_poc::steel_intl_design::{
    IntlCode, IntlGradeOverride, IntlMemberParam, IntlResults, SteelIntlData, member_section,
    resolve_grade,
};

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SteelIntlTool {
    Parameters,
    Material,
    MemberParams,
    Combinations,
    Perform,
}

impl SteelIntlTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [SteelIntlTool; 5] = [
        SteelIntlTool::Parameters,
        SteelIntlTool::Material,
        SteelIntlTool::MemberParams,
        SteelIntlTool::Combinations,
        SteelIntlTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            SteelIntlTool::Parameters => "AISC/EC3 Design Parameters",
            SteelIntlTool::Material => "Modify Steel Material (AISC/EC3)",
            SteelIntlTool::MemberParams => "Steel Member Parameters (AISC/EC3)",
            SteelIntlTool::Combinations => "Steel Design Combinations (AISC/EC3)",
            SteelIntlTool::Perform => "Steel Code Check (AISC/EC3)",
        }
    }
}

#[derive(Debug, Clone)]
pub struct SteelIntlDraft {
    pub tool: SteelIntlTool,
    pub data: SteelIntlData,
    pub member: u32,
    pub param: IntlMemberParam,
    pub material: usize,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct SteelIntlState {
    pub draft: Option<SteelIntlDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, IntlResults)>,
    pub show_map: bool,
    pub report: Option<String>,
    pub map_group: Option<u8>,
}

/// Map groups (= check `group` of both codes).
pub(crate) const MAP_GROUPS: [&str; 6] = [
    "Axial strength",
    "Compression buckling",
    "Bending / LTB",
    "Shear",
    "Combined axial + bending",
    "Slenderness / deflection",
];

pub(crate) fn status_text(s: VerificationStatus) -> &'static str {
    match s {
        VerificationStatus::Verified => "verified",
        VerificationStatus::VerifiedSecondary => "verified (secondary)",
        VerificationStatus::Partial => "partial",
        VerificationStatus::Unverified => "unverified",
    }
}

pub(crate) fn prov(ui: &mut egui::Ui, r: Option<&ParamInfo>) {
    match r {
        Some(r) => {
            ui.label(theme::small(status_text(r.status)))
                .on_hover_text(format!("{} — {}", r.label, r.source));
        }
        None => {
            ui.label(theme::small("—"));
        }
    }
}

pub(crate) fn reset(ui: &mut egui::Ui, differs: bool) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr("Reset to the code value"))
        .clicked()
}

/// English grid labels (provenance labels are Chinese; shown on hover).
fn en_label(key: &str) -> &str {
    match key {
        "e_mpa" => "E elastic modulus (MPa)",
        "g_mpa" => "G shear modulus (MPa)",
        "phi_t_yield" => "φt tension yielding (LRFD, D2(a))",
        "phi_t_rupture" => "φt tension rupture / block shear (LRFD, D2(b)/J4.3)",
        "phi_c" => "φc compression (LRFD, E1)",
        "phi_b" => "φb flexure (LRFD, F1)",
        "phi_v" => "φv shear (LRFD, G1)",
        "phi_v_rolled" => "φv shear, rolled I (LRFD, G2.1(a))",
        "omega_t_yield" => "Ωt tension yielding (ASD, D2(a))",
        "omega_t_rupture" => "Ωt tension rupture / block shear (ASD, D2(b)/J4.3)",
        "omega_c" => "Ωc compression (ASD, E1)",
        "omega_b" => "Ωb flexure (ASD, F1)",
        "omega_v" => "Ωv shear (ASD, G1)",
        "omega_v_rolled" => "Ωv shear, rolled I (ASD, G2.1(a))",
        "kv" => "kv web buckling coefficient, unstiffened (G2.1(b))",
        "cb_cap" => "Cb upper limit (F1)",
        "ltb_anchor" => "LTB anchor ×Fy, 0.7Fy (F2.2)",
        "kl_r_limit_comp" => "Slenderness recommendation KL/r, compression (E2 note)",
        "l_r_limit_tens" => "Slenderness recommendation L/r, tension (D1 note)",
        "defl_limit_den" => "Deflection limit L/n (serviceability)",
        "gamma_m0" => "γM0 cross-section partial factor (§6.1)",
        "gamma_m1" => "γM1 member buckling partial factor (§6.1)",
        "gamma_m2" => "γM2 net-section fracture partial factor (§6.1)",
        "eta_shear" => "η shear-area factor (§6.2.6(3))",
        "alpha_a0" => "α imperfection factor, curve a0 (Table 6.1)",
        "alpha_a" => "α imperfection factor, curve a (Table 6.1)",
        "alpha_b" => "α imperfection factor, curve b (Table 6.1)",
        "alpha_c" => "α imperfection factor, curve c (Table 6.1)",
        "alpha_d" => "α imperfection factor, curve d (Table 6.1)",
        "c1_default" => "C1 default for Mcr (uniform moment = 1.0)",
        "lambda_lt_ignore" => "λ̄LT limit to ignore LTB (§6.3.2.2(4))",
        k => k,
    }
}

impl ViewportApp {
    pub(crate) fn open_steel_intl_tool(&mut self, tool: SteelIntlTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().steel_intl.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let param = data.param_for(member);
        self.steel_intl.draft = Some(SteelIntlDraft {
            tool,
            data,
            member,
            param,
            material: 0,
            error: None,
        });
    }

    pub(crate) fn perform_steel_intl_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::steel_intl_design::run(model, an)?;
        let n = r.n_ng();
        self.steel_intl.results = Some((model.revision(), r));
        Ok(n)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&IntlResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.steel_intl
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.steel_intl.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export) = (false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.steel_intl.show_map;
    let mut map_group = app.steel_intl.map_group;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_steel_intl", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.steel_intl.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != SteelIntlTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_steel_intl", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                SteelIntlTool::Parameters => parameters_ui(ui, &mut d),
                SteelIntlTool::Material => material_ui(ui, &mut d, model),
                SteelIntlTool::MemberParams => member_ui(ui, &mut d, model, &sel_members),
                SteelIntlTool::Combinations => combinations_ui(ui, &mut d, model),
                SteelIntlTool::Perform => perform_ui(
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
    app.steel_intl.show_map = show_map;
    app.steel_intl.map_group = map_group;
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.steel_intl = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::SteelIntlDesign);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().steel_intl);
        let path = std::env::temp_dir().join("steel_intl_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.steel_intl.report = Some(path.display().to_string());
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
        app.steel_intl.draft = Some(d);
    }
}

fn code_selector(ui: &mut egui::Ui, d: &mut SteelIntlDraft) {
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Design code"), |ui| {
        ui.radio_value(&mut d.data.code, 0, tr("ANSI/AISC 360-22"));
        ui.radio_value(&mut d.data.code, 1, tr("EN 1993-1-1 (Eurocode 3)"));
    });
    if d.data.intl_code() == IntlCode::Aisc {
        theme::form_row(ui, lw, tr("Design method"), |ui| {
            ui.radio_value(&mut d.data.method, 0, tr("LRFD (φ)"));
            ui.radio_value(&mut d.data.method, 1, tr("ASD (Ω)"));
        });
        ui.label(theme::small(tr(
            "LRFD and ASD use different load combination sets (ASCE 7): \
             select the combinations of the chosen method in Steel Design \
             Combinations (AISC/EC3).",
        )));
    }
}

pub(crate) fn coeff_grid(
    ui: &mut egui::Ui,
    rows: &[ParamInfo],
    fields: Vec<(&'static str, &mut f64)>,
    id: &str,
    en_label: fn(&str) -> &str,
) {
    egui::Grid::new(id)
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            for (k, v) in fields {
                let info = rows.iter().find(|r| r.key == k);
                let def = info.map_or(*v, |r| r.default);
                ui.label(trs(en_label(k)));
                ui.add(
                    egui::DragValue::new(v)
                        .speed((def.abs() * 0.01).max(1e-6))
                        .max_decimals(6),
                );
                prov(ui, info);
                if reset(ui, *v != def) {
                    *v = def;
                }
                ui.end_row();
            }
        });
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut SteelIntlDraft) {
    code_selector(ui, d);
    match d.data.intl_code() {
        IntlCode::Aisc => {
            ui.label(theme::small(tr(
                "AISC 360-22: tension D2, block shear J4.3, compression E3 \
                 (+ simplified E7), flexure F2/F3/F6/F7/F8 with Cb, shear \
                 G2/G4/G5/G6, combined H1. Torsional buckling E4, \
                 single-angle E5/F10, tee F9 and F4/F5 Rpc/Rpg are not \
                 modelled (partial).",
            )));
            let rows = AiscCoeff::provenance();
            coeff_grid(
                ui,
                &rows,
                d.data.aisc_coeff.fields_mut(),
                "aisc_coeff",
                en_label,
            );
        }
        IntlCode::Ec3 => {
            ui.label(theme::small(tr(
                "EN 1993-1-1: classification Table 5.2, cross-section \
                 §6.2, flexural buckling §6.3.1 (curves a0–d), LTB §6.3.2 \
                 general case, combined §6.3.3 with Annex B Method 2 k \
                 factors. Class 4 effective sections and shear buckling \
                 (EN 1993-1-5) are not modelled (partial); γM values are \
                 the recommended ones — a National Annex may differ.",
            )));
            let rows = Ec3Coeff::provenance();
            coeff_grid(
                ui,
                &rows,
                d.data.ec3_coeff.fields_mut(),
                "ec3_coeff",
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

fn material_ui(ui: &mut egui::Ui, d: &mut SteelIntlDraft, model: &EditModel) {
    code_selector(ui, d);
    let mats = model.materials();
    if mats.is_empty() {
        ui.label(theme::small(tr("No materials in the model.")));
        return;
    }
    d.material = d.material.min(mats.len() - 1);
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Material"), |ui| {
        egui::ComboBox::from_id_salt("steel_intl_mat")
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
        d.data.grades.push(IntlGradeOverride {
            material: mid,
            ..Default::default()
        });
    }
    let code = d.data.intl_code();
    let ov = d
        .data
        .grades
        .iter_mut()
        .find(|g| g.material == mid)
        .expect("pushed");
    theme::form_row(ui, lw, tr("Steel grade"), |ui| {
        egui::ComboBox::from_id_salt("steel_intl_grade")
            .selected_text(trs(if ov.grade.is_empty() {
                tr("From material").to_string()
            } else {
                ov.grade.clone()
            }))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut ov.grade, String::new(), tr("From material"));
                match code {
                    IntlCode::Aisc => {
                        for g in aisc360::GRADES {
                            ui.selectable_value(&mut ov.grade, g.name.to_string(), trs(g.name));
                        }
                    }
                    IntlCode::Ec3 => {
                        for g in en1993::GRADES {
                            ui.selectable_value(&mut ov.grade, g.name.to_string(), trs(g.name));
                        }
                    }
                }
            });
    });
    for (label, v) in [
        ("fy override (MPa, 0 = table)", &mut ov.fy),
        ("fu override (MPa, 0 = table)", &mut ov.fu),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(1.0).range(0.0..=1000.0));
            if reset(ui, *v != 0.0) {
                *v = 0.0;
            }
        });
    }
    ui.separator();
    match code {
        IntlCode::Aisc => {
            ui.strong(tr("ASTM grades (MPa)"));
            egui::Grid::new("aisc_grades")
                .num_columns(4)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Grade", "fy", "fu", "Status"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for g in aisc360::GRADES {
                        ui.label(trs(g.name));
                        ui.label(trs(fmt_num(g.fy)));
                        ui.label(trs(fmt_num(g.fu)));
                        ui.label(theme::small(status_text(g.status)));
                        ui.end_row();
                    }
                });
        }
        IntlCode::Ec3 => {
            ui.strong(tr("Table 3.1 grades, t ≤ 40 mm (MPa)"));
            egui::Grid::new("ec3_grades")
                .num_columns(4)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Grade", "fy", "fu", "Status"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for g in en1993::GRADES {
                        ui.label(trs(g.name));
                        ui.label(trs(fmt_num(g.fy_40)));
                        ui.label(trs(fmt_num(g.fu_40)));
                        ui.label(theme::small(status_text(g.status)));
                        ui.end_row();
                    }
                });
            ui.label(theme::small(tr(
                "Thickness band by the thickest plate (40 < t ≤ 80 mm row \
                 beyond 40 mm). S355 fu = 490 is the Table 3.1 corrigendum \
                 value (510 in the first print) — partial.",
            )));
        }
    }
}

fn sync_param(d: &mut SteelIntlDraft) {
    d.param.member = d.member;
    d.data.members.retain(|p| p.member != d.member);
    if !d.param.is_default() {
        d.data.members.push(d.param.clone());
    }
}

fn member_ui(ui: &mut egui::Ui, d: &mut SteelIntlDraft, model: &EditModel, sel: &[u32]) {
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
        egui::ComboBox::from_id_salt("steel_intl_member")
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
        match member_section(model, m) {
            Some((sec, rolled)) => {
                let gr = resolve_grade(model, &d.data, m, sec.dims.t_max());
                let (grade, fy, fu) = gr
                    .as_ref()
                    .map(|g| (g.grade_name.clone(), g.fy, g.fu))
                    .unwrap_or_else(|| ("—".into(), 0.0, 0.0));
                ui.label(theme::small(trf!(
                    "{} · {} · A = {} mm² · r major = {} mm · r minor = {} mm · L = {} m · fy = {} MPa · fu = {} MPa · rolled by default: {}",
                    "{} · {} · A = {} mm² · 强轴 r = {} mm · 弱轴 r = {} mm · L = {} m · fy = {} MPa · fu = {} MPa · 默认热轧：{}",
                    tr(sec.kind.label()),
                    grade,
                    fmt_num(sec.a),
                    fmt_num(sec.r_major()),
                    fmt_num(sec.r_minor()),
                    fmt_num(len),
                    fmt_num(fy),
                    fmt_num(fu),
                    if rolled { tr("yes") } else { tr("no") }
                )));
            }
            None => {
                ui.label(theme::small(tr(
                    "No usable section values — this member is skipped.",
                )));
            }
        }
    }
    let code = d.data.intl_code();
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
    match code {
        IntlCode::Aisc => {
            num_row(
                ui,
                "Cb (0 = auto)",
                &mut p.cb,
                0.0,
                "auto: Eq. F1-1 from moment diagram",
            );
            num_row(
                ui,
                "U shear-lag factor",
                &mut p.u_shear_lag,
                1.0,
                "Table D3.1",
            );
            num_row(
                ui,
                "Block shear Anv (mm²)",
                &mut p.block_anv,
                0.0,
                "0 = not checked (J4.3)",
            );
            num_row(ui, "Block shear Ant (mm²)", &mut p.block_ant, 0.0, "");
            num_row(ui, "Block shear Agv (mm²)", &mut p.block_agv, 0.0, "");
            num_row(
                ui,
                "Block shear Ubs",
                &mut p.block_ubs,
                1.0,
                "1.0 uniform / 0.5 non-uniform",
            );
            theme::form_row(ui, lw, tr("Section class"), |ui| {
                egui::ComboBox::from_id_salt("aisc_class")
                    .selected_text(trs(match p.class_override {
                        1 => "compact",
                        2 => "noncompact",
                        3 => "slender",
                        _ => "Auto (Table B4.1)",
                    }))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut p.class_override, 0, tr("Auto (Table B4.1)"));
                        for (k, n) in [(1u8, "compact"), (2, "noncompact"), (3, "slender")] {
                            ui.selectable_value(&mut p.class_override, k, trs(n));
                        }
                    });
            });
        }
        IntlCode::Ec3 => {
            num_row(
                ui,
                "C1 (0 = default)",
                &mut p.c1,
                0.0,
                "Mcr moment-distribution factor",
            );
            num_row(
                ui,
                "Cm (0 = auto)",
                &mut p.cm,
                0.0,
                "auto: Table B.3 end-moment row",
            );
            for (label, v) in [
                ("Buckling curve y (major)", &mut p.curve_major),
                ("Buckling curve z (minor)", &mut p.curve_minor),
            ] {
                theme::form_row(ui, lw, tr(label), |ui| {
                    egui::ComboBox::from_id_salt(label)
                        .selected_text(trs(match *v {
                            0 => "a0",
                            1 => "a",
                            2 => "b",
                            3 => "c",
                            4 => "d",
                            _ => "Auto (Table 6.2)",
                        }))
                        .show_ui(ui, |ui| {
                            ui.selectable_value(v, -1, tr("Auto (Table 6.2)"));
                            for (k, n) in ["a0", "a", "b", "c", "d"].iter().enumerate() {
                                ui.selectable_value(v, k as i8, trs(*n));
                            }
                        });
                });
            }
            theme::form_row(ui, lw, tr("Section class"), |ui| {
                egui::ComboBox::from_id_salt("ec3_class")
                    .selected_text(trs(match p.class_override {
                        1..=4 => ["Class 1", "Class 2", "Class 3", "Class 4"]
                            [(p.class_override - 1) as usize],
                        _ => "Auto (Table 5.2)",
                    }))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut p.class_override, 0, tr("Auto (Table 5.2)"));
                        for k in 1..=4u8 {
                            ui.selectable_value(
                                &mut p.class_override,
                                k,
                                trs(["Class 1", "Class 2", "Class 3", "Class 4"][(k - 1) as usize]),
                            );
                        }
                    });
            });
        }
    }
    num_row(
        ui,
        "An/A net ratio",
        &mut p.net_ratio,
        1.0,
        "holes at the critical section",
    );
    theme::form_row(ui, lw, tr("Fabrication"), |ui| {
        ui.radio_value(&mut p.rolled, -1, tr("Auto"));
        ui.radio_value(&mut p.rolled, 1, tr("Rolled / hot-finished"));
        ui.radio_value(&mut p.rolled, 0, tr("Welded / cold-formed"));
    });
    theme::form_row(ui, lw, tr("Options"), |ui| {
        ui.checkbox(
            &mut p.flange_restrained,
            tr("Compression flange restrained (EC3 χLT = 1)"),
        );
        ui.checkbox(&mut p.exclude, tr("Exclude from steel design"));
    });
    sync_param(d);
}

pub(crate) fn role_list(ui: &mut egui::Ui, model: &EditModel, v: &mut Vec<u32>, id: &str) {
    egui::ScrollArea::vertical()
        .id_salt(id)
        .max_height(140.0)
        .show(ui, |ui| {
            for c in model.combinations() {
                let mut on = v.contains(&c.id.0);
                if ui.checkbox(&mut on, trs(&c.name)).changed() {
                    if on {
                        v.push(c.id.0);
                    } else {
                        v.retain(|x| *x != c.id.0);
                    }
                }
            }
        });
}

fn combinations_ui(ui: &mut egui::Ui, d: &mut SteelIntlDraft, model: &EditModel) {
    code_selector(ui, d);
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    let ec3 = d.data.intl_code() == IntlCode::Ec3;
    ui.label(theme::small(trf!(
        "Strength list shown: {} (stored separately per code; an empty EC3 list falls back to the AISC list).",
        "当前显示的承载力组合列表：{}（按规范分别保存；EC3 列表为空时回退到 AISC 列表）。",
        if ec3 { "EN 1993-1-1" } else { "ANSI/AISC 360-22" }
    )));
    ui.columns(2, |c| {
        c[0].strong(tr("Strength combinations"));
        // Strength roles are per code (ASCE 7 vs EN 1990 sets).
        let uls = if ec3 {
            &mut d.data.combos_uls_ec3
        } else {
            &mut d.data.combos_uls
        };
        role_list(&mut c[0], model, uls, "steel_intl_uls");
        c[1].strong(tr("Serviceability combinations (deflection)"));
        role_list(&mut c[1], model, &mut d.data.combos_sls, "steel_intl_sls");
    });
    ui.label(theme::small(tr(
        "Empty AISC strength list = all combinations (empty EC3 list \
         falls back to the AISC list). Empty serviceability \
         list = no deflection check. Both max and min sides of a \
         combination are checked. LRFD and ASD use different combination \
         sets (ASCE 7); EC3 combinations follow EN 1990 — combinations \
         are user-defined and are not generated or verified here.",
    )));
}

fn perform_ui(
    ui: &mut egui::Ui,
    d: &SteelIntlDraft,
    res: Option<&IntlResults>,
    perform: &mut bool,
    export: &mut bool,
    show_map: &mut bool,
    map_group: &mut Option<u8>,
) {
    ui.label(theme::small(tr(
        "AISC 360-22 (LRFD/ASD) or EN 1993-1-1 member checks at i / mid \
         / j of every steel member; governing check and combination per \
         member. Set the code and method in AISC/EC3 Design Parameters.",
    )));
    let _ = d;
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Steel Code Check (AISC/EC3)")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        ui.checkbox(show_map, tr("Steel Result Diagram (ratio map)"));
        egui::ComboBox::from_id_salt("steel_intl_mapg")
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
                "No current design result (run Steel Code Check (AISC/EC3)).",
            )));
        }
        Some(r) => {
            ui.label(trf!(
                "{} ({}) · {} member(s) checked · {} NG · {} skipped",
                "{}（{}）· 已验算 {} 个构件 · {} 个 NG · 跳过 {} 个",
                r.code_label,
                r.method_label,
                r.members.len(),
                r.n_ng(),
                r.n_skipped
            ));
            // Per-check summary.
            let mut kinds: Vec<(&str, &str, &str)> = Vec::new();
            for row in &r.rows {
                if !kinds.iter().any(|k| k.0 == row.kind) {
                    kinds.push((row.kind, row.label, row.clause));
                }
            }
            egui::Grid::new("steel_intl_sum")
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
                .id_salt("steel_intl_members")
                .max_height(220.0)
                .show(ui, |ui| {
                    egui::Grid::new("steel_intl_mem")
                        .num_columns(7)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "Member",
                                "Grade",
                                "Class",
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
                                ui.label(trs(&m.class_label));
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
    if !app.steel_intl.show_map {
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
    let ratios = r.member_ratios_for(app.steel_intl.map_group);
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
            "Steel design ({} {}): governing demand / capacity per member — {}",
            "钢结构设计（{} {}）：各构件控制需求 / 抗力 — {}",
            r.code_label,
            r.method_label,
            viewport_poc::i18n::tr(
                app.steel_intl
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
    let data = &model.loads().steel_intl;
    let header = [
        "Member", "Section", "Code", "Grade", "Kx", "Ky", "l0x", "l0y", "Lb", "Cb", "C1", "Cm",
        "Curve y", "Curve z", "Class", "An/A", "U", "Exclude",
    ]
    .map(s)
    .to_vec();
    let curve = |v: i8| match v {
        0 => "a0",
        1 => "a",
        2 => "b",
        3 => "c",
        4 => "d",
        _ => "auto",
    };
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
            let grade = match member_section(model, m) {
                Some((sec, _)) => resolve_grade(model, data, m, sec.dims.t_max())
                    .map_or_else(|| "—".into(), |g| g.grade_name),
                None => "—".into(),
            };
            vec![
                m.id.0.to_string(),
                sec_name,
                data.intl_code().label().into(),
                grade,
                fmt_num(p.kx),
                fmt_num(p.ky),
                fmt_num(if p.l0x > 0.0 { p.l0x } else { p.kx * len }),
                fmt_num(if p.l0y > 0.0 { p.l0y } else { p.ky * len }),
                fmt_num(if p.lb > 0.0 { p.lb } else { len }),
                if p.cb > 0.0 {
                    fmt_num(p.cb)
                } else {
                    "auto".into()
                },
                if p.c1 > 0.0 {
                    fmt_num(p.c1)
                } else {
                    "auto".into()
                },
                if p.cm > 0.0 {
                    fmt_num(p.cm)
                } else {
                    "auto".into()
                },
                curve(p.curve_major).into(),
                curve(p.curve_minor).into(),
                if p.class_override > 0 {
                    p.class_override.to_string()
                } else {
                    "auto".into()
                },
                fmt_num(p.net_ratio),
                fmt_num(p.u_shear_lag),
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
                "(no current AISC/EC3 steel design result — Design › Steel Design › Steel Code Check (AISC/EC3))",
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

/// `NX_STEEL_INTL_DEMO=<scenario>` (debug builds only): `params`,
/// `params-ec3`, `material`, `member`, `combos`, `results`,
/// `results-ec3`, `map`, `map-ec3`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_STEEL_INTL_DEMO") else {
        return;
    };
    let mut model = viewport_poc::steel_intl_design::steel_intl_demo_frame();
    if scenario.ends_with("-ec3") {
        model
            .edit_loads(|l| l.steel_intl.code = 1)
            .expect("demo edit");
    }
    app.project
        .load_model("Steel AISC/EC3 demo frame".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.steel_intl.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_steel_intl_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" | "params-ec3" => {
            app.table_kind = TableKind::SteelIntlDesign;
            app.open_steel_intl_tool(SteelIntlTool::Parameters);
        }
        "material" => {
            app.table_kind = TableKind::SteelIntlDesign;
            app.open_steel_intl_tool(SteelIntlTool::Material);
        }
        "member" => {
            app.table_kind = TableKind::SteelIntlDesign;
            app.open_steel_intl_tool(SteelIntlTool::MemberParams);
        }
        "combos" | "combos-ec3" => {
            app.table_kind = TableKind::Combination;
            app.open_steel_intl_tool(SteelIntlTool::Combinations);
        }
        "results" | "results-ec3" => {
            run(app);
            app.table_kind = TableKind::SteelIntlResult;
            app.open_steel_intl_tool(SteelIntlTool::Perform);
        }
        "map" | "map-ec3" => {
            run(app);
            app.steel_intl.show_map = true;
            app.table_kind = TableKind::SteelIntlResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in SteelIntlTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::steel_intl_design::steel_intl_demo_frame();
        let (h, rows) = model_rows(&m);
        assert_eq!(rows.len(), 21);
        assert!(rows.iter().all(|r| r.len() == h.len()));
        assert!(rows.iter().all(|r| r[3] == "A992"));
        for r in AiscCoeff::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
        for r in Ec3Coeff::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
    }

    /// Every literal passed to `tr` here, and every tool label, has a
    /// Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("steel_intl.rs");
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
        for t in SteelIntlTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }
}
