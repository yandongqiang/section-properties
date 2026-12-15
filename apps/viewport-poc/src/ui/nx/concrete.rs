//! Civil NX *Design › RC Design* (GB 50010-2010, 2015 edition;
//! legacy-rewrite round 2): design parameters, Modify Concrete
//! Materials, member parameters (section data + rebar input for
//! checking / design), design combinations and Concrete Code
//! Check / Design with the ratio colour map and result table.
//!
//! Input lives in `LoadsData::concrete`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).
//! Every code-derived value has its code default, a Reset button and
//! its verification status (hover = source).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::gb50010::{self as gb, CheckKind, Coefficients};
use design_codes::time_dependent::{ParamInfo, VerificationStatus};
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::concrete_design::{
    ConcreteDesignData, ConcreteResults, GradeOverride, MemberDesignParam, resolve_materials,
    section_of,
};
use viewport_poc::edit_model::EditModel;

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// RC design tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConcreteTool {
    Parameters,
    Material,
    MemberParams,
    Combinations,
    Perform,
}

impl ConcreteTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [ConcreteTool; 5] = [
        ConcreteTool::Parameters,
        ConcreteTool::Material,
        ConcreteTool::MemberParams,
        ConcreteTool::Combinations,
        ConcreteTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            ConcreteTool::Parameters => "Concrete Design Parameters",
            ConcreteTool::Material => "Modify Concrete Materials",
            ConcreteTool::MemberParams => "Concrete Member Parameters",
            ConcreteTool::Combinations => "Concrete Design Combinations",
            ConcreteTool::Perform => "Concrete Code Check",
        }
    }
}

/// Dialog draft.
#[derive(Debug, Clone)]
pub struct ConcreteDraft {
    pub tool: ConcreteTool,
    pub data: ConcreteDesignData,
    pub member: u32,
    pub param: MemberDesignParam,
    pub material: usize,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct ConcreteState {
    pub draft: Option<ConcreteDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, ConcreteResults)>,
    pub show_map: bool,
    pub report: Option<String>,
    pub map_group: Option<u8>,
    /// "Write to member parameters" confirmation is showing.
    pub confirm_write_as: bool,
    /// Outcome of the last write (shown in the Perform dialog; the
    /// write itself invalidates the design result).
    pub last_write: Option<String>,
}

/// Map groups (= `CheckKind::group`).
pub(crate) const MAP_GROUPS: [&str; 6] = [
    "Flexure",
    "Axial / eccentric compression",
    "Axial / eccentric tension",
    "Shear / torsion",
    "Crack width / deflection",
    "Minimum reinforcement / detailing",
];

fn status_text(s: VerificationStatus) -> &'static str {
    match s {
        VerificationStatus::Verified => "verified",
        VerificationStatus::VerifiedSecondary => "verified (secondary)",
        VerificationStatus::Partial => "partial",
        VerificationStatus::Unverified => "unverified",
    }
}

fn prov(ui: &mut egui::Ui, r: Option<&ParamInfo>) {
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

fn reset(ui: &mut egui::Ui, differs: bool) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr("Reset to the code value"))
        .clicked()
}

/// English grid labels (provenance labels are Chinese; hover shows
/// the Chinese label and source).
fn en_label(key: &str) -> &str {
    match key {
        "gamma0" => "γ0 structural importance factor, class II (§3.3.2)",
        "eps_cu_base" => "εcu base, ≤ C50 (§6.2.1)",
        "eps_cu_slope" => "εcu reduction per MPa above C50 (§6.2.1)",
        "ea_min_mm" => "ea minimum additional eccentricity, mm (§6.2.5)",
        "ea_div" => "ea = h / n divisor (§6.2.5)",
        "cm_a" => "Cm = a + b·M1/M2, a (§6.2.4)",
        "cm_b" => "Cm coefficient b (§6.2.4)",
        "eta_ns_den" => "ηns denominator 1300 (§6.2.4)",
        "zeta_c_k" => "ζc = k·fc·A/N (§6.2.4)",
        "axial_comp_factor" => "Axial compression factor 0.9φ (§6.2.15)",
        "alpha_cv_flex" => "αcv shear, ordinary flexural members (§6.3.4)",
        "shear_conc_ecc" => "Eccentric shear concrete term 1.75/(λ+1) (§6.3.12)",
        "shear_n_comp" => "Eccentric-compression shear +k·N (§6.3.12)",
        "shear_n_tens" => "Eccentric-tension shear −k·N (§6.3.14)",
        "shear_section_4" => "Section limit k, hw/b ≤ 4 (§6.3.1)",
        "shear_section_6" => "Section limit k, hw/b ≥ 6 (§6.3.1)",
        "torsion_conc" => "Torsion concrete term 0.35·ft·Wt (§6.4.4)",
        "torsion_steel" => "Torsion steel term 1.2·√ζ (§6.4.4)",
        "zeta_min" => "ζ lower bound (§6.4.4)",
        "zeta_max" => "ζ upper bound (§6.4.4)",
        "crack_alpha_flex" => "αcr crack factor, flexure/ecc. compression (§7.1.2)",
        "crack_alpha_axial" => "αcr crack factor, axial tension (§7.1.2)",
        "crack_alpha_ecc_tens" => "αcr crack factor, eccentric tension (§7.1.2)",
        "crack_psi_a" => "ψ = a − b·ftk/(ρte·σs), a (§7.1.2)",
        "crack_psi_b" => "ψ coefficient b (§7.1.2)",
        "w_lim" => "wlim crack width limit, mm (Table 3.4.5)",
        "bs_a" => "Bs denominator 1.15ψ (§7.2.3)",
        "bs_b" => "Bs denominator constant 0.2 (§7.2.3)",
        "bs_c" => "Bs denominator 6αEρ term (§7.2.3)",
        "bs_d" => "Bs flange term 3.5γf′ (§7.2.3)",
        "theta_a" => "θ long-term factor, ρ′ = 0 (§7.2.5)",
        "theta_b" => "θ reduction at ρ′ = ρ (§7.2.5)",
        "defl_limit_den" => "Deflection limit L/n (Table 3.4.3)",
        "rho_min_tens_base" => "ρmin tension base 0.20% (§8.5.1)",
        "rho_min_tens_k" => "ρmin tension 45·ft/fy (§8.5.1)",
        "rho_min_comp_side" => "ρmin compression, one side (§8.5.1)",
        "rho_min_comp_total_300" => "ρmin compression total, 300 MPa grade (§8.5.1)",
        "rho_min_comp_total_400" => "ρmin compression total, 400 MPa grade (§8.5.1)",
        "rho_min_comp_total_500" => "ρmin compression total, 500 MPa grade (§8.5.1)",
        "rho_max_comp" => "ρmax compression total (§8.5.1)",
        "rho_sv_min_k" => "ρsv,min = k·ft/fyv (§9.2.9)",
        "cover_min" => "Minimum cover, beam/column, mm (Table 8.2.1)",
        "lambda_limit_l0b" => "Column slenderness limit l0/b",
        "biaxial_alpha" => "Biaxial contour exponent α (§6.2.21, partial)",
        k => k,
    }
}

impl ViewportApp {
    pub(crate) fn open_concrete_tool(&mut self, tool: ConcreteTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().concrete.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let param = data.param_for(member);
        self.concrete.draft = Some(ConcreteDraft {
            tool,
            data,
            member,
            param,
            material: 0,
            error: None,
        });
    }

    pub(crate) fn perform_concrete_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::concrete_design::run(model, an)?;
        let n = r.n_ng();
        self.concrete.results = Some((model.revision(), r));
        Ok(n)
    }

    /// Write the current design-mode required As / As' into the
    /// member parameters: one undo step, marks the project dirty
    /// (via `commit_prop`).  Explicit user action only — design
    /// itself never writes back.  Returns the outcome, or `None`
    /// when there is no current result / nothing was written.
    pub(crate) fn write_concrete_required_as(
        &mut self,
    ) -> Option<viewport_poc::concrete_design::WriteAsOutcome> {
        let results = current_results(self)?.clone();
        let mut outcome = viewport_poc::concrete_design::WriteAsOutcome::default();
        let label = trf!(
            "Write required As to member parameters",
            "将所需 As 写入构件参数"
        );
        let committed = self.commit_prop(label, |m| {
            m.edit_loads(|l| {
                outcome =
                    viewport_poc::concrete_design::apply_required_as(&mut l.concrete, &results);
            })
        });
        if !committed || outcome.written == 0 {
            return None;
        }
        let note = trf!(
            "Wrote required As / As' to {} member(s) ({} insufficient, {} not in design mode skipped). One undo step (Ctrl+Z restores).",
            "已将所需 As / As' 写入 {} 个构件（跳过 {} 个截面不足、{} 个非设计模式）。一步撤销（Ctrl+Z 恢复）。",
            outcome.written,
            outcome.skipped_insufficient,
            outcome.skipped_not_design
        );
        self.messages.push(AppMessage::info(note.clone()));
        self.concrete.last_write = Some(note);
        Some(outcome)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&ConcreteResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.concrete
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.concrete.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export, mut write_as) =
        (false, false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.concrete.show_map;
    let mut map_group = app.concrete.map_group;
    let mut confirm_write = app.concrete.confirm_write_as;
    let last_write = app.concrete.last_write.clone();
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_concrete", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.concrete.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != ConcreteTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_concrete", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                ConcreteTool::Parameters => parameters_ui(ui, &mut d),
                ConcreteTool::Material => material_ui(ui, &mut d, model),
                ConcreteTool::MemberParams => member_ui(ui, &mut d, model, &sel_members),
                ConcreteTool::Combinations => combinations_ui(ui, &mut d, model),
                ConcreteTool::Perform => perform_ui(
                    ui,
                    &d,
                    res.as_ref(),
                    &mut perform,
                    &mut export,
                    &mut show_map,
                    &mut map_group,
                    &mut confirm_write,
                    &mut write_as,
                    last_write.as_deref(),
                ),
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );
    app.concrete.show_map = show_map;
    app.concrete.map_group = map_group;
    app.concrete.confirm_write_as = confirm_write;
    if write_as {
        app.concrete.confirm_write_as = false;
        if app.write_concrete_required_as().is_none() {
            d.error = Some(trf!(
                "Nothing written (no design-mode required As in the current result)",
                "未写入任何内容（当前结果中没有设计模式的所需 As）"
            ));
        } else {
            d.error = None;
            // The draft predates the write; refresh it so a later
            // Apply cannot silently revert the written As.
            if let Some(m) = app.project.model.as_ref() {
                d.data = m.loads().concrete.clone();
                d.param = d.data.param_for(d.member);
            }
        }
    }
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.concrete = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::ConcreteDesign);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().concrete);
        let path = std::env::temp_dir().join("concrete_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.concrete.report = Some(path.display().to_string());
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
        app.concrete.draft = Some(d);
    }
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut ConcreteDraft) {
    ui.label(theme::small(tr(
        "GB 50010-2010 (2015 edition) RC member checks: flexure, axial / \
         eccentric compression and tension, shear, torsion, crack width \
         and deflection. Values marked partial (Table 3.4.5 / 3.4.3 / \
         8.2.1 / 8.5.1 bodies, αcr, εcu slope) should be re-checked \
         against the printed standard. Biaxial eccentric compression, \
         spiral confinement, shear–torsion interaction, punching, \
         fatigue and seismic detailing are not modelled.",
    )));
    let rows = Coefficients::provenance();
    egui::Grid::new("concrete_coeff")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            for (k, v) in d.data.coeff.fields_mut() {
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
    for (label, grades) in [
        ("Default rebar grade", &mut d.data.rebar),
        ("Default stirrup grade", &mut d.data.stirrup_grade),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            egui::ComboBox::from_id_salt(label)
                .selected_text(trs(grades.clone()))
                .show_ui(ui, |ui| {
                    for g in gb::rebar_grades() {
                        ui.selectable_value(grades, g.name.to_string(), trs(g.name));
                    }
                });
        });
    }
    let def = ConcreteDesignData::default();
    for (label, v, dv, range) in [
        (
            "Default cover (mm)",
            &mut d.data.cover,
            def.cover,
            0.0..=100.0,
        ),
        (
            "Default bar diameter (mm)",
            &mut d.data.bar_dia,
            def.bar_dia,
            6.0..=50.0,
        ),
        (
            "Default stirrup diameter (mm)",
            &mut d.data.stirrup_dia,
            def.stirrup_dia,
            4.0..=20.0,
        ),
        (
            "Default stirrup spacing (mm)",
            &mut d.data.stirrup_spacing,
            def.stirrup_spacing,
            25.0..=1000.0,
        ),
        (
            "Default reinforcement ratio",
            &mut d.data.default_rho,
            def.default_rho,
            0.0..=0.08,
        ),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(0.01).range(range));
            if reset(ui, *v != dv) {
                *v = dv;
            }
        });
    }
    theme::form_row(ui, lw, tr("Default stirrup legs"), |ui| {
        ui.add(egui::DragValue::new(&mut d.data.stirrup_legs).range(1..=8));
        if reset(ui, d.data.stirrup_legs != def.stirrup_legs) {
            d.data.stirrup_legs = def.stirrup_legs;
        }
    });
    theme::form_row(ui, lw, tr("Mode"), |ui| {
        ui.radio_value(
            &mut d.data.design_mode,
            false,
            tr("Check given reinforcement"),
        );
        ui.radio_value(
            &mut d.data.design_mode,
            true,
            tr("Design required reinforcement"),
        );
        ui.checkbox(&mut d.data.symmetric, tr("Symmetric reinforcement"));
    });
}

fn material_ui(ui: &mut egui::Ui, d: &mut ConcreteDraft, model: &EditModel) {
    let mats = model.materials();
    if mats.is_empty() {
        ui.label(theme::small(tr("No materials in the model.")));
        return;
    }
    d.material = d.material.min(mats.len() - 1);
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Material"), |ui| {
        egui::ComboBox::from_id_salt("concrete_mat")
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
        d.data.grades.push(GradeOverride {
            material: mid,
            ..Default::default()
        });
    }
    let ov = d
        .data
        .grades
        .iter_mut()
        .find(|g| g.material == mid)
        .expect("pushed");
    theme::form_row(ui, lw, tr("Concrete grade"), |ui| {
        egui::ComboBox::from_id_salt("concrete_grade")
            .selected_text(trs(if ov.grade.is_empty() {
                tr("From material").to_string()
            } else {
                ov.grade.clone()
            }))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut ov.grade, String::new(), tr("From material"));
                for g in gb::concrete_grades() {
                    ui.selectable_value(&mut ov.grade, g.name.to_string(), trs(g.name));
                }
            });
    });
    for (label, v) in [
        ("fc override (MPa, 0 = table)", &mut ov.fc),
        ("ft override (MPa, 0 = table)", &mut ov.ft),
        ("ftk override (MPa, 0 = table)", &mut ov.ftk),
        ("Ec override (MPa, 0 = table)", &mut ov.ec),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(1.0).range(0.0..=100000.0));
            if reset(ui, *v != 0.0) {
                *v = 0.0;
            }
        });
    }
    ui.separator();
    ui.strong(tr("Table 4.1.4 / 4.1.5 design values (MPa)"));
    egui::Grid::new("concrete_grades")
        .num_columns(7)
        .striped(true)
        .show(ui, |ui| {
            for h in ["Grade", "fck", "ftk", "fc", "ft", "Ec (×10⁴)", "Status"] {
                ui.strong(tr(h));
            }
            ui.end_row();
            for g in gb::concrete_grades() {
                ui.label(trs(g.name));
                for v in [g.fck, g.ftk, g.fc, g.ft, g.ec / 1e4] {
                    ui.label(trs(fmt_num(v)));
                }
                ui.label(theme::small(status_text(g.status)));
                ui.end_row();
            }
        });
    ui.strong(tr("Table 4.2.3 rebar design values (MPa)"));
    egui::Grid::new("rebar_grades")
        .num_columns(5)
        .striped(true)
        .show(ui, |ui| {
            for h in ["Grade", "fyk", "fy", "fy′", "Status"] {
                ui.strong(tr(h));
            }
            ui.end_row();
            for g in gb::rebar_grades() {
                ui.label(trs(g.name));
                for v in [g.fyk, g.fy, g.fy_c] {
                    ui.label(trs(fmt_num(v)));
                }
                ui.label(theme::small(status_text(g.status)));
                ui.end_row();
            }
        });
}

fn sync_param(d: &mut ConcreteDraft) {
    d.param.member = d.member;
    d.data.members.retain(|p| p.member != d.member);
    if !d.param.is_default() {
        d.data.members.push(d.param.clone());
    }
}

fn member_ui(ui: &mut egui::Ui, d: &mut ConcreteDraft, model: &EditModel, sel: &[u32]) {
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
        egui::ComboBox::from_id_salt("concrete_member")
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
        match section_of(model, m, &d.param) {
            Some(sec) => {
                let res = resolve_materials(model, &d.data, m, &d.param);
                let (grade, fc, ft) = res
                    .as_ref()
                    .map(|r| (r.concrete.clone(), r.mat.fc, r.mat.ft))
                    .unwrap_or_else(|| ("—".into(), 0.0, 0.0));
                ui.label(theme::small(trf!(
                    "{} {:.0}×{:.0} mm · {} · fc = {} MPa · ft = {} MPa · L = {} m",
                    "{} {:.0}×{:.0} mm · {} · fc = {} MPa · ft = {} MPa · L = {} m",
                    tr(sec.kind.label()),
                    sec.b,
                    sec.h,
                    grade,
                    fmt_num(fc),
                    fmt_num(ft),
                    fmt_num(len)
                )));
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
    num_row(ui, "Kx (in-plane)", &mut p.kx, d.data.default_kx, "");
    num_row(ui, "Ky (out-of-plane)", &mut p.ky, d.data.default_ky, "");
    theme::form_row(ui, lw, tr("Effective-length source"), |ui| {
        ui.radio_value(&mut p.k_source, 0, tr("Manual K"));
        ui.radio_value(&mut p.k_source, 1, tr("Frame K"));
    });
    theme::form_row(ui, lw, tr("Frame type"), |ui| {
        ui.radio_value(&mut p.braced, -1, tr("Inherit"));
        ui.radio_value(&mut p.braced, 1, tr("Braced"));
        ui.radio_value(&mut p.braced, 0, tr("Unbraced"));
    });
    num_row(
        ui,
        "As side per face (mm², 0 = bottom/top mean)",
        &mut p.as_side,
        0.0,
        "biaxial contour (§6.2.21, partial)",
    );
    num_row(
        ui,
        "l0x (m, 0 = Kx·L)",
        &mut p.l0x,
        0.0,
        "effective length, strong axis",
    );
    num_row(
        ui,
        "l0y (m, 0 = Ky·L)",
        &mut p.l0y,
        0.0,
        "effective length, weak axis",
    );
    theme::form_row(ui, lw, tr("Section type"), |ui| {
        egui::ComboBox::from_id_salt("concrete_seckind")
            .selected_text(trs([
                "Auto (from section)",
                "Rectangular",
                "T-section",
                "I-section",
                "Circular",
            ][p.section_kind.min(4) as usize]))
            .show_ui(ui, |ui| {
                for (k, n) in [
                    "Auto (from section)",
                    "Rectangular",
                    "T-section",
                    "I-section",
                    "Circular",
                ]
                .iter()
                .enumerate()
                {
                    ui.selectable_value(&mut p.section_kind, k as u8, trs(*n));
                }
            });
    });
    num_row(ui, "b override (m, 0 = section)", &mut p.sec_b, 0.0, "");
    num_row(ui, "h override (m, 0 = section)", &mut p.sec_h, 0.0, "");
    num_row(
        ui,
        "bf′ override (m, 0 = section)",
        &mut p.sec_bf,
        0.0,
        "compression flange width",
    );
    num_row(
        ui,
        "hf′ override (m, 0 = section)",
        &mut p.sec_hf,
        0.0,
        "compression flange thickness",
    );
    num_row(
        ui,
        "As bottom (mm², 0 = default ratio)",
        &mut p.as_bot,
        0.0,
        "",
    );
    num_row(
        ui,
        "As′ top (mm², 0 = default ratio)",
        &mut p.as_top,
        0.0,
        "",
    );
    num_row(ui, "Av/s (mm²/mm, 0 = from stirrups)", &mut p.av_s, 0.0, "");
    num_row(
        ui,
        "Stirrup diameter (mm, 0 = default)",
        &mut p.stirrup_dia,
        0.0,
        "",
    );
    theme::form_row(ui, lw, tr("Stirrup legs (0 = default)"), |ui| {
        ui.add(egui::DragValue::new(&mut p.stirrup_legs).range(0..=8));
        if reset(ui, p.stirrup_legs != 0) {
            p.stirrup_legs = 0;
        }
    });
    num_row(
        ui,
        "Stirrup spacing (mm, 0 = default)",
        &mut p.stirrup_spacing,
        0.0,
        "",
    );
    num_row(ui, "Cover (mm, 0 = default)", &mut p.cover, 0.0, "");
    num_row(
        ui,
        "Bar diameter (mm, 0 = default)",
        &mut p.bar_dia,
        0.0,
        "",
    );
    num_row(
        ui,
        "a_s (mm, 0 = cover + stirrup + dia/2)",
        &mut p.a_s,
        0.0,
        "",
    );
    for (label, cur) in [
        ("Rebar grade", &mut p.rebar),
        ("Stirrup grade", &mut p.stirrup_grade),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            egui::ComboBox::from_id_salt(label)
                .selected_text(trs(if cur.is_empty() {
                    tr("Model default").to_string()
                } else {
                    cur.clone()
                }))
                .show_ui(ui, |ui| {
                    ui.selectable_value(cur, String::new(), tr("Model default"));
                    for g in gb::rebar_grades() {
                        ui.selectable_value(cur, g.name.to_string(), trs(g.name));
                    }
                });
        });
    }
    theme::form_row(ui, lw, tr("Mode"), |ui| {
        ui.radio_value(&mut p.design_mode, -1, tr("Model default"));
        ui.radio_value(&mut p.design_mode, 0, tr("Check"));
        ui.radio_value(&mut p.design_mode, 1, tr("Design"));
    });
    theme::form_row(ui, lw, tr("Options"), |ui| {
        ui.checkbox(
            &mut p.concentrated_shear,
            tr("Concentrated-load shear αcv (§6.3.4)"),
        );
        ui.checkbox(&mut p.exclude, tr("Exclude from RC design"));
    });
    sync_param(d);
}

fn role_list(ui: &mut egui::Ui, model: &EditModel, v: &mut Vec<u32>, id: &str) {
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

fn combinations_ui(ui: &mut egui::Ui, d: &mut ConcreteDraft, model: &EditModel) {
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.columns(3, |c| {
        c[0].strong(tr("ULS combinations (strength)"));
        role_list(&mut c[0], model, &mut d.data.combos_uls, "concrete_uls");
        c[1].strong(tr("Quasi-permanent (crack / deflection)"));
        role_list(&mut c[1], model, &mut d.data.combos_quasi, "concrete_quasi");
        c[2].strong(tr("Standard (Mk, long-term stiffness)"));
        role_list(&mut c[2], model, &mut d.data.combos_std, "concrete_std");
    });
    ui.label(theme::small(tr(
        "Empty ULS list = all combinations. Empty quasi-permanent list = \
         no crack / deflection check. Empty standard list = Mk from the \
         quasi-permanent combination. Both max and min sides are checked.",
    )));
}

#[allow(clippy::too_many_arguments)]
fn perform_ui(
    ui: &mut egui::Ui,
    d: &ConcreteDraft,
    res: Option<&ConcreteResults>,
    perform: &mut bool,
    export: &mut bool,
    show_map: &mut bool,
    map_group: &mut Option<u8>,
    confirm_write: &mut bool,
    write_as: &mut bool,
    last_write: Option<&str>,
) {
    ui.label(theme::small(tr(
        "GB 50010-2010 (2015 edition): flexure 6.2.10/6.2.11, axial \
         compression 6.2.15 (φ), eccentric compression 6.2.17 with \
         Cm·ηns and ea, axial/eccentric tension 6.2.22/6.2.23, shear \
         6.3 with section limit 6.3.1, torsion 6.4.4, crack width \
         7.1.2, deflection 7.2, minimum reinforcement 8.5.1. Checked \
         at i / mid / j of every RC member.",
    )));
    let _ = d;
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Concrete Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        // Explicit write-back of design-mode required As; design
        // itself never modifies member parameters.
        let writable = res.is_some_and(|r| {
            r.members.iter().any(|m| {
                m.design_mode
                    && !m.required.insufficient
                    && (m.required.as_bot > 0.0 || m.required.as_top > 0.0)
            })
        });
        if ui
            .add_enabled(
                writable,
                egui::Button::new(tr("Write to member parameters")),
            )
            .on_hover_text(tr(
                "Write design-mode required As / As' into the member parameters (asks first)",
            ))
            .clicked()
        {
            *confirm_write = true;
        }
        ui.checkbox(show_map, tr("RC Result Diagram (ratio map)"));
        egui::ComboBox::from_id_salt("concrete_mapg")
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
    if *confirm_write {
        ui.separator();
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("This overwrites the hand-entered As / As' of every design-mode member with the required areas from the current result. Check-mode and insufficient-section members are skipped; stirrup Av/s is not written. One undo step (Ctrl+Z restores)."),
        );
        ui.horizontal_wrapped(|ui| {
            if ui.button(tr("Confirm write")).clicked() {
                *write_as = true;
                *confirm_write = false;
            }
            if ui.button(tr("Cancel")).clicked() {
                *confirm_write = false;
            }
        });
        ui.separator();
    }
    if let Some(note) = last_write {
        ui.label(theme::small(trs(note)));
    }
    match res {
        None => {
            ui.label(theme::small(tr(
                "No current design result (run Concrete Code Check).",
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
            egui::Grid::new("concrete_sum")
                .num_columns(5)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Check", "Clause", "Rows", "NG", "Max ratio"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for k in CheckKind::ALL {
                        let rows: Vec<_> = r.rows.iter().filter(|x| x.kind == k).collect();
                        if rows.is_empty() {
                            continue;
                        }
                        let ng = rows.iter().filter(|x| !x.ok()).count();
                        let mx = rows.iter().map(|x| x.ratio).fold(0.0f64, f64::max);
                        ui.label(trs(k.label()));
                        ui.label(trs(k.clause()));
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
                .id_salt("concrete_members")
                .max_height(220.0)
                .show(ui, |ui| {
                    egui::Grid::new("concrete_mem")
                        .num_columns(8)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "Member",
                                "Concrete",
                                "Section",
                                "Governing check",
                                "Ratio",
                                "Combination",
                                "As req (mm²)",
                                "Result",
                            ] {
                                ui.strong(tr(h));
                            }
                            ui.end_row();
                            for m in &r.members {
                                ui.label(trs(m.member.to_string()));
                                ui.label(trs(&m.concrete));
                                ui.label(trs(&m.section));
                                ui.label(trs(m.governing.map_or("—", |k| k.label())));
                                let t = egui::RichText::new(trs(format!("{:.3}", m.ratio)));
                                ui.label(trs(if m.ratio > 1.0 {
                                    t.color(egui::Color32::from_rgb(230, 80, 60))
                                } else {
                                    t
                                }));
                                ui.label(trs(&m.combo));
                                ui.label(trs(format!(
                                    "{:.0}/{:.0}",
                                    m.required.as_bot, m.required.as_top
                                )));
                                ui.label(trs(if m.ratio <= 1.0 { "OK" } else { "NG" }));
                                ui.end_row();
                            }
                        });
                });
            for w in &r.warnings {
                ui.label(theme::small(format!("⚠ {}", tr(w))));
            }
            let mut seen: Vec<&str> = Vec::new();
            for m in &r.members {
                for w in &m.warnings {
                    if !seen.contains(&w.as_str()) {
                        seen.push(w.as_str());
                        ui.label(theme::small(format!("⚠ {}", tr(w))));
                    }
                }
            }
        }
    }
}

// ── Viewport overlay: ratio colour map ─────────────────────────────────

pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    if !app.concrete.show_map {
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
    let ratios = r.member_ratios_for(app.concrete.map_group);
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
    let y0 = rect.top() + 64.0;
    painter.text(
        egui::pos2(x0, y0),
        egui::Align2::LEFT_TOP,
        trf!(
            "RC design: governing demand / capacity per member — {} (GB 50010-2010)",
            "混凝土设计：各构件控制需求 / 抗力 — {} (GB 50010-2010)",
            viewport_poc::i18n::tr(
                app.concrete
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
    let data = &model.loads().concrete;
    let header = [
        "Member",
        "Section",
        "Concrete",
        "Rebar",
        "b×h (mm)",
        "As bot",
        "As top",
        "Av/s",
        "Cover",
        "l0x",
        "l0y",
        "Check/Design",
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
            let (grade, rebar, dims, as_bot, as_top, av_s) = match section_of(model, m, &p) {
                Some(sec) => {
                    let par = viewport_poc::concrete_design::member_params(data, &p, &sec, len);
                    let res = resolve_materials(model, data, m, &p);
                    (
                        res.as_ref().map_or("—".into(), |r| r.concrete.clone()),
                        res.as_ref().map_or("—".into(), |r| r.rebar.clone()),
                        format!("{:.0}×{:.0}", sec.b, sec.h),
                        fmt_num(par.as_bot),
                        fmt_num(par.as_top),
                        fmt_num(par.av_s),
                    )
                }
                None => (
                    "—".into(),
                    "—".into(),
                    "—".into(),
                    "—".into(),
                    "—".into(),
                    "—".into(),
                ),
            };
            vec![
                m.id.0.to_string(),
                sec_name,
                grade,
                rebar,
                dims,
                as_bot,
                as_top,
                av_s,
                fmt_num(if p.cover > 0.0 { p.cover } else { data.cover }),
                fmt_num(if p.l0x > 0.0 { p.l0x } else { p.kx * len }),
                fmt_num(if p.l0y > 0.0 { p.l0y } else { p.ky * len }),
                match p.design_mode {
                    1 => "design".into(),
                    0 => "check".into(),
                    _ => {
                        if data.design_mode {
                            "design".into()
                        } else {
                            "check".into()
                        }
                    }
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
                "(no current RC design result — Design › RC Design › Concrete Code Check)",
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
                viewport_poc::i18n::tr(x.kind.label()).to_string(),
                x.kind.clause().into(),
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

/// `NX_CONCRETE_DEMO=<scenario>`: `params`, `material`, `member`,
/// `combos`, `results`, `map`, `write-as` (design mode + write-back
/// confirmation showing).
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_CONCRETE_DEMO") else {
        return;
    };
    let mut model = viewport_poc::concrete_design::concrete_demo_frame();
    if scenario == "write-as" {
        model
            .edit_loads(|l| l.concrete.design_mode = true)
            .expect("demo edit");
    }
    app.project.load_model("RC demo frame".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.concrete.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_concrete_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::ConcreteDesign;
            app.open_concrete_tool(ConcreteTool::Parameters);
        }
        "material" => {
            app.table_kind = TableKind::ConcreteDesign;
            app.open_concrete_tool(ConcreteTool::Material);
        }
        "member" => {
            app.table_kind = TableKind::ConcreteDesign;
            app.open_concrete_tool(ConcreteTool::MemberParams);
        }
        "combos" => {
            app.table_kind = TableKind::Combination;
            app.open_concrete_tool(ConcreteTool::Combinations);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::ConcreteResult;
            app.open_concrete_tool(ConcreteTool::Perform);
        }
        "write-as" => {
            run(app);
            app.table_kind = TableKind::ConcreteResult;
            app.open_concrete_tool(ConcreteTool::Perform);
            app.concrete.confirm_write_as = true;
        }
        "map" => {
            run(app);
            app.concrete.show_map = true;
            app.table_kind = TableKind::ConcreteResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in ConcreteTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::concrete_design::concrete_demo_frame();
        let (h, rows) = model_rows(&m);
        assert_eq!(rows.len(), 21);
        assert!(rows.iter().all(|r| r.len() == h.len()));
        for r in Coefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
    }

    /// Every literal passed to `tr` here, and every tool label, has a
    /// Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("concrete.rs");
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
        for t in ConcreteTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }

    /// Write-back applies required As as ONE undo step, marks dirty,
    /// and undo restores the hand-entered values.
    #[test]
    fn write_required_as_is_one_undo_step() {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-concrete-test-settings.json"),
            None,
        );
        let mut model = viewport_poc::concrete_design::concrete_demo_frame();
        model.edit_loads(|l| l.concrete.design_mode = true).unwrap();
        app.project.load_model("RC demo".into(), model);
        app.history.clear();
        app.rebuild_scene();
        app.perform_concrete_design().unwrap();
        let required: Vec<(u32, f64, f64)> = current_results(&app)
            .unwrap()
            .members
            .iter()
            .map(|m| (m.member, m.required.as_bot, m.required.as_top))
            .collect();
        assert!(!required.is_empty());
        let fp_before = app.project.model.as_ref().unwrap().fingerprint();
        app.saved_fingerprint = Some(fp_before);
        assert!(!app.is_dirty());
        let outcome = app.write_concrete_required_as().expect("write outcome");
        assert_eq!(outcome.written, required.len());
        assert!(app.is_dirty(), "write must mark the project dirty");
        assert!(app.concrete.last_write.is_some());
        let data = &app.project.model.as_ref().unwrap().loads().concrete;
        for (member, as_bot, as_top) in &required {
            let p = data.param_for(*member);
            if *as_bot > 0.0 {
                assert_eq!(p.as_bot, *as_bot, "member {member}");
            }
            if *as_top > 0.0 {
                assert_eq!(p.as_top, *as_top, "member {member}");
            }
        }
        // One undo restores the pre-write model exactly.
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp_before);
        assert!(!app.history.can_undo(), "write was a single undo step");
    }
}
