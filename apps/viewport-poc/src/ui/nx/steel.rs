//! Civil NX *Design › Steel Design* (GB 50017-2017, legacy-rewrite
//! round 1): Design Code parameters, Modify Steel Material, member
//! design parameters (unbraced length / effective length factor /
//! equivalent moment factor / member type), design combinations and
//! Steel Code Check with the ratio colour map and result table.
//!
//! Input lives in `LoadsData::steel`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).
//! Every code-derived value has its code default, a Reset button and its
//! verification status (hover = source).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::gb50017::{self as gb, CheckKind, Coefficients};
use design_codes::time_dependent::{ParamInfo, VerificationStatus};
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::edit_model::EditModel;
use viewport_poc::steel_design::{
    GradeOverride, MemberDesignParam, SteelDesignData, SteelResults, resolve_grade, section_props,
};

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Steel tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SteelTool {
    Parameters,
    Material,
    MemberParams,
    Combinations,
    Perform,
}

impl SteelTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [SteelTool; 5] = [
        SteelTool::Parameters,
        SteelTool::Material,
        SteelTool::MemberParams,
        SteelTool::Combinations,
        SteelTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            SteelTool::Parameters => "Steel Design Parameters",
            SteelTool::Material => "Modify Steel Material",
            SteelTool::MemberParams => "Steel Member Parameters",
            SteelTool::Combinations => "Steel Design Combinations",
            SteelTool::Perform => "Steel Code Check",
        }
    }
}

/// Dialog draft.
#[derive(Debug, Clone)]
pub struct SteelDraft {
    pub tool: SteelTool,
    pub data: SteelDesignData,
    /// Member being edited in MemberParams (0 = none chosen yet).
    pub member: u32,
    /// Working copy of that member's parameters (synced into `data`).
    pub param: MemberDesignParam,
    /// Material index being edited in Material.
    pub material: usize,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct SteelState {
    pub draft: Option<SteelDraft>,
    pub pin_right: bool,
    /// Last design result and the model revision it was run on.
    pub results: Option<(u64, SteelResults)>,
    /// Draw the ratio colour map in the viewport.
    pub show_map: bool,
    /// Last exported report path.
    pub report: Option<String>,
    /// Ratio map check group (`None` = governing over all checks).
    pub map_group: Option<u8>,
}

/// Map groups (= `CheckKind::group`).
pub(crate) const MAP_GROUPS: [&str; 6] = [
    "Axial strength",
    "Axial stability",
    "Bending / shear strength",
    "Overall flexural stability",
    "Combined axial + bending",
    "Slenderness / deflection",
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

/// English grid labels (the provenance labels are Chinese; the Chinese
/// label and source show on hover of the status).
fn en_label(key: &str) -> &str {
    match key {
        "gamma_x_i" => "γx I-section strong axis, S1–S3 (§6.1.2)",
        "gamma_y_i" => "γy I-section weak axis, S1–S3 (§6.1.2)",
        "gamma_box" => "γ box section, S1–S3 (§6.1.2)",
        "gamma_other" => "γ other sections meeting S3 (Table 8.1.1)",
        "phi_b_corr_a" => "φb correction a: φb′ = a − b/φb (C.0.1-7)",
        "phi_b_corr_b" => "φb correction b (C.0.1-7)",
        "phi_b_approx_den" => "C.0.5 approximate φb denominator",
        "box_exempt_h_b0" => "Box beam exemption h/b0 limit (§6.2.4)",
        "box_exempt_l1_b0" => "Box beam exemption l1/b0 coefficient (§6.2.4)",
        "eta_closed" => "η closed-section factor (§8.2.1)",
        "nex_factor" => "N′Ex denominator factor (§8.2.1-2)",
        "net_fracture" => "Net-section fracture limit ×fu (§7.1.1-2)",
        "lambda_allow_comp" => "Allowable slenderness, compression (Table 7.4.6)",
        "lambda_allow_tens" => "Allowable slenderness, tension (Table 7.4.7)",
        "defl_limit_den" => "Deflection limit L/n (Appendix B, floor main beam)",
        "beta_b_default" => "βb default, pure bending (Table C.0.1)",
        "beta_m_default" => "βmx/βtx default (§8.2.1)",
        k => k,
    }
}

impl ViewportApp {
    pub(crate) fn open_steel_tool(&mut self, tool: SteelTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().steel.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let param = data.param_for(member);
        self.steel.draft = Some(SteelDraft {
            tool,
            data,
            member,
            param,
            material: 0,
            error: None,
        });
    }

    /// Run the check synchronously (demo / tests; the dialog uses the
    /// background job like PSC design).
    pub(crate) fn perform_steel_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::steel_design::run(model, an)?;
        let n = r.n_ng();
        self.steel.results = Some((model.revision(), r));
        Ok(n)
    }
}

/// Current (non-stale) design results.
pub(crate) fn current_results(app: &ViewportApp) -> Option<&SteelResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.steel
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.steel.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export) = (false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.steel.show_map;
    let mut map_group = app.steel.map_group;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_steel", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.steel.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != SteelTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_steel", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                SteelTool::Parameters => parameters_ui(ui, &mut d),
                SteelTool::Material => material_ui(ui, &mut d, model),
                SteelTool::MemberParams => member_ui(ui, &mut d, model, &sel_members),
                SteelTool::Combinations => combinations_ui(ui, &mut d, model),
                SteelTool::Perform => perform_ui(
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
    app.steel.show_map = show_map;
    app.steel.map_group = map_group;
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.steel = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::SteelDesign);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().steel);
        let path = std::env::temp_dir().join("steel_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.steel.report = Some(path.display().to_string());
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
        app.steel.draft = Some(d);
    }
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut SteelDraft) {
    ui.label(theme::small(tr(
        "GB 50017-2017 steel member checks. Table bodies marked partial \
         (4.4.1 Q420/Q460, 3.5.1 web S1/S2/S4, 7.2.1 curves c/d, C.0.1 βb, \
         7.4.6/7.4.7, Appendix B) should be re-checked against the printed \
         standard. S5 effective-section strength, torsional equivalent \
         slenderness, fatigue and connections are not modelled.",
    )));
    let rows = Coefficients::provenance();
    egui::Grid::new("steel_coeff")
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
}

fn material_ui(ui: &mut egui::Ui, d: &mut SteelDraft, model: &EditModel) {
    let mats = model.materials();
    if mats.is_empty() {
        ui.label(theme::small(tr("No materials in the model.")));
        return;
    }
    d.material = d.material.min(mats.len() - 1);
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Material"), |ui| {
        egui::ComboBox::from_id_salt("steel_mat")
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
    theme::form_row(ui, lw, tr("Steel grade"), |ui| {
        egui::ComboBox::from_id_salt("steel_grade")
            .selected_text(trs(if ov.grade.is_empty() {
                tr("From material").to_string()
            } else {
                ov.grade.clone()
            }))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut ov.grade, String::new(), tr("From material"));
                for g in gb::GRADES {
                    ui.selectable_value(&mut ov.grade, g.name.to_string(), trs(g.name));
                }
            });
        ui.label(theme::small(tr("Q355 uses the Q345 row")));
    });
    for (label, v) in [
        ("f override (MPa, 0 = table)", &mut ov.f),
        ("fv override (MPa, 0 = table)", &mut ov.fv),
        ("fy override (MPa, 0 = table)", &mut ov.fy),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(1.0).range(0.0..=1000.0));
            if reset(ui, *v != 0.0) {
                *v = 0.0;
            }
        });
    }
    ui.separator();
    ui.strong(tr("Table 4.4.1 design values, t ≤ 16 mm (MPa)"));
    egui::Grid::new("steel_grades")
        .num_columns(6)
        .striped(true)
        .show(ui, |ui| {
            for h in ["Grade", "f", "fv", "fy", "fu", "Status"] {
                ui.strong(tr(h));
            }
            ui.end_row();
            for g in gb::GRADES {
                let b = g.band(16.0);
                ui.label(trs(g.name));
                for v in [b.f, b.fv, b.fy, g.fu] {
                    ui.label(trs(fmt_num(v)));
                }
                ui.label(theme::small(status_text(g.status)));
                ui.end_row();
            }
        });
    ui.label(theme::small(tr(
        "Thickness band by the thickest plate of the member. Q420/Q460 \
         values are partial — re-check against the printed standard.",
    )));
}

/// Sync the working member parameter into the draft data (drop the entry
/// again when it is back to defaults).
fn sync_param(d: &mut SteelDraft) {
    d.param.member = d.member;
    d.data.members.retain(|p| p.member != d.member);
    if !d.param.is_default() {
        d.data.members.push(d.param.clone());
    }
}

fn member_ui(ui: &mut egui::Ui, d: &mut SteelDraft, model: &EditModel, sel: &[u32]) {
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
        egui::ComboBox::from_id_salt("steel_member")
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
    // Resolved section / grade readout.
    if let Some(m) = model.members().iter().find(|m| m.id.0 == d.member) {
        let len = model.member_length(m.id).unwrap_or(0.0);
        match section_props(model, m) {
            Some((sec, rolled)) => {
                let gr = resolve_grade(model, &d.data, m, sec.dims.t_max());
                let (grade, f, fv) = gr
                    .as_ref()
                    .map(|g| (g.grade_name.clone(), g.f, g.fv))
                    .unwrap_or_else(|| ("—".into(), 0.0, 0.0));
                let class = gr.as_ref().map(|g| {
                    gb::classify(sec.kind, &sec.dims, 2.0, g.eps_k)
                        .class
                        .label()
                });
                ui.label(theme::small(trf!(
                    "{} · {} · A = {} mm² · rx = {} mm · ry = {} mm · L = {} m · f = {} MPa · fv = {} MPa · class (bending) {} · rolled by default: {}",
                    "{} · {} · A = {} mm² · rx = {} mm · ry = {} mm · L = {} m · f = {} MPa · fv = {} MPa · 截面类别（受弯）{} · 默认热轧：{}",
                    tr(sec.kind.label()),
                    grade,
                    fmt_num(sec.a),
                    fmt_num(sec.rx()),
                    fmt_num(sec.ry()),
                    fmt_num(len),
                    fmt_num(f),
                    fmt_num(fv),
                    class.unwrap_or("—"),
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
    num_row(
        ui,
        "l1 (m, 0 = L)",
        &mut p.l1,
        0.0,
        "lateral support spacing for φb",
    );
    for (label, v) in [
        ("Buckling curve x", &mut p.curve_x),
        ("Buckling curve y", &mut p.curve_y),
    ] {
        theme::form_row(ui, lw, tr(label), |ui| {
            egui::ComboBox::from_id_salt(label)
                .selected_text(trs(match *v {
                    0 => "a",
                    1 => "b",
                    2 => "c",
                    3 => "d",
                    _ => "Auto (Table 7.2.1)",
                }))
                .show_ui(ui, |ui| {
                    ui.selectable_value(v, -1, tr("Auto (Table 7.2.1)"));
                    for (k, n) in ["a", "b", "c", "d"].iter().enumerate() {
                        ui.selectable_value(v, k as i8, trs(*n));
                    }
                });
        });
    }
    theme::form_row(ui, lw, tr("Section class"), |ui| {
        egui::ComboBox::from_id_salt("steel_class")
            .selected_text(trs(match p.class_override {
                1..=5 => ["S1", "S2", "S3", "S4", "S5"][(p.class_override - 1) as usize],
                _ => "Auto (Table 3.5.1)",
            }))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut p.class_override, 0, tr("Auto (Table 3.5.1)"));
                for k in 1..=5u8 {
                    ui.selectable_value(
                        &mut p.class_override,
                        k,
                        trs(["S1", "S2", "S3", "S4", "S5"][(k - 1) as usize]),
                    );
                }
            });
    });
    num_row(ui, "βb (0 = default)", &mut p.beta_b, 0.0, "Table C.0.1");
    num_row(
        ui,
        "βmx/βtx (0 = auto)",
        &mut p.beta_m,
        0.0,
        "auto: 0.65 + 0.35·M2/M1",
    );
    num_row(
        ui,
        "An/A net ratio",
        &mut p.net_ratio,
        1.0,
        "holes at the critical section",
    );
    theme::form_row(ui, lw, tr("Member type"), |ui| {
        ui.radio_value(&mut p.member_type, 0, tr("Main member"));
        ui.radio_value(&mut p.member_type, 1, tr("Other / support"));
    });
    theme::form_row(ui, lw, tr("Options"), |ui| {
        ui.checkbox(
            &mut p.flange_restrained,
            tr("Compression flange restrained (§6.2.1)"),
        );
        ui.checkbox(&mut p.rolled, tr("Hot-rolled"));
        ui.checkbox(&mut p.flame_cut, tr("Flame-cut flange edges"));
        ui.checkbox(&mut p.exclude, tr("Exclude from steel design"));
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

fn combinations_ui(ui: &mut egui::Ui, d: &mut SteelDraft, model: &EditModel) {
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.columns(2, |c| {
        c[0].strong(tr("ULS combinations (strength / stability)"));
        role_list(&mut c[0], model, &mut d.data.combos_uls, "steel_uls");
        c[1].strong(tr("SLS combinations (deflection)"));
        role_list(&mut c[1], model, &mut d.data.combos_sls, "steel_sls");
    });
    ui.label(theme::small(tr(
        "Empty ULS list = all combinations. Empty SLS list = no deflection \
         check. Both max and min sides of a combination are checked.",
    )));
}

fn perform_ui(
    ui: &mut egui::Ui,
    d: &SteelDraft,
    res: Option<&SteelResults>,
    perform: &mut bool,
    export: &mut bool,
    show_map: &mut bool,
    map_group: &mut Option<u8>,
) {
    ui.label(theme::small(tr(
        "GB 50017-2017: axial strength 7.1, axial stability 7.2 (φ), \
         flexural strength 6.1, shear 6.1.3, overall flexural stability \
         6.2 (φb), combined strength 8.1, compression-bending stability \
         8.2 in/out of plane, slenderness 7.4, deflection Appendix B. \
         Checked at i / mid / j of every steel member.",
    )));
    let _ = d;
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Steel Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        ui.checkbox(show_map, tr("Steel Result Diagram (ratio map)"));
        egui::ComboBox::from_id_salt("steel_mapg")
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
                "No current design result (run Steel Code Check).",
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
            egui::Grid::new("steel_sum")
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
                .id_salt("steel_members")
                .max_height(220.0)
                .show(ui, |ui| {
                    egui::Grid::new("steel_mem")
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
                                ui.label(trs(m.class.label()));
                                ui.label(trs(m.governing.map_or("—", |k| k.label())));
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
    if !app.steel.show_map {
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
    let ratios = r.member_ratios_for(app.steel.map_group);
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
    // Legend (below the PSC legend position to avoid overlap).
    let x0 = rect.left() + 12.0;
    let y0 = rect.top() + 64.0;
    painter.text(
        egui::pos2(x0, y0),
        egui::Align2::LEFT_TOP,
        trf!(
            "Steel design: governing demand / capacity per member — {} (GB 50017-2017)",
            "钢结构设计：各构件控制需求 / 抗力 — {} (GB 50017-2017)",
            viewport_poc::i18n::tr(
                app.steel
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

/// Model table: per-member design parameters with resolved grade/class.
pub(crate) fn model_rows(model: &EditModel) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let data = &model.loads().steel;
    let header = [
        "Member", "Section", "Grade", "Class", "Kx", "Ky", "l0x", "l0y", "l1", "Curve x",
        "Curve y", "βb", "βm", "An/A", "Type", "Exclude",
    ]
    .map(s)
    .to_vec();
    let curve = |v: i8| match v {
        0 => "a",
        1 => "b",
        2 => "c",
        3 => "d",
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
            let (grade, class) = match section_props(model, m) {
                Some((sec, _)) => match resolve_grade(model, data, m, sec.dims.t_max()) {
                    Some(g) => {
                        let c = if p.class_override >= 1 {
                            gb::SectionClass::from_u8(p.class_override)
                                .map_or("auto", |c| c.label())
                                .to_string()
                        } else {
                            gb::classify(sec.kind, &sec.dims, 2.0, g.eps_k)
                                .class
                                .label()
                                .to_string()
                        };
                        (g.grade_name, c)
                    }
                    None => ("—".into(), "—".into()),
                },
                None => ("—".into(), "—".into()),
            };
            vec![
                m.id.0.to_string(),
                sec_name,
                grade,
                class,
                fmt_num(p.kx),
                fmt_num(p.ky),
                fmt_num(if p.l0x > 0.0 { p.l0x } else { p.kx * len }),
                fmt_num(if p.l0y > 0.0 { p.l0y } else { p.ky * len }),
                fmt_num(if p.l1 > 0.0 { p.l1 } else { len }),
                curve(p.curve_x).into(),
                curve(p.curve_y).into(),
                if p.beta_b > 0.0 {
                    fmt_num(p.beta_b)
                } else {
                    "auto".into()
                },
                if p.beta_m > 0.0 {
                    fmt_num(p.beta_m)
                } else {
                    "auto".into()
                },
                fmt_num(p.net_ratio),
                if p.member_type == 0 {
                    "main".into()
                } else {
                    "other".into()
                },
                if p.exclude { "yes".into() } else { "no".into() },
            ]
        })
        .collect();
    (header, rows)
}

/// Result table: governing row per member × check kind.
pub(crate) fn result_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let Some(r) = current_results(app) else {
        return (
            vec![s(
                "(no current steel design result — Design › Steel Design › Steel Code Check)",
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

/// `NX_STEEL_DEMO=<scenario>` (debug builds only): `params`, `material`,
/// `member`, `combos`, `results`, `map`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_STEEL_DEMO") else {
        return;
    };
    let model = viewport_poc::steel_design::steel_demo_frame();
    app.project.load_model("Steel demo frame".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.steel.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_steel_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::SteelDesign;
            app.open_steel_tool(SteelTool::Parameters);
        }
        "material" => {
            app.table_kind = TableKind::SteelDesign;
            app.open_steel_tool(SteelTool::Material);
        }
        "member" => {
            app.table_kind = TableKind::SteelDesign;
            app.open_steel_tool(SteelTool::MemberParams);
        }
        "combos" => {
            app.table_kind = TableKind::Combination;
            app.open_steel_tool(SteelTool::Combinations);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::SteelResult;
            app.open_steel_tool(SteelTool::Perform);
        }
        "map" => {
            run(app);
            app.steel.show_map = true;
            app.table_kind = TableKind::SteelResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in SteelTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::steel_design::steel_demo_frame();
        let (h, rows) = model_rows(&m);
        assert_eq!(rows.len(), 21);
        assert!(rows.iter().all(|r| r.len() == h.len()));
        assert!(rows.iter().all(|r| r[2] == "Q345"));
        for r in Coefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
    }
}
