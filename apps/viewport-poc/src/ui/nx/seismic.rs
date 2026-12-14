//! Civil NX *Design › Seismic Design* to GB 50011-2010 (2016 partial
//! revision noted) (seismic round): seismic parameters (intensity /
//! site class / group / system / grade), member overrides, design
//! combinations and Seismic Code Check with global checks, ratio
//! colour map and result table.
//!
//! Input lives in `LoadsData::seismic`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the
//! project).  Every code value is partial (secondary sources), has its
//! default, a Reset button and its verification status.

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::gb50011::{Coefficients, Intensity, SiteClass, System};
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::edit_model::EditModel;
use viewport_poc::seismic_design::{SeismicData, SeismicMemberParam, SeismicResults};

use super::super::theme;
use super::p2::fmt_num;
use super::steel_intl::{coeff_grid, reset, role_list};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeismicTool {
    Parameters,
    MemberParams,
    Combinations,
    Perform,
}

impl SeismicTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [SeismicTool; 4] = [
        SeismicTool::Parameters,
        SeismicTool::MemberParams,
        SeismicTool::Combinations,
        SeismicTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            SeismicTool::Parameters => "Seismic Design Parameters",
            SeismicTool::MemberParams => "Seismic Member Parameters",
            SeismicTool::Combinations => "Seismic Design Combinations",
            SeismicTool::Perform => "Seismic Code Check",
        }
    }
}

#[derive(Debug, Clone)]
pub struct SeismicDraft {
    pub tool: SeismicTool,
    pub data: SeismicData,
    pub member: u32,
    pub param: SeismicMemberParam,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct SeismicState {
    pub draft: Option<SeismicDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, SeismicResults)>,
    pub show_map: bool,
    pub report: Option<String>,
}

/// English grid labels (provenance labels are Chinese; shown on hover).
fn en_label(key: &str) -> &str {
    match key {
        "alpha_max_freq_6" => "alpha-max frequent, intensity 6",
        "alpha_max_freq_7" => "alpha-max frequent, 7 (0.10g)",
        "alpha_max_freq_7_15" => "alpha-max frequent, 7 (0.15g)",
        "alpha_max_freq_8" => "alpha-max frequent, 8 (0.20g)",
        "alpha_max_freq_8_30" => "alpha-max frequent, 8 (0.30g)",
        "alpha_max_freq_9" => "alpha-max frequent, intensity 9",
        "alpha_max_rare_6" => "alpha-max rare, intensity 6",
        "alpha_max_rare_7" => "alpha-max rare, 7 (0.10g)",
        "alpha_max_rare_7_15" => "alpha-max rare, 7 (0.15g)",
        "alpha_max_rare_8" => "alpha-max rare, 8 (0.20g)",
        "alpha_max_rare_8_30" => "alpha-max rare, 8 (0.30g)",
        "alpha_max_rare_9" => "alpha-max rare, intensity 9",
        "tg_rare_add" => "Tg increment, rare earthquake",
        "zeta_rc" => "Damping ratio, concrete",
        "zeta_steel_low" => "Damping ratio, steel (<=12 storeys)",
        "zeta_steel_high" => "Damping ratio, steel (>12 storeys)",
        "zeta_steel_storeys" => "Steel damping storey threshold",
        "drift_el_frame" => "Elastic drift limit denominator, frame",
        "drift_el_frame_wall" => "Elastic drift limit denominator, frame-wall/core",
        "drift_el_wall" => "Elastic drift limit denominator, wall/tube",
        "drift_el_frame_supported" => "Elastic drift limit denominator, frame-supported",
        "drift_el_steel" => "Elastic drift limit denominator, steel",
        "drift_ep_frame" => "Elastoplastic drift limit denominator, frame",
        "drift_ep_frame_wall" => "Elastoplastic drift limit denominator, frame-wall/core",
        "drift_ep_wall" => "Elastoplastic drift limit denominator, wall/tube",
        "drift_ep_frame_supported" => "Elastoplastic drift limit denominator, frame-supported",
        "drift_ep_steel" => "Elastoplastic drift limit denominator, steel",
        "shear_coeff_7" => "Min shear coefficient, 7 (0.10g)",
        "shear_coeff_7_15" => "Min shear coefficient, 7 (0.15g)",
        "shear_coeff_8" => "Min shear coefficient, 8 (0.20g)",
        "shear_coeff_8_30" => "Min shear coefficient, 8 (0.30g)",
        "shear_coeff_9" => "Min shear coefficient, intensity 9",
        "shear_coeff_long_factor" => "Shear coefficient long-period factor",
        "shear_coeff_long_period" => "Shear coefficient long-period threshold",
        "axial_ratio_col_g1" => "Column axial compression ratio limit, grade 1",
        "axial_ratio_col_g2" => "Column axial compression ratio limit, grade 2",
        "axial_ratio_col_g3" => "Column axial compression ratio limit, grade 3",
        "axial_ratio_col_g4" => "Column axial compression ratio limit, grade 4",
        "axial_ratio_wall_g1_9" => "Wall axial compression ratio limit, grade 1 (intensity 9)",
        "axial_ratio_wall_g1" => "Wall axial compression ratio limit, grade 1",
        "axial_ratio_wall_g23" => "Wall axial compression ratio limit, grades 2-3",
        "eta_c_g1" => "eta-c strong-column weak-beam, grade 1",
        "eta_c_g2" => "eta-c strong-column weak-beam, grade 2",
        "eta_c_g3" => "eta-c strong-column weak-beam, grade 3",
        "eta_c_g4" => "eta-c strong-column weak-beam, grade 4",
        "eta_vc_g1" => "eta-vc column shear magnification, grade 1",
        "eta_vc_g2" => "eta-vc column shear magnification, grade 2",
        "eta_vc_g3" => "eta-vc column shear magnification, grade 3",
        "eta_vc_g4" => "eta-vc column shear magnification, grade 4",
        "eta_vb_g1" => "eta-vb beam shear magnification, grade 1",
        "eta_vb_g2" => "eta-vb beam shear magnification, grade 2",
        "eta_vb_g3" => "eta-vb beam shear magnification, grade 3",
        "eta_vb_g4" => "eta-vb beam shear magnification, grade 4",
        "eta_jb_g1" => "eta-jb joint shear magnification, grade 1",
        "eta_jb_g2" => "eta-jb joint shear magnification, grade 2",
        "eta_jb_g3" => "eta-jb joint shear magnification, grade 3",
        "eta_jb_g4" => "eta-jb joint shear magnification, grade 4",
        "joint_core_k" => "Joint core shear coefficient k",
        "gamma_re_shear" => "gamma-RE, shear",
        "beam_rho_max" => "Beam longitudinal ratio maximum",
        "beam_xi_g1" => "Beam compression-zone ratio limit, grade 1",
        "beam_xi_g23" => "Beam compression-zone ratio limit, grades 2-3",
        "col_rho_min_g1" => "Column longitudinal ratio minimum, grade 1",
        "col_rho_min_g2" => "Column longitudinal ratio minimum, grade 2",
        "col_rho_min_g3" => "Column longitudinal ratio minimum, grade 3",
        "col_rho_min_g4" => "Column longitudinal ratio minimum, grade 4",
        "col_rho_min_corner_add" => "Corner column ratio increment",
        "col_rho_max" => "Column longitudinal ratio maximum",
        "beam_rho_min_support" => "Beam longitudinal ratio minimum, support",
        "beam_rho_min_midspan" => "Beam longitudinal ratio minimum, midspan",
        "steel_col_slenderness" => "Steel column slenderness limit",
        "steel_brace_slenderness" => "Steel bracing slenderness limit",
        "steel_beam_flange_k_g1" => "Steel beam flange width-thickness coefficient, grade 1",
        "steel_beam_flange_k_g2" => "Steel beam flange width-thickness coefficient, grade 2",
        "steel_beam_flange_k_g3" => "Steel beam flange width-thickness coefficient, grade 3",
        "steel_beam_flange_k_g4" => "Steel beam flange width-thickness coefficient, grade 4",
        "steel_col_flange_k_g1" => "Steel column flange width-thickness coefficient, grade 1",
        "steel_col_flange_k_g2" => "Steel column flange width-thickness coefficient, grade 2",
        "steel_col_flange_k_g3" => "Steel column flange width-thickness coefficient, grade 3",
        "steel_col_flange_k_g4" => "Steel column flange width-thickness coefficient, grade 4",
        "steel_beam_web_k_g1" => "Steel beam web height-thickness coefficient, grade 1",
        "steel_beam_web_k_g2" => "Steel beam web height-thickness coefficient, grade 2",
        "steel_beam_web_k_g3" => "Steel beam web height-thickness coefficient, grade 3",
        "steel_beam_web_k_g4" => "Steel beam web height-thickness coefficient, grade 4",
        "steel_col_web_k" => "Steel column web height-thickness coefficient",
        "grade_height_frame" => "Grade height threshold, frame",
        "grade_height_frame_wall" => "Grade height threshold, frame-wall",
        "grade_height_wall" => "Grade height threshold, wall",
        "grade_height_frame_core" => "Grade height threshold, frame-core",
        k => k,
    }
}

fn system_label(s: System) -> &'static str {
    match s {
        System::Frame => "RC frame",
        System::FrameWall => "Frame-shear wall",
        System::Wall => "Shear wall",
        System::FrameCore => "Frame-core tube",
        System::Core => "Tube / core",
        System::FrameSupported => "Frame-supported",
        System::SteelFrame => "Multi-storey steel frame",
    }
}

impl ViewportApp {
    pub(crate) fn open_seismic_tool(&mut self, tool: SeismicTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().seismic.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let param = data.param_for(member);
        self.seismic.draft = Some(SeismicDraft {
            tool,
            data,
            member,
            param,
            error: None,
        });
    }

    pub(crate) fn perform_seismic_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::seismic_design::run(model, an)?;
        let n = r.n_ng();
        self.seismic.results = Some((model.revision(), r));
        Ok(n)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&SeismicResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.seismic
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.seismic.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export) = (false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.seismic.show_map;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_seismic", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.seismic.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != SeismicTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_seismic", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                SeismicTool::Parameters => parameters_ui(ui, &mut d),
                SeismicTool::MemberParams => member_ui(ui, &mut d, model, &sel_members),
                SeismicTool::Combinations => combinations_ui(ui, &mut d, model),
                SeismicTool::Perform => {
                    perform_ui(ui, res.as_ref(), &mut perform, &mut export, &mut show_map)
                }
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );
    app.seismic.show_map = show_map;
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.seismic = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::SeismicDesign);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().seismic);
        let path = std::env::temp_dir().join("seismic_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.seismic.report = Some(path.display().to_string());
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
        app.seismic.draft = Some(d);
    }
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut SeismicDraft) {
    ui.label(theme::small(tr(
        "GB 50011-2010 seismic design: parameters and grade, global \
         checks (drift, shear coefficient, torsion indicator), \
         capacity-design magnification (eta-c / eta-v / joint core), \
         RC detailing and steel slenderness / plate limits. All table \
         values are partial (secondary sources) and editable below; \
         re-check against the printed standard. Performance-based \
         design, isolation/damping, masonry/timber and foundation \
         seismic are not modelled.",
    )));
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Fortification intensity"), |ui| {
        egui::ComboBox::from_id_salt("seismic_intensity")
            .selected_text(trs(d.data.intensity().label()))
            .show_ui(ui, |ui| {
                for (k, i) in Intensity::all().iter().enumerate() {
                    ui.selectable_value(&mut d.data.intensity, k, trs(i.label()));
                }
            });
    });
    theme::form_row(ui, lw, tr("Site class"), |ui| {
        egui::ComboBox::from_id_salt("seismic_site")
            .selected_text(trs(d.data.site().label()))
            .show_ui(ui, |ui| {
                for (k, s) in SiteClass::all().iter().enumerate() {
                    ui.selectable_value(&mut d.data.site, k, trs(s.label()));
                }
            });
    });
    theme::form_row(ui, lw, tr("Design earthquake group"), |ui| {
        for g in [1u8, 2, 3] {
            ui.radio_value(&mut d.data.group, g, trs(g.to_string()));
        }
    });
    theme::form_row(ui, lw, tr("Structural system"), |ui| {
        egui::ComboBox::from_id_salt("seismic_system")
            .selected_text(tr(system_label(d.data.system())))
            .show_ui(ui, |ui| {
                for (k, s) in System::all().iter().enumerate() {
                    ui.selectable_value(&mut d.data.system, k, tr(system_label(*s)));
                }
            });
    });
    theme::form_row(ui, lw, tr("Seismic grade (0 = auto)"), |ui| {
        ui.add(egui::DragValue::new(&mut d.data.grade).range(0..=4));
        if reset(ui, d.data.grade != 0) {
            d.data.grade = 0;
        }
    });
    theme::form_row(ui, lw, tr("Building height override (m, 0 = auto)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.data.height)
                .speed(0.1)
                .range(0.0..=1000.0),
        );
        if reset(ui, d.data.height != 0.0) {
            d.data.height = 0.0;
        }
    });
    theme::form_row(
        ui,
        lw,
        tr("Fundamental period (s, 0 = 1.0 assumed)"),
        |ui| {
            ui.add(
                egui::DragValue::new(&mut d.data.period)
                    .speed(0.01)
                    .range(0.0..=30.0),
            );
            if reset(ui, d.data.period != 0.0) {
                d.data.period = 0.0;
            }
        },
    );
    theme::form_row(
        ui,
        lw,
        tr("Rare-earthquake drift demand (rad, 0 = skip)"),
        |ui| {
            ui.add(
                egui::DragValue::new(&mut d.data.rare_drift_demand)
                    .speed(0.0005)
                    .range(0.0..=0.2)
                    .max_decimals(5),
            );
            if reset(ui, d.data.rare_drift_demand != 0.0) {
                d.data.rare_drift_demand = 0.0;
            }
            ui.label(theme::small(tr("e.g. from pushover")));
        },
    );
    theme::form_row(ui, lw, tr("Torsion indicator limit"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.data.torsion_limit)
                .speed(0.01)
                .range(1.0..=2.0),
        );
        if reset(ui, d.data.torsion_limit != 1.2) {
            d.data.torsion_limit = 1.2;
        }
    });
    let c = d.data.coeff.to_crate();
    ui.label(theme::small(trf!(
        "Resolved: alpha-max frequent {} / rare {} · Tg {} / {} s",
        "当前取值：αmax 多遇 {} / 罕遇 {} · Tg {} / {} s",
        fmt_num(design_codes::gb50011::alpha_max(
            &c,
            d.data.intensity(),
            false
        )),
        fmt_num(design_codes::gb50011::alpha_max(
            &c,
            d.data.intensity(),
            true
        )),
        fmt_num(design_codes::gb50011::tg(
            &c,
            d.data.site(),
            d.data.group,
            false
        )),
        fmt_num(design_codes::gb50011::tg(
            &c,
            d.data.site(),
            d.data.group,
            true
        ))
    )));
    let rows = Coefficients::provenance();
    coeff_grid(
        ui,
        &rows,
        d.data.coeff.fields_mut(),
        "gb50011_coeff",
        en_label,
    );
}

fn sync_param(d: &mut SeismicDraft) {
    let p = d.param.clone();
    match d.data.members.iter_mut().find(|x| x.member == p.member) {
        Some(x) => *x = p,
        None => d.data.members.push(p),
    }
}

fn member_ui(ui: &mut egui::Ui, d: &mut SeismicDraft, model: &EditModel, sel: &[u32]) {
    ui.label(theme::small(tr(
        "Per-member overrides: role (auto by orientation), corner \
         column flag, steel fy and effective-length factor. \
         Reinforcement data comes from the GB 50010 concrete design \
         parameters.",
    )));
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Member"), |ui| {
        egui::ComboBox::from_id_salt("seismic_member")
            .selected_text(trs(d.member.to_string()))
            .show_ui(ui, |ui| {
                for m in model.members() {
                    ui.selectable_value(&mut d.member, m.id.0, trs(m.id.0.to_string()));
                }
            });
        if d.param.member != d.member {
            d.param = d.data.param_for(d.member);
        }
    });
    theme::form_row(ui, lw, tr("Role"), |ui| {
        egui::ComboBox::from_id_salt("seismic_role")
            .selected_text(tr(match d.param.role {
                1 => "Beam",
                2 => "Column",
                3 => "Wall",
                4 => "Brace",
                _ => "Auto",
            }))
            .show_ui(ui, |ui| {
                for (v, name) in [
                    (0u8, "Auto"),
                    (1, "Beam"),
                    (2, "Column"),
                    (3, "Wall"),
                    (4, "Brace"),
                ] {
                    ui.selectable_value(&mut d.param.role, v, tr(name));
                }
            });
        ui.checkbox(&mut d.param.corner, tr("Corner column"));
        ui.checkbox(&mut d.param.exclude, tr("Exclude"));
    });
    theme::form_row(ui, lw, tr("Steel fy override (MPa, 0 = auto)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.param.fy)
                .speed(1.0)
                .range(0.0..=1000.0),
        );
    });
    theme::form_row(ui, lw, tr("Effective-length factor K (0 = 1.0)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.param.k_factor)
                .speed(0.01)
                .range(0.0..=10.0),
        );
    });
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Save member entry")).clicked() {
            sync_param(d);
        }
        if !sel.is_empty() && ui.button(tr("Copy to selected members")).clicked() {
            sync_param(d);
            for &id in sel {
                let mut p = d.param.clone();
                p.member = id;
                match d.data.members.iter_mut().find(|x| x.member == id) {
                    Some(x) => *x = p,
                    None => d.data.members.push(p),
                }
            }
        }
    });
    ui.label(theme::small(trf!(
        "{} member override(s) stored",
        "已存 {} 个构件覆盖",
        d.data.members.len()
    )));
}

fn combinations_ui(ui: &mut egui::Ui, d: &mut SeismicDraft, model: &EditModel) {
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.strong(tr("Seismic design combinations"));
    role_list(ui, model, &mut d.data.combos, "seismic_combos");
    ui.label(theme::small(tr(
        "Empty list = all combinations. Select the seismic \
         combinations (e.g. generated by the GB 50068 auto-combination \
         tool); both max and min sides are checked.",
    )));
}

fn perform_ui(
    ui: &mut egui::Ui,
    res: Option<&SeismicResults>,
    perform: &mut bool,
    export: &mut bool,
    show_map: &mut bool,
) {
    ui.label(theme::small(tr(
        "GB 50011-2010 seismic checks: global drift / shear \
         coefficient / torsion indicator, axial compression ratio, \
         capacity-design adjusted forces, joint core shear, RC \
         detailing and steel limits. Set parameters first.",
    )));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Seismic Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        ui.checkbox(show_map, tr("Seismic Result Diagram (ratio map)"));
    });
    match res {
        None => {
            ui.label(theme::small(tr(
                "No current seismic result (run Seismic Code Check).",
            )));
        }
        Some(r) => {
            ui.label(trf!(
                "Grade {} · {} storeys · {} member(s) checked · {} NG · {} skipped",
                "抗震等级 {} · {} 层 · 已验算 {} 个构件 · {} 个 NG · 跳过 {} 个",
                r.grade,
                r.storeys,
                r.members.len(),
                r.n_ng(),
                r.n_skipped
            ));
            ui.strong(tr("Global checks"));
            egui::Grid::new("seismic_global")
                .num_columns(5)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Check", "Demand", "Limit", "Ratio", "Result"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for row in &r.global_rows {
                        ui.label(tr(row.label));
                        ui.label(trs(fmt_num(row.demand)));
                        ui.label(trs(fmt_num(row.capacity)));
                        let t = egui::RichText::new(trs(format!("{:.3}", row.ratio)));
                        ui.label(trs(if row.ratio > 1.0 {
                            t.color(egui::Color32::from_rgb(230, 80, 60))
                        } else {
                            t
                        }));
                        ui.label(trs(if row.ok() { "OK" } else { "NG" }));
                        ui.end_row();
                    }
                });
            ui.separator();
            egui::ScrollArea::vertical()
                .id_salt("seismic_members")
                .max_height(220.0)
                .show(ui, |ui| {
                    egui::Grid::new("seismic_mem")
                        .num_columns(6)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "Member",
                                "Role",
                                "Material",
                                "Governing check",
                                "Ratio",
                                "Result",
                            ] {
                                ui.strong(tr(h));
                            }
                            ui.end_row();
                            for m in &r.members {
                                ui.label(trs(m.member.to_string()));
                                ui.label(tr(m.role));
                                ui.label(trs(&m.material));
                                ui.label(tr(m.governing));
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
    if !app.seismic.show_map {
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
        trf!(
            "Seismic design GB 50011 (grade {}): governing ratio per member",
            "抗震设计 GB 50011（{} 级）：各构件控制比值",
            r.grade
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
    let data = &model.loads().seismic;
    let header = ["Member", "Role", "Corner", "fy (MPa)", "K", "Exclude"]
        .map(s)
        .to_vec();
    let rows = model
        .members()
        .iter()
        .map(|m| {
            let p = data.param_for(m.id.0);
            vec![
                m.id.0.to_string(),
                match p.role {
                    1 => "beam".into(),
                    2 => "column".into(),
                    3 => "wall".into(),
                    4 => "brace".into(),
                    _ => "auto".into(),
                },
                if p.corner { "yes".into() } else { "no".into() },
                if p.fy > 0.0 {
                    fmt_num(p.fy)
                } else {
                    "auto".into()
                },
                if p.k_factor > 0.0 {
                    fmt_num(p.k_factor)
                } else {
                    "1".into()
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
                "(no current seismic design result — Design › Seismic Design › Seismic Code Check)",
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
        "Result",
    ]
    .map(s)
    .to_vec();
    let rows = r
        .global_rows
        .iter()
        .chain(r.rows.iter())
        .map(|x| {
            vec![
                x.member.to_string(),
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

/// `NX_SEISMIC_DEMO=<scenario>` (debug builds only): `params`,
/// `member`, `combos`, `results`, `map`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_SEISMIC_DEMO") else {
        return;
    };
    let model = viewport_poc::seismic_design::seismic_demo_frame();
    app.project.load_model("Seismic demo frame".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.seismic.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_seismic_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::SeismicDesign;
            app.open_seismic_tool(SeismicTool::Parameters);
        }
        "member" => {
            app.table_kind = TableKind::SeismicDesign;
            app.open_seismic_tool(SeismicTool::MemberParams);
        }
        "combos" => {
            app.table_kind = TableKind::Combination;
            app.open_seismic_tool(SeismicTool::Combinations);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::SeismicResult;
            app.open_seismic_tool(SeismicTool::Perform);
        }
        "map" => {
            run(app);
            app.seismic.show_map = true;
            app.table_kind = TableKind::SeismicResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in SeismicTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::seismic_design::seismic_demo_frame();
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
        let src = include_str!("seismic.rs");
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
        for t in SeismicTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }
}
