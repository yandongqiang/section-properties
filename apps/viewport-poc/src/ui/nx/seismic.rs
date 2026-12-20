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
use viewport_poc::boundary::SeismicDevice;
use viewport_poc::edit_model::EditModel;
use viewport_poc::isolation::{IsolationData, IsolationOutcome};
use viewport_poc::seismic_design::{SeismicData, SeismicMemberParam, SeismicResults};

use super::super::theme;
use super::p2::fmt_num;
use super::steel_intl::role_list;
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
    /// F3 isolation / damping design (partial).
    Isolation,
}

impl SeismicTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [SeismicTool; 5] = [
        SeismicTool::Parameters,
        SeismicTool::MemberParams,
        SeismicTool::Combinations,
        SeismicTool::Perform,
        SeismicTool::Isolation,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            SeismicTool::Parameters => "Seismic Design Parameters",
            SeismicTool::MemberParams => "Seismic Member Parameters",
            SeismicTool::Combinations => "Seismic Design Combinations",
            SeismicTool::Perform => "Seismic Code Check",
            SeismicTool::Isolation => "Isolation / Damping Design",
        }
    }
}

#[derive(Debug, Clone)]
pub struct SeismicDraft {
    pub tool: SeismicTool,
    pub data: SeismicData,
    /// F3 isolation input draft + placed-device draft.
    pub iso: IsolationData,
    pub devices: Vec<SeismicDevice>,
    pub iso_outcome: Option<IsolationOutcome>,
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
            iso: model.loads().isolation.clone(),
            devices: model.boundary().seismic_devices.clone(),
            iso_outcome: None,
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
        let out = theme::apply_close_footer(ui, tool != SeismicTool::Perform);
        apply |= out.apply;
        close |= out.close;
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
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            match d.tool {
                SeismicTool::Parameters => parameters_ui(ui, &mut d),
                SeismicTool::MemberParams => member_ui(ui, &mut d, model, &sel_members),
                SeismicTool::Combinations => combinations_ui(ui, &mut d, model),
                SeismicTool::Perform => {
                    perform_ui(ui, res.as_ref(), &mut perform, &mut export, &mut show_map)
                }
                SeismicTool::Isolation => isolation_ui(ui, &mut d, model),
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );
    app.seismic.show_map = show_map;
    if apply && d.tool == SeismicTool::Isolation {
        match d.iso.validate() {
            Ok(()) => {
                let iso = d.iso.clone();
                let devices = d.devices.clone();
                let label = tr("Isolation / Damping Design: applied").to_string();
                if app.commit_prop(label, |m| {
                    m.edit_loads(|l| l.isolation = iso)?;
                    m.edit_boundary(|b| b.seismic_devices = devices)
                }) {
                    d.error = None;
                    d.iso_outcome = viewport_poc::isolation::run(&d.iso).ok();
                }
            }
            Err(e) => d.error = Some(e),
        }
    } else if apply {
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
         summary and isolation/damping are in Isolation / Damping \
         Design (F3, partial); masonry/timber and foundation \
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
        if theme::reset_code_button(ui, d.data.grade != 0) {
            d.data.grade = 0;
        }
    });
    theme::form_row(ui, lw, tr("Building height override (m, 0 = auto)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.data.height)
                .speed(0.1)
                .range(0.0..=1000.0),
        );
        if theme::reset_code_button(ui, d.data.height != 0.0) {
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
            if theme::reset_code_button(ui, d.data.period != 0.0) {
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
            if theme::reset_code_button(ui, d.data.rare_drift_demand != 0.0) {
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
        if theme::reset_code_button(ui, d.data.torsion_limit != 1.2) {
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
    theme::coeff_grid(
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

// ── F3 isolation / damping ─────────────────────────────────────────────

fn iso_en_label(key: &str) -> &str {
    match key {
        "gravity" => "Gravity g",
        "shear_strain_limit" => "Rubber shear-strain limit",
        "disp_limit_factor" => "Bearing displacement limit factor",
        "pressure_limit_mpa" => "Bearing pressure limit (MPa)",
        "tensile_limit_mpa" => "Bearing tensile limit (MPa)",
        "beta_max" => "Damping-reduction beta limit",
        "beta_limit_rare" => "Beta limit, rare earthquake",
        "damping_cap" => "Equivalent damping cap",
        "perf_drift_freq" => "Performance drift denominator, frequent",
        "perf_drift_moderate" => "Performance drift denominator, moderate",
        "perf_drift_rare" => "Performance drift denominator, rare",
        "e1_disp_factor" => "Bridge E1 displacement factor",
        "e2_disp_factor" => "Bridge E2 displacement factor",
        "spec_zeta_ref" => "Spectrum reference damping",
        "spec_gamma_base" => "Spectrum decay exponent base",
        "spec_eta1_base" => "Spectrum eta1 base",
        "spec_eta2_min" => "Spectrum eta2 minimum",
        "spec_rise_time_s" => "Spectrum rise time (s)",
        "spec_rise_start_factor" => "Spectrum rise start factor",
        "spec_long_period_factor" => "Spectrum long-period factor",
        k => k,
    }
}

fn isolation_ui(ui: &mut egui::Ui, d: &mut SeismicDraft, model: &EditModel) {
    ui.label(theme::small(tr(
        "Isolation / damping (GB 50011 / JGJ 297 style, partial): \
             lead-rubber / friction-pendulum bearings, viscous and \
             metallic dampers by equivalent linearisation; damping-\
             reduction factor, bearing displacement / shear strain / \
             pressure, performance levels and bridge E1/E2 bearing \
             checks. Placed devices enter the linear solver at \
             equivalent stiffness; the bilinear backbone is not yet in \
             the nonlinear solver (partial).",
    )));
    theme::partial_badge(ui);
    let lw = theme::form_label_width(ui);
    let kind = design_codes::isolation::DeviceKind::from_index(d.iso.kind);
    theme::form_row(ui, lw, tr("Device type"), |ui| {
        egui::ComboBox::from_id_salt("iso_kind")
            .selected_text(tr(kind.label_en()))
            .show_ui(ui, |ui| {
                for (i, k) in design_codes::isolation::DeviceKind::ALL.iter().enumerate() {
                    ui.selectable_value(&mut d.iso.kind, i, tr(k.label_en()));
                }
            });
    });
    // Device parameters (representative device).
    let num = |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64| {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(speed).range(0.0..=1.0e12));
        });
    };
    num(ui, "Initial stiffness k1 (N/m)", &mut d.iso.k1, 1.0e5);
    num(ui, "Post-yield stiffness k2 (N/m)", &mut d.iso.k2, 1.0e4);
    num(ui, "Characteristic strength Qd (N)", &mut d.iso.qd, 1000.0);
    num(ui, "Yield displacement dy (m)", &mut d.iso.dy, 0.001);
    num(
        ui,
        "Friction pendulum radius R (m)",
        &mut d.iso.radius,
        0.05,
    );
    num(ui, "Friction coefficient mu", &mut d.iso.mu, 0.005);
    num(ui, "Device vertical load W (N)", &mut d.iso.weight, 1.0e4);
    num(ui, "Viscous coefficient C", &mut d.iso.c_damp, 1000.0);
    num(ui, "Viscous exponent alpha", &mut d.iso.alpha_exp, 0.01);
    num(
        ui,
        "Force cap f-max (N, 0 = none)",
        &mut d.iso.f_max,
        1000.0,
    );
    ui.separator();
    num(
        ui,
        "Total weight above isolation (N)",
        &mut d.iso.total_weight_n,
        1.0e5,
    );
    theme::form_row(ui, lw, tr("Number of bearings"), |ui| {
        ui.add(egui::DragValue::new(&mut d.iso.n_bearings).range(1..=10000));
    });
    num(ui, "Bearing area (m2)", &mut d.iso.bearing_area_m2, 0.01);
    num(
        ui,
        "Rubber thickness (m)",
        &mut d.iso.rubber_thickness_m,
        0.005,
    );
    num(
        ui,
        "Design displacement (m)",
        &mut d.iso.design_disp_m,
        0.005,
    );
    num(
        ui,
        "Rare displacement (m, 0 = demand)",
        &mut d.iso.rare_disp_m,
        0.005,
    );
    num(ui, "Fixed-base period (s)", &mut d.iso.period_fixed_s, 0.01);
    num(ui, "Alpha-max (check level)", &mut d.iso.alpha_max, 0.01);
    num(ui, "Characteristic period Tg (s)", &mut d.iso.tg_s, 0.01);
    num(
        ui,
        "Structural damping ratio",
        &mut d.iso.zeta_struct,
        0.005,
    );
    num(ui, "Total uplift force (N)", &mut d.iso.uplift_n, 1.0e4);
    ui.separator();
    ui.strong(tr("Performance drift demands (ratio)"));
    for (i, label) in [
        "Frequent earthquake drift",
        "Moderate earthquake drift",
        "Rare earthquake drift",
    ]
    .iter()
    .enumerate()
    {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(
                egui::DragValue::new(&mut d.iso.perf_drifts[i])
                    .speed(0.0002)
                    .range(0.0..=0.2)
                    .max_decimals(5),
            );
        });
    }
    ui.strong(tr("Bridge bearing E1/E2"));
    num(
        ui,
        "E1 displacement (m)",
        &mut d.iso.bridge_e1_disp_m,
        0.005,
    );
    num(
        ui,
        "E2 displacement (m)",
        &mut d.iso.bridge_e2_disp_m,
        0.005,
    );
    num(
        ui,
        "Bearing displacement capacity (m)",
        &mut d.iso.bridge_capacity_disp_m,
        0.005,
    );
    num(ui, "E1 force (N)", &mut d.iso.bridge_e1_force_n, 1.0e4);
    num(ui, "E2 force (N)", &mut d.iso.bridge_e2_force_n, 1.0e4);
    num(
        ui,
        "Bearing force capacity (N)",
        &mut d.iso.bridge_capacity_force_n,
        1.0e4,
    );
    ui.separator();
    ui.label(trf!(
        "{} device(s) placed in the model",
        "模型中已布置 {} 个装置",
        d.devices.len()
    ));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Add device at lowest nodes")).clicked() {
            let zmin = model
                .nodes()
                .iter()
                .map(|n| n.z)
                .fold(f64::INFINITY, f64::min);
            let mut next = d.devices.iter().map(|x| x.id).max().unwrap_or(0) + 1;
            for n in model.nodes().iter().filter(|n| (n.z - zmin).abs() < 1e-9) {
                if d.devices.iter().any(|x| x.node_j == n.id.0) {
                    continue;
                }
                // Device needs a second node; reuse the lowest node as
                // j and expect the user to have a base node — here we
                // pair with itself is invalid, so only add when a node
                // exists directly below.
                if let Some(base) = model.nodes().iter().find(|b| {
                    (b.x - n.x).abs() < 1e-9 && (b.y - n.y).abs() < 1e-9 && b.z < n.z - 1e-9
                }) {
                    let mut dev = SeismicDevice {
                        id: next,
                        node_i: base.id.0,
                        node_j: n.id.0,
                        ..SeismicDevice::default()
                    };
                    dev.kind = d.iso.kind;
                    dev.k1 = d.iso.k1;
                    dev.k2 = d.iso.k2;
                    dev.qd = d.iso.qd;
                    dev.dy = d.iso.dy;
                    dev.radius = d.iso.radius;
                    dev.mu = d.iso.mu;
                    dev.weight = d.iso.weight;
                    dev.c_damp = d.iso.c_damp;
                    dev.alpha_exp = d.iso.alpha_exp;
                    dev.f_max = d.iso.f_max;
                    dev.design_disp = d.iso.design_disp_m;
                    d.devices.push(dev);
                    next += 1;
                }
            }
        }
        if ui.button(tr("Clear devices")).clicked() {
            d.devices.clear();
        }
        if ui.button(tr("Run isolation check")).clicked() {
            match viewport_poc::isolation::run(&d.iso) {
                Ok(out) => {
                    d.iso_outcome = Some(out);
                    d.error = None;
                }
                Err(e) => d.error = Some(e),
            }
        }
        if ui.button(tr("Export report (.md)")).clicked() {
            match viewport_poc::isolation::run(&d.iso) {
                Ok(out) => {
                    let path = std::env::temp_dir().join("isolation_design_report.md");
                    match std::fs::write(&path, out.report_markdown(&d.iso)) {
                        Ok(()) => {
                            d.error = Some(trf!(
                                "Report written to {}",
                                "报告已写入 {}",
                                path.display()
                            ));
                        }
                        Err(e) => d.error = Some(trf!("report: {e}", "报告：{e}")),
                    }
                }
                Err(e) => d.error = Some(e),
            }
        }
    });
    if let Some(out) = &d.iso_outcome {
        ui.label(trf!(
            "T-iso {} s · zeta {} · beta {} · D {} m · {} NG",
            "隔震周期 {} s · 等效阻尼 {} · 减震系数 β {} · 位移需求 {} m · {} 个 NG",
            fmt_num(out.iso.period_iso_s),
            fmt_num(out.iso.zeta_total),
            fmt_num(out.iso.beta),
            fmt_num(out.iso.disp_demand_m),
            out.n_ng()
        ));
        egui::Grid::new("iso_rows")
            .num_columns(5)
            .striped(true)
            .show(ui, |ui| {
                for h in ["Check", "Demand", "Limit", "Ratio", "Result"] {
                    ui.strong(tr(h));
                }
                ui.end_row();
                for r in out.all_rows() {
                    ui.label(trs(&r.name));
                    ui.label(trs(fmt_num(r.value)));
                    ui.label(trs(fmt_num(r.limit)));
                    let t = egui::RichText::new(trs(format!("{:.3}", r.ratio)));
                    ui.label(trs(if r.ratio > 1.0 {
                        t.color(theme::ng_color(ui.visuals().dark_mode))
                    } else {
                        t
                    }));
                    ui.label(trs(if r.ok { "OK" } else { "NG" }));
                    ui.end_row();
                }
            });
    }
    let rows = design_codes::isolation::Coefficients::provenance();
    theme::coeff_grid(
        ui,
        &rows,
        d.iso.coeff.fields_mut(),
        "iso_coeff",
        iso_en_label,
    );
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
                            t.color(theme::ng_color(ui.visuals().dark_mode))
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
                                    t.color(theme::ng_color(ui.visuals().dark_mode))
                                } else {
                                    t
                                }));
                                ui.label(trs(if m.ratio <= 1.0 { "OK" } else { "NG" }));
                                ui.end_row();
                            }
                        });
                });
            for w in &r.warnings {
                theme::warning_row(ui, tr(w));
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
        "isolation" => {
            let model = viewport_poc::isolation::isolation_demo_model();
            app.project.load_model("Isolation demo".into(), model);
            app.history.clear();
            app.rebuild_scene();
            app.open_seismic_tool(SeismicTool::Isolation);
            if let Some(d) = app.seismic.draft.as_mut() {
                d.iso_outcome = viewport_poc::isolation::run(&d.iso).ok();
            }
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
