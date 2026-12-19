//! Civil NX *Design › SRC Design* + *Plate/Wall RC* — building
//! design (round 4): SRC members (JGJ 138 style), plate/shell/wall
//! RC (Wood–Armer + punching, GB 50010 style) and frame column
//! effective-length K from connectivity.  Parameters, editable
//! coefficients (three groups, all partial), SRC member assignment,
//! plate/wall/punching assignment and Building Code Check with the
//! ratio colour map (members + plates) and result tables.
//!
//! Input lives in `LoadsData::building`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the
//! project).  Ribbon + command palette only (classic menu frozen).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::frame_length;
use design_codes::gb50010 as gb;
use design_codes::gb50017;
use design_codes::plate_rc;
use design_codes::src_design;
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::building_design::{
    BuildingDesignData, BuildingResults, PlateDesignParam, PunchingParam, SrcMemberParam,
    WallParam, frame_k,
};
use viewport_poc::edit_model::{EditModel, MemberId, NodeId};

use super::super::theme;
use super::p2::fmt_num;
use super::steel_intl::role_list;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BuildingTool {
    Parameters,
    Coefficients,
    SrcMembers,
    PlateWall,
    Perform,
}

impl BuildingTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [BuildingTool; 5] = [
        BuildingTool::Parameters,
        BuildingTool::Coefficients,
        BuildingTool::SrcMembers,
        BuildingTool::PlateWall,
        BuildingTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            BuildingTool::Parameters => "Building Design Parameters",
            BuildingTool::Coefficients => "Building Design Coefficients",
            BuildingTool::SrcMembers => "SRC Member Assignment",
            BuildingTool::PlateWall => "Plate/Wall RC Assignment",
            BuildingTool::Perform => "Building Code Check",
        }
    }
}

#[derive(Debug, Clone)]
pub struct BuildingDraft {
    pub tool: BuildingTool,
    pub data: BuildingDesignData,
    pub member: u32,
    pub src: SrcMemberParam,
    pub plate: u32,
    pub plate_param: PlateDesignParam,
    pub wall: WallParam,
    pub punch_node: u32,
    pub punch: PunchingParam,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct BuildingState {
    pub draft: Option<BuildingDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, BuildingResults)>,
    pub show_map: bool,
    pub report: Option<String>,
}

/// English grid labels (provenance labels are Chinese; shown on hover).
fn en_label(key: &str) -> &str {
    match key {
        // SRC (JGJ 138 style)
        "gamma0" => "Importance factor gamma0",
        "eps_cu_base" => "Ultimate concrete strain eps-cu base",
        "eps_cu_slope" => "eps-cu reduction per MPa above C50",
        "ea_min_mm" => "Additional eccentricity ea minimum (mm)",
        "ea_div" => "ea = h / divisor",
        "cm_a" => "Cm = a + b*M1/M2, a",
        "cm_b" => "Cm coefficient b",
        "eta_ns_den" => "eta-ns denominator",
        "zeta_c_k" => "zeta-c = k*fc*Aeq/N, k",
        "axial_comp_factor" => "Axial compression factor",
        "shear_conc_k" => "Shear concrete term k/(lambda+1)*ft*b*h0",
        "shear_conc_cap" => "Shear concrete coefficient cap alpha-cv",
        "shear_web_k" => "Shear steel-web term k*fa*tw*hw",
        "shear_n_comp" => "Shear axial-compression term +k*N",
        "shear_n_tens" => "Shear axial-tension term -k*N",
        "shear_n_cap_k" => "Shear N-term cap k*fc*A",
        "shear_lambda_min" => "Shear-span ratio lambda lower bound",
        "shear_lambda_max" => "Shear-span ratio lambda upper bound",
        "shear_section_k" => "Shear section limit concrete term k*beta-c*fc*b*h0",
        "shear_section_web_k" => "Shear section limit web term k*fa*tw*hw",
        "axial_ratio_steel_k" => "Axial-ratio denominator steel term k*fa*Aa",
        "axial_ratio_lim_g0" => "Axial-ratio limit, non-seismic",
        "axial_ratio_lim_g1" => "Axial-ratio limit, seismic grade 1",
        "axial_ratio_lim_g2" => "Axial-ratio limit, seismic grade 2",
        "axial_ratio_lim_g3" => "Axial-ratio limit, seismic grade 3",
        "axial_ratio_lim_g4" => "Axial-ratio limit, seismic grade 4",
        "rho_a_min" => "Minimum steel-shape ratio Aa/(b*h)",
        "rho_a_max" => "Maximum steel-shape ratio Aa/(b*h)",
        "rho_s_min" => "Minimum total longitudinal rebar ratio",
        "rho_s_max" => "Maximum total longitudinal rebar ratio",
        "rho_sv_min_k" => "Minimum stirrup ratio k*ft/fyv",
        "cover_shape_min" => "Minimum concrete cover to steel shape (mm)",
        "cover_min" => "Minimum rebar cover (mm)",
        "lambda_limit_l0b" => "Slenderness limit l0/min(b,h)",
        // Plate / wall RC + punching
        "rho_min" => "Plate minimum reinforcement ratio",
        "rho_min_k" => "Plate minimum ratio k*ft/fy",
        "rho_max" => "Plate maximum reinforcement ratio",
        "membrane_k" => "Membrane tension added rebar k*N/fy",
        "crack_alpha" => "Crack-width alpha-cr",
        "crack_cs_k" => "Crack cover term k*cs",
        "crack_deq_k" => "Crack diameter term k*deq/rho-te",
        "crack_lever_k" => "Crack sigma-s lever-arm factor k*h0",
        "w_lim" => "Crack width limit wlim (mm)",
        "punching_k" => "Punching capacity k*beta-h*ft*eta*um*h0",
        "punching_eta1_a" => "Punching eta1 = a + b/beta-s, a",
        "punching_eta1_b" => "Punching eta1 coefficient b",
        "punching_eta2_a" => "Punching eta2 = a + alpha-s*h0/(b*um), a",
        "punching_eta2_b" => "Punching eta2 denominator factor b",
        "punching_alpha_interior" => "Punching alpha-s, interior column",
        "punching_alpha_edge" => "Punching alpha-s, edge column",
        "punching_alpha_corner" => "Punching alpha-s, corner column",
        "punching_beta_h_800" => "Punching beta-h at h <= 800 mm",
        "punching_beta_h_2000" => "Punching beta-h at h >= 2000 mm",
        "punching_stirrup_k" => "Punching stirrup term k*fyv*Asv",
        "punching_section_k" => "Punching section limit k*beta-h*ft*eta*um*h0",
        "punching_moment_k" => "Punching unbalanced-moment factor (0 = off)",
        "wall_axial_factor" => "Wall strip axial factor",
        // Frame effective-length K
        "beam_factor_braced" => "Beam rotational stiffness factor, braced",
        "beam_factor_unbraced" => "Beam rotational stiffness factor, unbraced",
        "beam_factor_pinned" => "Beam factor, far end pinned",
        "column_i_factor" => "Column linear-stiffness reduction factor",
        "beam_i_factor" => "Beam linear-stiffness reduction factor",
        "alpha_fixed" => "Fixed-end alpha cap",
        "k_max" => "K cap (mechanism guard)",
        "k_min" => "K floor",
        k => k,
    }
}

impl ViewportApp {
    pub(crate) fn open_building_tool(&mut self, tool: BuildingTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().building.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let src = data
            .src_param_for(member)
            .cloned()
            .unwrap_or(SrcMemberParam {
                member,
                ..Default::default()
            });
        let plate = self
            .selected
            .plates()
            .first()
            .map(|p| p.0)
            .or_else(|| model.plates().plates.first().map(|p| p.id))
            .unwrap_or(0);
        let plate_param = data.plate_param_for(plate);
        let wall = data
            .walls
            .iter()
            .find(|w| w.plate == plate)
            .cloned()
            .unwrap_or(WallParam {
                plate,
                ..Default::default()
            });
        let punch_node = self
            .selected
            .nodes()
            .first()
            .map(|n| n.0)
            .or_else(|| data.punching.first().map(|p| p.node))
            .or_else(|| model.nodes().first().map(|n| n.id.0))
            .unwrap_or(0);
        let punch = data
            .punching
            .iter()
            .find(|p| p.node == punch_node)
            .cloned()
            .unwrap_or(PunchingParam {
                node: punch_node,
                ..Default::default()
            });
        self.building.draft = Some(BuildingDraft {
            tool,
            data,
            member,
            src,
            plate,
            plate_param,
            wall,
            punch_node,
            punch,
            error: None,
        });
    }

    pub(crate) fn perform_building_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::building_design::run(model, an)?;
        let n = r.n_ng();
        self.building.results = Some((model.revision(), r));
        Ok(n)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&BuildingResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.building
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.building.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export) = (false, false, false, false);
    let mut open_table: Option<super::panes::TableKind> = None;
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let sel_plates: Vec<u32> = app.selected.plates().iter().map(|p| p.0).collect();
    let sel_nodes: Vec<u32> = app.selected.nodes().iter().map(|n| n.0).collect();
    let mut show_map = app.building.show_map;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_building", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.building.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        let out = theme::apply_close_footer(ui, tool != BuildingTool::Perform);
        apply |= out.apply;
        close |= out.close;
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_building", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            match d.tool {
                BuildingTool::Parameters => parameters_ui(ui, &mut d, model),
                BuildingTool::Coefficients => coefficients_ui(ui, &mut d),
                BuildingTool::SrcMembers => src_ui(ui, &mut d, model, &sel_members),
                BuildingTool::PlateWall => {
                    plate_wall_ui(ui, &mut d, model, &sel_plates, &sel_nodes)
                }
                BuildingTool::Perform => perform_ui(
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
    app.building.show_map = show_map;
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.building = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::BuildingDesign);
    }
    if let Some(kind) = open_table {
        app.open_table(kind);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().building);
        let path = std::env::temp_dir().join("building_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.building.report = Some(path.display().to_string());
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
        app.building.draft = Some(d);
    }
}

fn rebar_combo(ui: &mut egui::Ui, lw: f32, label: &str, cur: &mut String, allow_empty: bool) {
    theme::form_row(ui, lw, tr(label), |ui| {
        egui::ComboBox::from_id_salt(label)
            .selected_text(trs(if cur.is_empty() {
                tr("Model default").to_string()
            } else {
                cur.clone()
            }))
            .show_ui(ui, |ui| {
                if allow_empty {
                    ui.selectable_value(cur, String::new(), tr("Model default"));
                }
                for g in gb::rebar_grades() {
                    ui.selectable_value(cur, g.name.to_string(), trs(g.name));
                }
            });
    });
}

fn steel_combo(ui: &mut egui::Ui, lw: f32, label: &str, cur: &mut String, allow_empty: bool) {
    theme::form_row(ui, lw, tr(label), |ui| {
        egui::ComboBox::from_id_salt(label)
            .selected_text(trs(if cur.is_empty() {
                tr("Model default").to_string()
            } else {
                cur.clone()
            }))
            .show_ui(ui, |ui| {
                if allow_empty {
                    ui.selectable_value(cur, String::new(), tr("Model default"));
                }
                for g in gb50017::GRADES {
                    ui.selectable_value(cur, g.name.to_string(), trs(g.name));
                }
            });
    });
}

fn concrete_combo(ui: &mut egui::Ui, lw: f32, label: &str, cur: &mut String, allow_empty: bool) {
    theme::form_row(ui, lw, tr(label), |ui| {
        egui::ComboBox::from_id_salt(label)
            .selected_text(trs(if cur.is_empty() {
                tr("Model default").to_string()
            } else {
                cur.clone()
            }))
            .show_ui(ui, |ui| {
                if allow_empty {
                    ui.selectable_value(cur, String::new(), tr("Model default"));
                }
                for g in gb::concrete_grades() {
                    ui.selectable_value(cur, g.name.to_string(), trs(g.name));
                }
            });
    });
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut BuildingDraft, model: &EditModel) {
    ui.label(theme::small(tr("Building design defaults: SRC members (JGJ 138 style), plate/wall RC and punching (GB 50010 style) and frame effective-length K. Every coefficient is partial (secondary sources) and editable in Building Design Coefficients; re-check against the printed standards. Biaxial SRC, joint core, shape local buckling and bond/studs are not modelled.")));
    let lw = theme::form_label_width(ui);
    rebar_combo(ui, lw, "Default rebar grade", &mut d.data.rebar, false);
    rebar_combo(
        ui,
        lw,
        "Default stirrup grade",
        &mut d.data.stirrup_grade,
        false,
    );
    steel_combo(
        ui,
        lw,
        "Default steel shape grade",
        &mut d.data.steel_grade,
        false,
    );
    concrete_combo(
        ui,
        lw,
        "Default concrete grade (plates)",
        &mut d.data.concrete_grade,
        false,
    );
    theme::num_row(ui, lw, "Default cover (mm)", &mut d.data.cover, 1.0);
    theme::num_row(
        ui,
        lw,
        "Default plate cover (mm)",
        &mut d.data.plate_cover,
        1.0,
    );
    theme::num_row(
        ui,
        lw,
        "Default bar diameter (mm)",
        &mut d.data.bar_dia,
        1.0,
    );
    theme::num_row(
        ui,
        lw,
        "Default stirrup diameter (mm)",
        &mut d.data.stirrup_dia,
        0.5,
    );
    theme::form_row(ui, lw, tr("Default stirrup legs"), |ui| {
        ui.add(egui::DragValue::new(&mut d.data.stirrup_legs).range(0..=8));
    });
    theme::num_row(
        ui,
        lw,
        "Default stirrup spacing (mm)",
        &mut d.data.stirrup_spacing,
        5.0,
    );
    theme::num_row(
        ui,
        lw,
        "Default SRC longitudinal ratio",
        &mut d.data.default_rho,
        0.001,
    );
    theme::num_row(
        ui,
        lw,
        "Default plate reinforcement ratio",
        &mut d.data.plate_default_rho,
        0.0005,
    );
    theme::form_row(ui, lw, tr("SRC mode"), |ui| {
        ui.checkbox(&mut d.data.design_mode, tr("Design required rebar"));
        ui.checkbox(&mut d.data.symmetric, tr("Symmetric reinforcement"));
    });
    theme::form_row(ui, lw, tr("Frame type (for K)"), |ui| {
        ui.radio_value(&mut d.data.frame_braced, true, tr("Braced (no sway)"));
        ui.radio_value(&mut d.data.frame_braced, false, tr("Unbraced (sway)"));
    });
    theme::form_row(ui, lw, tr("Seismic grade"), |ui| {
        egui::ComboBox::from_id_salt("building_seismic_grade")
            .selected_text(trs(match d.data.seismic_grade {
                0 => tr("Inherit").to_string(),
                g => g.to_string(),
            }))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut d.data.seismic_grade, 0, tr("Inherit"));
                for g in 1..=4u8 {
                    ui.selectable_value(&mut d.data.seismic_grade, g, trs(g.to_string()));
                }
            });
        ui.label(theme::small(trf!(
            "effective grade {}",
            "当前生效等级 {}",
            d.data.seismic_grade_of(model)
        )));
    });
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.label(theme::small(tr("ULS combinations (empty = all) drive SRC / plate / punching strength; quasi-permanent combinations drive the plate crack-width check (empty = no crack check). Both max and min sides are checked.")));
    ui.columns(2, |c| {
        c[0].strong(tr("ULS combinations"));
        role_list(&mut c[0], model, &mut d.data.combos_uls, "building_uls");
        c[1].strong(tr("Quasi-permanent combinations"));
        role_list(&mut c[1], model, &mut d.data.combos_quasi, "building_quasi");
    });
}

fn coefficients_ui(ui: &mut egui::Ui, d: &mut BuildingDraft) {
    ui.label(theme::small(tr("All coefficients are partial (secondary sources / memory): the status column shows partial for every value, hover shows the Chinese provenance label and source. Reset restores the code default of one value or of a whole group.")));
    ui.strong(tr("SRC coefficients (JGJ 138 style, partial)"));
    if theme::reset_code_button(ui, !d.data.coeff_src.is_default()) {
        d.data.coeff_src = Default::default();
    }
    let rows = src_design::Coefficients::provenance();
    theme::coeff_grid(
        ui,
        &rows,
        d.data.coeff_src.fields_mut(),
        "src_coeff",
        en_label,
    );
    ui.separator();
    ui.strong(tr("Plate/wall RC + punching coefficients (partial)"));
    if theme::reset_code_button(ui, !d.data.coeff_plate.is_default()) {
        d.data.coeff_plate = Default::default();
    }
    let rows = plate_rc::Coefficients::provenance();
    theme::coeff_grid(
        ui,
        &rows,
        d.data.coeff_plate.fields_mut(),
        "plate_coeff",
        en_label,
    );
    ui.separator();
    ui.strong(tr("Frame effective-length K coefficients (partial)"));
    if theme::reset_code_button(ui, !d.data.coeff_frame.is_default()) {
        d.data.coeff_frame = Default::default();
    }
    let rows = frame_length::Coefficients::provenance();
    theme::coeff_grid(
        ui,
        &rows,
        d.data.coeff_frame.fields_mut(),
        "frame_coeff",
        en_label,
    );
}

fn sync_src(d: &mut BuildingDraft) {
    let p = d.src.clone();
    match d.data.src_members.iter_mut().find(|x| x.member == p.member) {
        Some(x) => *x = p,
        None => d.data.src_members.push(p),
    }
}

fn src_ui(ui: &mut egui::Ui, d: &mut BuildingDraft, model: &EditModel, sel: &[u32]) {
    ui.label(theme::small(tr("Assign members as SRC (steel shape in concrete): concrete section override (0 = model section), shape dimensions, longitudinal rebar and stirrups (0 = model defaults), effective-length source and design/check mode. Only assigned members are checked as SRC; save the assignment before switching member.")));
    if model.members().is_empty() {
        ui.label(theme::small(tr("No members in the model.")));
        return;
    }
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Member"), |ui| {
        egui::ComboBox::from_id_salt("src_member")
            .selected_text(trs(d.member.to_string()))
            .show_ui(ui, |ui| {
                for m in model.members() {
                    ui.selectable_value(&mut d.member, m.id.0, trs(m.id.0.to_string()));
                }
            });
        if d.src.member != d.member {
            d.src = d
                .data
                .src_param_for(d.member)
                .cloned()
                .unwrap_or(SrcMemberParam {
                    member: d.member,
                    ..Default::default()
                });
        }
        ui.checkbox(&mut d.src.exclude, tr("Exclude"));
    });
    theme::num_row(
        ui,
        lw,
        "Concrete section b (m, 0 = model)",
        &mut d.src.sec_b,
        0.05,
    );
    theme::num_row(
        ui,
        lw,
        "Concrete section h (m, 0 = model)",
        &mut d.src.sec_h,
        0.05,
    );
    theme::num_row(ui, lw, "Shape depth hs (mm)", &mut d.src.shape_h, 10.0);
    theme::num_row(
        ui,
        lw,
        "Shape flange width bs (mm)",
        &mut d.src.shape_b,
        10.0,
    );
    theme::num_row(
        ui,
        lw,
        "Shape web thickness tw (mm)",
        &mut d.src.shape_tw,
        1.0,
    );
    theme::num_row(
        ui,
        lw,
        "Shape flange thickness tf (mm)",
        &mut d.src.shape_tf,
        1.0,
    );
    theme::num_row(
        ui,
        lw,
        "Shape centroid offset (mm)",
        &mut d.src.shape_offset,
        5.0,
    );
    theme::num_row(
        ui,
        lw,
        "As bottom (mm2, 0 = default ratio)",
        &mut d.src.as_bot,
        50.0,
    );
    theme::num_row(
        ui,
        lw,
        "As top (mm2, 0 = default ratio)",
        &mut d.src.as_top,
        50.0,
    );
    theme::num_row(
        ui,
        lw,
        "Stirrup Av/s (mm2/mm, 0 = from dia/legs/spacing)",
        &mut d.src.av_s,
        0.05,
    );
    theme::num_row(
        ui,
        lw,
        "Stirrup diameter (mm, 0 = default)",
        &mut d.src.stirrup_dia,
        0.5,
    );
    theme::form_row(ui, lw, tr("Stirrup legs (0 = default)"), |ui| {
        ui.add(egui::DragValue::new(&mut d.src.stirrup_legs).range(0..=8));
    });
    theme::num_row(
        ui,
        lw,
        "Stirrup spacing (mm, 0 = default)",
        &mut d.src.stirrup_spacing,
        5.0,
    );
    theme::num_row(ui, lw, "Cover (mm, 0 = default)", &mut d.src.cover, 1.0);
    theme::num_row(
        ui,
        lw,
        "Bar diameter (mm, 0 = default)",
        &mut d.src.bar_dia,
        1.0,
    );
    theme::num_row(ui, lw, "a_s (mm, 0 = auto)", &mut d.src.a_s, 1.0);
    rebar_combo(ui, lw, "Rebar grade", &mut d.src.rebar, true);
    rebar_combo(ui, lw, "Stirrup grade", &mut d.src.stirrup_grade, true);
    steel_combo(ui, lw, "Steel shape grade", &mut d.src.steel_grade, true);
    theme::num_row(
        ui,
        lw,
        "Shape fa override (MPa, 0 = grade)",
        &mut d.src.fa,
        5.0,
    );
    theme::form_row(ui, lw, tr("Effective-length source"), |ui| {
        ui.radio_value(&mut d.src.k_source, 0, tr("Manual K"));
        ui.radio_value(&mut d.src.k_source, 1, tr("Frame K"));
        ui.radio_value(&mut d.src.k_source, 2, tr("Explicit l0"));
    });
    theme::num_row(ui, lw, "Kx", &mut d.src.kx, 0.05);
    theme::num_row(ui, lw, "Ky", &mut d.src.ky, 0.05);
    theme::num_row(ui, lw, "l0x (m, 0 = K x length)", &mut d.src.l0x, 0.1);
    theme::num_row(ui, lw, "l0y (m, 0 = K x length)", &mut d.src.l0y, 0.1);
    theme::form_row(ui, lw, tr("Frame type"), |ui| {
        ui.radio_value(&mut d.src.braced, -1, tr("Inherit"));
        ui.radio_value(&mut d.src.braced, 1, tr("Braced"));
        ui.radio_value(&mut d.src.braced, 0, tr("Unbraced"));
    });
    theme::form_row(ui, lw, tr("Seismic grade"), |ui| {
        egui::ComboBox::from_id_salt("src_seismic_grade")
            .selected_text(trs(match d.src.seismic_grade {
                0 => tr("Inherit").to_string(),
                g => g.to_string(),
            }))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut d.src.seismic_grade, 0, tr("Inherit"));
                for g in 1..=4u8 {
                    ui.selectable_value(&mut d.src.seismic_grade, g, trs(g.to_string()));
                }
            });
    });
    theme::form_row(ui, lw, tr("Mode"), |ui| {
        ui.radio_value(&mut d.src.design_mode, -1, tr("Inherit"));
        ui.radio_value(&mut d.src.design_mode, 0, tr("Check"));
        ui.radio_value(&mut d.src.design_mode, 1, tr("Design"));
        ui.radio_value(&mut d.src.symmetric, -1, tr("Symmetric: inherit"));
        ui.radio_value(&mut d.src.symmetric, 1, tr("Symmetric"));
        ui.radio_value(&mut d.src.symmetric, 0, tr("Asymmetric"));
    });
    let braced = match d.src.braced {
        0 => false,
        1 => true,
        _ => d.data.frame_braced,
    };
    if let Some(fk) = frame_k(model, MemberId(d.member), braced) {
        ui.label(theme::small(trf!(
            "Frame K preview ({}): Kx {} (psi {} / {}) · Ky {} (psi {} / {}){}",
            "框架 K 预览（{}）：Kx {}（ψ {} / {}）· Ky {}（ψ {} / {}）{}",
            if braced { tr("braced") } else { tr("unbraced") },
            fmt_num(fk.kx),
            fmt_num(fk.psi_x[0]),
            fmt_num(fk.psi_x[1]),
            fmt_num(fk.ky),
            fmt_num(fk.psi_y[0]),
            fmt_num(fk.psi_y[1]),
            if fk.capped_x || fk.capped_y {
                tr(" · K capped (partial)")
            } else {
                ""
            }
        )));
    }
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Save member assignment")).clicked() {
            sync_src(d);
        }
        if !sel.is_empty() && ui.button(tr("Assign selected members")).clicked() {
            sync_src(d);
            for &id in sel {
                let mut p = d.src.clone();
                p.member = id;
                match d.data.src_members.iter_mut().find(|x| x.member == id) {
                    Some(x) => *x = p,
                    None => d.data.src_members.push(p),
                }
            }
        }
        if ui.button(tr("Remove assignment")).clicked() {
            d.data.src_members.retain(|p| p.member != d.member);
        }
    });
    ui.label(theme::small(trf!(
        "{} SRC member assignment(s) stored",
        "已存 {} 个 SRC 构件分配",
        d.data.src_members.len()
    )));
}

fn sync_plate(d: &mut BuildingDraft) {
    let p = d.plate_param.clone();
    let is_default = p
        == PlateDesignParam {
            plate: p.plate,
            ..Default::default()
        };
    match d.data.plates.iter_mut().find(|x| x.plate == p.plate) {
        Some(x) => *x = p,
        None => {
            if !is_default {
                d.data.plates.push(p);
            }
        }
    }
}

fn sync_wall(d: &mut BuildingDraft) {
    if let Some(x) = d.data.walls.iter_mut().find(|x| x.plate == d.wall.plate) {
        *x = d.wall.clone();
    }
}

fn sync_punch(d: &mut BuildingDraft) {
    if let Some(x) = d.data.punching.iter_mut().find(|x| x.node == d.punch.node) {
        *x = d.punch.clone();
    }
}

fn plate_wall_ui(
    ui: &mut egui::Ui,
    d: &mut BuildingDraft,
    model: &EditModel,
    sel_plates: &[u32],
    sel_nodes: &[u32],
) {
    ui.label(theme::small(tr("Plate/shell RC by Wood-Armer design moments per element point (centroid + nodes), wall equivalent-column-strip axial-flexure and punching shear at columns. Concrete plates are checked with the model defaults even without an entry; entries below override thickness, grades, cover and provided reinforcement (0 = default).")));
    let lw = theme::form_label_width(ui);
    if model.plates().plates.is_empty() {
        ui.label(theme::small(tr("No plates in the model.")));
    } else {
        ui.strong(tr("Plate RC"));
        theme::form_row(ui, lw, tr("Plate"), |ui| {
            egui::ComboBox::from_id_salt("plate_rc_plate")
                .selected_text(trs(d.plate.to_string()))
                .show_ui(ui, |ui| {
                    for p in &model.plates().plates {
                        ui.selectable_value(&mut d.plate, p.id, trs(p.id.to_string()));
                    }
                });
            if d.plate_param.plate != d.plate {
                d.plate_param = d.data.plate_param_for(d.plate);
                d.wall = d
                    .data
                    .walls
                    .iter()
                    .find(|w| w.plate == d.plate)
                    .cloned()
                    .unwrap_or(WallParam {
                        plate: d.plate,
                        ..Default::default()
                    });
            }
            ui.checkbox(&mut d.plate_param.exclude, tr("Exclude"));
        });
        theme::num_row(
            ui,
            lw,
            "Thickness (mm, 0 = plate)",
            &mut d.plate_param.thickness,
            5.0,
        );
        concrete_combo(
            ui,
            lw,
            "Concrete grade",
            &mut d.plate_param.concrete_grade,
            true,
        );
        rebar_combo(ui, lw, "Rebar grade", &mut d.plate_param.rebar, true);
        theme::num_row(
            ui,
            lw,
            "Cover bottom (mm, 0 = default)",
            &mut d.plate_param.cover_bot,
            1.0,
        );
        theme::num_row(
            ui,
            lw,
            "Cover top (mm, 0 = default)",
            &mut d.plate_param.cover_top,
            1.0,
        );
        theme::num_row(
            ui,
            lw,
            "Bar diameter (mm, 0 = default)",
            &mut d.plate_param.bar_dia,
            1.0,
        );
        theme::num_row(
            ui,
            lw,
            "Asx bottom (mm2/m, 0 = default ratio)",
            &mut d.plate_param.asx_bot,
            25.0,
        );
        theme::num_row(
            ui,
            lw,
            "Asy bottom (mm2/m, 0 = default ratio)",
            &mut d.plate_param.asy_bot,
            25.0,
        );
        theme::num_row(
            ui,
            lw,
            "Asx top (mm2/m, 0 = default ratio)",
            &mut d.plate_param.asx_top,
            25.0,
        );
        theme::num_row(
            ui,
            lw,
            "Asy top (mm2/m, 0 = default ratio)",
            &mut d.plate_param.asy_top,
            25.0,
        );
        ui.horizontal_wrapped(|ui| {
            if !sel_plates.is_empty() && ui.button(tr("Assign selected plates")).clicked() {
                sync_plate(d);
                for &id in sel_plates {
                    let mut p = d.plate_param.clone();
                    p.plate = id;
                    match d.data.plates.iter_mut().find(|x| x.plate == id) {
                        Some(x) => *x = p,
                        None => d.data.plates.push(p),
                    }
                }
            }
            if ui.button(tr("Remove plate entry")).clicked() {
                d.data.plates.retain(|p| p.plate != d.plate);
                d.plate_param = PlateDesignParam {
                    plate: d.plate,
                    ..Default::default()
                };
            }
        });
        sync_plate(d);
        ui.separator();
        ui.strong(tr("Wall strip (this plate)"));
        let has_wall = d.data.walls.iter().any(|w| w.plate == d.plate);
        ui.horizontal_wrapped(|ui| {
            if !has_wall && ui.button(tr("Add wall strip")).clicked() {
                d.wall.plate = d.plate;
                d.data.walls.push(d.wall.clone());
            }
            if has_wall && ui.button(tr("Remove wall strip")).clicked() {
                d.data.walls.retain(|w| w.plate != d.plate);
            }
            ui.checkbox(&mut d.wall.exclude, tr("Exclude"));
        });
        theme::num_row(ui, lw, "Strip width (m)", &mut d.wall.strip_width_m, 0.1);
        theme::num_row(
            ui,
            lw,
            "Effective length l0 (m, 0 = 3.0)",
            &mut d.wall.l0_m,
            0.1,
        );
        theme::num_row(
            ui,
            lw,
            "As per face (mm2, 0 = default ratio)",
            &mut d.wall.as_face,
            50.0,
        );
        theme::num_row(ui, lw, "a_s (mm, 0 = auto)", &mut d.wall.a_s, 1.0);
        concrete_combo(
            ui,
            lw,
            "Wall concrete grade",
            &mut d.wall.concrete_grade,
            true,
        );
        rebar_combo(ui, lw, "Wall rebar grade", &mut d.wall.rebar, true);
        sync_wall(d);
        ui.label(theme::small(trf!(
            "{} plate entr(ies) · {} wall strip(s) stored",
            "已存 {} 个板条目 · {} 个墙条带",
            d.data.plates.len(),
            d.data.walls.len()
        )));
    }
    ui.separator();
    ui.strong(tr("Punching shear (column at node)"));
    if model.nodes().is_empty() {
        ui.label(theme::small(tr("No nodes in the model.")));
        return;
    }
    theme::form_row(ui, lw, tr("Node"), |ui| {
        egui::ComboBox::from_id_salt("punching_node")
            .selected_text(trs(d.punch_node.to_string()))
            .show_ui(ui, |ui| {
                for n in model.nodes() {
                    ui.selectable_value(&mut d.punch_node, n.id.0, trs(n.id.0.to_string()));
                }
            });
        if d.punch.node != d.punch_node {
            d.punch = d
                .data
                .punching
                .iter()
                .find(|p| p.node == d.punch_node)
                .cloned()
                .unwrap_or(PunchingParam {
                    node: d.punch_node,
                    ..Default::default()
                });
        }
        ui.checkbox(&mut d.punch.exclude, tr("Exclude"));
    });
    theme::num_row(ui, lw, "Column cx (mm)", &mut d.punch.cx_mm, 10.0);
    theme::num_row(ui, lw, "Column cy (mm)", &mut d.punch.cy_mm, 10.0);
    theme::form_row(ui, lw, tr("Column position"), |ui| {
        ui.radio_value(&mut d.punch.position, 0, tr("Interior"));
        ui.radio_value(&mut d.punch.position, 1, tr("Edge"));
        ui.radio_value(&mut d.punch.position, 2, tr("Corner"));
    });
    theme::num_row(
        ui,
        lw,
        "Slab thickness (mm, 0 = plates at node)",
        &mut d.punch.thickness_mm,
        5.0,
    );
    theme::num_row(ui, lw, "a_s (mm, 0 = auto)", &mut d.punch.a_s_mm, 1.0);
    concrete_combo(
        ui,
        lw,
        "Punching concrete grade",
        &mut d.punch.concrete_grade,
        true,
    );
    theme::num_row(
        ui,
        lw,
        "Fl override (kN, 0 = column axial jump)",
        &mut d.punch.fl_override_kn,
        10.0,
    );
    theme::num_row(
        ui,
        lw,
        "Moment override (kN*m, 0 = auto)",
        &mut d.punch.moment_override_knm,
        5.0,
    );
    theme::num_row(
        ui,
        lw,
        "Stirrup Asv total (mm2)",
        &mut d.punch.asv_mm2,
        25.0,
    );
    let has_punch = d.data.punching.iter().any(|p| p.node == d.punch_node);
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Save punching column")).clicked() {
            sync_punch(d);
            if !has_punch {
                d.data.punching.push(d.punch.clone());
            }
        }
        if !sel_nodes.is_empty() && ui.button(tr("Assign selected nodes")).clicked() {
            for &id in sel_nodes {
                let mut p = d.punch.clone();
                p.node = id;
                match d.data.punching.iter_mut().find(|x| x.node == id) {
                    Some(x) => *x = p,
                    None => d.data.punching.push(p),
                }
            }
        }
        if has_punch && ui.button(tr("Remove punching column")).clicked() {
            d.data.punching.retain(|p| p.node != d.punch_node);
        }
    });
    sync_punch(d);
    ui.label(theme::small(trf!(
        "{} punching column(s) stored",
        "已存 {} 个冲切柱",
        d.data.punching.len()
    )));
}

fn ratio_cell(ui: &mut egui::Ui, ratio: f64) {
    let t = egui::RichText::new(trs(format!("{ratio:.3}")));
    ui.label(trs(if ratio > 1.0 {
        t.color(theme::ng_color(ui.visuals().dark_mode))
    } else {
        t
    }));
}

fn perform_ui(
    ui: &mut egui::Ui,
    res: Option<&BuildingResults>,
    perform: &mut bool,
    export: &mut bool,
    open_table: &mut Option<super::panes::TableKind>,
    show_map: &mut bool,
) {
    use super::panes::TableKind;
    ui.label(theme::small(tr("SRC checks per assigned member (flexure / eccentric compression N-M, axial stability, shear, axial ratio, detailing), plate Wood-Armer flexure + crack width + minimum reinforcement, wall strip axial-flexure and punching shear. Set parameters, assignments and combinations first; the check runs in the background with editing locked.")));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Building Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("SRC result table")))
            .clicked()
        {
            *open_table = Some(TableKind::SrcResult);
        }
        if ui
            .add_enabled(
                res.is_some(),
                egui::Button::new(tr("Plate RC result table")),
            )
            .clicked()
        {
            *open_table = Some(TableKind::PlateRcResult);
        }
        if ui
            .add_enabled(
                res.is_some(),
                egui::Button::new(tr("Punching result table")),
            )
            .clicked()
        {
            *open_table = Some(TableKind::PunchingResult);
        }
        ui.checkbox(show_map, tr("Building Result Diagram (ratio map)"));
    });
    match res {
        None => {
            ui.label(theme::small(tr(
                "No current building result (run Building Code Check).",
            )));
        }
        Some(r) => {
            ui.label(trf!(
                "{} SRC member(s) · {} plate(s) · {} punching column(s) · {} NG · {} skipped",
                "{} 个 SRC 构件 · {} 块板 · {} 个冲切柱 · {} 个 NG · 跳过 {} 个",
                r.src_members.len(),
                r.plates.len(),
                r.punching.len(),
                r.n_ng(),
                r.n_skipped
            ));
            if !r.src_members.is_empty() {
                ui.strong(tr("SRC members"));
                egui::ScrollArea::vertical()
                    .id_salt("building_src")
                    .max_height(220.0)
                    .show(ui, |ui| {
                        egui::Grid::new("building_src_grid")
                            .num_columns(7)
                            .striped(true)
                            .show(ui, |ui| {
                                for h in [
                                    "Member",
                                    "Section",
                                    "Governing check",
                                    "Ratio",
                                    "Combination",
                                    "As req bot/top (mm2)",
                                    "Result",
                                ] {
                                    ui.strong(tr(h));
                                }
                                ui.end_row();
                                for m in &r.src_members {
                                    ui.label(trs(m.member.to_string()));
                                    ui.label(trs(&m.section));
                                    ui.label(tr(m.governing.map(|k| k.label()).unwrap_or("—")));
                                    ratio_cell(ui, m.ratio);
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
            }
            if !r.plates.is_empty() {
                ui.strong(tr("Plates / walls"));
                egui::ScrollArea::vertical()
                    .id_salt("building_plates")
                    .max_height(220.0)
                    .show(ui, |ui| {
                        egui::Grid::new("building_plate_grid")
                            .num_columns(7)
                            .striped(true)
                            .show(ui, |ui| {
                                for h in [
                                    "Plate",
                                    "Concrete",
                                    "h (mm)",
                                    "Governing check",
                                    "Ratio",
                                    "Combination",
                                    "Result",
                                ] {
                                    ui.strong(tr(h));
                                }
                                ui.end_row();
                                for p in &r.plates {
                                    ui.label(trs(p.plate.to_string()));
                                    ui.label(trs(&p.concrete));
                                    ui.label(trs(fmt_num(p.thickness_mm)));
                                    ui.label(tr(p.governing.map(|k| k.label()).unwrap_or("—")));
                                    ratio_cell(ui, p.ratio);
                                    ui.label(trs(&p.combo));
                                    ui.label(trs(if p.ratio <= 1.0 { "OK" } else { "NG" }));
                                    ui.end_row();
                                }
                            });
                    });
            }
            if !r.punching.is_empty() {
                ui.strong(tr("Punching"));
                egui::Grid::new("building_punch_grid")
                    .num_columns(6)
                    .striped(true)
                    .show(ui, |ui| {
                        for h in [
                            "Node",
                            "Fl (kN)",
                            "Capacity (kN)",
                            "Ratio",
                            "Combination",
                            "Result",
                        ] {
                            ui.strong(tr(h));
                        }
                        ui.end_row();
                        for p in &r.punching {
                            ui.label(trs(p.node.to_string()));
                            ui.label(trs(fmt_num(p.fl_kn)));
                            ui.label(trs(fmt_num(p.capacity_kn)));
                            ratio_cell(ui, p.ratio);
                            ui.label(trs(&p.combo));
                            ui.label(trs(if p.ratio <= 1.0 { "OK" } else { "NG" }));
                            ui.end_row();
                        }
                    });
            }
            for w in &r.warnings {
                theme::warning_row(ui, tr(w));
            }
        }
    }
}

// ── Viewport overlay: ratio colour map (members + plates) ──────────────

pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    if !app.building.show_map {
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
    let font = egui::FontId::proportional(11.0);
    // Plates first (filled, translucent), then members on top.
    let plate_ratios = r.plate_ratios();
    let mut last_label: Option<egui::Pos2> = None;
    for p in &model.plates().plates {
        let Some(&q) = plate_ratios.get(&p.id) else {
            continue;
        };
        let pts: Vec<egui::Pos2> = p
            .nodes
            .iter()
            .filter_map(|&n| model.node(NodeId(n)))
            .filter_map(|n| proj([n.x, n.y, n.z]))
            .collect();
        if pts.len() < 3 {
            continue;
        }
        let c = super::p9::ratio_color(q);
        let fill = egui::Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), 150);
        painter.add(egui::Shape::convex_polygon(
            pts.clone(),
            fill,
            egui::Stroke::new(1.5_f32, c),
        ));
        let at = pts.iter().fold(egui::Vec2::ZERO, |a, p| a + p.to_vec2()) / pts.len() as f32;
        let at = egui::pos2(at.x, at.y);
        if last_label.is_some_and(|l| (l - at).length() < 34.0) {
            continue;
        }
        last_label = Some(at);
        crate::ui::labels::text(
            painter,
            at,
            egui::Align2::CENTER_CENTER,
            format!("{q:.2}"),
            font.clone(),
            c,
            crate::ui::labels::PRIO_VALUE,
        );
    }
    let ratios = r.member_ratios();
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
    for p in &r.punching {
        if let Some(n) = model.node(NodeId(p.node))
            && let Some(at) = proj([n.x, n.y, n.z])
        {
            painter.circle_stroke(
                at,
                9.0,
                egui::Stroke::new(2.5_f32, super::p9::ratio_color(p.ratio)),
            );
            crate::ui::labels::text(
                painter,
                at + egui::vec2(0.0, 12.0),
                egui::Align2::CENTER_TOP,
                format!("{:.2}", p.ratio),
                font.clone(),
                super::p9::ratio_color(p.ratio),
                crate::ui::labels::PRIO_VALUE,
            );
        }
    }
    let x0 = rect.left() + 12.0;
    let y0 = rect.top() + 118.0;
    painter.text(
        egui::pos2(x0, y0),
        egui::Align2::LEFT_TOP,
        tr("Building design (SRC / plate-wall RC / punching, partial): governing ratio"),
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

pub(crate) fn src_model_rows(model: &EditModel) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let data = &model.loads().building;
    let header = [
        "Member",
        "Assigned",
        "Section b x h (m)",
        "Shape hs x bs x tw x tf (mm)",
        "As bot/top (mm2)",
        "Av/s (mm2/mm)",
        "K source",
        "Kx / Ky",
        "l0x / l0y (m)",
        "Mode",
    ]
    .map(s)
    .to_vec();
    let rows = model
        .members()
        .iter()
        .map(|m| match data.src_param_for(m.id.0) {
            Some(p) => vec![
                m.id.0.to_string(),
                if p.exclude {
                    "excluded".into()
                } else {
                    "yes".into()
                },
                format!("{} x {}", fmt_num(p.sec_b), fmt_num(p.sec_h)),
                format!(
                    "{} x {} x {} x {}",
                    fmt_num(p.shape_h),
                    fmt_num(p.shape_b),
                    fmt_num(p.shape_tw),
                    fmt_num(p.shape_tf)
                ),
                format!("{} / {}", fmt_num(p.as_bot), fmt_num(p.as_top)),
                fmt_num(p.av_s),
                match p.k_source {
                    1 => "frame K".into(),
                    2 => "explicit l0".into(),
                    _ => "manual K".into(),
                },
                format!("{} / {}", fmt_num(p.kx), fmt_num(p.ky)),
                format!("{} / {}", fmt_num(p.l0x), fmt_num(p.l0y)),
                match p.design_mode {
                    0 => "check".into(),
                    1 => "design".into(),
                    _ => "inherit".into(),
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
                "-".into(),
                "-".into(),
                "-".into(),
            ],
        })
        .collect();
    (header, rows)
}

pub(crate) fn src_result_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let Some(r) = current_results(app) else {
        return (
            vec![s(
                "(no current SRC result — Design > SRC Design > SRC Code Check)",
            )],
            Vec::new(),
        );
    };
    let header = [
        "Member",
        "Position",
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
        .src_rows
        .iter()
        .map(|x| {
            vec![
                x.member.to_string(),
                match x.position {
                    0 => "i".into(),
                    1 => "mid".into(),
                    _ => "j".into(),
                },
                viewport_poc::i18n::tr(x.kind.label()).to_string(),
                viewport_poc::i18n::tr(x.kind.clause()).to_string(),
                fmt_num(x.demand),
                fmt_num(x.capacity),
                format!("{:.3}", x.ratio),
                x.combo.clone(),
                if x.ratio <= 1.0 {
                    "OK".into()
                } else {
                    "NG".into()
                },
            ]
        })
        .collect();
    (header, rows)
}

pub(crate) fn plate_model_rows(model: &EditModel) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let data = &model.loads().building;
    let header = [
        "Plate",
        "Entry",
        "Thickness (mm)",
        "Concrete",
        "Cover bot/top (mm)",
        "Asx bot/top (mm2/m)",
        "Asy bot/top (mm2/m)",
        "Wall strip",
    ]
    .map(s)
    .to_vec();
    let rows = model
        .plates()
        .plates
        .iter()
        .map(|pl| {
            let p = data.plate_param_for(pl.id);
            let has_entry = data.plates.iter().any(|x| x.plate == pl.id);
            let wall = data.walls.iter().find(|w| w.plate == pl.id);
            vec![
                pl.id.to_string(),
                if p.exclude {
                    "excluded".into()
                } else if has_entry {
                    "yes".into()
                } else {
                    "default".into()
                },
                if p.thickness > 0.0 {
                    fmt_num(p.thickness)
                } else {
                    fmt_num(pl.thickness * 1000.0)
                },
                if p.concrete_grade.is_empty() {
                    "-".into()
                } else {
                    p.concrete_grade.clone()
                },
                format!("{} / {}", fmt_num(p.cover_bot), fmt_num(p.cover_top)),
                format!("{} / {}", fmt_num(p.asx_bot), fmt_num(p.asx_top)),
                format!("{} / {}", fmt_num(p.asy_bot), fmt_num(p.asy_top)),
                match wall {
                    Some(w) => format!("{} m", fmt_num(w.strip_width_m)),
                    None => "-".into(),
                },
            ]
        })
        .collect();
    (header, rows)
}

pub(crate) fn plate_result_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let Some(r) = current_results(app) else {
        return (
            vec![s(
                "(no current plate RC result — Design > Plate/Wall RC > Building Code Check)",
            )],
            Vec::new(),
        );
    };
    let header = [
        "Plate",
        "Point",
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
        .plate_rows
        .iter()
        .filter(|x| x.plate > 0)
        .map(|x| {
            vec![
                x.plate.to_string(),
                match x.point {
                    0 => "centroid".into(),
                    n => format!("node {n}"),
                },
                viewport_poc::i18n::tr(x.kind.label()).to_string(),
                viewport_poc::i18n::tr(x.kind.clause()).to_string(),
                fmt_num(x.demand),
                fmt_num(x.capacity),
                format!("{:.3}", x.ratio),
                x.combo.clone(),
                if x.ratio <= 1.0 {
                    "OK".into()
                } else {
                    "NG".into()
                },
            ]
        })
        .collect();
    (header, rows)
}

pub(crate) fn punching_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let header = [
        "Node",
        "Column cx x cy (mm)",
        "Position",
        "Fl (kN)",
        "Capacity (kN)",
        "um (mm)",
        "eta",
        "Ratio",
        "Combination",
        "Result",
    ]
    .map(s)
    .to_vec();
    let Some(model) = app.project.model.as_ref() else {
        return (header, Vec::new());
    };
    let data = &model.loads().building;
    let res = current_results(app);
    let rows = data
        .punching
        .iter()
        .map(|p| {
            let r = res.and_then(|r| r.punching.iter().find(|x| x.node == p.node));
            vec![
                p.node.to_string(),
                format!("{} x {}", fmt_num(p.cx_mm), fmt_num(p.cy_mm)),
                match p.position {
                    1 => "edge".into(),
                    2 => "corner".into(),
                    _ => "interior".into(),
                },
                r.map(|x| fmt_num(x.fl_kn)).unwrap_or_else(|| "-".into()),
                r.map(|x| fmt_num(x.capacity_kn))
                    .unwrap_or_else(|| "-".into()),
                r.map(|x| fmt_num(x.um_mm)).unwrap_or_else(|| "-".into()),
                r.map(|x| format!("{:.3}", x.eta))
                    .unwrap_or_else(|| "-".into()),
                r.map(|x| format!("{:.3}", x.ratio))
                    .unwrap_or_else(|| "-".into()),
                r.map(|x| x.combo.clone()).unwrap_or_else(|| "-".into()),
                match r {
                    Some(x) if x.ratio <= 1.0 => "OK".into(),
                    Some(_) => "NG".into(),
                    None => "-".into(),
                },
            ]
        })
        .collect();
    (header, rows)
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_BUILDING_DEMO=<scenario>` (debug builds only): `params`,
/// `coeff`, `src`, `plate`, `results`, `map`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_BUILDING_DEMO") else {
        return;
    };
    let plate_scenario = matches!(scenario.as_str(), "plate" | "results" | "map");
    let model = if plate_scenario {
        viewport_poc::building_design::plate_demo_model()
    } else {
        viewport_poc::building_design::building_demo_model()
    };
    app.project.load_model(
        if plate_scenario {
            "Building plate demo".into()
        } else {
            "Building design demo".into()
        },
        model,
    );
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.building.pin_right = true;
    app.camera.set_view(viewport_poc::camera::StandardView::Iso);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_building_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::SrcDesign;
            app.open_building_tool(BuildingTool::Parameters);
        }
        "coeff" => {
            app.table_kind = TableKind::SrcDesign;
            app.open_building_tool(BuildingTool::Coefficients);
        }
        "src" => {
            app.table_kind = TableKind::SrcDesign;
            app.open_building_tool(BuildingTool::SrcMembers);
        }
        "plate" => {
            app.table_kind = TableKind::PlateRcDesign;
            app.open_building_tool(BuildingTool::PlateWall);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::PlateRcResult;
            app.open_building_tool(BuildingTool::Perform);
        }
        "map" => {
            run(app);
            app.fit_view_tight(2.4);
            app.building.show_map = true;
            app.table_kind = TableKind::SrcResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in BuildingTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::building_design::building_demo_model();
        let (h, rows) = src_model_rows(&m);
        assert_eq!(rows.len(), m.n_members());
        assert!(rows.iter().all(|r| r.len() == h.len()));
        let slab = viewport_poc::building_design::plate_demo_model();
        let (h, rows) = plate_model_rows(&slab);
        assert_eq!(rows.len(), 16);
        assert!(rows.iter().all(|r| r.len() == h.len()));
        for rows in [
            src_design::Coefficients::provenance(),
            plate_rc::Coefficients::provenance(),
            frame_length::Coefficients::provenance(),
        ] {
            for r in rows {
                assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
                assert!(
                    viewport_poc::i18n::zh(en_label(r.key)).is_some(),
                    "no Chinese label for {}",
                    r.key
                );
            }
        }
    }

    /// Every literal passed to `tr` here, and every tool / check
    /// label, has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("building.rs");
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
        for t in BuildingTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        for k in src_design::CheckKind::ALL {
            for lit in [k.label(), k.clause()] {
                if viewport_poc::i18n::zh(lit).is_none() {
                    missing.push(lit.to_string());
                }
            }
        }
        for k in plate_rc::CheckKind::ALL {
            for lit in [k.label(), k.clause()] {
                if viewport_poc::i18n::zh(lit).is_none() {
                    missing.push(lit.to_string());
                }
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }
}
