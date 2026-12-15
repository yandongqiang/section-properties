//! Civil NX *Design › Bridge Design* — bridge design deepening
//! (round 4 bridge-leaning): steel fatigue (detail categories, Miner
//! damage), stiffeners & local stability, JTG 3362 style crack width
//! (PSC/RC + composite deck) and bearing / expansion-joint selection.
//! Parameters, editable coefficients (all partial), member/node
//! assignment and Bridge Code Check with the ratio colour map and
//! result tables.
//!
//! Input lives in `LoadsData::bridge_design`; every change goes
//! through [`ViewportApp::commit_prop`] (one undo step, saved with
//! the project).  Ribbon + command palette only (classic menu frozen).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::bridge_design as bd;
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::bridge_design::{
    BearingParam, BridgeDesignData, BridgeResults, CrackParam, FatigueParam, StiffenerParam,
};
use viewport_poc::edit_model::{EditModel, NodeId};

use super::super::theme;
use super::p2::fmt_num;
use super::steel_intl::{coeff_grid, reset, role_list};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BridgeDesignTool {
    Parameters,
    Coefficients,
    Fatigue,
    Stiffeners,
    CrackBearing,
    Perform,
}

impl BridgeDesignTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [BridgeDesignTool; 6] = [
        BridgeDesignTool::Parameters,
        BridgeDesignTool::Coefficients,
        BridgeDesignTool::Fatigue,
        BridgeDesignTool::Stiffeners,
        BridgeDesignTool::CrackBearing,
        BridgeDesignTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            BridgeDesignTool::Parameters => "Bridge Design Parameters",
            BridgeDesignTool::Coefficients => "Bridge Design Coefficients",
            BridgeDesignTool::Fatigue => "Fatigue Detail Assignment",
            BridgeDesignTool::Stiffeners => "Stiffener Assignment",
            BridgeDesignTool::CrackBearing => "Crack Width / Bearing Assignment",
            BridgeDesignTool::Perform => "Bridge Code Check",
        }
    }
}

#[derive(Debug, Clone)]
pub struct BridgeDesignDraft {
    pub tool: BridgeDesignTool,
    pub data: BridgeDesignData,
    pub member: u32,
    pub fatigue: FatigueParam,
    pub stiffener: StiffenerParam,
    pub crack: CrackParam,
    pub node: u32,
    pub bearing: BearingParam,
    /// Histogram editor text: one "range cycles" pair per line.
    pub histogram_text: String,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct BridgeDesignState {
    pub draft: Option<BridgeDesignDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, BridgeResults)>,
    pub show_map: bool,
    pub report: Option<String>,
}

/// English grid labels (provenance labels are Chinese; shown on hover).
fn en_label(key: &str) -> &str {
    match key {
        "fatigue_ref_cycles" => "Fatigue reference cycles NC",
        "fatigue_slope_m1" => "Fatigue S-N slope m1",
        "fatigue_slope_m2" => "Fatigue S-N slope m2 below knee",
        "fatigue_knee_cycles" => "Fatigue knee cycles ND",
        "fatigue_cutoff_cycles" => "Fatigue cut-off cycles NL",
        "fatigue_gamma" => "Fatigue resistance factor gamma-Mf",
        "fatigue_damage_limit" => "Fatigue damage limit Dlim",
        "fatigue_design_life_years" => "Fatigue design life (years)",
        "stiff_spacing_hw_mult" => "Transverse stiffener spacing limit (x hw)",
        "stiff_spacing_abs_max" => "Transverse stiffener spacing cap (mm)",
        "stiff_required_slenderness" => "Stiffeners required above hw/tw",
        "stiff_inertia_coeff" => "Stiffener inertia requirement coefficient",
        "stiff_outstand_coeff" => "Stiffener outstand limit coefficient",
        "long_stiff_spacing_coeff" => "Longitudinal stiffener spacing coefficient",
        "flange_outstand_coeff" => "Flange outstand limit coefficient",
        "plate_buckling_const" => "Plate buckling constant pi2/12(1-nu2)",
        "shear_buckling_factor" => "Web shear buckling resistance factor",
        "patch_length_factor" => "Patch loading effective length factor",
        "patch_capacity_coeff" => "Patch loading capacity coefficient",
        "poisson_ratio" => "Steel Poisson ratio nu",
        "crack_c1_ribbed" => "Crack C1 ribbed bars",
        "crack_c1_plain" => "Crack C1 plain bars / strands",
        "crack_c2_coef" => "Crack C2 long-term increment",
        "crack_c3_flexure" => "Crack C3 flexure",
        "crack_c3_tension" => "Crack C3 axial tension",
        "crack_cover_max" => "Crack formula cover cap (mm)",
        "crack_rho_te_min" => "Crack rho-te floor",
        "crack_denom_a" => "Crack denominator constant a",
        "crack_denom_b" => "Crack denominator coefficient b",
        "crack_limit_rc" => "Crack width limit RC / class B (mm)",
        "crack_limit_strand" => "Crack width limit class B strands (mm)",
        "deck_tension_depth_factor" => "Deck effective tension depth factor",
        "deck_sigma_s_limit" => "Deck steel stress limit for required As (MPa)",
        "bearing_capacity_factor" => "Bearing capacity factor",
        "bearing_rubber_pressure" => "Laminated rubber bearing pressure (MPa)",
        "bearing_pot_pressure" => "Pot bearing pressure (MPa)",
        "bearing_spherical_pressure" => "Spherical bearing pressure (MPa)",
        "thermal_alpha" => "Thermal expansion coefficient alpha (1/C)",
        "movement_shrinkage_strain" => "Movement shrinkage strain",
        "movement_creep_strain" => "Movement creep strain",
        "joint_gap_margin" => "Joint gap installation margin per side (mm)",
        "joint_gap_min" => "Joint gap minimum (mm)",
        k => k,
    }
}

fn histogram_text(p: &FatigueParam) -> String {
    p.histogram
        .iter()
        .map(|b| format!("{} {}", b[0], b[1]))
        .collect::<Vec<_>>()
        .join("\n")
}

fn parse_histogram(text: &str) -> Result<Vec<[f64; 2]>, String> {
    let mut out = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.len() != 2 {
            return Err(trf!(
                "histogram line '{line}': expected 'range cycles'",
                "直方图行 '{line}'：应为 '应力幅 循环次数'",
                line = line
            ));
        }
        let range: f64 = parts[0].parse().map_err(|_| {
            trf!(
                "histogram line '{line}': bad stress range",
                "直方图行 '{line}'：应力幅无效",
                line = line
            )
        })?;
        let cycles: f64 = parts[1].parse().map_err(|_| {
            trf!(
                "histogram line '{line}': bad cycles",
                "直方图行 '{line}'：循环次数无效",
                line = line
            )
        })?;
        out.push([range, cycles]);
    }
    Ok(out)
}

impl ViewportApp {
    pub(crate) fn open_bridge_design_tool(&mut self, tool: BridgeDesignTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().bridge_design.clone();
        let member = self
            .selected
            .members()
            .first()
            .map(|m| m.0)
            .or_else(|| model.members().first().map(|m| m.id.0))
            .unwrap_or(0);
        let fatigue = data
            .fatigue
            .iter()
            .find(|p| p.member == member)
            .cloned()
            .unwrap_or(FatigueParam {
                member,
                ..Default::default()
            });
        let stiffener = data
            .stiffeners
            .iter()
            .find(|p| p.member == member)
            .cloned()
            .unwrap_or(StiffenerParam {
                member,
                ..Default::default()
            });
        let crack = data
            .cracks
            .iter()
            .find(|p| p.member == member)
            .cloned()
            .unwrap_or(CrackParam {
                member,
                ..Default::default()
            });
        let node = self
            .selected
            .nodes()
            .first()
            .map(|n| n.0)
            .or_else(|| data.bearings.first().map(|p| p.node))
            .or_else(|| model.nodes().first().map(|n| n.id.0))
            .unwrap_or(0);
        let bearing = data
            .bearings
            .iter()
            .find(|p| p.node == node)
            .cloned()
            .unwrap_or(BearingParam {
                node,
                ..Default::default()
            });
        let histogram_text = histogram_text(&fatigue);
        self.bridge_design.draft = Some(BridgeDesignDraft {
            tool,
            data,
            member,
            fatigue,
            stiffener,
            crack,
            node,
            bearing,
            histogram_text,
            error: None,
        });
    }

    pub(crate) fn perform_bridge_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::bridge_design::run(model, an)?;
        let n = r.n_ng();
        self.bridge_design.results = Some((model.revision(), r));
        Ok(n)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&BridgeResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.bridge_design
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.bridge_design.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export) = (false, false, false, false);
    let mut open_table: Option<super::panes::TableKind> = None;
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let sel_nodes: Vec<u32> = app.selected.nodes().iter().map(|n| n.0).collect();
    let mut show_map = app.bridge_design.show_map;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_bridge_design", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.bridge_design.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != BridgeDesignTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_bridge_design", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(640.0);
            match d.tool {
                BridgeDesignTool::Parameters => parameters_ui(ui, &mut d, model),
                BridgeDesignTool::Coefficients => coefficients_ui(ui, &mut d),
                BridgeDesignTool::Fatigue => fatigue_ui(ui, &mut d, model, &sel_members),
                BridgeDesignTool::Stiffeners => stiffener_ui(ui, &mut d, model, &sel_members),
                BridgeDesignTool::CrackBearing => {
                    crack_bearing_ui(ui, &mut d, model, &sel_members, &sel_nodes)
                }
                BridgeDesignTool::Perform => perform_ui(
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
    app.bridge_design.show_map = show_map;
    if apply {
        match parse_histogram(&d.histogram_text) {
            Ok(hist) => {
                d.fatigue.histogram = hist;
                sync_all(&mut d);
                match d.data.validate() {
                    Ok(()) => {
                        let data = d.data.clone();
                        let label = trf!(
                            "{}: applied",
                            "{}：已应用",
                            viewport_poc::i18n::trs(d.tool.label())
                        );
                        if app.commit_prop(label, |m| m.edit_loads(|l| l.bridge_design = data)) {
                            d.error = None;
                        }
                    }
                    Err(e) => d.error = Some(e),
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::BridgeDesign);
    }
    if let Some(kind) = open_table {
        app.open_table(kind);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().bridge_design);
        let path = std::env::temp_dir().join("bridge_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.bridge_design.report = Some(path.display().to_string());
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
        app.bridge_design.draft = Some(d);
    }
}

/// Push the per-member/node editor copies into the data lists (only
/// entries the user actually opened in an assignment dialog are
/// synced by their own Save buttons; Apply syncs the current one).
fn sync_all(d: &mut BridgeDesignDraft) {
    match d.tool {
        BridgeDesignTool::Fatigue => {
            let p = d.fatigue.clone();
            match d.data.fatigue.iter_mut().find(|x| x.member == p.member) {
                Some(x) => *x = p,
                None => d.data.fatigue.push(p),
            }
        }
        BridgeDesignTool::Stiffeners => {
            let p = d.stiffener.clone();
            match d.data.stiffeners.iter_mut().find(|x| x.member == p.member) {
                Some(x) => *x = p,
                None => d.data.stiffeners.push(p),
            }
        }
        BridgeDesignTool::CrackBearing => {
            let p = d.crack.clone();
            match d.data.cracks.iter_mut().find(|x| x.member == p.member) {
                Some(x) => *x = p,
                None => d.data.cracks.push(p),
            }
            let b = d.bearing.clone();
            match d.data.bearings.iter_mut().find(|x| x.node == b.node) {
                Some(x) => *x = b,
                None => d.data.bearings.push(b),
            }
        }
        _ => {}
    }
}

fn num_row(ui: &mut egui::Ui, lw: f32, label: &str, v: &mut f64, speed: f64) {
    theme::form_row(ui, lw, tr(label), |ui| {
        ui.add(egui::DragValue::new(v).speed(speed).max_decimals(6));
    });
}

fn member_combo(ui: &mut egui::Ui, lw: f32, d: &mut BridgeDesignDraft, model: &EditModel) {
    theme::form_row(ui, lw, tr("Member"), |ui| {
        egui::ComboBox::from_id_salt("bridge_design_member")
            .selected_text(trs(d.member.to_string()))
            .show_ui(ui, |ui| {
                for m in model.members() {
                    ui.selectable_value(&mut d.member, m.id.0, trs(m.id.0.to_string()));
                }
            });
    });
    if d.fatigue.member != d.member {
        d.fatigue = d
            .data
            .fatigue
            .iter()
            .find(|p| p.member == d.member)
            .cloned()
            .unwrap_or(FatigueParam {
                member: d.member,
                ..Default::default()
            });
        d.histogram_text = histogram_text(&d.fatigue);
    }
    if d.stiffener.member != d.member {
        d.stiffener = d
            .data
            .stiffeners
            .iter()
            .find(|p| p.member == d.member)
            .cloned()
            .unwrap_or(StiffenerParam {
                member: d.member,
                ..Default::default()
            });
    }
    if d.crack.member != d.member {
        d.crack = d
            .data
            .cracks
            .iter()
            .find(|p| p.member == d.member)
            .cloned()
            .unwrap_or(CrackParam {
                member: d.member,
                ..Default::default()
            });
    }
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut BridgeDesignDraft, model: &EditModel) {
    ui.label(theme::small(tr("Bridge design deepening: steel fatigue detail categories with Miner damage, stiffeners and local stability, JTG 3362 style crack width (PSC/RC members and the composite deck slab) and bearing / expansion-joint selection. Every coefficient is partial (secondary sources) and editable in Bridge Design Coefficients; re-check against the printed standards. Weld detail classification, bearing rotation and horizontal capacity are not modelled.")));
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Bending axis"), |ui| {
        ui.radio_value(&mut d.data.axis, 2, tr("Local z (My/Vz)"));
        ui.radio_value(&mut d.data.axis, 1, tr("Local y (Mz/Vy)"));
    });
    theme::form_row(ui, lw, tr("Composite deck crack check"), |ui| {
        ui.checkbox(&mut d.data.deck_crack, tr("Check deck crack width"));
    });
    num_row(ui, lw, "Deck rebar cover (mm)", &mut d.data.deck_cover, 1.0);
    num_row(
        ui,
        lw,
        "Deck bar diameter (mm)",
        &mut d.data.deck_bar_dia,
        1.0,
    );
    num_row(
        ui,
        lw,
        "Deck longitudinal As override (mm2/m, 0 = composite section)",
        &mut d.data.deck_as_per_m,
        50.0,
    );
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.label(theme::small(tr("Fatigue combinations give the envelope moment range (max-min at member ends, moving-load envelope included via interval combinations); ULS combinations give web shear and bearing reactions. Empty = all combinations.")));
    ui.columns(2, |c| {
        c[0].strong(tr("Fatigue combinations"));
        role_list(
            &mut c[0],
            model,
            &mut d.data.combos_fatigue,
            "bridge_fatigue",
        );
        c[1].strong(tr("ULS combinations"));
        role_list(&mut c[1], model, &mut d.data.combos_uls, "bridge_uls");
    });
}

fn coefficients_ui(ui: &mut egui::Ui, d: &mut BridgeDesignDraft) {
    ui.label(theme::small(tr("All coefficients are partial (secondary sources / memory): fatigue S-N, stiffener and plate-buckling limits, crack-width factors and bearing pressures. The status column shows partial for every value; hover shows the Chinese provenance label and source. Reset restores the code default.")));
    if reset(ui, !d.data.coeff.is_default()) {
        d.data.coeff = Default::default();
    }
    let rows = bd::Coefficients::provenance();
    coeff_grid(
        ui,
        &rows,
        d.data.coeff.fields_mut(),
        "bridge_coeff",
        en_label,
    );
}

fn fatigue_ui(ui: &mut egui::Ui, d: &mut BridgeDesignDraft, model: &EditModel, sel: &[u32]) {
    ui.label(theme::small(tr("Assign a fatigue detail to a steel/composite girder member or connection detail: detail category, design cycles and an optional stress-range histogram (one 'range cycles' pair per line over the design life; empty = constant-amplitude envelope range from the fatigue combinations). Damage is Miner summation on a bilinear S-N curve with cut-off; equivalent range and life are reported. Save before switching member; Apply commits.")));
    if model.members().is_empty() {
        ui.label(theme::small(tr("No members in the model.")));
        return;
    }
    let lw = theme::form_label_width(ui);
    member_combo(ui, lw, d, model);
    theme::form_row(ui, lw, tr("Detail name"), |ui| {
        ui.text_edit_singleline(&mut d.fatigue.detail_name);
    });
    num_row(
        ui,
        lw,
        "Detail category DC (MPa)",
        &mut d.fatigue.detail_category,
        1.0,
    );
    num_row(ui, lw, "Design cycles", &mut d.fatigue.cycles, 10000.0);
    num_row(
        ui,
        lw,
        "Section modulus W (mm3, 0 = composite section)",
        &mut d.fatigue.section_modulus,
        1.0e6,
    );
    num_row(
        ui,
        lw,
        "Stress concentration factor",
        &mut d.fatigue.stress_factor,
        0.05,
    );
    theme::form_row(ui, lw, tr("Exclude from check"), |ui| {
        ui.checkbox(&mut d.fatigue.exclude, tr("Exclude"));
    });
    ui.label(theme::small(tr(
        "Stress-range histogram (range MPa, cycles per line; empty = envelope)",
    )));
    ui.add(
        egui::TextEdit::multiline(&mut d.histogram_text)
            .desired_rows(5)
            .desired_width(f32::INFINITY),
    );
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                !sel.is_empty(),
                egui::Button::new(tr("Assign to selected members")),
            )
            .clicked()
        {
            match parse_histogram(&d.histogram_text) {
                Ok(hist) => {
                    for &m in sel {
                        let mut p = d.fatigue.clone();
                        p.member = m;
                        p.histogram = hist.clone();
                        match d.data.fatigue.iter_mut().find(|x| x.member == m) {
                            Some(x) => *x = p,
                            None => d.data.fatigue.push(p),
                        }
                    }
                    d.error = None;
                }
                Err(e) => d.error = Some(e),
            }
        }
        ui.label(theme::small(trf!(
            "{} fatigue assignment(s)",
            "{} 个疲劳分配",
            d.data.fatigue.len()
        )));
    });
}

fn stiffener_ui(ui: &mut egui::Ui, d: &mut BridgeDesignDraft, model: &EditModel, sel: &[u32]) {
    ui.label(theme::small(tr("Transverse/longitudinal stiffeners and local stability: spacing and inertia requirements, stiffener and flange outstand, web shear buckling with k-tau and patch loading at bearings/launching. Zero web/flange geometry inherits the composite section definition. Save before switching member; Apply commits.")));
    if model.members().is_empty() {
        ui.label(theme::small(tr("No members in the model.")));
        return;
    }
    let lw = theme::form_label_width(ui);
    member_combo(ui, lw, d, model);
    num_row(
        ui,
        lw,
        "Web height hw (mm, 0 = composite)",
        &mut d.stiffener.web_height,
        10.0,
    );
    num_row(
        ui,
        lw,
        "Web thickness tw (mm, 0 = composite)",
        &mut d.stiffener.web_thickness,
        0.5,
    );
    num_row(
        ui,
        lw,
        "Transverse stiffener spacing a (mm)",
        &mut d.stiffener.spacing,
        50.0,
    );
    num_row(
        ui,
        lw,
        "Stiffener width bs (mm)",
        &mut d.stiffener.stiff_width,
        5.0,
    );
    num_row(
        ui,
        lw,
        "Stiffener thickness ts (mm)",
        &mut d.stiffener.stiff_thickness,
        0.5,
    );
    theme::form_row(ui, lw, tr("Double-sided stiffeners"), |ui| {
        ui.checkbox(&mut d.stiffener.double_sided, tr("Double-sided"));
    });
    num_row(
        ui,
        lw,
        "Longitudinal stiffener spacing (mm, 0 = none)",
        &mut d.stiffener.long_spacing,
        50.0,
    );
    num_row(
        ui,
        lw,
        "Flange outstand (mm, 0 = composite)",
        &mut d.stiffener.flange_outstand,
        5.0,
    );
    num_row(
        ui,
        lw,
        "Flange thickness (mm, 0 = composite)",
        &mut d.stiffener.flange_thickness,
        0.5,
    );
    num_row(ui, lw, "Steel fy (MPa)", &mut d.stiffener.fy, 5.0);
    num_row(
        ui,
        lw,
        "Patch load (kN, 0 = skip)",
        &mut d.stiffener.patch_force_kn,
        50.0,
    );
    num_row(
        ui,
        lw,
        "Bearing length (mm)",
        &mut d.stiffener.bearing_length,
        10.0,
    );
    theme::form_row(ui, lw, tr("Exclude from check"), |ui| {
        ui.checkbox(&mut d.stiffener.exclude, tr("Exclude"));
    });
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                !sel.is_empty(),
                egui::Button::new(tr("Assign to selected members")),
            )
            .clicked()
        {
            for &m in sel {
                let mut p = d.stiffener.clone();
                p.member = m;
                match d.data.stiffeners.iter_mut().find(|x| x.member == m) {
                    Some(x) => *x = p,
                    None => d.data.stiffeners.push(p),
                }
            }
        }
        ui.label(theme::small(trf!(
            "{} stiffener assignment(s)",
            "{} 个加劲肋分配",
            d.data.stiffeners.len()
        )));
    });
}

fn crack_bearing_ui(
    ui: &mut egui::Ui,
    d: &mut BridgeDesignDraft,
    model: &EditModel,
    sel_members: &[u32],
    sel_nodes: &[u32],
) {
    ui.label(theme::small(tr("Manual crack width for a PSC class B / RC member (steel stress entered from PSC design or hand calculation; the composite deck slab is checked automatically in Bridge Code Check) and bearing / expansion-joint selection at a support node (reaction from ULS combinations, movement from temperature + shrinkage + creep). Apply commits both.")));
    let lw = theme::form_label_width(ui);
    if !model.members().is_empty() {
        ui.strong(tr("Crack width member"));
        member_combo(ui, lw, d, model);
        num_row(
            ui,
            lw,
            "Steel stress sigma-ss (MPa)",
            &mut d.crack.sigma_ss,
            5.0,
        );
        num_row(ui, lw, "Cover (mm)", &mut d.crack.cover, 1.0);
        num_row(ui, lw, "Bar diameter (mm)", &mut d.crack.bar_dia, 1.0);
        num_row(ui, lw, "Effective ratio rho-te", &mut d.crack.rho_te, 0.001);
        num_row(
            ui,
            lw,
            "Long-term ratio Ml/Ms",
            &mut d.crack.ml_over_ms,
            0.05,
        );
        theme::form_row(ui, lw, tr("Bar type / member type"), |ui| {
            ui.checkbox(&mut d.crack.plain, tr("Plain bars / strands"));
            ui.checkbox(&mut d.crack.tension_member, tr("Axial tension member"));
        });
        num_row(
            ui,
            lw,
            "Crack limit override (mm, 0 = coefficient)",
            &mut d.crack.limit,
            0.01,
        );
        theme::form_row(ui, lw, tr("Exclude from check"), |ui| {
            ui.checkbox(&mut d.crack.exclude, tr("Exclude"));
        });
        if ui
            .add_enabled(
                !sel_members.is_empty(),
                egui::Button::new(tr("Assign crack to selected members")),
            )
            .clicked()
        {
            for &m in sel_members {
                let mut p = d.crack.clone();
                p.member = m;
                match d.data.cracks.iter_mut().find(|x| x.member == m) {
                    Some(x) => *x = p,
                    None => d.data.cracks.push(p),
                }
            }
        }
    }
    ui.separator();
    ui.strong(tr("Bearing / expansion joint node"));
    if model.nodes().is_empty() {
        ui.label(theme::small(tr("No nodes in the model.")));
        return;
    }
    theme::form_row(ui, lw, tr("Node"), |ui| {
        egui::ComboBox::from_id_salt("bridge_design_node")
            .selected_text(trs(d.node.to_string()))
            .show_ui(ui, |ui| {
                for n in model.nodes() {
                    ui.selectable_value(&mut d.node, n.id.0, trs(n.id.0.to_string()));
                }
            });
    });
    if d.bearing.node != d.node {
        d.bearing = d
            .data
            .bearings
            .iter()
            .find(|p| p.node == d.node)
            .cloned()
            .unwrap_or(BearingParam {
                node: d.node,
                ..Default::default()
            });
    }
    theme::form_row(ui, lw, tr("Bearing type"), |ui| {
        ui.radio_value(&mut d.bearing.kind, 0, tr("Laminated rubber"));
        ui.radio_value(&mut d.bearing.kind, 1, tr("Pot"));
        ui.radio_value(&mut d.bearing.kind, 2, tr("Spherical"));
    });
    num_row(
        ui,
        lw,
        "Provided plan area (mm2, 0 = sizing only)",
        &mut d.bearing.provided_area,
        1000.0,
    );
    num_row(
        ui,
        lw,
        "Reaction override (kN, 0 = ULS combinations)",
        &mut d.bearing.reaction_override_kn,
        100.0,
    );
    num_row(
        ui,
        lw,
        "Expansion length (m)",
        &mut d.bearing.expansion_length_m,
        1.0,
    );
    num_row(
        ui,
        lw,
        "Temperature rise (C)",
        &mut d.bearing.delta_t_rise,
        1.0,
    );
    num_row(
        ui,
        lw,
        "Temperature fall (C)",
        &mut d.bearing.delta_t_fall,
        1.0,
    );
    theme::form_row(ui, lw, tr("Shrinkage + creep movement"), |ui| {
        ui.checkbox(&mut d.bearing.include_shrinkage_creep, tr("Include"));
    });
    num_row(
        ui,
        lw,
        "Provided joint gap (mm, 0 = sizing only)",
        &mut d.bearing.provided_gap,
        5.0,
    );
    theme::form_row(ui, lw, tr("Exclude from check"), |ui| {
        ui.checkbox(&mut d.bearing.exclude, tr("Exclude"));
    });
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                !sel_nodes.is_empty(),
                egui::Button::new(tr("Assign bearing to selected nodes")),
            )
            .clicked()
        {
            for &n in sel_nodes {
                let mut p = d.bearing.clone();
                p.node = n;
                match d.data.bearings.iter_mut().find(|x| x.node == n) {
                    Some(x) => *x = p,
                    None => d.data.bearings.push(p),
                }
            }
        }
        ui.label(theme::small(trf!(
            "{} crack / {} bearing assignment(s)",
            "{} 个裂缝 / {} 个支座分配",
            d.data.cracks.len(),
            d.data.bearings.len()
        )));
    });
}

fn ratio_cell(ui: &mut egui::Ui, ratio: f64) {
    let t = egui::RichText::new(trs(format!("{ratio:.3}")));
    ui.label(trs(if ratio > 1.0 {
        t.color(egui::Color32::from_rgb(230, 80, 60))
    } else {
        t
    }));
}

fn perform_ui(
    ui: &mut egui::Ui,
    res: Option<&BridgeResults>,
    perform: &mut bool,
    export: &mut bool,
    open_table: &mut Option<super::panes::TableKind>,
    show_map: &mut bool,
) {
    use super::panes::TableKind;
    ui.label(theme::small(tr("Fatigue Miner damage per detail, stiffener spacing/inertia/outstand, web shear buckling and patch loading, PSC/RC and composite deck crack width (with required deck reinforcement), bearing pressure sizing and expansion-joint gap. Set parameters and assignments first; the check runs in the background with editing locked.")));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Bridge Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        if ui
            .add_enabled(
                res.is_some(),
                egui::Button::new(tr("Bridge design result table")),
            )
            .clicked()
        {
            *open_table = Some(TableKind::BridgeResult);
        }
        ui.checkbox(show_map, tr("Bridge Result Diagram (ratio map)"));
    });
    match res {
        None => {
            ui.label(theme::small(tr(
                "No current bridge result (run Bridge Code Check).",
            )));
        }
        Some(r) => {
            ui.label(trf!(
                "{} member(s) · {} check row(s) · {} NG · {} skipped",
                "{} 个构件 · {} 行验算 · {} 个 NG · 跳过 {} 个",
                r.members.len(),
                r.rows.len(),
                r.n_ng(),
                r.n_skipped
            ));
            egui::ScrollArea::vertical()
                .id_salt("bridge_design_rows")
                .max_height(360.0)
                .show(ui, |ui| {
                    egui::Grid::new("bridge_design_grid")
                        .num_columns(7)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "Member/Node",
                                "End",
                                "Governing check",
                                "Demand",
                                "Capacity",
                                "Ratio",
                                "Result",
                            ] {
                                ui.strong(tr(h));
                            }
                            ui.end_row();
                            for row in &r.rows {
                                ui.label(trs(if row.is_node {
                                    format!("N{}", row.member)
                                } else {
                                    row.member.to_string()
                                }));
                                ui.label(trs(row.end));
                                ui.label(tr(row.label));
                                ui.label(trs(fmt_num(row.demand)));
                                ui.label(trs(fmt_num(row.capacity)));
                                ratio_cell(ui, row.ratio);
                                ui.label(trs(if row.ok() { "OK" } else { "NG" }));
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
    if !app.bridge_design.show_map {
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
    let ratios = r.member_ratios();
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
    for row in r.rows.iter().filter(|x| x.is_node) {
        if let Some(n) = model.node(NodeId(row.member))
            && let Some(at) = proj([n.x, n.y, n.z])
        {
            painter.circle_stroke(
                at,
                9.0,
                egui::Stroke::new(2.5_f32, super::p9::ratio_color(row.ratio)),
            );
        }
    }
    let x0 = rect.left() + 12.0;
    let y0 = rect.top() + 118.0;
    painter.text(
        egui::pos2(x0, y0),
        egui::Align2::LEFT_TOP,
        tr("Bridge design (fatigue / stiffeners / crack / bearings, partial): governing ratio"),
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
    let data = &model.loads().bridge_design;
    let header = [
        "Member",
        "Fatigue detail",
        "Category DC (MPa)",
        "Cycles / bins",
        "Stiffener a (mm)",
        "Stiffener bs x ts (mm)",
        "Crack sigma-ss (MPa)",
    ]
    .map(s)
    .to_vec();
    let rows = model
        .members()
        .iter()
        .map(|m| {
            let f = data.fatigue.iter().find(|p| p.member == m.id.0);
            let st = data.stiffeners.iter().find(|p| p.member == m.id.0);
            let cr = data.cracks.iter().find(|p| p.member == m.id.0);
            vec![
                m.id.0.to_string(),
                f.map(|p| p.detail_name.clone()).unwrap_or_default(),
                f.map(|p| fmt_num(p.detail_category)).unwrap_or_default(),
                f.map(|p| {
                    if p.histogram.is_empty() {
                        fmt_num(p.cycles)
                    } else {
                        format!("{} bins", p.histogram.len())
                    }
                })
                .unwrap_or_default(),
                st.map(|p| fmt_num(p.spacing)).unwrap_or_default(),
                st.map(|p| {
                    format!(
                        "{} x {}",
                        fmt_num(p.stiff_width),
                        fmt_num(p.stiff_thickness)
                    )
                })
                .unwrap_or_default(),
                cr.map(|p| fmt_num(p.sigma_ss)).unwrap_or_default(),
            ]
        })
        .collect();
    (header, rows)
}

pub(crate) fn result_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let header = [
        "Member/Node",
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
    let rows = match current_results(app) {
        Some(r) => r
            .rows
            .iter()
            .map(|x| {
                vec![
                    if x.is_node {
                        format!("N{}", x.member)
                    } else {
                        x.member.to_string()
                    },
                    x.end.to_string(),
                    x.label.to_string(),
                    x.clause.to_string(),
                    fmt_num(x.demand),
                    fmt_num(x.capacity),
                    format!("{:.3}", x.ratio),
                    x.combo.clone(),
                    if x.ok() { "OK".into() } else { "NG".into() },
                ]
            })
            .collect(),
        None => Vec::new(),
    };
    (header, rows)
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_BRIDGE_DESIGN_DEMO=<scenario>` (debug builds only): `params`,
/// `coeff`, `fatigue`, `stiffener`, `crack`, `results`, `map`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_BRIDGE_DESIGN_DEMO") else {
        return;
    };
    app.project.load_model(
        "Bridge design demo".into(),
        viewport_poc::bridge_design::bridge_design_demo(),
    );
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.bridge_design.pin_right = true;
    app.camera.set_view(viewport_poc::camera::StandardView::Iso);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_bridge_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::BridgeDesign;
            app.open_bridge_design_tool(BridgeDesignTool::Parameters);
        }
        "coeff" => {
            app.table_kind = TableKind::BridgeDesign;
            app.open_bridge_design_tool(BridgeDesignTool::Coefficients);
        }
        "fatigue" => {
            app.table_kind = TableKind::BridgeDesign;
            app.open_bridge_design_tool(BridgeDesignTool::Fatigue);
        }
        "stiffener" => {
            app.table_kind = TableKind::BridgeDesign;
            app.open_bridge_design_tool(BridgeDesignTool::Stiffeners);
        }
        "crack" => {
            app.table_kind = TableKind::BridgeDesign;
            app.open_bridge_design_tool(BridgeDesignTool::CrackBearing);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::BridgeResult;
            app.open_bridge_design_tool(BridgeDesignTool::Perform);
        }
        "map" => {
            run(app);
            app.fit_view_tight(2.4);
            app.bridge_design.show_map = true;
            app.table_kind = TableKind::BridgeResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in BridgeDesignTool::ALL {
            assert!(!t.label().is_empty());
        }
        let m = viewport_poc::bridge_design::bridge_design_demo();
        let (h, rows) = model_rows(&m);
        assert_eq!(rows.len(), m.n_members());
        assert!(rows.iter().all(|r| r.len() == h.len()));
        for r in bd::Coefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
            assert!(
                viewport_poc::i18n::zh(en_label(r.key)).is_some(),
                "no Chinese label for {}",
                r.key
            );
        }
        assert_eq!(parse_histogram("90 1000000\n45 8000000").unwrap().len(), 2);
        assert!(parse_histogram("bad").is_err());
    }

    /// Every literal passed to `tr` here, and every tool / check
    /// label, has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("bridgedesign.rs");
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
        for t in BridgeDesignTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        for lit in [
            "Fatigue damage (Miner)",
            "Stiffener spacing",
            "Stiffener inertia",
            "Stiffener outstand",
            "Longitudinal stiffener spacing",
            "Flange outstand",
            "Web shear buckling",
            "Patch loading",
            "Crack width (PSC/RC)",
            "Deck crack width",
            "Bearing pressure / sizing",
            "Expansion joint gap",
        ] {
            if viewport_poc::i18n::zh(lit).is_none() {
                missing.push(lit.to_string());
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }
}
