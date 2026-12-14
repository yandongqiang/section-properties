//! Civil NX roadmap phase P9: *Design › PSC Design* (JTG 3362-2018) —
//! Design Parameters, PSC Design Material, Rebar Input, Design Position,
//! Design Combinations (with the JTG D60 generator), Perform Design (with
//! the markdown report placeholder), the result tables and the ratio
//! colour map (PSC Result Diagram).
//!
//! Input lives in `LoadsData::psc`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).
//! Every code-derived value has its code default, a Reset button and its
//! verification status (hover = source).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::psc_design::{
    ConcreteDesign, DesignCoefficients, MemberClass, RebarGrade, TendonSteel,
};
use design_codes::time_dependent::{ParamInfo, VerificationStatus};
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::edit_model::EditModel;
use viewport_poc::psc_design::{
    D60Factors, DesignMaterial, PscCheck, PscDesignData, PscResults, SectionRebar, generate_d60,
};

use super::super::theme;
use super::p2::fmt_num;
use super::p7::{ids_to_text, parse_ids};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// P9 tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PscTool {
    Parameters,
    Material,
    Rebar,
    Position,
    Combinations,
    Perform,
}

impl PscTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [PscTool; 6] = [
        PscTool::Parameters,
        PscTool::Material,
        PscTool::Rebar,
        PscTool::Position,
        PscTool::Combinations,
        PscTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            PscTool::Parameters => "PSC Design Parameters",
            PscTool::Material => "PSC Design Material",
            PscTool::Rebar => "Rebar Input for PSC Design",
            PscTool::Position => "Design Position",
            PscTool::Combinations => "Design Load Combinations",
            PscTool::Perform => "Perform Design",
        }
    }
}

/// Dialog draft.
#[derive(Debug, Clone)]
pub struct PscDraft {
    pub tool: PscTool,
    pub data: PscDesignData,
    pub sel: usize,
    pub ids_text: String,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct P9State {
    pub draft: Option<PscDraft>,
    pub pin_right: bool,
    /// Last design result and the model revision it was run on.
    pub results: Option<(u64, PscResults)>,
    /// Draw the ratio colour map in the viewport.
    pub show_map: bool,
    /// Last exported report path.
    pub report: Option<String>,
    /// Ratio map check group (`None` = governing over all checks).
    pub map_group: Option<u8>,
}

/// Map groups (= result table groups).
pub(crate) const MAP_GROUPS: [&str; 8] = [
    "Flexure",
    "Shear / torsion",
    "Crack resistance",
    "Service stresses",
    "Construction",
    "Crack width",
    "Deflection",
    "Axial / eccentric",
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

/// One editable value row: label, value, status, reset.
fn value_row(ui: &mut egui::Ui, label: &str, v: &mut f64, def: f64, info: Option<&ParamInfo>) {
    ui.label(trs(label));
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

/// Editable grid of `(key, &mut value)` with provenance rows.
fn coeff_grid(
    ui: &mut egui::Ui,
    id: &str,
    fields: Vec<(&'static str, &mut f64)>,
    rows: &[ParamInfo],
) {
    egui::Grid::new(id)
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            for (k, v) in fields {
                let info = rows.iter().find(|r| r.key == k);
                let def = info.map_or(*v, |r| r.default);
                let label = en_label(k);
                value_row(ui, label, v, def, info);
            }
        });
}

/// English grid labels (the provenance labels are Chinese; egui has no CJK
/// font yet — the Chinese label and source show on hover of the status).
fn en_label(key: &str) -> &str {
    match key {
        "gamma0" => "γ0 importance factor (5.1.2)",
        "gamma_p2" => "Secondary prestress effect factor (ULS)",
        "alpha1_simple" => "α1 simple span / end support",
        "alpha1_continuous" => "α1 interior support / cantilever",
        "alpha2_psc" => "α2 prestressed",
        "alpha3_flanged" => "α3 T / I section",
        "vcs_coef" => "Vcs coefficient 0.45e-3",
        "vcs_p_factor" => "0.6 in (2 + 0.6P)",
        "vcs_rho_pv_factor" => "0.6 in 0.6ρpv·fpv",
        "p_max" => "P = 100ρ upper limit",
        "vsb_coef" => "Vsb / Vpb coefficient 0.75e-3",
        "upper_coef" => "Section limit 0.51e-3 (5.2.11)",
        "lower_coef" => "No-check limit 0.50e-3 (5.2.12)",
        "lower_slab_factor" => "Slab factor on 5.2.12 limit",
        "full_precast" => "Full PSC precast: σst ≤ k·σpc",
        "full_cip" => "Full PSC cast-in-place: k",
        "type_a_ftk" => "Type A: σst − σpc ≤ k·ftk",
        "tp_full_precast" => "σtp limit full PSC precast (×ftk)",
        "tp_full_cip" => "σtp limit full PSC cast-in-place",
        "tp_ab_precast" => "σtp limit Type A/B precast",
        "tp_ab_cip" => "σtp limit Type A/B cast-in-place",
        "c1_deformed" => "C1 deformed bars",
        "c1_plain" => "C1 plain bars",
        "c2_coef" => "0.5 in C2 = 1 + 0.5Ml/Ms",
        "c3_flexure" => "C3 flexural members",
        "c3_slab" => "C3 RC slabs",
        "cover_max" => "Cover c cap (mm)",
        "rho_te_min" => "ρte lower limit",
        "z_coef" => "0.87 in σss = Ms/(0.87As·h0)",
        "b0_factor" => "B0 = k·Ec·I0",
        "camber_factor" => "Prestress camber long-term factor",
        "span_limit" => "Deflection limit L / n (span)",
        "cantilever_limit" => "Deflection limit L / n (cantilever)",
        "rc_no_precamber" => "RC: no pre-camber below L / n",
        "conc_service" => "σkc + σpt ≤ k·fck",
        "tendon_strand_service" => "Strand / wire σpe + σp ≤ k·fpk",
        "tendon_external_service" => "External tendon ≤ k·fpk",
        "tendon_bar_service" => "Threaded bar ≤ k·fpk",
        "principal_comp" => "σcp ≤ k·fck",
        "stirrup_tp_ftk" => "σtp ≤ k·ftk: detailing stirrups",
        "cs_comp" => "Construction σtcc ≤ k·f'ck",
        "cs_comp_rc" => "RC construction σtcc ≤ k·f'ck",
        "cs_tens_low" => "Construction σtct ≤ k·f'tk at ρ low",
        "cs_tens_high" => "Construction σtct ≤ k·f'tk at ρ high",
        "cs_rho_low" => "Tension-zone ρ low (0.2 %)",
        "cs_rho_high" => "Tension-zone ρ high (0.4 %)",
        "cs_rebar" => "RC construction σsi ≤ k·fsk",
        "torsion_conc" => "Torsion concrete term k·βt·ftd·Wt (partial)",
        "torsion_steel" => "Torsion stirrup term k·√ζ·fsv·Ast1/s·Acor (partial)",
        "torsion_prestress" => "Torsion prestress term k·σpc·Wt (partial)",
        "torsion_zeta_min" => "ζ lower limit (torsion)",
        "torsion_zeta_max" => "ζ upper limit (torsion)",
        "torsion_section" => "Shear-torsion section limit k·√fcu,k MPa (partial)",
        "beta_t_num" => "βt numerator (partial)",
        "beta_t_den" => "βt denominator coefficient (partial)",
        "torsion_stirrup_min" => "Torsion stirrup minimum k·ftd/fsv (partial)",
        "torsion_long_min" => "Torsion longitudinal minimum k·√(T/Vb)·ftd/fsd (partial)",
        "eta_den" => "Eccentric η denominator (partial)",
        "eta_zeta1_coef" => "ζ1 = k·fcd·A/N ≤ 1 (partial)",
        "eta_zeta2_base" => "ζ2 base (partial)",
        "eta_zeta2_slope" => "ζ2 slope (partial)",
        "phi_coef" => "Axial stability φ fit coefficient (partial)",
        "phi_exp" => "Axial stability φ fit exponent (partial)",
        "phi_lambda_ref" => "Axial stability φ λ reference (partial)",
        "biaxial_alpha" => "Biaxial eccentric exponent α (partial)",
        "axial_threshold" => "Eccentric check axial threshold k·fcd·A",
        "gamma_g" => "γG permanent (unfavourable)",
        "gamma_cs" => "γ creep / shrinkage",
        "gamma_p" => "γ prestress (Tendon CS)",
        "gamma_q1" => "γQ1 vehicle (lane load)",
        "psi_f" => "ψf vehicle frequent",
        "psi_q" => "ψq vehicle quasi-permanent",
        k => k,
    }
}

fn combo_u8(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    v: &mut u8,
    labels: &[&str],
) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(trs(labels.get(*v as usize).copied().unwrap_or("?")))
        .show_ui(ui, |ui| {
            for (k, l) in labels.iter().enumerate() {
                ui.selectable_value(v, k as u8, trs(*l));
            }
        });
}

const ENV: [&str; 7] = [
    "I (general)",
    "II (freeze-thaw)",
    "III (marine chloride)",
    "IV (de-icing salt)",
    "V (salt crystallisation)",
    "VI (chemical attack)",
    "VII (abrasion)",
];

impl ViewportApp {
    pub(crate) fn open_psc_tool(&mut self, tool: PscTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.loads().psc.clone();
        let ids_text = ids_to_text(&data.members);
        self.p9.draft = Some(PscDraft {
            tool,
            data,
            sel: 0,
            ids_text,
            error: None,
        });
    }

    /// Run the design (re-solving first when the analysis is stale).
    pub(crate) fn perform_psc_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::psc_design::run(model, an)?;
        let n = r.n_ng();
        self.p9.results = Some((model.revision(), r));
        Ok(n)
    }
}

/// Current (non-stale) design results.
pub(crate) fn current_results(app: &ViewportApp) -> Option<&PscResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.p9
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p9.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export, mut generate) =
        (false, false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.p9.show_map;
    let mut map_group = app.p9.map_group;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_p9", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.p9.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != PscTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_p9", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(600.0);
            match d.tool {
                PscTool::Parameters => parameters_ui(ui, &mut d),
                PscTool::Material => material_ui(ui, &mut d, model),
                PscTool::Rebar => rebar_ui(ui, &mut d, model),
                PscTool::Position => position_ui(ui, &mut d, model, &sel_members),
                PscTool::Combinations => combinations_ui(ui, &mut d, model, &mut generate),
                PscTool::Perform => perform_ui(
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
    app.p9.show_map = show_map;
    app.p9.map_group = map_group;
    if d.tool == PscTool::Position {
        match parse_ids(&d.ids_text) {
            Ok(v) => d.data.members = v,
            Err(e) => {
                if apply {
                    d.error = Some(e);
                    apply = false;
                }
            }
        }
    }
    if apply || generate {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| {
                    m.edit_loads(|l| l.psc = data)?;
                    if generate {
                        generate_d60(m).map_err(viewport_poc::EditError::InvalidOperation)?;
                    }
                    Ok(())
                }) {
                    d.error = None;
                    if generate && let Some(m) = app.project.model.as_ref() {
                        d.data = m.loads().psc.clone();
                    }
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        // GUI optimisation round: background job (re-solves first when the
        // analysis is stale); results / table appear when it finishes.
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::PscDesign);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().psc);
        let path = std::env::temp_dir().join("psc_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.p9.report = Some(path.display().to_string());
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
        app.p9.draft = Some(d);
    }
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut PscDraft) {
    let p = &mut d.data;
    // Polish round (item 1): form rows instead of an egui::Grid — the long
    // wrapping notes in the right column clipped at the dialog edge and the
    // reset buttons overlapped the next row in Chinese.
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Member class (6.1.2)"), |ui| {
        let labels: Vec<&str> = MemberClass::ALL.iter().map(|c| c.label()).collect();
        combo_u8(ui, "p9_class", &mut p.class, &labels);
    });
    theme::form_row(ui, lw, tr("Construction"), |ui| {
        ui.radio_value(&mut p.precast, true, tr("Precast"));
        ui.radio_value(&mut p.precast, false, tr("Cast-in-place / segmental"));
    });
    theme::form_row(ui, lw, tr("Bending plane"), |ui| {
        ui.radio_value(&mut p.axis, 1, tr("local y (Mz, Vy)"));
        ui.radio_value(&mut p.axis, 2, tr("local z (My, Vz)"));
    });
    theme::form_row(ui, lw, tr("Environment (Table 6.4.2)"), |ui| {
        let mut e = p.env.saturating_sub(1);
        combo_u8(ui, "p9_env", &mut e, &ENV);
        p.env = e + 1;
    });
    theme::form_row(ui, lw, tr("Member type"), |ui| {
        ui.checkbox(&mut p.slab, tr("slab-type"));
        ui.checkbox(&mut p.external, tr("external tendons"));
    });
    theme::form_row(ui, lw, tr("f'cu in construction"), |ui| {
        ui.checkbox(
            &mut p.strength_by_age,
            tr("by concrete age: f'cu = βcc(t)·fcu,k"),
        );
        ui.label(tr("cap βcc ≤"));
        ui.add(
            egui::DragValue::new(&mut p.strength_age_cap)
                .speed(0.01)
                .range(0.1..=1.5),
        );
        if reset(ui, !p.strength_by_age || p.strength_age_cap != 1.0) {
            p.strength_by_age = true;
            p.strength_age_cap = 1.0;
        }
        ui.label(theme::small(tr(
            "partial (MC90 βcc of the P8 TD material; JTG 3362 gives no development)",
        )));
    });
    theme::form_row(ui, lw, tr("f'cu fixed / fcu,k (fallback)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut p.construction_strength)
                .speed(0.01)
                .range(0.1..=1.5),
        );
        if reset(ui, p.construction_strength != 0.8) {
            p.construction_strength = 0.8;
        }
        ui.label(theme::small(tr(
            "7.2.3: ≥ 0.8 at stressing — used when 'by age' is off or no TD material / stage age",
        )));
    });
    theme::form_row(ui, lw, tr("Tendon stress σp (7.1.5)"), |ui| {
        ui.radio_value(
            &mut p.tendon_sigma_p,
            0,
            trs(viewport_poc::psc_design::TENDON_SIGMA_P[0]),
        );
        ui.radio_value(
            &mut p.tendon_sigma_p,
            1,
            trs(viewport_poc::psc_design::TENDON_SIGMA_P[1]),
        );
        if reset(ui, p.tendon_sigma_p != 0) {
            p.tendon_sigma_p = 0;
        }
        ui.label(theme::small(if p.tendon_sigma_p == 0 {
            "verified: clause text, characteristic combination"
        } else {
            "partial: textbook practice for post-tensioned members — CS Load source at the end of the tendon's stressing stage removed"
        }));
    });
    theme::form_row(ui, lw, tr("Stress section (6.1.5)"), |ui| {
        use design_codes::stage_section::{SECTION_BASIS, SECTION_BASIS_DEFAULT};
        egui::ComboBox::from_id_salt("psc_section_basis")
            .selected_text(trs(SECTION_BASIS[(p.section_basis as usize).min(3)]))
            .show_ui(ui, |ui| {
                for (k, l) in SECTION_BASIS.iter().enumerate() {
                    ui.selectable_value(&mut p.section_basis, k as u8, trs(*l));
                }
            });
        if reset(ui, p.section_basis != SECTION_BASIS_DEFAULT) {
            p.section_basis = SECTION_BASIS_DEFAULT;
        }
        ui.label(theme::small(tr(if p.section_basis == 3 {
            "verified: clause text — prestress and construction-stage actions on the net section (ducts deducted, rebar ×αEs), service actions after grouting on the transformed section (+ tendons ×αEp); shear stress uses the gross outline's static moment (partial)"
        } else {
            "user choice; files from before this option open with the gross section"
        })));
    });
    theme::form_row(ui, lw, tr("Shear positions (5.2.8)"), |ui| {
        ui.radio_value(&mut p.shear_positions, 0, tr("auto (clause positions)"));
        ui.radio_value(&mut p.shear_positions, 1, tr("every element end"));
        ui.label(tr("diaphragm half-width"));
        ui.add(
            egui::DragValue::new(&mut p.diaphragm_half)
                .speed(0.05)
                .range(0.0..=20.0)
                .suffix(" m"),
        );
        if reset(ui, p.shear_positions != 0 || p.diaphragm_half != 0.0) {
            p.shear_positions = 0;
            p.diaphragm_half = 0.0;
        }
        ui.label(theme::small(tr("verified clause text; snapped to element ends; 1-2 bent-up bars / 1-3 anchorage ends not modelled (partial)")));
    });
    theme::form_row(ui, lw, tr("Extra shear positions"), |ui| {
        let mut txt: String = p
            .shear_extra
            .iter()
            .map(|(e, j)| format!("{e}{}", if *j { "J" } else { "I" }))
            .collect::<Vec<_>>()
            .join(" ");
        if ui
            .add(
                egui::TextEdit::singleline(&mut txt)
                    .desired_width(180.0)
                    .hint_text("e.g. 12I 15J"),
            )
            .changed()
        {
            p.shear_extra = txt
                .split_whitespace()
                .filter_map(|t| {
                    let (n, end) = t.split_at(t.len().saturating_sub(1));
                    let j = match end {
                        "J" | "j" => true,
                        "I" | "i" => false,
                        _ => return None,
                    };
                    n.parse().ok().map(|n| (n, j))
                })
                .collect();
        }
    });
    theme::form_row(ui, lw, tr("Effective length factor (eccentric)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut p.eff_length_factor)
                .speed(0.05)
                .range(0.1..=5.0),
        );
        if reset(ui, p.eff_length_factor != 1.0) {
            p.eff_length_factor = 1.0;
        }
        ui.label(theme::small(tr(
            "l0 = factor × element length for η magnification / axial stability (partial: no frame K table)",
        )));
    });
    ui.label(tr("Checks:"));
    ui.horizontal_wrapped(|ui| {
        let c = &mut p.checks;
        ui.checkbox(&mut c.flexure, tr("Flexure"));
        ui.checkbox(&mut c.shear, tr("Shear"));
        ui.checkbox(&mut c.torsion, tr("Torsion"));
        ui.checkbox(&mut c.eccentric, tr("Eccentric N-M"));
        ui.checkbox(&mut c.crack, tr("Crack resistance"));
        ui.checkbox(&mut c.principal, tr("Principal tension"));
        ui.checkbox(&mut c.stress, tr("Service stresses"));
        ui.checkbox(&mut c.construction, tr("Construction"));
        ui.checkbox(&mut c.crack_width, tr("Crack width"));
        ui.checkbox(&mut c.deflection, tr("Deflection"));
    });
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("Code coefficients (JTG 3362-2018)"));
        if ui.button(tr("Reset all")).clicked() {
            p.coeffs = Default::default();
        }
    });
    let rows = DesignCoefficients::provenance();
    egui::ScrollArea::vertical()
        .max_height(330.0)
        .show(ui, |ui| {
            coeff_grid(ui, "p9_coeffs", p.coeffs.fields_mut(), &rows);
        });
}

fn material_ui(ui: &mut egui::Ui, d: &mut PscDraft, model: &EditModel) {
    if model.materials().is_empty() {
        ui.label(theme::small(tr(
            "No materials: define one in Properties → Material first.",
        )));
        return;
    }
    let names: Vec<String> = model
        .materials()
        .iter()
        .map(|m| format!("{} {}", m.id.0, m.name))
        .collect();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Material"));
        egui::ComboBox::from_id_salt("p9_mat")
            .selected_text(trs(names.get(d.sel).cloned().unwrap_or_default()))
            .show_ui(ui, |ui| {
                for (k, n) in names.iter().enumerate() {
                    ui.selectable_value(&mut d.sel, k, trs(n));
                }
            });
    });
    let mid = model.materials()[d.sel.min(names.len() - 1)].id.0;
    if !d.data.materials.iter().any(|m| m.material == mid) {
        let dm = d.data.material_for(model, Some(mid));
        d.data.materials.push(dm);
    }
    let dm = d
        .data
        .materials
        .iter_mut()
        .find(|m| m.material == mid)
        .expect("pushed");
    let table_grade = ConcreteDesign::is_table_grade(dm.fcu_k);
    egui::Grid::new("p9_mat_g").num_columns(2).show(ui, |ui| {
        ui.label(tr("Concrete class fcu,k (MPa)"));
        ui.horizontal_wrapped(|ui| {
            let before = dm.fcu_k;
            egui::ComboBox::from_id_salt("p9_grade")
                .selected_text(format!("C{}", fmt_num(dm.fcu_k)))
                .show_ui(ui, |ui| {
                    for g in design_codes::psc_design::CONCRETE_GRADES {
                        ui.selectable_value(&mut dm.fcu_k, g, format!("C{g}"));
                    }
                });
            if dm.fcu_k != before {
                let k = dm.code_default();
                *dm = DesignMaterial { ..k };
            }
        });
        ui.end_row();
        ui.label(tr("Longitudinal rebar"));
        let rl: Vec<&str> = RebarGrade::ALL.iter().map(|g| g.label()).collect();
        combo_u8(ui, "p9_rb", &mut dm.rebar, &rl);
        ui.end_row();
        ui.label(tr("Stirrups"));
        combo_u8(ui, "p9_st", &mut dm.stirrup, &rl);
        ui.end_row();
        ui.label(tr("Prestressing steel"));
        let tl: Vec<&str> = TendonSteel::ALL.iter().map(|g| g.label()).collect();
        let before = dm.tendon;
        combo_u8(ui, "p9_ts", &mut dm.tendon, &tl);
        if dm.tendon != before {
            let k = dm.code_default();
            dm.fpd = k.fpd;
            dm.fpd_c = k.fpd_c;
            dm.ep = k.ep;
        }
        ui.end_row();
    });
    let code = dm.code_default();
    let tab = viewport_poc::psc_design::material_info(table_grade, dm.fpk_in_table());
    egui::Grid::new("p9_mat_v")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            value_row(
                ui,
                "fck (MPa, Table 3.1.3)",
                &mut dm.fck,
                code.fck,
                tab.first(),
            );
            value_row(
                ui,
                "ftk (MPa, Table 3.1.3)",
                &mut dm.ftk,
                code.ftk,
                tab.get(1),
            );
            value_row(
                ui,
                "fcd (MPa, Table 3.1.4)",
                &mut dm.fcd,
                code.fcd,
                tab.first(),
            );
            value_row(
                ui,
                "ftd (MPa, Table 3.1.4)",
                &mut dm.ftd,
                code.ftd,
                tab.first(),
            );
            value_row(
                ui,
                "Ec (MPa, Table 3.1.5)",
                &mut dm.ec,
                code.ec,
                tab.first(),
            );
            value_row(ui, "fpk (MPa)", &mut dm.fpk, 1860.0, tab.get(2));
            let code = dm.code_default();
            value_row(
                ui,
                "fpd (MPa, Table 3.2.3-2)",
                &mut dm.fpd,
                code.fpd,
                tab.get(2),
            );
            value_row(ui, "f'pd (MPa)", &mut dm.fpd_c, code.fpd_c, tab.get(2));
            value_row(ui, "Ep (MPa, Table 3.2.4)", &mut dm.ep, code.ep, tab.get(2));
        });
    let rg = dm.rebar_grade();
    ui.label(theme::small(trf!(
        "{}: fsk {} / fsd {} / f'sd {} MPa, Es {:.2e}; stirrup fsv ≤ 330 MPa; β = {:.2}, εcu = {:.5}, ξb = {:.2} (rebar) / {:.2} (tendon), ηθ = {:.3}", "{}：fsk {} / fsd {} / f'sd {} MPa，Es {:.2e}；箍筋 fsv ≤ 330 MPa；β = {:.2}，εcu = {:.5}，ξb = {:.2}（钢筋）/ {:.2}（钢束），ηθ = {:.3}",
        viewport_poc::i18n::trs(rg.label()),
        rg.fsk(),
        rg.fsd(),
        rg.fsd_c(),
        rg.es(),
        design_codes::psc_design::beta_block(dm.fcu_k),
        design_codes::psc_design::eps_cu(dm.fcu_k),
        rg.xi_b(dm.fcu_k),
        dm.tendon_steel().xi_b(dm.fcu_k),
        design_codes::psc_design::eta_theta(dm.fcu_k)
    )));
    if ui
        .button(tr("Reset this material to code values"))
        .clicked()
    {
        *dm = dm.code_default();
    }
}

fn rebar_ui(ui: &mut egui::Ui, d: &mut PscDraft, model: &EditModel) {
    let secs: Vec<(u32, String)> = model
        .sections()
        .iter()
        .map(|s| (s.id.0, format!("{} {}", s.id.0, s.name)))
        .collect();
    if secs.is_empty() {
        ui.label(theme::small(tr(
            "No sections: define one in Properties → Section first.",
        )));
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Section"));
        egui::ComboBox::from_id_salt("p9_sec")
            .selected_text(trs(secs
                .get(d.sel)
                .map(|s| s.1.clone())
                .unwrap_or_default()))
            .show_ui(ui, |ui| {
                for (k, s) in secs.iter().enumerate() {
                    ui.selectable_value(&mut d.sel, k, trs(&s.1));
                }
            });
    });
    let sid = secs[d.sel.min(secs.len() - 1)].0;
    if !d.data.rebar.iter().any(|r| r.section == sid) {
        d.data.rebar.push(SectionRebar {
            section: sid,
            ..Default::default()
        });
    }
    let r = d
        .data
        .rebar
        .iter_mut()
        .find(|r| r.section == sid)
        .expect("pushed");
    let row = |ui: &mut egui::Ui, label: &str, v: &mut f64| {
        ui.label(trs(label));
        ui.add(egui::DragValue::new(v).speed(1.0).range(0.0..=1.0e7));
        ui.end_row();
    };
    ui.columns(2, |c| {
        c[0].strong(tr("Longitudinal — top"));
        egui::Grid::new("p9_rb_top")
            .num_columns(2)
            .show(&mut c[0], |ui| {
                row(ui, "As (mm²)", &mut r.top_as);
                row(ui, "a — centroid from face (mm)", &mut r.top_a);
                row(ui, "Bar d (mm)", &mut r.top_d);
                row(ui, "Clear cover c (mm)", &mut r.top_c);
            });
        c[1].strong(tr("Longitudinal — bottom"));
        egui::Grid::new("p9_rb_bot")
            .num_columns(2)
            .show(&mut c[1], |ui| {
                row(ui, "As (mm²)", &mut r.bottom_as);
                row(ui, "a — centroid from face (mm)", &mut r.bottom_a);
                row(ui, "Bar d (mm)", &mut r.bottom_d);
                row(ui, "Clear cover c (mm)", &mut r.bottom_c);
            });
    });
    ui.strong(tr("Shear reinforcement"));
    egui::Grid::new("p9_rb_sh").num_columns(2).show(ui, |ui| {
        row(ui, "Stirrups Asv, all legs (mm²)", &mut r.asv);
        row(ui, "Stirrup spacing sv (mm)", &mut r.sv);
        row(ui, "Bent bars Σ Asb·sinθs (mm²)", &mut r.asb_sin);
        row(ui, "Vertical prestress bars Apv (mm²)", &mut r.apv);
        row(ui, "Vertical bar spacing sp (mm)", &mut r.sp);
        row(ui, "Vertical bar σ'pe (MPa)", &mut r.sigma_pv);
        row(
            ui,
            "Torsion stirrup Ast1, one leg (mm², 0 = Asv/2)",
            &mut r.ast1,
        );
        row(
            ui,
            "Torsion longitudinal Astl (mm², 0 = top+bottom As)",
            &mut r.astl,
        );
    });
    ui.label(theme::small(
        tr("Top / bottom are the physical faces of the section. Prestressing steel comes from the tendon profiles (P8). \
         Crack width uses the bar d and cover of the tension face (tendon diameters not included — partial)."),
    ));
}

fn position_ui(ui: &mut egui::Ui, d: &mut PscDraft, model: &EditModel, sel: &[u32]) {
    ui.label(tr(
        "Design elements (checked at both ends I / J, like Civil NX)",
    ));
    ui.text_edit_multiline(&mut d.ids_text);
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                !sel.is_empty(),
                egui::Button::new(trf!("Use selection ({})", "使用选择集（{}）", sel.len())),
            )
            .clicked()
        {
            d.ids_text = ids_to_text(sel);
        }
        if ui.button(tr("All elements")).clicked() {
            let all: Vec<u32> = model.members().iter().map(|m| m.id.0).collect();
            d.ids_text = ids_to_text(&all);
        }
    });
    ui.separator();
    ui.label(tr(
        "Design section (if different from the analysis section):",
    ));
    let secs: Vec<(u32, String)> = model
        .sections()
        .iter()
        .map(|s| (s.id.0, s.name.clone()))
        .collect();
    let mut cur = d.data.design_sections.first().map_or(0, |(_, s)| *s);
    let before = cur;
    egui::ComboBox::from_id_salt("p9_dsec")
        .selected_text(trs(secs
            .iter()
            .find(|s| s.0 == cur)
            .map_or("(analysis section)".to_string(), |s| s.1.clone())))
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut cur, 0, tr("(analysis section)"));
            for (id, n) in &secs {
                ui.selectable_value(&mut cur, *id, trs(n));
            }
        });
    if cur != before {
        let ids = parse_ids(&d.ids_text).unwrap_or_default();
        d.data.design_sections = if cur == 0 {
            Vec::new()
        } else {
            ids.iter().map(|&e| (e, cur)).collect()
        };
    }
    ui.label(theme::small(
        tr("§5.2.8 positions (h/2 from supports, stirrup / web changes) are not generated — split elements there (partial)."),
    ));
}

fn role_list(ui: &mut egui::Ui, model: &EditModel, v: &mut Vec<u32>, id: &str) {
    egui::ScrollArea::vertical()
        .id_salt(id)
        .max_height(90.0)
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

fn combinations_ui(ui: &mut egui::Ui, d: &mut PscDraft, model: &EditModel, generate: &mut bool) {
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — use the JTG D60 generator below.",
        )));
    }
    let p = &mut d.data;
    ui.columns(3, |c| {
        c[0].strong(tr("ULS basic (5.1.2)"));
        role_list(&mut c[0], model, &mut p.uls, "p9_r0");
        c[1].strong(tr("Frequent (6.3, 6.4, 6.5)"));
        role_list(&mut c[1], model, &mut p.frequent, "p9_r1");
        c[2].strong(tr("Quasi-permanent"));
        role_list(&mut c[2], model, &mut p.quasi, "p9_r2");
    });
    ui.columns(2, |c| {
        c[0].strong(tr("Characteristic (7.1)"));
        role_list(&mut c[0], model, &mut p.characteristic, "p9_r3");
        c[1].strong(tr("Deflection: vehicle + pedestrian frequent"));
        role_list(&mut c[1], model, &mut p.deflection, "p9_r4");
    });
    ui.label(theme::small(
        tr("A Tendon (CS) term in a role combination is removed: prestress enters as resistance (ULS) / σpc (SLS); Mp2 = Tendon (CS) − primary."),
    ));
    ui.separator();
    ui.strong(tr("JTG D60-2015 §4.1 generator (factors unverified)"));
    let rows = D60Factors::provenance();
    coeff_grid(ui, "p9_d60", p.d60.fields_mut(), &rows);
    if ui
        .button(tr("Generate D60 combinations + assign roles"))
        .on_hover_text(tr("Permanent = CS cases (or self-weight cases), one set per moving-load case; re-running updates them"))
        .clicked()
    {
        *generate = true;
    }
}

fn perform_ui(
    ui: &mut egui::Ui,
    d: &PscDraft,
    res: Option<&PscResults>,
    perform: &mut bool,
    export: &mut bool,
    show_map: &mut bool,
    map_group: &mut Option<u8>,
) {
    ui.label(trf!(
        "{} element(s), {}; {} {}",
        "{} 个单元，{}；{} {}",
        d.data.members.len(),
        d.data.member_class().label(),
        if d.data.precast {
            "precast"
        } else {
            "cast-in-place"
        },
        ENV[(d.data.env.clamp(1, 7) - 1) as usize]
    ));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Perform Design")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        ui.checkbox(show_map, tr("PSC Result Diagram (ratio map)"));
        egui::ComboBox::from_id_salt("p9_mapg")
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
                "No current design result (run Perform Design).",
            )));
        }
        Some(r) => {
            egui::Grid::new("p9_sum")
                .num_columns(4)
                .striped(true)
                .show(ui, |ui| {
                    ui.strong(tr("Check"));
                    ui.strong(tr("Rows"));
                    ui.strong(tr("NG"));
                    ui.strong(tr("Max ratio"));
                    ui.end_row();
                    let mut kinds: Vec<PscCheck> = Vec::new();
                    for x in &r.rows {
                        if !kinds.contains(&x.check) {
                            kinds.push(x.check);
                        }
                    }
                    for k in kinds {
                        let rows: Vec<_> = r.rows.iter().filter(|x| x.check == k).collect();
                        let ng = rows.iter().filter(|x| !x.ok()).count();
                        let mx = rows
                            .iter()
                            .map(|x| x.ratio())
                            .fold(f64::NEG_INFINITY, f64::max);
                        ui.label(trs(k.label()));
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
            for w in &r.warnings {
                ui.label(theme::small(format!("⚠ {}", tr(w))));
            }
            if let Some(c) = r.interaction.first() {
                ui.strong(trf!(
                    "N-M interaction: element {} {} ({} curve(s))",
                    "N-M 相关曲线：单元 {} {}（共 {} 条）",
                    c.member,
                    c.part,
                    r.interaction.len()
                ));
                let (rect, _) =
                    ui.allocate_exact_size(egui::vec2(420.0, 240.0), egui::Sense::hover());
                let painter = ui.painter_at(rect);
                painter.rect_stroke(
                    rect,
                    0.0,
                    egui::Stroke::new(1.0_f32, egui::Color32::GRAY),
                    egui::StrokeKind::Inside,
                );
                let (mut nmin, mut nmax, mut mmax) = (0.0f64, 0.0f64, 1.0f64);
                for (n, m) in c.points.iter().chain(c.demands.iter()) {
                    nmin = nmin.min(*n);
                    nmax = nmax.max(*n);
                    mmax = mmax.max(m.abs());
                }
                let px = |n: f64, m: f64| {
                    egui::pos2(
                        rect.left()
                            + 34.0
                            + ((n - nmin) / (nmax - nmin).max(1.0)) as f32 * (rect.width() - 44.0),
                        rect.center().y - (m / mmax) as f32 * (rect.height() / 2.0 - 12.0),
                    )
                };
                // Axes: M = 0 and Nc = 0.
                painter.line_segment(
                    [px(nmin, 0.0), px(nmax, 0.0)],
                    egui::Stroke::new(0.5_f32, egui::Color32::DARK_GRAY),
                );
                painter.line_segment(
                    [px(0.0, -mmax), px(0.0, mmax)],
                    egui::Stroke::new(0.5_f32, egui::Color32::DARK_GRAY),
                );
                let pts: Vec<egui::Pos2> = c.points.iter().map(|(n, m)| px(*n, *m)).collect();
                painter.add(egui::Shape::line(
                    pts,
                    egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(80, 160, 255)),
                ));
                for (n, m) in &c.demands {
                    painter.circle_filled(px(*n, *m), 3.0, egui::Color32::from_rgb(230, 80, 60));
                }
                painter.text(
                    rect.left_bottom() + egui::vec2(34.0, -2.0),
                    egui::Align2::LEFT_BOTTOM,
                    trf!(
                        "Nc {:.0}…{:.0} kN, M ±{:.0} kN·m; red = demand (η·M)",
                        "Nc {:.0}…{:.0} kN，M ±{:.0} kN·m；红点 = 需求 (η·M)",
                        nmin,
                        nmax,
                        mmax
                    ),
                    egui::FontId::proportional(10.0),
                    egui::Color32::GRAY,
                );
            }
        }
    }
}

// ── Viewport overlay: ratio colour map ─────────────────────────────────

/// Ratio → colour: green (0) → yellow (0.8) → red (≥ 1).
pub(crate) fn ratio_color(q: f64) -> egui::Color32 {
    let q = q.clamp(0.0, 1.2);
    if q <= 0.8 {
        let t = (q / 0.8) as f32;
        egui::Color32::from_rgb((40.0 + 200.0 * t) as u8, (190.0 + 20.0 * t) as u8, 60)
    } else if q < 1.0 {
        let t = ((q - 0.8) / 0.2) as f32;
        egui::Color32::from_rgb(240, (210.0 - 110.0 * t) as u8, 40)
    } else {
        egui::Color32::from_rgb(225, 40, 40)
    }
}

pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    if !app.p9.show_map {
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
    let ratios = r.member_ratios_for(app.p9.map_group);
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
            painter.line_segment([pa, pb], egui::Stroke::new(7.0_f32, ratio_color(q)));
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
                ratio_color(q),
                crate::ui::labels::PRIO_VALUE,
            );
        }
    }
    // Legend.
    let x0 = rect.left() + 12.0;
    let y0 = rect.top() + 12.0;
    painter.text(
        egui::pos2(x0, y0),
        egui::Align2::LEFT_TOP,
        trf!(
            "PSC design: governing demand / capacity per element — {} (JTG 3362-2018)",
            "PSC设计：各单元控制需求 / 承载力 — {} (JTG 3362-2018)",
            viewport_poc::i18n::tr(
                app.p9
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
        painter.rect_filled(r0, 0.0, ratio_color(*q));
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

/// Model tables: design materials, rebar.
pub(crate) fn model_rows(
    model: &EditModel,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let s = |t: &str| t.to_string();
    let p = &model.loads().psc;
    match kind {
        T::PscMaterial => (
            [
                "Material", "fcu,k", "fck", "ftk", "fcd", "ftd", "Ec", "Rebar", "Stirrup",
                "Tendon", "fpk", "fpd", "f'pd", "Ep",
            ]
            .map(s)
            .to_vec(),
            model
                .materials()
                .iter()
                .map(|m| {
                    let d = p.material_for(model, Some(m.id.0));
                    vec![
                        format!("{} {}", m.id.0, m.name),
                        fmt_num(d.fcu_k),
                        fmt_num(d.fck),
                        fmt_num(d.ftk),
                        fmt_num(d.fcd),
                        fmt_num(d.ftd),
                        fmt_num(d.ec),
                        d.rebar_grade().label().into(),
                        d.stirrup_grade().label().into(),
                        d.tendon_steel().label().into(),
                        fmt_num(d.fpk),
                        fmt_num(d.fpd),
                        fmt_num(d.fpd_c),
                        fmt_num(d.ep),
                    ]
                })
                .collect(),
        ),
        T::PscRebar => (
            [
                "Section",
                "Top As",
                "a",
                "d",
                "c",
                "Bottom As",
                "a",
                "d",
                "c",
                "Asv",
                "sv",
                "Σ Asb sinθ",
                "Apv",
                "sp",
                "Ast1",
                "Astl",
            ]
            .map(s)
            .to_vec(),
            p.rebar
                .iter()
                .map(|r| {
                    let name = model
                        .section_prop(viewport_poc::properties::SectionId(r.section))
                        .map_or(format!("#{}", r.section), |x| {
                            format!("{} {}", r.section, x.name)
                        });
                    let mut v = vec![name];
                    v.extend(
                        [
                            r.top_as,
                            r.top_a,
                            r.top_d,
                            r.top_c,
                            r.bottom_as,
                            r.bottom_a,
                            r.bottom_d,
                            r.bottom_c,
                            r.asv,
                            r.sv,
                            r.asb_sin,
                            r.apv,
                            r.sp,
                            r.ast1,
                            r.astl,
                        ]
                        .iter()
                        .map(|x| fmt_num(*x)),
                    );
                    v
                })
                .collect(),
        ),
        _ => (Vec::new(), Vec::new()),
    }
}

/// Result tables (demand, capacity, ratio, OK / NG) of one check group.
pub(crate) fn result_rows(
    app: &ViewportApp,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let s = |t: &str| t.to_string();
    let Some(r) = current_results(app) else {
        return (
            vec![s(
                "(no current PSC design result — Design › PSC Design › Perform Design)",
            )],
            Vec::new(),
        );
    };
    let group = match kind {
        T::PscFlexure => 0,
        T::PscShear => 1,
        T::PscCrack => 2,
        T::PscStress => 3,
        T::PscConstruction => 4,
        T::PscCrackWidth => 5,
        T::PscDeflection => 6,
        T::PscAxial => 7,
        _ => return (Vec::new(), Vec::new()),
    };
    let header = [
        "Elem", "Part", "Check", "Tag", "Load", "Demand", "Capacity", "Unit", "Ratio", "Result",
        "Detail",
    ]
    .map(s)
    .to_vec();
    let rows = r
        .rows
        .iter()
        .filter(|x| x.check.table() == group)
        .map(|x| {
            vec![
                x.member.to_string(),
                x.part.to_string(),
                viewport_poc::i18n::tr(x.check.label()).to_string(),
                x.tag.clone(),
                x.load.clone(),
                format!("{:.3}", x.demand),
                format!("{:.3}", x.capacity),
                x.unit.to_string(),
                format!("{:.3}", x.ratio()),
                match (&x.extra_ng, x.ok()) {
                    (Some(e), _) => trf!("NG: {e}", "NG：{e}"),
                    (None, true) => s("OK"),
                    (None, false) => s("NG"),
                },
                x.detail.clone(),
            ]
        })
        .collect();
    (header, rows)
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_P9_DEMO=<scenario>` (debug builds only): `params`, `material`,
/// `rebar`, `combos`, `results`, `map`, `crack`, `deflection`, `torsion`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_P9_DEMO") else {
        return;
    };
    let mut model = if scenario == "torsion" {
        viewport_poc::psc_design::psc_column_demo()
    } else {
        viewport_poc::psc_design::p9_demo_bridge()
    };
    if scenario == "crack" {
        model.edit_loads(|l| l.psc.class = 2).expect("Type B");
    }
    app.project.load_model("P9 demo bridge".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.p9.pin_right = true;
    app.p8.show_tendons = false;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera
        .zoom(if matches!(scenario.as_str(), "map" | "deflection") {
            0.22
        } else {
            0.45
        });
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_psc_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::PscMaterial;
            app.open_psc_tool(PscTool::Parameters);
        }
        "material" => {
            app.table_kind = TableKind::PscMaterial;
            app.open_psc_tool(PscTool::Material);
        }
        "rebar" => {
            app.table_kind = TableKind::PscRebar;
            app.open_psc_tool(PscTool::Rebar);
        }
        "combos" => {
            app.table_kind = TableKind::Combination;
            app.open_psc_tool(PscTool::Combinations);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::PscFlexure;
            app.open_psc_tool(PscTool::Perform);
        }
        "map" => {
            run(app);
            app.p9.show_map = true;
            app.p9.map_group = Some(0);
            app.table_kind = TableKind::PscFlexure;
            app.bottom_dock_collapsed = false;
        }
        "crack" => {
            run(app);
            app.p9.show_map = true;
            app.p9.map_group = Some(5);
            app.table_kind = TableKind::PscCrackWidth;
            app.open_psc_tool(PscTool::Perform);
        }
        "torsion" => {
            run(app);
            app.p9.show_map = true;
            app.p9.map_group = Some(7);
            app.table_kind = TableKind::PscAxial;
            app.open_psc_tool(PscTool::Perform);
        }
        "deflection" => {
            run(app);
            app.p9.show_map = true;
            app.p9.map_group = Some(6);
            app.table_kind = TableKind::PscDeflection;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_and_colours() {
        for t in PscTool::ALL {
            assert!(!t.label().is_empty());
        }
        assert_eq!(ratio_color(1.5), egui::Color32::from_rgb(225, 40, 40));
        assert_ne!(ratio_color(0.0), ratio_color(0.9));
        let m = viewport_poc::psc_design::p9_demo_bridge();
        for k in [
            super::super::panes::TableKind::PscMaterial,
            super::super::panes::TableKind::PscRebar,
        ] {
            let (h, rows) = model_rows(&m, k);
            assert!(!h.is_empty() && !rows.is_empty(), "{k:?}");
            assert!(rows.iter().all(|r| r.len() == h.len()), "{k:?}");
        }
        assert_eq!(DesignCoefficients::provenance().len(), 66);
        for r in DesignCoefficients::provenance()
            .iter()
            .chain(D60Factors::provenance().iter())
        {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
            assert!(
                en_label(r.key).is_ascii()
                    || !en_label(r.key)
                        .chars()
                        .any(|c| ('\u{4e00}'..='\u{9fff}').contains(&c))
            );
        }
    }
}
