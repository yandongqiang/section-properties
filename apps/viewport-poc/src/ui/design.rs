//! GB 50017 member design panel — a dock tab next to the result tables.
//!
//! # What it shows
//!
//! * the checked members **sorted by utilisation, worst first**, with the
//!   governing check, the `x` the governing force was taken at and the result
//!   it came from;
//! * utilisation bands: `< 0.80` green, `0.80 – 1.00` amber, `>= 1.00` red
//!   (the existing [`TextPalette`] `ok` / `stale` / `error` hues);
//! * the selected member's **every** check with demand, capacity, utilisation
//!   and the crate's own clause/arithmetic `detail` string;
//! * an **always-visible** disclaimer listing the limit states the crate does
//!   not implement, and the sentence that a passing figure is not adequacy.
//!   It is drawn first, never behind a collapsing header, and never collapsed;
//! * the members that were **skipped**, with the reason, so nothing disappears
//!   silently.
//!
//! The panel owns no state: it reads the project, runs the adapter for the
//! displayed result, and keeps the selected row in egui's data map (the
//! `ViewportApp` field list is frozen).

use egui;

use design_codes::concrete::ConcreteDesignInput;
use design_codes::timber::TimberDesignInput;
use design_codes::{DesignInput, MemberDesignReport};
use viewport_poc::app_state::AnalysisKind;
use viewport_poc::design::{
    self, DesignInputKind, DesignRun, DesignScope, DesignSettings, MemberDesignInput,
    PASSING_IS_NOT_ADEQUACY, RESISTANCE_FACTOR, run_design_checks_with,
};
use viewport_poc::edit_model::{CombinationKind, MemberId};
use viewport_poc::section_def::SectionKind;

use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Force unit shown next to a check's demand / capacity.
const FORCE_UNIT: &str = "N";

/// egui data-map key of the selected member (`u32`).
const SELECTED_ID: &str = "design_panel.selected_member";

/// Utilisation band, with the panel's colour convention.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Band {
    /// `< 0.80` — green.
    Green,
    /// `0.80 … 1.00` (0.80 included, 1.00 excluded) — amber.
    Amber,
    /// `>= 1.00` — red.
    Red,
}

impl Band {
    /// Band of `utilization`.
    ///
    /// The boundaries are inclusive-low: exactly `0.80` is amber and exactly
    /// `1.00` is red, because both are already at the limit the band warns
    /// about.
    pub fn of(utilization: f64) -> Self {
        if utilization >= 1.0 {
            Self::Red
        } else if utilization >= 0.80 {
            Self::Amber
        } else {
            Self::Green
        }
    }

    /// Text colour for this band in the given theme.
    pub fn color(self, text: &TextPalette) -> egui::Color32 {
        match self {
            Self::Green => text.ok,
            Self::Amber => text.stale,
            Self::Red => text.error,
        }
    }

    /// Short tag shown in the table.
    pub const fn label(self) -> &'static str {
        match self {
            Self::Green => "OK",
            Self::Amber => "WATCH",
            Self::Red => "OVER",
        }
    }
}

/// One row of the sorted table.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    /// Member id.
    pub member: MemberId,
    /// Largest utilisation across the crate's checks.
    pub utilization: f64,
    /// Colour band of [`utilization`](Self::utilization).
    pub band: Band,
    /// Governing check name (machine-readable, from the crate).
    pub check: &'static str,
    /// `x` (m from the member's `i` end) of the governing force.
    pub x: f64,
    /// Section name.
    pub section: String,
    /// Material name.
    pub material: String,
}

/// Rows sorted by utilisation, **descending** (worst first); ties break on the
/// member id so the order is deterministic.
pub fn rows(run: &DesignRun) -> Vec<Row> {
    let mut rows: Vec<Row> = run
        .checked
        .iter()
        .map(|checked| Row {
            member: checked.member,
            utilization: checked.report.max_utilization,
            band: Band::of(checked.report.max_utilization),
            check: checked.governing_check(),
            x: checked.governing_x,
            section: checked.section_name.clone(),
            material: checked.material_name.clone(),
        })
        .collect();
    rows.sort_by(|a, b| {
        b.utilization
            .total_cmp(&a.utilization)
            .then_with(|| a.member.0.cmp(&b.member.0))
    });
    rows
}

/// Draw the panel for the project's displayed result.
///
/// Shows why it cannot run instead of an empty table when there is no model or
/// no current result — the same policy as the Results tables.
pub fn design_view(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    if app.project.model.is_none() {
        ui.label("No model loaded");
        return;
    };

    // ── Steel design code selector ───────────────────────────────────
    ui.horizontal(|ui| {
        ui.label("Steel code:");
        let label = match app.steel_design_code {
            None => "Auto (material name)",
            Some(design_codes::DesignCode::Gb50017) => "GB 50017",
            Some(design_codes::DesignCode::En1993) => "EN 1993",
            Some(design_codes::DesignCode::Aisc360Lrfd) => "AISC 360 LRFD",
            Some(design_codes::DesignCode::Aisc360Asd) => "AISC 360 ASD",
        };
        egui::ComboBox::from_id_salt("steel_design_code")
            .selected_text(label)
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut app.steel_design_code, None, "Auto (material name)");
                ui.selectable_value(
                    &mut app.steel_design_code,
                    Some(design_codes::DesignCode::Gb50017),
                    "GB 50017",
                );
                ui.selectable_value(
                    &mut app.steel_design_code,
                    Some(design_codes::DesignCode::En1993),
                    "EN 1993",
                );
                ui.selectable_value(
                    &mut app.steel_design_code,
                    Some(design_codes::DesignCode::Aisc360Lrfd),
                    "AISC 360 LRFD",
                );
                ui.selectable_value(
                    &mut app.steel_design_code,
                    Some(design_codes::DesignCode::Aisc360Asd),
                    "AISC 360 ASD",
                );
            });
    });
    ui.separator();

    let Some(model) = app.project.model.as_ref() else {
        ui.label("No model loaded");
        return;
    };
    let Some(result) = app.analysis_result() else {
        ui.label(egui::RichText::new("(no current result \u{2014} solve first)").color(text.stale));
        return;
    };
    // Only a linear static result carries factored design forces.  A mode
    // shape, a buckling factor or a spectrum peak is not one, and designing
    // from it would be worse than refusing.
    if app.project.analysis_kind() != AnalysisKind::Static {
        ui.label(
            egui::RichText::new(
                "(member design checks need a Static analysis \u{2014} this result is \
                 a mode / buckling factor / spectrum peak)",
            )
            .color(text.stale),
        );
        return;
    }

    // The loads that produced the displayed result (a combination's effective
    // sum, an envelope's retained sources) — never the active editing case's.
    let loads = app.project.diagram_member_loads();
    let combo = app.project.active_combo_result();
    let scope = match combo {
        Some(combo) if combo.kind == CombinationKind::Envelope => {
            // `diagrams` is the retained per-source data the sampler needs;
            // without it the envelope cannot be sampled per position, and
            // substituting the active case's loads would be wrong.
            let (Some(payload), true) = (combo.envelope.as_ref(), combo.diagrams_ready()) else {
                ui.label(
                    egui::RichText::new(
                        "(this envelope kept no per-source curves \u{2014} re-solve to check it)",
                    )
                    .color(text.stale),
                );
                return;
            };
            DesignScope::envelope(combo.name.clone(), &payload.diagrams)
        }
        Some(combo) => DesignScope::combination(combo.name.clone(), &loads),
        None => DesignScope::case(app.project.active_result_name().unwrap_or_default(), &loads),
    };

    let settings = DesignSettings {
        fy: app.project.steel_fy(),
        gamma_r: RESISTANCE_FACTOR,
        effective_length_factor: [app.project.steel_k_y(), app.project.steel_k_z()],
        steel_code: app.steel_design_code,
        ..Default::default()
    };
    let run = run_design_checks_with(model, result, &scope, &settings);
    show(ui, &run, app.dark_mode);
}

/// Draw a prepared run.  Pure view: no model, solver or adapter access, which
/// is what lets the panel be rendered headlessly in a test.
pub fn show(ui: &mut egui::Ui, run: &DesignRun, dark: bool) {
    let text = TextPalette::for_theme(dark);

    // ── Header ──────────────────────────────────────────────────────────
    ui.label(
        theme::body(format!(
            "Source: {}  \u{b7}  {} member(s) checked  \u{b7}  {} skipped",
            run.source.label(),
            run.checked.len(),
            run.skipped.len(),
        ))
        .strong(),
    );
    ui.label(
        theme::small(format!(
            "Governing forces are sampled along each member ({} positions plus every \
             point-load position), not read at its ends.  Section properties \u{2014} A, \
             I_y, I_z, the elastic moduli W_y, W_z and the static moments S_y, S_z \u{2014} \
             are computed from the section definition by the section-properties crate; the \
             definition is read from the section table's name (e.g. IPE300 or RECT \
             100\u{00d7}200) and must reproduce the table's A/Iy/Iz.  Shear is GB 50017-2017 \
             6.1.3's \u{03c0} = V\u{00b7}S/(I\u{00b7}t_w) \u{2264} f_v \u{2014} the \u{03c0} \u{2018}peak\u{2019} web stress, not \
             the average V/(A_w\u{00b7}f_v) \u{2014} with t_w the family's web thickness and \
             f_v = 0.58f (an approximation of GB Table 4.4.1's tabulated f_v).  Shapes with \
             no web (circle, tube, triangle) are skipped, never checked with A_w = A.  \
             f = fy / \u{03b3}R with \u{03b3}R = {RESISTANCE_FACTOR}.",
            design::SAMPLE_COUNT,
        ))
        .color(text.help),
    );
    ui.add_space(2.0);

    // ── Disclaimer: first, framed, always visible ───────────────────────
    disclaimer(ui, run, &text);
    ui.add_space(4.0);

    if run.checked.is_empty() {
        ui.label(egui::RichText::new("(no member could be checked)").color(text.stale));
    } else {
        ui.separator();
        table(ui, run, &text);
    }

    skipped(ui, run, &text);
}

/// The always-visible scope disclaimer.
///
/// Rendered directly in the panel's `Ui` (not inside a collapsing header), so
/// it is on screen the first time the tab is shown and cannot be collapsed
/// away.
fn disclaimer(ui: &mut egui::Ui, run: &DesignRun, text: &TextPalette) {
    egui::Frame::group(ui.style())
        .stroke(egui::Stroke::new(1.5_f32, text.stale))
        .show(ui, |ui| {
            ui.label(
                egui::RichText::new("NOT CHECKED BY THIS REPORT \u{2014} GB 50017 / EN 1993 subset")
                    .color(text.stale)
                    .strong(),
            );
            ui.label(
                theme::small(
                    "These limit states are NOT implemented (verbatim from design-codes):",
                )
                .color(text.stale),
            );
            for item in &run.not_implemented {
                ui.label(theme::small(format!("\u{2022} {item}")).color(text.stale));
            }
            ui.add_space(2.0);
            ui.label(
                egui::RichText::new(PASSING_IS_NOT_ADEQUACY)
                    .color(text.stale)
                    .strong(),
            );
        });
}

/// The sorted membership table plus the selected member's detail.
fn table(ui: &mut egui::Ui, run: &DesignRun, text: &TextPalette) {
    let selected_key = egui::Id::new(SELECTED_ID);
    let selected: Option<u32> = ui.data(|data| data.get_temp(selected_key));

    let rows = rows(run);
    egui::Grid::new("design_membership_grid")
        .striped(true)
        .num_columns(6)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            for head in ["Member", "Util", "Band", "Check", "x (m)", "Section"] {
                ui.label(theme::body(head).strong());
            }
            ui.end_row();

            for row in &rows {
                let is_selected = selected == Some(row.member.0);
                if ui
                    .selectable_label(is_selected, theme::mono(format!("M{}", row.member.0)))
                    .clicked()
                {
                    let next = if is_selected {
                        None
                    } else {
                        Some(row.member.0)
                    };
                    ui.data_mut(|data| match next {
                        Some(id) => data.insert_temp(selected_key, id),
                        None => data.remove::<u32>(selected_key),
                    });
                }
                ui.label(
                    theme::mono(format!("{:.3}", row.utilization)).color(row.band.color(text)),
                );
                ui.label(
                    egui::RichText::new(row.band.label())
                        .color(row.band.color(text))
                        .small(),
                );
                ui.label(theme::mono(row.check));
                ui.label(theme::mono(format!("{:.3}", row.x)));
                ui.label(theme::small(&row.section).color(text.help));
                ui.end_row();
            }
        });

    // ── Selected member: every check, with the crate's arithmetic ───────
    if let Some(id) = selected
        && let Some(checked) = run.checked.iter().find(|checked| checked.member.0 == id)
    {
        ui.add_space(6.0);
        ui.separator();
        detail(ui, checked, text);
    }
}

/// One member's full check list.
fn detail(ui: &mut egui::Ui, checked: &MemberDesignInput, text: &TextPalette) {
    let source = &checked.source;
    ui.label(
        theme::body(format!(
            "M{} \u{2014} {} ({}) / {} \u{2014} from {} at x = {:.3} m",
            checked.member.0,
            checked.section_name,
            checked.section_kind.label(),
            checked.material_name,
            source.label(),
            checked.governing_x,
        ))
        .strong(),
    );
    match &checked.input {
        DesignInputKind::Steel(input) => detail_steel(ui, checked, input, text),
        DesignInputKind::Timber(input) => detail_timber(ui, checked, input, text),
        DesignInputKind::Concrete(input) => detail_concrete(ui, checked, input, text),
    }
}

/// Steel-specific detail header (GB 50017 or EN 1993).
fn detail_steel(
    ui: &mut egui::Ui,
    checked: &MemberDesignInput,
    input: &DesignInput,
    text: &TextPalette,
) {
    ui.label(
        theme::small(format!(
            "{}  \u{b7}  L = {:.3} m  \u{b7}  \u{03bc} = [{:.2}, {:.2}]  \u{b7}  fy = {:.1} MPa, f = {:.1} MPa (derived)",
            input.code,
            input.length,
            input.effective_length_factor[0],
            input.effective_length_factor[1],
            input.material.fy / 1.0e6,
            input.material.f / 1.0e6,
        ))
        .color(text.help),
    );
    let section = &input.section;
    ui.label(
        theme::small(format!(
            "computed from the section definition: W_y = {:.4e} m\u{00b3}, W_z = {:.4e} m\u{00b3}, \
             A = {:.4e} m\u{00b2}  \u{b7}  S_y = {:.4e} m\u{00b3} (clause 6.1.3's S, first moment \
             of the area above the neutral axis)  \u{b7}  t_w = {:.4e} m, A_w = h_w\u{00b7}t_w = \
             {:.4e} m\u{00b2} ({})",
            section.wy,
            section.wz,
            section.area,
            section.sy,
            section.tw,
            section.web_area(),
            web_rule(checked.section_kind),
        ))
        .color(text.help),
    );
    ui.add_space(2.0);
    draw_checks(ui, &checked.report, text);
}

/// Timber-specific detail header (EN 1995-1-1 / GB 50005).
fn detail_timber(
    ui: &mut egui::Ui,
    checked: &MemberDesignInput,
    input: &TimberDesignInput,
    text: &TextPalette,
) {
    let m = &input.material;
    ui.label(
        theme::small(format!(
            "L = {:.3} m  \u{b7}  \u{03bc} = [{:.2}, {:.2}]  \u{b7}  k_mod = {:.2}, \u{03b3}_M = {:.2}",
            input.length,
            input.effective_length_factor[0],
            input.effective_length_factor[1],
            input.k_mod,
            input.gamma_m,
        ))
        .color(text.help),
    );
    let s = &input.section;
    ui.label(
        theme::small(format!(
            "timber: f_m,k = {:.1} MPa, f_t,k = {:.1} MPa, f_c,k = {:.1} MPa, f_v,k = {:.1} MPa \
             \u{b7}  E_mean = {:.1} GPa, E_05 = {:.1} GPa  \u{b7}  \
             W_y = {:.4e} m\u{00b3}, W_z = {:.4e} m\u{00b3}, A = {:.4e} m\u{00b2}",
            m.fm_k / 1.0e6,
            m.ft0_k / 1.0e6,
            m.fc0_k / 1.0e6,
            m.fv_k / 1.0e6,
            m.e0_mean / 1.0e9,
            m.e0_05 / 1.0e9,
            s.wy,
            s.wz,
            s.area,
        ))
        .color(text.help),
    );
    ui.add_space(2.0);
    draw_checks(ui, &checked.report, text);
}

/// Concrete-specific detail header (GB 50010-2010).
fn detail_concrete(
    ui: &mut egui::Ui,
    checked: &MemberDesignInput,
    input: &ConcreteDesignInput,
    text: &TextPalette,
) {
    let m = &input.material;
    let s = &input.section;
    ui.label(
        theme::small(format!(
            "L = {:.3} m  \u{b7}  \u{03c1}_t = {:.3}%, \u{03c1}_v = {:.4}%  \u{b7}  \u{03b3}_c = {:.2}, \u{03b3}_s = {:.2}",
            input.length,
            input.rho_tension * 100.0,
            input.rho_shear * 100.0,
            input.gamma_c,
            input.gamma_s,
        ))
        .color(text.help),
    );
    ui.label(
        theme::small(format!(
            "concrete: f_cu = {:.1} MPa, f_t = {:.2} MPa, f_y,rebar = {:.0} MPa  \u{b7}  \
             b = {:.3} m, h = {:.3} m, A = {:.4e} m\u{00b2}",
            m.fc / 1.0e6,
            m.ft / 1.0e6,
            m.fy_rebar / 1.0e6,
            s.b,
            s.h,
            s.area,
        ))
        .color(text.help),
    );
    ui.add_space(2.0);
    draw_checks(ui, &checked.report, text);
}

/// Render the check list (shared by steel, timber and concrete).
fn draw_checks(ui: &mut egui::Ui, report: &MemberDesignReport, text: &TextPalette) {
    for check in &report.checks {
        let band = Band::of(check.utilization);
        let colour = band.color(text);
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(check.name)
                    .strong()
                    .color(if check.governing { colour } else { text.label }),
            );
            ui.label(theme::mono(format!("util {:.3}", check.utilization)).color(colour));
            if check.governing {
                ui.label(theme::small("governing").color(colour));
            }
        });
        ui.label(
            theme::mono(format!(
                "demand {} {}   capacity {} {}",
                super::fmt(check.demand),
                unit_of(check.name),
                super::fmt(check.capacity),
                unit_of(check.name),
            ))
            .color(text.help),
        );
        ui.label(theme::small(&check.detail).color(text.help));
        ui.add_space(3.0);
    }
}

/// Unit of a check's demand / capacity, by the crate's stable check name.
fn unit_of(name: &str) -> &'static str {
    match name {
        "bending_major"
        | "bending_minor"
        | "lateral_torsional_buckling"
        | "flexure_major"
        | "flexure_minor" => "N\u{b7}m",
        // Clause 6.1.3 and 6.4 are *stress* inequalities, so the reported
        // demand and capacity are \u{03c0} and f_v / \u{03c0}_cr, not forces.
        "shear" | "web_shear_buckling" => "Pa",
        // The interactions and the local-buckling ratio are dimensionless:
        // `capacity == 1.0`.
        "combined_axial_bending"
        | "second_order_stability"
        | "local_buckling"
        | "combined_major"
        | "combined_minor"
        | "combined_axial_flexure" => "",
        _ => FORCE_UNIT,
    }
}

/// The GB 50017 web rule that produced this member's `t_w` (and, for context,
/// `h_w`).  The clause 6.1.3 peak check divides by `t_w`; `A_w` is reported
/// only so the web geometry is visible.
fn web_rule(kind: SectionKind) -> &'static str {
    match kind {
        SectionKind::IBeam => "t_w = web thickness, one web, h_w = h \u{2212} 2t_f",
        SectionKind::Box => "t_w = 2t, both webs, h_w = h \u{2212} 2t",
        SectionKind::Rectangle => "t_w = b, the whole solid section is the web",
        SectionKind::Channel => "t_w = web thickness, one web, h_w = h \u{2212} 2t_f",
        SectionKind::Tee => "t_w = web thickness, one web, h_w = h \u{2212} t_f",
        SectionKind::Angle => "t_w = leg thickness, h_w = leg A \u{2212} t",
        // Unreachable for a checked member: these families have no web and are
        // skipped with a named reason.
        SectionKind::Circle | SectionKind::Tube | SectionKind::Triangle => {
            "no GB web \u{2014} skipped"
        }
    }
}

/// The skipped members, with their reasons.
fn skipped(ui: &mut egui::Ui, run: &DesignRun, text: &TextPalette) {
    ui.add_space(6.0);
    ui.separator();
    ui.label(theme::body(format!("Skipped members ({})", run.skipped.len())).strong());
    if run.skipped.is_empty() {
        ui.label(theme::small("(none \u{2014} every member was checked)").color(text.help));
        return;
    }
    egui::Grid::new("design_skipped_grid")
        .striped(true)
        .num_columns(2)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            for (member, reason) in &run.skipped {
                ui.label(theme::mono(format!("M{}", member.0)));
                ui.label(theme::small(reason.reason()).color(text.stale));
                ui.end_row();
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use design_codes::{DesignInput, MemberForces, SteelMaterial, SteelSection, check_member};
    use viewport_poc::design::{
        DesignSkip, DesignSource, NOT_IMPLEMENTED, PASSING_IS_NOT_ADEQUACY,
    };

    /// A checked member whose bending utilisation is exactly `utilization`
    /// (the crate computes `demand / capacity` from the numbers below, so the
    /// result is not a fabricated report).
    fn fake_member(id: u32, utilization: f64) -> MemberDesignInput {
        let section = SteelSection {
            area: 1.0e-2,
            area_net: 1.0e-2,
            wy: 1.0e-3,
            wz: 2.0e-4,
            iy: 1.0e-4,
            iz: 2.0e-5,
            // Rectangle-consistent static moments (b = 0.1, h = 0.2): the
            // fixture only needs them positive and finite, but using the
            // closed form keeps it recognisable as a real section.
            sy: 5.0e-4,
            sz: 2.5e-4,
            tw: 0.01,
            hw: 0.4,
            bf: 0.075,
            tf: 0.01,
            j: 1.0e-7,
            iw: 1.0e-8,
        };
        let material = SteelMaterial {
            fy: 235.0e6,
            f: 215.0e6,
            e: 206.0e9,
            g: 79.0e9,
        };
        let my = utilization * 1.05 * section.wy * material.f;
        let input = DesignInput::new(
            MemberForces::new(0.0, my, 0.0, 0.0, 0.0),
            section,
            material,
            4.0,
        );
        let report = check_member(&input).unwrap();
        MemberDesignInput {
            member: MemberId(id),
            section_name: "S1".to_string(),
            section_kind: SectionKind::Rectangle,
            material_name: "Q235".to_string(),
            input: DesignInputKind::Steel(input),
            report,
            governing_x: 2.0,
            source: DesignSource::Case("DL".to_string()),
        }
    }

    fn run_with(
        members: Vec<MemberDesignInput>,
        skipped: Vec<(MemberId, DesignSkip)>,
    ) -> DesignRun {
        DesignRun {
            checked: members,
            skipped,
            source: DesignSource::Case("DL".to_string()),
            not_implemented: NOT_IMPLEMENTED.to_vec(),
        }
    }

    fn collect(shape: &egui::epaint::Shape, out: &mut String) {
        match shape {
            egui::epaint::Shape::Text(text) => {
                out.push_str(text.galley.text());
                out.push('\n');
            }
            egui::epaint::Shape::Vec(shapes) => {
                for shape in shapes {
                    collect(shape, out);
                }
            }
            _ => {}
        }
    }

    /// Draw the panel once headlessly and return every string it painted.
    fn rendered(run: &DesignRun) -> String {
        paint(None, run)
    }

    /// As [`rendered`], but with `member` pre-selected, so the per-member
    /// detail block (the moduli, `S_y`, `t_w` and every check's clause line) is
    /// painted too.
    fn rendered_selecting(run: &DesignRun, member: u32) -> String {
        paint(Some(member), run)
    }

    fn paint(selected_member: Option<u32>, run: &DesignRun) -> String {
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 800.0),
            )),
            ..Default::default()
        };
        let output = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    if let Some(member) = selected_member {
                        ui.data_mut(|data| {
                            data.insert_temp(egui::Id::new(SELECTED_ID), member);
                        });
                    }
                    show(ui, run, true);
                });
            });
        });
        let mut text = String::new();
        for clipped in &output.shapes {
            collect(&clipped.shape, &mut text);
        }
        text
    }

    // ── 6. Sorting and the colour bands ─────────────────────────────────

    #[test]
    fn panel_sorts_by_utilisation_and_bands_colours() {
        // Bands: documented boundaries are inclusive-low.
        let text = TextPalette::for_theme(true);
        assert_eq!(Band::of(0.0), Band::Green);
        assert_eq!(Band::of(0.7999), Band::Green);
        assert_eq!(Band::of(0.80), Band::Amber);
        assert_eq!(Band::of(0.9999), Band::Amber);
        assert_eq!(Band::of(1.0), Band::Red);
        assert_eq!(Band::of(1.5), Band::Red);
        assert_eq!(Band::Green.color(&text), text.ok);
        assert_eq!(Band::Amber.color(&text), text.stale);
        assert_eq!(Band::Red.color(&text), text.error);

        // Three members in a deliberately unsorted order.
        let run = run_with(
            vec![
                fake_member(0, 0.5),
                fake_member(1, 1.2),
                fake_member(2, 0.9),
            ],
            Vec::new(),
        );
        let rows = rows(&run);
        assert_eq!(rows.len(), 3);
        assert_eq!(
            rows.iter().map(|row| row.member.0).collect::<Vec<_>>(),
            vec![1, 2, 0],
            "rows must be sorted by utilisation, worst first"
        );
        assert_eq!(rows[0].band, Band::Red);
        assert_eq!(rows[1].band, Band::Amber);
        assert_eq!(rows[2].band, Band::Green);
        // The governing check and its x are carried through.
        for row in &rows {
            assert_eq!(row.check, "bending_major");
            assert_eq!(row.x, 2.0);
        }

        // The rendered table shows them in that order too.
        let painted = rendered(&run);
        let over = painted.find("M1").expect("M1 row");
        let watch = painted.find("M2").expect("M2 row");
        let ok = painted.find("M0").expect("M0 row");
        assert!(over < watch && watch < ok, "table must paint worst first");
        assert!(painted.contains("1.200") && painted.contains("0.900"));
        assert!(painted.contains("OVER") && painted.contains("WATCH"));
    }

    // ── 7. The disclaimer ───────────────────────────────────────────────

    /// The not-implemented list and the adequacy sentence are painted on the
    /// **first** frame, above the table — not behind a collapsed header and
    /// not at the bottom of the panel.
    #[test]
    fn panel_shows_the_not_implemented_disclaimer() {
        let run = run_with(vec![fake_member(0, 0.4)], Vec::new());
        let painted = rendered(&run);

        assert!(
            painted.contains(PASSING_IS_NOT_ADEQUACY),
            "the adequacy sentence must be visible on first display; painted: {painted}"
        );
        assert!(
            painted.contains("NOT CHECKED BY THIS REPORT"),
            "the disclaimer needs its heading"
        );
        for item in NOT_IMPLEMENTED {
            assert!(
                painted.contains(item),
                "not-implemented item missing from the panel: {item}"
            );
        }

        // It sits above the membership table.
        let disclaimer = painted.find("NOT CHECKED BY THIS REPORT").unwrap();
        let first_row = painted.find("M0").expect("M0 row");
        assert!(
            disclaimer < first_row,
            "the disclaimer must be painted above the table"
        );
    }

    // ── 7b. The section-property source ─────────────────────────────────

    /// The panel must state where the section properties came from.  The old
    /// equivalent-rectangle wording is gone, the computed source is named, and
    /// the **shear form** is spelled out: clause 6.1.3's peak, not the average
    /// web stress, with `f_v`'s assumption stated.
    #[test]
    fn panel_labels_the_property_source() {
        let run = run_with(vec![fake_member(0, 0.4)], Vec::new());
        let painted = rendered(&run);
        let lower = painted.to_lowercase();

        assert!(
            !lower.contains("equivalent"),
            "the panel must not describe the properties as an equivalent shape; painted: {painted}"
        );
        assert!(
            painted.contains("computed from the section definition"),
            "the computed source must be named; painted: {painted}"
        );
        assert!(
            painted.contains("section-properties"),
            "the crate that computes them must be named; painted: {painted}"
        );
        assert!(
            painted.contains("the static moments S_y, S_z"),
            "the static moments must be named as part of the computed source; painted: {painted}"
        );

        // Selecting the member paints the per-member line, where S_y's value and
        // the family's web rule appear.
        let detail = rendered_selecting(&run, 0);
        assert!(
            detail.contains("S_y = ") && detail.contains("6.1.3's S"),
            "S_y and its meaning must be shown for the member; painted: {detail}"
        );
        assert!(
            detail.contains("t_w = ") && detail.contains("A_w = h_w\u{b7}t_w ="),
            "the web geometry must be shown; painted: {detail}"
        );
    }

    // ── 7c. The shear form and the skips ────────────────────────────────

    /// The panel must name the shear **form** it reports (clause 6.1.3's peak,
    /// `τ = V·S/(I·t_w) ≤ f_v`), must not call it an average web stress, must
    /// state the `f_v` assumption — and must list any member whose shear check
    /// was skipped, with its reason.
    #[test]
    fn panel_reports_the_shear_form_and_skips() {
        let run = run_with(
            vec![fake_member(0, 0.4)],
            vec![
                (MemberId(7), DesignSkip::NoWebArea),
                (MemberId(9), DesignSkip::NoSection),
            ],
        );
        let painted = rendered(&run);
        let lower = painted.to_lowercase();

        // The form, with its clause.
        assert!(
            painted.contains("6.1.3"),
            "the shear clause must be named; painted: {painted}"
        );
        assert!(
            painted.contains("V\u{b7}S/(I\u{b7}t_w)"),
            "the peak expression must be shown; painted: {painted}"
        );
        assert!(
            painted.contains("peak"),
            "the form must be identified as the peak web stress; painted: {painted}"
        );
        // The average form must not be described as what is checked.
        assert!(
            !lower.contains("web-area simplification"),
            "the removed average-web form must not be described as the check; painted: {painted}"
        );
        // The f_v assumption, stated rather than implied.
        assert!(
            painted.contains("f_v = 0.58f"),
            "f_v must be stated; painted: {painted}"
        );
        assert!(
            lower.contains("approximation of gb table 4.4.1"),
            "the f_v assumption must be labelled as one; painted: {painted}"
        );

        // Skipped members and their reasons are listed, never omitted.
        assert!(
            painted.contains("Skipped members (2)"),
            "painted: {painted}"
        );
        assert!(
            painted.contains(DesignSkip::NoWebArea.reason()),
            "the no-web reason must be shown verbatim; painted: {painted}"
        );
        assert!(
            painted.contains(DesignSkip::NoSection.reason()),
            "every skip reason must be shown; painted: {painted}"
        );
        assert!(painted.contains("M7") && painted.contains("M9"));
        // … and the reason says *why* the shear check is missing, not just
        // "skipped".
        assert!(
            DesignSkip::NoWebArea.reason().contains("t_w"),
            "the no-web reason must name the quantity the peak form needs"
        );

        // The per-check detail line must also name the form, so the number can
        // never be read without its expression.
        let detail = rendered_selecting(&run, 0);
        assert!(
            detail.contains("6.1.3 (peak web stress)"),
            "each check's detail must name clause 6.1.3 and the peak form; painted: {detail}"
        );
        assert!(
            detail.contains("\u{03c0} = V\u{b7}S/(I\u{b7}t_w)"),
            "the substituted expression must be shown; painted: {detail}"
        );
    }

    // ── 9. End to end: the panel reads the app's displayed result ───────
    /// `design_view` resolves the displayed source, runs the adapter and
    /// paints the table — the wiring the pure `show` tests cannot cover.
    #[test]
    fn panel_renders_the_displayed_result() {
        use viewport_poc::model::PresetModel;
        use viewport_poc::persistence;

        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        app.project
            .load_model("portal".to_string(), PresetModel::Portal.build_edit());
        app.rebuild_scene();
        app.run_solve();
        assert!(
            app.project.analysis_result().is_some(),
            "the portal preset must solve: {:?}",
            app.messages.last().map(|m| m.text.clone())
        );

        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 800.0),
            )),
            ..Default::default()
        };
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        let output = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| design_view(&mut app, ui));
            });
        });
        let mut painted = String::new();
        for clipped in &output.shapes {
            collect(&clipped.shape, &mut painted);
        }

        assert!(
            painted.contains("Source: case"),
            "the panel must name the displayed source; painted: {painted}"
        );
        assert!(painted.contains(PASSING_IS_NOT_ADEQUACY));
        assert!(
            painted.contains("member(s) checked"),
            "the header must report the run: {painted}"
        );
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint,
            "viewing the report must not touch the model"
        );
    }

    /// Draw `design_view` once headlessly and return every string it painted.
    fn rendered_view(app: &mut ViewportApp) -> String {
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 800.0),
            )),
            ..Default::default()
        };
        let output = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| design_view(app, ui));
            });
        });
        let mut text = String::new();
        for clipped in &output.shapes {
            collect(&clipped.shape, &mut text);
        }
        text
    }

    /// With no model, or a model that has not been solved, the panel says why
    /// it cannot check instead of showing an empty or fabricated utilisation.
    /// (Re-targets the old adapter test that asserted the same refusal.)
    #[test]
    fn panel_refuses_without_a_model_or_result() {
        use viewport_poc::model::PresetModel;
        use viewport_poc::persistence;

        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        let painted = rendered_view(&mut app);
        assert!(
            painted.contains("No model loaded"),
            "the panel must say there is no model; painted: {painted}"
        );

        app.project
            .load_model("portal".to_string(), PresetModel::Portal.build_edit());
        let painted = rendered_view(&mut app);
        assert!(
            painted.contains("no current result"),
            "the panel must ask for a solve; painted: {painted}"
        );
    }

    // ── 8. Skipped members ──────────────────────────────────────────────

    #[test]
    fn panel_lists_skipped_members() {
        let run = run_with(
            vec![fake_member(0, 0.4)],
            vec![
                (MemberId(7), DesignSkip::NoSection),
                (MemberId(9), DesignSkip::NonSteelMaterial),
            ],
        );
        let painted = rendered(&run);
        assert!(
            painted.contains("Skipped members (2)"),
            "painted: {painted}"
        );
        assert!(painted.contains("M7") && painted.contains("M9"));
        assert!(
            painted.contains(DesignSkip::NoSection.reason()),
            "the reason must be shown verbatim"
        );
        assert!(
            painted.contains(DesignSkip::NonSteelMaterial.reason()),
            "the reason must be shown verbatim"
        );
    }
}
