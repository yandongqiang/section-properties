//! Centre workspace: the active module's content plus the centre-scoped
//! bottom output dock (Phase 159-B2/C, revised for the 方案 B chrome).
//!
//! # Why a workspace module
//!
//! The left **Project** panel and the right panel are root-level
//! [`egui::SidePanel`]s, so the remaining screen region is the *centre
//! workspace*.  Everything that belongs to the centre — the active content and
//! the resizable bottom output dock — is laid out **inside** that region with
//! the nested [`egui::TopBottomPanel::show_inside`] API.  A root-level
//! `TopBottomPanel::bottom(...).show(ctx, …)` would span the *whole* window
//! width, which is exactly what this phase forbids: the dock's left and right
//! edges must align with the centre workspace (between the two side panels).
//!
//! # Layout hierarchy
//!
//! ```text
//! Status Bar                (root bottom panel — spans the full width)
//! Main Workspace (horizontal):
//!   Left Project Panel      (root SidePanel::left, full main-workspace height)
//!   Centre Workspace        (root CentralPanel):
//!       Flexible content    (the active work module's body)
//!       Bottom Dock         (nested TopBottomPanel::bottom::show_inside, resizable)
//!   Right Auxiliary Panel   (root SidePanel::right, full main-workspace height)
//! ```
//!
//! # One switcher: the module buttons
//!
//! The module buttons of the single top bar (`ui/menu.rs`, `Model | Section |
//! Boundary | Load | Analysis | Results`) are the **single** switcher.  There
//! is no separate centre tab bar — and, by design, the centre does **not**
//! mirror the right panel either: every module keeps the **3-D viewport** in
//! the centre, and a module's own panels live in the inspector (and the bottom
//! dock's `Results` tab for the numeric tables).  A module therefore never
//! shows the same body twice on screen.
//!
//! This is pure **view** state: switching a module only writes
//! [`ViewportApp::module`](crate::ViewportApp) and never touches the `Project`,
//! the `EditModel`, the `EditHistory`, the selection, the camera or the
//! display options, so camera / display / selection / model revision /
//! analysis status are all preserved across module switches (asserted by
//! test).
//!
//! [`Project`]: viewport_poc::app_state::Project

use egui;

use structural_analysis::Dof3D;
use viewport_poc::app_state::{ActiveResult, AnalysisKind, AnalysisStatus, ModelSummary};
use viewport_poc::edit_model::LoadCaseId;
use viewport_poc::units::UnitSystem;

use super::theme::{self, TextPalette};
use super::fmt;
use crate::ViewportApp;

/// Draw the centre workspace: the 3-D viewport plus the centre-scoped,
/// resizable bottom output dock.
///
/// Must be called **after** the left / right side panels and the status bar so
/// the root [`egui::CentralPanel`] naturally receives the centre region only.
pub fn show_center_workspace(app: &mut ViewportApp, ctx: &egui::Context) {
    egui::CentralPanel::default().show(ctx, |ui| {
        // ── Bottom output dock (nested → centre-scoped width) ───────────
        // Stays visible for every module.  Laying it out *inside* this `Ui` is
        // what keeps its left/right edges aligned with the centre workspace.
        super::status::show_output_dock(app, ui);

        // ── Flexible content region ─────────────────────────────────────
        // Always the 3-D viewport: a module's panels live in the inspector /
        // dock, so the centre never duplicates the right panel.
        super::viewport::show_viewport(app, ui);
    });

    // ── Create-shell dialog (shells are first-class model entities) ─────
    // A modal model-editing window drawn over the centre workspace.  Its
    // state lives in egui's data map (the `ViewportApp` field list is
    // frozen), and the always-on centre workspace is the one `ctx`-level
    // hook every frame reaches without touching `main.rs` — the same
    // single-command-layer path the palette / Edit menu dispatch through.
    super::shells::show_shell_create_dialog(app, ctx);
    super::solids::show_solid_create_dialog(app, ctx);
    // ── Mesh generation dialogs (shell grid / hex block) ───────────
    // Same single-command path and the same data-map state; both carry a
    // cached dry run whose welded nodes the viewport highlights.
    super::mesh::show_shell_mesh_dialog(app, ctx);
    super::mesh::show_hex_mesh_dialog(app, ctx);
}

/// Sub-tab within the Results table panel.
#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum ResultsTab {
    #[default]
    Nodes,
    Members,
    Reactions,
    Modal,
    Spectrum,
    Buckling,
    TimeHistory,
    Harmonic,
    Nonlinear,
}

/// Returns `true` if `label` (e.g. `"N5"`, `"M3"`) matches the search string.
fn matches_search(search: &str, label: &str) -> bool {
    search.is_empty() || label.contains(search)
}

/// Results tables: the tabular analysis results (nodal displacements /
/// reactions and member end forces), drawn in the bottom dock's Results tab.
///
/// Enhanced with a load-case/combination switcher, search filter, sub-tabs
/// (Nodes / Members / Reactions / Modal / TimeHistory), a local/global force
/// toggle for the member table, and a dedicated support-reactions table.
pub(crate) fn results_view(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    if app.project.model.as_ref().is_none() {
        ui.label("No model loaded");
        return;
    }
    if app.analysis_result().is_none() {
        ui.label(egui::RichText::new("(no current result \u{2014} solve first)").color(text.stale));
        return;
    }

    // A short header repeats the headline status so the panel is self-describing.
    {
        let model = app.project.model.as_ref().unwrap();
        let summary = ModelSummary::from_model(model);
        ui.label(
            theme::small(format!(
                "{} node(s) \u{b7} {} member(s) \u{b7} {}",
                summary.n_nodes,
                summary.n_members,
                match app.project.analysis_status() {
                    AnalysisStatus::Current => "analysis current",
                    AnalysisStatus::Stale => "analysis STALE \u{2014} re-run",
                    AnalysisStatus::Failed => "analysis FAILED",
                    AnalysisStatus::NeverSolved => "analysis not run",
                }
            ))
            .color(text.help),
        );
    }
    ui.separator();

    // ── Toolbar: case switcher + search filter + sub-tabs ──
    let search_id = ui.id().with("search");
    let tab_id = ui.id().with("results_tab");
    let local_id = ui.id().with("local_forces");
    let sort_col_id = ui.id().with("sort_col");
    let sort_asc_id = ui.id().with("sort_asc");

    let mut search: String = ui.memory(|m| m.data.get_temp(search_id).unwrap_or_default());
    let mut active_tab: ResultsTab = ui.memory(|m| m.data.get_temp(tab_id).unwrap_or_default());
    let mut show_local: bool = ui.memory(|m| m.data.get_temp(local_id).unwrap_or(true));
    let mut sort_col: usize = ui.memory(|m| m.data.get_temp(sort_col_id).unwrap_or(0));
    let mut sort_asc: bool = ui.memory(|m| m.data.get_temp(sort_asc_id).unwrap_or(true));

    // Snapshot case/combination labels for the switcher (avoid holding a
    // borrow of app.project across the mutable set_active_* calls).
    let (cur_kind, cur_id, cases, combos) = match app.project.analysis.as_ref() {
        Some(a) => (
            app.project.active_result_kind(),
            app.project.active_result_id(),
            a.case_labels(),
            a.combination_labels(),
        ),
        None => (ActiveResult::Case, LoadCaseId(0), Vec::new(), Vec::new()),
    };
    let is_modal = app.project.analysis_kind() == AnalysisKind::Modal;
    let has_spectrum = app.project.response_spectrum_result().is_some();
    let has_buckling = app.project.buckling_result().is_some();
    let has_th = app.time_history_result().is_some();
    let has_harmonic = app.harmonic_result().is_some();
    let has_nonlinear = !app.nonlinear_summary().is_empty();

    ui.horizontal(|ui| {
        // Load case / combination switcher.
        if !cases.is_empty() || !combos.is_empty() {
            let selected_text = match cur_kind {
                ActiveResult::Case => cases
                    .iter()
                    .find(|(id, _)| *id == cur_id)
                    .map(|(_, n)| format!("Case: {n}"))
                    .unwrap_or_else(|| "Case: ?".to_string()),
                ActiveResult::Combination => combos
                    .iter()
                    .find(|(id, _)| *id == cur_id)
                    .map(|(_, n)| format!("Combo: {n}"))
                    .unwrap_or_else(|| "Combo: ?".to_string()),
            };
            egui::ComboBox::from_id_salt("case_selector")
                .selected_text(selected_text)
                .width(180.0)
                .show_ui(ui, |ui| {
                    for (id, name) in &cases {
                        let sel = cur_kind == ActiveResult::Case && cur_id == *id;
                        if ui.selectable_label(sel, format!("Case: {name}")).clicked() && !sel {
                            app.project.set_active_case(*id);
                        }
                    }
                    if !combos.is_empty() {
                        ui.separator();
                    }
                    for (id, name) in &combos {
                        let sel = cur_kind == ActiveResult::Combination && cur_id == *id;
                        if ui.selectable_label(sel, format!("Combo: {name}")).clicked() && !sel {
                            app.project.set_active_combination(*id);
                        }
                    }
                });
            ui.separator();
        }

        ui.label("Filter:");
        ui.add(
            egui::TextEdit::singleline(&mut search)
                .desired_width(80.0)
                .hint_text("N5, M3, \u{2026}"),
        );
        ui.separator();
        ui.selectable_value(&mut active_tab, ResultsTab::Nodes, "Nodes");
        ui.selectable_value(&mut active_tab, ResultsTab::Members, "Members");
        ui.selectable_value(&mut active_tab, ResultsTab::Reactions, "Reactions");
        if is_modal {
            ui.selectable_value(&mut active_tab, ResultsTab::Modal, "Modal");
        }
        if has_spectrum {
            ui.selectable_value(&mut active_tab, ResultsTab::Spectrum, "Spectrum");
        }
        if has_buckling {
            ui.selectable_value(&mut active_tab, ResultsTab::Buckling, "Buckling");
        }
        if has_th {
            ui.selectable_value(&mut active_tab, ResultsTab::TimeHistory, "Time History");
        }
        if has_harmonic {
            ui.selectable_value(&mut active_tab, ResultsTab::Harmonic, "Harmonic");
        }
        if has_nonlinear {
            ui.selectable_value(&mut active_tab, ResultsTab::Nonlinear, "Nonlinear");
        }
    });

    // Reset stale sub-tab: if the active tab's data is no longer available
    // (e.g. switched from Modal to Static), fall back to Nodes.
    let tab_visible = match active_tab {
        ResultsTab::Nodes | ResultsTab::Members | ResultsTab::Reactions => true,
        ResultsTab::Modal => is_modal,
        ResultsTab::Spectrum => has_spectrum,
        ResultsTab::Buckling => has_buckling,
        ResultsTab::TimeHistory => has_th,
        ResultsTab::Harmonic => has_harmonic,
        ResultsTab::Nonlinear => has_nonlinear,
    };
    if !tab_visible {
        active_tab = ResultsTab::Nodes;
    }

    if active_tab == ResultsTab::Members {
        ui.horizontal(|ui| {
            ui.checkbox(&mut show_local, "Local forces");
            ui.label(theme::small(if show_local {
                "(member local coords)"
            } else {
                "(global coords)"
            }));
        });
    }

    ui.memory_mut(|m| {
        m.data.insert_temp(search_id, search.clone());
        m.data.insert_temp(tab_id, active_tab);
        m.data.insert_temp(local_id, show_local);
        m.data.insert_temp(sort_col_id, sort_col);
        m.data.insert_temp(sort_asc_id, sort_asc);
    });

    let search = search.trim();
    let units = app.units;

    // Re-borrow model and result after potential case switch.
    let model = app.project.model.as_ref().unwrap();
    let result = match app.analysis_result() {
        Some(r) => r,
        None => return,
    };

    match active_tab {
        ResultsTab::Nodes => show_nodes_table(model, result, ui, search, units, &mut sort_col, &mut sort_asc),
        ResultsTab::Members => show_members_table(model, result, ui, search, show_local, &mut sort_col, &mut sort_asc),
        ResultsTab::Reactions => show_reactions_table(model, result, ui, search, units, &mut sort_col, &mut sort_asc),
        ResultsTab::Modal => show_modal_table(&cases, ui),
        ResultsTab::Spectrum => show_spectrum_table(app, ui),
        ResultsTab::Buckling => show_buckling_table(app, ui),
        ResultsTab::TimeHistory => show_th_table(app, model, ui, search, units),
        ResultsTab::Harmonic => show_harmonic_table(app, model, ui, search, units),
        ResultsTab::Nonlinear => show_nonlinear_table(app, ui),
    }
}

/// Clickable sortable column header.
fn sortable_header(ui: &mut egui::Ui, col: usize, label: &str, sort_col: usize, sort_asc: bool, out_col: &mut usize, out_asc: &mut bool) {
    let marker = if sort_col == col {
        if sort_asc { " \u{25b2}" } else { " \u{25bc}" }
    } else {
        ""
    };
    if ui.selectable_label(sort_col == col, format!("{label}{marker}")).clicked() {
        if *out_col == col {
            *out_asc = !*out_asc;
        } else {
            *out_col = col;
            *out_asc = true;
        }
    }
}

/// Nodes table: Node | ux | uy | uz | rx | ry | rz | |u|
fn show_nodes_table(
    model: &viewport_poc::edit_model::EditModel,
    result: &structural_analysis::FrameAnalysisResult3D,
    ui: &mut egui::Ui,
    search: &str,
    units: UnitSystem,
    sort_col: &mut usize,
    sort_asc: &mut bool,
) {
    let mut rows: Vec<(u32, [f64; 6], f64)> = Vec::new();
    for (i, node) in model.nodes().iter().enumerate() {
        let label = format!("N{}", node.id.0);
        if !matches_search(search, &label) {
            continue;
        }
        let disp = [
            units.len(result.displacement(i, Dof3D::Ux).unwrap_or(0.0)),
            units.len(result.displacement(i, Dof3D::Uy).unwrap_or(0.0)),
            units.len(result.displacement(i, Dof3D::Uz).unwrap_or(0.0)),
            units.len(result.displacement(i, Dof3D::Rx).unwrap_or(0.0)),
            units.len(result.displacement(i, Dof3D::Ry).unwrap_or(0.0)),
            units.len(result.displacement(i, Dof3D::Rz).unwrap_or(0.0)),
        ];
        let umag = (disp[0] * disp[0] + disp[1] * disp[1] + disp[2] * disp[2]).sqrt();
        rows.push((node.id.0, disp, umag));
    }

    if rows.is_empty() {
        ui.label("No nodes match filter");
        return;
    }

    // Sort by selected column.
    sort_nodes(&mut rows, *sort_col, *sort_asc);

    ui.label(format!("{} node(s)", rows.len()));
    egui::ScrollArea::horizontal().show(ui, |ui| {
        egui::Grid::new("nodes_table")
            .striped(true)
            .num_columns(8)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                sortable_header(ui, 0, "Node", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 1, &format!("ux ({})", units.length_label()), *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 2, &format!("uy ({})", units.length_label()), *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 3, &format!("uz ({})", units.length_label()), *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 4, "rx (rad)", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 5, "ry (rad)", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 6, "rz (rad)", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 7, "|u|", *sort_col, *sort_asc, sort_col, sort_asc);
                ui.end_row();
                for (id, d, umag) in &rows {
                    ui.label(theme::mono(format!("N{}", id)));
                    ui.label(theme::mono(fmt(d[0])));
                    ui.label(theme::mono(fmt(d[1])));
                    ui.label(theme::mono(fmt(d[2])));
                    ui.label(theme::mono(fmt(d[3])));
                    ui.label(theme::mono(fmt(d[4])));
                    ui.label(theme::mono(fmt(d[5])));
                    ui.label(theme::mono(fmt(*umag)));
                    ui.end_row();
                }
            });
    });
}

/// Member end-forces table: Member | End | Fx | Fy | Fz | Mx | My | Mz
fn show_members_table(
    model: &viewport_poc::edit_model::EditModel,
    result: &structural_analysis::FrameAnalysisResult3D,
    ui: &mut egui::Ui,
    search: &str,
    show_local: bool,
    sort_col: &mut usize,
    sort_asc: &mut bool,
) {
    // Row: (member_id, end_index, Fx, Fy, Fz, Mx, My, Mz)
    let mut rows: Vec<(u32, u8, [f64; 6])> = Vec::new();
    for (i, member) in model.members().iter().enumerate() {
        let label = format!("M{}", member.id.0);
        if !matches_search(search, &label) {
            continue;
        }
        let f = if show_local {
            result.member_end_forces(i).map(|f| *f).unwrap_or([0.0; 12])
        } else {
            result.member_end_forces_global(i).unwrap_or([0.0; 12])
        };
        rows.push((member.id.0, 0, [f[0], f[1], f[2], f[3], f[4], f[5]]));
        rows.push((member.id.0, 1, [f[6], f[7], f[8], f[9], f[10], f[11]]));
    }

    if rows.is_empty() {
        ui.label("No members match filter");
        return;
    }

    sort_members(&mut rows, *sort_col, *sort_asc);

    ui.label(format!("{} member(s)", rows.len() / 2));
    egui::ScrollArea::horizontal().show(ui, |ui| {
        egui::Grid::new("members_table")
            .striped(true)
            .num_columns(8)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                sortable_header(ui, 0, "Member", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 1, "End", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 2, "Fx", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 3, "Fy", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 4, "Fz", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 5, "Mx", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 6, "My", *sort_col, *sort_asc, sort_col, sort_asc);
                sortable_header(ui, 7, "Mz", *sort_col, *sort_asc, sort_col, sort_asc);
                ui.end_row();
                for (id, end, f) in &rows {
                    ui.label(theme::mono(format!("M{}", id)));
                    ui.label(theme::mono(if *end == 0 { "i" } else { "j" }));
                    ui.label(theme::mono(fmt(f[0])));
                    ui.label(theme::mono(fmt(f[1])));
                    ui.label(theme::mono(fmt(f[2])));
                    ui.label(theme::mono(fmt(f[3])));
                    ui.label(theme::mono(fmt(f[4])));
                    ui.label(theme::mono(fmt(f[5])));
                    ui.end_row();
                }
            });
    });
}

/// Support reactions table: Node | Rx | Ry | Rz | Mx | My | Mz
fn show_reactions_table(
    model: &viewport_poc::edit_model::EditModel,
    result: &structural_analysis::FrameAnalysisResult3D,
    ui: &mut egui::Ui,
    search: &str,
    units: UnitSystem,
    sort_col: &mut usize,
    sort_asc: &mut bool,
) {
    // Row: (node_id, Rx, Ry, Rz, Mx, My, Mz)
    let mut rows: Vec<(u32, [f64; 6])> = Vec::new();
    for &(node_id, _) in model.supports() {
        let Some(i) = model.nodes().iter().position(|n| n.id == node_id) else {
            continue;
        };
        let label = format!("N{}", node_id.0);
        if !matches_search(search, &label) {
            continue;
        }
        let r = [
            units.force(result.reaction(i, Dof3D::Ux).unwrap_or(0.0)),
            units.force(result.reaction(i, Dof3D::Uy).unwrap_or(0.0)),
            units.force(result.reaction(i, Dof3D::Uz).unwrap_or(0.0)),
            units.moment(result.reaction(i, Dof3D::Rx).unwrap_or(0.0)),
            units.moment(result.reaction(i, Dof3D::Ry).unwrap_or(0.0)),
            units.moment(result.reaction(i, Dof3D::Rz).unwrap_or(0.0)),
        ];
        rows.push((node_id.0, r));
    }

    if rows.is_empty() {
        ui.label("No supported nodes match filter");
        return;
    }

    sort_reactions(&mut rows, *sort_col, *sort_asc);

    ui.label(format!("{} support node(s)", rows.len()));
    egui::Grid::new("reactions_table")
        .striped(true)
        .num_columns(7)
        .spacing([10.0, 3.0])
        .show(ui, |ui| {
            sortable_header(ui, 0, "Node", *sort_col, *sort_asc, sort_col, sort_asc);
            sortable_header(ui, 1, &format!("Rx ({})", units.force_label()), *sort_col, *sort_asc, sort_col, sort_asc);
            sortable_header(ui, 2, &format!("Ry ({})", units.force_label()), *sort_col, *sort_asc, sort_col, sort_asc);
            sortable_header(ui, 3, &format!("Rz ({})", units.force_label()), *sort_col, *sort_asc, sort_col, sort_asc);
            sortable_header(ui, 4, &format!("Mx ({})", units.moment_label()), *sort_col, *sort_asc, sort_col, sort_asc);
            sortable_header(ui, 5, &format!("My ({})", units.moment_label()), *sort_col, *sort_asc, sort_col, sort_asc);
            sortable_header(ui, 6, &format!("Mz ({})", units.moment_label()), *sort_col, *sort_asc, sort_col, sort_asc);
            ui.end_row();
            for (id, r) in &rows {
                ui.label(theme::mono(format!("N{}", id)));
                ui.label(theme::mono(fmt(r[0])));
                ui.label(theme::mono(fmt(r[1])));
                ui.label(theme::mono(fmt(r[2])));
                ui.label(theme::mono(fmt(r[3])));
                ui.label(theme::mono(fmt(r[4])));
                ui.label(theme::mono(fmt(r[5])));
                ui.end_row();
            }
        });
}

/// Modal summary table: Mode | Frequency (Hz) | Period (s).
///
/// Frequencies are parsed from the case names produced by
/// `run_modal_analysis` (format: `"Mode {k} (f = {freq:.4} Hz)"`).
fn show_modal_table(cases: &[(LoadCaseId, String)], ui: &mut egui::Ui) {
    // Parse (mode_number, frequency) from case names.
    let mut modes: Vec<(usize, f64)> = Vec::new();
    for (_, name) in cases {
        if let Some(freq) = parse_modal_frequency(name) {
            let mode_num = parse_modal_number(name).unwrap_or(modes.len() + 1);
            modes.push((mode_num, freq));
        }
    }

    if modes.is_empty() {
        ui.label("No modal results available");
        return;
    }

    ui.label(format!("{} mode(s)", modes.len()));
    egui::Grid::new("modal_table")
        .striped(true)
        .num_columns(3)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Mode");
            ui.strong("Frequency (Hz)");
            ui.strong("Period (s)");
            ui.end_row();
            for (mode, freq) in &modes {
                ui.label(theme::mono(format!("Mode {mode}")));
                ui.label(theme::mono(format!("{freq:.4}")));
                let period = if *freq > 0.0 { 1.0 / *freq } else { f64::INFINITY };
                ui.label(theme::mono(format!("{period:.4}")));
                ui.end_row();
            }
        });
}

/// Response-spectrum modal participation table: per-mode frequency, period,
/// participation factor, effective mass, cumulative mass participation, and
/// sampled spectral acceleration.
fn show_spectrum_table(app: &ViewportApp, ui: &mut egui::Ui) {
    let Some(rs) = app.project.response_spectrum_result() else {
        ui.label("No response-spectrum results available");
        return;
    };

    let nm = rs.len();
    ui.label(format!(
        "{nm} mode(s) \u{b7} mass participation {:.1}%",
        rs.mass_participation_ratio * 100.0
    ));

    let cumulative: Vec<f64> = {
        let mut acc = 0.0;
        rs.effective_masses
            .iter()
            .map(|&m| {
                acc += m;
                acc
            })
            .collect()
    };

    egui::Grid::new("spectrum_modal_table")
        .striped(true)
        .num_columns(7)
        .spacing([10.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Mode");
            ui.strong("Freq (Hz)");
            ui.strong("Period (s)");
            ui.strong("\u{0393}");
            ui.strong("M_eff");
            ui.strong("\u{03a3} M %");
            ui.strong("Sa (m/s\u{00b2})");
            ui.end_row();
            for i in 0..nm {
                let f = rs.frequencies[i];
                let t = rs.periods[i];
                let gamma = rs.participation_factors[i];
                let m_eff = rs.effective_masses[i];
                let sa = rs.spectral_accelerations[i];
                let cum_pct = if rs.total_mass > 0.0 {
                    cumulative[i] / rs.total_mass * 100.0
                } else {
                    0.0
                };
                ui.label(theme::mono(format!("{}", i + 1)));
                ui.label(theme::mono(format!("{f:.4}")));
                ui.label(theme::mono(format!("{t:.4}")));
                ui.label(theme::mono(format!("{gamma:.4}")));
                ui.label(theme::mono(format!("{m_eff:.4}")));
                ui.label(theme::mono(format!("{cum_pct:.1}")));
                ui.label(theme::mono(format!("{sa:.4}")));
                ui.end_row();
            }
        });
}

/// Buckling analysis table: per-mode critical load factors and reference
/// axial forces in the members.
fn show_buckling_table(app: &ViewportApp, ui: &mut egui::Ui) {
    let Some(bk) = app.project.buckling_result() else {
        ui.label("No buckling results available");
        return;
    };

    let nm = bk.len();
    ui.label(format!("{nm} buckling mode(s)"));

    egui::Grid::new("buckling_factor_table")
        .striped(true)
        .num_columns(2)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Mode");
            ui.strong("\u{03bb}_cr");
            ui.end_row();
            for i in 0..nm {
                let factor = bk.load_factor(i).unwrap_or(0.0);
                ui.label(theme::mono(format!("{}", i + 1)));
                ui.label(theme::mono(format!("{factor:.4}")));
                ui.end_row();
            }
        });

    ui.add_space(6.0);
    ui.label(egui::RichText::new("Reference axial forces").strong());
    let units = app.units;
    egui::Grid::new("buckling_axial_table")
        .striped(true)
        .num_columns(2)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Member");
            ui.strong(format!("N_ref ({})", units.force_label()));
            ui.end_row();
            for (mi, &n) in bk.axial_forces.iter().enumerate() {
                ui.label(theme::mono(format!("M{}", mi + 1)));
                ui.label(theme::mono(fmt(units.force(n))));
                ui.end_row();
            }
        });
}

/// Extract the mode number from a case name like `"Mode 3 (f = 2.34 Hz)"`.
fn parse_modal_number(name: &str) -> Option<usize> {
    let after = name.strip_prefix("Mode ")?;
    let end = after.find(' ')?;
    after[..end].parse().ok()
}

/// Extract the frequency from a case name like `"Mode 3 (f = 2.3400 Hz)"`.
fn parse_modal_frequency(name: &str) -> Option<f64> {
    let start = name.find("f = ")?;
    let rest = &name[start + 4..];
    let end = rest.find(" Hz")?;
    rest[..end].parse().ok()
}

/// Time-history peak summary table: Node | Peak |u| | Peak ux | Peak uy | Peak uz | t_peak.
fn show_th_table(
    app: &ViewportApp,
    model: &viewport_poc::edit_model::EditModel,
    ui: &mut egui::Ui,
    search: &str,
    units: UnitSystem,
) {
    let Some(th) = app.time_history_result() else {
        ui.label("No time-history results available");
        return;
    };
    if th.n_steps == 0 || th.nodal_displacements.is_empty() {
        ui.label("Time-history result is empty");
        return;
    }

    // Compute per-node peak displacements.
    let mut rows: Vec<(u32, f64, f64, f64, f64, f64)> = Vec::new();
    for (i, node) in model.nodes().iter().enumerate() {
        let label = format!("N{}", node.id.0);
        if !matches_search(search, &label) {
            continue;
        }
        let mut peak_mag = 0.0_f64;
        let mut peak_ux = 0.0_f64;
        let mut peak_uy = 0.0_f64;
        let mut peak_uz = 0.0_f64;
        let mut t_peak = 0.0_f64;
        for step in 0..th.n_steps {
            let Some(disp) = th.nodal_displacements.get(step).and_then(|s| s.get(i)) else {
                continue;
            };
            let ux = units.len(disp[0]);
            let uy = units.len(disp[1]);
            let uz = units.len(disp[2]);
            let mag = (ux * ux + uy * uy + uz * uz).sqrt();
            if mag > peak_mag {
                peak_mag = mag;
                peak_ux = ux;
                peak_uy = uy;
                peak_uz = uz;
                t_peak = th.times.get(step).copied().unwrap_or(0.0);
            }
        }
        rows.push((node.id.0, peak_mag, peak_ux, peak_uy, peak_uz, t_peak));
    }

    if rows.is_empty() {
        ui.label("No nodes match filter");
        return;
    }

    ui.label(format!(
        "{} node(s) \u{b7} {} step(s) \u{b7} duration {:.3} s",
        rows.len(),
        th.n_steps,
        th.total_time
    ));
    egui::Grid::new("th_peak_table")
        .striped(true)
        .num_columns(6)
        .spacing([10.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Node");
            ui.strong(format!("Peak |u| ({})", units.length_label()));
            ui.strong(format!("ux ({})", units.length_label()));
            ui.strong(format!("uy ({})", units.length_label()));
            ui.strong(format!("uz ({})", units.length_label()));
            ui.strong("t_peak (s)");
            ui.end_row();
            for (id, mag, ux, uy, uz, t) in &rows {
                ui.label(theme::mono(format!("N{}", id)));
                ui.label(theme::mono(fmt(*mag)));
                ui.label(theme::mono(fmt(*ux)));
                ui.label(theme::mono(fmt(*uy)));
                ui.label(theme::mono(fmt(*uz)));
                ui.label(theme::mono(format!("{t:.4}")));
                ui.end_row();
            }
        });
}

/// Harmonic-response peak summary table: Node | Peak |u| | Peak ux | Peak uy |
/// Peak uz | f_peak (Hz).
///
/// For each node the maximum displacement amplitude across all frequency steps
/// is reported, along with the translational components at that step and the
/// frequency at which the peak occurs.
fn show_harmonic_table(
    app: &ViewportApp,
    model: &viewport_poc::edit_model::EditModel,
    ui: &mut egui::Ui,
    search: &str,
    units: UnitSystem,
) {
    let Some(hr) = app.harmonic_result() else {
        ui.label("No harmonic-response results available");
        return;
    };
    if hr.frequencies.is_empty() || hr.displacement_amplitudes.is_empty() {
        ui.label("Harmonic-response result is empty");
        return;
    }

    let n_steps = hr.frequencies.len();
    let mut rows: Vec<(u32, f64, f64, f64, f64, f64)> = Vec::new();
    for (i, node) in model.nodes().iter().enumerate() {
        let label = format!("N{}", node.id.0);
        if !matches_search(search, &label) {
            continue;
        }
        let mut peak_mag = 0.0_f64;
        let mut peak_ux = 0.0_f64;
        let mut peak_uy = 0.0_f64;
        let mut peak_uz = 0.0_f64;
        let mut f_peak = 0.0_f64;
        for step in 0..n_steps {
            let ux = units.len(hr.amplitude(step, i, 0).unwrap_or(0.0));
            let uy = units.len(hr.amplitude(step, i, 1).unwrap_or(0.0));
            let uz = units.len(hr.amplitude(step, i, 2).unwrap_or(0.0));
            let mag = (ux * ux + uy * uy + uz * uz).sqrt();
            if mag > peak_mag {
                peak_mag = mag;
                peak_ux = ux;
                peak_uy = uy;
                peak_uz = uz;
                f_peak = hr.frequencies.get(step).copied().unwrap_or(0.0);
            }
        }
        rows.push((node.id.0, peak_mag, peak_ux, peak_uy, peak_uz, f_peak));
    }

    if rows.is_empty() {
        ui.label("No nodes match filter");
        return;
    }

    let f_lo = hr.frequencies.first().copied().unwrap_or(0.0);
    let f_hi = hr.frequencies.last().copied().unwrap_or(0.0);
    ui.label(format!(
        "{} node(s) \u{b7} {} frequency step(s) \u{b7} {f_lo:.2}\u{2013}{f_hi:.2} Hz",
        rows.len(),
        n_steps,
    ));
    egui::Grid::new("harmonic_peak_table")
        .striped(true)
        .num_columns(6)
        .spacing([10.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Node");
            ui.strong(format!("Peak |u| ({})", units.length_label()));
            ui.strong(format!("ux ({})", units.length_label()));
            ui.strong(format!("uy ({})", units.length_label()));
            ui.strong(format!("uz ({})", units.length_label()));
            ui.strong("f_peak (Hz)");
            ui.end_row();
            for (id, mag, ux, uy, uz, f) in &rows {
                ui.label(theme::mono(format!("N{}", id)));
                ui.label(theme::mono(fmt(*mag)));
                ui.label(theme::mono(fmt(*ux)));
                ui.label(theme::mono(fmt(*uy)));
                ui.label(theme::mono(fmt(*uz)));
                ui.label(theme::mono(format!("{f:.4}")));
                ui.end_row();
            }
        });
}

/// Nonlinear static (iterative P-Delta) convergence summary table:
/// Case | Iterations | Converged | Final residual.
fn show_nonlinear_table(app: &ViewportApp, ui: &mut egui::Ui) {
    let summaries = app.nonlinear_summary();
    if summaries.is_empty() {
        ui.label("No nonlinear static results available");
        return;
    }

    ui.label(format!("{} case(s)", summaries.len()));
    egui::Grid::new("nonlinear_convergence_table")
        .striped(true)
        .num_columns(4)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Case");
            ui.strong("Iterations");
            ui.strong("Converged");
            ui.strong("Final residual");
            ui.end_row();
            for s in summaries {
                ui.label(theme::mono(s.case_name.clone()));
                ui.label(theme::mono(format!("{}", s.iterations)));
                ui.label(if s.converged { "yes" } else { "NO" });
                let residual = s.convergence_history.last().copied().unwrap_or(0.0);
                ui.label(theme::mono(format!("{residual:.2e}")));
                ui.end_row();
            }
        });
}

/// Sort nodes table rows by column.
fn sort_nodes(rows: &mut Vec<(u32, [f64; 6], f64)>, col: usize, asc: bool) {
    rows.sort_by(|a, b| {
        let key_a = match col {
            0 => a.0 as f64,
            1 => a.1[0],
            2 => a.1[1],
            3 => a.1[2],
            4 => a.1[3],
            5 => a.1[4],
            6 => a.1[5],
            _ => a.2,
        };
        let key_b = match col {
            0 => b.0 as f64,
            1 => b.1[0],
            2 => b.1[1],
            3 => b.1[2],
            4 => b.1[3],
            5 => b.1[4],
            6 => b.1[5],
            _ => b.2,
        };
        key_a.partial_cmp(&key_b).unwrap_or(std::cmp::Ordering::Equal)
    });
    if !asc {
        rows.reverse();
    }
}

/// Sort member table rows by column.
fn sort_members(rows: &mut Vec<(u32, u8, [f64; 6])>, col: usize, asc: bool) {
    rows.sort_by(|a, b| {
        let key_a = match col {
            0 => a.0 as f64,
            1 => a.1 as f64,
            2 => a.2[0],
            3 => a.2[1],
            4 => a.2[2],
            5 => a.2[3],
            6 => a.2[4],
            _ => a.2[5],
        };
        let key_b = match col {
            0 => b.0 as f64,
            1 => b.1 as f64,
            2 => b.2[0],
            3 => b.2[1],
            4 => b.2[2],
            5 => b.2[3],
            6 => b.2[4],
            _ => b.2[5],
        };
        key_a.partial_cmp(&key_b).unwrap_or(std::cmp::Ordering::Equal)
    });
    if !asc {
        rows.reverse();
    }
}

/// Sort reactions table rows by column.
fn sort_reactions(rows: &mut Vec<(u32, [f64; 6])>, col: usize, asc: bool) {
    rows.sort_by(|a, b| {
        let key_a = if col == 0 { a.0 as f64 } else { a.1[col - 1] };
        let key_b = if col == 0 { b.0 as f64 } else { b.1[col - 1] };
        key_a.partial_cmp(&key_b).unwrap_or(std::cmp::Ordering::Equal)
    });
    if !asc {
        rows.reverse();
    }
}

#[cfg(test)]
mod tests {
    use super::super::module::WorkModule;
    use super::*;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;
    use viewport_poc::selection::SelectionState;

    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    /// An app with one 4 m beam; returns `(app, node)`.
    fn beam_app() -> (ViewportApp, viewport_poc::edit_model::NodeId) {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        (app, a)
    }

    fn run_frame(app: &mut ViewportApp, ctx: &egui::Context) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1200.0, 800.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            show_center_workspace(app, ctx);
        });
    }

    /// The centre always shows the 3-D viewport — no module ever mirrored the
    /// inspector's panel there (the Analysis job panel used to be duplicated
    /// in the centre and the right panel).
    #[test]
    fn centre_is_always_the_viewport() {
        let (mut app, a) = beam_app();
        app.select_only(SelectionState::Node(a));
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        for module in WorkModule::ALL {
            app.module = module;
            let ctx = egui::Context::default();
            run_frame(&mut app, &ctx);
            // The viewport (not a mirrored inspector panel) owns the centre,
            // so the camera / selection / model survive every switch.
            assert_eq!(app.selected.primary(), SelectionState::Node(a));
            assert_eq!(
                app.project.model.as_ref().unwrap().fingerprint(),
                fingerprint
            );
        }
    }
    /// Switching the active module is pure view state: camera, display
    /// options, selection, model revision and analysis status must all be
    /// preserved (方案 B requirement).
    #[test]
    fn switching_module_preserves_state() {
        let (mut app, a) = beam_app();
        app.select_only(SelectionState::Node(a));
        app.apply_support_quick(a, viewport_poc::edit_model::SupportSpec::fixed())
            .unwrap();
        app.run_solve();

        let status = app.project.analysis_status();
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        let revision = app.project.model.as_ref().unwrap().revision();
        let camera = (
            app.camera.target,
            app.camera.azimuth,
            app.camera.elevation,
            app.camera.distance,
            app.camera.fov,
        );
        let display = (
            app.display.mode,
            app.display.show_grid,
            app.display.show_global_axes,
            app.display.show_node_labels,
            app.display.show_diagrams,
        );

        for module in WorkModule::ALL {
            app.module = module;
            assert_eq!(app.module, module);
            assert_eq!(app.selected.primary(), SelectionState::Node(a));
            assert_eq!(
                (
                    app.camera.target,
                    app.camera.azimuth,
                    app.camera.elevation,
                    app.camera.distance,
                    app.camera.fov,
                ),
                camera,
                "switching to {module:?} must not touch the camera"
            );
            assert_eq!(
                (
                    app.display.mode,
                    app.display.show_grid,
                    app.display.show_global_axes,
                    app.display.show_node_labels,
                    app.display.show_diagrams,
                ),
                display,
                "switching to {module:?} must not touch the display options"
            );
            assert_eq!(
                app.project.model.as_ref().unwrap().fingerprint(),
                fingerprint,
                "switching to {module:?} must not touch the model"
            );
            assert_eq!(app.project.model.as_ref().unwrap().revision(), revision);
            assert_eq!(app.project.analysis_status(), status);
        }
    }

    /// Drawing every module headlessly must not panic and must leave the
    /// selection, model and analysis untouched.
    #[test]
    fn all_modules_draw_headlessly_without_mutation() {
        let ctx = egui::Context::default();
        let (mut app, a) = beam_app();
        app.select_only(SelectionState::Node(a));
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        for module in WorkModule::ALL {
            app.module = module;
            run_frame(&mut app, &ctx);
        }
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint
        );
    }
    /// End-to-end through the centre workspace: a two-case model solves each
    /// case, the result selector switches which one the Results tables draw,
    /// and a combination is drawable too (superposed, never re-solved).
    #[test]
    fn results_content_follows_the_selected_case_and_combination() {
        use viewport_poc::edit_model::{ComboTerm, LoadCaseId, NodalLoadSpec, SupportSpec};

        let (mut app, a) = beam_app();
        let b = app.project.model.as_ref().unwrap().nodes()[1].id;
        app.apply_support_quick(a, SupportSpec::fixed()).unwrap();
        {
            let m = app.project.model.as_mut().unwrap();
            m.set_nodal_load(b, NodalLoadSpec::new(0.0, -1e3, 0.0, 0.0, 0.0, 0.0))
                .unwrap();
            let ll = m.add_load_case("LL").unwrap();
            m.set_active_case(ll).unwrap();
            m.set_nodal_load(b, NodalLoadSpec::new(2e3, 0.0, 0.0, 0.0, 0.0, 0.0))
                .unwrap();
            m.set_active_case(LoadCaseId(0)).unwrap();
            let combo = m.add_load_combination("1.0DL+1.0LL").unwrap();
            m.set_combination_terms(
                combo,
                vec![
                    ComboTerm {
                        case: LoadCaseId(0),
                        factor: 1.0,
                    },
                    ComboTerm {
                        case: ll,
                        factor: 1.0,
                    },
                ],
            )
            .unwrap();
        }
        app.run_solve();

        let dl = app.analysis_result().unwrap().displacements.clone();
        app.project.set_active_case(LoadCaseId(1));
        let ll = app.analysis_result().unwrap().displacements.clone();
        assert_ne!(dl, ll, "each load case must report its own response");

        // Drawing the centre Results view (selector + tables) for both a
        // single case and a combination must not panic or mutate the model.
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        let ctx = egui::Context::default();
        app.select_module(WorkModule::Results);
        run_frame(&mut app, &ctx);
        app.project.set_active_combination(LoadCaseId(0));
        let combo_disps = app.analysis_result().unwrap().displacements.clone();
        for (c, (d, l)) in combo_disps.iter().zip(dl.iter().zip(ll.iter())) {
            assert!((c - (d + l)).abs() < 1e-9 * (1.0 + c.abs()));
        }
        run_frame(&mut app, &ctx);
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint,
            "viewing results must not touch the model"
        );
    }

    /// `matches_search` filters by substring on the item label.
    #[test]
    fn matches_search_filters_by_substring() {
        assert!(matches_search("", "N5"));
        assert!(matches_search("N", "N5"));
        assert!(matches_search("N5", "N5"));
        assert!(matches_search("5", "N5"));
        assert!(!matches_search("N6", "N5"));
        assert!(!matches_search("M", "N5"));
        assert!(matches_search("M", "M3"));
        assert!(matches_search("3", "M3"));
    }

    /// The enhanced results_view (search filter, sub-tabs, sortable columns)
    /// must not panic for a solved model with multiple nodes and members.
    #[test]
    fn enhanced_results_view_renders_without_panic() {
        use viewport_poc::edit_model::{NodalLoadSpec, SupportSpec};

        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(8.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.add_member(b, c).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, -1e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        app.project.load_model("test".to_string(), m);
        app.apply_support_quick(a, SupportSpec::fixed()).unwrap();
        app.apply_support_quick(c, SupportSpec::fixed()).unwrap();
        app.run_solve();
        assert!(app.analysis_result().is_some());

        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1200.0, 800.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                results_view(&mut app, ui);
            });
        });
    }

    /// Sorting nodes by displacement magnitude produces a deterministic order.
    #[test]
    fn sort_nodes_by_magnitude() {
        let mut rows = vec![
            (1u32, [0.0; 6], 0.0),
            (2u32, [0.0; 6], 5.0),
            (3u32, [0.0; 6], 2.0),
        ];
        sort_nodes(&mut rows, 7, true);
        assert_eq!(rows[0].0, 1);
        assert_eq!(rows[1].0, 3);
        assert_eq!(rows[2].0, 2);
        sort_nodes(&mut rows, 7, false);
        assert_eq!(rows[0].0, 2);
        assert_eq!(rows[1].0, 3);
        assert_eq!(rows[2].0, 1);
    }

    /// Sorting members by ID keeps i-end before j-end within each member
    /// (stable sort preserves insertion order for equal keys).
    #[test]
    fn sort_members_by_id_preserves_end_order() {
        // Insertion order matches the real code: i-end then j-end per member.
        let mut rows = vec![
            (2u32, 0u8, [0.0; 6]),
            (2u32, 1u8, [0.0; 6]),
            (1u32, 0u8, [0.0; 6]),
            (1u32, 1u8, [0.0; 6]),
        ];
        sort_members(&mut rows, 0, true);
        assert_eq!(rows[0], (1, 0, [0.0; 6]));
        assert_eq!(rows[1], (1, 1, [0.0; 6]));
        assert_eq!(rows[2], (2, 0, [0.0; 6]));
        assert_eq!(rows[3], (2, 1, [0.0; 6]));
    }

    /// `parse_modal_frequency` extracts the frequency from modal case names.
    #[test]
    fn parse_modal_frequency_from_case_name() {
        assert_eq!(
            parse_modal_frequency("Mode 1 (f = 2.3456 Hz)"),
            Some(2.3456)
        );
        assert_eq!(
            parse_modal_frequency("Mode 10 (f = 0.5000 Hz)"),
            Some(0.5)
        );
        assert_eq!(parse_modal_frequency("Dead Load"), None);
        assert_eq!(parse_modal_frequency("Mode 1 (no freq)"), None);
    }

    /// `parse_modal_number` extracts the mode index from case names.
    #[test]
    fn parse_modal_number_from_case_name() {
        assert_eq!(parse_modal_number("Mode 1 (f = 2.3456 Hz)"), Some(1));
        assert_eq!(parse_modal_number("Mode 10 (f = 0.5 Hz)"), Some(10));
        assert_eq!(parse_modal_number("Dead Load"), None);
    }

    /// The modal summary table renders without panic for modal case labels.
    #[test]
    fn modal_table_renders_without_panic() {
        let cases = vec![
            (LoadCaseId(0), "Mode 1 (f = 2.3456 Hz)".to_string()),
            (LoadCaseId(1), "Mode 2 (f = 5.6789 Hz)".to_string()),
            (LoadCaseId(2), "Mode 3 (f = 9.0123 Hz)".to_string()),
        ];
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(800.0, 200.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                show_modal_table(&cases, ui);
            });
        });
    }
}
