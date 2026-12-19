//! Centre-scoped Output dock (Problems / Solver Log / History) plus the thin
//! status line.
//!
//! Phase 159-B introduced the three purpose-built dock tabs; Phase 159-B2/C
//! **scoped the dock to the centre workspace**: [`show_output_dock`] lays the
//! panel out *inside* the caller's `Ui` with
//! [`egui::Panel::bottom`]`::show_inside`, so its left/right edges
//! align exactly with the centre workspace (between the left Project panel and
//! the right auxiliary panel) instead of spanning the whole window.  The
//! compositional entry point is `ui::workspace::show_center_workspace`.
//!
//! * **Problems** — the warning / error diagnostics from the message stream;
//! * **Solver Log** — the informational messages (analysis / solve output);
//! * **History** — the edit history, newest first, with a short label per
//!   committed edit.
//!
//! (The former temporary **Results** tab was retired in 159-C: the tabular
//! results now live in the centre workspace, shown when the **Results** work
//! module is active — see `ui::workspace`.)
//!
//! [`show_status_line`] is the separate, always-visible one-line status strip.
//! It is a **root-level** bottom panel, added before the side panels, so it
//! spans the full window width and sits *outside* the main workspace; it also
//! carries a problem count and the output-dock collapse toggle so diagnostics
//! remain visible while the dock is collapsed.

use egui;

use viewport_poc::app_state::{AnalysisStatus, AppMessage, MessageLevel};
use viewport_poc::selection::{SelectionSet, SelectionState};

use super::icons::{self, IconFn};
use super::layout;
use super::module::WorkModule;
use super::theme::{self, TextPalette};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tabs available in the bottom output dock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BottomTab {
    /// Warning / error diagnostics.
    #[default]
    Problems,
    /// Informational messages (analysis / solve output).
    SolverLog,
    /// Edit history, newest first.
    History,
    /// MIDAS Civil NX Table window (model tables).
    Table,
}

impl BottomTab {
    const ALL: [BottomTab; 4] = [
        BottomTab::Problems,
        BottomTab::SolverLog,
        BottomTab::History,
        BottomTab::Table,
    ];

    const fn label(self) -> &'static str {
        match self {
            BottomTab::Problems => "Problems",
            BottomTab::SolverLog => "Solver Log",
            BottomTab::History => "History",
            BottomTab::Table => "Table",
        }
    }

    /// Leading glyph for the tab button.
    fn icon(self) -> IconFn {
        match self {
            BottomTab::Problems => icons::problems,
            BottomTab::SolverLog => icons::sliders,
            BottomTab::History => icons::history,
            BottomTab::Table => icons::table,
        }
    }
}

/// Is this message a problem (warning or error)?
fn is_problem(msg: &AppMessage) -> bool {
    matches!(msg.level, MessageLevel::Warning | MessageLevel::Error)
}

/// Count of warning / error messages.
fn problem_count(app: &ViewportApp) -> usize {
    app.messages.iter().filter(|m| is_problem(m)).count()
}

/// Count of error messages.
fn error_count(app: &ViewportApp) -> usize {
    app.messages
        .iter()
        .filter(|m| m.level == MessageLevel::Error)
        .count()
}

/// Count of warning messages.
fn warning_count(app: &ViewportApp) -> usize {
    app.messages
        .iter()
        .filter(|m| m.level == MessageLevel::Warning)
        .count()
}

/// Draw the always-visible status strip.
///
/// A **root-level** bottom panel added before the side panels, so it spans the
/// full window width and lies outside the main workspace.  It carries the
/// output-dock collapse toggle plus the model / analysis / module / selection
/// summary.
pub fn show_status_line(app: &mut ViewportApp, root: &mut egui::Ui) {
    egui::Panel::bottom("status_line").show(root, |ui| {
        ui.horizontal(|ui| {
            collapse_toggle(app, ui);
            ui.separator();
            if app.job_running() {
                super::jobs::status_widget(app, ui);
                ui.separator();
            }
            status_line(app, ui);
        });
    });
}

/// Draw the resizable Output dock **inside the centre workspace**.
///
/// The panel is laid out with [`egui::Panel::bottom`]`::show_inside`
/// on the caller's `Ui` (the centre workspace), so its width equals the centre
/// workspace width — it never spans the full application width, and expanding /
/// collapsing it only ever changes the centre region's height.  When collapsed
/// the panel is not created at all; egui keeps its last stored height, so
/// reopening restores it (Phase 159-B2 requirement 7).
#[allow(clippy::redundant_closure_call)] // closure body keeps the pre-dock diff small
pub(crate) fn show_output_dock(app: &mut ViewportApp, ui: &mut egui::Ui) {
    if app.bottom_dock_collapsed {
        return;
    }
    let ctx = ui.ctx().clone();
    // GUI optimisation round: drawn inside an egui_dock tab (`ui::dock`).
    (|ui: &mut egui::Ui| {
        ui.horizontal(|ui| {
            ui.set_min_height(theme::ROW_HEIGHT);
            // The Table is its own dock tab now (`ui::dock::Pane::Table`).
            for tab in BottomTab::ALL
                .into_iter()
                .filter(|t| *t != BottomTab::Table)
            {
                let label = match tab {
                    BottomTab::Problems => trf!("Problems ({})", "问题（{}）", problem_count(app)),
                    BottomTab::History => {
                        trf!("History ({})", "历史（{}）", app.history.undo_depth())
                    }
                    _ => viewport_poc::i18n::tr(tab.label()).to_string(),
                };
                let selected = app.bottom_tab == tab
                    || (tab == BottomTab::Problems && app.bottom_tab == BottomTab::Table);
                let response = icons::icon_text_button(ui, tab.icon(), &label, selected, true);
                if response.clicked() {
                    app.bottom_tab = tab;
                }
                if response.hovered() {
                    response.on_hover_text(trs(tab_hint(tab)));
                }
            }
            // Per-tab clear action (Problems / Solver Log only).
            match app.bottom_tab {
                BottomTab::Problems if problem_count(app) > 0 => {
                    ui.separator();
                    if ui
                        .button(tr("Clear"))
                        .on_hover_text(tr("Clear warning / error messages"))
                        .clicked()
                    {
                        app.messages.retain(|m| !is_problem(m));
                    }
                }
                BottomTab::SolverLog => {
                    ui.separator();
                    if ui
                        .button(tr("Clear"))
                        .on_hover_text(tr("Clear informational messages"))
                        .clicked()
                    {
                        app.messages.retain(|m| is_problem(m));
                    }
                }
                _ => {}
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button(tr("\u{25bc} Hide"))
                    .on_hover_text(tr("Hide the Output dock (Ctrl+M)"))
                    .clicked()
                {
                    app.bottom_dock_collapsed = true;
                }
            });
        });
        ui.separator();

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| match app.bottom_tab {
                BottomTab::Problems | BottomTab::Table => problems_view(app, ui),
                BottomTab::SolverLog => solver_log_view(app, ui),
                BottomTab::History => history_view(app, ui),
            });

        // Publish the live dock height for layout-preset persistence
        // (Phase P7-3 C2).  `ui.max_rect()` is the dock's *inner* rect;
        // add the frame's inner margin back to recover the outer height.
        let margin = egui::Frame::side_top_panel(ui.style()).inner_margin;
        layout::publish_dock_height(
            &ctx,
            ui.max_rect().height() + (margin.top + margin.bottom) as f32,
        );
    })(ui);
}

/// Tooltip for a dock tab button.
fn tab_hint(tab: BottomTab) -> &'static str {
    match tab {
        BottomTab::Problems => "Warnings and errors",
        BottomTab::SolverLog => "Informational messages (analysis / solve output)",
        BottomTab::History => "Edit history (newest first)",
        BottomTab::Table => "Civil NX Table window: model tables (Tree Menu \u{203a} Tables)",
    }
}

/// Small chevron in the status line that shows/hides the dock above it.
///
/// When the dock is collapsed it carries the problem count, so diagnostics
/// stay visible without expanding the panel.
fn collapse_toggle(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let problems = problem_count(app);
    let (label, hint) = if app.bottom_dock_collapsed {
        let label = if problems > 0 {
            trf!("\u{25b2} Output \u{26a0}{problems}", "▲ 输出 ⚠{problems}")
        } else {
            "\u{25b2} Output".to_string()
        };
        (label, "Show the Output dock (Ctrl+M)")
    } else {
        (
            "\u{25bc} Output".to_string(),
            "Hide the Output dock (Ctrl+M)",
        )
    };
    if ui
        .selectable_label(false, trs(label))
        .on_hover_text(trs(hint))
        .clicked()
    {
        app.bottom_dock_collapsed = !app.bottom_dock_collapsed;
    }
}

/// Problems tab: warnings and errors, colour-coded.
fn problems_view(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    if problem_count(app) == 0 {
        ui.label(egui::RichText::new(tr("(no problems)")).color(text.help));
        return;
    }
    for msg in app.messages.iter().filter(|m| is_problem(m)) {
        let (color, prefix) = match msg.level {
            MessageLevel::Error => (text.error, "\u{2717} "),
            _ => (text.stale, "\u{26a0} "),
        };
        ui.label(egui::RichText::new(format!("{prefix}{}", msg.text)).color(color));
    }
}

/// Solver Log tab: informational messages.
fn solver_log_view(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let mut any = false;
    for msg in app.messages.iter().filter(|m| !is_problem(m)) {
        any = true;
        ui.label(egui::RichText::new(trs(&msg.text)).color(text.label));
    }
    if !any {
        ui.label(egui::RichText::new(tr("(no messages)")).color(text.help));
    }
}

/// History tab: committed edits, newest first, with redoable edits below.
fn history_view(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let undo = app.history.undo_labels();
    let redo = app.history.redo_labels();

    if undo.is_empty() && redo.is_empty() {
        ui.label(
            egui::RichText::new(tr("(no edits yet \u{2014} model changes appear here)"))
                .color(text.help),
        );
        return;
    }

    ui.label(
        theme::small(trf!(
            "{} committed edit(s) \u{b7} {} undo available \u{b7} Ctrl+Z / Ctrl+Y",
            "已提交 {} 次编辑 · 可撤销 {} 次 · Ctrl+Z / Ctrl+Y",
            undo.len(),
            app.history.undo_depth()
        ))
        .color(text.help),
    );
    ui.add_space(2.0);

    // Newest first at the top of the list.
    let mut n = undo.len();
    for label in &undo {
        let display = if label.is_empty() { "(edit)" } else { label };
        ui.label(format!("{n:>3}  {display}"));
        n -= 1;
    }

    if !redo.is_empty() {
        ui.separator();
        ui.label(theme::small(tr("Redo available (newest undone first)")).color(text.help));
        for label in &redo {
            let display = if label.is_empty() { "(edit)" } else { label };
            ui.label(
                egui::RichText::new(format!("\u{21b7}  {display}"))
                    .color(text.help)
                    .italics(),
            );
        }
    }
}

fn status_line(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.horizontal(|ui| {
        if app.project.is_empty() {
            ui.label(theme::body(tr("No model loaded")));
        } else {
            ui.label(theme::body(trf!("Model: {}", "模型：{}", app.project.name)));
            // Unsaved-changes marker (GUI round G1 status basics).
            if app.is_dirty() {
                ui.label(theme::body(trf!("● unsaved", "● 未保存")).color(text.stale));
            }
            if let Some(m) = &app.project.model {
                ui.label(theme::body(trf!("Nodes: {}", "节点：{}", m.n_nodes())));
                ui.label(theme::body(trf!("Members: {}", "构件：{}", m.n_members())));
                if !m.plates().plates.is_empty() {
                    ui.label(theme::body(trf!(
                        "Plates: {}",
                        "板单元：{}",
                        m.plates().plates.len()
                    )));
                }
                if !m.solids().solids.is_empty() {
                    ui.label(theme::body(trf!(
                        "Solids: {}",
                        "实体单元：{}",
                        m.solids().solids.len()
                    )));
                }
            }
            // Solver backend + state (G1: explicit, next to the result
            // state; a running job shows its own widget on the left).
            ui.label(theme::body(trf!(
                "Solver: {}",
                "求解器：{}",
                viewport_poc::i18n::trs(app.project.solver_backend().label())
            )));
            match app.project.analysis_status() {
                AnalysisStatus::Current => {
                    ui.label(theme::body(tr("Analysis: \u{2713}")));
                }
                AnalysisStatus::Stale => {
                    ui.label(theme::body(tr("Analysis: STALE")).color(text.stale));
                }
                AnalysisStatus::Failed => {
                    ui.label(theme::body(tr("Analysis: FAILED")).color(text.error));
                }
                AnalysisStatus::NeverSolved => {
                    ui.label(theme::body(tr("Analysis: not run")));
                }
            }
            // MIDAS-style status read-out: which load case the editors are
            // writing to, and which solved result is on screen (they differ
            // once combinations exist).
            if let Some(m) = &app.project.model
                && let Some(case) = m.load_case(m.active_case())
            {
                ui.separator();
                ui.label(theme::body(trf!("Editing: {}", "正在编辑：{}", case.name)));
                if case.self_weight {
                    ui.label(theme::small(tr("(SW)")).color(text.help));
                }
            }
            if app.project.analysis_status() == AnalysisStatus::Current
                && let Some(label) = app.project.active_result_label()
            {
                ui.separator();
                ui.label(theme::body(trf!("Result: {label}", "结果：{label}")));
            }
        }
        // Diagnostics badge: keeps the error / warning count visible even when
        // the Output dock is collapsed.
        let errors = error_count(app);
        let warnings = warning_count(app);
        if errors > 0 {
            ui.separator();
            ui.label(theme::body(format!("\u{2717} {errors}")).color(text.error));
        }
        if warnings > 0 {
            if errors == 0 {
                ui.separator();
            }
            ui.label(theme::body(format!("\u{26a0} {warnings}")).color(text.stale));
        }
        ui.separator();
        ui.label(theme::body(trf!(
            "Module: {}",
            "模块：{}",
            viewport_poc::i18n::tr(WorkModule::label(app.module))
        )));
        ui.separator();
        // M1: modeling / selection mode indicator (click toggles).
        let mode_label = if app.draw.modeling {
            trf!("Modeling: {}", "建模：{}", tr(app.draw.tool.label()))
        } else {
            tr("Selection").to_string()
        };
        if ui
            .add(
                egui::Button::new(theme::body(mode_label))
                    .selected(app.draw.modeling)
                    .small(),
            )
            .on_hover_text(tr("Modeling / selection mode (M)"))
            .clicked()
        {
            app.toggle_modeling();
        }
        ui.separator();
        ui.label(theme::body(selection_summary(&app.selected)));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            // Unit / UCS switches are project edits (saved + undoable): locked during a run.
            let locked = app.edit_locked();
            super::jobs::locked_scope(ui, locked, |ui| super::nx::p2::status_units(app, ui));
            ui.separator();
            // Snap toggles (snap & views round).
            super::nx::snapview::status_buttons(app, ui);
        });
    });
}

/// Status-bar summary of the current multi-selection.
///
/// A single entity keeps the compact `N{id}` / `M{id}` form (unchanged
/// behaviour); a multi-selection reports counts, e.g. `3 nodes, 2 members`.
fn selection_summary(selection: &SelectionSet) -> String {
    match selection.single() {
        Some(SelectionState::Node(id)) => trf!("Selection: N{}", "选择：N{}", id.0),
        Some(SelectionState::Member(id)) => trf!("Selection: M{}", "选择：M{}", id.0),
        Some(SelectionState::Plate(id)) => trf!("Selection: plate P{}", "选择：板单元 P{}", id.0),
        Some(SelectionState::Solid(id)) => {
            trf!("Selection: solid S{}", "选择：实体单元 S{}", id.0)
        }
        _ if selection.is_empty() => "Selection: none".to_string(),
        _ => {
            let mut parts = Vec::new();
            let n = selection.node_count();
            if n > 0 {
                parts.push(trf!(
                    "{n} node{}",
                    "{n} 个节点{}",
                    if n == 1 || viewport_poc::i18n::is_zh() {
                        ""
                    } else {
                        "s"
                    }
                ));
            }
            let m = selection.member_count();
            if m > 0 {
                parts.push(trf!(
                    "{m} member{}",
                    "{m} 个构件{}",
                    if m == 1 || viewport_poc::i18n::is_zh() {
                        ""
                    } else {
                        "s"
                    }
                ));
            }
            let p = selection.plate_count();
            if p > 0 {
                parts.push(trf!(
                    "{p} plate{}",
                    "{p} 个板单元{}",
                    if p == 1 || viewport_poc::i18n::is_zh() {
                        ""
                    } else {
                        "s"
                    }
                ));
            }
            let sd = selection.solid_count();
            if sd > 0 {
                parts.push(trf!(
                    "{sd} solid{}",
                    "{sd} 个实体单元{}",
                    if sd == 1 || viewport_poc::i18n::is_zh() {
                        ""
                    } else {
                        "s"
                    }
                ));
            }
            trf!("Selection: {}", "选择：{}", parts.join(", "))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;

    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        )
    }

    /// Run one headless frame of just the centre output dock.
    fn run_dock_frame(app: &mut ViewportApp, ctx: &egui::Context) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(800.0, 600.0),
            )),
            ..Default::default()
        };
        crate::ui::discard_output(ctx.run_ui(input, |root| {
            egui::CentralPanel::default().show(root, |ui| {
                show_output_dock(app, ui);
            });
        }));
    }

    /// Every tab has a distinct, non-empty label and a glyph.
    #[test]
    fn tab_labels_are_distinct_and_complete() {
        assert_eq!(BottomTab::ALL.len(), 4);
        let labels: Vec<&str> = BottomTab::ALL.iter().map(|t| t.label()).collect();
        assert_eq!(labels, vec!["Problems", "Solver Log", "History", "Table"]);
        for tab in BottomTab::ALL {
            let _ = tab.icon();
            assert!(!tab_hint(tab).is_empty());
        }
        assert_eq!(BottomTab::default(), BottomTab::Problems);
    }

    /// The message stream splits cleanly into problems (warn/error) and the
    /// solver log (info): every message lands in exactly one bucket.
    #[test]
    fn messages_partition_into_problems_and_log() {
        let mut app = empty_app();
        app.messages.clear();
        app.messages.push(AppMessage::info("started"));
        app.messages.push(AppMessage::warning("stale"));
        app.messages.push(AppMessage::error("boom"));
        assert_eq!(problem_count(&app), 2);
        assert_eq!(error_count(&app), 1);
        assert_eq!(warning_count(&app), 1);
        let log = app.messages.iter().filter(|m| !is_problem(m)).count();
        assert_eq!(log, 1);
        assert_eq!(log + problem_count(&app), app.messages.len());
    }

    /// Switching the dock tab is pure view state: it must never touch the
    /// model, the selection or the analysis result.
    #[test]
    fn switching_dock_tab_does_not_mutate_state() {
        let mut app = empty_app();
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        model.add_node(1.0, 0.0, 0.0).unwrap();
        app.project.load_model("t".into(), model);
        app.rebuild_scene();
        app.select_only(SelectionState::Node(a));
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        let selection = app.selected.clone();

        for tab in BottomTab::ALL {
            app.bottom_tab = tab;
            assert_eq!(
                app.project.model.as_ref().unwrap().fingerprint(),
                fingerprint
            );
            assert_eq!(app.selected, selection);
        }
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
    }

    /// The Output dock body (now an egui_dock tab) draws every tab headlessly;
    /// a Table request shows Problems here (the Table has its own pane).
    #[test]
    fn output_dock_draws_every_tab() {
        let ctx = egui::Context::default();
        let mut app = empty_app();
        for tab in BottomTab::ALL {
            app.bottom_tab = tab;
            run_dock_frame(&mut app, &ctx);
            assert_eq!(app.bottom_tab, tab);
        }
    }
}
