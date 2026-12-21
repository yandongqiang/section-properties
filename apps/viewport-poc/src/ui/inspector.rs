//! Right-hand panel: Inspector | Agent | Outline (Phase 159-B). //! //! A compact mode switcher at the top selects one of three modes: //! //! * **Inspector** —— the context-sensitive property editing, selected by the //!   active [`WorkModule`](super::module::WorkModule).  The entity-editing code //!   was split out of the former monolithic `show_selection_section` so that //!   geometry/support editing (Model) and load editing (Load) can live on //!   separate tabs while sharing the same handlers. //! * **Agent** —— an honest, disconnected placeholder for a future assistant. //!   It never fakes a connection and never mutates the model. //! * **Outline** —— a compact read-only summary of the model, built from the //!   existing model data. //! //! Switching modes is pure view state: it never touches the model, the //!selection or the analysis.
use super::icons::{self, IconFn};
use super::layout;
use super::module::WorkModule;
use super::nx::p2::{fmt_num, unit_drag};
use super::theme::{self, TextPalette};
use super::{fmt, forces_grid};
use crate::ViewportApp;
use egui;
use structural_analysis::Dof3D;
use viewport_poc::app_state::{
    ActiveResult, AnalysisStatus, ModelSummary, ResultsSummary, SolverBackend,
};
use viewport_poc::display::ResultViewMode;
use viewport_poc::edit_model::{
    ComboTerm, EditModel, LoadCaseId, MemberPointLoad3D, NodalLoadSpec, SupportSpec,
};
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::selection::{SelectionSet, SelectionState};
use viewport_poc::trf;
use viewport_poc::units::Quantity;

/// Which of the three right-panel modes is active.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RightPanelMode {
    /// Context-sensitive property inspector (module-dependent).
    #[default]
    Inspector,
    /// Reserved AI assistant surface (disconnected placeholder).
    Agent,
    /// Compact read-only model summary.
    Outline,
}

impl RightPanelMode {
    /// All modes in switcher order.
    pub const ALL: [RightPanelMode; 3] = [
        RightPanelMode::Inspector,
        RightPanelMode::Agent,
        RightPanelMode::Outline,
    ];

    /// Short switcher label.
    pub const fn label(self) -> &'static str {
        match self {
            RightPanelMode::Inspector => "Inspector",
            RightPanelMode::Agent => "Agent",
            RightPanelMode::Outline => "Outline",
        }
    }

    /// Leading glyph for the mode-switcher button.
    pub const fn icon(self) -> IconFn {
        match self {
            RightPanelMode::Inspector => icons::sliders,
            RightPanelMode::Agent => icons::agent,
            RightPanelMode::Outline => icons::table,
        }
    }

    /// Stable index of this mode, used to persist the active mode (Phase 159-D).
    pub const fn index(self) -> u8 {
        match self {
            RightPanelMode::Inspector => 0,
            RightPanelMode::Agent => 1,
            RightPanelMode::Outline => 2,
        }
    }

    /// Resolve a persisted index back to a mode; an unset or out-of-range value
    /// falls back to the default mode (Phase 159-D).
    pub const fn from_index(index: Option<u8>) -> Self {
        match index {
            Some(0) => RightPanelMode::Inspector,
            Some(1) => RightPanelMode::Agent,
            Some(2) => RightPanelMode::Outline,
            _ => RightPanelMode::Inspector,
        }
    }
}
impl ViewportApp {
    /// Switch the right-panel mode.     ///     /// Pure view state: it deliberately leaves the model, the selection and     /// the analysis result untouched, so switching modes can never mutate the     ///project (Phase 159-B, B4).
    pub(crate) fn set_right_panel_mode(&mut self, mode: RightPanelMode) {
        self.right_panel_mode = mode;
    }
}

/// Desired width for a compact single-line entry field. /// /// A `TextEdit` defaults to a fixed `ui.spacing().text_edit_width` of 280 px; /// several of those side-by-side in a non-wrapping row would impose a minimum /// width far larger than [`INSPECTOR_MIN_WIDTH`], pinning the resizable panel /// open.  Sizing the fields from the current row width instead keeps the row ///narrower than the panel's own minimum.
fn entry_width(ui: &egui::Ui) -> f32 {
    (ui.available_width() * 0.30).clamp(48.0, 110.0)
}

/// Draw the right panel (Inspector / Agent / Outline) for the active mode. /// /// The panel is resizable within a bounded width range (a small fraction of the /// window by default, hard-capped so it can never swallow the viewport) and can /// be collapsed entirely —— when collapsed its panel is not created at all, so ///the central viewport reclaims the space with no residual gap.
// The body is an immediately-called closure to keep the pre-dock diff small.
#[allow(clippy::redundant_closure_call)]
pub fn show_inspector(app: &mut ViewportApp, root: &mut egui::Ui) {
    let ctx = &root.ctx().clone();
    if app.inspector_collapsed {
        return;
    }
    // GUI optimisation round: drawn inside an egui_dock tab (`ui::dock`).
    (|ui: &mut egui::Ui| {
        // ──── Header row: mode switcher (compact segmented control) ——————
        ui.horizontal(|ui| {
            ui.set_min_height(theme::ROW_HEIGHT);
            ui.spacing_mut().item_spacing.x = 2.0;
            for mode in RightPanelMode::ALL {
                let selected = app.right_panel_mode == mode;
                if icons::icon_text_button(ui, mode.icon(), mode.label(), selected, true).clicked()
                {
                    app.set_right_panel_mode(mode);
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button(tr("\u{25b6} Hide"))
                    .on_hover_text(tr("Hide the right panel (Ctrl+I)"))
                    .clicked()
                {
                    app.inspector_collapsed = true;
                }
            });
        });
        ui.separator();
        egui::ScrollArea::vertical().show(ui, |ui| {
            //  Make the content fill the panel's width.  A resizable
            // side panel is only a stable fixed point at the width the user drags it to when its content is at least that wide; content narrower than the panel lets egui shrink the panel back down to its minimum every frame.
            ui.set_min_width(ui.available_width());
            match app.right_panel_mode {
                RightPanelMode::Inspector => {
                    show_module_inspector(app, ui);
                }
                RightPanelMode::Agent => show_agent_placeholder(app, ui),
                RightPanelMode::Outline => show_outline(app, ui),
            }
        });

        //  Publish the live panel width for layout-preset persistence
        // (Phase P7-3 C2).  `ui.max_rect()` is the panel's *inner* rect; add the frame's inner margin back to recover the outer width.
        let margin = egui::Frame::side_top_panel(ui.style()).inner_margin;
        layout::publish_inspector_width(
            ctx,
            ui.max_rect().width() + (margin.left + margin.right) as f32,
        );
    })(root);
}

///Inspector mode: the module-dependent property editing (unchanged content).
fn show_module_inspector(app: &mut ViewportApp, ui: &mut egui::Ui) {
    // Editing sections are greyed out while a background job runs.
    let locked = app.edit_locked();
    if locked
        && matches!(
            app.module,
            WorkModule::Model | WorkModule::Section | WorkModule::Load
        )
    {
        super::jobs::lock_banner(ui);
    }
    match app.module {
        WorkModule::Model => super::jobs::locked_scope(ui, locked, |ui| {
            show_add_section(app, ui);
            show_selection_geometry(app, ui);
        }),
        WorkModule::Section => super::jobs::locked_scope(ui, locked, |ui| {
            super::section::show_section_module(app, ui)
        }),
        WorkModule::Load => {
            super::jobs::locked_scope(ui, locked, |ui| show_selection_loads(app, ui))
        }
        WorkModule::Analysis => show_analysis_section(app, ui),
        WorkModule::Results => {
            show_display_section(app, ui);
            show_selection_results(app, ui);
        }
    }
    ui.separator();
    show_camera_section(app, ui);
}

// ──── Agent (reserved, honestly disconnected) ——————————————————————————————————————————————————————————  /// Agent mode: a clearly-labelled, non-functional placeholder. /// /// There is deliberately **no** LLM / HTTP / fake behaviour here: the status /// is "Not connected", the input and command-preview region are disabled, and ///the note forwards the user to the (already real) command layer.
fn show_agent_placeholder(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.label(theme::header(tr("Agent")));
    ui.horizontal(|ui| {
        ui.label(
            theme::body(tr("\u{25cf} Not connected"))
                .color(text.stale)
                .strong(),
        );
    });
    ui.label(
        theme::body(tr(
            "This surface reserves the AI-assistant panel. No model is connected.",
        ))
        .color(text.help),
    );
    ui.separator();

    //Disabled input + command-preview region (non-interactive by design).
    ui.add_enabled_ui(false, |ui| {
        let mut prompt = String::new();
        ui.add(
            egui::TextEdit::singleline(&mut prompt)
                .hint_text(tr("Ask the agent to modify the model\u{2026}"))
                .desired_width(ui.available_width()),
        );
        ui.add_space(6.0);
        ui.label(theme::small(tr("Command preview")));
        let mut preview = String::new();
        ui.add(
            egui::TextEdit::singleline(&mut preview)
                .hint_text(tr("no command"))
                .desired_width(ui.available_width()),
        );
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            let _ = ui.button(tr("Run"));
            let _ = ui.button(tr("Cancel"));
        });
    });
    ui.separator();
    ui.label(         theme::small(             tr("When implemented, AI commands will be dispatched through the same command layer as the palette and menus (Ctrl+Shift+P) \u{2014} never by editing the model directly."),         )         .color(text.help),     );
}

// ──── Outline (compact read-only summary) ——————————————————————————————————————————————————————————————————  ///Outline mode: model counts, groups and the selected entity path.
fn show_outline(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.label(theme::header(tr("Outline")));
    let Some(model) = app.project.model.as_ref() else {
        ui.label(egui::RichText::new(tr("No model loaded")).color(text.help));
        return;
    };
    let summary = ModelSummary::from_model(model);
    ui.label(theme::body(tr("Model")).strong());
    ui.label(trf!("Nodes ({})", "节点 ({})", summary.n_nodes));
    ui.label(trf!("Members ({})", "构件 ({})", summary.n_members));
    ui.label(trf!("Supports ({})", "支承 ({})", summary.n_supports));
    ui.label(trf!(
        "Loads ({})",
        "荷载 ({})",
        summary.n_nodal_loads + summary.n_member_loads
    ));
    ui.separator();
    ui.label(theme::body(tr("Selection")).strong());
    match app.selected.primary() {
        SelectionState::Node(id) => {
            ui.label(trf!("Model / Nodes / N{}", "模型 / 节点 / N{}", id.0));
        }
        SelectionState::Member(id) => {
            ui.label(trf!("Model / Members / M{}", "模型 / 构件 / M{}", id.0));
        }
        SelectionState::Plate(id) => {
            ui.label(trf!("Model / Plates / P{}", "模型 / 板单元 / P{}", id.0));
        }
        SelectionState::Solid(id) => {
            ui.label(trf!("Model / Solids / S{}", "模型 / 实体单元 / S{}", id.0));
        }
        SelectionState::None => {
            ui.label(egui::RichText::new(tr("(nothing selected)")).color(text.help));
        }
    }
    if app.selected.len() > 1 {
        ui.label(
            theme::small(trf!(
                "+{} more selected",
                "另有 {} 个已选",
                app.selected.len() - 1
            ))
            .color(text.help),
        );
    }
    ui.separator();
    ui.label(theme::body(tr("Analysis")).strong());
    let (status, color) = match app.project.analysis_status() {
        AnalysisStatus::Current => ("Current", text.ok),
        AnalysisStatus::Stale => ("Stale \u{2014} re-run", text.stale),
        AnalysisStatus::Failed => ("Failed", text.error),
        AnalysisStatus::NeverSolved => ("Not run", text.help),
    };
    ui.label(egui::RichText::new(trs(status)).color(color));
}

// ──── Analysis ————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————  /// MIDAS/Abaqus-style analysis job panel. /// /// Presents the solve action, the current [`AnalysisStatus`], a model /// summary, the one solver option the crate really honours (the linear /// backend), a post-solve results summary, and a warnings/errors list. /// /// Shared with the centre workspace's **Analysis** module /// (`ui::workspace::show_analysis_content`), which calls this same function —— /// the body is *mirrored*, never duplicated, so both surfaces read the one /// `Project`.
pub(crate) fn show_analysis_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.label(theme::header(tr("Analysis")));

    // Snapshot the model-derived data up-front so the immutable borrow of
    // the model ends before any button mutates the project.
    let summary = app.project.model.as_ref().map(ModelSummary::from_model);

    // The Run control is deliberately the first and most prominent element:
    // the primary action must be unmistakable the moment the tab is opened.
    show_run_control(app, ui);
    ui.separator();
    show_job_status(app, ui);
    ui.separator();
    show_model_summary(ui, summary.as_ref(), TextPalette::for_theme(app.dark_mode));
    ui.separator();
    show_solver_options(app, ui);
    ui.separator();
    show_results_summary(app, ui);
    ui.separator();
    show_analysis_diagnostics(app, ui, summary.as_ref());
}

/// Primary, always-visible Run control, placed at the very top of the panel. /// /// The button is never hidden: when the model cannot be solved it stays /// visible but disabled, with an adjacent one-line reason explaining why, so /// the run action can never silently appear absent.  It shares its handler /// ([`ViewportApp::run_solve`]) and its enabled predicate /// ([`ViewportApp::can_run_analysis`]) with the Analysis menu and the ///quick-action Solve button.
/// Primary, always-visible Run control, placed at the very top of the panel.
///
/// The button is never hidden: when the model cannot be solved it stays
/// visible but disabled, with an adjacent one-line reason explaining why, so
/// the run action can never silently appear absent.  It shares its handler
/// ([`ViewportApp::run_solve`]) and its enabled predicate
/// ([`ViewportApp::can_run_analysis`]) with the Analysis menu and the
/// quick-action Solve button.
fn show_run_control(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let colors = TextPalette::for_theme(app.dark_mode);
    let can_run = app.can_run_analysis();
    let status = app.project.analysis_status();
    let label = if status == AnalysisStatus::Stale {
        tr("Re-run Analysis")
    } else {
        tr("Run Analysis")
    };

    let mut text = theme::body(format!("\u{25b6} {label}")).strong();
    if can_run {
        // Accent the primary action with the theme's on-accent foreground so
        // the label stays legible on the accent fill in both themes.
        text = text.color(theme::on_accent(app.dark_mode));
    }
    let mut button = egui::Button::new(text).min_size(egui::vec2(ui.available_width(), 0.0));
    if can_run {
        button = button.fill(theme::accent(app.dark_mode));
    }
    let response = ui.add_enabled(can_run, button);

    let response = if can_run {
        let hint = if status == AnalysisStatus::Stale {
            "Model or solver changed \u{2014} recompute results"
        } else {
            "Run the linear-static FEM solve"
        };
        response.on_hover_text(trs(hint))
    } else {
        let reason = if app.project.model.is_none() {
            "Load a model, or add at least one node, to run the analysis."
        } else {
            "Add at least one node to run the analysis."
        };
        let response = response.on_disabled_hover_text(reason);
        ui.label(theme::small(reason).color(colors.help));
        response
    };

    if response.clicked() {
        app.run_solve();
    }
}
///Current analysis-status badge.
fn show_job_status(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let status = app.project.analysis_status();
    ui.horizontal(|ui| {
        ui.label(tr("Status:"));
        let (text_label, color) = match status {
            AnalysisStatus::Current => ("Current \u{2713}", text.ok),
            AnalysisStatus::Stale => ("Stale \u{2014} re-run", text.stale),
            AnalysisStatus::Failed => ("Failed", text.error),
            AnalysisStatus::NeverSolved => ("Not run", text.help),
        };
        ui.label(theme::body(text_label).color(color).strong());
    });
}

///Counts table + a compact validity-warning indicator.
fn show_model_summary(ui: &mut egui::Ui, summary: Option<&ModelSummary>, text: TextPalette) {
    egui::CollapsingHeader::new(tr("Model summary"))
        .default_open(true)
        .show(ui, |ui| {
            let Some(s) = summary else {
                ui.label(egui::RichText::new(tr("No model loaded.")).color(text.help));
                return;
            };
            egui::Grid::new("analysis_model_summary")
                .num_columns(2)
                .striped(true)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    count_row(ui, "Nodes", s.n_nodes);
                    count_row(ui, "Members", s.n_members);
                    count_row(ui, "Total DOF", s.total_dof);
                    count_row(ui, "Free DOF", s.free_dof());
                    count_row(ui, "Supports", s.n_supports);
                    count_row(ui, "Constrained DOF", s.constrained_dof);
                    count_row(ui, "Materials", s.n_materials);
                    count_row(ui, "Nodal loads", s.n_nodal_loads);
                    count_row(ui, "Member loads", s.n_member_loads);
                });
            if !s.warnings.is_empty() {
                ui.add_space(2.0);
                ui.label(
                    egui::RichText::new(trf!(
                        "\u{26a0} {} model warning(s) \u{2014} see below",
                        "⚠ {} 条模型警告 — 见下文",
                        s.warnings.len()
                    ))
                    .color(text.stale),
                );
            }
        });
}

///The one real solver option: the linear backend. Plus reset-to-defaults.
fn show_solver_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new(tr("Solver options"))
        .default_open(true)
        .show(ui, |ui| {
            let current = app.project.solver_backend();
            ui.horizontal(|ui| {
                ui.label(tr("Linear backend:"));
                egui::ComboBox::from_id_salt("solver_backend_combo")
                    .selected_text(trs(current.label()))
                    .show_ui(ui, |ui| {
                        for backend in SolverBackend::ALL {
                            if ui
                                .selectable_label(backend == current, trs(backend.label()))
                                .clicked()
                                && backend != current
                            {
                                app.project.set_solver_backend(backend);
                            }
                        }
                    });
            });
            ui.label(theme::small(solver_hint(current)).color(text.help));
            ui.add_space(2.0);
            let is_default = current == SolverBackend::default();
            if ui
                .add_enabled(!is_default, egui::Button::new(tr("Reset to defaults")))
                .clicked()
            {
                app.project.reset_solver_options();
            }
        });
}

/// Post-solve headline figures. The 3D solver exposes no equilibrium report, ///so none is shown.
fn show_results_summary(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new(tr("Results summary"))         .default_open(true)         .show(ui, |ui| {
             let Some(result) = app.analysis_result() else {
                 ui.label(                     egui::RichText::new(tr("(no current result \u{2014} run analysis)"))                         .color(text.stale),                 );
                 return;
             }
;
             let s = ResultsSummary::from_result(result);
             egui::Grid::new("analysis_results_summary")                 .num_columns(2)                 .striped(true)                 .spacing([12.0, 3.0])                 .show(ui, |ui| {
                     count_row(ui, "Nodes", s.n_nodes);
                     count_row(ui, "Members", s.n_members);
                     count_row(ui, "Total DOF", s.total_dof);
                     count_row(ui, "Free DOF", s.free_dof());
                     value_row(ui, &trf!("Max |u| ({})", "最大 |u| ({})", app.display_units().label(Quantity::Length)), fmt(app.display_units().to_display(Quantity::Length, s.max_translation)));
                     value_row(ui, "Max |\u{03b8}| (rad)", fmt(s.max_rotation));
                     let un = app.display_units();
                     value_row(ui, &trf!("Max |R| force ({})", "最大 |R| 力 ({})", un.label(Quantity::Force)), fmt(un.to_display(Quantity::Force, s.max_reaction_force)));
                     value_row(ui, &trf!("Max |R| moment ({})", "最大 |R| 弯矩 ({})", un.label(Quantity::Moment)), fmt(un.to_display(Quantity::Moment, s.max_reaction_moment)));
                 }
);
             if let Some(backend) = app.project.solved_backend() {
                 ui.add_space(2.0);
                 ui.label(trf!("Solver backend: {}", "求解器后端：{}", viewport_poc::i18n::trs(backend.label())));
             }
             ui.label(                 theme::small(                     tr("Solver returns displacements, reactions and member end forces; it provides no equilibrium/iteration report."),                 )                 .color(text.help),             );
         }
);
}

/// Aggregated warnings and errors: solver failures plus model-validity ///warnings.  A failed computation is always surfaced, never a silent zero.
fn show_analysis_diagnostics(app: &ViewportApp, ui: &mut egui::Ui, summary: Option<&ModelSummary>) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new(tr("Warnings / errors"))
        .default_open(true)
        .show(ui, |ui| {
            let mut any = false;
            if let Some(err) = app.project.last_solve_error() {
                any = true;
                ui.label(
                    egui::RichText::new(trf!("\u{2717} Solve failed: {err}", "✗ 求解失败：{err}"))
                        .color(text.error),
                );
            }
            if let Some(s) = summary {
                for w in &s.warnings {
                    any = true;
                    ui.label(egui::RichText::new(format!("\u{26a0} {w}")).color(text.stale));
                }
            }
            if !any {
                ui.label(egui::RichText::new(tr("No issues.")).color(text.help));
            }
        });
}

///Two-column grid row for an integer count.
fn count_row(ui: &mut egui::Ui, label: &str, value: usize) {
    ui.label(trs(label));
    ui.label(format!("{value}"));
    ui.end_row();
}

///Two-column grid row for a pre-formatted value.
fn value_row(ui: &mut egui::Ui, label: &str, value: String) {
    ui.label(trs(label));
    ui.label(trs(value));
    ui.end_row();
}

///Help text describing the selected backend.
fn solver_hint(backend: SolverBackend) -> &'static str {
    match backend {
        SolverBackend::Auto => {
            "Auto: dense (n \u{2264} 500), skyline LDL\u{1d40} (symmetric SPD), else sparse LU."
        }
        SolverBackend::Dense => "Dense Gaussian elimination. General; best for small systems.",
        SolverBackend::SkylineLdlt => {
            "Skyline LDL\u{1d40}. Symmetric positive-definite systems only."
        }
        SolverBackend::SparseLu => "Sparse LU. General; best for medium/large systems.",
        SolverBackend::Cg => "Conjugate gradient. Symmetric positive-definite systems only.",
        SolverBackend::Iccg => {
            "ICCG (incomplete-Cholesky PCG). Symmetric positive-definite systems only."
        }
    }
}

// ──── Display ————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————  /// Result selector: which solved load case or load combination the Results /// module displays (the viewport, diagrams and result tables all follow it). /// /// Pure view state —— switching never marks the results stale, because the ///model they were solved from has not changed.
pub(crate) fn show_result_selector(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.label(theme::header(tr("Displayed result")));
    if app.project.analysis_status() != AnalysisStatus::Current {
        ui.label(
            egui::RichText::new(tr("No current results \u{2014} run the analysis."))
                .color(text.help),
        );
        return;
    }

    // Snapshot the labels (no live borrow of `project.analysis` while the
    // handlers below call `&mut project`).
    let (kind, active, cases, combos) = {
        let Some(a) = app.project.analysis.as_ref() else {
            return;
        };
        (
            app.project.active_result_kind(),
            app.project.active_result_id(),
            a.case_labels(),
            a.combination_labels(),
        )
    };
    for (id, name) in &cases {
        let selected = kind == ActiveResult::Case && active == *id;
        if ui
            .selectable_label(selected, trf!("Case: {name}", "工况：{name}"))
            .clicked()
            && !selected
        {
            app.project.set_active_case(*id);
        }
    }
    for (id, name) in &combos {
        let selected = kind == ActiveResult::Combination && active == *id;
        if ui
            .selectable_label(selected, trf!("Combo: {name}", "组合：{name}"))
            .clicked()
            && !selected
        {
            app.project.set_active_combination(*id);
        }
    }
    // P6: vibration modes, buckling modes, response-spectrum cases.
    let dynamic: Vec<(ActiveResult, u32, String)> = app
        .project
        .analysis
        .as_ref()
        .map(|a| {
            let d = &a.dynamics;
            let mut v = Vec::new();
            if let Some(m) = &d.modal {
                for (i, t) in m.period.iter().enumerate() {
                    v.push((
                        ActiveResult::Mode,
                        i as u32,
                        trf!("Mode {}: T = {:.4} s", "振型 {}：T = {:.4} s", i + 1, t),
                    ));
                }
            }
            if let Some(b) = &d.buckling {
                for (i, f) in b.factors.iter().enumerate() {
                    v.push((
                        ActiveResult::Buckling,
                        i as u32,
                        trf!(
                            "Buckling {}: \u{3bb} = {f:.4}",
                            "屈曲 {}：λ = {f:.4}",
                            i + 1
                        ),
                    ));
                }
            }
            for r in &d.spectrum {
                v.push((
                    ActiveResult::Spectrum,
                    r.id,
                    trf!("RS: {}", "反应谱：{}", r.name),
                ));
            }
            // P7: moving-load envelopes, tracer, combination min sides.
            if let Some(mv) = &a.moving {
                for c in &mv.cases {
                    v.push((
                        ActiveResult::MovingMax,
                        c.id,
                        trf!("MV: {} (max)", "移动荷载：{} (最大)", c.name),
                    ));
                    v.push((
                        ActiveResult::MovingMin,
                        c.id,
                        trf!("MV: {} (min)", "移动荷载：{} (最小)", c.name),
                    ));
                }
                if let Some(t) = &mv.tracer {
                    let n = mv.case(t.case).map(|c| c.name.clone()).unwrap_or_default();
                    v.push((
                        ActiveResult::Tracer,
                        t.case,
                        trf!("Tracer: {n}", "追踪器：{n}"),
                    ));
                }
            }
            // P8: construction-stage ends and the final CS cases.
            if let Some(st) = &a.stages {
                for i in st.stage_last_steps() {
                    if let Some(l) = st.step_label(i) {
                        v.push((
                            ActiveResult::Stage,
                            i as u32,
                            trf!("CS: {l}", "施工阶段：{l}"),
                        ));
                    }
                }
                for (k, (n, _)) in st.cs_cases.iter().enumerate() {
                    v.push((ActiveResult::CsCase, k as u32, n.clone()));
                }
            }
            // P10: geometric nonlinear cable cases.
            if let Some(cr) = &a.cable {
                for c in &cr.nonlinear {
                    v.push((
                        ActiveResult::Nonlinear,
                        c.case,
                        trf!("NL: {}", "非线性：{}", c.name),
                    ));
                }
            }
            for c in &a.combinations {
                if c.min.is_some() {
                    v.push((
                        ActiveResult::CombinationMin,
                        c.combination.0,
                        trf!("Combo min: {}", "组合最小值：{}", c.name),
                    ));
                }
            }
            v
        })
        .unwrap_or_default();
    if !dynamic.is_empty() {
        egui::ScrollArea::vertical()
            .id_salt("nx_p6_result_list")
            .max_height(160.0)
            .show(ui, |ui| {
                for (k, id, label) in &dynamic {
                    let selected = kind == *k && active.0 == *id;
                    if ui.selectable_label(selected, trs(label.as_str())).clicked() && !selected {
                        app.project.set_active_dynamic(*k, *id);
                        if matches!(*k, ActiveResult::Mode | ActiveResult::Buckling) {
                            app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
                        }
                    }
                }
            });
        if matches!(kind, ActiveResult::Mode | ActiveResult::Buckling) {
            ui.checkbox(&mut app.display.animate_modes, tr("Animate mode shape"));
        }
    }
    if let Some(label) = app.project.active_result_label() {
        ui.label(
            egui::RichText::new(trf!("Showing {label}", "显示 {label}"))
                .color(text.help)
                .small(),
        );
    }
    ui.separator();
}
fn show_display_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new(tr("Display"))
        .default_open(true)
        .show(ui, |ui| {
            show_result_selector(app, ui);
            ui.label(tr("Result view mode:"));
            ui.horizontal_wrapped(|ui| {
                for mode in ResultViewMode::ALL {
                    let selected = app.display.mode == mode;
                    if ui
                        .add(egui::Button::selectable(selected, trs(mode.label())))
                        .clicked()
                    {
                        app.display.mode = mode;
                    }
                }
            });
            let result_available = app.analysis_result().is_some();
            if app.display.mode.requires_result() && !result_available {
                ui.label(
                    egui::RichText::new(tr("(no current result \u{2014} solve first)"))
                        .color(text.stale),
                );
            }
            ui.separator();
            if app.display.mode == ResultViewMode::Deformed {
                ui.checkbox(&mut app.display.show_undeformed, tr("Undeformed reference"));
                ui.add(
                    egui::Slider::new(&mut app.display.deformation_scale, 0.0..=2000.0)
                        .text("Deform scale")
                        .logarithmic(true),
                );
                ui.label(trf!(
                    "Scale: {:.1}x actual displacement",
                    "放大：{:.1} 倍实际位移",
                    app.display.deformation_scale
                ));
                if ui.button(tr("Reset scale")).clicked() {
                    app.display.deformation_scale = 100.0;
                }
                ui.separator();
            }
            ui.checkbox(
                &mut app.display.show_local_axes,
                tr("Local axes (selected)"),
            );
            ui.checkbox(&mut app.display.show_grid, tr("Ground grid"));
            ui.checkbox(&mut app.display.show_global_axes, tr("Global axes"));
            ui.checkbox(&mut app.display.show_node_labels, tr("Node labels"));
            ui.separator();
            ui.label(theme::body(tr("Internal-force diagrams")).strong());
            ui.checkbox(&mut app.display.show_diagrams, tr("Show diagrams"));
            ui.add_enabled_ui(app.display.show_diagrams, |ui| {
                ui.checkbox(&mut app.display.diagram_moment, tr("Moment (M)"));
                ui.checkbox(&mut app.display.diagram_shear, tr("Shear (V)"));
                ui.checkbox(&mut app.display.diagram_axial, tr("Axial (N)"));
                ui.checkbox(&mut app.display.diagram_all_members, tr("All members"));
                ui.add(egui::Slider::new(&mut app.display.diagram_scale, 0.1..=5.0).text("Scale"));
            });
        });
}

// ──── Add node / member ——————————————————————————————————————————————————————————————————————————————————————————————————————
fn show_add_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    egui::CollapsingHeader::new(tr("Add"))
        .default_open(true)
        .show(ui, |ui| {
            ui.label(tr("Add node:"));
            let node_field = entry_width(ui);
            ui.horizontal_wrapped(|ui| {
                ui.label("x:");
                ui.add(egui::TextEdit::singleline(&mut app.new_node_x).desired_width(node_field));
                ui.label("y:");
                ui.add(egui::TextEdit::singleline(&mut app.new_node_y).desired_width(node_field));
                ui.label("z:");
                ui.add(egui::TextEdit::singleline(&mut app.new_node_z).desired_width(node_field));
                if ui.button(tr("Add node")).clicked() {
                    app.add_node_from_input();
                }
            });
            ui.separator();
            ui.label(tr("Add member:"));
            let member_field = entry_width(ui);
            ui.horizontal_wrapped(|ui| {
                ui.label("N i:");
                ui.add(
                    egui::TextEdit::singleline(&mut app.new_member_i).desired_width(member_field),
                );
                ui.label("N j:");
                ui.add(
                    egui::TextEdit::singleline(&mut app.new_member_j).desired_width(member_field),
                );
                if ui.button(tr("Add member")).clicked() {
                    app.add_member_from_input();
                }
            });
        });
}

// ──── Selection: geometry & supports (Model module) ——————————————————————————————————————————————
fn show_selection_geometry(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let set = app.selected.clone();
    egui::CollapsingHeader::new(tr("Selection"))
        .default_open(true)
        .show(ui, |ui| match set.single() {
            Some(SelectionState::Node(id)) => show_node_geometry(app, ui, id),
            Some(SelectionState::Member(id)) => show_member_geometry(app, ui, id),
            Some(SelectionState::Plate(id)) => super::nx::select::show_plate_panel(app, ui, id),
            Some(SelectionState::Solid(id)) => super::nx::select::show_solid_panel(app, ui, id),
            _ if set.is_empty() => {
                ui.label(tr("Nothing selected. Click a node, member or plate."));
            }
            _ => show_multi_selection(app, ui, &set),
        });
}

/// Compact summary + bulk actions shown when more than one entity is selected. /// /// Replaces the per-entity detail fields (which are meaningless for a mixed /// selection) with the actions that *are* meaningful in bulk: delete the whole /// selection in one undo step, hide it, or route to the Section module when the ///selection contains members.
fn show_multi_selection(app: &mut ViewportApp, ui: &mut egui::Ui, set: &SelectionSet) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.strong(trf!("{} entities selected", "已选择 {} 个对象", set.len()));
    ui.label(trf!(
        "{} node(s), {} member(s), {} plate(s)",
        "{} 个节点，{} 个构件，{} 个板单元",
        set.node_count(),
        set.member_count(),
        set.plate_count()
    ));
    if set.solid_count() > 0 {
        ui.label(trf!("{} solid(s)", "{} 个实体单元", set.solid_count()));
    }
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        if ui
            .button(tr("Delete"))
            .on_hover_text(tr("Delete the whole selection (single undo step)"))
            .clicked()
        {
            app.delete_selection();
        }
        if ui
            .button(tr("Hide"))
            .on_hover_text(tr("Hide the whole selection (view only)"))
            .clicked()
        {
            app.hide_selected();
        }
    });
    ui.separator();
    // Batch-edit round: common properties of the selection (one undo step).
    let locked = app.edit_locked();
    if locked {
        super::jobs::lock_banner(ui);
    }
    super::jobs::locked_scope(ui, locked, |ui| {
        super::nx::batch::show_multi_panel(app, ui, set)
    });
    ui.separator();
    if set.member_count() > 0 && ui.button(tr("Assign section\u{2026}")).clicked() {
        app.module = WorkModule::Section;
    }
    if set.plate_count() > 0 {
        let ids: Vec<u32> = set.plates().iter().map(|p| p.0).collect();
        ui.horizontal_wrapped(|ui| {
            if ui.button(tr("Plate thickness / type…")).clicked() {
                app.open_plate_props_for(&ids);
            }
            if ui.button(tr("Pressure loads…")).clicked() {
                app.open_plate_pressure_for(&ids);
            }
        });
    }

    // A short, deterministic preview of what is selected.
    let preview: Vec<String> = set
        .iter()
        .take(8)
        .map(|s| match s {
            SelectionState::Node(id) => format!("N{}", id.0),
            SelectionState::Member(id) => format!("M{}", id.0),
            SelectionState::Plate(id) => format!("P{}", id.0),
            SelectionState::Solid(id) => format!("S{}", id.0),
            SelectionState::None => String::new(),
        })
        .collect();
    if !preview.is_empty() {
        let more = set.len().saturating_sub(preview.len());
        let suffix = if more > 0 {
            trf!(" \u{2026} (+{more})", " …（另 {more} 个）")
        } else {
            String::new()
        };
        ui.label(theme::small(format!("{}{}", preview.join(", "), suffix)).color(text.help));
    }
}
fn show_node_geometry(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    id: viewport_poc::edit_model::NodeId,
) {
    ui.strong(trf!("Node N{}", "节点 N{}", id.0));
    let mut changed = false;
    let mut new_coords = (0.0, 0.0, 0.0);
    if let Some(model) = app.project.model.as_ref()
        && let Some(node) = model.node(id)
    {
        let st = *model.settings();
        let d0 = st.coord_to_display([node.x, node.y, node.z]);
        let [mut x, mut y, mut z] = d0;
        ui.label(theme::small(format!(
            "{} ({})",
            st.coord_mode.label(),
            st.units.label(Quantity::Length)
        )));
        ui.horizontal_wrapped(|ui| {
            ui.label("x:");
            ui.add(egui::DragValue::new(&mut x).speed(0.1).range(-1e6..=1e6));
            ui.label("y:");
            ui.add(egui::DragValue::new(&mut y).speed(0.1).range(-1e6..=1e6));
            ui.label("z:");
            ui.add(egui::DragValue::new(&mut z).speed(0.1).range(-1e6..=1e6));
        });
        if [x, y, z] != d0 {
            changed = true;
            let g = st.coord_from_display([x, y, z]);
            new_coords = (g[0], g[1], g[2]);
        }
    }
    if changed && let Some(model) = app.project.model.as_ref() {
        let mut candidate = model.clone();
        match candidate.update_node(id, new_coords.0, new_coords.1, new_coords.2) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, trf!("Edit node N{}", "编辑节点 N{}", id.0));
                }
            }
            Err(e) => app
                .messages
                .push(viewport_poc::app_state::AppMessage::error(e.message())),
        }
    }
    if let Some(s) = &app.scene
        && let Some(idx) = s.node_index(id)
    {
        if let Some(&p) = s.node_positions.get(idx) {
            let st = app.display_settings();
            let d = st.coord_to_display(p);
            ui.label(trf!(
                "Position ({}): ({}, {}, {}) {}",
                "位置 ({})：({}, {}, {}) {}",
                viewport_poc::i18n::trs(st.coord_mode.label()),
                fmt_num(d[0]),
                fmt_num(d[1]),
                fmt_num(d[2]),
                st.units.label(Quantity::Length)
            ));
        }
        if let Some(r) = app.analysis_result() {
            let un = app.display_units();
            let disp = Dof3D::ALL.map(|d| r.displacement(idx, d).unwrap_or(0.0));
            let reac = Dof3D::ALL.map(|d| r.reaction(idx, d).unwrap_or(0.0));
            let l = |v: f64| fmt(un.to_display(Quantity::Length, v));
            let fo = |v: f64| fmt(un.to_display(Quantity::Force, v));
            let mo = |v: f64| fmt(un.to_display(Quantity::Moment, v));
            ui.label(tr("Displacement (GCS):"));
            ui.label(format!(
                "  u = ({}, {}, {}) {}",
                l(disp[0]),
                l(disp[1]),
                l(disp[2]),
                un.label(Quantity::Length)
            ));
            ui.label(format!(
                "  \u{03b8} = ({}, {}, {}) rad",
                fmt(disp[3]),
                fmt(disp[4]),
                fmt(disp[5])
            ));
            ui.label(tr("Reaction:"));
            ui.label(format!(
                "  R = ({}, {}, {}) {}",
                fo(reac[0]),
                fo(reac[1]),
                fo(reac[2]),
                un.label(Quantity::Force)
            ));
            ui.label(format!(
                "  M = ({}, {}, {}) {}",
                mo(reac[3]),
                mo(reac[4]),
                mo(reac[5]),
                un.label(Quantity::Moment)
            ));
        }
    }

    // ──── Support editing ————
    ui.separator();
    ui.label(tr("Support:"));
    let mut support_changed = false;
    let mut new_spec = SupportSpec::free();
    let mut has_support = false;
    let mut clear_clicked = false;
    if let Some(model) = app.project.model.as_ref()
        && let Some(spec) = model.support(id)
    {
        new_spec = *spec;
        has_support = true;
    }
    ui.label(trf!(
        "Current: {}",
        "当前：{}",
        if has_support {
            viewport_poc::i18n::trs(new_spec.label())
        } else {
            "Free (no support)"
        }
    ));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Fixed")).clicked() {
            new_spec = SupportSpec::fixed();
            support_changed = true;
        }
        if ui.button(tr("Pinned")).clicked() {
            new_spec = SupportSpec::pinned();
            support_changed = true;
        }
        if ui.button(tr("Custom")).clicked() {
            if !has_support {
                new_spec = SupportSpec::free();
            }
            support_changed = true;
        }
        if has_support && ui.button(tr("Clear")).clicked() {
            clear_clicked = true;
        }
    });
    if has_support || support_changed {
        ui.label(tr("DOFs (checked = constrained to 0):"));
        let mut dof_changed = false;
        for dof in Dof3D::ALL {
            let mut constrained = new_spec.dof(dof).is_some();
            if ui.checkbox(&mut constrained, trs(dof.name())).changed() {
                new_spec.set_dof(dof, if constrained { Some(0.0) } else { None });
                dof_changed = true;
            }
        }
        if dof_changed {
            support_changed = true;
        }
    }
    if clear_clicked {
        if let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match candidate.clear_support(id) {
                Ok(()) => {
                    if candidate.revision() != model.revision() {
                        app.commit_edit(candidate, trf!("Clear support N{}", "清除支承 N{}", id.0));
                        app.messages
                            .push(viewport_poc::app_state::AppMessage::info(trf!(
                                "Cleared support at node N{}",
                                "已清除节点 N{} 的支承",
                                id.0
                            )));
                    }
                }
                Err(e) => app
                    .messages
                    .push(viewport_poc::app_state::AppMessage::error(e.message())),
            }
        }
    } else if support_changed && let Some(model) = app.project.model.as_ref() {
        let mut candidate = model.clone();
        match candidate.set_support(id, new_spec) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, trf!("Support N{}", "支承 N{}", id.0));
                }
            }
            Err(e) => app
                .messages
                .push(viewport_poc::app_state::AppMessage::error(e.message())),
        }
    }
    if ui.button(tr("Delete node")).clicked()
        && let Some(model) = app.project.model.as_ref()
    {
        let mut candidate = model.clone();
        match candidate.delete_node(id) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, trf!("Delete node N{}", "删除节点 N{}", id.0));
                    app.clear_selection();
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::info(trf!(
                            "Deleted node N{}",
                            "已删除节点 N{}",
                            id.0
                        )));
                }
            }
            Err(e) => app
                .messages
                .push(viewport_poc::app_state::AppMessage::error(e.message())),
        }
    }
}

/// 	rue when every rotational DOF of a member is released (a pin at both ///ends: no moment, no bending stiffness anywhere).
fn all_released(releases: &[bool; 6]) -> bool {
    releases.iter().all(|&r| r)
}
fn show_member_geometry(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    id: viewport_poc::edit_model::MemberId,
) {
    ui.strong(trf!("Member M{}", "构件 M{}", id.0));
    let units = app.display_units();
    if let Some(s) = &app.scene
        && let Some(idx) = s.member_index(id)
    {
        if let Some(&(ni, nj)) = s.member_nodes.get(idx) {
            ui.label(trf!(
                "Nodes: N{} \u{2192} N{}",
                "节点：N{} → N{}",
                s.node_ids[ni].0,
                s.node_ids[nj].0
            ));
        }
        if let Some(len) = s.member_length(idx) {
            ui.label(trf!(
                "Length: {} {}",
                "长度：{} {}",
                fmt_num(units.to_display(Quantity::Length, len)),
                units.label(Quantity::Length)
            ));
        }
    }
    app.sync_member_edit_buffer(id);

    // ──── Section / Material editing ————
    ui.collapsing(tr("Section / Material"), |ui| {
        egui::Grid::new("member_section_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label("E:");
                ui.add(
                    unit_drag(&mut app.member_edit.e, units, Quantity::Stress)
                        .speed(1e8)
                        .range(1.0..=1e12),
                );
                ui.end_row();
                ui.label("G:");
                ui.add(
                    unit_drag(&mut app.member_edit.g, units, Quantity::Stress)
                        .speed(1e8)
                        .range(1.0..=1e12),
                );
                ui.end_row();
                ui.label("A:");
                ui.add(
                    unit_drag(&mut app.member_edit.area, units, Quantity::Area)
                        .speed(1e-5)
                        .range(1e-12..=1.0),
                );
                ui.end_row();
                ui.label(tr("Iy:"));
                ui.add(
                    unit_drag(&mut app.member_edit.iy, units, Quantity::Inertia)
                        .speed(1e-8)
                        .range(1e-15..=1.0),
                );
                ui.end_row();
                ui.label(tr("Iz:"));
                ui.add(
                    unit_drag(&mut app.member_edit.iz, units, Quantity::Inertia)
                        .speed(1e-8)
                        .range(1e-15..=1.0),
                );
                ui.end_row();
                ui.label("J:");
                ui.add(
                    unit_drag(&mut app.member_edit.j, units, Quantity::Inertia)
                        .speed(1e-8)
                        .range(1e-15..=1.0),
                );
                ui.end_row();
            });
    });

    //  ──── End releases (pins) ————————————————————————————————————————————————————————————————————————————————————————
    // MIDAS-style member end release: a released rotation transmits no moment.  The freed rotation is only restrained by the joint's other members (or a support), so releasing both ends of a lone member is a mechanism ——the label warns about exactly that.
    ui.collapsing(tr("End Releases"), |ui| {
        let current = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.member_releases(id))
            .unwrap_or([false; 6]);
        let mut releases = current;
        let mut changed = false;
        egui::Grid::new("member_release_grid")
            .num_columns(3)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                ui.strong("");
                ui.strong(tr("Rx"));
                ui.strong(tr("Ry"));
                ui.strong(tr("Rz"));
                ui.end_row();
                for (label, base) in [("End i", 0usize), ("End j", 3usize)] {
                    ui.strong(trs(label));
                    for k in 0..3 {
                        if ui.checkbox(&mut releases[base + k], "").changed() {
                            changed = true;
                        }
                    }
                    ui.end_row();
                }
            });
        let label = EditModel::release_label(releases);
        ui.label(trs(match label {
            None => theme::small(tr("Rigid connection at both ends."))
                .color(TextPalette::for_theme(app.dark_mode).help),
            Some(l) => theme::small(trf!(
                "{l} \u{2014} no moment transferred at the released end(s).",
                "{l} — 释放端不传递弯矩。"
            )),
        }));
        if all_released(&releases) {
            ui.label(
                theme::small(tr(
                    "\u{26a0} Both ends released: the member gives no bending stiffness at all.",
                ))
                .color(TextPalette::for_theme(app.dark_mode).stale),
            );
        }
        if changed && let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match candidate.set_member_releases(id, releases) {
                Ok(()) => {
                    if candidate.revision() != model.revision() {
                        app.commit_edit(candidate, trf!("Releases M{}", "释放 M{}", id.0));
                    }
                }
                Err(e) => app
                    .messages
                    .push(viewport_poc::app_state::AppMessage::error(e.message())),
            }
        }
    });

    // ──── Reference vector editing ————
    ui.collapsing(tr("Reference Vector"), |ui| {
        egui::Grid::new("member_refvec_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label(tr("ref_x:"));
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.ref_x)
                        .speed(0.1)
                        .range(-10.0..=10.0),
                );
                ui.end_row();
                ui.label(tr("ref_y:"));
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.ref_y)
                        .speed(0.1)
                        .range(-10.0..=10.0),
                );
                ui.end_row();
                ui.label(tr("ref_z:"));
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.ref_z)
                        .speed(0.1)
                        .range(-10.0..=10.0),
                );
                ui.end_row();
            });
    });
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Apply Changes")).clicked() {
            app.apply_member_edit(id);
        }
        if ui.button(tr("Reset")).clicked() {
            app.reset_member_edit(id);
        }
    });
    if ui.button(tr("Delete member")).clicked()
        && let Some(model) = app.project.model.as_ref()
    {
        let mut candidate = model.clone();
        match candidate.delete_member(id) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, trf!("Delete member M{}", "删除构件 M{}", id.0));
                    app.clear_selection();
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::info(trf!(
                            "Deleted member M{}",
                            "已删除构件 M{}",
                            id.0
                        )));
                }
            }
            Err(e) => app
                .messages
                .push(viewport_poc::app_state::AppMessage::error(e.message())),
        }
    }
}

// ──── Selection: loads (Load module) ————————————————————————————————————————————————————————————————————————————
impl ViewportApp {
    ///Add a new load case (undoable engineering edit) and view it.
    pub(crate) fn add_load_case(&mut self, name: &str) -> Result<LoadCaseId, String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        match candidate.add_load_case(name) {
            Ok(id) => {
                self.commit_edit(
                    candidate,
                    trf!("Add load case {name}", "添加荷载工况 {name}"),
                );
                Ok(id)
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Delete a load case and its loads (undoable engineering edit).
    pub(crate) fn delete_load_case(&mut self, id: LoadCaseId) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let name = model
            .load_case(id)
            .map(|c| c.name.clone())
            .unwrap_or_else(|| format!("#{}", id.0));
        let mut candidate = model.clone();
        match candidate.delete_load_case(id) {
            Ok(()) => {
                self.commit_edit(
                    candidate,
                    trf!("Delete load case {name}", "删除荷载工况 {name}"),
                );
                Ok(())
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Toggle a load case's self-weight option (undoable engineering edit).
    pub(crate) fn set_case_self_weight(&mut self, id: LoadCaseId, on: bool) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        match candidate.set_case_self_weight(id, on) {
            Ok(()) => {
                if candidate.revision() == model.revision() {
                    return Ok(());
                }
                self.commit_edit(candidate, "Toggle self weight");
                Ok(())
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Set a load case's self-weight factor + direction (L1, undoable).
    pub(crate) fn set_case_self_weight_params(
        &mut self,
        id: LoadCaseId,
        factor: f64,
        dir: [f64; 3],
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        match candidate.set_case_self_weight_params(id, factor, dir) {
            Ok(()) => {
                if candidate.revision() == model.revision() {
                    return Ok(());
                }
                self.commit_edit(candidate, "Self weight factor / direction");
                Ok(())
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Add a load combination (undoable engineering edit).
    pub(crate) fn add_load_combination(&mut self, name: &str) -> Result<LoadCaseId, String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        match candidate.add_load_combination(name) {
            Ok(id) => {
                self.commit_edit(
                    candidate,
                    trf!("Add load combination {name}", "添加荷载组合 {name}"),
                );
                Ok(id)
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Delete a load combination (undoable engineering edit).
    pub(crate) fn delete_load_combination(&mut self, id: LoadCaseId) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        match candidate.delete_load_combination(id) {
            Ok(()) => {
                self.commit_edit(candidate, "Delete load combination");
                Ok(())
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Apply the staged combination terms (and optional rename).
    pub(crate) fn apply_combination_terms(
        &mut self,
        id: LoadCaseId,
        name: Option<String>,
        terms: Vec<ComboTerm>,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        if let Some(name) = name {
            candidate
                .rename_load_combination(id, &name)
                .map_err(|e| e.message())?;
        }
        candidate
            .set_combination_terms(id, terms)
            .map_err(|e| e.message())?;
        if candidate.revision() == model.revision() {
            return Ok(());
        }
        self.commit_edit(candidate, "Edit load combination");
        Ok(())
    }
}

/// Load-case manager + load-combination editor (Load module). /// /// The active case drives every load editor in this panel (and the load /// symbols drawn in the viewport); combinations are staged in a buffer and /// applied explicitly, so an abandoned edit never silently changes results. /// /// All model reads are snapshotted into owned values first: the immediate- /// mode body below needs `&mut ViewportApp` for its handlers, so no borrow of ///`project.model` may stay live across them.
fn show_load_cases(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);

    // ── Snapshot ──
    let Some(model) = app.project.model.as_ref() else {
        ui.label(theme::header(tr("Load cases")));
        ui.label(egui::RichText::new(tr("No model loaded.")).color(text.help));
        return;
    };
    let active = model.active_case();
    let cases: Vec<(LoadCaseId, String, bool, f64, [f64; 3])> = model
        .load_cases()
        .iter()
        .map(|c| {
            (
                c.id,
                c.name.clone(),
                c.self_weight,
                c.self_weight_factor,
                c.self_weight_dir,
            )
        })
        .collect();
    let case_names: Vec<(LoadCaseId, String)> = model
        .load_cases()
        .iter()
        .map(|c| (c.id, c.name.clone()))
        .collect();
    let combos: Vec<(LoadCaseId, String, String)> = model
        .combinations()
        .iter()
        .map(|c| {
            let terms = c
                .terms
                .iter()
                .map(|t| {
                    let name = case_names
                        .iter()
                        .find(|(cid, _)| *cid == t.case)
                        .map(|(_, n)| n.clone())
                        .unwrap_or_else(|| format!("#{}", t.case.0));
                    format!("{:.3}{}", t.factor, name)
                })
                .collect::<Vec<_>>()
                .join(" + ");
            (c.id, c.name.clone(), terms)
        })
        .collect();
    let name_of = |id: LoadCaseId| -> String {
        case_names
            .iter()
            .find(|(cid, _)| *cid == id)
            .map(|(_, n)| n.clone())
            .unwrap_or_else(|| format!("#{}", id.0))
    };

    //Combination being edited: (name, staged terms from the model, dangling).
    let editing = app.editing_combination.and_then(|id| {
        model.combination(id).map(|c| {
            (
                c.name.clone(),
                c.terms
                    .iter()
                    .map(|t| (t.case, t.factor))
                    .collect::<Vec<_>>(),
                model.dangling_combination_cases(id),
            )
        })
    });

    // ──── Active case ——————————————————————————————————————————————————————————————————————————————————————————————————————
    ui.label(theme::header(tr("Load case")));
    for (id, name, sw, sw_factor, sw_dir) in &cases {
        ui.horizontal(|ui| {
            let selected = active == *id;
            if ui.selectable_label(selected, trs(name.as_str())).clicked()
                && !selected
                && let Some(m) = app.project.model.as_mut()
            {
                let _ = m.set_active_case(*id);
                app.rebuild_scene();
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let mut on = *sw;
                if ui.checkbox(&mut on, tr("Self weight")).changed()
                    && let Err(e) = app.set_case_self_weight(*id, on)
                {
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::error(e));
                }
            });
        });
        // L1: factor + direction of the active case (defaults
        // 1.0 / -Z, reset restores both).
        if active == *id && *sw {
            let (mut factor, mut dir) = (*sw_factor, *sw_dir);
            let mut changed = false;
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Factor"));
                changed |= ui
                    .add(egui::DragValue::new(&mut factor).speed(0.05))
                    .changed();
                ui.label(tr("Direction"));
                for v in &mut dir {
                    changed |= ui.add(egui::DragValue::new(v).speed(0.05)).changed();
                }
                let is_default = factor
                    == viewport_poc::edit_model::EditLoadCase::DEFAULT_SELF_WEIGHT_FACTOR
                    && dir == viewport_poc::edit_model::EditLoadCase::DEFAULT_SELF_WEIGHT_DIR;
                if ui
                    .add_enabled(!is_default, egui::Button::new(tr("Reset")).small())
                    .clicked()
                {
                    factor = viewport_poc::edit_model::EditLoadCase::DEFAULT_SELF_WEIGHT_FACTOR;
                    dir = viewport_poc::edit_model::EditLoadCase::DEFAULT_SELF_WEIGHT_DIR;
                    changed = true;
                }
            });
            if changed && let Err(e) = app.set_case_self_weight_params(*id, factor, dir) {
                app.messages
                    .push(viewport_poc::app_state::AppMessage::error(e));
            }
            ui.label(
                egui::RichText::new(tr(
                    "Self weight = factor x direction (default 1.0 x -Z); applies to members, plates and solids. Partial: cable weight uses the -Z component only.",
                ))
                .color(text.help)
                .small(),
            );
        }
    }

    // ──── Case management ——————————————————————————————————————————————————————————————————————————————————————————————
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut app.new_case_name)
                .hint_text(tr("New case name"))
                .desired_width(entry_width(ui)),
        );
        if ui.button(tr("Add")).clicked() {
            let name = app.new_case_name.clone();
            if let Err(e) = app.add_load_case(&name) {
                app.messages
                    .push(viewport_poc::app_state::AppMessage::error(e));
            } else {
                app.new_case_name.clear();
            }
        }
        if ui
            .add_enabled(cases.len() > 1, egui::Button::new(tr("Delete")))
            .on_disabled_hover_text(tr("A model must keep at least one load case"))
            .clicked()
            && let Err(e) = app.delete_load_case(active)
        {
            app.messages
                .push(viewport_poc::app_state::AppMessage::error(e));
        }
    });
    ui.separator();

    // ──── Load combinations ——————————————————————————————————————————————————————————————————————————————————————————
    ui.label(theme::header(tr("Load combinations")));
    if combos.is_empty() {
        ui.label(
            egui::RichText::new(tr("None \u{2014} combinations superpose load cases."))
                .color(text.help)
                .small(),
        );
    }
    for (id, name, terms) in &combos {
        let selected_combo = app.editing_combination == Some(*id);
        if ui
            .selectable_label(selected_combo, format!("{name}  [{terms}]"))
            .clicked()
            && !selected_combo
        {
            //  Selecting a (re)loads the staging buffer from the model, so an
            // abandoned edit never writes anything.
            app.editing_combination = Some(*id);
            app.combo_terms_buffer = terms_buffer_from_model(app, *id);
        }
    }
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut app.new_combo_name)
                .hint_text(tr("New combination name"))
                .desired_width(entry_width(ui)),
        );
        if ui.button(tr("Add")).clicked() {
            let name = app.new_combo_name.clone();
            if let Err(e) = app.add_load_combination(&name) {
                app.messages
                    .push(viewport_poc::app_state::AppMessage::error(e));
            } else {
                app.new_combo_name.clear();
                app.editing_combination = app
                    .project
                    .model
                    .as_ref()
                    .and_then(|m| m.combinations().last().map(|c| c.id));
                app.combo_terms_buffer.clear();
            }
        }
    });

    // ──── Combination editor ————————————————————————————————————————————————————————————————————————————————————————
    if let (Some(combo_id), Some((name, _, danglers))) = (app.editing_combination, editing.as_ref())
    {
        ui.separator();
        ui.label(theme::body(trf!("Terms of \u{201c}{name}\u{201d}", "“{name}”的组合项")).strong());
        let kind = app
            .project
            .model
            .as_ref()
            .map(|m| m.loads().combo_kind(combo_id.0))
            .unwrap_or_default();
        ui.horizontal(|ui| {
            ui.label(theme::small(trf!(
                "Type: {}",
                "类型：{}",
                viewport_poc::i18n::trs(kind.label())
            )));
            if ui
                .small_button(tr("Type / combination terms\u{2026}"))
                .clicked()
            {
                app.open_load_tool(crate::ui::nx::p5::LoadTool::ComboType);
            }
        });
        let mut remove_row = None;
        for (i, (case_id, factor)) in app.combo_terms_buffer.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt(format!("combo_term_case_{i}"))
                    .selected_text(trs(name_of(*case_id)))
                    .show_ui(ui, |ui| {
                        for (cid, cname) in &case_names {
                            if ui
                                .selectable_label(*case_id == *cid, trs(cname.as_str()))
                                .clicked()
                            {
                                *case_id = *cid;
                            }
                        }
                    });
                ui.add(egui::DragValue::new(factor).speed(0.05).range(-99.0..=99.0));
                if ui.button("\u{2716}").clicked() {
                    remove_row = Some(i);
                }
            });
        }
        if let Some(i) = remove_row {
            app.combo_terms_buffer.remove(i);
        }
        ui.horizontal(|ui| {
            if ui.button(tr("Add term")).clicked() {
                let first = case_names
                    .first()
                    .map(|(id, _)| (*id, 1.0))
                    .unwrap_or((LoadCaseId(0), 1.0));
                app.combo_terms_buffer.push(first);
            }
            let terms: Vec<ComboTerm> = app
                .combo_terms_buffer
                .iter()
                .map(|(case, factor)| ComboTerm {
                    case: *case,
                    factor: *factor,
                })
                .collect();
            if ui.button(tr("Apply")).clicked()
                && let Err(e) = app.apply_combination_terms(combo_id, None, terms)
            {
                app.messages
                    .push(viewport_poc::app_state::AppMessage::error(e));
            }
            if ui.button(tr("Delete")).clicked() {
                if let Err(e) = app.delete_load_combination(combo_id) {
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::error(e));
                }
                app.editing_combination = None;
                app.combo_terms_buffer.clear();
            }
        });
        if !danglers.is_empty() {
            let ids: Vec<String> = danglers.iter().map(|d| format!("#{}", d.0)).collect();
            ui.label(
                egui::RichText::new(trf!(
                    "Missing load case(s): {} \u{2014} fix or remove the term(s) to solve.",
                    "缺少荷载工况：{} — 请修正或删除相应组合项后再求解。",
                    ids.join(", ")
                ))
                .color(text.error),
            );
        }
    }
}

/// Staged term buffer for the currently-edited combination, read from the ///model (an empty vec when the combination has no terms yet).
fn terms_buffer_from_model(app: &ViewportApp, id: LoadCaseId) -> Vec<(LoadCaseId, f64)> {
    app.project
        .model
        .as_ref()
        .and_then(|m| m.combination(id))
        .map(|c| c.terms.iter().map(|t| (t.case, t.factor)).collect())
        .unwrap_or_default()
}
fn show_selection_loads(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let set = app.selected.clone();
    show_load_cases(app, ui);
    ui.separator();
    egui::CollapsingHeader::new(tr("Selection"))
        .default_open(true)
        .show(ui, |ui| match set.single() {
            Some(SelectionState::Node(id)) => {
                ui.strong(trf!("Node N{}", "节点 N{}", id.0));
                show_node_loads(app, ui, id);
            }
            Some(SelectionState::Member(id)) => {
                ui.strong(trf!("Member M{}", "构件 M{}", id.0));
                show_member_loads(app, ui, id);
            }
            Some(SelectionState::Plate(id)) => {
                ui.strong(trf!("Plate P{}", "板单元 P{}", id.0));
                if ui.button(tr("Pressure loads…")).clicked() {
                    app.open_plate_pressure_for(&[id.0]);
                }
            }
            Some(SelectionState::Solid(id)) => {
                ui.strong(trf!("Solid S{}", "实体单元 S{}", id.0));
                ui.label(tr("Face pressure loads are edited in the solid dialogs."));
            }
            _ if set.is_empty() => {
                ui.label(tr("Nothing selected. Click a node, member or plate."));
            }
            _ => {
                ui.strong(trf!("{} entities selected", "已选择 {} 个对象", set.len()));
                ui.label(trf!(
                    "{} node(s), {} member(s), {} plate(s)",
                    "{} 个节点，{} 个构件，{} 个板单元",
                    set.node_count(),
                    set.member_count(),
                    set.plate_count()
                ));
                if set.solid_count() > 0 {
                    ui.label(trf!("{} solid(s)", "{} 个实体单元", set.solid_count()));
                }
                ui.label(
                    egui::RichText::new(tr("Select a single entity to edit its load."))
                        .color(text.help),
                );
            }
        });
}
fn show_node_loads(app: &mut ViewportApp, ui: &mut egui::Ui, id: viewport_poc::edit_model::NodeId) {
    let units = app.display_units();
    ui.separator();
    super::nx::p2::nodal_load_heading(app, ui);
    let mut load_changed = false;
    let mut new_load = NodalLoadSpec::zero();
    let mut has_load = false;
    let mut clear_load_clicked = false;
    if let Some(model) = app.project.model.as_ref()
        && let Some(spec) = model.nodal_load(id)
    {
        new_load = *spec;
        has_load = true;
    }
    ui.label(trf!(
        "Current: {}",
        "当前：{}",
        if has_load {
            if new_load.is_zero() {
                "zero load"
            } else {
                "nonzero load"
            }
        } else {
            "no load"
        }
    ));
    egui::Grid::new("nodal_load_grid")
        .num_columns(2)
        .spacing([8.0, 3.0])
        .show(ui, |ui| {
            ui.strong(trs(units.header(tr("Force"), Quantity::Force)));
            ui.strong(trs(units.header(tr("Moment"), Quantity::Moment)));
            ui.end_row();
            ui.label("x:");
            let r = ui.add(
                unit_drag(&mut new_load.fx, units, Quantity::Force)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.changed() {
                load_changed = true;
            }
            ui.label("x:");
            let r = ui.add(
                unit_drag(&mut new_load.mx, units, Quantity::Moment)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.changed() {
                load_changed = true;
            }
            ui.end_row();
            ui.label("y:");
            let r = ui.add(
                unit_drag(&mut new_load.fy, units, Quantity::Force)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.changed() {
                load_changed = true;
            }
            ui.label("y:");
            let r = ui.add(
                unit_drag(&mut new_load.my, units, Quantity::Moment)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.changed() {
                load_changed = true;
            }
            ui.end_row();
            ui.label("z:");
            let r = ui.add(
                unit_drag(&mut new_load.fz, units, Quantity::Force)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.changed() {
                load_changed = true;
            }
            ui.label("z:");
            let r = ui.add(
                unit_drag(&mut new_load.mz, units, Quantity::Moment)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.changed() {
                load_changed = true;
            }
            ui.end_row();
        });
    ui.horizontal(|ui| {
        if has_load && ui.button(tr("Clear load")).clicked() {
            clear_load_clicked = true;
        }
    });
    if clear_load_clicked {
        if let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match candidate.clear_nodal_load(id) {
                Ok(()) => {
                    if candidate.revision() != model.revision() {
                        app.commit_edit(candidate, trf!("Clear load N{}", "清除荷载 N{}", id.0));
                        app.messages
                            .push(viewport_poc::app_state::AppMessage::info(trf!(
                                "Cleared load at node N{}",
                                "已清除节点 N{} 的荷载",
                                id.0
                            )));
                    }
                }
                Err(e) => app
                    .messages
                    .push(viewport_poc::app_state::AppMessage::error(e.message())),
            }
        }
    } else if load_changed && let Some(model) = app.project.model.as_ref() {
        let mut candidate = model.clone();
        match candidate.set_nodal_load(id, new_load) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, trf!("Load N{}", "荷载 N{}", id.0));
                }
            }
            Err(e) => app
                .messages
                .push(viewport_poc::app_state::AppMessage::error(e.message())),
        }
    }
}
fn show_member_loads(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    id: viewport_poc::edit_model::MemberId,
) {
    let units = app.display_units();
    app.sync_member_edit_buffer(id);

    // ──── Distributed load editing ————
    ui.collapsing(tr("Distributed Load (local)"), |ui| {
        ui.label(trf!(
            "Uniform load in local coordinates ({}):",
            "局部坐标系下的均布荷载 ({})：",
            units.label(Quantity::ForcePerLength)
        ));
        egui::Grid::new("member_load_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label(tr("qx (axial):"));
                ui.add(
                    unit_drag(
                        &mut app.member_edit.load_qx,
                        units,
                        Quantity::ForcePerLength,
                    )
                    .speed(100.0)
                    .range(-1e8..=1e8),
                );
                ui.end_row();
                ui.label(tr("qy (transverse):"));
                ui.add(
                    unit_drag(
                        &mut app.member_edit.load_qy,
                        units,
                        Quantity::ForcePerLength,
                    )
                    .speed(100.0)
                    .range(-1e8..=1e8),
                );
                ui.end_row();
                ui.label(tr("qz (transverse):"));
                ui.add(
                    unit_drag(
                        &mut app.member_edit.load_qz,
                        units,
                        Quantity::ForcePerLength,
                    )
                    .speed(100.0)
                    .range(-1e8..=1e8),
                );
                ui.end_row();
            });
        if ui.button(tr("Clear Load")).clicked() {
            app.member_edit.load_qx = 0.0;
            app.member_edit.load_qy = 0.0;
            app.member_edit.load_qz = 0.0;
        }
    });

    // ──── Point load editing ————
    ui.collapsing(tr("Point Loads (local)"), |ui| {
        ui.label(trf!(
            "Concentrated forces in local coordinates ({}):",
            "局部坐标系下的集中力 ({})：",
            units.label(Quantity::Force)
        ));
        let mut remove_idx = None;
        let mut add_new = false;
        for (i, pl) in app.member_edit.point_loads.iter_mut().enumerate() {
            ui.group(|ui| {
                egui::Grid::new(format!("point_load_grid_{i}"))
                    .num_columns(2)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label(tr("xi (position):"));
                        ui.add(
                            egui::DragValue::new(&mut pl.xi)
                                .speed(0.05)
                                .range(0.0..=1.0)
                                .fixed_decimals(2),
                        );
                        ui.end_row();
                        ui.label(tr("fx (axial):"));
                        ui.add(
                            unit_drag(&mut pl.fx, units, Quantity::Force)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                        ui.label(tr("fy (transverse):"));
                        ui.add(
                            unit_drag(&mut pl.fy, units, Quantity::Force)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                        ui.label(tr("fz (transverse):"));
                        ui.add(
                            unit_drag(&mut pl.fz, units, Quantity::Force)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                    });
                if ui.button(tr("Delete")).clicked() {
                    remove_idx = Some(i);
                }
            });
        }
        if ui.button(tr("Add Point Load")).clicked() {
            add_new = true;
        }
        if ui.button(tr("Clear All")).clicked() {
            app.member_edit.point_loads.clear();
        }
        if add_new {
            app.member_edit
                .point_loads
                .push(MemberPointLoad3D::new(0.5, 0.0, 0.0, -1000.0));
        }
        if let Some(i) = remove_idx {
            app.member_edit.point_loads.remove(i);
        }
    });
    ui.horizontal(|ui| {
        if ui.button(tr("Apply Changes")).clicked() {
            app.apply_member_edit(id);
        }
        if ui.button(tr("Reset")).clicked() {
            app.reset_member_edit(id);
        }
    });
}

// ──── Selection: read-only results (Results module) ——————————————————————————————————————————————
fn show_selection_results(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);

    // Read-only member results need a single member; with a multi-selection we
    // simply show nothing here (the detail lives on the primary member via the
    // viewport's end-force / local-axis overlays).
    let Some(SelectionState::Member(id)) = app.selected.single() else {
        return;
    };
    egui::CollapsingHeader::new(trf!("Member M{} results", "构件 M{} 结果", id.0))
        .default_open(true)
        .show(ui, |ui| {
            let Some(s) = &app.scene else {
                return;
            };
            let Some(idx) = s.member_index(id) else {
                return;
            };
            let Some(r) = app.analysis_result() else {
                ui.label(
                    egui::RichText::new(tr("(no current result \u{2014} solve first)"))
                        .color(text.stale),
                );
                return;
            };
            if let Ok(f) = r.member_end_forces(idx) {
                ui.label(tr("Local end forces:"));

                //  The 4-column force table is intentionally wider than a
                // narrow panel; scroll it rather than let it pin the panel open.
                egui::ScrollArea::horizontal()
                    .id_salt("member_end_forces_local")
                    .show(ui, |ui| {
                        forces_grid(ui, "local", f, app.display_units());
                    });
            }
            if let Ok(f) = r.member_end_forces_global(idx) {
                ui.label(tr("Global end forces:"));
                egui::ScrollArea::horizontal()
                    .id_salt("member_end_forces_global")
                    .show(ui, |ui| {
                        forces_grid(ui, "global", &f, app.display_units());
                    });
            }
            if let Ok((x, y, z)) = r.member_local_axes(idx) {
                ui.label(tr("Local axes (in global coords):"));
                ui.label(format!("  x = ({:.4}, {:.4}, {:.4})", x[0], x[1], x[2]));
                ui.label(format!("  y = ({:.4}, {:.4}, {:.4})", y[0], y[1], y[2]));
                ui.label(format!("  z = ({:.4}, {:.4}, {:.4})", z[0], z[1], z[2]));
            }
        });
}

// ──── Camera ————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————
fn show_camera_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    egui::CollapsingHeader::new(tr("Camera"))
        .default_open(false)
        .show(ui, |ui| {
            ui.label(trf!(
                "Target: ({:.2}, {:.2}, {:.2})",
                "目标点：({:.2}, {:.2}, {:.2})",
                app.camera.target[0],
                app.camera.target[1],
                app.camera.target[2]
            ));
            ui.label(trf!(
                "Distance: {:.2} m",
                "距离：{:.2} m",
                app.camera.distance
            ));
            ui.label(trf!(
                "Azimuth: {:.1}\u{00b0}",
                "方位角：{:.1}°",
                app.camera.azimuth.to_degrees()
            ));
            ui.label(trf!(
                "Elevation: {:.1}\u{00b0}",
                "仰角：{:.1}°",
                app.camera.elevation.to_degrees()
            ));
            ui.label(trf!(
                "Projection: {}",
                "投影：{}",
                trs(if app.camera.ortho {
                    "Orthographic"
                } else {
                    "Perspective"
                })
            ));
            ui.label(trf!(
                "FOV: {:.1}\u{00b0}",
                "视场角：{:.1}°",
                app.camera.fov.to_degrees()
            ));
            if ui.button(tr("Reset view")).clicked() {
                app.camera.reset();
            }
        });
}
#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::{EditModel, NodeId};
    use viewport_poc::persistence;
    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        )
    }

    /// An app holding one 4 m beam; returns `(app, node)`.
    fn beam_app() -> (ViewportApp, NodeId) {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        (app, a)
    }
    #[test]
    fn mode_labels_default_and_icons() {
        assert_eq!(RightPanelMode::ALL.len(), 3);
        let labels: Vec<&str> = RightPanelMode::ALL.iter().map(|m| m.label()).collect();
        assert_eq!(labels, vec!["Inspector", "Agent", "Outline"]);
        assert_eq!(RightPanelMode::default(), RightPanelMode::Inspector);
        for mode in RightPanelMode::ALL {
            let _ = mode.icon();
        }
    }

    /// The persisted index round-trips for every mode, and an unset or     ///out-of-range value falls back to the default mode (Phase 159-D).
    #[test]
    fn mode_index_round_trips_and_tolerates_bad_values() {
        for mode in RightPanelMode::ALL {
            assert_eq!(RightPanelMode::from_index(Some(mode.index())), mode);
        }
        assert_eq!(RightPanelMode::from_index(None), RightPanelMode::Inspector);
        assert_eq!(
            RightPanelMode::from_index(Some(9)),
            RightPanelMode::Inspector
        );
    }

    /// Switching the right-panel mode must preserve the current selection and     ///never mutate the model (Phase 159-B, B4).
    #[test]
    fn switching_mode_preserves_selection_and_model() {
        let (mut app, a) = beam_app();
        app.select_only(SelectionState::Node(a));
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        for mode in RightPanelMode::ALL {
            app.set_right_panel_mode(mode);
            assert_eq!(app.right_panel_mode, mode);
            assert_eq!(
                app.selected.primary(),
                SelectionState::Node(a),
                "switching to {mode:?} must keep the selection"
            );
            assert_eq!(
                app.project.model.as_ref().unwrap().fingerprint(),
                fingerprint,
                "switching to {mode:?} must not touch the model"
            );
        }
    }

    /// Drawing each mode headlessly must not panic and must leave the     ///selection intact.
    #[test]
    fn all_modes_draw_headlessly() {
        let (mut app, a) = beam_app();
        app.select_only(SelectionState::Node(a));
        let ctx = egui::Context::default();
        for mode in RightPanelMode::ALL {
            app.set_right_panel_mode(mode);
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::pos2(0.0, 0.0),
                    egui::vec2(1000.0, 700.0),
                )),
                ..Default::default()
            };
            crate::ui::discard_output(ctx.run_ui(input, |root| {
                show_inspector(&mut app, root);
            }));
        }
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
    }

    // ──── Load-case manager (app-level helpers) ————————————————————————————————————————————————————
    #[test]
    fn add_load_case_commits_and_becomes_active() {
        let (mut app, _) = beam_app();
        let before = app.project.model.as_ref().unwrap().revision();
        let id = app.add_load_case("LL").unwrap();
        let m = app.project.model.as_ref().unwrap();
        assert_eq!(m.n_load_cases(), 2);
        assert_eq!(m.active_case(), id);
        assert!(
            m.revision() > before,
            "an engineering edit must bump the revision"
        );

        //Undo restores the single-case model.
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().n_load_cases(), 1);
    }
    #[test]
    fn add_load_case_rejects_empty_name_without_editing() {
        let (mut app, _) = beam_app();
        assert!(app.add_load_case("  ").is_err());
        assert_eq!(app.project.model.as_ref().unwrap().n_load_cases(), 1);
    }
    #[test]
    fn delete_load_case_refuses_the_last_one() {
        let (mut app, _) = beam_app();
        let err = app.delete_load_case(LoadCaseId(0)).unwrap_err();
        assert!(err.contains("at least one"));
        assert_eq!(app.project.model.as_ref().unwrap().n_load_cases(), 1);
    }
    #[test]
    fn set_case_self_weight_commits_an_undoable_edit() {
        let (mut app, _) = beam_app();
        app.set_case_self_weight(LoadCaseId(0), true).unwrap();
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .load_case(LoadCaseId(0))
                .unwrap()
                .self_weight
        );
        app.do_undo();
        assert!(
            !app.project
                .model
                .as_ref()
                .unwrap()
                .load_case(LoadCaseId(0))
                .unwrap()
                .self_weight
        );
    }
    #[test]
    fn switching_the_active_case_is_view_state() {
        let (mut app, _) = beam_app();
        let ll = app.add_load_case("LL").unwrap();
        if let Some(m) = app.project.model.as_mut() {
            m.set_active_case(LoadCaseId(0)).unwrap();
        }
        let revision = app.project.model.as_ref().unwrap().revision();
        if let Some(m) = app.project.model.as_mut() {
            m.set_active_case(ll).unwrap();
        }
        assert_eq!(
            app.project.model.as_ref().unwrap().revision(),
            revision,
            "switching the active case must not dirty the results"
        );
        assert_eq!(app.project.model.as_ref().unwrap().active_case(), ll);
    }
    #[test]
    fn combination_terms_apply_and_delete() {
        let (mut app, _) = beam_app();
        let ll = app.add_load_case("LL").unwrap();
        let combo = app.add_load_combination("1.4LL").unwrap();
        app.apply_combination_terms(
            combo,
            None,
            vec![ComboTerm {
                case: ll,
                factor: 1.4,
            }],
        )
        .unwrap();
        let m = app.project.model.as_ref().unwrap();
        let terms = &m.combination(combo).unwrap().terms;
        assert_eq!(terms.len(), 1);
        assert_eq!(terms[0].factor, 1.4);
        app.delete_load_combination(combo).unwrap();
        assert_eq!(app.project.model.as_ref().unwrap().n_combinations(), 0);

        //The referenced case survives its combination's deletion.
        assert!(app.project.model.as_ref().unwrap().load_case(ll).is_some());
    }
    #[test]
    fn applying_combination_terms_names_the_missing_case() {
        let (mut app, _) = beam_app();
        let combo = app.add_load_combination("Bad").unwrap();
        let err = app
            .apply_combination_terms(
                combo,
                None,
                vec![ComboTerm {
                    case: LoadCaseId(42),
                    factor: 1.0,
                }],
            )
            .unwrap_err();
        assert!(err.contains("#42"), "error should name the case: {err}");
        assert_eq!(app.project.model.as_ref().unwrap().n_combinations(), 1);
    }

    // ── Member end releases (inspector surface) ──

    /// Drawing the Model module with a member selected exercises the End
    /// Releases panel; toggling a release then goes through the shared,
    /// undoable edit path.
    #[test]
    fn end_release_panel_draws_and_edits_the_model() {
        use viewport_poc::edit_model::{MemberId, SupportSpec};
        let (mut app, _) = beam_app();
        let a = app.project.model.as_ref().unwrap().nodes()[0].id;
        {
            let m = app.project.model.as_mut().unwrap();
            m.set_support(a, SupportSpec::fixed()).unwrap();
        }
        let mid = app.project.model.as_ref().unwrap().members()[0].id;
        app.select_only(SelectionState::Member(mid));
        app.module = WorkModule::Model;
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 700.0),
            )),
            ..Default::default()
        };
        crate::ui::discard_output(ctx.run_ui(input, |root| {
            show_inspector(&mut app, root);
        }));

        //Drawing the panel must not mutate the model.
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        //Apply a release the way the panel does (clone + commit + undo).
        let releases = [false, false, false, true, true, true];
        {
            let model = app.project.model.as_ref().unwrap();
            let mut candidate = model.clone();
            candidate.set_member_releases(mid, releases).unwrap();
            app.commit_edit(candidate, "Releases M0");
        }
        assert_eq!(
            app.project.model.as_ref().unwrap().member_releases(mid),
            Some(releases)
        );
        assert_ne!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint
        );
        app.do_undo();
        assert_eq!(
            app.project.model.as_ref().unwrap().member_releases(mid),
            Some([false; 6])
        );
    }
}
