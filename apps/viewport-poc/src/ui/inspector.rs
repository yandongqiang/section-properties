//! Right-hand panel: Inspector | Agent | Outline (Phase 159-B). //! //! A compact mode switcher at the top selects one of three modes: //! //! * **Inspector** —— the context-sensitive property editing, selected by the //!   active [`WorkModule`](super::module::WorkModule).  The entity-editing code //!   was split out of the former monolithic `show_selection_section` so that //!   geometry/support editing (Model) and load editing (Load) can live on //!   separate tabs while sharing the same handlers. //! * **Agent** —— an honest, disconnected placeholder for a future assistant. //!   It never fakes a connection and never mutates the model. //! * **Outline** —— a compact read-only summary of the model, built from the //!   existing model data. //! //! Switching modes is pure view state: it never touches the model, the //!selection or the analysis.
use super::commands::Command;
use super::icons::{self, IconFn};
use super::layout;
use super::module::WorkModule;
use super::theme::{self, TextPalette};
use super::{fmt, forces_grid};
use crate::{AnimationMode, ViewportApp};
use egui;
use structural_analysis::Dof3D;
use viewport_poc::app_state::{
    ActiveResult, AnalysisKind, AnalysisStatus, DEFAULT_N_MODES, EnvelopeQuantity, ModelSummary,
    ResultsSummary, SolverBackend, SpectralAxis, SpectralCombination, SpectrumPreset,
};
use structural_analysis::PushoverLoadPattern;
use viewport_poc::auto_combo;
use viewport_poc::display::{ContourQuantity, ResultViewMode};
use viewport_poc::edit_model::{
    CombinationKind, ComboTerm, EditModel, EnvelopeSourceRef, LoadCaseId, MemberPointLoad3D,
    NodalLoadSpec, SupportSpec,
};
use viewport_poc::i18n::t;
use viewport_poc::selection::{SelectionSet, SelectionState};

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

///Smallest the inspector may be dragged.  Keeps the resize handle grabbable.
const INSPECTOR_MIN_WIDTH: f32 = 200.0;

///Ceiling for the default inspector width (points).
const INSPECTOR_DEFAULT_MAX: f32 = 360.0;

///Floor for the default inspector width (points).
const INSPECTOR_DEFAULT_MIN: f32 = 280.0;

///Default inspector width as a fraction of the window width.
const INSPECTOR_DEFAULT_FRACTION: f32 = 0.25;

/// The inspector may never exceed this fraction of the window width, so it can ///never swallow the viewport.
const INSPECTOR_MAX_FRACTION: f32 = 0.45;

/// Desired width for a compact single-line entry field. /// /// A `TextEdit` defaults to a fixed `ui.spacing().text_edit_width` of 280 px; /// several of those side-by-side in a non-wrapping row would impose a minimum /// width far larger than [`INSPECTOR_MIN_WIDTH`], pinning the resizable panel /// open.  Sizing the fields from the current row width instead keeps the row ///narrower than the panel's own minimum.
fn entry_width(ui: &egui::Ui) -> f32 {
    (ui.available_width() * 0.30).clamp(48.0, 110.0)
}

/// Draw the right panel (Inspector / Agent / Outline) for the active mode. /// /// The panel is resizable within a bounded width range (a small fraction of the /// window by default, hard-capped so it can never swallow the viewport) and can /// be collapsed entirely —— when collapsed its panel is not created at all, so ///the central viewport reclaims the space with no residual gap.
pub fn show_inspector(app: &mut ViewportApp, ctx: &egui::Context) {
    if app.inspector_collapsed {
        return;
    }
    let window_w = ctx.screen_rect().width();
    let max_w = (window_w * INSPECTOR_MAX_FRACTION).max(INSPECTOR_DEFAULT_MAX);

    //  Phase P7-3 C2: a persisted layout preset overrides the window-fraction
    // default width (egui still clamps it into the panel's allowed range).
    let default_w = layout::restored_inspector_width(ctx).unwrap_or_else(|| {
        (window_w * INSPECTOR_DEFAULT_FRACTION).clamp(INSPECTOR_DEFAULT_MIN, INSPECTOR_DEFAULT_MAX)
    });
    egui::SidePanel::right("inspector")
        .resizable(true)
        .min_width(INSPECTOR_MIN_WIDTH)
        .max_width(max_w)
        .default_width(default_w)
        .show(ctx, |ui| {
            // ──── Header row: mode switcher (compact segmented control) ——————
            ui.horizontal(|ui| {
                ui.set_min_height(theme::ROW_HEIGHT);
                ui.spacing_mut().item_spacing.x = 2.0;
                for mode in RightPanelMode::ALL {
                    let selected = app.right_panel_mode == mode;
                    if icons::icon_text_button(ui, mode.icon(), mode.label(), selected, true)
                        .clicked()
                    {
                        app.set_right_panel_mode(mode);
                    }
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .button("\u{25b6} Hide")
                        .on_hover_text("Hide the right panel (Ctrl+I)")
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
                ui.max_rect().width() + (margin.left + margin.right),
            );
        });
}

/// Inspector mode: the module-dependent property editing.
///
/// MIDAS Gen's module order maps onto the inspector panels; the newly
/// positioned modules reuse the existing bodies:
///
/// * **Model** — node / element geometry editing (was the old Model module).
/// * **Properties** — materials and sections (was the old Section module).
/// * **Load** — loads, load cases and combinations.
/// * **Analysis / Results** — solve controls / result display.
/// * **Table** — the numeric result tables (shared with the dock body).
/// * **Tools** — the section property calculator.
/// * **File / View / Boundary / Design** — routed to their bodies or the
///   honest placeholder.
fn show_module_inspector(app: &mut ViewportApp, ui: &mut egui::Ui) {
    match app.module {
        WorkModule::Model => {
            ui.label(theme::header(match app.lang {
                viewport_poc::i18n::Lang::Zh => "几何：节点 / 单元",
                viewport_poc::i18n::Lang::En => "Geometry: Nodes / Elements",
            }));
            show_add_section(app, ui);
            show_selection_geometry(app, ui);
        }
        WorkModule::Properties => super::section::show_section_module(app, ui),
        WorkModule::Boundary => {
            // The 边界 module is the *single* Boundary entry (the former
            // duplicate top-bar "Boundary" dropdown was merged into it): its
            // quick-adds open here, and the selection's boundary body follows.
            show_boundary_quick_adds(app, ui);
            show_selection_geometry(app, ui);
        }
        WorkModule::Load => show_selection_loads(app, ui),
        WorkModule::Analysis => show_analysis_section(app, ui),
        WorkModule::Results => {
            show_display_section(app, ui);
            show_selection_results(app, ui);
        }
        WorkModule::File => show_file_module(app, ui),
        WorkModule::View => show_view_module(app, ui),
        WorkModule::Table => show_table_module(app, ui),
        WorkModule::Tools => super::tools::show_property_calculator(app, ui),
        WorkModule::Design => show_design_pointer(app, ui),
    }
    ui.separator();
    show_camera_section(app, ui);
    show_named_selections(app, ui);
}

/// Named selection groups panel (P16a).
///
/// Lists the user-saved selection groups with Apply / Delete buttons.
fn show_named_selections(app: &mut ViewportApp, ui: &mut egui::Ui) {
    if app.named_selections.is_empty() {
        return;
    }
    ui.separator();
    ui.label(theme::header(match app.lang {
        viewport_poc::i18n::Lang::Zh => "命名选择集",
        viewport_poc::i18n::Lang::En => "Named Selection Groups",
    }));
    let mut delete_idx: Option<usize> = None;
    let mut restore_idx: Option<usize> = None;
    for (i, (name, set)) in app.named_selections.iter().enumerate() {
        ui.horizontal(|ui| {
            let count = set.len();
            ui.label(format!("\u{25b8} {name} ({count})"));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("\u{2715}").on_hover_text("Delete group").clicked() {
                    delete_idx = Some(i);
                }
                if ui.button("Apply").on_hover_text("Restore this selection").clicked() {
                    restore_idx = Some(i);
                }
            });
        });
    }
    if let Some(idx) = restore_idx {
        app.restore_named_selection(idx);
    }
    if let Some(idx) = delete_idx {
        app.delete_named_selection(idx);
    }
}

/// Boundary module quick-adds: Support / Nodal Load / Member Load.
///
/// These are the three actions that used to hang off the redundant top-bar
/// "Boundary" dropdown; they now live in the 边界 module body.  The labels,
/// tooltips and command order come from the single
/// [`boundary_quick_adds`](super::menu::boundary_quick_adds) helper, and every
/// click goes through the shared enablement + dispatch path
/// ([`ViewportApp::command_is_enabled`] / [`ViewportApp::execute_command`]) so
/// there is no second execution route.
fn show_boundary_quick_adds(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.label(theme::header(t(app.lang, "module.boundary")));
    let mut any_disabled = false;
    for (cmd, label, hint) in super::menu::boundary_quick_adds() {
        let enabled = app.command_is_enabled(cmd);
        if !enabled {
            any_disabled = true;
        }
        if ui
            .add_enabled(enabled, egui::Button::new(label))
            .on_hover_text(hint)
            .clicked()
        {
            app.execute_command(cmd, ui.ctx());
        }
    }
    if any_disabled && app.selection == viewport_poc::selection::SelectionState::None {
        ui.label(
            theme::small(t(app.lang, "hint.select_node_first"))
                .color(TextPalette::for_theme(app.dark_mode).help),
        );
    }
}

/// File module (文件): project-level operations.
///
/// The project buttons already exist in the left panel's "Project file"
/// section; this module shows the same actions in the inspector plus the
/// import/export family, so the File taskbar entry leads somewhere real.
fn show_file_module(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let lang = app.lang;
    ui.label(theme::header(t(lang, "menu.file")));
    ui.horizontal(|ui| {
        if ui.button(t(lang, "btn.save")).clicked() {
            app.do_save();
        }
        if ui.button(t(lang, "btn.save_as")).clicked() {
            app.do_save_as();
        }
        if ui.button(t(lang, "btn.open")).clicked() {
            app.request_open();
        }
    });
    ui.horizontal(|ui| {
        if ui.button(t(lang, "btn.save_img")).clicked() {
            app.execute_command(super::commands::Command::Screenshot, ui.ctx());
        }
    });
    if let Some(path) = app.project_path.as_ref() {
        ui.label(
            theme::small(format!("{}", path.display()))
                .color(TextPalette::for_theme(app.dark_mode).help),
        );
    }
}

/// View module (视图): panel / theme / renderer toggles.
///
/// The individual toggles live in the top bar and the toolbar; this module
/// groups them in the inspector for the View taskbar entry.
fn show_view_module(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let lang = app.lang;
    ui.label(theme::header(t(lang, "menu.view")));
    let mut project = !app.left_panel_collapsed;
    if ui
        .checkbox(&mut project, t(lang, "panel.project"))
        .changed()
    {
        app.left_panel_collapsed = !project;
    }
    let mut dock = !app.bottom_dock_collapsed;
    if ui.checkbox(&mut dock, t(lang, "panel.output")).changed() {
        app.bottom_dock_collapsed = !dock;
    }
    let mut inspector = !app.inspector_collapsed;
    if ui
        .checkbox(&mut inspector, t(lang, "panel.right"))
        .changed()
    {
        app.inspector_collapsed = !inspector;
    }
}

/// Table module: the numeric result tables (same body as the dock's Results
/// tab — one source, two surfaces).
fn show_table_module(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let lang = app.lang;
    ui.label(theme::header(t(lang, "tab.results")));
    if app.project.model.as_ref().is_none() {
        ui.label(egui::RichText::new(t(lang, "status.no_model")).color(text.help));
        return;
    }
    if app.analysis_result().is_none() {
        ui.label(
            egui::RichText::new(match lang {
                viewport_poc::i18n::Lang::Zh => "无当前结果 — 请先运行分析",
                viewport_poc::i18n::Lang::En => "No current result — run the analysis first",
            })
            .color(text.stale),
        );
        return;
    }
    // Reuse the dock's table body via the workspace module.
    super::workspace::results_view(app, ui);
}

// ──── Agent (reserved, honestly disconnected) ——————————————————————————————————————————————————————————  /// Agent mode: a clearly-labelled, non-functional placeholder. /// /// There is deliberately **no** LLM / HTTP / fake behaviour here: the status /// is "Not connected", the input and command-preview region are disabled, and ///the note forwards the user to the (already real) command layer.
fn show_agent_placeholder(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.label(theme::header("Agent"));
    ui.horizontal(|ui| {
        ui.label(
            theme::body("\u{25cf} Not connected")
                .color(text.stale)
                .strong(),
        );
    });
    ui.label(
        theme::body("This surface reserves the AI-assistant panel. No model is connected.")
            .color(text.help),
    );
    ui.separator();

    //Disabled input + command-preview region (non-interactive by design).
    ui.add_enabled_ui(false, |ui| {
        let mut prompt = String::new();
        ui.add(
            egui::TextEdit::singleline(&mut prompt)
                .hint_text("Ask the agent to modify the model\u{2026}")
                .desired_width(ui.available_width()),
        );
        ui.add_space(6.0);
        ui.label(theme::small("Command preview"));
        let mut preview = String::new();
        ui.add(
            egui::TextEdit::singleline(&mut preview)
                .hint_text("no command")
                .desired_width(ui.available_width()),
        );
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            let _ = ui.button("Run");
            let _ = ui.button("Cancel");
        });
    });
    ui.separator();
    ui.label(         theme::small(             "When implemented, AI commands will be dispatched through the same command layer as the palette and menus (Ctrl+Shift+P) \u{2014} never by editing the model directly.",         )         .color(text.help),     );
}

// ──── Outline (compact read-only summary) ——————————————————————————————————————————————————————————————————  ///Outline mode: model counts, groups and the selected entity path.
fn show_outline(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.label(theme::header("Outline"));
    let Some(model) = app.project.model.as_ref() else {
        ui.label(egui::RichText::new("No model loaded").color(text.help));
        return;
    };
    let summary = ModelSummary::from_model(model);
    ui.label(theme::body("Model").strong());
    ui.label(format!("Nodes ({})", summary.n_nodes));
    ui.label(format!("Members ({})", summary.n_members));
    ui.label(format!("Supports ({})", summary.n_supports));
    ui.label(format!(
        "Loads ({})",
        summary.n_nodal_loads + summary.n_member_loads
    ));
    ui.separator();
    ui.label(theme::body("Selection").strong());
    match app.selected.primary() {
        SelectionState::Node(id) => {
            ui.label(format!("Model / Nodes / N{}", id.0));
        }
        SelectionState::Member(id) => {
            ui.label(format!("Model / Members / M{}", id.0));
        }
        SelectionState::None => {
            ui.label(egui::RichText::new("(nothing selected)").color(text.help));
        }
    }
    if app.selected.len() > 1 {
        ui.label(
            theme::small(format!("+{} more selected", app.selected.len() - 1)).color(text.help),
        );
    }
    ui.separator();
    ui.label(theme::body("Analysis").strong());
    let (status, color) = match app.project.analysis_status() {
        AnalysisStatus::Current => ("Current", text.ok),
        AnalysisStatus::Stale => ("Stale \u{2014} re-run", text.stale),
        AnalysisStatus::Failed => ("Failed", text.error),
        AnalysisStatus::NeverSolved => ("Not run", text.help),
    };
    ui.label(egui::RichText::new(status).color(color));
}

// ──── Analysis ————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————  /// MIDAS/Abaqus-style analysis job panel. /// /// Presents the solve action, the current [`AnalysisStatus`], a model /// summary, the one solver option the crate really honours (the linear /// backend), a post-solve results summary, and a warnings/errors list. /// /// Shared with the centre workspace's **Analysis** module /// (`ui::workspace::show_analysis_content`), which calls this same function —— /// the body is *mirrored*, never duplicated, so both surfaces read the one /// `Project`.
pub(crate) fn show_analysis_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.label(theme::header("Analysis"));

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
    show_analysis_type(app, ui);
    ui.separator();
    show_solver_options(app, ui);
    ui.separator();
    show_results_summary(app, ui);
    ui.separator();
    show_lateral_load_generator(app, ui);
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
        "Re-run Analysis"
    } else {
        "Run Analysis"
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
            "Model, solver or analysis type changed \u{2014} recompute results"
        } else {
            match app.project.analysis_kind() {
                AnalysisKind::Static => "Run the linear-static FEM solve",
                AnalysisKind::StaticWithPDelta => "Run the P-Delta (geometric stiffness) solve",
                AnalysisKind::Modal => "Run the modal (eigenvalue) solve",
                AnalysisKind::Buckling => "Run the buckling (eigenvalue) solve",
                AnalysisKind::ResponseSpectrum => "Run the response-spectrum solve",
                AnalysisKind::Cable => "Run the tension-only (cable) active-set solve",
                AnalysisKind::TimeHistory => "Run the time-history (Newmark-\u{03b2}) solve",
                AnalysisKind::Pushover => "Run the nonlinear static pushover solve",
                AnalysisKind::Harmonic => "Run the steady-state harmonic response sweep",
                AnalysisKind::NonlinearStatic => "Run the iterative P-Delta (nonlinear static) solve",
                AnalysisKind::ConstructionStage => "Run the staged-construction (phased erection) solve",
            }
        };
        response.on_hover_text(hint)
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

    // ── Stability check ──
    let can_check = app.project.model.is_some();
    if ui
        .add_enabled(can_check, egui::Button::new("Check stability"))
        .clicked()
    {
        app.check_stability();
    }
    if let Some(report) = &app.stability_check {
        use viewport_poc::model_check::StabilityStatus;
        let (color, icon) = match report.status {
            StabilityStatus::Stable => (colors.ok, "\u{2713}"),
            StabilityStatus::Mechanism => (colors.error, "\u{2717}"),
            StabilityStatus::IllConditioned => (colors.stale, "\u{26a0}"),
            StabilityStatus::SetupFailed => (colors.error, "\u{2717}"),
            StabilityStatus::NoModel => (colors.help, "?"),
        };
        ui.label(egui::RichText::new(format!("{} {}", icon, report.summary())).color(color).small());
        if !report.detail.is_empty() {
            ui.label(egui::RichText::new(&report.detail).color(color).small().weak());
        }
    }
}
///Current analysis-status badge.
fn show_job_status(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let status = app.project.analysis_status();
    ui.horizontal(|ui| {
        ui.label("Status:");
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
    egui::CollapsingHeader::new("Model summary")
        .default_open(true)
        .show(ui, |ui| {
            let Some(s) = summary else {
                ui.label(egui::RichText::new("No model loaded.").color(text.help));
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
                    egui::RichText::new(format!(
                        "\u{26a0} {} model warning(s) \u{2014} see below",
                        s.warnings.len()
                    ))
                    .color(text.stale),
                );
            }
        });
}

///The analysis type (static / modal) and, for modal, the mode count.
fn show_analysis_type(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new("Analysis type")
        .default_open(true)
        .show(ui, |ui| {
            let current = app.project.analysis_kind();
            ui.horizontal(|ui| {
                ui.label("Type:");
                egui::ComboBox::from_id_salt("analysis_kind_combo")
                    .selected_text(current.label())
                    .show_ui(ui, |ui| {
                        for kind in AnalysisKind::ALL {
                            if ui.selectable_label(kind == current, kind.label()).clicked()
                                && kind != current
                            {
                                app.project.set_analysis_kind(kind);
                            }
                        }
                    });
            });
            ui.label(theme::small(current.hint()).color(text.help));
            if current != AnalysisKind::Static {
                ui.horizontal(|ui| {
                    ui.label("Modes:");
                    let mut n = app.project.n_modes();
                    if ui.add(egui::DragValue::new(&mut n).range(1..=50)).changed() {
                        app.project.set_n_modes(n);
                    }
                    ui.label(theme::small(format!("(default {DEFAULT_N_MODES})")).color(text.help));
                });
                let extra = match current {
                    AnalysisKind::Modal => "Mass = member density \u{00d7} area.",
                    AnalysisKind::Buckling => "Reference case = the active load case.",
                    AnalysisKind::ResponseSpectrum => {
                        "Mass = member density \u{00d7} area; peak response is combined over modes."
                    }
                    AnalysisKind::Static | AnalysisKind::StaticWithPDelta => "",
                    AnalysisKind::Cable => "All members treated as tension-only axial elements.",
                    AnalysisKind::TimeHistory => {
                        "Mass = member density \u{00d7} area; synthetic ground motion with Rayleigh damping."
                    }
                    AnalysisKind::Pushover => {
                        "Plastic hinges form at Mp = fy \u{00d7} Wp; event-to-event incremental solve."
                    }
                    AnalysisKind::Harmonic => {
                        "Frequency sweep of (K + iωC − ω²M)u = f with Rayleigh damping."
                    }
                    AnalysisKind::NonlinearStatic => {
                        "Iterative P-Delta: K_g updated from latest displacements until convergence."
                    }
                    AnalysisKind::ConstructionStage => {
                        "Each stage re-factorises with its active members; incremental results accumulate."
                    }
                };
                ui.label(theme::small(extra).color(text.help));
            }
            if current == AnalysisKind::ResponseSpectrum {
                show_spectrum_options(app, ui);
            }
            if current == AnalysisKind::Cable {
                show_cable_options(app, ui);
            }
            if current == AnalysisKind::TimeHistory {
                show_time_history_options(app, ui);
            }
            if current == AnalysisKind::Pushover {
                show_pushover_options(app, ui);
            }
            if current == AnalysisKind::Harmonic {
                show_harmonic_options(app, ui);
            }
            if current == AnalysisKind::NonlinearStatic {
                show_nonlinear_options(app, ui);
            }
            if current == AnalysisKind::ConstructionStage {
                show_construction_stage_options(app, ui);
            }
        });
}

///Response-spectrum options: direction, mode combination and the design
///spectrum `(period [s], Sa [m/s²])` points.
fn show_spectrum_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.add_space(2.0);
    let axis = app.project.spectral_axis();
    ui.horizontal(|ui| {
        ui.label("Direction:");
        egui::ComboBox::from_id_salt("spectral_axis_combo")
            .selected_text(axis.label())
            .show_ui(ui, |ui| {
                for candidate in SpectralAxis::ALL {
                    if ui
                        .selectable_label(candidate == axis, candidate.label())
                        .clicked()
                        && candidate != axis
                    {
                        app.project.set_spectral_axis(candidate);
                    }
                }
            });
    });
    let combination = app.project.spectral_combination();
    ui.horizontal(|ui| {
        ui.label("Combination:");
        egui::ComboBox::from_id_salt("spectral_combination_combo")
            .selected_text(combination.label())
            .show_ui(ui, |ui| {
                for candidate in SpectralCombination::ALL {
                    if ui
                        .selectable_label(candidate == combination, candidate.label())
                        .clicked()
                        && candidate != combination
                    {
                        app.project.set_spectral_combination(candidate);
                    }
                }
            });
    });
    if combination == SpectralCombination::Cqc {
        let mut damping = app.project.cqc_damping();
        ui.horizontal(|ui| {
            ui.label("Damping ratio:");
            if ui
                .add(
                    egui::DragValue::new(&mut damping)
                        .speed(0.005)
                        .range(0.001..=1.0)
                        .fixed_decimals(3),
                )
                .changed()
            {
                app.project.set_cqc_damping(damping);
            }
            ui.label(theme::small(format!("({:.0}%)", damping * 100.0)));
        });
    }

    ui.horizontal(|ui| {
        ui.label("Preset:");
        egui::ComboBox::from_id_salt("spectrum_preset_combo")
            .selected_text("Select\u{2026}")
            .show_ui(ui, |ui| {
                for preset in SpectrumPreset::ALL {
                    if ui.selectable_label(false, preset.label()).clicked() {
                        app.project.apply_spectrum_preset(preset);
                    }
                }
            });
    });

    ui.label(theme::small("Design spectrum (period s, Sa m/s\u{00b2}):").color(text.help));
    let mut remove: Option<usize> = None;
    for i in 0..app.project.spectrum_points().len() {
        let (mut period, mut sa) = app.project.spectrum_points()[i];
        ui.horizontal(|ui| {
            let changed = ui
                .add(
                    egui::DragValue::new(&mut period)
                        .speed(0.01)
                        .range(0.0..=100.0),
                )
                .changed();
            let changed = ui.add(egui::DragValue::new(&mut sa).speed(0.01)).changed() || changed;
            if changed {
                app.project.set_spectrum_point(i, period, sa);
            }
            if ui
                .small_button("\u{2715}")
                .on_hover_text("Remove point")
                .clicked()
            {
                remove = Some(i);
            }
        });
    }
    if let Some(i) = remove {
        app.project.remove_spectrum_point(i);
    }
    ui.horizontal(|ui| {
        if ui.small_button("+ Add point").clicked() {
            app.project.add_spectrum_point();
        }
        if ui
            .small_button("Reset")
            .on_hover_text("Restore the default spectrum")
            .clicked()
        {
            app.project.reset_spectrum();
        }
    });

    let spectrum_color = if app.dark_mode {
        egui::Color32::from_rgb(100, 180, 255)
    } else {
        egui::Color32::from_rgb(40, 100, 200)
    };
    super::xy_plot::single_curve(
        ui,
        "spectrum_curve_plot",
        "Period (s)",
        "Sa (m/s\u{00b2})",
        app.project.spectrum_points(),
        spectrum_color,
        100.0,
    );
}

///The one real solver option: the linear backend. Plus reset-to-defaults.
fn show_solver_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new("Solver options")
        .default_open(true)
        .show(ui, |ui| {
            let current = app.project.solver_backend();
            ui.horizontal(|ui| {
                ui.label("Linear backend:");
                egui::ComboBox::from_id_salt("solver_backend_combo")
                    .selected_text(current.label())
                    .show_ui(ui, |ui| {
                        for backend in SolverBackend::ALL {
                            if ui
                                .selectable_label(backend == current, backend.label())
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
                .add_enabled(!is_default, egui::Button::new("Reset to defaults"))
                .clicked()
            {
                app.project.reset_solver_options();
            }
        });
}

/// Post-solve headline figures. The 3D solver exposes no equilibrium report, ///so none is shown.
fn show_results_summary(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);

    // Cable analysis has its own result panel.
    if app.project.analysis_kind() == AnalysisKind::Cable {
        show_cable_results(app, ui, &text);
        return;
    }

    // Time-history analysis has its own result panel.
    if app.project.analysis_kind() == AnalysisKind::TimeHistory {
        show_time_history_results(app, ui, &text);
        return;
    }

    // Pushover analysis has its own result panel.
    if app.project.analysis_kind() == AnalysisKind::Pushover {
        show_pushover_results(app, ui, &text);
        return;
    }

    // Harmonic response has its own result panel.
    if app.project.analysis_kind() == AnalysisKind::Harmonic {
        show_harmonic_results(app, ui, &text);
        return;
    }

    // Nonlinear static (iterative P-Delta) has its own result panel.
    if app.project.analysis_kind() == AnalysisKind::NonlinearStatic {
        show_nonlinear_results(app, ui, &text);
        return;
    }

    egui::CollapsingHeader::new("Results summary")         .default_open(true)         .show(ui, |ui| {
             let Some(result) = app.analysis_result() else {
                 ui.label(                     egui::RichText::new("(no current result \u{2014} run analysis)")                         .color(text.stale),                 );
                 return;
             }
;
             let s = ResultsSummary::from_result(result);
             egui::Grid::new("analysis_results_summary")                 .num_columns(2)                 .striped(true)                 .spacing([12.0, 3.0])                 .show(ui, |ui| {
                     count_row(ui, "Nodes", s.n_nodes);
                     count_row(ui, "Members", s.n_members);
                     count_row(ui, "Total DOF", s.total_dof);
                     count_row(ui, "Free DOF", s.free_dof());
                     value_row(ui, "Max |u| (m)", fmt(s.max_translation));
                     value_row(ui, "Max |\u{03b8}| (rad)", fmt(s.max_rotation));
                     value_row(ui, "Max |R| (N or N\u{00b7}m)", fmt(s.max_reaction));
                 }
);
             if let Some(backend) = app.project.solved_backend() {
                 ui.add_space(2.0);
                 ui.label(format!("Solver backend: {}", backend.label()));
             }
             ui.label(                 theme::small(                     "Solver returns displacements, reactions and member end forces; it provides no equilibrium/iteration report.",                 )                 .color(text.help),             );
         }
);
}

/// Time-history analysis options: ground motion parameters and damping.
fn show_time_history_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.add_space(2.0);

    ui.horizontal(|ui| {
        ui.label("Direction:");
        let dir = app.project.th_direction();
        egui::ComboBox::from_id_salt("th_dir_combo")
            .selected_text(dir.label())
            .show_ui(ui, |ui| {
                for axis in SpectralAxis::ALL {
                    if ui.selectable_label(axis == dir, axis.label()).clicked() {
                        app.project.set_th_direction(axis);
                    }
                }
            });
    });

    ui.horizontal(|ui| {
        ui.label("PGA (m/s\u{00b2}):");
        let mut pga = app.project.th_pga();
        if ui
            .add(egui::DragValue::new(&mut pga).range(0.0..=20.0).speed(0.05))
            .changed()
        {
            app.project.set_th_pga(pga);
        }
    });

    ui.horizontal(|ui| {
        ui.label("Dominant freq (Hz):");
        let mut freq = app.project.th_dominant_freq();
        if ui
            .add(egui::DragValue::new(&mut freq).range(0.1..=20.0).speed(0.05))
            .changed()
        {
            app.project.set_th_dominant_freq(freq);
        }
    });

    ui.horizontal(|ui| {
        ui.label("Time step (s):");
        let mut dt = app.project.th_dt();
        if ui
            .add(egui::DragValue::new(&mut dt).range(0.0005..=0.1).speed(0.001))
            .changed()
        {
            app.project.set_th_dt(dt);
        }
    });

    ui.horizontal(|ui| {
        ui.label("Duration (s):");
        let mut dur = app.project.th_total_time();
        if ui
            .add(egui::DragValue::new(&mut dur).range(1.0..=60.0).speed(0.1))
            .changed()
        {
            app.project.set_th_total_time(dur);
        }
    });

    ui.horizontal(|ui| {
        ui.label("Damping ratio:");
        let mut zeta = app.project.th_damping_ratio();
        if ui
            .add(
                egui::DragValue::new(&mut zeta)
                    .range(0.0..=0.3)
                    .speed(0.005)
                    .fixed_decimals(3),
            )
            .changed()
        {
            app.project.set_th_damping_ratio(zeta);
        }
        ui.label(theme::small(format!("({:.1}%)", zeta * 100.0)).color(text.help));
    });

    let n_steps = (app.project.th_total_time() / app.project.th_dt()).round() as usize;
    ui.label(
        theme::small(format!(
            "Synthetic ground motion: {} steps, \u{03b2} = 0.25, \u{03b3} = 0.5 (Newmark)",
            n_steps
        ))
        .color(text.help),
    );
}

/// Cable (tension-only) analysis options: active-set iteration cap.
fn show_cable_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.add_space(2.0);

    ui.horizontal(|ui| {
        ui.label("Max iterations:");
        let mut n = app.project.cable_max_iterations() as i32;
        if ui
            .add(egui::DragValue::new(&mut n).range(0..=500).speed(0.2))
            .changed()
        {
            app.project.set_cable_max_iterations(n.max(0) as usize);
        }
        ui.label(theme::small("(0 = auto)").color(text.help));
    });

    ui.label(
        theme::small("Active-set: compression members are slackened and re-solved")
            .color(text.help),
    );
}

/// Cable (tension-only) analysis results panel.
fn show_cable_results(app: &ViewportApp, ui: &mut egui::Ui, text: &TextPalette) {
    egui::CollapsingHeader::new("Cable results")
        .default_open(true)
        .show(ui, |ui| {
            let Some(result) = app.cable_result() else {
                ui.label(
                    egui::RichText::new("(no current result \u{2014} run analysis)")
                        .color(text.stale),
                );
                return;
            };

            let n_cables = result.axial_forces.len();
            let n_active = result.n_active();
            let n_slack = n_cables.saturating_sub(n_active);
            let max_tension = result.max_tension();

            egui::Grid::new("cable_results_summary")
                .num_columns(2)
                .striped(true)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    count_row(ui, "Cables", n_cables);
                    count_row(ui, "Active (taut)", n_active);
                    count_row(ui, "Slack", n_slack);
                    count_row(ui, "Iterations", result.iterations);
                    value_row(ui, "Max tension (N)", fmt(max_tension));
                });

            ui.add_space(4.0);
            ui.label(theme::small("Per-cable axial force (tension positive):").color(text.help));

            egui::Grid::new("cable_forces")
                .num_columns(3)
                .striped(true)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    ui.label(theme::small("Cable").strong());
                    ui.label(theme::small("Force (N)").strong());
                    ui.label(theme::small("Status").strong());
                    ui.end_row();
                    for (i, &force) in result.axial_forces.iter().enumerate() {
                        let active = result.active[i];
                        ui.label(format!("#{}", i + 1));
                        ui.label(fmt(force));
                        let (status, color) = if active {
                            ("Taut", text.ok)
                        } else {
                            ("Slack", text.stale)
                        };
                        ui.label(egui::RichText::new(status).color(color));
                        ui.end_row();
                    }
                });

            if let Some(backend) = app.project.solved_backend() {
                ui.add_space(2.0);
                ui.label(format!("Solver backend: {}", backend.label()));
            }
        });
}

/// Time-history analysis results panel.
fn show_time_history_results(app: &ViewportApp, ui: &mut egui::Ui, text: &TextPalette) {
    egui::CollapsingHeader::new("Time-history results")
        .default_open(true)
        .show(ui, |ui| {
            let Some(result) = app.time_history_result() else {
                ui.label(
                    egui::RichText::new("(no current result \u{2014} run analysis)")
                        .color(text.stale),
                );
                return;
            };

            let dir_label = match result.direction {
                0 => "X",
                1 => "Y",
                2 => "Z",
                _ => "?",
            };

            egui::Grid::new("th_results_summary")
                .num_columns(2)
                .striped(true)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    count_row(ui, "Time steps", result.n_steps);
                    value_row(ui, "Time step (s)", format!("{:.4}", result.dt));
                    value_row(ui, "Duration (s)", format!("{:.2}", result.total_time));
                    value_row(ui, "PGA (m/s\u{00b2})", format!("{:.3}", result.pga));
                    value_row(ui, "Direction", dir_label.to_string());
                    value_row(ui, "Nodes", result.n_nodes.to_string());
                    value_row(
                        ui,
                        "Rayleigh \u{03b1}",
                        format!("{:.4e}", result.damping.alpha),
                    );
                    value_row(
                        ui,
                        "Rayleigh \u{03b2}",
                        format!("{:.4e}", result.damping.beta),
                    );
                });

            ui.add_space(4.0);
            ui.label(
                theme::small("Peak absolute nodal displacement (mm):").color(text.help),
            );

            // Show peak displacements per node (top 20 by magnitude).
            let mut indexed: Vec<(usize, [f64; 3])> = result
                .peak_displacement
                .iter()
                .enumerate()
                .map(|(i, d)| {
                    (i, [d[0] * 1000.0, d[1] * 1000.0, d[2] * 1000.0])
                })
                .collect();
            indexed.sort_by(|a, b| {
                let ma = (a.1[0] * a.1[0] + a.1[1] * a.1[1] + a.1[2] * a.1[2]).sqrt();
                let mb = (b.1[0] * b.1[0] + b.1[1] * b.1[1] + b.1[2] * b.1[2]).sqrt();
                mb.partial_cmp(&ma).unwrap_or(std::cmp::Ordering::Equal)
            });
            let show = indexed.len().min(20);

            egui::Grid::new("th_peak_disp")
                .num_columns(5)
                .striped(true)
                .spacing([10.0, 3.0])
                .show(ui, |ui| {
                    ui.label(theme::small("Node").strong());
                    ui.label(theme::small("ux (mm)").strong());
                    ui.label(theme::small("uy (mm)").strong());
                    ui.label(theme::small("uz (mm)").strong());
                    ui.label(theme::small("|u| (mm)").strong());
                    ui.end_row();
                    for &(node, d) in &indexed[..show] {
                        let mag = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                        ui.label(format!("N{}", node + 1));
                        ui.label(format!("{:.3}", d[0]));
                        ui.label(format!("{:.3}", d[1]));
                        ui.label(format!("{:.3}", d[2]));
                        ui.label(egui::RichText::new(format!("{:.3}", mag)).strong());
                        ui.end_row();
                    }
                });

            if result.peak_displacement.len() > 20 {
                ui.label(
                    theme::small(format!(
                        "({} nodes total \u{2014} showing top 20 by magnitude)",
                        result.peak_displacement.len()
                    ))
                    .color(text.help),
                );
            }

            // ── Time-history response curve (top node, excitation direction) ──
            if !indexed.is_empty() && !result.times.is_empty() {
                let top_node = indexed[0].0;
                let dir = result.direction.min(2);
                let curve_data: Vec<(f64, f64)> = result
                    .times
                    .iter()
                    .enumerate()
                    .filter_map(|(i, &t)| {
                        result
                            .nodal_displacements
                            .get(i)
                            .and_then(|step| step.get(top_node))
                            .map(|d| (t, d[dir] * 1000.0))
                    })
                    .collect();
                if curve_data.len() > 1 {
                    ui.add_space(4.0);
                    ui.label(
                        theme::small(format!(
                            "Response: N{} \u{2014} {} displacement vs. time",
                            top_node + 1,
                            dir_label
                        ))
                        .color(text.help),
                    );
                    super::xy_plot::single_curve(
                        ui,
                        "th_response_plot",
                        "t (s)",
                        "u (mm)",
                        &curve_data,
                        egui::Color32::from_rgb(80, 200, 120),
                        160.0,
                    );
                }
            }

            if let Some(backend) = app.project.solved_backend() {
                ui.add_space(2.0);
                ui.label(format!("Solver backend: {}", backend.label()));
            }
        });
}

/// Pushover analysis options: load pattern, direction, target displacement.
fn show_pushover_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.add_space(2.0);

    ui.horizontal(|ui| {
        ui.label("Load pattern:");
        let pattern = app.project.pushover_pattern();
        egui::ComboBox::from_id_salt("pushover_pattern_combo")
            .selected_text(pattern.label())
            .show_ui(ui, |ui| {
                for p in PushoverLoadPattern::ALL {
                    if ui.selectable_label(p == pattern, p.label()).clicked() {
                        app.project.set_pushover_pattern(p);
                    }
                }
            });
    });

    ui.horizontal(|ui| {
        ui.label("Direction:");
        let dir = app.project.pushover_direction();
        egui::ComboBox::from_id_salt("pushover_dir_combo")
            .selected_text(dir.label())
            .show_ui(ui, |ui| {
                for axis in SpectralAxis::ALL {
                    if ui.selectable_label(axis == dir, axis.label()).clicked() {
                        app.project.set_pushover_direction(axis);
                    }
                }
            });
    });

    ui.horizontal(|ui| {
        ui.label("Target roof disp (m):");
        let mut d = app.project.pushover_target_disp();
        if ui
            .add(egui::DragValue::new(&mut d).range(0.0..=5.0).speed(0.005))
            .changed()
        {
            app.project.set_pushover_target_disp(d);
        }
        ui.label(theme::small("(0 = ignore)").color(text.help));
    });

    ui.horizontal(|ui| {
        ui.label("Max hinges:");
        let mut n = app.project.pushover_max_steps();
        if ui
            .add(egui::DragValue::new(&mut n).range(1..=200))
            .changed()
        {
            app.project.set_pushover_max_steps(n);
        }
    });

    ui.label(
        theme::small(format!(
            "Yield strength fy = {:.0} MPa (from steel design settings)",
            app.project.steel_fy() / 1e6
        ))
        .color(text.help),
    );
}

/// Harmonic-response analysis options: frequency range, steps, damping.
fn show_harmonic_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.add_space(2.0);

    ui.horizontal(|ui| {
        ui.label("Start freq (Hz):");
        let mut f = app.project.harmonic_f_start();
        if ui
            .add(egui::DragValue::new(&mut f).range(0.0..=1000.0).speed(0.5))
            .changed()
        {
            app.project.set_harmonic_f_start(f);
        }
    });

    ui.horizontal(|ui| {
        ui.label("End freq (Hz):");
        let mut f = app.project.harmonic_f_end();
        if ui
            .add(egui::DragValue::new(&mut f).range(0.0..=1000.0).speed(0.5))
            .changed()
        {
            app.project.set_harmonic_f_end(f);
        }
    });

    ui.horizontal(|ui| {
        ui.label("Frequency steps:");
        let mut n = app.project.harmonic_n_steps() as i32;
        if ui
            .add(egui::DragValue::new(&mut n).range(1..=10000).speed(1.0))
            .changed()
        {
            app.project.set_harmonic_n_steps(n.max(1) as usize);
        }
    });

    ui.horizontal(|ui| {
        ui.label("Damping ratio:");
        let mut zeta = app.project.harmonic_damping_ratio();
        if ui
            .add(
                egui::DragValue::new(&mut zeta)
                    .range(0.0..=0.3)
                    .speed(0.005)
                    .fixed_decimals(3),
            )
            .changed()
        {
            app.project.set_harmonic_damping_ratio(zeta);
        }
        ui.label(theme::small(format!("({:.1}%)", zeta * 100.0)).color(text.help));
    });

    let n_pts = app.project.harmonic_n_steps() + 1;
    ui.label(
        theme::small(format!(
            "Frequency sweep: {n_pts} points, Rayleigh damping from first two distinct modes",
        ))
        .color(text.help),
    );
}

/// Harmonic-response analysis results panel.
fn show_harmonic_results(app: &ViewportApp, ui: &mut egui::Ui, text: &TextPalette) {
    egui::CollapsingHeader::new("Harmonic response results")
        .default_open(true)
        .show(ui, |ui| {
            let Some(result) = app.harmonic_result() else {
                ui.label(
                    egui::RichText::new("(no current result \u{2014} run analysis)")
                        .color(text.stale),
                );
                return;
            };

            egui::Grid::new("harmonic_summary")
                .num_columns(2)
                .striped(true)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    value_row(ui, "Frequency range", format!(
                        "{:.2} \u{2013} {:.2} Hz",
                        result.frequencies.first().copied().unwrap_or(0.0),
                        result.frequencies.last().copied().unwrap_or(0.0),
                    ));
                    value_row(ui, "Frequency steps", result.frequencies.len().to_string());
                    value_row(ui, "Nodes", result.n_nodes.to_string());
                    value_row(ui, "DOFs", result.n_dof.to_string());
                    value_row(ui, "Peak amplitude", format!("{:.4e} m", result.peak_amplitude()));
                });

            ui.add_space(4.0);

            // Find the DOF with the largest peak amplitude across all frequencies.
            let mut best_dof = 0usize;
            let mut best_amp = 0.0_f64;
            for step in &result.displacement_amplitudes {
                for (dof, &a) in step.iter().enumerate() {
                    if a > best_amp {
                        best_amp = a;
                        best_dof = dof;
                    }
                }
            }
            let best_node = best_dof / 6;
            let best_axis = best_dof % 6;
            let axis_label = match best_axis {
                0 => "ux", 1 => "uy", 2 => "uz",
                3 => "rx", 4 => "ry", 5 => "rz",
                _ => "?",
            };

            ui.label(
                theme::small(format!(
                    "Frequency response \u{2014} node N{}, DOF {} (peak amplitude DOF)",
                    best_node + 1, axis_label,
                ))
                .color(text.help),
            );

            // Plot amplitude vs frequency for the peak DOF.
            let curve_data: Vec<(f64, f64)> = result
                .frequencies
                .iter()
                .enumerate()
                .map(|(i, &f)| {
                    let amp = result
                        .displacement_amplitudes
                        .get(i)
                        .and_then(|v| v.get(best_dof))
                        .copied()
                        .unwrap_or(0.0);
                    (f, amp * 1000.0) // m → mm
                })
                .collect();
            if curve_data.len() > 1 {
                crate::ui::xy_plot::single_curve(
                    ui,
                    "harmonic_frf_plot",
                    "Frequency (Hz)",
                    "Amplitude (mm)",
                    &curve_data,
                    egui::Color32::from_rgb(100, 180, 255),
                    180.0,
                );
            }

            ui.add_space(4.0);
            ui.label(theme::small("Peak amplitude per frequency (top 10):").color(text.help));

            // Show top 10 frequency steps by amplitude.
            let mut indexed: Vec<(usize, f64)> = result
                .displacement_amplitudes
                .iter()
                .map(|step| step.iter().copied().fold(0.0_f64, f64::max))
                .enumerate()
                .collect();
            indexed.sort_by(|a, b| {
                b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal)
            });
            let show = indexed.len().min(10);
            egui::Grid::new("harmonic_peak_freq")
                .num_columns(3)
                .striped(true)
                .spacing([10.0, 3.0])
                .show(ui, |ui| {
                    ui.label(theme::small("Step").strong());
                    ui.label(theme::small("Freq (Hz)").strong());
                    ui.label(theme::small("Max |u| (mm)").strong());
                    ui.end_row();
                    for &(step, amp) in &indexed[..show] {
                        let f = result.frequencies.get(step).copied().unwrap_or(0.0);
                        ui.label(format!("{}", step));
                        ui.label(format!("{:.3}", f));
                        ui.label(egui::RichText::new(format!("{:.4e}", amp * 1000.0)).strong());
                        ui.end_row();
                    }
                });
        });
}

/// Nonlinear static (iterative P-Delta) analysis options: max iterations and
/// convergence tolerance.
fn show_nonlinear_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.add_space(2.0);

    ui.horizontal(|ui| {
        ui.label("Max iterations:");
        let mut n = app.project.nonlinear_max_iterations() as i32;
        if ui
            .add(egui::DragValue::new(&mut n).range(1..=200).speed(0.2))
            .changed()
        {
            app.project.set_nonlinear_max_iterations(n.max(1) as usize);
        }
    });

    ui.horizontal(|ui| {
        ui.label("Tolerance:");
        let mut tol = app.project.nonlinear_tolerance();
        if ui
            .add(
                egui::DragValue::new(&mut tol)
                    .range(1e-12..=1e-2)
                    .speed(0.01)
                    .fixed_decimals(2),
            )
            .changed()
        {
            app.project.set_nonlinear_tolerance(tol);
        }
    });

    ui.label(
        theme::small("K_g updated from latest displacements until ‖Δu‖/‖u‖ < tol")
            .color(text.help),
    );
}

/// Construction-stage options panel: list the defined stages with their
/// active member counts and load cases, and provide a button to add a
/// simple two-stage example.
fn show_construction_stage_options(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.add_space(2.0);

    let stages: Vec<viewport_poc::edit_model::ConstructionStageDef> = app
        .project
        .model
        .as_ref()
        .map(|m| m.construction_stages().to_vec())
        .unwrap_or_default();

    if stages.is_empty() {
        ui.label(
            theme::small("No construction stages defined. Use add_construction_stage on the model.")
                .color(text.help),
        );
        return;
    }

    for stage in &stages {
        ui.horizontal(|ui| {
            ui.label(format!(
                "Stage #{}: {} ({} members, {} cases)",
                stage.id.0,
                stage.name,
                stage.active_members.len(),
                stage.load_cases.len(),
            ));
        });
    }
}

/// Nonlinear static (iterative P-Delta) results panel: per-case convergence
/// summary and convergence history plot.
fn show_nonlinear_results(app: &ViewportApp, ui: &mut egui::Ui, text: &TextPalette) {
    egui::CollapsingHeader::new("Nonlinear static results")
        .default_open(true)
        .show(ui, |ui| {
            let summaries = app.nonlinear_summary();
            if summaries.is_empty() {
                ui.label(
                    egui::RichText::new("(no current result \u{2014} run analysis)")
                        .color(text.stale),
                );
                return;
            }

            // Per-case summary table.
            egui::Grid::new("nonlinear_summary")
                .num_columns(4)
                .striped(true)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    ui.label(theme::small("Case").strong());
                    ui.label(theme::small("Iterations").strong());
                    ui.label(theme::small("Converged").strong());
                    ui.label(theme::small("Final residual").strong());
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

            ui.add_space(4.0);

            // Convergence history plot for the first non-trivial case.
            let plot_case = summaries
                .iter()
                .find(|s| s.convergence_history.len() >= 2)
                .or_else(|| summaries.iter().next());
            if let Some(s) = plot_case {
                if s.convergence_history.len() >= 2 {
                    ui.label(
                        theme::small(format!(
                            "Convergence history \u{2014} case {}",
                            s.case_name
                        ))
                        .color(text.help),
                    );
                    let curve_data: Vec<(f64, f64)> = s
                        .convergence_history
                        .iter()
                        .enumerate()
                        .map(|(i, &r)| (i as f64 + 1.0, r))
                        .collect();
                    crate::ui::xy_plot::single_curve(
                        ui,
                        "nonlinear_convergence_plot",
                        "Iteration",
                        "Residual",
                        &curve_data,
                        egui::Color32::from_rgb(180, 100, 255),
                        180.0,
                    );
                } else {
                    ui.label(
                        theme::small("Converged in 1 iteration (no axial load or K_g unchanged)")
                            .color(text.help),
                    );
                }
            }
        });
}

/// Pushover analysis results panel: capacity curve and hinge sequence.
fn show_pushover_results(app: &ViewportApp, ui: &mut egui::Ui, text: &TextPalette) {
    egui::CollapsingHeader::new("Pushover results")
        .default_open(true)
        .show(ui, |ui| {
            let Some(result) = app.pushover_result() else {
                ui.label(
                    egui::RichText::new("(no current result \u{2014} run analysis)")
                        .color(text.stale),
                );
                return;
            };

            let dir_label = match result.direction {
                0 => "X",
                1 => "Y",
                2 => "Z",
                _ => "?",
            };

            let status = if result.collapsed {
                "Collapsed (mechanism)"
            } else if result.target_reached {
                "Target displacement reached"
            } else {
                "Elastic / partial"
            };
            let status_color = if result.collapsed {
                text.stale
            } else {
                text.ok
            };

            egui::Grid::new("pushover_results_summary")
                .num_columns(2)
                .striped(true)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    count_row(ui, "Steps", result.steps.len());
                    count_row(ui, "Hinges formed", result.n_hinges);
                    count_row(ui, "Nodes", result.n_nodes);
                    count_row(ui, "Members", result.n_members);
                    value_row(ui, "Direction", dir_label.to_string());
                    value_row(ui, "Max base shear (N)", fmt(result.max_base_shear));
                    value_row(
                        ui,
                        "Max roof disp (m)",
                        format!("{:.4}", result.max_displacement),
                    );
                    value_row(ui, "Status", status.to_string());
                });
            ui.label(egui::RichText::new(status).color(status_color));

            // ── Capacity curve (base shear vs. roof displacement) ──
            ui.add_space(4.0);
            ui.label(theme::small("Capacity curve (base shear vs. roof displacement):").color(text.help));

            let capacity_data: Vec<(f64, f64)> = result
                .steps
                .iter()
                .map(|s| (s.roof_displacement * 1000.0, s.base_shear))
                .collect();
            super::xy_plot::single_curve(
                ui,
                "pushover_capacity_plot",
                "\u{0394} (mm)",
                "V (N)",
                &capacity_data,
                egui::Color32::from_rgb(220, 100, 60),
                160.0,
            );

            egui::Grid::new("pushover_curve")
                .num_columns(4)
                .striped(true)
                .spacing([10.0, 3.0])
                .show(ui, |ui| {
                    ui.label(theme::small("Step").strong());
                    ui.label(theme::small("\u{03bb}").strong());
                    ui.label(theme::small("V (N)").strong());
                    ui.label(theme::small("\u{0394} (mm)").strong());
                    ui.end_row();
                    for (i, step) in result.steps.iter().enumerate() {
                        ui.label(format!("{}", i + 1));
                        ui.label(format!("{:.4}", step.load_factor));
                        ui.label(fmt(step.base_shear));
                        ui.label(format!("{:.3}", step.roof_displacement * 1000.0));
                        ui.end_row();
                    }
                });

            // ── Hinge formation sequence ──
            if !result.hinge_sequence.is_empty() {
                ui.add_space(4.0);
                ui.label(
                    theme::small("Plastic hinge formation sequence:")
                        .color(text.help),
                );

                egui::Grid::new("pushover_hinges")
                    .num_columns(5)
                    .striped(true)
                    .spacing([10.0, 3.0])
                    .show(ui, |ui| {
                        ui.label(theme::small("#").strong());
                        ui.label(theme::small("Member").strong());
                        ui.label(theme::small("End").strong());
                        ui.label(theme::small("M (N\u{00b7}m)").strong());
                        ui.label(theme::small("Mp (N\u{00b7}m)").strong());
                        ui.end_row();
                        for (i, h) in result.hinge_sequence.iter().enumerate() {
                            ui.label(format!("{}", i + 1));
                            ui.label(format!("M{}", h.member + 1));
                            ui.label(if h.end == 0 { "i" } else { "j" });
                            ui.label(fmt(h.moment));
                            ui.label(fmt(h.yield_moment));
                            ui.end_row();
                        }
                    });
            }

            if let Some(backend) = app.project.solved_backend() {
                ui.add_space(2.0);
                ui.label(format!("Solver backend: {}", backend.label()));
            }
        });
}

/// Auto lateral load (seismic / wind) generator panel.
fn show_lateral_load_generator(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new("Lateral load generator")
        .default_open(false)
        .show(ui, |ui| {
            let can_edit = app.project.model.is_some();
            if !can_edit {
                ui.label(
                    egui::RichText::new("(load a model to generate lateral loads)").color(text.stale),
                );
                return;
            }

            ui.horizontal(|ui| {
                ui.radio_value(&mut app.lateral_load.seismic, true, "Seismic");
                ui.radio_value(&mut app.lateral_load.seismic, false, "Wind");
            });

            ui.add_space(4.0);

            // Story table.
            ui.label(theme::small("Stories (height [m], weight [N]):").color(text.help));
            let mut to_remove = None;
            for (i, (h, w)) in app.lateral_load.stories.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("#{}", i + 1));
                    ui.add(egui::DragValue::new(h).range(0.0..=1000.0).speed(0.1));
                    ui.add(egui::DragValue::new(w).range(0.0..=1e12).speed(1e4));
                    if ui.button("\u{2715}").clicked() {
                        to_remove = Some(i);
                    }
                });
            }
            if let Some(i) = to_remove {
                app.lateral_load.stories.remove(i);
            }
            if ui.button("+ Add story").clicked() {
                let last_h = app.lateral_load.stories.last().map(|(h, _)| *h).unwrap_or(0.0);
                app.lateral_load.stories.push((last_h + 3.0, 1.0e6));
            }

            ui.add_space(4.0);

            if app.lateral_load.seismic {
                ui.checkbox(&mut app.lateral_load.use_gb_code, "GB 50011 (else ASCE 7)");
                ui.add_space(2.0);
                ui.horizontal(|ui| {
                    ui.label("T (s):");
                    ui.add(
                        egui::DragValue::new(&mut app.lateral_load.period)
                            .range(0.0..=10.0)
                            .speed(0.01),
                    );
                    ui.label("Ie:");
                    ui.add(
                        egui::DragValue::new(&mut app.lateral_load.importance_factor)
                            .range(0.1..=10.0)
                            .speed(0.01),
                    );
                    ui.label("R:");
                    ui.add(
                        egui::DragValue::new(&mut app.lateral_load.response_modification)
                            .range(0.1..=100.0)
                            .speed(0.1),
                    );
                });
                if app.lateral_load.use_gb_code {
                    ui.horizontal(|ui| {
                        ui.label("\u{03b1}1:");
                        ui.add(
                            egui::DragValue::new(&mut app.lateral_load.alpha1)
                                .range(0.0..=1.0)
                                .speed(0.01),
                        );
                    });
                } else {
                    ui.horizontal(|ui| {
                        ui.label("SDS:");
                        ui.add(
                            egui::DragValue::new(&mut app.lateral_load.sds)
                                .range(0.0..=10.0)
                                .speed(0.01),
                        );
                        ui.label("SD1:");
                        ui.add(
                            egui::DragValue::new(&mut app.lateral_load.sd1)
                                .range(0.0..=10.0)
                                .speed(0.01),
                        );
                    });
                }
            } else {
                ui.horizontal(|ui| {
                    ui.label("v (m/s):");
                    ui.add(
                        egui::DragValue::new(&mut app.lateral_load.basic_speed)
                            .range(0.0..=200.0)
                            .speed(0.5),
                    );
                    ui.label("\u{03c1} (kg/m\u{00b3}):");
                    ui.add(
                        egui::DragValue::new(&mut app.lateral_load.air_density)
                            .range(0.1..=10.0)
                            .speed(0.01),
                    );
                    ui.label("\u{03bc}s:");
                    ui.add(
                        egui::DragValue::new(&mut app.lateral_load.shape_coefficient)
                            .range(0.0..=5.0)
                            .speed(0.01),
                    );
                });
            }

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label("Direction:");
                ui.radio_value(&mut app.lateral_load.dir_x, true, "X");
                ui.radio_value(&mut app.lateral_load.dir_x, false, "Y");
            });

            ui.add_space(2.0);
            ui.checkbox(&mut app.lateral_load.create_new_case, "Create new load case");

            ui.add_space(4.0);
            let btn_label = if app.lateral_load.create_new_case {
                "Generate & apply to new case"
            } else {
                "Generate & apply to active case"
            };
            if ui.button(btn_label).clicked() {
                app.apply_lateral_loads();
            }
            ui.label(
                theme::small(
                    "Forces are distributed to nodes whose z matches the story height (\u{00b1}0.01 m).",
                )
                .color(text.help),
            );
        });
}

/// Aggregated warnings and errors: solver failures plus model-validity ///warnings.  A failed computation is always surfaced, never a silent zero.
fn show_analysis_diagnostics(app: &ViewportApp, ui: &mut egui::Ui, summary: Option<&ModelSummary>) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new("Warnings / errors")
        .default_open(true)
        .show(ui, |ui| {
            let mut any = false;
            if let Some(err) = app.project.last_solve_error() {
                any = true;
                ui.label(
                    egui::RichText::new(format!("\u{2717} Solve failed: {err}")).color(text.error),
                );
            }
            if let Some(s) = summary {
                for w in &s.warnings {
                    any = true;
                    ui.label(egui::RichText::new(format!("\u{26a0} {w}")).color(text.stale));
                }
            }
            if !any {
                ui.label(egui::RichText::new("No issues.").color(text.help));
            }
        });
}

/// The Design module body: a pointer to the one design surface.
///
/// The inspector used to run its own check here from the **end forces only**.
/// For a simply supported beam under a uniform load both end moments are zero,
/// so that panel reported a bending utilisation of `0` while the Design tab
/// sampled the member and reported `qL²/8`.  Two contradictory numbers for one
/// member were worse than one, so the inspector no longer computes or shows a
/// utilisation at all: it says where the checks are and opens that panel.
fn show_design_pointer(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.label(theme::header(t(app.lang, "module.design")));
    ui.label(theme::small(t(app.lang, "design.moved")));
    if ui.button(t(app.lang, "design.open")).clicked() {
        app.execute_command(Command::ShowDesignChecks, ui.ctx());
    }
}

///Two-column grid row for an integer count.
fn count_row(ui: &mut egui::Ui, label: &str, value: usize) {
    ui.label(label);
    ui.label(format!("{value}"));
    ui.end_row();
}
///Two-column grid row for a pre-formatted value.
fn value_row(ui: &mut egui::Ui, label: &str, value: String) {
    ui.label(label);
    ui.label(value);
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
    ui.label(theme::header("Displayed result"));
    if app.project.analysis_status() != AnalysisStatus::Current {
        ui.label(
            egui::RichText::new("No current results \u{2014} run the analysis.").color(text.help),
        );
        return;
    }

    // Where the numbers live: the centre keeps the 3-D view, the dock the tables.
    ui.label(theme::small("Numeric tables: bottom dock \u{203a} Results").color(text.help));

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
        let prefix = match app.project.analysis_kind() {
            AnalysisKind::Static
            | AnalysisKind::StaticWithPDelta
            | AnalysisKind::NonlinearStatic => "Case: ",
            AnalysisKind::Modal
            | AnalysisKind::Buckling
            | AnalysisKind::ResponseSpectrum
            | AnalysisKind::Cable
            | AnalysisKind::TimeHistory
            | AnalysisKind::Pushover
            | AnalysisKind::Harmonic
            | AnalysisKind::ConstructionStage => "",
        };
        if ui
            .selectable_label(selected, format!("{prefix}{name}"))
            .clicked()
            && !selected
        {
            app.project.set_active_case(*id);
        }
    }
    for (id, name) in &combos {
        let selected = kind == ActiveResult::Combination && active == *id;
        if ui
            .selectable_label(selected, format!("Combo: {name}"))
            .clicked()
            && !selected
        {
            app.project.set_active_combination(*id);
        }
    }
    if let Some(label) = app.project.active_result_label() {
        ui.label(
            egui::RichText::new(format!("Showing {label}"))
                .color(text.help)
                .small(),
        );
    }
    show_envelope_summary(app, ui);
    ui.separator();
}

/// Envelope headline: **both** extremes of the displayed quantity, each with the
/// source that governs it.
///
/// The heading keeps the `ENV: name (max)` label (the stored result *is* the
/// maximum), and the second line is the minimum — the two numbers come from
/// different sources, so neither may be read as a sum.
fn show_envelope_summary(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let Some(combo) = app.project.active_combo_result() else {
        return;
    };
    if combo.envelope.is_none() {
        return;
    }
    let sources = app.project.envelope_source_names(combo.combination);
    match combo.envelope_summary(EnvelopeQuantity::MemberMoment, &sources) {
        Some(summary) => {
            ui.add_space(2.0);
            ui.label(
                theme::body(format!(
                    "{} \u{00b7} {}",
                    combo.display_label(),
                    summary.quantity.label()
                ))
                .strong(),
            );
            ui.label(theme::body(summary.max_line()));
            ui.label(theme::body(summary.min_line()));
            ui.label(
                theme::small("Extremes from different sources \u{2014} neither line is a sum.")
                    .color(text.help),
            );
        }
        //  No member end forces (a model without members): say so rather than
        //  silently showing nothing.
        None => {
            ui.label(
                theme::small(format!(
                    "{} \u{00b7} no member moments to summarise",
                    combo.display_label()
                ))
                .color(text.help),
            );
        }
    }
}
fn show_display_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    egui::CollapsingHeader::new("Display")
        .default_open(true)
        .show(ui, |ui| {
            show_result_selector(app, ui);
            ui.label("Result view mode:");
            ui.horizontal_wrapped(|ui| {
                for mode in ResultViewMode::ALL {
                    let selected = app.display.mode == mode;
                    if ui
                        .add(egui::SelectableLabel::new(selected, mode.label()))
                        .clicked()
                    {
                        app.display.mode = mode;
                    }
                }
            });
            let result_available = app.analysis_result().is_some();
            if app.display.mode.requires_result() && !result_available {
                ui.label(
                    egui::RichText::new("(no current result \u{2014} solve first)")
                        .color(text.stale),
                );
            }
            ui.separator();
            if app.display.mode == ResultViewMode::Deformed {
                ui.checkbox(&mut app.display.show_undeformed, "Undeformed reference");
                ui.add(
                    egui::Slider::new(&mut app.display.deformation_scale, 0.0..=2000.0)
                        .text("Deform scale")
                        .logarithmic(true),
                );
                ui.label(format!(
                    "Scale: {:.1}x actual displacement",
                    app.display.deformation_scale
                ));
                if ui.button("Reset scale").clicked() {
                    app.display.deformation_scale = 100.0;
                }
                ui.separator();
                ui.label(egui::RichText::new("Animation").strong());
                let mode_label = match app.animation.mode {
                    AnimationMode::Deformation => "Mode: Deformation (triangular)",
                    AnimationMode::Modal => "Mode: Modal oscillation (sinusoidal)",
                    AnimationMode::TimeHistory => "Mode: Time-history playback",
                };
                ui.label(mode_label);
                if app.animation.mode == AnimationMode::TimeHistory {
                    let th_info = app.time_history_result().map(|th| {
                        let n_steps = th.n_steps;
                        let step = app.animation.th_step(n_steps).unwrap_or(0);
                        let t = th.times.get(step).copied().unwrap_or(0.0);
                        (n_steps, step, t)
                    });
                    if let Some((n_steps, current_step, t)) = th_info {
                        ui.label(format!(
                            "Step {}/{}  (t = {:.3} s)",
                            current_step + 1,
                            n_steps,
                            t
                        ));
                        let mut step_val = current_step as i32;
                        let slider =
                            egui::Slider::new(&mut step_val, 0..=(n_steps as i32 - 1))
                                .text("Step");
                        if ui.add(slider).changed() {
                            app.animation.playing = false;
                            app.animation.manual_th_step = Some(step_val as usize);
                        }
                        ui.horizontal(|ui| {
                            if ui.button("◀ Step").clicked() && current_step > 0 {
                                app.animation.playing = false;
                                app.animation.manual_th_step = Some(current_step - 1);
                            }
                            if ui.button("Step ▶").clicked() && current_step + 1 < n_steps {
                                app.animation.playing = false;
                                app.animation.manual_th_step = Some(current_step + 1);
                            }
                        });
                    }
                }
                ui.horizontal(|ui| {
                    ui.label("Mode:");
                    egui::ComboBox::from_id_salt("animation_mode")
                        .selected_text(match app.animation.mode {
                            AnimationMode::Deformation => "Deformation",
                            AnimationMode::Modal => "Modal",
                            AnimationMode::TimeHistory => "Time history",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(
                                &mut app.animation.mode,
                                AnimationMode::Deformation,
                                "Deformation",
                            );
                            ui.selectable_value(
                                &mut app.animation.mode,
                                AnimationMode::Modal,
                                "Modal",
                            );
                            if app.time_history_result().is_some() {
                                ui.selectable_value(
                                    &mut app.animation.mode,
                                    AnimationMode::TimeHistory,
                                    "Time history",
                                );
                            }
                        });
                });
                ui.horizontal(|ui| {
                    let label = if app.animation.playing {
                        "Pause"
                    } else {
                        "Play"
                    };
                    if ui.button(label).clicked() {
                        app.animation.playing = !app.animation.playing;
                    }
                    if ui.button("Stop").clicked() {
                        app.animation.playing = false;
                        app.animation.time = 0.0;
                    }
                });
                if app.animation.mode == AnimationMode::TimeHistory {
                    ui.label(format!("Duration: {:.2} s", app.animation.period));
                } else {
                    ui.add(
                        egui::Slider::new(&mut app.animation.period, 0.5..=10.0)
                            .text("Period (s)")
                            .fixed_decimals(1),
                    );
                }
                ui.separator();
            }
            if app.display.mode == ResultViewMode::Contour {
                ui.horizontal(|ui| {
                    ui.label("Quantity:");
                    egui::ComboBox::from_id_salt("contour_quantity")
                        .selected_text(app.display.contour_quantity.label())
                        .show_ui(ui, |ui| {
                            for quantity in ContourQuantity::ALL {
                                ui.selectable_value(
                                    &mut app.display.contour_quantity,
                                    quantity,
                                    quantity.label(),
                                );
                            }
                        });
                });
                ui.add(
                    egui::Slider::new(&mut app.display.contour_bands, 2..=16).text("Contour bands"),
                );
                ui.label(
                    theme::small("Banded colour map; values coloured by magnitude.")
                        .color(text.help),
                );
                ui.separator();
            }
            ui.checkbox(&mut app.display.show_local_axes, "Local axes (selected)");
            ui.checkbox(&mut app.display.show_grid, "Ground grid");
            ui.checkbox(&mut app.display.show_global_axes, "Global axes");
            ui.checkbox(&mut app.display.show_node_labels, "Node labels");
            ui.checkbox(&mut app.display.show_member_labels, "Element labels");
            ui.separator();
            ui.label(theme::body("Internal-force diagrams").strong());
            //  Envelopes draw both per-position bounds (`max` / `min`), so the
            //  toggle is available for every displayed result — case, linear
            //  combination or envelope.
            ui.checkbox(&mut app.display.show_diagrams, "Show diagrams");
            ui.add_enabled_ui(app.display.show_diagrams, |ui| {
                ui.checkbox(&mut app.display.diagram_moment, "Moment (M)");
                ui.checkbox(&mut app.display.diagram_shear, "Shear (V)");
                ui.checkbox(&mut app.display.diagram_axial, "Axial (N)");
                ui.checkbox(&mut app.display.diagram_all_members, "All members");
                ui.add(egui::Slider::new(&mut app.display.diagram_scale, 0.1..=5.0).text("Scale"));
            });
        });
}

// ──── Add node / member ——————————————————————————————————————————————————————————————————————————————————————————————————————
fn show_add_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    egui::CollapsingHeader::new("Add")
        .default_open(true)
        .show(ui, |ui| {
            ui.label(format!("Add node ({}):", app.units.length_label()));
            let node_field = entry_width(ui);
            ui.horizontal_wrapped(|ui| {
                ui.label("x:");
                ui.add(egui::TextEdit::singleline(&mut app.new_node_x).desired_width(node_field));
                ui.label("y:");
                ui.add(egui::TextEdit::singleline(&mut app.new_node_y).desired_width(node_field));
                ui.label("z:");
                ui.add(egui::TextEdit::singleline(&mut app.new_node_z).desired_width(node_field));
                if ui.button("Add node").clicked() {
                    app.add_node_from_input();
                }
            });
            ui.horizontal(|ui| {
                let label = if app.insert_node_mode {
                    "Stop interactive"
                } else {
                    "Interactive\u{2026}"
                };
                if ui.button(label).clicked() {
                    app.insert_node_mode = !app.insert_node_mode;
                }
                if app.insert_node_mode {
                    ui.label(
                        egui::RichText::new("Click in viewport to place nodes; Esc to exit")
                            .small(),
                    );
                }
            });
            ui.separator();
            ui.label("Add member:");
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
                if ui.button("Add member").clicked() {
                    app.add_member_from_input();
                }
            });
        });
}

// ──── Selection: geometry & supports (Model module) ——————————————————————————————————————————————
fn show_selection_geometry(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let set = app.selected.clone();
    egui::CollapsingHeader::new("Selection")
        .default_open(true)
        .show(ui, |ui| match set.single() {
            Some(SelectionState::Node(id)) => show_node_geometry(app, ui, id),
            Some(SelectionState::Member(id)) => show_member_geometry(app, ui, id),
            // A selected shell (mutually exclusive with the node/member
            // selection) shows the shell property panel.
            _ if set.is_empty() && app.selected_solid().is_some() => {
                let solid = app.selected_solid().expect("checked in the guard");
                super::solids::show_solid_property_panel(app, ui, solid);
            }
            _ if set.is_empty() && app.selected_shell().is_some() => {
                let shell = app.selected_shell().expect("checked in the guard");
                super::shells::show_shell_property_panel(app, ui, shell);
            }
            _ if set.is_empty() => {
                ui.label("Nothing selected. Click a node, member, shell or solid.");
            }
            _ => show_multi_selection(app, ui, &set),
        });
}

/// Compact summary + bulk actions shown when more than one entity is selected. /// /// Replaces the per-entity detail fields (which are meaningless for a mixed /// selection) with the actions that *are* meaningful in bulk: delete the whole /// selection in one undo step, hide it, or route to the Section module when the ///selection contains members.
fn show_multi_selection(app: &mut ViewportApp, ui: &mut egui::Ui, set: &SelectionSet) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.strong(format!("{} entities selected", set.len()));
    ui.label(format!(
        "{} node(s), {} member(s)",
        set.node_count(),
        set.member_count()
    ));
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        if ui
            .button("Delete")
            .on_hover_text("Delete the whole selection (single undo step)")
            .clicked()
        {
            app.delete_selection();
        }
        if ui
            .button("Hide")
            .on_hover_text("Hide the whole selection (view only)")
            .clicked()
        {
            app.hide_selected();
        }
    });
    if set.member_count() > 0 && ui.button("Assign section\u{2026}").clicked() {
        app.module = WorkModule::Properties;
    }

    // A short, deterministic preview of what is selected.
    let preview: Vec<String> = set
        .iter()
        .take(8)
        .map(|s| match s {
            SelectionState::Node(id) => format!("N{}", id.0),
            SelectionState::Member(id) => format!("M{}", id.0),
            SelectionState::None => String::new(),
        })
        .collect();
    if !preview.is_empty() {
        let more = set.len().saturating_sub(preview.len());
        let suffix = if more > 0 {
            format!(" \u{2026} (+{more})")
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
    ui.strong(format!("Node N{}", id.0));
    let mut changed = false;
    let mut new_coords = (0.0, 0.0, 0.0);
    if let Some(model) = app.project.model.as_ref()
        && let Some(node) = model.node(id)
    {
        let mut x = node.x;
        let mut y = node.y;
        let mut z = node.z;
        let mut drag_stopped = false;
        ui.horizontal_wrapped(|ui| {
            ui.label("x:");
            let r = ui.add(egui::DragValue::new(&mut x).speed(0.1).range(-1e6..=1e6));
            drag_stopped |= r.drag_stopped();
            ui.label("y:");
            let r = ui.add(egui::DragValue::new(&mut y).speed(0.1).range(-1e6..=1e6));
            drag_stopped |= r.drag_stopped();
            ui.label("z:");
            let r = ui.add(egui::DragValue::new(&mut z).speed(0.1).range(-1e6..=1e6));
            drag_stopped |= r.drag_stopped();
        });
        if drag_stopped && (x, y, z) != (node.x, node.y, node.z) {
            changed = true;
            new_coords = (x, y, z);
        }
    }
    if changed && let Some(model) = app.project.model.as_ref() {
        let mut candidate = model.clone();
        match candidate.update_node(id, new_coords.0, new_coords.1, new_coords.2) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, format!("Edit node N{}", id.0));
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
            ui.label(format!(
                "Position: ({:.3}, {:.3}, {:.3}) m",
                p[0], p[1], p[2]
            ));
        }
        if let Some(r) = app.analysis_result() {
            let disp = Dof3D::ALL.map(|d| r.displacement(idx, d).unwrap_or(0.0));
            ui.label("Displacement:");
            ui.label(format!(
                "  u = ({}, {}, {})",
                fmt(disp[0]),
                fmt(disp[1]),
                fmt(disp[2])
            ));
            ui.label(format!(
                "  \u{03b8} = ({}, {}, {})",
                fmt(disp[3]),
                fmt(disp[4]),
                fmt(disp[5])
            ));
            let reac = Dof3D::ALL.map(|d| r.reaction(idx, d).unwrap_or(0.0));
            ui.label("Reaction:");
            ui.label(format!(
                "  R = ({}, {}, {})",
                fmt(reac[0]),
                fmt(reac[1]),
                fmt(reac[2])
            ));
            ui.label(format!(
                "  M = ({}, {}, {})",
                fmt(reac[3]),
                fmt(reac[4]),
                fmt(reac[5])
            ));
        }
    }

    // ──── Support editing ————
    ui.separator();
    ui.label("Support:");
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
    ui.label(format!(
        "Current: {}",
        if has_support {
            new_spec.label()
        } else {
            "Free (no support)"
        }
    ));
    ui.horizontal_wrapped(|ui| {
        if ui.button("Fixed").clicked() {
            new_spec = SupportSpec::fixed();
            support_changed = true;
        }
        if ui.button("Pinned").clicked() {
            new_spec = SupportSpec::pinned();
            support_changed = true;
        }
        if ui.button("Custom").clicked() {
            if !has_support {
                new_spec = SupportSpec::free();
            }
            support_changed = true;
        }
        if has_support && ui.button("Clear").clicked() {
            clear_clicked = true;
        }
    });
    if has_support || support_changed {
        ui.label("DOFs (checked = constrained, value = prescribed displacement):");
        let mut dof_changed = false;
        for dof in Dof3D::ALL {
            let mut constrained = new_spec.dof(dof).is_some();
            ui.horizontal(|ui| {
                if ui.checkbox(&mut constrained, dof.name()).changed() {
                    new_spec.set_dof(dof, if constrained { Some(0.0) } else { None });
                    dof_changed = true;
                }
                if constrained {
                    let mut value = new_spec.dof(dof).unwrap_or(0.0);
                    let drag = egui::DragValue::new(&mut value)
                        .speed(0.001)
                        .range(-1e3..=1e3)
                        .suffix(" m");
                    if ui.add(drag).changed() {
                        new_spec.set_dof(dof, Some(value));
                        dof_changed = true;
                    }
                }
            });
        }
        if dof_changed {
            support_changed = true;
        }

        let mut use_skew = new_spec.skew_angle().is_some();
        ui.horizontal(|ui| {
            if ui.checkbox(&mut use_skew, "Skew (rotate about Z)").changed() {
                new_spec.set_skew_angle(if use_skew { Some(0.0) } else { None });
                support_changed = true;
            }
            if use_skew {
                let mut angle = new_spec.skew_angle().unwrap_or(0.0);
                let drag = egui::DragValue::new(&mut angle)
                    .speed(1.0)
                    .range(-180.0..=180.0)
                    .suffix("°");
                if ui.add(drag).changed() {
                    new_spec.set_skew_angle(Some(angle));
                    support_changed = true;
                }
            }
        });
    }
    if clear_clicked {
        if let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match candidate.clear_support(id) {
                Ok(()) => {
                    if candidate.revision() != model.revision() {
                        app.commit_edit(candidate, format!("Clear support N{}", id.0));
                        app.messages
                            .push(viewport_poc::app_state::AppMessage::info(format!(
                                "Cleared support at node N{}",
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
                    app.commit_edit(candidate, format!("Support N{}", id.0));
                }
            }
            Err(e) => app
                .messages
                .push(viewport_poc::app_state::AppMessage::error(e.message())),
        }
    }
    if ui.button("Delete node").clicked()
        && let Some(model) = app.project.model.as_ref()
    {
        let mut candidate = model.clone();
        match candidate.delete_node(id) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, format!("Delete node N{}", id.0));
                    app.clear_selection();
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::info(format!(
                            "Deleted node N{}",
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
fn all_released(releases: &[bool; 12]) -> bool {
    releases.iter().all(|&r| r)
}
fn show_member_geometry(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    id: viewport_poc::edit_model::MemberId,
) {
    ui.strong(format!("Member M{}", id.0));
    if let Some(s) = &app.scene
        && let Some(idx) = s.member_index(id)
    {
        if let Some(&(ni, nj)) = s.member_nodes.get(idx) {
            ui.label(format!(
                "Nodes: N{} \u{2192} N{}",
                s.node_ids[ni].0, s.node_ids[nj].0
            ));
        }
        if let Some(len) = s.member_length(idx) {
            ui.label(format!(
                "Length: {:.4} {}",
                app.units.len(len),
                app.units.length_label()
            ));
        }
    }
    app.sync_member_edit_buffer(id);

    // ──── Section / Material editing ————
    ui.collapsing("Section / Material", |ui| {
        // Table identity: assign an existing entry through the normal commit
        // path.  The properties beside it are read-only derived values.
        let (current_section, current_material, sections, materials, derived) = {
            match app
                .project
                .model
                .as_ref()
                .and_then(|model| model.member(id).map(|member| (model, member)))
            {
                Some((model, member)) => (
                    member.section_id,
                    member.material_id,
                    model
                        .sections()
                        .iter()
                        .map(|s| (s.id, s.name.clone()))
                        .collect::<Vec<_>>(),
                    model
                        .materials()
                        .iter()
                        .map(|m| (m.id, m.name.clone()))
                        .collect::<Vec<_>>(),
                    (
                        member.section.E(),
                        member.section.G(),
                        member.section.area(),
                        member.section.iy(),
                        member.section.iz(),
                        member.section.j(),
                        member.density,
                    ),
                ),
                None => return,
            }
        };
        let mut chosen_section = current_section;
        let mut chosen_material = current_material;
        ui.horizontal(|ui| {
            ui.label("Section:");
            let section_text = current_section
                .and_then(|sid| sections.iter().find(|(id, _)| *id == sid))
                .map(|(sid, name)| format!("S{} {name}", sid.0))
                .unwrap_or_else(|| "(manual)".to_string());
            egui::ComboBox::from_id_salt("member_section_table_picker")
                .selected_text(section_text)
                .show_ui(ui, |ui| {
                    for (sid, name) in &sections {
                        ui.selectable_value(
                            &mut chosen_section,
                            Some(*sid),
                            format!("S{} {name}", sid.0),
                        );
                    }
                });
            ui.label("Material:");
            let material_text = current_material
                .and_then(|mid| materials.iter().find(|(id, _)| *id == mid))
                .map(|(mid, name)| format!("Mat{} {name}", mid.0))
                .unwrap_or_else(|| "(manual)".to_string());
            egui::ComboBox::from_id_salt("member_material_table_picker")
                .selected_text(material_text)
                .show_ui(ui, |ui| {
                    for (mid, name) in &materials {
                        ui.selectable_value(
                            &mut chosen_material,
                            Some(*mid),
                            format!("Mat{} {name}", mid.0),
                        );
                    }
                });
        });
        if chosen_section != current_section
            && let Some(section) = chosen_section {
                match app.assign_section_to_members(&[id], section) {
                    Ok(()) => app.sync_member_edit_buffer(id),
                    Err(error) => app
                        .messages
                        .push(viewport_poc::app_state::AppMessage::error(error)),
                }
            }
        if chosen_material != current_material
            && let Some(material) = chosen_material {
                match app.assign_material_to_members(&[id], material) {
                    Ok(()) => app.sync_member_edit_buffer(id),
                    Err(error) => app
                        .messages
                        .push(viewport_poc::app_state::AppMessage::error(error)),
                }
            }
        ui.label(theme::small(format!(
            "Derived: A={:.4e}  Iy={:.4e}  Iz={:.4e}  J={:.4e}  |  E={:.4e}  G={:.4e}  \u{03c1}={:.0}",
            derived.2, derived.3, derived.4, derived.5, derived.0, derived.1, derived.6
        )));
        ui.separator();
        if current_section.is_none() {
            ui.label(
                theme::small(
                    "\u{26a0} This member uses manual values and is detached from the section table.",
                )
                .color(TextPalette::for_theme(app.dark_mode).stale),
            );
        } else {
            ui.label(theme::small(
                "Editing a scalar below detaches the member from the table.",
            ));
        }
        egui::Grid::new("member_section_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label("E (Pa):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.e)
                        .speed(1e8)
                        .range(1.0..=1e12),
                );
                ui.end_row();
                ui.label("G (Pa):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.g)
                        .speed(1e8)
                        .range(1.0..=1e12),
                );
                ui.end_row();
                ui.label("A (m\u{00b2}):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.area)
                        .speed(1e-5)
                        .range(1e-12..=1.0),
                );
                ui.end_row();
                ui.label("Iy (m\u{2074}):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.iy)
                        .speed(1e-8)
                        .range(1e-15..=1.0),
                );
                ui.end_row();
                ui.label("Iz (m\u{2074}):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.iz)
                        .speed(1e-8)
                        .range(1e-15..=1.0),
                );
                ui.end_row();
                ui.label("J (m\u{2074}):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.j)
                        .speed(1e-8)
                        .range(1e-15..=1.0),
                );
                ui.end_row();
            });
    });

    //  ──── End releases (pins) ————————————————————————————————————————————————————————————————————————————————————————
    // MIDAS-style member end release: a released rotation transmits no moment.  The freed rotation is only restrained by the joint's other members (or a support), so releasing both ends of a lone member is a mechanism ——the label warns about exactly that.
    ui.collapsing("End Releases", |ui| {
        let current = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.member_releases(id))
            .unwrap_or([false; 12]);
        let mut releases = current;
        let mut changed = false;
        egui::Grid::new("member_release_grid")
            .num_columns(7)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                ui.strong("");
                ui.strong("Ux");
                ui.strong("Uy");
                ui.strong("Uz");
                ui.strong("Rx");
                ui.strong("Ry");
                ui.strong("Rz");
                ui.end_row();
                for (label, base) in [("End i", 0usize), ("End j", 6usize)] {
                    ui.strong(label);
                    for k in 0..6 {
                        if ui.checkbox(&mut releases[base + k], "").changed() {
                            changed = true;
                        }
                    }
                    ui.end_row();
                }
            });
        let label = EditModel::release_label(releases);
        ui.label(match label {
            None => theme::small("Rigid connection at both ends.")
                .color(TextPalette::for_theme(app.dark_mode).help),
            Some(l) => theme::small(format!(
                "{l} \u{2014} no force/moment transferred at the released end(s)."
            )),
        });
        if all_released(&releases) {
            ui.label(
                theme::small(
                    "\u{26a0} All DOFs released: the member is disconnected from the nodes.",
                )
                .color(TextPalette::for_theme(app.dark_mode).stale),
            );
        }
        if changed && let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match candidate.set_member_releases(id, releases) {
                Ok(()) => {
                    if candidate.revision() != model.revision() {
                        app.commit_edit(candidate, format!("Releases M{}", id.0));
                    }
                }
                Err(e) => app
                    .messages
                    .push(viewport_poc::app_state::AppMessage::error(e.message())),
            }
        }
    });

    //  ──── Rigid end offsets ————————————————————————————————————————————————————————————————————————————————————————
    ui.collapsing("Rigid End Offsets", |ui| {
        let current = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.member_offsets(id))
            .unwrap_or([0.0; 6]);
        let mut offsets = current;
        let mut changed = false;
        egui::Grid::new("member_offset_grid")
            .num_columns(4)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                ui.strong("");
                ui.strong("x");
                ui.strong("y");
                ui.strong("z");
                ui.end_row();
                for (label, base) in [("End i", 0usize), ("End j", 3usize)] {
                    ui.strong(label);
                    for k in 0..3 {
                        if ui
                            .add(
                                egui::DragValue::new(&mut offsets[base + k])
                                    .speed(0.01)
                                    .suffix(" m"),
                            )
                            .changed()
                        {
                            changed = true;
                        }
                    }
                    ui.end_row();
                }
            });
        if offsets.iter().all(|&v| v == 0.0) {
            ui.label(
                theme::small("No rigid zones — flexible ends at the nodes.")
                    .color(TextPalette::for_theme(app.dark_mode).help),
            );
        }
        if changed && let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match candidate.set_member_offsets(id, offsets) {
                Ok(()) => {
                    if candidate.revision() != model.revision() {
                        app.commit_edit(candidate, format!("Offsets M{}", id.0));
                    }
                }
                Err(e) => app
                    .messages
                    .push(viewport_poc::app_state::AppMessage::error(e.message())),
            }
        }
    });

    //  ──── Tapered section (end j) ————————————————————————————————————————————————————————————————————————————————————————
    ui.collapsing("Tapered Section", |ui| {
        let current = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.member_section_j(id));
        let mut enabled = current.is_some();
        let mut sec_vals = current.map(|s| {
            [
                s.E(),
                s.G(),
                s.area(),
                s.iy(),
                s.iz(),
                s.j(),
            ]
        })
        .unwrap_or_else(|| {
            let s = app
                .project
                .model
                .as_ref()
                .and_then(|m| m.member(id))
                .map(|m| m.section)
                .unwrap_or_else(|| {
                    structural_analysis::FrameSection3D::new(
                        200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6,
                    ).unwrap()
                });
            [s.E(), s.G(), s.area(), s.iy(), s.iz(), s.j()]
        });

        if ui.checkbox(&mut enabled, "Tapered (non-prismatic)").changed() && !enabled {
            if let Some(model) = app.project.model.as_ref() {
                let mut candidate = model.clone();
                if candidate.set_member_section_j(id, None).is_ok() {
                    app.commit_edit(candidate, format!("Clear tapered M{}", id.0));
                }
            }
            return;
        }

        if !enabled {
            ui.label(
                theme::small("Uniform section — constant along the member.")
                    .color(TextPalette::for_theme(app.dark_mode).help),
            );
            return;
        }

        let mut changed = false;
        egui::Grid::new("member_tapered_grid")
            .num_columns(2)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                for (label, idx) in [
                    ("E", 0usize),
                    ("G", 1),
                    ("Area", 2),
                    ("Iy", 3),
                    ("Iz", 4),
                    ("J", 5),
                ] {
                    ui.label(format!("{label}:"));
                    if ui
                        .add(
                            egui::DragValue::new(&mut sec_vals[idx])
                                .speed(0.01)
                                .range(1e-12..=1e12),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    ui.end_row();
                }
            });

        if changed && let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match structural_analysis::FrameSection3D::new(
                sec_vals[0],
                sec_vals[1],
                sec_vals[2],
                sec_vals[3],
                sec_vals[4],
                sec_vals[5],
            ) {
                Ok(sec) => {
                    if candidate.set_member_section_j(id, Some(sec)).is_ok() {
                        app.commit_edit(candidate, format!("Tapered M{}", id.0));
                    }
                }
                Err(e) => app
                    .messages
                    .push(viewport_poc::app_state::AppMessage::error(format!("{e:?}"))),
            }
        }
    });

    // ──── Reference vector editing ————
    ui.collapsing("Reference Vector", |ui| {
        egui::Grid::new("member_refvec_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label("ref_x:");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.ref_x)
                        .speed(0.1)
                        .range(-10.0..=10.0),
                );
                ui.end_row();
                ui.label("ref_y:");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.ref_y)
                        .speed(0.1)
                        .range(-10.0..=10.0),
                );
                ui.end_row();
                ui.label("ref_z:");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.ref_z)
                        .speed(0.1)
                        .range(-10.0..=10.0),
                );
                ui.end_row();
            });
    });
    ui.horizontal_wrapped(|ui| {
        if ui.button("Apply Changes").clicked() {
            app.apply_member_edit(id);
        }
        if ui.button("Reset").clicked() {
            app.reset_member_edit(id);
        }
    });
    if ui.button("Delete member").clicked()
        && let Some(model) = app.project.model.as_ref()
    {
        let mut candidate = model.clone();
        match candidate.delete_member(id) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, format!("Delete member M{}", id.0));
                    app.clear_selection();
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::info(format!(
                            "Deleted member M{}",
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
                self.commit_edit(candidate, format!("Add load case {name}"));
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
                self.commit_edit(candidate, format!("Delete load case {name}"));
                Ok(())
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Duplicate a load case and all its loads (undoable engineering edit).
    pub(crate) fn duplicate_load_case(
        &mut self,
        source: LoadCaseId,
        name: &str,
    ) -> Result<LoadCaseId, String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let source_name = model
            .load_case(source)
            .map(|c| c.name.clone())
            .unwrap_or_else(|| format!("#{}", source.0));
        let mut candidate = model.clone();
        match candidate.duplicate_load_case(source, name) {
            Ok(id) => {
                self.commit_edit(
                    candidate,
                    format!("Duplicate load case {source_name} \u{2192} {name}"),
                );
                Ok(id)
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

    ///Add a load combination (undoable engineering edit).
    pub(crate) fn add_load_combination(&mut self, name: &str) -> Result<LoadCaseId, String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        match candidate.add_load_combination(name) {
            Ok(id) => {
                self.commit_edit(candidate, format!("Add load combination {name}"));
                Ok(id)
            }
            Err(e) => Err(e.message()),
        }
    }

    ///Auto-generate load combinations from the current load cases using
    /// the selected design standard (GB 50068 / ASCE 7).
    ///
    /// Classifies each load case by name, generates standard ULS/SLS
    /// combinations, and inserts them in a single undoable edit.
    /// Returns the number of combinations generated.
    pub(crate) fn auto_generate_combinations(&mut self) -> Result<usize, String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let cases: Vec<(LoadCaseId, &str)> = model
            .load_cases()
            .iter()
            .map(|c| (c.id, c.name.as_str()))
            .collect();
        let generated = auto_combo::generate_combinations(&cases, self.auto_combo_standard);
        if generated.is_empty() {
            return Err(
                "No recognisable load-case types found (name cases Dead/Live/Wind/Seismic/Snow/Temperature)"
                    .into(),
            );
        }
        let mut candidate = model.clone();
        let count = generated.len();
        for combo in generated {
            let id = candidate
                .add_load_combination(&combo.name)
                .map_err(|e| e.message())?;
            candidate
                .set_combination_terms(id, combo.terms)
                .map_err(|e| e.message())?;
        }
        self.commit_edit(candidate, "Auto-generate load combinations");
        Ok(count)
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

    ///Switch a combination between [`CombinationKind::Linear`] and
    ///[`CombinationKind::Envelope`] (one undo entry).
    ///
    /// The model keeps **both** lists, so switching is lossless: the linear
    /// terms stay stored while the envelope is active and the envelope sources
    /// stay stored while the linear combination is active.  Nothing is staged
    /// here, so a switch can never drop an already committed list.
    pub(crate) fn set_combination_kind_edit(
        &mut self,
        id: LoadCaseId,
        kind: CombinationKind,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        candidate
            .set_combination_kind(id, kind)
            .map_err(|e| e.message())?;
        if candidate.revision() == model.revision() {
            return Ok(());
        }
        self.commit_edit(
            candidate,
            format!("Combination kind: {}", combination_kind_label(kind)),
        );
        Ok(())
    }

    ///Replace an envelope combination's ordered source list (one undo entry
    /// per call — the whole list, not one entry per row).
    ///
    /// The model validates the list (non-empty, existing references, no nested
    /// envelope, no duplicate); its error is returned **without committing**, so
    /// an invalid edit can only ever be shown, never stored.
    pub(crate) fn apply_envelope_sources(
        &mut self,
        id: LoadCaseId,
        sources: Vec<EnvelopeSourceRef>,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".into());
        };
        let mut candidate = model.clone();
        candidate
            .set_combination_envelope_sources(id, sources)
            .map_err(|e| e.message())?;
        if candidate.revision() == model.revision() {
            return Ok(());
        }
        self.commit_edit(candidate, "Edit envelope sources");
        Ok(())
    }
}

/// Load-case manager + load-combination editor (Load module). /// /// The active case drives every load editor in this panel (and the load /// symbols drawn in the viewport); combinations are staged in a buffer and /// applied explicitly, so an abandoned edit never silently changes results. /// /// All model reads are snapshotted into owned values first: the immediate- /// mode body below needs `&mut ViewportApp` for its handlers, so no borrow of ///`project.model` may stay live across them.
fn show_load_cases(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);

    // ── Snapshot ──
    let Some(model) = app.project.model.as_ref() else {
        ui.label(theme::header("Load cases"));
        ui.label(egui::RichText::new("No model loaded.").color(text.help));
        return;
    };
    let active = model.active_case();
    let cases: Vec<(LoadCaseId, String, bool)> = model
        .load_cases()
        .iter()
        .map(|c| (c.id, c.name.clone(), c.self_weight))
        .collect();
    let case_names: Vec<(LoadCaseId, String)> = model
        .load_cases()
        .iter()
        .map(|c| (c.id, c.name.clone()))
        .collect();
    let combos: Vec<(LoadCaseId, String, CombinationKind, String)> = model
        .combinations()
        .iter()
        .map(|c| {
            let summary = match c.kind {
                CombinationKind::Linear => c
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
                    .join(" + "),
                CombinationKind::Envelope => match c.envelope_sources.len() {
                    0 => "no sources".to_string(),
                    1 => "1 source".to_string(),
                    n => format!("{n} sources"),
                },
            };
            (c.id, c.name.clone(), c.kind, summary)
        })
        .collect();
    let name_of = |id: LoadCaseId| -> String {
        case_names
            .iter()
            .find(|(cid, _)| *cid == id)
            .map(|(_, n)| n.clone())
            .unwrap_or_else(|| format!("#{}", id.0))
    };

    //Combination being edited: (name, kind, envelope sources, dangling cases).
    let editing = app.editing_combination.and_then(|id| {
        model.combination(id).map(|c| {
            (
                c.name.clone(),
                c.kind,
                c.envelope_sources.clone(),
                model.dangling_combination_cases(id),
            )
        })
    });

    // ──── Active case ——————————————————————————————————————————————————————————————————————————————————————————————————————
    ui.label(theme::header("Load case"));
    for (id, name, sw) in &cases {
        ui.horizontal(|ui| {
            let selected = active == *id;
            if ui.selectable_label(selected, name.as_str()).clicked()
                && !selected
                && let Some(m) = app.project.model.as_mut()
            {
                let _ = m.set_active_case(*id);
                app.rebuild_scene_keep_camera();
            }
            ui.add_space(8.0);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let mut on = *sw;
                if ui.checkbox(&mut on, "Self weight").changed()
                    && let Err(e) = app.set_case_self_weight(*id, on)
                {
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::error(e));
                }
            });
        });
    }

    // ──── Case management ——————————————————————————————————————————————————————————————————————————————————————————————
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut app.new_case_name)
                .hint_text("New case name")
                .desired_width(entry_width(ui)),
        );
        if ui.button("Add").clicked() {
            let name = app.new_case_name.clone();
            if let Err(e) = app.add_load_case(&name) {
                app.messages
                    .push(viewport_poc::app_state::AppMessage::error(e));
            } else {
                app.new_case_name.clear();
            }
        }
        if ui
            .add_enabled(cases.len() > 1, egui::Button::new("Delete"))
            .on_disabled_hover_text("A model must keep at least one load case")
            .clicked()
            && let Err(e) = app.delete_load_case(active)
        {
            app.messages
                .push(viewport_poc::app_state::AppMessage::error(e));
        }
        if ui.button("Duplicate").clicked() {
            let name = if app.new_case_name.trim().is_empty() {
                let base = app
                    .project
                    .model
                    .as_ref()
                    .and_then(|m| m.load_case(active).map(|c| c.name.clone()))
                    .unwrap_or_else(|| "Case".to_string());
                format!("{base} (copy)")
            } else {
                app.new_case_name.clone()
            };
            if let Err(e) = app.duplicate_load_case(active, &name) {
                app.messages
                    .push(viewport_poc::app_state::AppMessage::error(e));
            } else {
                app.new_case_name.clear();
            }
        }
    });
    ui.separator();

    // ──── Load combinations ——————————————————————————————————————————————————————————————————————————————————————————
    ui.label(theme::header("Load combinations"));
    if combos.is_empty() {
        ui.label(
            egui::RichText::new("None \u{2014} combinations superpose load cases.")
                .color(text.help)
                .small(),
        );
    }
    for (id, name, kind, summary) in &combos {
        let selected_combo = app.editing_combination == Some(*id);
        let label = match kind {
            CombinationKind::Linear => format!("{name}  [{summary}]"),
            CombinationKind::Envelope => format!("ENV {name}  [{summary}]"),
        };
        if ui.selectable_label(selected_combo, label).clicked() && !selected_combo {
            //  Selecting a (re)loads the staging buffer from the model, so an
            // abandoned edit never writes anything.
            app.editing_combination = Some(*id);
            app.combo_terms_buffer = terms_buffer_from_model(app, *id);
        }
    }
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut app.new_combo_name)
                .hint_text("New combination name")
                .desired_width(entry_width(ui)),
        );
        if ui.button("Add").clicked() {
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
    ui.horizontal(|ui| {
        ui.label("Auto-gen:");
        egui::ComboBox::from_id_salt("auto_combo_standard")
            .selected_text(app.auto_combo_standard.label())
            .show_ui(ui, |ui| {
                for &std in &auto_combo::CombinationStandard::ALL {
                    ui.selectable_value(&mut app.auto_combo_standard, std, std.label());
                }
            });
        if ui.button("Generate").clicked() {
            match app.auto_generate_combinations() {
                Ok(n) => {
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::info(format!(
                            "Generated {n} load combinations"
                        )));
                }
                Err(e) => {
                    app.messages
                        .push(viewport_poc::app_state::AppMessage::error(e));
                }
            }
        }
    });

    // ──── Combination editor ————————————————————————————————————————————————————————————————————————————————————————
    if let (Some(combo_id), Some((name, kind, sources, danglers))) =
        (app.editing_combination, editing.as_ref())
    {
        let kind = *kind;
        ui.separator();
        ui.horizontal(|ui| {
            let heading = match kind {
                CombinationKind::Linear => format!("Terms of \u{201c}{name}\u{201d}"),
                CombinationKind::Envelope => format!("Sources of \u{201c}{name}\u{201d}"),
            };
            ui.label(theme::body(heading).strong());
            //  Kind selector: Linear / Envelope.  Switching goes through the
            //  model in ONE commit; both lists stay stored, so it is lossless.
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                egui::ComboBox::from_id_salt("combination_kind")
                    .selected_text(combination_kind_label(kind))
                    .width(96.0)
                    .show_ui(ui, |ui| {
                        for candidate in [CombinationKind::Linear, CombinationKind::Envelope] {
                            if ui
                                .selectable_label(
                                    kind == candidate,
                                    combination_kind_label(candidate),
                                )
                                .clicked()
                                && kind != candidate
                            {
                                match app.set_combination_kind_edit(combo_id, candidate) {
                                    Ok(()) => set_combo_error(ui, combo_id, None),
                                    Err(e) => set_combo_error(ui, combo_id, Some(e)),
                                }
                            }
                        }
                    });
            });
        });

        match kind {
            //  The linear factor editor is unchanged: staged terms + Apply.
            CombinationKind::Linear => {
                let mut remove_row = None;
                for (i, (case_id, factor)) in app.combo_terms_buffer.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt(format!("combo_term_case_{i}"))
                            .selected_text(name_of(*case_id))
                            .show_ui(ui, |ui| {
                                for (cid, cname) in &case_names {
                                    if ui
                                        .selectable_label(*case_id == *cid, cname.as_str())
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
                    if ui.button("Add term").clicked() {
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
                    if ui.button("Apply").clicked()
                        && let Err(e) = app.apply_combination_terms(combo_id, None, terms)
                    {
                        app.messages
                            .push(viewport_poc::app_state::AppMessage::error(e));
                    }
                    delete_combination_button(app, ui, combo_id);
                });
            }
            //  Envelope: an ordered source list; every click commits the whole
            //  list through the model (one undo entry per click).
            CombinationKind::Envelope => {
                show_envelope_sources(app, ui, combo_id, sources, &case_names, &combos);
            }
        }

        if !danglers.is_empty() {
            let ids: Vec<String> = danglers.iter().map(|d| format!("#{}", d.0)).collect();
            let noun = match kind {
                CombinationKind::Linear => "term(s)",
                CombinationKind::Envelope => "source(s)",
            };
            ui.label(
                egui::RichText::new(format!(
                    "Missing load case(s): {} \u{2014} fix or remove the {noun} to solve.",
                    ids.join(", ")
                ))
                .color(text.error),
            );
        }
    }

    // ──── Moving load (vehicle envelope) ————————————————————————————————————————————————————————————————————————
    ui.separator();
    ui.label(theme::header("Moving load (vehicle envelope)"));
    ui.label(
        egui::RichText::new("Lane = selected members (must be collinear & head-to-tail)")
            .color(text.help)
            .small(),
    );
    ui.horizontal(|ui| {
        ui.label(format!(
            "Lane members: {}",
            app.moving_load.lane_members.len()
        ));
        let selected_members: Vec<usize> = app
            .selected
            .members()
            .iter()
            .map(|id| id.0 as usize)
            .collect();
        if ui
            .add_enabled(
                !selected_members.is_empty(),
                egui::Button::new("Use selection"),
            )
            .on_disabled_hover_text("Select members in the viewport first")
            .clicked()
        {
            app.moving_load.lane_members = selected_members;
        }
        if ui.button("Clear lane").clicked() {
            app.moving_load.lane_members.clear();
        }
    });
    if !app.moving_load.lane_members.is_empty() {
        let ids: Vec<String> = app
            .moving_load
            .lane_members
            .iter()
            .map(|i| format!("M{i}"))
            .collect();
        ui.label(theme::mono(ids.join(", ")).color(text.help));
    }

    ui.add_space(2.0);

    ui.horizontal(|ui| {
        ui.label("Preset:");
        let selected_text = app
            .moving_load
            .vehicle_preset
            .map(|p| p.label())
            .unwrap_or("Custom");
        egui::ComboBox::from_id_salt("vehicle_preset_combo")
            .selected_text(selected_text)
            .show_ui(ui, |ui| {
                if ui
                    .selectable_label(app.moving_load.vehicle_preset.is_none(), "Custom")
                    .clicked()
                {
                    app.moving_load.vehicle_preset = None;
                    app.moving_load.uniform_load = None;
                }
                for &preset in &structural_analysis::VehiclePreset::ALL {
                    let is_selected = app.moving_load.vehicle_preset == Some(preset);
                    if ui.selectable_label(is_selected, preset.label()).clicked() {
                        app.moving_load.axles = preset.axle_list();
                        app.moving_load.uniform_load = preset.uniform_load_n_per_m();
                        app.moving_load.vehicle_preset = Some(preset);
                    }
                }
            });
    });
    if let Some(preset) = app.moving_load.vehicle_preset {
        ui.label(
            egui::RichText::new(preset.description())
                .color(text.help)
                .small(),
        );
        if let Some(udl) = app.moving_load.uniform_load {
            ui.label(
                egui::RichText::new(format!(
                    "Lane load: {:.1} kN/m (auto-applied to lane members in envelope)",
                    udl / 1e3
                ))
                .color(text.help)
                .small(),
            );
        }
    }

    ui.add_space(2.0);
    ui.label("Vehicle axles (offset m, load N):");
    let mut axle_remove = None;
    let mut axle_changed = false;
    for (i, (off, mag)) in app.moving_load.axles.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            ui.label(format!("#{}", i + 1));
            if ui.add(egui::DragValue::new(off).range(0.0..=100.0).suffix(" m")).changed() {
                axle_changed = true;
            }
            if ui.add(egui::DragValue::new(mag).range(-1e7..=1e7).suffix(" N")).changed() {
                axle_changed = true;
            }
            if ui.button("\u{2715}").clicked() {
                axle_remove = Some(i);
            }
        });
    }
    if let Some(i) = axle_remove {
        app.moving_load.axles.remove(i);
        axle_changed = true;
    }
    if ui.button("Add axle").clicked() {
        app.moving_load.axles.push((0.0, 50e3));
        axle_changed = true;
    }
    if axle_changed {
        app.moving_load.vehicle_preset = None;
    }

    ui.horizontal(|ui| {
        ui.label("Step");
        ui.add(
            egui::DragValue::new(&mut app.moving_load.step)
                .range(0.01..=10.0)
                .suffix(" m"),
        );
    });

    ui.horizontal(|ui| {
        ui.label("Response:");
        let current = app.moving_load.response_function;
        egui::ComboBox::from_id_salt("moving_load_response_fn")
            .selected_text(current.label())
            .show_ui(ui, |ui| {
                for rf in crate::ResponseFunction::ALL {
                    if ui.selectable_label(rf == current, rf.label()).clicked() && rf != current {
                        app.moving_load.response_function = rf;
                    }
                }
            });
    });

    let can_run = !app.moving_load.lane_members.is_empty()
        && !app.moving_load.axles.is_empty()
        && app.project.model.is_some();
    let can_run_il = !app.moving_load.lane_members.is_empty() && app.project.model.is_some();
    ui.horizontal(|ui| {
        if ui
            .add_enabled(can_run, egui::Button::new("Run envelope"))
            .on_disabled_hover_text("Define a lane (select members) and at least one axle")
            .clicked()
        {
            app.run_moving_load();
        }
        if ui
            .add_enabled(can_run_il, egui::Button::new("Run influence line"))
            .on_disabled_hover_text("Select lane members first")
            .clicked()
        {
            app.run_influence_line();
        }
    });

    if let Some((min_pos, min_val, max_pos, max_val)) = app.moving_load.min_max {
        ui.add_space(2.0);
        let rf_label = app.moving_load.response_function.label();
        ui.label(
            theme::mono(format!(
                "Envelope max: {:.4e} at s = {:.2} m\nEnvelope min: {:.4e} at s = {:.2} m\n({})",
                max_val, max_pos, min_val, min_pos, rf_label
            ))
            .color(text.label),
        );
        let n = app.moving_load.envelope.len();
        if n > 0 {
            ui.label(theme::small(format!("{n} samples")).color(text.help));
        }
        if app.moving_load.envelope.len() > 1 {
            super::xy_plot::single_curve(
                ui,
                "moving_envelope_plot",
                "s (m)",
                rf_label,
                &app.moving_load.envelope,
                egui::Color32::from_rgb(100, 180, 255),
                140.0,
            );
        }
    }

    if let Some((min_pos, min_val, max_pos, max_val)) = app.moving_load.influence_min_max {
        ui.add_space(2.0);
        let rf_label = app.moving_load.response_function.label();
        ui.label(
            theme::mono(format!(
                "IL max: {:.4e} at s = {:.2} m\nIL min: {:.4e} at s = {:.2} m\n({})",
                max_val, max_pos, min_val, min_pos, rf_label
            ))
            .color(text.label),
        );
        let n = app.moving_load.influence_line.len();
        if n > 0 {
            ui.label(theme::small(format!("{n} samples")).color(text.help));
        }
        if app.moving_load.influence_line.len() > 1 {
            super::xy_plot::single_curve(
                ui,
                "influence_line_plot",
                "s (m)",
                rf_label,
                &app.moving_load.influence_line,
                egui::Color32::from_rgb(200, 120, 220),
                140.0,
            );
        }
    }
}
fn terms_buffer_from_model(app: &ViewportApp, id: LoadCaseId) -> Vec<(LoadCaseId, f64)> {
    app.project
        .model
        .as_ref()
        .and_then(|m| m.combination(id))
        .map(|c| c.terms.iter().map(|t| (t.case, t.factor)).collect())
        .unwrap_or_default()
}

/// Label of the combination-kind selector.
fn combination_kind_label(kind: CombinationKind) -> &'static str {
    match kind {
        CombinationKind::Linear => "Linear",
        CombinationKind::Envelope => "Envelope",
    }
}

/// Shown when an envelope has no sources: the model cannot store such a list,
/// but a combination switched to `Envelope` starts empty, and solving will
/// refuse it until a source is added.
const EMPTY_ENVELOPE_HINT: &str = "No sources \u{2014} an envelope needs at least one load case or linear combination before it can be solved.";

/// Candidates offered by the envelope source picker.
///
/// Every load case, plus every **linear** combination except `self_id` itself:
/// an envelope may not nest another envelope, and a combination cannot be its
/// own source.  Order: cases first, then combinations, both in model order.
fn envelope_source_candidates(
    cases: &[(LoadCaseId, String)],
    combos: &[(LoadCaseId, String, CombinationKind, String)],
    self_id: LoadCaseId,
) -> Vec<(EnvelopeSourceRef, String)> {
    let mut candidates: Vec<(EnvelopeSourceRef, String)> = cases
        .iter()
        .map(|(id, name)| (EnvelopeSourceRef::Case(*id), name.clone()))
        .collect();
    candidates.extend(
        combos
            .iter()
            .filter(|(id, _, kind, _)| *id != self_id && *kind == CombinationKind::Linear)
            .map(|(id, name, _, _)| (EnvelopeSourceRef::Combination(*id), name.clone())),
    );
    candidates
}

/// Move the source at `index` one slot up (`-1`) or down (`+1`).
///
/// Returns `true` when the list changed; an out-of-range move is a no-op, so a
/// disabled up/down button can never corrupt the order.
fn move_source(sources: &mut [EnvelopeSourceRef], index: usize, delta: isize) -> bool {
    if index >= sources.len() {
        return false;
    }
    let target = index as isize + delta;
    if target < 0 || target as usize >= sources.len() {
        return false;
    }
    sources.swap(index, target as usize);
    true
}

/// Stable egui-memory key for the combination editor's inline error.
fn combo_error_id(id: LoadCaseId) -> egui::Id {
    egui::Id::new(("combo_editor_error", id.0))
}

/// The last edit error for `id`, shown inline until the next successful edit.
fn combo_error(ui: &egui::Ui, id: LoadCaseId) -> Option<String> {
    ui.data(|d| d.get_temp::<String>(combo_error_id(id)))
}

/// Store (or clear) the inline error for `id`.
fn set_combo_error(ui: &egui::Ui, id: LoadCaseId, message: Option<String>) {
    ui.data_mut(|d| match message {
        Some(message) => {
            d.insert_temp(combo_error_id(id), message);
        }
        None => {
            d.remove_temp::<String>(combo_error_id(id));
        }
    });
}

/// Commit an envelope source list; a refusal is shown inline and **not**
/// committed (the model is the single validator, so the UI cannot store an
/// invalid list).
fn commit_envelope_sources(
    app: &mut ViewportApp,
    ui: &egui::Ui,
    id: LoadCaseId,
    sources: Vec<EnvelopeSourceRef>,
) {
    match app.apply_envelope_sources(id, sources) {
        Ok(()) => set_combo_error(ui, id, None),
        Err(error) => set_combo_error(ui, id, Some(error)),
    }
}

/// Delete the combination being edited (undoable; clears the editor).
fn delete_combination_button(app: &mut ViewportApp, ui: &mut egui::Ui, id: LoadCaseId) {
    if ui.button("Delete").clicked() {
        if let Err(e) = app.delete_load_combination(id) {
            app.messages
                .push(viewport_poc::app_state::AppMessage::error(e));
        }
        set_combo_error(ui, id, None);
        app.editing_combination = None;
        app.combo_terms_buffer.clear();
    }
}

/// Ordered envelope-source editor: rows with up/down/remove, two filtered
/// pickers, and the inline diagnostics.
///
/// The list is model-backed (no staging buffer): every click commits the whole
/// list via [`ViewportApp::apply_envelope_sources`], which is one undo entry.
fn show_envelope_sources(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    combo_id: LoadCaseId,
    sources: &[EnvelopeSourceRef],
    cases: &[(LoadCaseId, String)],
    combos: &[(LoadCaseId, String, CombinationKind, String)],
) {
    let text = TextPalette::for_theme(app.dark_mode);
    let source_name = |source: &EnvelopeSourceRef| -> String {
        match source {
            EnvelopeSourceRef::Case(id) => cases
                .iter()
                .find(|(cid, _)| cid == id)
                .map(|(_, name)| name.clone())
                .unwrap_or_else(|| format!("#{}", id.0)),
            EnvelopeSourceRef::Combination(id) => combos
                .iter()
                .find(|(cid, _, _, _)| cid == id)
                .map(|(_, name, _, _)| name.clone())
                .unwrap_or_else(|| format!("#{}", id.0)),
        }
    };

    ui.label(
        theme::small("Sources in priority order \u{2014} the first one wins a tie.")
            .color(text.help),
    );

    let mut remove_row = None;
    let mut move_row: Option<(usize, isize)> = None;
    for (i, source) in sources.iter().enumerate() {
        ui.horizontal(|ui| {
            ui.label(theme::small(format!("{}.", i + 1)).color(text.help));
            ui.label(theme::body(source_name(source)));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button("\u{2716}")
                    .on_hover_text("Remove source")
                    .clicked()
                {
                    remove_row = Some(i);
                }
                if ui
                    .add_enabled(i + 1 < sources.len(), egui::Button::new("\u{25bc}").small())
                    .on_hover_text("Move down (lower priority)")
                    .clicked()
                {
                    move_row = Some((i, 1));
                }
                if ui
                    .add_enabled(i > 0, egui::Button::new("\u{25b2}").small())
                    .on_hover_text("Move up (higher priority)")
                    .clicked()
                {
                    move_row = Some((i, -1));
                }
            });
        });
    }

    if let Some(i) = remove_row {
        let mut next = sources.to_vec();
        next.remove(i);
        if next.is_empty() {
            //  The model refuses an empty envelope: report it, commit nothing.
            set_combo_error(ui, combo_id, Some(EMPTY_ENVELOPE_HINT.to_string()));
        } else {
            commit_envelope_sources(app, ui, combo_id, next);
        }
    } else if let Some((i, delta)) = move_row {
        let mut next = sources.to_vec();
        if move_source(&mut next, i, delta) {
            commit_envelope_sources(app, ui, combo_id, next);
        }
    }

    //  Add pickers.  "Add combination…" offers *linear* combinations only and
    //  never the envelope being edited; duplicates stay selectable so the
    //  model's duplicate check surfaces inline instead of hiding silently.
    let candidates = envelope_source_candidates(cases, combos, combo_id);
    ui.horizontal(|ui| {
        for (caption, cases_only) in [
            ("Add case\u{2026}", true),
            ("Add combination\u{2026}", false),
        ] {
            egui::ComboBox::from_id_salt(("envelope_source_add", cases_only))
                .selected_text(caption)
                .width(entry_width(ui) * 1.4)
                .show_ui(ui, |ui| {
                    let mut offered = 0usize;
                    for (source, label) in candidates.iter().filter(|(source, _)| {
                        cases_only == matches!(source, EnvelopeSourceRef::Case(_))
                    }) {
                        offered += 1;
                        if ui.selectable_label(false, label).clicked() {
                            let mut next = sources.to_vec();
                            next.push(*source);
                            commit_envelope_sources(app, ui, combo_id, next);
                        }
                    }
                    if offered == 0 {
                        ui.label(theme::small("Nothing to add").color(text.help));
                    }
                });
        }
    });

    if sources.is_empty() && combo_error(ui, combo_id).is_none() {
        ui.label(egui::RichText::new(EMPTY_ENVELOPE_HINT).color(text.error));
    }
    if let Some(error) = combo_error(ui, combo_id) {
        ui.label(egui::RichText::new(format!("\u{2717} {error}")).color(text.error));
    }
    ui.horizontal(|ui| {
        delete_combination_button(app, ui, combo_id);
    });
}
fn show_selection_loads(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let set = app.selected.clone();
    show_load_cases(app, ui);
    ui.separator();
    egui::CollapsingHeader::new("Selection")
        .default_open(true)
        .show(ui, |ui| match set.single() {
            Some(SelectionState::Node(id)) => {
                ui.strong(format!("Node N{}", id.0));
                show_node_loads(app, ui, id);
            }
            Some(SelectionState::Member(id)) => {
                ui.strong(format!("Member M{}", id.0));
                show_member_loads(app, ui, id);
            }
            _ if set.is_empty() => {
                // A selected shell edits its pressure here (the shell property
                // panel itself lives in the Model module's Selection).  A
                // selected solid edits its body load.
                if let Some(solid) = app.selected_solid() {
                    super::solids::show_solid_body_load_panel(app, ui, solid);
                } else if let Some(shell) = app.selected_shell() {
                    super::shells::show_shell_pressure_panel(app, ui, shell);
                } else {
                    ui.label("Nothing selected. Click a node, member, shell or solid.");
                }
            }
            _ => {
                ui.strong(format!("{} entities selected", set.len()));
                ui.label(format!(
                    "{} node(s), {} member(s)",
                    set.node_count(),
                    set.member_count()
                ));
                ui.label(
                    egui::RichText::new("Select a single entity to edit its load.")
                        .color(text.help),
                );
            }
        });
}
fn show_node_loads(app: &mut ViewportApp, ui: &mut egui::Ui, id: viewport_poc::edit_model::NodeId) {
    ui.separator();
    // The grid edits the load in the active display units; the write at the
    // bottom converts back to SI.
    let units = app.units;
    ui.label(format!(
        "Nodal load (global coords, {} and {}):",
        units.force_label(),
        units.moment_label()
    ));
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
    // SI → display units for the fields.
    let mut disp = NodalLoadSpec::new(
        units.force(new_load.fx),
        units.force(new_load.fy),
        units.force(new_load.fz),
        units.moment(new_load.mx),
        units.moment(new_load.my),
        units.moment(new_load.mz),
    );
    let _ = &mut new_load;
    ui.label(format!(
        "Current: {}",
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
            ui.strong(format!("Force ({})", units.force_label()));
            ui.strong(format!("Moment ({})", units.moment_label()));
            ui.end_row();
            ui.label("x:");
            let r = ui.add(
                egui::DragValue::new(&mut disp.fx)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.drag_stopped() {
                load_changed = true;
            }
            ui.label("x:");
            let r = ui.add(
                egui::DragValue::new(&mut disp.mx)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.drag_stopped() {
                load_changed = true;
            }
            ui.end_row();
            ui.label("y:");
            let r = ui.add(
                egui::DragValue::new(&mut disp.fy)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.drag_stopped() {
                load_changed = true;
            }
            ui.label("y:");
            let r = ui.add(
                egui::DragValue::new(&mut disp.my)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.drag_stopped() {
                load_changed = true;
            }
            ui.end_row();
            ui.label("z:");
            let r = ui.add(
                egui::DragValue::new(&mut disp.fz)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.drag_stopped() {
                load_changed = true;
            }
            ui.label("z:");
            let r = ui.add(
                egui::DragValue::new(&mut disp.mz)
                    .speed(100.0)
                    .range(-1e12..=1e12),
            );
            if r.drag_stopped() {
                load_changed = true;
            }
            ui.end_row();
        });
    ui.horizontal(|ui| {
        if has_load && ui.button("Clear load").clicked() {
            clear_load_clicked = true;
        }
    });
    if clear_load_clicked {
        if let Some(model) = app.project.model.as_ref() {
            let mut candidate = model.clone();
            match candidate.clear_nodal_load(id) {
                Ok(()) => {
                    if candidate.revision() != model.revision() {
                        app.commit_edit(candidate, format!("Clear load N{}", id.0));
                        app.messages
                            .push(viewport_poc::app_state::AppMessage::info(format!(
                                "Cleared load at node N{}",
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
        // Display units → SI before the write.
        let si_load = NodalLoadSpec::new(
            units.newtons(disp.fx),
            units.newtons(disp.fy),
            units.newtons(disp.fz),
            units.newton_metres(disp.mx),
            units.newton_metres(disp.my),
            units.newton_metres(disp.mz),
        );
        match candidate.set_nodal_load(id, si_load) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    app.commit_edit(candidate, format!("Load N{}", id.0));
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
    app.sync_member_edit_buffer(id);

    // ──── Distributed load editing ————
    ui.collapsing("Distributed Load (local)", |ui| {
        ui.label(format!(
            "Uniform load in local coordinates ({}):",
            app.units.force_per_length_label()
        ));
        egui::Grid::new("member_load_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label("qx (axial):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.load_qx)
                        .speed(100.0)
                        .range(-1e8..=1e8),
                );
                ui.end_row();
                ui.label("qy (transverse):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.load_qy)
                        .speed(100.0)
                        .range(-1e8..=1e8),
                );
                ui.end_row();
                ui.label("qz (transverse):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.load_qz)
                        .speed(100.0)
                        .range(-1e8..=1e8),
                );
                ui.end_row();
            });
        if ui.button("Clear Load").clicked() {
            app.member_edit.load_qx = 0.0;
            app.member_edit.load_qy = 0.0;
            app.member_edit.load_qz = 0.0;
            app.apply_member_edit(id);
        }
    });

    // ──── Point load editing ————
    ui.collapsing("Point Loads (local)", |ui| {
        ui.label(format!(
            "Concentrated forces in local coordinates ({}):",
            app.units.force_label()
        ));
        let mut remove_idx = None;
        let mut add_new = false;
        for (i, pl) in app.member_edit.point_loads.iter_mut().enumerate() {
            ui.group(|ui| {
                egui::Grid::new(format!("point_load_grid_{i}"))
                    .num_columns(2)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("xi (position):");
                        ui.add(
                            egui::DragValue::new(&mut pl.xi)
                                .speed(0.05)
                                .range(0.0..=1.0)
                                .fixed_decimals(2),
                        );
                        ui.end_row();
                        ui.label("fx (axial):");
                        ui.add(
                            egui::DragValue::new(&mut pl.fx)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                        ui.label("fy (transverse):");
                        ui.add(
                            egui::DragValue::new(&mut pl.fy)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                        ui.label("fz (transverse):");
                        ui.add(
                            egui::DragValue::new(&mut pl.fz)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                    });
                if ui.button("Delete").clicked() {
                    remove_idx = Some(i);
                }
            });
        }
        if ui.button("Add Point Load").clicked() {
            add_new = true;
        }
        if ui.button("Clear All").clicked() {
            app.member_edit.point_loads.clear();
            app.apply_member_edit(id);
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

    // ──── Temperature load editing ————
    ui.collapsing("Temperature Load", |ui| {
        ui.label("Thermal load in local coordinates (SI units):");
        egui::Grid::new("member_temp_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label("ΔT (K):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.temp_delta_t)
                        .speed(1.0)
                        .range(-1e4..=1e4),
                );
                ui.end_row();
                ui.label("dT/dy (K/m):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.temp_grad_y)
                        .speed(1.0)
                        .range(-1e4..=1e4),
                );
                ui.end_row();
                ui.label("dT/dz (K/m):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.temp_grad_z)
                        .speed(1.0)
                        .range(-1e4..=1e4),
                );
                ui.end_row();
            });
        if ui.button("Clear").clicked() {
            app.member_edit.temp_delta_t = 0.0;
            app.member_edit.temp_grad_y = 0.0;
            app.member_edit.temp_grad_z = 0.0;
        }
    });

    // ──── Trapezoidal load editing ————
    ui.collapsing("Trapezoidal Load", |ui| {
        ui.label("Linearly varying transverse load (local y/z, N/m):");
        egui::Grid::new("member_trap_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                ui.label("qy_i (N/m):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.trap_qy_i)
                        .speed(100.0)
                        .range(-1e8..=1e8),
                );
                ui.end_row();
                ui.label("qy_j (N/m):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.trap_qy_j)
                        .speed(100.0)
                        .range(-1e8..=1e8),
                );
                ui.end_row();
                ui.label("qz_i (N/m):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.trap_qz_i)
                        .speed(100.0)
                        .range(-1e8..=1e8),
                );
                ui.end_row();
                ui.label("qz_j (N/m):");
                ui.add(
                    egui::DragValue::new(&mut app.member_edit.trap_qz_j)
                        .speed(100.0)
                        .range(-1e8..=1e8),
                );
                ui.end_row();
            });
        if ui.button("Clear").clicked() {
            app.member_edit.trap_qy_i = 0.0;
            app.member_edit.trap_qy_j = 0.0;
            app.member_edit.trap_qz_i = 0.0;
            app.member_edit.trap_qz_j = 0.0;
        }
    });

    ui.horizontal(|ui| {
        if ui.button("Apply Changes").clicked() {
            app.apply_member_edit(id);
        }
        if ui.button("Reset").clicked() {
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
    egui::CollapsingHeader::new(format!("Member M{} results", id.0))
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
                    egui::RichText::new("(no current result \u{2014} solve first)")
                        .color(text.stale),
                );
                return;
            };
            if let Ok(f) = r.member_end_forces(idx) {
                ui.label("Local end forces:");

                //  The 4-column force table is intentionally wider than a
                // narrow panel; scroll it rather than let it pin the panel open.
                egui::ScrollArea::horizontal().show(ui, |ui| {
                    forces_grid(ui, "local", f);
                });
            }
            if let Ok(f) = r.member_end_forces_global(idx) {
                ui.label("Global end forces:");
                egui::ScrollArea::horizontal().show(ui, |ui| {
                    forces_grid(ui, "global", &f);
                });
            }
            if let Ok((x, y, z)) = r.member_local_axes(idx) {
                ui.label("Local axes (in global coords):");
                ui.label(format!("  x = ({:.4}, {:.4}, {:.4})", x[0], x[1], x[2]));
                ui.label(format!("  y = ({:.4}, {:.4}, {:.4})", y[0], y[1], y[2]));
                ui.label(format!("  z = ({:.4}, {:.4}, {:.4})", z[0], z[1], z[2]));
            }
            show_section_stress(app, ui, idx);
        });
}

// ──── Section stress distribution (σ = N/A + Mz·y/Iz + My·z/Iy) —————————————————————————————————————
fn show_section_stress(app: &mut ViewportApp, ui: &mut egui::Ui, member_idx: usize) {
    egui::CollapsingHeader::new("Section stress \u{3c3} = N/A + Mz\u{00b7}y/Iz + My\u{00b7}z/Iy")
        .default_open(false)
        .show(ui, |ui| {
            let Some(s) = &app.scene else {
                return;
            };
            let Some(r) = app.project.analysis_result() else {
                ui.label("(no current result \u{2014} solve first)");
                return;
            };
            let Some(section) = s.member_section(member_idx) else {
                return;
            };
            let Some(length) = s.member_length(member_idx) else {
                return;
            };

            let area = section.area;
            let iy = section.iy;
            let iz = section.iz;
            if !(area > 0.0 && iy > 0.0 && iz > 0.0) {
                return;
            }

            let mut xi = app.stress_xi;
            ui.horizontal(|ui| {
                ui.label("Position:");
                ui.add(
                    egui::Slider::new(&mut xi, 0.0..=1.0)
                        .fixed_decimals(2)
                        .suffix("\u{3c7}"),
                );
            });
            app.stress_xi = xi;
            let x_pos = xi * length;
            ui.label(format!("x = {:.3} m ({:.0}%)", x_pos, xi * 100.0));

            let Some(forces) = s.member_section_forces(member_idx, xi, r) else {
                ui.label("(no section forces at this position)");
                return;
            };

            ui.separator();
            ui.label("Internal forces:");
            egui::Grid::new("section_stress_forces")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    ui.label("N (axial):");
                    ui.label(fmt(forces.n));
                    ui.end_row();
                    ui.label("My (bend y):");
                    ui.label(fmt(forces.my));
                    ui.end_row();
                    ui.label("Mz (bend z):");
                    ui.label(fmt(forces.mz));
                    ui.end_row();
                });

            ui.separator();
            ui.label("Section properties:");
            let (dim_y, dim_z) = viewport_poc::scene::equivalent_rectangle(area, iy, iz, length);
            let wy = section.wy;
            let wz = section.wz;
            let using_actual = wy > 0.0 && wz > 0.0;
            egui::Grid::new("section_stress_props")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    ui.label("A:");
                    ui.label(format!("{:.4e} m\u{00b2}", area));
                    ui.end_row();
                    ui.label("Iy:");
                    ui.label(format!("{:.4e} m\u{2074}", iy));
                    ui.end_row();
                    ui.label("Iz:");
                    ui.label(format!("{:.4e} m\u{2074}", iz));
                    ui.end_row();
                    if using_actual {
                        ui.label("Wy:");
                        ui.label(format!("{:.4e} m\u{00b3}", wy));
                        ui.end_row();
                        ui.label("Wz:");
                        ui.label(format!("{:.4e} m\u{00b3}", wz));
                        ui.end_row();
                    } else {
                        ui.label("Equiv. rect:");
                        ui.label(format!(
                            "{:.1}\u{00d7}{:.1} mm (y\u{00d7}z)",
                            dim_y * 1000.0,
                            dim_z * 1000.0
                        ));
                        ui.end_row();
                    }
                });

            ui.separator();
            let n = forces.n;
            let mz = forces.mz;
            let my = forces.my;
            let sigma_axial = n / area;
            let sigma_mz = if wz > 0.0 { mz / wz } else { mz * (dim_y / 2.0) / iz };
            let sigma_my = if wy > 0.0 { my / wy } else { my * (dim_z / 2.0) / iy };

            let corners = [
                ("+y,+z", sigma_axial + sigma_mz + sigma_my),
                ("+y,\u{2212}z", sigma_axial + sigma_mz - sigma_my),
                ("\u{2212}y,+z", sigma_axial - sigma_mz + sigma_my),
                ("\u{2212}y,\u{2212}z", sigma_axial - sigma_mz - sigma_my),
            ];
            let sigma_max = sigma_axial + sigma_mz.abs() + sigma_my.abs();
            let sigma_min = sigma_axial - sigma_mz.abs() - sigma_my.abs();

            ui.label(egui::RichText::new("Stress at extreme fibres:").strong());
            egui::Grid::new("section_stress_corners")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    for (label, sigma) in &corners {
                        ui.label(format!("  {}:", label));
                        ui.label(fmt(*sigma));
                        ui.end_row();
                    }
                });

            ui.separator();
            let text = TextPalette::for_theme(app.dark_mode);
            ui.horizontal(|ui| {
                ui.label("\u{3c3}_max:");
                let cmax = if sigma_max >= 0.0 {
                    text.ok
                } else {
                    text.stale
                };
                ui.label(egui::RichText::new(fmt(sigma_max)).color(cmax));
                ui.label("Pa");
            });
            ui.horizontal(|ui| {
                ui.label("\u{3c3}_min:");
                let cmin = if sigma_min < 0.0 { text.stale } else { text.ok };
                ui.label(egui::RichText::new(fmt(sigma_min)).color(cmin));
                ui.label("Pa");
            });

            let range = (sigma_max - sigma_min).abs();
            if range > 0.0 {
                ui.label(format!("Range: {:.4e} Pa ({:.2} MPa)", range, range / 1e6));
            }
        });
}

// ──── Camera ————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————
fn show_camera_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    egui::CollapsingHeader::new("Camera")
        .default_open(false)
        .show(ui, |ui| {
            ui.label(format!(
                "Target: ({:.2}, {:.2}, {:.2})",
                app.camera.target[0], app.camera.target[1], app.camera.target[2]
            ));
            ui.label(format!("Distance: {:.2} m", app.camera.distance));
            ui.label(format!(
                "Azimuth: {:.1}\u{00b0}",
                app.camera.azimuth.to_degrees()
            ));
            ui.label(format!(
                "Elevation: {:.1}\u{00b0}",
                app.camera.elevation.to_degrees()
            ));
            ui.label(format!("FOV: {:.1}\u{00b0}", app.camera.fov.to_degrees()));
            let proj_label = match app.camera.projection {
                viewport_poc::camera::Projection::Perspective => "Perspective",
                viewport_poc::camera::Projection::Orthographic => "Orthographic",
            };
            ui.label(format!("Projection: {proj_label}"));
            if ui.button("Toggle projection").clicked() {
                app.camera.toggle_projection();
            }
            if ui.button("Reset view").clicked() {
                app.camera.reset();
            }
            ui.separator();
            ui.label("Saved views:");
            if ui.button("Save current view").clicked() {
                let name = format!("View {}", app.saved_views.len() + 1);
                app.saved_views.push(viewport_poc::camera::NamedView {
                    name,
                    camera: app.camera.clone(),
                });
            }
            let mut apply_idx: Option<usize> = None;
            let mut delete_idx: Option<usize> = None;
            for (i, v) in app.saved_views.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(&v.name);
                    if ui.button("Apply").clicked() {
                        apply_idx = Some(i);
                    }
                    if ui.button("Delete").clicked() {
                        delete_idx = Some(i);
                    }
                });
            }
            if let Some(i) = apply_idx {
                if let Some(v) = app.saved_views.get(i) {
                    app.camera = v.camera.clone();
                }
            }
            if let Some(i) = delete_idx {
                if i < app.saved_views.len() {
                    app.saved_views.remove(i);
                }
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
            std::path::PathBuf::from("unused-settings.json"),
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
            let _ = ctx.run(input, |ctx| {
                show_inspector(&mut app, ctx);
            });
        }
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
    }

    /// Append every painted string in `shape` to `out`.
    fn collect_text(shape: &egui::epaint::Shape, out: &mut String) {
        match shape {
            egui::epaint::Shape::Text(text) => {
                out.push_str(text.galley.text());
                out.push('\n');
            }
            egui::epaint::Shape::Vec(shapes) => {
                for shape in shapes {
                    collect_text(shape, out);
                }
            }
            _ => {}
        }
    }

    /// Draw the panel and return every string painted.
    fn painted_text(
        ctx: &egui::Context,
        app: &mut ViewportApp,
        run: &viewport_poc::design::DesignRun,
    ) -> String {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1200.0, 800.0),
            )),
            ..Default::default()
        };
        let output = ctx.run(input, |ctx| {
            egui::SidePanel::left("inspector").show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| show_design_pointer(app, ui));
            });
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    crate::ui::design::show(ui, run, true);
                });
            });
        });
        let mut text = String::new();
        for clipped in &output.shapes {
            collect_text(&clipped.shape, &mut text);
        }
        text
    }

    /// One member must have **one** utilisation in the application.
    ///
    /// The inspector used to compute its own DCR from the end forces; for this
    /// simply supported UDL beam both end moments are zero, so it painted
    /// `0.000` while the Design tab (sampling mid-span) painted `qL²/8`.  This
    /// test renders the inspector pointer and the Design panel into one
    /// headless frame and counts occurrences of the panel's formatted
    /// utilisation: exactly one, and none of them in the inspector.
    #[test]
    fn exactly_one_utilisation_across_inspector_and_design_panel() {
        use viewport_poc::design::{DesignScope, run_design_checks};
        use viewport_poc::edit_model::{LoadCaseId, MemberUniformLoad3D, SupportSpec};
        use viewport_poc::scene::MemberLoadSet;

        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(10.0, 0.0, 0.0).unwrap();
        let member = m.add_member(a, b).unwrap();
        m.set_member_ref_vec(member, [0.0, 1.0, 0.0]).unwrap();
        // Pin at `i` (torsion restrained) and roller at `j`: a determinate beam.
        m.set_support(
            a,
            SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None]),
        )
        .unwrap();
        m.set_support(b, SupportSpec::pinned()).unwrap();
        m.set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -1000.0))
            .unwrap();
        // The design adapter reads a member's section from the section table,
        // and the table entry's name is its definition, so it must be named by
        // a designation the app can build.  A solid rectangle keeps this
        // test's numbers identical to the pre-definition adapter's.
        let rect = viewport_poc::section_def::SectionDef::from_designation("RECT 100×200")
            .expect("RECT 100×200 is a designation");
        let geo = rect.compute_geometry().unwrap().1;
        let section_id = m
            .add_section(rect.designation(), geo.area, geo.iy, geo.iz, 1.0e-6)
            .unwrap();
        m.assign_section(member, section_id).unwrap();
        app.project.load_model("udl".to_string(), m);
        app.rebuild_scene();
        app.run_solve();

        let model = app.project.model.as_ref().unwrap();
        let result = app.project.analysis_result().expect("solved");
        let loads = MemberLoadSet::from_case(model, LoadCaseId(0));
        let run = run_design_checks(model, result, &DesignScope::case("DL", &loads));
        assert_eq!(run.checked.len(), 1);
        let utilisation = run.checked[0].report.max_utilization;
        assert!(
            utilisation > 0.0,
            "a UDL beam has a mid-span moment, so its utilisation cannot be zero"
        );
        let formatted = format!("{utilisation:.3}");

        let ctx = egui::Context::default();
        let painted = painted_text(&ctx, &mut app, &run);
        assert_eq!(
            painted.matches(&formatted).count(),
            1,
            "expected exactly one `{formatted}` (the Design panel's), painted: {painted}"
        );

        // Pinpoint the inspector: it must carry no utilisation at all.
        let inspector_only = {
            let ctx = egui::Context::default();
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::pos2(0.0, 0.0),
                    egui::vec2(400.0, 800.0),
                )),
                ..Default::default()
            };
            let output = ctx.run(input, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| show_design_pointer(&mut app, ui));
            });
            let mut text = String::new();
            for clipped in &output.shapes {
                collect_text(&clipped.shape, &mut text);
            }
            text
        };
        assert!(
            !inspector_only.contains(&formatted) && !inspector_only.contains("DCR"),
            "the inspector must show no utilisation, painted: {inspector_only}"
        );
        assert!(
            inspector_only.contains("Design tab"),
            "the pointer must name the Design tab; painted: {inspector_only}"
        );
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
        use viewport_poc::edit_model::SupportSpec;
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
        let _ = ctx.run(input, |ctx| {
            show_inspector(&mut app, ctx);
        });

        //Drawing the panel must not mutate the model.
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        //Apply a release the way the panel does (clone + commit + undo).
        let releases = [
            false, false, false, false, false, false, false, false, false, true, true, true,
        ];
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
            Some([false; 12])
        );
    }

    // ── Member rigid end offsets (inspector surface) ──

    #[test]
    fn offset_panel_draws_and_edits_the_model() {
        use viewport_poc::edit_model::SupportSpec;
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
        let _ = ctx.run(input, |ctx| {
            show_inspector(&mut app, ctx);
        });

        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        let offsets = [0.1, 0.0, 0.0, -0.2, 0.0, 0.0];
        {
            let model = app.project.model.as_ref().unwrap();
            let mut candidate = model.clone();
            candidate.set_member_offsets(mid, offsets).unwrap();
            app.commit_edit(candidate, "Offsets M0");
        }
        assert_eq!(
            app.project.model.as_ref().unwrap().member_offsets(mid),
            Some(offsets)
        );
        assert_ne!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint
        );
        app.do_undo();
        assert_eq!(
            app.project.model.as_ref().unwrap().member_offsets(mid),
            Some([0.0; 6])
        );
    }

    // ── Member tapered section (inspector surface) ──

    #[test]
    fn tapered_panel_draws_and_edits_the_model() {
        use viewport_poc::edit_model::SupportSpec;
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
        let _ = ctx.run(input, |ctx| {
            show_inspector(&mut app, ctx);
        });

        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        let sec_j = structural_analysis::FrameSection3D::new(
            200e9, 80e9, 2e-3, 4e-6, 2e-6, 6e-6,
        )
        .unwrap();
        {
            let model = app.project.model.as_ref().unwrap();
            let mut candidate = model.clone();
            candidate.set_member_section_j(mid, Some(sec_j)).unwrap();
            app.commit_edit(candidate, "Tapered M0");
        }
        let restored = app
            .project
            .model
            .as_ref()
            .unwrap()
            .member_section_j(mid)
            .expect("section_j should be set");
        assert!((restored.area() - 2e-3).abs() < 1e-15);
        assert_ne!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint
        );
        app.do_undo();
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .member_section_j(mid)
                .is_none()
        );
    }

    // ── Envelope combination editing (B3b-1) ──

    /// Switching kind is one undo entry per switch and lossless: the linear
    /// terms and the envelope sources both stay in the model, so a round trip
    /// restores either list intact.
    #[test]
    fn switching_combination_kind_is_one_undo_step_and_lossless() {
        let (mut app, _) = beam_app();
        let dl = app.project.model.as_ref().unwrap().load_cases()[0].id;
        let combo = app.add_load_combination("ULS").unwrap();
        let terms = vec![ComboTerm {
            case: dl,
            factor: 1.4,
        }];
        app.apply_combination_terms(combo, None, terms.clone())
            .unwrap();
        let base = app.history.undo_depth();

        let combination = |app: &ViewportApp| {
            app.project
                .model
                .as_ref()
                .unwrap()
                .combination(combo)
                .unwrap()
                .clone()
        };

        // Linear → Envelope: exactly one undo entry, terms still stored.
        app.set_combination_kind_edit(combo, CombinationKind::Envelope)
            .unwrap();
        assert_eq!(app.history.undo_depth(), base + 1, "one entry per switch");
        assert_eq!(combination(&app).kind, CombinationKind::Envelope);
        assert_eq!(combination(&app).terms, terms, "terms survive the switch");

        // Sources can now be added; that is its own (single) entry.
        app.apply_envelope_sources(combo, vec![EnvelopeSourceRef::Case(dl)])
            .unwrap();
        assert_eq!(app.history.undo_depth(), base + 2);
        let after_sources = app.history.undo_depth();

        // Envelope → Linear: one entry, and BOTH lists are still there.
        app.set_combination_kind_edit(combo, CombinationKind::Linear)
            .unwrap();
        assert_eq!(app.history.undo_depth(), after_sources + 1);
        let linear = combination(&app);
        assert_eq!(linear.kind, CombinationKind::Linear);
        assert_eq!(linear.terms, terms);
        assert_eq!(linear.envelope_sources, vec![EnvelopeSourceRef::Case(dl)]);

        // …and switching back to Envelope keeps the terms as well.
        app.set_combination_kind_edit(combo, CombinationKind::Envelope)
            .unwrap();
        let envelope = combination(&app);
        assert_eq!(envelope.kind, CombinationKind::Envelope);
        assert_eq!(envelope.terms, terms);
        assert_eq!(envelope.envelope_sources, vec![EnvelopeSourceRef::Case(dl)]);

        // One undo reverts only the last switch.
        app.do_undo();
        assert_eq!(combination(&app).kind, CombinationKind::Linear);
        assert_eq!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .combination(combo)
                .unwrap()
                .terms,
            terms
        );

        //  Drawing the Load module with an envelope open must not mutate the
        //  model (exercises the source editor headlessly).
        app.set_combination_kind_edit(combo, CombinationKind::Envelope)
            .unwrap();
        app.editing_combination = Some(combo);
        app.module = WorkModule::Load;
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 700.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            show_inspector(&mut app, ctx);
        });
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint,
            "drawing the envelope editor must not edit the model"
        );
    }

    /// Adding sources and reordering them each go through the model once:
    /// every click is one undo entry, and one undo restores the previous order.
    #[test]
    fn adding_and_reordering_envelope_sources_is_one_undo_step() {
        let (mut app, _) = beam_app();
        let dl = app.project.model.as_ref().unwrap().load_cases()[0].id;
        let ll = app.add_load_case("LL").unwrap();
        let combo = app.add_load_combination("WIND").unwrap();
        app.set_combination_kind_edit(combo, CombinationKind::Envelope)
            .unwrap();
        let base = app.history.undo_depth();

        app.apply_envelope_sources(combo, vec![EnvelopeSourceRef::Case(dl)])
            .unwrap();
        assert_eq!(app.history.undo_depth(), base + 1, "one entry per add");
        app.apply_envelope_sources(
            combo,
            vec![EnvelopeSourceRef::Case(dl), EnvelopeSourceRef::Case(ll)],
        )
        .unwrap();
        assert_eq!(app.history.undo_depth(), base + 2, "one entry per add");

        // Reorder exactly like the ▲ row button: move index 1 up by one.
        let mut reordered = app
            .project
            .model
            .as_ref()
            .unwrap()
            .combination_envelope_sources(combo);
        assert!(move_source(&mut reordered, 1, -1));
        assert_eq!(
            reordered,
            vec![EnvelopeSourceRef::Case(ll), EnvelopeSourceRef::Case(dl)]
        );
        let before_move = app.history.undo_depth();
        app.apply_envelope_sources(combo, reordered.clone())
            .unwrap();
        assert_eq!(
            app.history.undo_depth(),
            before_move + 1,
            "the whole list is one commit, not one per row"
        );
        assert_eq!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .combination_envelope_sources(combo),
            reordered
        );

        // One undo restores the previous order (priority) exactly.
        app.do_undo();
        assert_eq!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .combination_envelope_sources(combo),
            vec![EnvelopeSourceRef::Case(dl), EnvelopeSourceRef::Case(ll)]
        );
    }

    /// The "Add combination…" picker offers linear combinations only, and never
    /// the envelope being edited.
    #[test]
    fn envelope_picker_offers_only_linear_combinations() {
        let (mut app, _) = beam_app();
        let dl = app.project.model.as_ref().unwrap().load_cases()[0].id;
        let ll = app.add_load_case("LL").unwrap();
        let linear = app.add_load_combination("ULS").unwrap();
        let other_envelope = app.add_load_combination("OTHER").unwrap();
        app.set_combination_kind_edit(other_envelope, CombinationKind::Envelope)
            .unwrap();
        let itself = app.add_load_combination("SELF").unwrap();
        app.set_combination_kind_edit(itself, CombinationKind::Envelope)
            .unwrap();

        let model = app.project.model.as_ref().unwrap();
        let cases: Vec<(LoadCaseId, String)> = model
            .load_cases()
            .iter()
            .map(|c| (c.id, c.name.clone()))
            .collect();
        let combos: Vec<(LoadCaseId, String, CombinationKind, String)> = model
            .combinations()
            .iter()
            .map(|c| (c.id, c.name.clone(), c.kind, String::new()))
            .collect();
        let candidates = envelope_source_candidates(&cases, &combos, itself);

        assert!(candidates.contains(&(EnvelopeSourceRef::Case(dl), "DL".into())));
        assert!(candidates.contains(&(EnvelopeSourceRef::Case(ll), "LL".into())));
        assert!(candidates.contains(&(EnvelopeSourceRef::Combination(linear), "ULS".into())));
        for (source, name) in &candidates {
            if let EnvelopeSourceRef::Combination(id) = source {
                assert_ne!(*id, itself, "{name} must not offer the envelope itself");
                assert_eq!(
                    model.combination(*id).unwrap().kind,
                    CombinationKind::Linear,
                    "{name} is not a linear combination"
                );
            }
        }
        assert_eq!(candidates.len(), 3, "two cases + one linear combination");
    }

    /// Helper: one-member result whose local end forces are `forces`.
    fn one_member_result(forces: [f64; 12]) -> structural_analysis::FrameAnalysisResult3D {
        structural_analysis::FrameAnalysisResult3D {
            displacements: vec![0.0; 6],
            reactions: vec![0.0; 6],
            member_end_forces: vec![forces],
            spring_forces: Vec::new(),
            ground_spring_forces: Vec::new(),
            node_coords: vec![(0.0, 0.0, 0.0)],
            member_nodes: vec![(0, 0)],
            member_ref_vecs: vec![[0.0, 1.0, 0.0]],
            constrained_dofs: Vec::new(),
            n_nodes: 1,
            n_members: 1,
        }
    }

    /// Helper: governing indices for a one-member result.
    fn governing(end_forces: [usize; 12]) -> structural_analysis::EnvelopeGoverning {
        structural_analysis::EnvelopeGoverning {
            displacements: vec![0; 6],
            reactions: vec![0; 6],
            member_end_forces: end_forces.to_vec(),
            spring_forces: Vec::new(),
            ground_spring_forces: Vec::new(),
        }
    }

    /// Helper: a two-source envelope with hand-written extremes.
    fn hand_written_envelope(
        max: [f64; 12],
        min: [f64; 12],
        governing_max: [usize; 12],
        governing_min: [usize; 12],
    ) -> viewport_poc::app_state::ComboResult {
        // One retained source is enough for `diagrams_ready()`; the sampler
        // itself is covered by the scene tests.
        let source = viewport_poc::scene::EnvelopeDiagramSource {
            index: 0,
            name: "DL".into(),
            result: one_member_result(max),
            loads: Default::default(),
        };
        viewport_poc::app_state::ComboResult {
            combination: LoadCaseId(7),
            name: "WIND".into(),
            kind: CombinationKind::Envelope,
            result: one_member_result(max),
            loads: Default::default(),
            envelope: Some(viewport_poc::app_state::EnvelopePayload {
                min: one_member_result(min),
                governing_max: governing(governing_max),
                governing_min: governing(governing_min),
                diagrams: std::sync::Arc::new(viewport_poc::scene::EnvelopeDiagramData {
                    sources: vec![source],
                }),
            }),
            shell_von_mises: None,
        }
    }

    /// The summary shows max *and* min, each with its own governing source, and
    /// an unresolvable governing index is printed instead of panicking.
    #[test]
    fn envelope_summary_shows_max_min_and_governing_source() {
        // My (component 4) is +12.4 kN·m from source 1 and −9.1 kN·m from
        // source 0; every other component is zero.
        let mut max = [0.0; 12];
        max[4] = 12_400.0;
        let mut min = [0.0; 12];
        min[4] = -9_100.0;
        let mut governing_max = [0usize; 12];
        governing_max[4] = 1;
        let mut governing_min = [0usize; 12];
        governing_min[4] = 0;
        let combo = hand_written_envelope(max, min, governing_max, governing_min);

        let sources = vec!["DL".to_string(), "ULS-2".to_string()];
        let summary = combo
            .envelope_summary(EnvelopeQuantity::MemberMoment, &sources)
            .expect("an envelope over moments has a summary");
        assert_eq!(
            summary.max_line(),
            "max 12.4 kN\u{00b7}m (governed by ULS-2)"
        );
        assert_eq!(
            summary.min_line(),
            "min \u{2212}9.1 kN\u{00b7}m (governed by DL)"
        );
        // Both values and both names are actually in the strings.
        for needle in ["12.4", "9.1", "ULS-2", "DL"] {
            assert!(
                summary.max_line().contains(needle) || summary.min_line().contains(needle),
                "{needle} missing from the summary lines"
            );
        }

        // A governing index with no name is printed, not a panic.
        let partial = combo
            .envelope_summary(EnvelopeQuantity::MemberMoment, &sources[..1])
            .unwrap();
        assert_eq!(partial.max_source, "#1");
        assert!(partial.max_line().contains("(governed by #1)"));
    }

    /// `diagrams_ready()` is true for a solved envelope (it retained its
    /// sources) and the toggle stays on; linear combinations and cases are
    /// unaffected.
    #[test]
    fn envelope_diagram_toggle_is_enabled() {
        let envelope = hand_written_envelope([0.0; 12], [0.0; 12], [0usize; 12], [0usize; 12]);
        assert!(envelope.diagrams_ready());
        assert!(envelope.diagram_loads().envelope().is_some());

        // A linear combination still allows diagrams …
        let linear = viewport_poc::app_state::ComboResult {
            combination: LoadCaseId(8),
            name: "ULS".into(),
            kind: CombinationKind::Linear,
            result: one_member_result([0.0; 12]),
            loads: Default::default(),
            envelope: None,
            shell_von_mises: None,
        };
        assert!(linear.diagrams_ready());
        assert!(linear.diagram_loads().envelope().is_none());

        //  The Results panel no longer forces the toggle off for an envelope.
        let mut app = beam_app().0;
        let revision = app.project.model.as_ref().unwrap().revision();
        let backend = app.project.solver_backend();
        let analysis_kind = app.project.analysis_kind();
        app.project.analysis = Some(viewport_poc::app_state::AnalysisResult::new(
            Vec::new(),
            vec![envelope],
            revision,
            backend,
            analysis_kind,
        ));
        app.project.set_active_combination(LoadCaseId(7));
        assert_eq!(
            app.project.active_result_label().as_deref(),
            Some("ENV: WIND (max)"),
            "the ENV marking must reach the panel"
        );
        app.display.show_diagrams = true;
        app.module = WorkModule::Results;
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 700.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            show_inspector(&mut app, ctx);
        });
        assert!(
            app.display.show_diagrams,
            "an envelope must leave the diagram toggle enabled"
        );
    }

    #[test]
    fn auto_generate_combinations_adds_combos_for_dead_and_live() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();

        let dead = app.add_load_case("Dead").unwrap();
        let _live = app.add_load_case("Live").unwrap();
        let _ = app.set_case_self_weight(dead, true);

        let n = app.auto_generate_combinations().unwrap();
        assert!(n > 0, "should generate at least one combination");

        let model = app.project.model.as_ref().unwrap();
        assert!(
            model.combinations().len() >= n,
            "combinations must be present in the model"
        );
    }

    #[test]
    fn auto_generate_combinations_returns_err_for_unrecognised_names() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.rename_load_case(LoadCaseId(0), "Stuff").unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();

        assert!(app.auto_generate_combinations().is_err());
    }
}
