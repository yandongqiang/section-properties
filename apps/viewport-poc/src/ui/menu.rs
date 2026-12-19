//! Application menu bar.
//!
//! Menu items no longer call the handlers directly: each one constructs a
//! [`Command`] and dispatches it through
//! [`ViewportApp::execute_command`](crate::ViewportApp) — the single
//! execution path shared with the command palette and the viewport context
//! menu (Phase 159-A).  Keyboard shortcuts keep calling the same handlers
//! directly.
//!
//! Phase 159-B removed the CAD ribbon that used to sit below the menu bar;
//! the menus (plus the palette and the viewport context menu) are now the
//! complete surface for every former ribbon action.  The `Boundary` menu hosts
//! the Support / Node Load / Member Load quick-adds.

use egui;

use viewport_poc::camera::StandardView;
use viewport_poc::display::{CutAxis, ResultViewMode};
use viewport_poc::model::PresetModel;

use super::commands::Command;
use super::gl_renderer::{self, RenderMode};
use super::module::WorkModule;
use super::theme;
use crate::ViewportApp;
use viewport_poc::app_state::AppMessage;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Draw the application menu bar as a top panel.
pub fn show_menu_bar(app: &mut ViewportApp, root: &mut egui::Ui) {
    let ctx = &root.ctx().clone();
    egui::Panel::top("menu_bar").show(root, |ui| {
        egui::MenuBar::new().ui(ui, |ui| {
            file_menu(app, ui, ctx);
            edit_menu(app, ui, ctx);
            view_menu(app, ui, ctx);
            model_menu(app, ui, ctx);
            boundary_menu(app, ui, ctx);
            analysis_menu(app, ui, ctx);
            results_menu(app, ui, ctx);
            help_menu(app, ui, ctx);
        });
    });
}

fn file_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("File"), |ui| {
        ui.menu_button(tr("New"), |ui| {
            for &preset in PresetModel::all() {
                let is_active = app.project.name == preset.name();
                if ui
                    .add_enabled(!is_active, egui::Button::new(trs(preset.name())))
                    .clicked()
                {
                    app.execute_command(Command::LoadPreset(preset), ctx);
                    ui.close();
                }
            }
            ui.separator();
            if ui.button(tr("Empty model")).clicked() {
                app.execute_command(Command::New, ctx);
                ui.close();
            }
        });
        ui.separator();
        if ui
            .button(tr("Open\u{2026}"))
            .on_hover_text(tr("Choose a .saproject file to open (native file dialog)"))
            .clicked()
        {
            app.execute_command(Command::Open, ctx);
            ui.close();
        }
        if ui
            .button(tr("Save"))
            .on_hover_text(tr("Save to the current file path (asks for a location when none)"))
            .clicked()
        {
            app.execute_command(Command::Save, ctx);
            ui.close();
        }
        if ui
            .button(tr("Save As\u{2026}"))
            .on_hover_text(tr("Choose where to save the project (native file dialog)"))
            .clicked()
        {
            app.execute_command(Command::SaveAs, ctx);
            ui.close();
        }
        ui.separator();
        ui.menu_button(tr("Export"), |ui| {
            if ui
                .button(tr("Viewport screenshot\u{2026}"))
                .on_hover_text(
                    tr("Save the viewport as a BMP image in Pictures\\section-properties (Ctrl+Shift+S)"),
                )
                .clicked()
            {
                // Phase P7-3 C1: asks egui/eframe to capture the composited
                // window; the reply is handled in `main.rs` and the saved
                // path is reported in the Messages dock.
                app.execute_command(Command::Screenshot, ctx);
                ui.close();
            }
            if ui.button(tr("Capture PNG\u{2026}")).clicked() {
                app.execute_command(
                    Command::Capture(super::nx::capture::CaptureTool::Capture),
                    ctx,
                );
                ui.close();
            }
            if ui.button(tr("Deformation Animation\u{2026}")).clicked() {
                app.execute_command(
                    Command::Capture(super::nx::capture::CaptureTool::Animation),
                    ctx,
                );
                ui.close();
            }
        });
        ui.separator();
        if ui.button(tr("Clear project")).clicked() {
            app.execute_command(Command::ClearProject, ctx);
            ui.close();
        }
        ui.separator();
        if ui.button(tr("Exit")).clicked() {
            app.execute_command(Command::Exit, ctx);
        }
    });
}

fn edit_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("Edit"), |ui| {
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Undo),
                egui::Button::new(tr("Undo")),
            )
            .clicked()
        {
            app.execute_command(Command::Undo, ctx);
            ui.close();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Redo),
                egui::Button::new(tr("Redo")),
            )
            .clicked()
        {
            app.execute_command(Command::Redo, ctx);
            ui.close();
        }
        ui.separator();
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ClearSelection),
                egui::Button::new(tr("Clear selection")),
            )
            .clicked()
        {
            app.execute_command(Command::ClearSelection, ctx);
            ui.close();
        }
        // Selection tools (interaction & selection round).
        ui.menu_button(tr("Select"), |ui| {
            use super::nx::select::SelectTool as Sl;
            let items = [
                (Command::SelectAll, tr("Select all").to_string()),
                (
                    Command::Select(Sl::Invert),
                    trs(Sl::Invert.label()).to_string(),
                ),
                (
                    Command::SnapView(super::nx::snapview::SvCmd::SelectPrevious),
                    trs(super::nx::snapview::SvCmd::SelectPrevious.label()).to_string(),
                ),
                (
                    Command::Select(Sl::Polygon),
                    trs(Sl::Polygon.label()).to_string(),
                ),
                (
                    Command::Select(Sl::ById),
                    format!("{}\u{2026}", trs(Sl::ById.label())),
                ),
                (
                    Command::Select(Sl::ByProperty),
                    format!("{}\u{2026}", trs(Sl::ByProperty.label())),
                ),
                (
                    Command::Select(Sl::ByPlane),
                    format!("{}\u{2026}", trs(Sl::ByPlane.label())),
                ),
                (
                    Command::Select(Sl::ByRule),
                    format!("{}\u{2026}", trs(Sl::ByRule.label())),
                ),
                (
                    Command::BatchModify,
                    format!("{}\u{2026}", trs("Batch Modify")),
                ),
            ];
            for (cmd, label) in items {
                if ui
                    .add_enabled(app.command_is_enabled(cmd), egui::Button::new(label))
                    .clicked()
                {
                    app.execute_command(cmd, ctx);
                    ui.close();
                }
            }
        });
    });
}

fn view_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("View"), |ui| {
        if ui
            .button(tr("MIDAS Civil NX ribbon"))
            .on_hover_text(tr("Switch back to the Civil NX ribbon shell"))
            .clicked()
        {
            app.execute_command(Command::ToggleClassicChrome, ctx);
            ui.close();
        }
        ui.separator();
        // Overlay checkboxes: the click flips a local mirror, the command
        // flips the real state (net effect unchanged, single dispatch path).
        let mut show_grid = app.display.show_grid;
        if ui.checkbox(&mut show_grid, tr("Ground grid")).changed() {
            app.execute_command(Command::ToggleGrid, ctx);
        }
        let mut show_axes = app.display.show_global_axes;
        if ui
            .checkbox(&mut show_axes, tr("Global axes (origin)"))
            .changed()
        {
            app.execute_command(Command::ToggleGlobalAxes, ctx);
        }
        let mut corner = app.view_prefs.corner_triad;
        if ui
            .checkbox(&mut corner, tr("Global axes (corner)"))
            .changed()
        {
            app.execute_command(Command::ToggleCornerTriad, ctx);
        }
        let mut cube = app.view_prefs.view_cube;
        if ui.checkbox(&mut cube, tr("View cube")).changed() {
            app.execute_command(Command::ToggleViewCube, ctx);
        }
        let mut tabs = app.view_prefs.view_tabs;
        if ui.checkbox(&mut tabs, tr("View tabs")).changed() {
            app.execute_command(Command::ToggleViewTabs, ctx);
        }
        let mut persp = app.view_prefs.perspective;
        if ui
            .checkbox(&mut persp, tr("Perspective projection"))
            .changed()
        {
            app.execute_command(Command::TogglePerspective, ctx);
        }
        if ui.button(tr("View Options\u{2026}")).clicked() {
            app.execute_command(Command::ViewOptions, ctx);
            ui.close();
        }
        // Snap & views round.
        {
            use super::nx::snapview::SvCmd as Sv;
            ui.separator();
            for (c, dots) in [
                (Sv::ZoomWindow, false),
                (Sv::PreviousView, false),
                (Sv::NamedViews, true),
                (Sv::SnapSettings, true),
            ] {
                let mut label = trs(c.label()).to_string();
                if dots {
                    label.push('\u{2026}');
                }
                let cmd = Command::SnapView(c);
                if ui
                    .add_enabled(app.command_is_enabled(cmd), egui::Button::new(label))
                    .clicked()
                {
                    app.execute_command(cmd, ctx);
                    ui.close();
                }
            }
            let mut snap_on = app.snap_prefs.enabled;
            if ui
                .checkbox(&mut snap_on, trs(Sv::ToggleSnap.label()))
                .changed()
            {
                app.execute_command(Command::SnapView(Sv::ToggleSnap), ctx);
            }
            ui.separator();
        }
        // Results & construction-stage display round.
        {
            use super::nx::results_view::RvCmd as Rv;
            for c in [Rv::CsViewOptions, Rv::Legend] {
                if ui.button(format!("{}\u{2026}", trs(c.label()))).clicked() {
                    app.execute_command(Command::Results(c), ctx);
                    ui.close();
                }
            }
            let mut slider = app.view_prefs.stage_slider;
            if ui
                .checkbox(&mut slider, trs(Rv::ToggleStageSlider.label()))
                .changed()
            {
                app.execute_command(Command::Results(Rv::ToggleStageSlider), ctx);
            }
            let mut hover = app.view_prefs.hover_values;
            if ui
                .checkbox(&mut hover, trs(Rv::ToggleHover.label()))
                .changed()
            {
                app.execute_command(Command::Results(Rv::ToggleHover), ctx);
            }
            ui.separator();
        }
        let mut show_node_labels = app.display.show_node_labels;
        if ui
            .checkbox(&mut show_node_labels, tr("Node labels"))
            .changed()
        {
            app.execute_command(Command::ToggleNodeLabels, ctx);
        }
        let mut show_local_axes = app.display.show_local_axes;
        if ui
            .checkbox(&mut show_local_axes, tr("Local axes (selected)"))
            .changed()
        {
            app.execute_command(Command::ToggleLocalAxes, ctx);
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ShowAll),
                egui::Button::new(tr("Show all (unhide)")),
            )
            .on_hover_text(tr("Unhide every node and member hidden from the viewport"))
            .clicked()
        {
            app.execute_command(Command::ShowAll, ctx);
            ui.close();
        }
        ui.separator();
        // Section cut plane (Phase P5).
        ui.menu_button(tr("Section cut"), |ui| {
            let mut enabled = app.display.section_cut.enabled;
            if ui
                .checkbox(&mut enabled, tr("Enable cut plane"))
                .on_hover_text(tr("Clip the model with a plane so the interior is visible"))
                .changed()
            {
                app.execute_command(Command::ToggleSectionCut, ctx);
            }

            let cut_enabled = app.display.section_cut.enabled;
            ui.add_enabled_ui(cut_enabled, |ui| {
                ui.horizontal(|ui| {
                    ui.label(tr("Axis:"));
                    for axis in CutAxis::ALL {
                        let selected = app.display.section_cut.axis == axis
                            && app.display.section_cut.normal.is_none();
                        if ui.selectable_label(selected, trs(axis.label())).clicked() {
                            app.set_cut_axis(axis);
                        }
                    }
                });
                let mut flip = app.display.section_cut.flip;
                if ui.checkbox(&mut flip, tr("Flip kept side")).changed() {
                    app.display.section_cut.flip = flip;
                }
                // Phase P7-1: fill the open cut with a solid-looking cap
                // (back-face fill).  GPU only — the Software renderer always
                // shows the open cut.
                let mut cap = app.display.section_cut.cap;
                if ui
                    .checkbox(&mut cap, tr("Cap cut faces"))
                    .on_hover_text(tr("Fill the hollow interior at the cut with a solid cap \
                         (GPU renderer only; ignored in Software mode)"))
                    .changed()
                {
                    app.execute_command(Command::ToggleCap, ctx);
                }
                // Slider span follows the current model bounds (any model size).
                if let Some((lo, hi)) = app.cut_range() {
                    let range = if (hi - lo).abs() < 1e-9 {
                        (lo - 0.5)..=(hi + 0.5)
                    } else {
                        lo..=hi
                    };
                    let mut offset = app.display.section_cut.offset;
                    if ui
                        .add(egui::Slider::new(&mut offset, range).text("Position"))
                        .changed()
                    {
                        app.display.section_cut.offset = offset;
                    }
                }
                if ui
                    .button(tr("Center on model"))
                    .on_hover_text(tr("Re-centre the plane on the model bounds"))
                    .clicked()
                {
                    app.recenter_section_cut();
                }
            });
        });
        ui.separator();
        ui.label(theme::header(tr("Renderer")));
        let gpu_active = gl_renderer::mode() == RenderMode::Gpu;
        if ui
            .selectable_label(!gpu_active, trs(RenderMode::Software.label()))
            .on_hover_text(tr("Legacy software-projected view (always available)"))
            .clicked()
        {
            app.execute_command(Command::RendererSoftware, ctx);
            ui.close();
        }
        let gpu_available = gl_renderer::available();
        let mut gpu_label = ui.add_enabled(
            app.command_is_enabled(Command::RendererGpu),
            egui::Button::selectable(gpu_active, trs(RenderMode::Gpu.label())),
        );
        gpu_label = gpu_label.on_hover_text(tr("GPU 3-D view with depth testing"));
        if !gpu_available {
            gpu_label =
                gpu_label.on_disabled_hover_text(tr("GPU renderer unavailable — see Messages"));
        }
        if gpu_label.clicked() {
            app.execute_command(Command::RendererGpu, ctx);
            ui.close();
        }
        // GPU backend (GUI optimisation round): picked at launch, so a change
        // is persisted and takes effect after a restart.
        ui.label(theme::header(tr("GPU backend (restart to apply)")));
        let live = gl_renderer::backend();
        let chosen = gl_renderer::GpuBackend::from_code(app.gpu_backend_setting.as_deref());
        for b in [gl_renderer::GpuBackend::Wgpu, gl_renderer::GpuBackend::Glow] {
            let mut text = trs(b.label()).to_string();
            if live == Some(b) {
                text.push_str(&trf!(" \u{2014} active", " \u{2014} 当前"));
            }
            if ui
                .add(egui::Button::selectable(chosen == b, text))
                .on_hover_text(gl_renderer::backend_info())
                .clicked()
                && chosen != b
            {
                app.gpu_backend_setting = Some(b.code().to_string());
                app.persist_settings();
                app.messages.push(AppMessage::info(trf!(
                    "GPU backend set to {}; restart to apply.",
                    "GPU 后端已设为 {}；重启后生效。",
                    trs(b.label())
                )));
                ui.close();
            }
        }
        // GPU options (Phase P2).  Harmless in software mode; disabled when the
        // GPU renderer never came up.
        let mut shading = gl_renderer::shading_enabled();
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ToggleShading),
                egui::Checkbox::new(&mut shading, tr("Shading / lighting")),
            )
            .on_hover_text(tr("Lambert shading on the extruded members and nodes"))
            .changed()
        {
            app.execute_command(Command::ToggleShading, ctx);
        }
        ui.separator();
        ui.label(theme::header(tr("Render quality")));
        super::quality::settings_ui(app, ui);
        ui.separator();
        ui.label(theme::header(tr("Standard views")));
        for view in StandardView::ALL {
            if ui.button(trs(view.label())).clicked() {
                app.execute_command(Command::StandardView(view), ctx);
                ui.close();
            }
        }
        ui.separator();
        // Camera navigation has no mode to pick any more: the mouse bindings
        // are fixed (see the viewport help line and the Help menu).
        if ui.button(tr("Fit / Zoom extents")).clicked() {
            app.execute_command(Command::Fit, ctx);
            ui.close();
        }
        if ui.button(tr("Reset view")).clicked() {
            app.execute_command(Command::ResetView, ctx);
            ui.close();
        }
        ui.separator();
        let mut show_project = !app.left_panel_collapsed;
        if ui
            .checkbox(&mut show_project, tr("Project panel"))
            .changed()
        {
            app.execute_command(Command::ToggleLeftPanel, ctx);
        }
        let mut show_dock = !app.bottom_dock_collapsed;
        if ui
            .checkbox(&mut show_dock, tr("Output dock (Ctrl+M)"))
            .changed()
        {
            app.execute_command(Command::ToggleBottomDock, ctx);
        }
        let mut show_inspector = !app.inspector_collapsed;
        if ui
            .checkbox(&mut show_inspector, tr("Right panel (Ctrl+I)"))
            .changed()
        {
            app.execute_command(Command::ToggleRightPanel, ctx);
        }
        let mut dock_dialogs = app.dock.dock_dialogs;
        if ui
            .checkbox(&mut dock_dialogs, tr("Dock dialogs"))
            .on_hover_text(tr(
                "Show tool dialogs inside a dockable Dialogs pane instead of floating windows",
            ))
            .changed()
        {
            app.execute_command(Command::ToggleDockDialogs, ctx);
        }
        if ui.button(tr("Reset layout")).clicked() {
            app.execute_command(Command::ResetLayout, ctx);
            ui.close();
        }
        ui.separator();
        if ui.button(theme::toggle_label(app.dark_mode)).clicked() {
            app.execute_command(Command::ToggleTheme, ctx);
            ui.close();
        }
        if ui.button(trs(Command::ToggleLanguage.label())).clicked() {
            app.execute_command(Command::ToggleLanguage, ctx);
            ui.close();
        }
    });
}

fn model_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("Model"), |ui| {
        // Geometry group equivalents: the module switches that the ribbon's
        // Node / Member / Section buttons performed.
        for module in [WorkModule::Model, WorkModule::Section, WorkModule::Load] {
            if ui.button(trs(module.label())).clicked() {
                app.execute_command(Command::SwitchModule(module), ctx);
                ui.close();
            }
        }
        ui.separator();
        if ui.button(tr("Add node / member")).clicked() {
            app.execute_command(Command::SwitchModule(WorkModule::Model), ctx);
            ui.close();
        }
    });
}

/// Boundary quick-adds (the former ribbon Boundary group).
///
/// Each entry dispatches the command that opens the matching quick-add popup
/// for the **primary** selected entity; the entries are disabled (with the
/// palette's explanation on hover) when the wrong entity is selected.
fn boundary_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("Boundary"), |ui| {
        let items: [(Command, &str, &str); 3] = [
            (
                Command::AddSupport,
                "Add Support\u{2026}",
                "Quick-add a support at the selected node",
            ),
            (
                Command::AddNodeLoad,
                "Add Nodal Load\u{2026}",
                "Quick-add a nodal load at the selected node",
            ),
            (
                Command::AddMemberLoad,
                "Add Member Load\u{2026}",
                "Quick-add a member load on the selected member",
            ),
        ];
        for (cmd, label, hint) in items {
            let enabled = app.command_is_enabled(cmd);
            if ui
                .add_enabled(enabled, egui::Button::new(trs(label)))
                .on_hover_text(trs(hint))
                .clicked()
            {
                app.execute_command(cmd, ctx);
                ui.close();
            }
        }
    });
}

fn analysis_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("Analysis"), |ui| {
        if ui
            .add_enabled(
                app.command_is_enabled(Command::RunAnalysis),
                egui::Button::new(tr("Solve")),
            )
            .clicked()
        {
            app.execute_command(Command::RunAnalysis, ctx);
            ui.close();
        }
        ui.separator();
        if ui.button(tr("Solver options...")).clicked() {
            app.execute_command(Command::SwitchModule(WorkModule::Analysis), ctx);
            ui.close();
        }
    });
}

fn results_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("Results"), |ui| {
        for mode in ResultViewMode::ALL {
            let selected = app.display.mode == mode;
            if ui
                .add(egui::Button::selectable(selected, trs(mode.label())))
                .clicked()
            {
                app.execute_command(Command::ResultMode(mode), ctx);
                ui.close();
            }
        }
        ui.separator();
        // Convenience toggle only — the detailed diagram controls (M/N/V,
        // all-members, scale) live in the inspector's Results section.
        let mut show_diagrams = app.display.show_diagrams;
        if ui
            .checkbox(&mut show_diagrams, tr("Internal-force diagrams"))
            .changed()
        {
            app.execute_command(Command::ToggleDiagrams, ctx);
        }
    });
}

fn help_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button(tr("Help"), |ui| {
        ui.label(theme::header(tr("Mouse")));
        ui.label(tr("Left click: select"));
        ui.label(tr("Left drag: box select"));
        ui.label(tr("Shift+click: toggle in selection"));
        ui.label(tr("Ctrl+click: add to selection"));
        ui.label(tr("Middle drag: pan"));
        ui.label(tr("Shift+middle drag: orbit"));
        ui.label(tr("Right drag: pan"));
        ui.label(tr("Wheel: zoom"));
        ui.label(tr("Alt+left drag: slide section cut"));
        ui.label(tr("Double-click: quick edit"));
        ui.label(tr("Right-click: context menu"));
        ui.separator();
        ui.label(theme::header(tr("Keyboard")));
        ui.label(tr("R: reset view"));
        ui.label(tr("F: fit / zoom extents"));
        ui.label(tr("1-4: standard views"));
        ui.label(tr("Ctrl+A: select all visible"));
        ui.label(tr("Delete: delete selection"));
        ui.label(tr("Esc: clear selection"));
        ui.label(tr("Ctrl+Z / Ctrl+Y: undo / redo"));
        ui.label(tr("Ctrl+Shift+S: viewport screenshot"));
        ui.label(tr("Ctrl+Shift+P: command palette"));
        ui.separator();
        if ui
            .button(tr("Command Palette\u{2026} (Ctrl+Shift+P)"))
            .on_hover_text(tr("Search and run every command by name"))
            .clicked()
        {
            app.execute_command(Command::TogglePalette, ctx);
            ui.close();
        }
        ui.separator();
        if ui.button(theme::toggle_label(app.dark_mode)).clicked() {
            app.execute_command(Command::ToggleTheme, ctx);
            ui.close();
        }
        if ui.button(trs(Command::ToggleLanguage.label())).clicked() {
            app.execute_command(Command::ToggleLanguage, ctx);
            ui.close();
        }
    });
}
