//! Application menus, drawn as one combined command bar with the work-module
//! strip (ui::titlebar).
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
//! complete surface for every former ribbon action.  Boundary is a single
//! entry — the 边界 module button — and the Support / Node Load / Member Load
//! quick-adds live in that module's inspector body (`ui::inspector`).

use egui;

use viewport_poc::camera::StandardView;
use viewport_poc::display::{CutAxis, ResultViewMode};
use viewport_poc::i18n::t;
use viewport_poc::model::PresetModel;

use super::commands::Command;
use super::gl_renderer::{self, RenderMode};
use super::module::WorkModule;
use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// One entry of the top bar's menu section, left to right.
///
/// The layout is declarative so the intended order — and the placement rules
/// the user cares about — are data (and unit-tested), not scattered through
/// the drawing code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MenuEntry {
    /// The document menus.
    File,
    Edit,
    View,
    /// The 特性 / Properties **dropdown**: add a material property, add a
    /// section property, or open the Properties module panel.  It replaced the
    /// former `Module(Properties)` button so the taskbar entry is a menu, not a
    /// second switcher.
    Properties,
    /// A work module, selected by its own button.
    Module(WorkModule),
    /// Help / mouse + keyboard reference.
    Help,
}

/// The menu section's layout, left to right:
///
/// ```text
/// File Edit View | Model Section Boundary Load Analysis Results | Help
/// ```
///
/// * the five work modules are **split** into their own buttons (no single
///   "Modules" dropdown, no separate tab strip);
/// * there is exactly **one** Analysis entry — the old standalone Analysis
///   menu (Solve / solver options) is merged into the Analysis module, whose
///   actions live in the inspector and the command palette;
/// * **Boundary** sits between Section and Load — supports and loads are
///   boundary conditions, modelling boundary data joins geometry (Section)
///   to the Load module.
/// The menu section's layout, left to right — MIDAS Gen's taskbar order:
///
/// ```text
/// File Edit View | Model Properties Boundary Load
/// Analysis Results Design Table Tools | Help
/// ```
///
/// The module buttons are the work-module switcher (no separate strip), with
/// Boundary kept next to Properties/Load because supports and restraints are
/// boundary data between them.  Boundary is a **single** entry — the 边界
/// module button; its quick-adds (support / nodal load / member load) live in
/// the Boundary inspector body, not in a second top-bar menu.
///
/// **Properties (特性) is a dropdown**, not a module button: it offers
/// *Add material property…*, *Add section property…* and a route to the
/// Properties module panel (so that panel stays reachable).  It is the one
/// Properties entry — there is no second "Properties" label.
pub(crate) const MENU_LAYOUT: [MenuEntry; 13] = [
    MenuEntry::File,
    MenuEntry::Edit,
    MenuEntry::View,
    MenuEntry::Module(WorkModule::Model),
    MenuEntry::Properties,
    MenuEntry::Module(WorkModule::Boundary),
    MenuEntry::Module(WorkModule::Load),
    MenuEntry::Module(WorkModule::Analysis),
    MenuEntry::Module(WorkModule::Results),
    MenuEntry::Module(WorkModule::Design),
    MenuEntry::Module(WorkModule::Table),
    MenuEntry::Module(WorkModule::Tools),
    MenuEntry::Help,
];

impl MenuEntry {
    /// Label shown on the bar (module buttons show the module's own name and
    /// are highlighted while active — see [`module_button`]).
    #[cfg(test)]
    fn label(self) -> &'static str {
        match self {
            MenuEntry::File => "File",
            MenuEntry::Edit => "Edit",
            MenuEntry::View => "View",
            MenuEntry::Properties => "Properties",
            MenuEntry::Help => "Help",
            MenuEntry::Module(m) => m.label(),
        }
    }
}

/// Draw the menu section into `ui` (no panel of its own).
///
/// This is the left-hand section of the single top bar
/// (`ui::titlebar::show_title_bar`): document menus, the work-module buttons
/// and the module-independent action menus, all in one row in
/// [`MENU_LAYOUT`] order.
pub(crate) fn menus_inline(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    egui::menu::bar(ui, |ui| {
        for entry in MENU_LAYOUT {
            draw_entry(app, ui, ctx, entry);
        }
    });
}

/// Draw one [`MenuEntry`]: dropdowns for the menus, selectable buttons for
/// the modules.
fn draw_entry(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context, entry: MenuEntry) {
    match entry {
        MenuEntry::File => file_menu(app, ui, ctx),
        MenuEntry::Edit => edit_menu(app, ui, ctx),
        MenuEntry::View => view_menu(app, ui, ctx),
        MenuEntry::Properties => properties_menu(app, ui, ctx),
        MenuEntry::Help => help_menu(app, ui, ctx),
        MenuEntry::Module(module) => module_button(app, ui, module),
    }
}

/// A work-module button: clicking it switches the module (the active one is
/// highlighted).  A module's own actions live in the inspector — this is the
/// *switcher*, not a second copy of them.
fn module_button(app: &mut ViewportApp, ui: &mut egui::Ui, module: WorkModule) {
    let selected = app.module == module;
    let lang = app.lang;
    let label = match module {
        WorkModule::File => t(lang, "menu.file"),
        WorkModule::View => t(lang, "menu.view"),
        WorkModule::Model => t(lang, "module.model"),
        WorkModule::Properties => t(lang, "module.properties"),
        WorkModule::Boundary => t(lang, "module.boundary"),
        WorkModule::Load => t(lang, "module.load"),
        WorkModule::Analysis => t(lang, "module.analysis"),
        WorkModule::Results => t(lang, "module.results"),
        WorkModule::Design => t(lang, "module.design"),
        WorkModule::Table => t(lang, "module.table"),
        WorkModule::Tools => t(lang, "module.tools"),
    };
    let response = ui.add(egui::SelectableLabel::new(selected, theme::header(label)));
    if response.clicked() {
        app.select_module(module);
    }
    let suffix = if selected {
        t(lang, "module.active")
    } else {
        ""
    };
    response.on_hover_text(format!("{label}{suffix}"));
}

/// The 特性 / Properties dropdown (replaces the former Properties module
/// button).
///
/// Two real commands — *Add material property…* and *Add section property…* —
/// plus a route to the Properties module panel, so the panel (materials,
/// sections and the profile database) stays reachable.  Every click dispatches
/// through the single execution path ([`ViewportApp::execute_command`]).
fn properties_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    let lang = app.lang;
    ui.menu_button(t(lang, "module.properties"), |ui| {
        if ui
            .button(t(lang, "props.add_material_property"))
            .on_hover_text(t(lang, "props.add_material_hint"))
            .clicked()
        {
            app.execute_command(Command::AddMaterialProperty, ctx);
            ui.close_menu();
        }
        if ui
            .button(t(lang, "props.add_section_property"))
            .on_hover_text(t(lang, "props.add_section_hint"))
            .clicked()
        {
            app.execute_command(Command::AddSectionProperty, ctx);
            ui.close_menu();
        }
        ui.separator();
        let active = app.module == WorkModule::Properties;
        if ui
            .add(egui::SelectableLabel::new(active, t(lang, "props.panel")))
            .on_hover_text(t(lang, "props.panel_hint"))
            .clicked()
        {
            app.execute_command(Command::SwitchModule(WorkModule::Properties), ctx);
            ui.close_menu();
        }
    });
}

fn file_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button("File", |ui| {
        ui.menu_button("New", |ui| {
            for &preset in PresetModel::all() {
                let is_active = app.project.name == preset.name();
                if ui
                    .add_enabled(!is_active, egui::Button::new(preset.name()))
                    .clicked()
                {
                    app.execute_command(Command::LoadPreset(preset), ctx);
                    ui.close_menu();
                }
            }
            ui.separator();
            if ui.button("Empty model").clicked() {
                app.execute_command(Command::New, ctx);
                ui.close_menu();
            }
        });
        ui.separator();
        if ui
            .button("Open\u{2026}")
            .on_hover_text("Choose a .saproject file to open (native file dialog)")
            .clicked()
        {
            app.execute_command(Command::Open, ctx);
            ui.close_menu();
        }
        if ui
            .button("Import IFC\u{2026}")
            .on_hover_text("Import an IFC STEP file (.ifc) — beams and columns with extruded solid geometry")
            .clicked()
        {
            app.execute_command(Command::ImportIfc, ctx);
            ui.close_menu();
        }
        if ui
            .button("Save")
            .on_hover_text("Save to the current file path (asks for a location when none)")
            .clicked()
        {
            app.execute_command(Command::Save, ctx);
            ui.close_menu();
        }
        if ui
            .button("Save As\u{2026}")
            .on_hover_text("Choose where to save the project (native file dialog)")
            .clicked()
        {
            app.execute_command(Command::SaveAs, ctx);
            ui.close_menu();
        }
        ui.separator();
        ui.menu_button("Export", |ui| {
            if ui
                .button("Viewport screenshot\u{2026}")
                .on_hover_text(
                    "Save the viewport as a BMP image in Pictures\\section-properties (Ctrl+Shift+S)",
                )
                .clicked()
            {
                // Phase P7-3 C1: asks egui/eframe to capture the composited
                // window; the reply is handled in `main.rs` and the saved
                // path is reported in the Messages dock.
                app.execute_command(Command::Screenshot, ctx);
                ui.close_menu();
            }
            let report_enabled = app.project.analysis_result().is_some();
            if ui
                .add_enabled(report_enabled, egui::Button::new("Results report\u{2026}"))
                .on_hover_text(
                    "Export a plain-text report of the displayed analysis result to a .txt file",
                )
                .clicked()
            {
                app.execute_command(Command::ExportReport, ctx);
                ui.close_menu();
            }
            if ui
                .add_enabled(report_enabled, egui::Button::new("HTML report\u{2026}"))
                .on_hover_text(
                    "Export a self-contained HTML report with model summary, displacements and member forces",
                )
                .clicked()
            {
                app.execute_command(Command::ExportHtmlReport, ctx);
                ui.close_menu();
            }
            if ui
                .add_enabled(report_enabled, egui::Button::new("Results CSV\u{2026}"))
                .on_hover_text(
                    "Export node displacements, reactions and member end forces to a .csv file",
                )
                .clicked()
            {
                app.execute_command(Command::ExportCsv, ctx);
                ui.close_menu();
            }
            if ui
                .add_enabled(report_enabled, egui::Button::new("PDF report\u{2026}"))
                .on_hover_text(
                    "Export a PDF report with model summary, displacements and member forces",
                )
                .clicked()
            {
                app.execute_command(Command::ExportPdf, ctx);
                ui.close_menu();
            }
            if ui
                .add_enabled(
                    app.command_is_enabled(Command::ExportIfc),
                    egui::Button::new("IFC\u{2026}"),
                )
                .on_hover_text("Export the model as an IFC STEP file (.ifc)")
                .clicked()
            {
                app.execute_command(Command::ExportIfc, ctx);
                ui.close_menu();
            }
        });
        ui.separator();
        if ui.button("Clear project").clicked() {
            app.execute_command(Command::ClearProject, ctx);
            ui.close_menu();
        }
        ui.separator();
        if ui.button("Exit").clicked() {
            app.execute_command(Command::Exit, ctx);
        }
    });
}

fn edit_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button("Edit", |ui| {
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Undo),
                egui::Button::new("Undo"),
            )
            .clicked()
        {
            app.execute_command(Command::Undo, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Redo),
                egui::Button::new("Redo"),
            )
            .clicked()
        {
            app.execute_command(Command::Redo, ctx);
            ui.close_menu();
        }
        ui.separator();
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ClearSelection),
                egui::Button::new("Clear selection"),
            )
            .clicked()
        {
            app.execute_command(Command::ClearSelection, ctx);
            ui.close_menu();
        }
        ui.separator();
        // Modeling entry points.  Module *switching* itself lives in the
        // module strip (Model | Section | Load | Analysis | Results) — these
        // entries only route there, they are not a second switcher.
        if ui.button("Add node / member").clicked() {
            app.execute_command(Command::SwitchModule(WorkModule::Model), ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::CreateShell),
                egui::Button::new("Create shell"),
            )
            .on_hover_text("Create a flat shell (plate) from exactly 4 selected nodes")
            .clicked()
        {
            app.execute_command(Command::CreateShell, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::CreateSolid),
                egui::Button::new("Create solid"),
            )
            .on_hover_text("Create a Tet4 (4 nodes) or Hex8 (8 nodes) solid")
            .clicked()
        {
            app.execute_command(Command::CreateSolid, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::CreateShellMesh),
                egui::Button::new("Mesh shell panel\u{2026}"),
            )
            .on_hover_text("Fill a parallelogram with a regular grid of shell quads")
            .clicked()
        {
            app.execute_command(Command::CreateShellMesh, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::CreateHexMesh),
                egui::Button::new("Mesh hex block\u{2026}"),
            )
            .on_hover_text("Fill a parallelepiped with a regular grid of hex solids")
            .clicked()
        {
            app.execute_command(Command::CreateHexMesh, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::CreateLineMesh),
                egui::Button::new("Generate line mesh\u{2026}"),
            )
            .on_hover_text("Create nodes and members along a line between two points")
            .clicked()
        {
            app.execute_command(Command::CreateLineMesh, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::CreateGridMesh),
                egui::Button::new("Generate grid mesh\u{2026}"),
            )
            .on_hover_text("Create a rectangular grid of nodes and members")
            .clicked()
        {
            app.execute_command(Command::CreateGridMesh, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::CreateArcMesh),
                egui::Button::new("Generate arc mesh\u{2026}"),
            )
            .on_hover_text("Create nodes and members along a circular arc")
            .clicked()
        {
            app.execute_command(Command::CreateArcMesh, ctx);
            ui.close_menu();
        }
        if ui.button("Add support / load").clicked() {
            app.execute_command(Command::SwitchModule(WorkModule::Load), ctx);
            ui.close_menu();
        }
        ui.separator();
        // Batch 1: geometry editing tools.
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Copy),
                egui::Button::new("Copy  Ctrl+C"),
            )
            .clicked()
        {
            app.execute_command(Command::Copy, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Paste),
                egui::Button::new("Paste  Ctrl+V"),
            )
            .clicked()
        {
            app.execute_command(Command::Paste, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Translate),
                egui::Button::new("Translate\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::Translate, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Mirror),
                egui::Button::new("Mirror\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::Mirror, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::LinearArray),
                egui::Button::new("Linear array\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::LinearArray, ctx);
            ui.close_menu();
        }
        ui.separator();
        // P15: extended geometry editing.
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Cut),
                egui::Button::new("Cut  Ctrl+X"),
            )
            .clicked()
        {
            app.execute_command(Command::Cut, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Duplicate),
                egui::Button::new("Duplicate  Ctrl+D"),
            )
            .clicked()
        {
            app.execute_command(Command::Duplicate, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Rotate),
                egui::Button::new("Rotate\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::Rotate, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::Scale),
                egui::Button::new("Scale\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::Scale, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::PolarArray),
                egui::Button::new("Polar array\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::PolarArray, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::DivideMember),
                egui::Button::new("Divide member\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::DivideMember, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::MergeNodes),
                egui::Button::new("Merge coincident nodes\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::MergeNodes, ctx);
            ui.close_menu();
        }
        ui.separator();
        // P16: advanced operations.
        if ui
            .add_enabled(
                app.command_is_enabled(Command::RenumberNodes),
                egui::Button::new("Renumber nodes\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::RenumberNodes, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::AlignNodes),
                egui::Button::new("Align nodes\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::AlignNodes, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ConvertElementType),
                egui::Button::new("Convert element type\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::ConvertElementType, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::BreakAtIntersection),
                egui::Button::new("Break at intersection"),
            )
            .clicked()
        {
            app.execute_command(Command::BreakAtIntersection, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::MergeMembers),
                egui::Button::new("Merge collinear members"),
            )
            .clicked()
        {
            app.execute_command(Command::MergeMembers, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ImportNodesCsv),
                egui::Button::new("Import nodes from CSV\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::ImportNodesCsv, ctx);
            ui.close_menu();
        }
        ui.separator();
        // Selection tools.
        if ui
            .add_enabled(
                app.command_is_enabled(Command::InvertSelection),
                egui::Button::new("Invert selection"),
            )
            .clicked()
        {
            app.execute_command(Command::InvertSelection, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::SelectNodesOnly),
                egui::Button::new("Select nodes only"),
            )
            .clicked()
        {
            app.execute_command(Command::SelectNodesOnly, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::SelectMembersOnly),
                egui::Button::new("Select members only"),
            )
            .clicked()
        {
            app.execute_command(Command::SelectMembersOnly, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::SaveSelection),
                egui::Button::new("Save selection as group\u{2026}"),
            )
            .clicked()
        {
            app.execute_command(Command::SaveSelection, ctx);
            ui.close_menu();
        }
    });
}

fn view_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    ui.menu_button("View", |ui| {
        // Overlay checkboxes: the click flips a local mirror, the command
        // flips the real state (net effect unchanged, single dispatch path).
        let mut show_grid = app.display.show_grid;
        if ui.checkbox(&mut show_grid, "Ground grid").changed() {
            app.execute_command(Command::ToggleGrid, ctx);
        }
        let mut show_axes = app.display.show_global_axes;
        if ui.checkbox(&mut show_axes, "Global axes").changed() {
            app.execute_command(Command::ToggleGlobalAxes, ctx);
        }
        let mut show_node_labels = app.display.show_node_labels;
        if ui.checkbox(&mut show_node_labels, "Node labels").changed() {
            app.execute_command(Command::ToggleNodeLabels, ctx);
        }
        let mut show_local_axes = app.display.show_local_axes;
        if ui
            .checkbox(&mut show_local_axes, "Local axes (selected)")
            .changed()
        {
            app.execute_command(Command::ToggleLocalAxes, ctx);
        }
        let mut show_result_values = app.display.show_result_values;
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ToggleResultValues),
                egui::Checkbox::new(&mut show_result_values, "Result values"),
            )
            .on_hover_text("Show in-place numeric labels for the current result view")
            .changed()
        {
            app.execute_command(Command::ToggleResultValues, ctx);
        }
        ui.separator();
        ui.label(theme::header("Snapping"));
        let mut snap_grid = app.snap_settings.grid;
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ToggleSnapGrid),
                egui::Checkbox::new(&mut snap_grid, "Snap to grid"),
            )
            .changed()
        {
            app.execute_command(Command::ToggleSnapGrid, ctx);
        }
        let mut snap_node = app.snap_settings.node;
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ToggleSnapNode),
                egui::Checkbox::new(&mut snap_node, "Snap to node"),
            )
            .changed()
        {
            app.execute_command(Command::ToggleSnapNode, ctx);
        }
        let mut snap_mid = app.snap_settings.midpoint;
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ToggleSnapMidpoint),
                egui::Checkbox::new(&mut snap_mid, "Snap to midpoint"),
            )
            .changed()
        {
            app.execute_command(Command::ToggleSnapMidpoint, ctx);
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ShowAll),
                egui::Button::new("Show all (unhide)"),
            )
            .on_hover_text("Unhide every node and member hidden from the viewport")
            .clicked()
        {
            app.execute_command(Command::ShowAll, ctx);
            ui.close_menu();
        }
        ui.separator();
        // Panel openers: routes to a dock tab, not a second view of the model.
        ui.label(theme::header("Panels"));
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ShowDesignChecks),
                egui::Button::new("Design: GB 50017 checks"),
            )
            .on_hover_text(
                "Check every steel member at its worst section along the member                  and show the report in the Output dock",
            )
            .clicked()
        {
            app.execute_command(Command::ShowDesignChecks, ctx);
            ui.close_menu();
        }
        ui.separator();
        // Section cut plane (Phase P5).
        ui.menu_button("Section cut", |ui| {
            let mut enabled = app.display.section_cut.enabled;
            if ui
                .checkbox(&mut enabled, "Enable cut plane")
                .on_hover_text("Clip the model with a plane so the interior is visible")
                .changed()
            {
                app.execute_command(Command::ToggleSectionCut, ctx);
            }

            let cut_enabled = app.display.section_cut.enabled;
            ui.add_enabled_ui(cut_enabled, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Axis:");
                    for axis in CutAxis::ALL {
                        let selected = app.display.section_cut.axis == axis
                            && app.display.section_cut.normal.is_none();
                        if ui.selectable_label(selected, axis.label()).clicked() {
                            app.set_cut_axis(axis);
                        }
                    }
                });
                let mut flip = app.display.section_cut.flip;
                if ui.checkbox(&mut flip, "Flip kept side").changed() {
                    app.display.section_cut.flip = flip;
                }
                // Phase P7-1: fill the open cut with a solid-looking cap
                // (back-face fill).  GPU only — the Software renderer always
                // shows the open cut.
                let mut cap = app.display.section_cut.cap;
                if ui
                    .checkbox(&mut cap, "Cap cut faces")
                    .on_hover_text(
                        "Fill the hollow interior at the cut with a solid cap \
                         (GPU renderer only; ignored in Software mode)",
                    )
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
                    .button("Center on model")
                    .on_hover_text("Re-centre the plane on the model bounds")
                    .clicked()
                {
                    app.recenter_section_cut();
                }
            });
        });
        ui.separator();
        ui.label(theme::header("Renderer"));
        let gpu_active = gl_renderer::mode() == RenderMode::Gpu;
        if ui
            .selectable_label(!gpu_active, RenderMode::Software.label())
            .on_hover_text("Legacy software-projected view (always available)")
            .clicked()
        {
            app.execute_command(Command::RendererSoftware, ctx);
            ui.close_menu();
        }
        let gpu_available = gl_renderer::available();
        let mut gpu_label = ui.add_enabled(
            app.command_is_enabled(Command::RendererGpu),
            egui::SelectableLabel::new(gpu_active, RenderMode::Gpu.label()),
        );
        gpu_label = gpu_label.on_hover_text("GPU 3-D view with depth testing");
        if !gpu_available {
            gpu_label = gpu_label.on_disabled_hover_text("GPU renderer unavailable — see Messages");
        }
        if gpu_label.clicked() {
            app.execute_command(Command::RendererGpu, ctx);
            ui.close_menu();
        }
        // GPU options (Phase P2).  Harmless in software mode; disabled when the
        // GPU renderer never came up.
        let mut shading = gl_renderer::shading_enabled();
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ToggleShading),
                egui::Checkbox::new(&mut shading, "Shading / lighting"),
            )
            .on_hover_text("Lambert shading on the extruded members and nodes")
            .changed()
        {
            app.execute_command(Command::ToggleShading, ctx);
        }
        let mut msaa = gl_renderer::msaa_enabled();
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ToggleMsaa),
                egui::Checkbox::new(&mut msaa, "MSAA (4\u{d7})"),
            )
            .on_hover_text("Multisampled anti-aliasing on the offscreen target")
            .changed()
        {
            app.execute_command(Command::ToggleMsaa, ctx);
        }
        ui.separator();
        ui.label(theme::header("Standard views"));
        for view in StandardView::ALL {
            if ui.button(view.label()).clicked() {
                app.execute_command(Command::StandardView(view), ctx);
                ui.close_menu();
            }
        }
        // P16: additional standard views (Back / Left / Bottom).
        for view in [
            StandardView::Back,
            StandardView::Left,
            StandardView::Bottom,
        ] {
            if ui.button(view.label()).clicked() {
                app.execute_command(Command::StandardView(view), ctx);
                ui.close_menu();
            }
        }
        ui.separator();
        // Camera navigation has no mode to pick any more: the mouse bindings
        // are fixed (see the viewport help line and the Help menu).
        if ui.button("Fit / Zoom extents").clicked() {
            app.execute_command(Command::Fit, ctx);
            ui.close_menu();
        }
        if ui.button("Reset view").clicked() {
            app.execute_command(Command::ResetView, ctx);
            ui.close_menu();
        }
        ui.separator();
        let proj_label = match app.camera.projection {
            viewport_poc::camera::Projection::Perspective => "Projection: Perspective",
            viewport_poc::camera::Projection::Orthographic => "Projection: Orthographic",
        };
        if ui.button(proj_label).clicked() {
            app.execute_command(Command::ToggleProjection, ctx);
            ui.close_menu();
        }
        let layout_label = if app.four_view {
            "Layout: Four-view"
        } else {
            "Layout: Single"
        };
        if ui.button(layout_label).clicked() {
            app.execute_command(Command::ToggleFourView, ctx);
            ui.close_menu();
        }
        if ui.button("Save current view\u{2026}").clicked() {
            app.execute_command(Command::SaveView, ctx);
            ui.close_menu();
        }
        if ui.button("Model Check\u{2026}").clicked() {
            app.execute_command(Command::ModelCheck, ctx);
            ui.close_menu();
        }
        if !app.saved_views.is_empty() {
            ui.separator();
            ui.label(theme::header("Saved views"));
            let mut apply_idx: Option<usize> = None;
            for (i, v) in app.saved_views.iter().enumerate() {
                if ui.button(&v.name).clicked() {
                    apply_idx = Some(i);
                    ui.close_menu();
                }
            }
            if let Some(i) = apply_idx {
                if let Some(v) = app.saved_views.get(i) {
                    app.camera = v.camera.clone();
                }
            }
        }
        ui.separator();
        ui.label(theme::header("Result view"));
        for mode in ResultViewMode::ALL {
            let selected = app.display.mode == mode;
            if ui
                .add(egui::SelectableLabel::new(selected, mode.label()))
                .on_hover_text("What the viewport draws from the current result")
                .clicked()
            {
                app.execute_command(Command::ResultMode(mode), ctx);
                ui.close_menu();
            }
        }
        // Convenience toggle only — the detailed diagram controls (M/N/V,
        // all-members, scale) live in the inspector's Results section.
        let mut show_diagrams = app.display.show_diagrams;
        if ui
            .checkbox(&mut show_diagrams, "Internal-force diagrams")
            .changed()
        {
            app.execute_command(Command::ToggleDiagrams, ctx);
        }
        ui.separator();
        if ui.button("Unit system\u{2026}").clicked() {
            app.open_units_dialog();
            ui.close_menu();
        }
        ui.separator();
        ui.menu_button(t(app.lang, "btn.language"), |ui| {
            for lang in viewport_poc::i18n::Lang::ALL {
                let selected = app.lang == lang;
                if ui.selectable_label(selected, lang.label()).clicked() {
                    app.set_language(lang);
                    ui.close_menu();
                }
            }
        });
        ui.separator();
        if ui.button(theme::toggle_label(app.dark_mode)).clicked() {
            app.execute_command(Command::ToggleTheme, ctx);
            ui.close_menu();
        }
        ui.separator();
        ui.label(theme::header("Measure"));
        let dist_active = app.measure_mode == crate::MeasureMode::Distance;
        if ui.selectable_label(dist_active, "Distance (2 nodes)").clicked() {
            app.execute_command(Command::MeasureDistance, ctx);
            ui.close_menu();
        }
        let angle_active = app.measure_mode == crate::MeasureMode::Angle;
        if ui.selectable_label(angle_active, "Angle (3 nodes)").clicked() {
            app.execute_command(Command::MeasureAngle, ctx);
            ui.close_menu();
        }
        if ui
            .add_enabled(
                app.command_is_enabled(Command::ClearMeasurements),
                egui::Button::new("Clear measurements"),
            )
            .clicked()
        {
            app.execute_command(Command::ClearMeasurements, ctx);
            ui.close_menu();
        }
        ui.separator();
        let add_node_active = app.insert_node_mode;
        if ui.selectable_label(add_node_active, "Add Node (Interactive)").clicked() {
            app.execute_command(Command::EnterAddNodeMode, ctx);
            ui.close_menu();
        }
    });
}

/// Boundary quick-adds (the former ribbon Boundary group).
///
/// The quick-add entries now live in the **Boundary module inspector**
/// (`ui::inspector`), reached through the single 边界 module button — there is
/// no second top-bar "Boundary" menu.  This helper remains the one place that
/// describes their labels, tooltips and dispatch order so the inspector body
/// and any future surface cannot drift apart.
pub(crate) fn boundary_quick_adds() -> [(Command, &'static str, &'static str); 5] {
    [
        (
            Command::AddSupport,
            "Add Support\u{2026}",
            "Quick-add a support at the selected node (or the first node)",
        ),
        (
            Command::AddNodeLoad,
            "Add Nodal Load\u{2026}",
            "Quick-add a nodal load at the selected node (or the first node)",
        ),
        (
            Command::AddMemberLoad,
            "Add Member Load\u{2026}",
            "Quick-add a member load on the selected member (or the first member)",
        ),
        (
            Command::AddElasticLink,
            "Add Elastic Link\u{2026}",
            "Add an elastic link (spring) between two selected nodes",
        ),
        (
            Command::AddRigidLink,
            "Add Rigid Link\u{2026}",
            "Add a rigid master\u{2013}slave link between two selected nodes",
        ),
    ]
}

fn help_menu(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context) {
    let lang = app.lang;
    ui.menu_button(t(lang, "menu.help"), |ui| {
        ui.label(theme::header(t(lang, "help.mouse")));
        for key in [
            "help.select",
            "help.box_select",
            "help.toggle",
            "help.add",
            "help.pan",
            "help.orbit",
            "help.rpan",
            "help.zoom",
            "help.cut",
            "help.quick_edit",
            "help.ctx_menu",
        ] {
            ui.label(t(lang, key));
        }
        ui.separator();
        ui.label(theme::header(t(lang, "help.keyboard")));
        for key in [
            "help.reset",
            "help.fit",
            "help.views",
            "help.all",
            "help.del",
            "help.esc",
            "help.undo",
            "help.shot",
        ] {
            ui.label(t(lang, key));
        }
        ui.separator();
        if ui
            .button(t(lang, "help.palette"))
            .on_hover_text(if lang == viewport_poc::i18n::Lang::Zh {
                "按名称搜索并运行所有命令"
            } else {
                "Search and run every command by name"
            })
            .clicked()
        {
            app.execute_command(Command::TogglePalette, ctx);
            ui.close_menu();
        }
        ui.separator();
        ui.label(
            theme::small("Panel visibility: the top bar's right-hand toggles")
                .color(TextPalette::for_theme(app.dark_mode).help),
        );
        if ui.button(theme::toggle_label(app.dark_mode)).clicked() {
            app.execute_command(Command::ToggleTheme, ctx);
            ui.close_menu();
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;

    fn app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    /// Drawing the menu section headlessly must not panic, and the module
    /// buttons still switch modules.
    #[test]
    fn menus_draw_headlessly() {
        let mut app = app();
        app.project.load_model("test".to_string(), EditModel::new());
        app.rebuild_scene();
        assert_eq!(app.module, WorkModule::Model);

        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1280.0, 800.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                menus_inline(&mut app, ui, ctx);
            });
        });

        // Module buttons switch modules.
        app.select_module(WorkModule::Results);
        assert_eq!(app.module, WorkModule::Results);
    }

    /// The layout is `File Edit View | Model Properties Boundary Load Analysis
    /// Results Design Table Tools | Help` — modules split into their own
    /// buttons, exactly one Analysis, and exactly **one** Boundary entry (the
    /// 边界 module button; the former duplicate Boundary dropdown is gone).
    #[test]
    fn menu_layout_splits_modules_and_places_boundary() {
        let labels: Vec<&str> = MENU_LAYOUT.iter().map(|e| e.label()).collect();
        assert_eq!(
            labels,
            vec![
                "File",
                "Edit",
                "View",
                "Model",
                "Properties",
                "Boundary",
                "Load",
                "Analysis",
                "Results",
                "Design",
                "Table",
                "Tools",
                "Help",
            ]
        );

        // Boundary appears exactly once now (the module button); the old
        // second top-bar "Boundary" dropdown was merged into it.
        let boundary = labels.iter().filter(|l| **l == "Boundary").count();
        assert_eq!(boundary, 1, "there must be a single Boundary entry");

        // The nine *content* modules all appear as their own buttons, in the
        // MIDAS Gen taskbar order (File and View keep their menu buttons;
        // Properties is a **dropdown**, not a module button).
        let expected_modules = [
            WorkModule::Model,
            WorkModule::Boundary,
            WorkModule::Load,
            WorkModule::Analysis,
            WorkModule::Results,
            WorkModule::Design,
            WorkModule::Table,
            WorkModule::Tools,
        ];
        let module_labels: Vec<&str> = MENU_LAYOUT
            .iter()
            .filter_map(|e| match e {
                MenuEntry::Module(m) => Some(m.label()),
                _ => None,
            })
            .collect();
        let expected: Vec<&str> = expected_modules.iter().map(|m| m.label()).collect();
        assert_eq!(module_labels, expected);

        // Exactly one Analysis module button (the old standalone Analysis
        // menu was merged into it).
        let analysis = MENU_LAYOUT
            .iter()
            .filter(|e| matches!(e, MenuEntry::Module(WorkModule::Analysis)))
            .count();
        assert_eq!(analysis, 1);

        // Every module is either its own menu entry (File/View), the Properties
        // dropdown, or a module button; the second condition also covers the
        // views of the layout that keep a dedicated top-level menu.
        for module in WorkModule::ALL {
            let is_menu = matches!(
                module,
                WorkModule::File | WorkModule::View | WorkModule::Properties
            );
            let is_button = MENU_LAYOUT.contains(&MenuEntry::Module(module));
            assert!(
                is_menu || is_button,
                "{module:?} is unreachable from the menu bar"
            );
        }
    }

    /// Properties is a **single** dropdown entry (not a module button), and
    /// every module is still reachable: the other modules keep their buttons,
    /// and Properties is reachable from the dropdown.
    #[test]
    fn properties_is_one_dropdown_entry_not_a_module_button() {
        let properties_entries = MENU_LAYOUT
            .iter()
            .filter(|e| matches!(e, MenuEntry::Properties))
            .count();
        assert_eq!(properties_entries, 1, "exactly one Properties entry");

        // The label "Properties" appears exactly once on the bar.
        let labels: Vec<&str> = MENU_LAYOUT.iter().map(|e| e.label()).collect();
        assert_eq!(
            labels.iter().filter(|l| **l == "Properties").count(),
            1,
            "there must be a single Properties label"
        );

        // It is NOT also a module button (that would duplicate the entry), and
        // the neighbouring modules keep their own buttons.
        assert!(!MENU_LAYOUT.contains(&MenuEntry::Module(WorkModule::Properties)));
        assert!(MENU_LAYOUT.contains(&MenuEntry::Module(WorkModule::Model)));
        assert!(MENU_LAYOUT.contains(&MenuEntry::Module(WorkModule::Boundary)));
    }

    /// The Boundary quick-adds survive the menu merge: the commands and
    /// their tooltips are still described by one shared helper (used by the
    /// Boundary module inspector).
    #[test]
    fn boundary_quick_adds_keep_all_commands() {
        let items = boundary_quick_adds();
        let cmds: Vec<Command> = items.iter().map(|(c, _, _)| *c).collect();
        assert_eq!(
            cmds,
            vec![
                Command::AddSupport,
                Command::AddNodeLoad,
                Command::AddMemberLoad,
                Command::AddElasticLink,
                Command::AddRigidLink,
            ]
        );
        for (_, label, hint) in items {
            assert!(!label.is_empty());
            assert!(!hint.is_empty());
        }
    }
}
