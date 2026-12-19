//! Civil NX *File › Import / Export*, *Design › Print Result/Excel
//! Report / Design Result Tables* and *Apps › MCT Command Shell*
//! (import/export round, 2026-12).
//!
//! Formats live in the model crate (`structural_model::mgt`,
//! `dxf_model`, `ifc`, `results_export`); this module is only the
//! dialogs.  Imports replace or merge with an explicit confirmation
//! tick and commit as one undo step.  Exports are synchronous (the
//! dialog shows the model size; even 10k-element text files write in
//! well under a second).
//!
//! Honest status (also in the dialogs): the MGT dialect and the IFC
//! output are **partial** — not yet calibrated against a real Civil NX
//! export / external IFC validator.  MXT, Merge data file, Print,
//! Import Analysis Result, Dynamic Report and Convert Meta Files stay
//! placeholders.

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::dxf_model::{DxfOptions, export_dxf, import_dxf};
use viewport_poc::ifc::export_ifc;
use viewport_poc::mgt::{export_mgt, import_mgt, merge_models};
use viewport_poc::results_export::{self, Delimiter, ResultTable};

use super::super::actions::{DialogOutcome, pick_io_file};
use super::super::theme;
use super::panes::TableKind;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IoTool {
    ImportMgt,
    ExportMgt,
    ImportDxf,
    ExportDxf,
    ExportIfc,
    ResultsCsv,
    DesignTables,
    ExcelReport,
    MctShell,
}

impl IoTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [IoTool; 9] = [
        IoTool::ImportMgt,
        IoTool::ExportMgt,
        IoTool::ImportDxf,
        IoTool::ExportDxf,
        IoTool::ExportIfc,
        IoTool::ResultsCsv,
        IoTool::DesignTables,
        IoTool::ExcelReport,
        IoTool::MctShell,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            IoTool::ImportMgt => "Import MGT/MCT File",
            IoTool::ExportMgt => "Export MGT File",
            IoTool::ImportDxf => "Import DXF File",
            IoTool::ExportDxf => "Export DXF File",
            IoTool::ExportIfc => "Export IFC File",
            IoTool::ResultsCsv => "Results CSV Export",
            IoTool::DesignTables => "Design Result Tables",
            IoTool::ExcelReport => "Print Result / Excel Report (CSV)",
            IoTool::MctShell => "MCT Command Shell",
        }
    }

    fn default_file(self) -> &'static str {
        match self {
            IoTool::ImportMgt | IoTool::ExportMgt => "model.mgt",
            IoTool::ImportDxf | IoTool::ExportDxf => "model.dxf",
            IoTool::ExportIfc => "model.ifc",
            IoTool::ResultsCsv => "results.csv",
            IoTool::DesignTables => "design_results.csv",
            IoTool::ExcelReport => "excel_report.csv",
            IoTool::MctShell => "commands.mct",
        }
    }

    fn extension(self) -> &'static str {
        match self {
            IoTool::ImportMgt | IoTool::ExportMgt => "mgt",
            IoTool::ImportDxf | IoTool::ExportDxf => "dxf",
            IoTool::ExportIfc => "ifc",
            IoTool::ResultsCsv | IoTool::DesignTables | IoTool::ExcelReport => "csv",
            IoTool::MctShell => "mct",
        }
    }

    fn is_import(self) -> bool {
        matches!(self, IoTool::ImportMgt | IoTool::ImportDxf)
    }
}

#[derive(Debug, Clone)]
pub struct IoDraft {
    pub tool: IoTool,
    pub path: String,
    /// Import: merge into the current model instead of replacing it.
    pub merge: bool,
    /// Import confirmation tick (required when a model is loaded).
    pub confirm: bool,
    /// CSV: UTF-8 BOM for Excel.
    pub bom: bool,
    /// CSV: tab delimiter instead of comma.
    pub tsv: bool,
    /// DXF: include the deformed shape layer.
    pub deformed: bool,
    pub deformed_scale: f64,
    /// Results tables to include.
    pub inc_displacement: bool,
    pub inc_reaction: bool,
    pub inc_forces: bool,
    pub inc_stress: bool,
    /// Solid centroid stresses + beam section stresses (solids & mesh round).
    pub inc_solid: bool,
    pub inc_envelope: bool,
    pub inc_design: bool,
    /// MCT shell command text.
    pub shell_text: String,
    pub error: Option<String>,
    pub message: Option<String>,
}

impl IoDraft {
    fn new(tool: IoTool) -> Self {
        IoDraft {
            tool,
            path: std::env::temp_dir()
                .join(tool.default_file())
                .display()
                .to_string(),
            merge: false,
            confirm: false,
            bom: true,
            tsv: false,
            deformed: false,
            deformed_scale: 100.0,
            inc_displacement: true,
            inc_reaction: true,
            inc_forces: true,
            inc_stress: false,
            inc_solid: true,
            inc_envelope: true,
            inc_design: true,
            shell_text:
                "; MCT commands, e.g.\n*USE-STLD, DL\n*CONLOAD\n   2, 0, 0, -10000, 0, 0, 0,\n"
                    .into(),
            error: None,
            message: None,
        }
    }
}

#[derive(Default)]
pub struct IoState {
    pub draft: Option<IoDraft>,
    pub pin_right: bool,
}

impl ViewportApp {
    pub(crate) fn open_io_tool(&mut self, tool: IoTool) {
        if self.project.model.is_none() && tool != IoTool::ImportMgt && tool != IoTool::ImportDxf {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        }
        let mut draft = IoDraft::new(tool);
        // Solid / beam section stress tables default on only when the
        // model actually has solids.
        draft.inc_solid = self
            .project
            .model
            .as_ref()
            .is_some_and(|m| !m.solids().solids.is_empty());
        self.io.draft = Some(draft);
    }
}

/// Design result tables for whichever design checks have current
/// results (steel / concrete / AISC-EC3 / timber / connections / PSC).
fn design_tables(app: &ViewportApp) -> Vec<ResultTable> {
    let mut tables = Vec::new();
    if let Some(r) = super::steel::current_results(app) {
        tables.push(results_export::steel_design_table(r));
    }
    if let Some(r) = super::concrete::current_results(app) {
        tables.push(results_export::concrete_design_table(r));
    }
    if let Some(r) = super::steel_intl::current_results(app) {
        tables.push(results_export::steel_intl_design_table(r));
    }
    if let Some(r) = super::timber::current_results(app) {
        tables.push(results_export::timber_design_table(r));
    }
    if let Some(r) = super::seismic::current_results(app) {
        tables.push(results_export::seismic_design_table(r));
    }
    if let Some(r) = super::composite::current_results(app) {
        tables.push(results_export::composite_design_table(r));
    }
    if let Some(r) = super::connections::current_results(app) {
        tables.push(results_export::connection_design_table(r));
    }
    if let Some(r) = super::building::current_results(app) {
        tables.extend(results_export::building_design_tables(r));
    }
    if let Some(r) = super::bridgedesign::current_results(app) {
        tables.push(results_export::bridge_design_table(r));
    }
    if let Some(r) = super::p9::current_results(app) {
        tables.push(results_export::psc_design_table(r));
    }
    tables
}

/// Analysis result tables selected in the draft (solving first if the
/// stored result is stale).
fn analysis_tables(app: &mut ViewportApp, d: &IoDraft) -> Result<Vec<ResultTable>, String> {
    if app.project.analysis_status() != AnalysisStatus::Current {
        app.run_solve();
    }
    let model = app
        .project
        .model
        .as_ref()
        .ok_or_else(|| tr("No model loaded").to_string())?;
    let an = app
        .project
        .analysis
        .as_ref()
        .ok_or_else(|| tr("No analysis result — run the analysis").to_string())?;
    let mut tables = Vec::new();
    if d.inc_displacement {
        tables.push(results_export::displacement_table(model, an));
    }
    if d.inc_reaction {
        tables.push(results_export::reaction_table(model, an));
    }
    if d.inc_forces {
        tables.push(results_export::beam_force_table(model, an));
    }
    if d.inc_stress {
        tables.push(results_export::beam_stress_table(model, an));
    }
    if d.inc_solid {
        if !model.solids().solids.is_empty() {
            tables.push(results_export::solid_stress_table(model, an));
        }
        tables.push(results_export::beam_section_stress_table(model, an));
    }
    if d.inc_envelope {
        tables.extend(results_export::envelope_tables(model, an));
    }
    Ok(tables)
}

fn write_text(app: &mut ViewportApp, d: &mut IoDraft, text: &str, warnings: &[String]) {
    match std::fs::write(&d.path, text) {
        Ok(()) => {
            d.error = None;
            d.message = Some(trf!(
                "Written {} ({} bytes)",
                "已写入 {}（{} 字节）",
                d.path,
                text.len()
            ));
            app.messages.push(AppMessage::info(trf!(
                "Exported {} ({} bytes)",
                "已导出 {}（{} 字节）",
                d.path,
                text.len()
            )));
            for w in warnings {
                app.messages.push(AppMessage::warning(w.clone()));
            }
        }
        Err(e) => {
            d.error = Some(trf!("write failed: {e}", "写入失败：{e}"));
        }
    }
}

/// Commit an imported model (replace or merge) as one undo step.
fn commit_import(
    app: &mut ViewportApp,
    d: &mut IoDraft,
    imported: viewport_poc::edit_model::EditModel,
    summary: &str,
    warnings: &[String],
) {
    let label = trf!(
        "{}: {}",
        "{}：{}",
        trs(d.tool.label()),
        if d.merge { tr("merge") } else { tr("replace") }
    );
    let committed = if d.merge {
        match app.project.model.clone() {
            Some(mut current) => {
                merge_models(&mut current, &imported);
                app.commit_edit(current, label)
            }
            None => app.commit_edit(imported, label),
        }
    } else {
        app.commit_edit(imported, label)
    };
    if committed {
        d.error = None;
        d.confirm = false;
        d.message = Some(trf!("Imported: {}", "已导入：{}", summary));
        app.messages.push(AppMessage::info(trf!(
            "Imported: {}",
            "已导入：{}",
            summary
        )));
        for w in warnings {
            app.messages.push(AppMessage::warning(w.clone()));
        }
        app.rebuild_scene();
    }
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.io.draft.take() else {
        return;
    };
    let mut open = true;
    let (mut action, mut close, mut browse) = (false, false, false);
    let mut open_table: Option<TableKind> = None;
    let model_info = app.project.model.as_ref().map(|m| {
        trf!(
            "Model: {} nodes, {} elements, {} plates, {} load cases",
            "模型：{} 节点，{} 单元，{} 板，{} 荷载工况",
            m.n_nodes(),
            m.n_members(),
            m.plates().plates.len(),
            m.load_cases().len()
        )
    });
    let design_count = design_tables(app).len();
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        let (_, escape) = theme::footer_row(ui, |ui| {
            let verb = match tool {
                IoTool::ImportMgt | IoTool::ImportDxf => tr("Import"),
                IoTool::MctShell => tr("Execute"),
                IoTool::DesignTables => tr("Export CSV"),
                _ => tr("Export"),
            };
            if theme::footer_button(ui, verb, true, true) {
                action = true;
            }
            if theme::footer_button(ui, tr("Close"), false, true) {
                close = true;
            }
        });
        close |= escape;
    };
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_io", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 110.0));
    if app.io.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    win.dockable(
        ctx,
        egui::Id::unique(("nx_io", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            if let Some(info) = &model_info {
                ui.label(theme::small(info.clone()));
            }
            match d.tool {
                IoTool::ImportMgt | IoTool::ExportMgt => {
                    ui.label(theme::small(tr(
                        "MIDAS Civil text command subset: units, nodes, materials, VALUE sections, thickness, beam/truss/plate elements, constraints, end releases, static load cases with nodal/beam loads and self weight, load combinations. Partial: the dialect is not yet calibrated against a real Civil NX export (send a sample .mct/.mgt to calibrate); springs/links/stages/tendons/design data are not carried and are reported on export.",
                    )));
                }
                IoTool::ImportDxf | IoTool::ExportDxf => {
                    ui.label(theme::small(tr(
                        "Whole-model wireframe DXF (metres): POINT nodes, LINE members on BEAMS/TRUSS layers, 3DFACE plates. Import merges line endpoints and gives members steel default properties; supports and loads are not in a wireframe DXF.",
                    )));
                    if d.tool == IoTool::ExportDxf {
                        ui.checkbox(&mut d.deformed, tr("Include deformed shape layer"));
                        if d.deformed {
                            let lw = theme::form_label_width(ui);
                            theme::form_row(ui, lw, tr("Deformed scale"), |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut d.deformed_scale)
                                        .range(0.0..=1.0e6)
                                        .speed(1.0),
                                );
                            });
                        }
                    }
                }
                IoTool::ExportIfc => {
                    ui.label(theme::small(tr(
                        "IFC4 STEP text: project/site/building/storey, beams/columns/members as rectangular-profile extrusions, plates as shell surfaces, material associations. Partial: real profile outlines and property sets are not exported, and the file has not been checked by an external IFC validator.",
                    )));
                }
                IoTool::ResultsCsv | IoTool::ExcelReport => {
                    ui.label(theme::small(tr(
                        "Analysis results as CSV/TSV for Excel (SI units in headers). Print / Print Preview stay placeholders; this is the Excel-report path. Beam stress is an extreme-fibre estimate (partial); solid stresses are element-centroid values and beam section stresses are corner stress-point recovery (torsional shear is an estimate, partial).",
                    )));
                    ui.horizontal_wrapped(|ui| {
                        ui.checkbox(&mut d.inc_displacement, tr("Displacements"));
                        ui.checkbox(&mut d.inc_reaction, tr("Reactions"));
                        ui.checkbox(&mut d.inc_forces, tr("Beam forces"));
                        ui.checkbox(&mut d.inc_stress, tr("Beam stress"));
                        ui.checkbox(&mut d.inc_solid, tr("Solid + beam section stress"));
                        ui.checkbox(&mut d.inc_envelope, tr("Combination envelope"));
                        ui.checkbox(&mut d.inc_design, tr("Design results"));
                    });
                }
                IoTool::DesignTables => {
                    ui.label(theme::small(trf!(
                        "Design result tables (virtualised in the Table window). {} design check(s) have current results; run a design check first if a table is empty.",
                        "设计结果表（在表格窗口中虚拟滚动显示）。当前有 {} 项设计验算结果；若表格为空，请先运行设计验算。",
                        design_count
                    )));
                    ui.horizontal_wrapped(|ui| {
                        for (kind, label) in [
                            (TableKind::SteelResult, "Steel (GB 50017)"),
                            (TableKind::ConcreteResult, "Concrete (GB 50010)"),
                            (TableKind::SteelIntlResult, "Steel (AISC/EC3)"),
                            (TableKind::TimberResult, "Timber"),
                            (TableKind::SeismicResult, "Seismic (GB 50011)"),
                            (TableKind::CompositeResult, "Composite bridge"),
                            (TableKind::ConnectionResult, "Connections"),
                            (TableKind::SrcResult, "SRC"),
                            (TableKind::PlateRcResult, "Plate/Wall RC"),
                            (TableKind::PunchingResult, "Punching"),
                            (TableKind::BridgeResult, "Bridge design"),
                        ] {
                            if ui.button(tr(label)).clicked() {
                                open_table = Some(kind);
                            }
                        }
                    });
                }
                IoTool::MctShell => {
                    ui.label(theme::small(tr(
                        "Paste MCT commands and execute them on the current model (same parser as Import; later records override earlier supports/loads). The whole execution is one undo step. Partial: same subset as MGT import.",
                    )));
                    ui.add(
                        egui::TextEdit::multiline(&mut d.shell_text)
                            .code_editor()
                            .desired_rows(12)
                            .desired_width(f32::INFINITY),
                    );
                }
            }
            if d.tool != IoTool::MctShell {
                let lw = theme::form_label_width(ui);
                theme::form_row(ui, lw, tr("File path"), |ui| {
                    ui.add(egui::TextEdit::singleline(&mut d.path).desired_width(380.0));
                    if ui.button(tr("Browse…")).clicked() {
                        browse = true;
                    }
                });
            }
            if d.tool.is_import() {
                ui.horizontal_wrapped(|ui| {
                    ui.radio_value(&mut d.merge, false, tr("Replace current model"));
                    ui.radio_value(&mut d.merge, true, tr("Merge into current model"));
                });
                ui.checkbox(
                    &mut d.confirm,
                    tr("I confirm — import is one undo step (Ctrl+Z restores)"),
                );
            }
            if matches!(
                d.tool,
                IoTool::ResultsCsv | IoTool::DesignTables | IoTool::ExcelReport
            ) {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut d.bom, tr("UTF-8 BOM (Excel Chinese)"));
                    ui.checkbox(&mut d.tsv, tr("Tab-delimited (TSV)"));
                });
            }
            if let Some(m) = &d.message {
                ui.label(theme::small(m.clone()));
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );

    if let Some(kind) = open_table {
        app.open_table(kind);
    }
    if browse {
        let save = !d.tool.is_import();
        match pick_io_file(save, d.tool.extension(), d.tool.default_file()) {
            DialogOutcome::Picked(path) => d.path = path.display().to_string(),
            DialogOutcome::Cancelled | DialogOutcome::Unavailable => {}
        }
    }
    if action {
        run_action(app, &mut d);
    }
    if open && !close {
        app.io.draft = Some(d);
    }
}

fn run_action(app: &mut ViewportApp, d: &mut IoDraft) {
    d.message = None;
    match d.tool {
        IoTool::ExportMgt => {
            let Some(model) = app.project.model.as_ref() else {
                d.error = Some(tr("No model loaded").into());
                return;
            };
            let (text, warnings) = export_mgt(model);
            write_text(app, d, &text, &warnings);
        }
        IoTool::ExportDxf => {
            let Some(model) = app.project.model.as_ref() else {
                d.error = Some(tr("No model loaded").into());
                return;
            };
            let disp = if d.deformed {
                app.project
                    .analysis
                    .as_ref()
                    .and_then(|an| an.cases.first())
                    .map(|c| c.result.displacements.clone())
            } else {
                None
            };
            if d.deformed && disp.is_none() {
                d.error = Some(tr("No analysis result — run the analysis").into());
                return;
            }
            let text = export_dxf(
                model,
                DxfOptions {
                    deformed: d.deformed,
                    deformed_scale: d.deformed_scale,
                },
                disp.as_deref(),
            );
            write_text(app, d, &text, &[]);
        }
        IoTool::ExportIfc => {
            let Some(model) = app.project.model.as_ref() else {
                d.error = Some(tr("No model loaded").into());
                return;
            };
            let name = if app.project.name.trim().is_empty() {
                "Project".to_string()
            } else {
                app.project.name.clone()
            };
            let (text, warnings) = export_ifc(model, &name);
            write_text(app, d, &text, &warnings);
        }
        IoTool::ImportMgt | IoTool::ImportDxf => {
            let has_model = app.project.model.as_ref().is_some_and(|m| m.n_nodes() > 0);
            if has_model && !d.confirm {
                d.error = Some(
                    tr("Tick the confirmation first — import replaces or merges the current model")
                        .into(),
                );
                return;
            }
            let text = match std::fs::read_to_string(&d.path) {
                Ok(t) => t,
                Err(e) => {
                    d.error = Some(trf!("read failed: {e}", "读取失败：{e}"));
                    return;
                }
            };
            let parsed = if d.tool == IoTool::ImportMgt {
                import_mgt(&text)
            } else {
                import_dxf(&text, 1.0e-6)
            };
            match parsed {
                Ok((model, report)) => {
                    let summary = report.summary();
                    commit_import(app, d, model, &summary, &report.warnings);
                }
                Err(e) => d.error = Some(e),
            }
        }
        IoTool::ResultsCsv | IoTool::ExcelReport => {
            let mut tables = match analysis_tables(app, d) {
                Ok(t) => t,
                Err(e) => {
                    d.error = Some(e);
                    return;
                }
            };
            if d.inc_design {
                tables.extend(design_tables(app));
            }
            if tables.is_empty() {
                d.error = Some(tr("Nothing selected to export").into());
                return;
            }
            let delim = if d.tsv {
                Delimiter::Tab
            } else {
                Delimiter::Comma
            };
            let text = results_export::render_tables(&tables, delim, d.bom);
            write_text(app, d, &text, &[]);
        }
        IoTool::DesignTables => {
            let tables = design_tables(app);
            if tables.is_empty() {
                d.error = Some(tr("No design results yet — run a design check first").into());
                return;
            }
            let delim = if d.tsv {
                Delimiter::Tab
            } else {
                Delimiter::Comma
            };
            let text = results_export::render_tables(&tables, delim, d.bom);
            write_text(app, d, &text, &[]);
        }
        IoTool::MctShell => {
            // Execute on the current model: export, append the commands,
            // re-import (later records win).  Without a model the text
            // must define one.
            let combined = match app.project.model.as_ref() {
                Some(model) if model.n_nodes() > 0 => {
                    let (mut text, _) = export_mgt(model);
                    text.push_str(&d.shell_text);
                    text
                }
                _ => d.shell_text.clone(),
            };
            match import_mgt(&combined) {
                Ok((model, report)) => {
                    let summary = report.summary();
                    let mut shell_draft = d.clone();
                    shell_draft.merge = false;
                    commit_import(app, &mut shell_draft, model, &summary, &report.warnings);
                    d.error = shell_draft.error;
                    d.message = shell_draft.message;
                }
                Err(e) => d.error = Some(e),
            }
        }
    }
}

/// `NX_IO_DEMO=import|export|results|design|shell` (debug builds only)
/// stages a screenshot on the portal frame.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    let Ok(scenario) = std::env::var("NX_IO_DEMO") else {
        return;
    };
    app.load_preset(crate::model::PresetModel::Portal);
    let tool = match scenario.as_str() {
        "import" => IoTool::ImportMgt,
        "export" => IoTool::ExportMgt,
        "dxf" => IoTool::ExportDxf,
        "ifc" => IoTool::ExportIfc,
        "results" => IoTool::ResultsCsv,
        "design" => IoTool::DesignTables,
        "excel" => IoTool::ExcelReport,
        _ => IoTool::MctShell,
    };
    app.open_io_tool(tool);
    app.io.pin_right = true;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tool_labels_and_files() {
        for t in IoTool::ALL {
            assert!(!t.label().is_empty());
            assert!(t.default_file().ends_with(t.extension()));
        }
        assert!(IoTool::ImportMgt.is_import());
        assert!(!IoTool::ExportMgt.is_import());
    }
}
