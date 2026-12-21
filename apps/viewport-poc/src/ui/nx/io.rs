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
//!
//! MODELING M4b (2026-12-20): **table batch import** (CSV/TSV paste
//! or file; nodes / elements / sections / materials / nodal-loads
//! templates, column mapping, error-row report, skip-or-abort,
//! dry-run preview, one undo step; no xlsx dependency) and **IFC
//! import** (bounded subset: beam/column/member axis + parametric
//! profiles, plate/slab/wall, unit from the file, skipped report,
//! preview before replace/merge — partial, no real Revit sample
//! yet).
//!
//! MODELING M4a (2026-12-20): DXF import expands real drawing
//! entities (LWPOLYLINE/POLYLINE bulge, ARC/CIRCLE, INSERT one level)
//! with `$INSUNITS` conversion, a preview report (nothing skipped
//! silently), GUI-editable merge tolerance / arc segments and a
//! persisted layer mapping; **DXF Underlay** adds the drawing as a
//! read-only tracing layer (path + transform in the project file,
//! not in the model or undo stack) whose endpoints / mid-points /
//! intersections feed direct-modeling snap.  Partial: no real
//! PKPM/YJK/AutoCAD sample has calibrated the import yet; DWG is not
//! read (the dialog says save as DXF).

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::dxf_model::{
    DEFAULT_ARC_SEGMENTS, DEFAULT_INTERSECTION_CAP, DEFAULT_MERGE_TOL_MM, DXF_DEFAULTS_STATUS,
    DxfImportOptions, DxfOptions, DxfPreview, LayerKind, LayerMapping, UnderlayRef, UnderlaySnap,
    export_dxf, import_dxf_with, preview_dxf, underlay_segments, underlay_snap_points,
};
use viewport_poc::ifc::export_ifc;
use viewport_poc::ifc_import::{
    DEFAULT_IFC_TOL_MM, IFC_IMPORT_STATUS, IfcImportOptions, IfcPreview, import_ifc, preview_ifc,
};
use viewport_poc::mgt::{
    export_mgt, import_civil_json_bytes, import_mgt, import_mgt_bytes, merge_models,
};
use viewport_poc::results_export::{self, Delimiter, ResultTable};
use viewport_poc::table_import::{
    DEFAULT_TABLE_TOL_MM, DEFAULT_UNIT_SCALE, OnError, TABLE_IMPORT_STATUS, TableImportOptions,
    TableImportReport, TableTemplate, apply_table_import,
};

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
    /// DXF underlay tracing layer (M4a; Ribbon + palette only).
    DxfUnderlay,
    /// CSV/TSV table batch import (M4b; Ribbon + palette only).
    ImportTable,
    /// IFC import, bounded subset (M4b; Ribbon + palette only).
    ImportIfc,
    ExportIfc,
    ResultsCsv,
    DesignTables,
    ExcelReport,
    MctShell,
}

impl IoTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [IoTool; 12] = [
        IoTool::ImportMgt,
        IoTool::ExportMgt,
        IoTool::ImportDxf,
        IoTool::ExportDxf,
        IoTool::DxfUnderlay,
        IoTool::ImportTable,
        IoTool::ImportIfc,
        IoTool::ExportIfc,
        IoTool::ResultsCsv,
        IoTool::DesignTables,
        IoTool::ExcelReport,
        IoTool::MctShell,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            IoTool::ImportMgt => "Import MGT/MCT/JSON File",
            IoTool::ExportMgt => "Export MGT File",
            IoTool::ImportDxf => "Import DXF File",
            IoTool::ExportDxf => "Export DXF File",
            IoTool::DxfUnderlay => "DXF Underlay (Tracing)",
            IoTool::ImportTable => "Import Table (CSV/TSV)",
            IoTool::ImportIfc => "Import IFC File",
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
            IoTool::ImportDxf | IoTool::ExportDxf | IoTool::DxfUnderlay => "model.dxf",
            IoTool::ImportTable => "nodes.csv",
            IoTool::ImportIfc | IoTool::ExportIfc => "model.ifc",
            IoTool::ResultsCsv => "results.csv",
            IoTool::DesignTables => "design_results.csv",
            IoTool::ExcelReport => "excel_report.csv",
            IoTool::MctShell => "commands.mct",
        }
    }

    fn extension(self) -> &'static str {
        match self {
            IoTool::ImportMgt | IoTool::ExportMgt => "mgt",
            IoTool::ImportDxf | IoTool::ExportDxf | IoTool::DxfUnderlay => "dxf",
            IoTool::ImportTable => "csv",
            IoTool::ImportIfc | IoTool::ExportIfc => "ifc",
            IoTool::ResultsCsv | IoTool::DesignTables | IoTool::ExcelReport => "csv",
            IoTool::MctShell => "mct",
        }
    }

    fn is_import(self) -> bool {
        matches!(
            self,
            IoTool::ImportMgt | IoTool::ImportDxf | IoTool::ImportTable | IoTool::ImportIfc
        )
    }

    /// Whole-model imports offer replace/merge; the table import
    /// always applies onto the current model (ids/names resolve
    /// against it), so it has no replace/merge choice.
    fn is_whole_model_import(self) -> bool {
        matches!(
            self,
            IoTool::ImportMgt | IoTool::ImportDxf | IoTool::ImportIfc
        )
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
    /// B1a soil pressure (generated surface springs only).
    pub inc_soil: bool,
    pub inc_design: bool,
    /// MCT shell command text.
    pub shell_text: String,
    /// DXF (M4a): assumed unit when the file has no `$INSUNITS`
    /// (`true` = mm, the default; `false` = m).
    pub dxf_assumed_mm: bool,
    /// DXF merge tolerance (mm, GUI-editable; persisted on use).
    pub dxf_tol_mm: f64,
    /// DXF arc discretisation (segments per full circle).
    pub dxf_arc_segments: u32,
    /// DXF underlay intersection snap-point cap.
    pub dxf_intersection_cap: usize,
    /// Last DXF preview and the path it was computed for.
    pub dxf_preview: Option<DxfPreview>,
    pub dxf_preview_path: String,
    /// Mapping kinds the preview counts were computed with (stale
    /// counts are flagged when the user edits a kind afterwards).
    pub dxf_preview_kinds: Vec<(String, LayerKind)>,
    /// Layer mapping rows being edited (seeded from the persisted
    /// table + the previewed layers; persisted on import).
    pub dxf_mappings: Vec<LayerMapping>,
    /// Table import (M4b): chosen template + pasted/loaded text.
    pub table_template: TableTemplate,
    pub table_text: String,
    /// Length-unit scale to metres (GUI-editable; persisted on use).
    pub table_unit_scale: f64,
    /// Coincident-node merge tolerance (mm; persisted on use).
    pub table_tol_mm: f64,
    /// Error rows: skip (true) or abort the batch (false).
    pub table_skip_errors: bool,
    /// Header row: 0 = auto-detect, 1 = yes, 2 = no.
    pub table_header_mode: u8,
    /// Column mapping being edited (empty = auto from header /
    /// positional; seeded by the first preview).
    pub table_mapping: Vec<Option<usize>>,
    /// Last dry-run preview and the input fingerprint it belongs to
    /// (stale previews are flagged, like the DXF mapping kinds).
    pub table_preview: Option<TableImportReport>,
    pub table_preview_key: String,
    /// IFC import (M4b): merge tolerance (mm) + extra scale.
    pub ifc_tol_mm: f64,
    pub ifc_extra_scale: f64,
    pub ifc_preview: Option<IfcPreview>,
    pub ifc_preview_path: String,
    pub error: Option<String>,
    pub message: Option<String>,
}

impl IoDraft {
    fn new(
        tool: IoTool,
        prefs: &viewport_poc::dxf_model::DxfPrefs,
        table_prefs: &viewport_poc::table_import::TableImportPrefs,
        ifc_prefs: &viewport_poc::ifc_import::IfcImportPrefs,
    ) -> Self {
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
            inc_soil: true,
            inc_design: true,
            shell_text:
                "; MCT commands, e.g.\n*USE-STLD, DL\n*CONLOAD\n   2, 0, 0, -10000, 0, 0, 0,\n"
                    .into(),
            dxf_assumed_mm: true,
            dxf_tol_mm: prefs.tol_mm,
            dxf_arc_segments: prefs.arc_segments,
            dxf_intersection_cap: prefs.intersection_cap,
            dxf_preview: None,
            dxf_preview_path: String::new(),
            dxf_preview_kinds: Vec::new(),
            dxf_mappings: prefs.mappings.clone(),
            table_template: TableTemplate::Nodes,
            table_text: String::new(),
            table_unit_scale: table_prefs.unit_scale,
            table_tol_mm: table_prefs.tol_mm,
            table_skip_errors: table_prefs.on_error == OnError::Skip,
            table_header_mode: 0,
            table_mapping: Vec::new(),
            table_preview: None,
            table_preview_key: String::new(),
            ifc_tol_mm: ifc_prefs.tol_mm,
            ifc_extra_scale: ifc_prefs.extra_scale,
            ifc_preview: None,
            ifc_preview_path: String::new(),
            error: None,
            message: None,
        }
    }

    /// Table-import options from the draft values.
    fn table_options(&self) -> TableImportOptions {
        TableImportOptions {
            unit_scale: self.table_unit_scale,
            tol_m: self.table_tol_mm / 1000.0,
            on_error: if self.table_skip_errors {
                OnError::Skip
            } else {
                OnError::Abort
            },
            has_header: match self.table_header_mode {
                1 => Some(true),
                2 => Some(false),
                _ => None,
            },
            delimiter: None,
            mapping: (!self.table_mapping.is_empty()).then(|| self.table_mapping.clone()),
        }
    }

    /// Fingerprint of everything the table preview depends on.
    fn table_key(&self) -> String {
        format!(
            "{:?}|{}|{}|{}|{}|{}|{:?}",
            self.table_template,
            self.table_text,
            self.table_unit_scale,
            self.table_tol_mm,
            self.table_skip_errors,
            self.table_header_mode,
            self.table_mapping
        )
    }

    /// IFC-import options from the draft values.
    fn ifc_options(&self) -> IfcImportOptions {
        IfcImportOptions {
            tol_m: self.ifc_tol_mm / 1000.0,
            extra_scale: self.ifc_extra_scale,
        }
    }

    /// Import options from the draft values.
    fn dxf_options(&self) -> DxfImportOptions {
        DxfImportOptions {
            tol_m: self.dxf_tol_mm / 1000.0,
            arc_segments: self.dxf_arc_segments,
            assumed_scale: if self.dxf_assumed_mm { 0.001 } else { 1.0 },
            mappings: self.dxf_mappings.clone(),
        }
    }
}

/// Runtime cache of one loaded underlay (the project file stores only
/// the [`UnderlayRef`]; segments are re-read from the drawing).
#[derive(Debug, Clone, PartialEq)]
pub enum UnderlayStatus {
    Ok,
    /// File not found / unreadable: shown invalid, never an error.
    Missing,
    Error(String),
}

#[derive(Debug, Clone)]
pub struct LoadedUnderlay {
    pub path: String,
    pub unit_scale: f64,
    pub arc_segments: u32,
    pub intersection_cap: usize,
    /// Raw segments in metres (transform not applied).
    pub segments: Vec<([f64; 3], [f64; 3])>,
    /// Snap points in model coordinates (transform applied; rebuilt
    /// when the transform edits).
    pub snap_world: Vec<([f64; 3], UnderlaySnap)>,
    pub intersections_capped: bool,
    pub status: UnderlayStatus,
    /// Transform the `snap_world` points were built with.
    transform_key: (u64, u64, u64, u64, u64),
}

fn transform_key(r: &UnderlayRef) -> (u64, u64, u64, u64, u64) {
    (
        r.offset[0].to_bits() ^ r.offset[1].to_bits().rotate_left(21),
        r.offset[2].to_bits(),
        r.scale.to_bits(),
        r.rotation_deg.to_bits(),
        r.unit_scale.to_bits(),
    )
}

#[derive(Default)]
pub struct IoState {
    pub draft: Option<IoDraft>,
    pub pin_right: bool,
    /// Loaded underlay linework cache, synced with
    /// `snapview.named.underlays` (the persisted references).
    pub underlays: Vec<LoadedUnderlay>,
}

impl ViewportApp {
    pub(crate) fn open_io_tool(&mut self, tool: IoTool) {
        if self.project.model.is_none()
            && !matches!(
                tool,
                IoTool::ImportMgt
                    | IoTool::ImportDxf
                    | IoTool::DxfUnderlay
                    | IoTool::ImportTable
                    | IoTool::ImportIfc
            )
        {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        }
        let mut draft = IoDraft::new(
            tool,
            &self.dxf_prefs.clone(),
            &self.table_prefs.clone(),
            &self.ifc_prefs.clone(),
        );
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
    if d.inc_soil && !model.surface_springs().is_empty() {
        tables.push(results_export::soil_pressure_table(model, an));
    }
    if d.inc_soil && !model.soil_springs().is_empty() {
        tables.push(results_export::soil_spring_table(model, an));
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

impl ViewportApp {
    /// Persist the draft's DXF values (tolerance / arc segments /
    /// intersection cap / layer mapping) into the local settings.
    fn persist_dxf_prefs(&mut self, d: &IoDraft) {
        let prefs = viewport_poc::dxf_model::DxfPrefs {
            tol_mm: d.dxf_tol_mm,
            arc_segments: d.dxf_arc_segments,
            mappings: d.dxf_mappings.clone(),
            intersection_cap: d.dxf_intersection_cap,
        }
        .sanitized();
        if prefs != self.dxf_prefs {
            self.dxf_prefs = prefs;
            self.persist_settings();
        }
    }

    /// Persist the draft's table-import values (unit scale /
    /// tolerance / error policy) into the local settings.
    fn persist_table_prefs(&mut self, d: &IoDraft) {
        let prefs = viewport_poc::table_import::TableImportPrefs {
            unit_scale: d.table_unit_scale,
            tol_mm: d.table_tol_mm,
            on_error: if d.table_skip_errors {
                OnError::Skip
            } else {
                OnError::Abort
            },
        }
        .sanitized();
        if prefs != self.table_prefs {
            self.table_prefs = prefs;
            self.persist_settings();
        }
    }

    /// Persist the draft's IFC-import values (tolerance / extra
    /// scale) into the local settings.
    fn persist_ifc_prefs(&mut self, d: &IoDraft) {
        let prefs = viewport_poc::ifc_import::IfcImportPrefs {
            tol_mm: d.ifc_tol_mm,
            extra_scale: d.ifc_extra_scale,
        }
        .sanitized();
        if prefs != self.ifc_prefs {
            self.ifc_prefs = prefs;
            self.persist_settings();
        }
    }

    /// Sync the underlay linework cache with the persisted references
    /// (`snapview.named.underlays`).  Missing files become `Missing`
    /// entries (shown invalid in the dialog, never an error); the
    /// model and undo stack are untouched.
    pub(crate) fn sync_underlays(&mut self) {
        let cap = self.dxf_prefs.intersection_cap;
        // Fast path (called every frame): nothing changed and every
        // underlay loaded — keep the cache as is instead of deep
        // cloning the linework.  A missing file keeps retrying, so
        // restoring it recovers without reopening the project.
        let unchanged = self.io.underlays.len() == self.snapview.named.underlays.len()
            && self
                .snapview
                .named
                .underlays
                .iter()
                .zip(self.io.underlays.iter())
                .all(|(r, u)| {
                    u.path == r.path
                        && u.unit_scale == r.unit_scale
                        && u.arc_segments == r.arc_segments
                        && u.intersection_cap == cap
                        && u.transform_key == transform_key(r)
                        && u.status == UnderlayStatus::Ok
                });
        if unchanged {
            return;
        }
        let refs = self.snapview.named.underlays.clone();
        let mut next: Vec<LoadedUnderlay> = Vec::with_capacity(refs.len());
        for r in &refs {
            let cached = self.io.underlays.iter().find(|u| {
                u.path == r.path
                    && u.unit_scale == r.unit_scale
                    && u.arc_segments == r.arc_segments
                    && u.intersection_cap == cap
                    && u.status != UnderlayStatus::Missing
            });
            let mut loaded = match cached {
                Some(u) => u.clone(),
                None => load_underlay(r, cap),
            };
            if loaded.transform_key != transform_key(r) {
                rebuild_underlay_snap(&mut loaded, r);
            }
            next.push(loaded);
        }
        self.io.underlays = next;
    }

    /// Underlay snap candidates near the cursor (M4a), for
    /// `snap::resolve_ext`.  Only visible, successfully loaded
    /// underlays contribute.
    pub(crate) fn underlay_snap_candidates(
        &self,
        cursor: [f64; 2],
        screen: [f64; 2],
        radius: f64,
    ) -> Vec<structural_model::snap::UnderlayCandidate> {
        let mut out = Vec::new();
        if self.io.underlays.is_empty() {
            return out;
        }
        let pr = self.camera.projector(screen[0], screen[1]);
        for (r, loaded) in self
            .snapview
            .named
            .underlays
            .iter()
            .zip(self.io.underlays.iter())
        {
            if !r.visible || loaded.status != UnderlayStatus::Ok {
                continue;
            }
            for (world, kind) in &loaded.snap_world {
                if let Some(s) = pr.project(*world)
                    && (s.x - cursor[0]).abs() <= radius
                    && (s.y - cursor[1]).abs() <= radius
                {
                    out.push(structural_model::snap::UnderlayCandidate {
                        screen: [s.x, s.y],
                        world: *world,
                        kind: *kind,
                    });
                }
            }
        }
        out
    }
}

fn load_underlay(r: &UnderlayRef, cap: usize) -> LoadedUnderlay {
    let mut loaded = LoadedUnderlay {
        path: r.path.clone(),
        unit_scale: r.unit_scale,
        arc_segments: r.arc_segments,
        intersection_cap: cap,
        segments: Vec::new(),
        snap_world: Vec::new(),
        intersections_capped: false,
        status: UnderlayStatus::Missing,
        transform_key: (0, 0, 0, 0, 0),
    };
    match std::fs::read_to_string(&r.path) {
        Ok(text) => {
            // The stored unit scale wins over the file/assumption so a
            // reload never silently changes size: pass it as the
            // assumption and, when the file declares its own unit,
            // rescale from that to the stored scale.
            let (segs, preview) = underlay_segments(&text, r.unit_scale, r.arc_segments);
            let factor = if preview.unit_from_file && preview.unit_scale > 0.0 {
                r.unit_scale / preview.unit_scale
            } else {
                1.0
            };
            loaded.segments = segs
                .into_iter()
                .map(|(a, b)| {
                    (
                        [a[0] * factor, a[1] * factor, a[2] * factor],
                        [b[0] * factor, b[1] * factor, b[2] * factor],
                    )
                })
                .collect();
            loaded.status = UnderlayStatus::Ok;
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            loaded.status = UnderlayStatus::Missing;
        }
        Err(e) => {
            loaded.status = UnderlayStatus::Error(e.to_string());
        }
    }
    rebuild_underlay_snap(&mut loaded, r);
    loaded
}

fn rebuild_underlay_snap(loaded: &mut LoadedUnderlay, r: &UnderlayRef) {
    let transformed: Vec<([f64; 3], [f64; 3])> = loaded
        .segments
        .iter()
        .map(|(a, b)| (r.transform(*a), r.transform(*b)))
        .collect();
    let (points, capped) = underlay_snap_points(&transformed, loaded.intersection_cap);
    loaded.snap_world = points;
    loaded.intersections_capped = capped;
    loaded.transform_key = transform_key(r);
}

/// Draw the visible underlays under the model overlays (M4a).
/// Painter linework with the per-underlay opacity; a very large
/// drawing is drawn in full (frame rate on real hardware is
/// unverified — partial, stated in the dialog).
pub fn draw_underlays(
    app: &ViewportApp,
    rect: egui::Rect,
    painter: &egui::Painter,
    w: f64,
    h: f64,
) {
    if app.snapview.named.underlays.is_empty() {
        return;
    }
    // The cache is synced every frame in `show_windows` (the viewport
    // holds an immutable scene borrow here).
    let pr = app.camera.projector(w, h);
    for (r, loaded) in app
        .snapview
        .named
        .underlays
        .iter()
        .zip(app.io.underlays.iter())
    {
        if !r.visible || loaded.status != UnderlayStatus::Ok {
            continue;
        }
        let alpha = (r.opacity.clamp(0.0, 1.0) * 255.0) as u8;
        let colour = egui::Color32::from_rgba_unmultiplied(110, 175, 230, alpha);
        let stroke = egui::Stroke::new(1.0_f32, colour);
        let mut shapes = Vec::with_capacity(loaded.segments.len());
        for (a, b) in &loaded.segments {
            if let (Some(pa), Some(pb)) = (pr.project(r.transform(*a)), pr.project(r.transform(*b)))
            {
                shapes.push(egui::Shape::line_segment(
                    [
                        egui::pos2(rect.min.x + pa.x as f32, rect.min.y + pa.y as f32),
                        egui::pos2(rect.min.x + pb.x as f32, rect.min.y + pb.y as f32),
                    ],
                    stroke,
                ));
            }
        }
        painter.add(egui::Shape::Vec(shapes));
    }
}

/// Compute the DXF preview for the draft path and seed mapping rows
/// for every layer in the file (saved mappings win).
fn compute_dxf_preview(app: &ViewportApp, d: &mut IoDraft) {
    let text = match std::fs::read_to_string(&d.path) {
        Ok(t) => t,
        Err(e) => {
            d.error = Some(trf!("read failed: {e}", "读取失败：{e}"));
            d.dxf_preview = None;
            return;
        }
    };
    let preview = preview_dxf(&text, &d.dxf_options());
    for layer in preview.layers() {
        if !d
            .dxf_mappings
            .iter()
            .any(|m| m.layer.eq_ignore_ascii_case(&layer))
        {
            d.dxf_mappings.push(LayerMapping {
                kind: if layer.eq_ignore_ascii_case("TRUSS") {
                    LayerKind::Truss
                } else {
                    LayerKind::Beam
                },
                layer,
                section: None,
                material: None,
            });
        }
    }
    let _ = app;
    d.error = None;
    d.dxf_preview_path = d.path.clone();
    d.dxf_preview_kinds = d
        .dxf_mappings
        .iter()
        .map(|m| (m.layer.clone(), m.kind))
        .collect();
    d.dxf_preview = Some(preview);
}

/// Table text for preview/import: the pasted text, or the file at
/// `d.path` when the text area is empty.
fn table_source_text(d: &IoDraft) -> Result<String, String> {
    if !d.table_text.trim().is_empty() {
        return Ok(d.table_text.clone());
    }
    std::fs::read_to_string(&d.path).map_err(|e| trf!("read failed: {e}", "读取失败：{e}"))
}

/// Dry-run the table import on a clone of the current model (the
/// preview counts/errors are the real apply outcome).
fn compute_table_preview(app: &ViewportApp, d: &mut IoDraft) {
    let text = match table_source_text(d) {
        Ok(t) => t,
        Err(e) => {
            d.error = Some(e);
            d.table_preview = None;
            return;
        }
    };
    if d.table_text.trim().is_empty() {
        d.table_text = text.clone();
    }
    let mut scratch = app
        .project
        .model
        .clone()
        .unwrap_or_else(viewport_poc::edit_model::EditModel::new);
    let report = apply_table_import(&mut scratch, d.table_template, &text, &d.table_options());
    // Seed the editable mapping from the parse actually used.
    if d.table_mapping.is_empty() {
        d.table_mapping = report.mapping.clone();
    }
    d.error = None;
    d.table_preview_key = d.table_key();
    d.table_preview = Some(report);
}

fn compute_ifc_preview(d: &mut IoDraft) {
    let text = match std::fs::read_to_string(&d.path) {
        Ok(t) => t,
        Err(e) => {
            d.error = Some(trf!("read failed: {e}", "读取失败：{e}"));
            d.ifc_preview = None;
            return;
        }
    };
    match preview_ifc(&text, &d.ifc_options()) {
        Ok(preview) => {
            d.error = None;
            d.ifc_preview_path = d.path.clone();
            d.ifc_preview = Some(preview);
        }
        Err(e) => {
            d.error = Some(e);
            d.ifc_preview = None;
        }
    }
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.snapview.named.underlays.is_empty() {
        app.sync_underlays();
    }
    let Some(mut d) = app.io.draft.take() else {
        return;
    };
    let mut open = true;
    let (mut action, mut close, mut browse) = (false, false, false);
    let mut preview_clicked = false;
    let (mut copy_template, mut save_template, mut read_table_file) = (false, false, false);
    // Library names for the layer-mapping combos (M4a).
    let (section_names, material_names): (Vec<String>, Vec<String>) = app
        .project
        .model
        .as_ref()
        .map(|m| {
            (
                m.sections().iter().map(|x| x.name.clone()).collect(),
                m.materials().iter().map(|x| x.name.clone()).collect(),
            )
        })
        .unwrap_or_default();
    // Underlay rows are edited on a clone and written back after the
    // window (the closure cannot borrow the app).
    let mut underlay_refs = app.snapview.named.underlays.clone();
    let underlay_status: Vec<String> = app
        .io
        .underlays
        .iter()
        .map(|u| match &u.status {
            UnderlayStatus::Ok => {
                if u.intersections_capped {
                    trf!(
                        "{} segments; intersection snap capped at {} (partial)",
                        "{} 条线段；交点捕捉已达上限 {}（partial）",
                        u.segments.len(),
                        u.intersection_cap
                    )
                } else {
                    trf!("{} segments", "{} 条线段", u.segments.len())
                }
            }
            UnderlayStatus::Missing => {
                tr("file missing — underlay invalid (not drawn)").to_string()
            }
            UnderlayStatus::Error(e) => trf!("read error: {e}", "读取错误：{e}"),
        })
        .collect();
    let mut underlay_remove: Option<usize> = None;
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
                IoTool::ImportMgt | IoTool::ImportDxf | IoTool::ImportTable | IoTool::ImportIfc => {
                    tr("Import")
                }
                IoTool::DxfUnderlay => tr("Add underlay"),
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
                IoTool::ImportDxf => {
                    ui.horizontal_wrapped(|ui| {
                        theme::status_badge_label(ui, DXF_DEFAULTS_STATUS);
                        ui.label(theme::small(tr(
                            "DXF drawing import: LINE / LWPOLYLINE / POLYLINE (bulge arcs) / ARC / CIRCLE / INSERT blocks (one level) become members per the layer mapping below; $INSUNITS is converted to metres. Text, dimensions, hatches, splines and nested blocks are counted in the preview, never silently skipped. Supports and loads are not in a drawing. DWG is not read — save as DXF in CAD first.",
                        )));
                    });
                }
                IoTool::DxfUnderlay => {
                    ui.horizontal_wrapped(|ui| {
                        theme::status_badge_label(ui, DXF_DEFAULTS_STATUS);
                        ui.label(theme::small(tr(
                            "DXF underlay (tracing): the drawing linework is shown as a read-only reference layer — not part of the model, not in the undo stack. Direct modeling (M) snaps to its endpoints, mid-points and intersections. The project file stores only the path and transform; a missing file is shown invalid. Text/dimensions/hatches are not drawn. DWG is not read — save as DXF in CAD first.",
                        )));
                    });
                }
                IoTool::ExportDxf => {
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
                IoTool::ImportTable => {
                    ui.horizontal_wrapped(|ui| {
                        theme::status_badge_label(ui, TABLE_IMPORT_STATUS);
                        ui.label(theme::small(tr(
                            "Table batch import (CSV/TSV): paste from Excel or read a file. Node/element numbers in the table are the model numbers (existing ids update); section/material names resolve against the model library. Lengths use the unit scale below; nodal loads are kN / kN·m. xlsx is not read — save as CSV in Excel, or paste (tab-delimited). The whole batch is one undo step.",
                        )));
                    });
                }
                IoTool::ImportIfc => {
                    ui.horizontal_wrapped(|ui| {
                        theme::status_badge_label(ui, IFC_IMPORT_STATUS);
                        ui.label(theme::small(tr(
                            "IFC import (bounded subset): IfcBeam/IfcColumn/IfcMember axis + rectangular/circular/I/hollow profiles, IfcPlate/IfcSlab/IfcWall plates; length unit from the file; material names from associations (elastic values are defaults by name, editable after import). Partial: property sets, openings, curved axes and analysis-view entities are not imported and are counted in the preview; not yet calibrated against a real Revit export.",
                        )));
                    });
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
                        ui.checkbox(&mut d.inc_soil, tr("Soil pressure"));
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
            if d.tool == IoTool::ImportDxf {
                dxf_import_section(
                    ui,
                    &mut d,
                    &section_names,
                    &material_names,
                    &mut preview_clicked,
                );
            }
            if d.tool == IoTool::ImportTable {
                table_import_section(
                    ui,
                    &mut d,
                    &mut preview_clicked,
                    &mut copy_template,
                    &mut save_template,
                    &mut read_table_file,
                );
            }
            if d.tool == IoTool::ImportIfc {
                ifc_import_section(ui, &mut d, &mut preview_clicked);
            }
            if d.tool == IoTool::DxfUnderlay {
                underlay_section(
                    ui,
                    &mut d,
                    &mut underlay_refs,
                    &underlay_status,
                    &mut underlay_remove,
                    &mut preview_clicked,
                );
            }
            if d.tool.is_whole_model_import() {
                ui.horizontal_wrapped(|ui| {
                    ui.radio_value(&mut d.merge, false, tr("Replace current model"));
                    ui.radio_value(&mut d.merge, true, tr("Merge into current model"));
                });
            }
            if d.tool.is_import() {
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

    if preview_clicked {
        match d.tool {
            IoTool::ImportTable => compute_table_preview(app, &mut d),
            IoTool::ImportIfc => compute_ifc_preview(&mut d),
            _ => compute_dxf_preview(app, &mut d),
        }
    }
    if copy_template {
        ctx.copy_text(d.table_template.template_csv().to_string());
        d.message = Some(tr("Template copied to the clipboard").to_string());
    }
    if save_template {
        match std::fs::write(&d.path, d.table_template.template_csv()) {
            Ok(()) => {
                d.error = None;
                d.message = Some(trf!("Template written to {}", "模板已写入 {}", d.path));
            }
            Err(e) => d.error = Some(trf!("write failed: {e}", "写入失败：{e}")),
        }
    }
    if read_table_file {
        match std::fs::read_to_string(&d.path) {
            Ok(t) => {
                d.table_text = t;
                d.table_mapping.clear();
                d.table_preview = None;
                d.error = None;
            }
            Err(e) => d.error = Some(trf!("read failed: {e}", "读取失败：{e}")),
        }
    }
    if let Some(i) = underlay_remove
        && i < underlay_refs.len()
    {
        underlay_refs.remove(i);
    }
    if underlay_refs != app.snapview.named.underlays {
        app.snapview.named.underlays = underlay_refs;
        app.sync_underlays();
    }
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

/// Shared DXF value rows: assumed unit, merge tolerance, arc
/// segments (+ intersection cap for the underlay).  Every value is
/// GUI-editable with a reset and its verification status.
fn dxf_value_rows(ui: &mut egui::Ui, d: &mut IoDraft, underlay: bool) {
    let lw = theme::form_label_width(ui);
    let from_file = d
        .dxf_preview
        .as_ref()
        .filter(|_| d.dxf_preview_path == d.path)
        .filter(|p| p.unit_from_file);
    if let Some(p) = from_file {
        theme::form_row(ui, lw, tr("Units"), |ui| {
            ui.label(theme::small(trf!(
                "{} from $INSUNITS {} — converted to metres (×{})",
                "{}（来自 $INSUNITS {}）— 已换算为米（×{}）",
                p.unit_name,
                p.insunits.unwrap_or(0),
                p.unit_scale
            )));
        });
    } else {
        theme::form_row(ui, lw, tr("Assumed units"), |ui| {
            ui.radio_value(&mut d.dxf_assumed_mm, true, tr("mm (default)"));
            ui.radio_value(&mut d.dxf_assumed_mm, false, tr("m"));
            ui.label(theme::small(tr("used only when the file has no $INSUNITS")));
        });
    }
    if !underlay {
        theme::form_row(ui, lw, tr("Merge tolerance (mm)"), |ui| {
            ui.add(
                egui::DragValue::new(&mut d.dxf_tol_mm)
                    .range(0.0..=1000.0)
                    .speed(0.1),
            );
            if theme::reset_button(ui, d.dxf_tol_mm != DEFAULT_MERGE_TOL_MM) {
                d.dxf_tol_mm = DEFAULT_MERGE_TOL_MM;
            }
            theme::status_badge_label(ui, DXF_DEFAULTS_STATUS);
        });
    }
    theme::form_row(ui, lw, tr("Arc segments (full circle)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.dxf_arc_segments)
                .range(4..=720)
                .speed(1.0),
        );
        if theme::reset_button(ui, d.dxf_arc_segments != DEFAULT_ARC_SEGMENTS) {
            d.dxf_arc_segments = DEFAULT_ARC_SEGMENTS;
        }
        theme::status_badge_label(ui, DXF_DEFAULTS_STATUS);
    });
    if underlay {
        theme::form_row(ui, lw, tr("Intersection snap cap"), |ui| {
            ui.add(
                egui::DragValue::new(&mut d.dxf_intersection_cap)
                    .range(0..=1_000_000)
                    .speed(100.0),
            );
            if theme::reset_button(ui, d.dxf_intersection_cap != DEFAULT_INTERSECTION_CAP) {
                d.dxf_intersection_cap = DEFAULT_INTERSECTION_CAP;
            }
            theme::status_badge_label(ui, DXF_DEFAULTS_STATUS);
        });
    }
}

/// Preview summary lines (entities, segments, skipped, warnings).
fn dxf_preview_lines(ui: &mut egui::Ui, d: &IoDraft) {
    let Some(p) = &d.dxf_preview else {
        ui.label(theme::small(tr(
            "Preview first to see entity/layer counts, the skipped list and the layer mapping table.",
        )));
        return;
    };
    if d.dxf_preview_path != d.path {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("Path changed — preview again before importing."),
        );
        return;
    }
    let kinds_stale = d.dxf_mappings.iter().any(|m| {
        d.dxf_preview_kinds
            .iter()
            .find(|(l, _)| l.eq_ignore_ascii_case(&m.layer))
            .is_some_and(|(_, k)| *k != m.kind)
    });
    if kinds_stale {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("Layer mapping changed — preview again to update the counts."),
        );
    }
    let entities: Vec<String> = p
        .entity_counts
        .iter()
        .map(|(k, n)| format!("{k} ×{n}"))
        .collect();
    ui.label(theme::small(trf!(
        "Entities: {}",
        "实体：{}",
        entities.join(", ")
    )));
    ui.label(theme::small(trf!(
        "Will create {} member segment(s) ({} from arc discretisation), {} point(s); {} block(s) expanded, {} nested block(s) skipped (partial)",
        "将生成 {} 条杆件线段（其中弧离散 {} 条）、{} 个点；展开块 {} 个，跳过嵌套块 {} 个（partial）",
        p.segments,
        p.arc_segments_created,
        p.points,
        p.inserts_expanded,
        p.nested_inserts_skipped
    )));
    if !p.skipped.is_empty() {
        let skipped: Vec<String> = p.skipped.iter().map(|(k, n)| format!("{k} ×{n}")).collect();
        ui.label(theme::small(trf!(
            "Skipped (not imported): {}",
            "跳过（不导入）：{}",
            skipped.join(", ")
        )));
    }
    for w in &p.warnings {
        ui.label(theme::small(w.clone()));
    }
}

fn dxf_import_section(
    ui: &mut egui::Ui,
    d: &mut IoDraft,
    section_names: &[String],
    material_names: &[String],
    preview_clicked: &mut bool,
) {
    dxf_value_rows(ui, d, false);
    ui.horizontal(|ui| {
        if ui.button(tr("Preview")).clicked() {
            *preview_clicked = true;
        }
        ui.label(theme::small(tr(
            "Tolerance, arc segments and the layer mapping are saved to the local settings on import and reused across projects.",
        )));
    });
    dxf_preview_lines(ui, d);
    // Layer mapping table (only layers of the previewed file).
    let Some(p) = d
        .dxf_preview
        .clone()
        .filter(|_| d.dxf_preview_path == d.path)
    else {
        return;
    };
    ui.separator();
    ui.label(theme::small(tr(
        "Layer mapping — section/material names resolve against the open model's library; unresolved names keep the steel default and are reported.",
    )));
    egui::Grid::new("nx_dxf_layer_map")
        .num_columns(5)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label(theme::small(tr("Layer")));
            ui.label(theme::small(tr("Segments")));
            ui.label(theme::small(tr("Kind")));
            ui.label(theme::small(tr("Section")));
            ui.label(theme::small(tr("Material")));
            ui.end_row();
            for (layer, count) in &p.layer_counts {
                let Some(m) = d
                    .dxf_mappings
                    .iter_mut()
                    .find(|m| m.layer.eq_ignore_ascii_case(layer))
                else {
                    continue;
                };
                ui.label(theme::small(layer.clone()));
                ui.label(theme::small(count.to_string()));
                egui::ComboBox::from_id_salt(("dxf_kind", layer))
                    .selected_text(tr(m.kind.label()))
                    .width(92.0)
                    .show_ui(ui, |ui| {
                        for kind in LayerKind::ALL {
                            ui.selectable_value(&mut m.kind, kind, tr(kind.label()));
                        }
                    });
                name_combo(ui, ("dxf_sec", layer), &mut m.section, section_names);
                name_combo(ui, ("dxf_mat", layer), &mut m.material, material_names);
                ui.end_row();
            }
        });
}

/// Table-import dialog section (M4b item ④): template, paste area,
/// value rows, column mapping and the dry-run preview.
#[allow(clippy::too_many_arguments)]
fn table_import_section(
    ui: &mut egui::Ui,
    d: &mut IoDraft,
    preview_clicked: &mut bool,
    copy_template: &mut bool,
    save_template: &mut bool,
    read_table_file: &mut bool,
) {
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Template"), |ui| {
        let before = d.table_template;
        egui::ComboBox::from_id_salt("nx_table_template")
            .selected_text(tr(d.table_template.label()))
            .width(150.0)
            .show_ui(ui, |ui| {
                for t in TableTemplate::ALL {
                    ui.selectable_value(&mut d.table_template, t, tr(t.label()));
                }
            });
        if d.table_template != before {
            d.table_mapping.clear();
            d.table_preview = None;
        }
        if ui.button(tr("Copy template")).clicked() {
            *copy_template = true;
        }
        if ui.button(tr("Save template")).clicked() {
            *save_template = true;
        }
        if ui.button(tr("Read file")).clicked() {
            *read_table_file = true;
        }
    });
    ui.add(
        egui::TextEdit::multiline(&mut d.table_text)
            .code_editor()
            .desired_rows(8)
            .desired_width(f32::INFINITY)
            .hint_text(tr("Paste CSV/TSV here (or Read file above)")),
    );
    theme::form_row(ui, lw, tr("Length unit scale"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.table_unit_scale)
                .range(1.0e-9..=1.0e6)
                .speed(0.001),
        );
        for (label, v) in [("mm", 0.001), ("cm", 0.01), ("m", 1.0)] {
            if ui
                .selectable_label((d.table_unit_scale - v).abs() < 1.0e-12, label)
                .clicked()
            {
                d.table_unit_scale = v;
            }
        }
        if theme::reset_button(ui, d.table_unit_scale != DEFAULT_UNIT_SCALE) {
            d.table_unit_scale = DEFAULT_UNIT_SCALE;
        }
        theme::status_badge_label(ui, TABLE_IMPORT_STATUS);
    });
    theme::form_row(ui, lw, tr("Merge tolerance (mm)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.table_tol_mm)
                .range(0.0..=1000.0)
                .speed(0.1),
        );
        if theme::reset_button(ui, d.table_tol_mm != DEFAULT_TABLE_TOL_MM) {
            d.table_tol_mm = DEFAULT_TABLE_TOL_MM;
        }
        ui.label(theme::small(tr("coincident nodes without an id merge")));
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(theme::small(tr("Error rows:")));
        ui.radio_value(&mut d.table_skip_errors, true, tr("Skip and report"));
        ui.radio_value(&mut d.table_skip_errors, false, tr("Abort whole batch"));
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(theme::small(tr("Header row:")));
        for (mode, label) in [
            (0u8, "Auto"),
            (1, "First row is header"),
            (2, "No header row"),
        ] {
            ui.radio_value(&mut d.table_header_mode, mode, tr(label));
        }
    });
    if ui.button(tr("Preview")).clicked() {
        *preview_clicked = true;
    }
    ui.label(theme::small(tr(
        "Preview is a dry run on a copy of the current model; unit scale, tolerance and error policy are saved to the local settings on import.",
    )));
    table_preview_lines(ui, d);
    // Column mapping grid (seeded by the preview parse).
    let Some(preview) = d.table_preview.clone() else {
        return;
    };
    if d.table_mapping.len() != d.table_template.fields().len() {
        return;
    }
    ui.separator();
    ui.label(theme::small(tr(
        "Column mapping — change a column and preview again to update the counts.",
    )));
    let n_cols = preview
        .header
        .len()
        .max(preview.mapping.iter().flatten().max().map_or(0, |m| m + 1))
        .max(1);
    egui::Grid::new("nx_table_mapping")
        .num_columns(3)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label(theme::small(tr("Field")));
            ui.label(theme::small(tr("Table column")));
            ui.label(theme::small(tr("Required")));
            ui.end_row();
            for (i, field) in d.table_template.fields().iter().enumerate() {
                ui.label(theme::small(field.key));
                let current = match d.table_mapping[i] {
                    Some(c) => preview
                        .header
                        .get(c)
                        .cloned()
                        .unwrap_or_else(|| format!("{} {}", tr("Table column"), c + 1)),
                    None => tr("(unmapped)").to_string(),
                };
                egui::ComboBox::from_id_salt(("table_map", i))
                    .selected_text(current)
                    .width(150.0)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(d.table_mapping[i].is_none(), tr("(unmapped)"))
                            .clicked()
                        {
                            d.table_mapping[i] = None;
                        }
                        for c in 0..n_cols {
                            let label = preview
                                .header
                                .get(c)
                                .cloned()
                                .unwrap_or_else(|| format!("{} {}", tr("Table column"), c + 1));
                            if ui
                                .selectable_label(d.table_mapping[i] == Some(c), label)
                                .clicked()
                            {
                                d.table_mapping[i] = Some(c);
                            }
                        }
                    });
                ui.label(theme::small(if field.required {
                    tr("required")
                } else {
                    tr("optional")
                }));
                ui.end_row();
            }
        });
}

fn table_preview_lines(ui: &mut egui::Ui, d: &IoDraft) {
    let Some(p) = &d.table_preview else {
        ui.label(theme::small(tr(
            "Preview first to see the delimiter/header detection, counts and error rows.",
        )));
        return;
    };
    if d.table_preview_key != d.table_key() {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("Input changed — preview again before importing."),
        );
    }
    let delim = match p.delimiter {
        '\t' => tr("tab"),
        ';' => tr("semicolon"),
        _ => tr("comma"),
    };
    ui.label(theme::small(trf!(
        "Delimiter: {}; header row: {}; {} data row(s), {} ok, {} error row(s)",
        "分隔符：{}；表头行：{}；数据 {} 行，正常 {} 行，错误 {} 行",
        delim,
        if p.has_header { tr("yes") } else { tr("no") },
        p.rows_total,
        p.rows_ok,
        p.errors.len()
    )));
    ui.label(theme::small(trf!(
        "Will create {} node(s) ({} updated, {} merged), {} element(s) ({} updated), {} section(s), {} material(s), {} load(s)",
        "将新建 {} 节点（更新 {}、合并 {}）、{} 单元（更新 {}）、{} 截面、{} 材料、{} 荷载",
        p.nodes_created,
        p.nodes_updated,
        p.nodes_merged,
        p.elements_created,
        p.elements_updated,
        p.sections_created + p.sections_updated,
        p.materials_created + p.materials_updated,
        p.loads_set
    )));
    if !p.cases_created.is_empty() {
        ui.label(theme::small(trf!(
            "New load case(s): {}",
            "新建荷载工况：{}",
            p.cases_created.join(", ")
        )));
    }
    for e in p.errors.iter().take(12) {
        ui.colored_label(
            ui.visuals().error_fg_color,
            trf!("Line {}: {}", "第 {} 行：{}", e.line, e.reason),
        );
    }
    if p.errors.len() > 12 {
        ui.label(theme::small(trf!(
            "… and {} more error row(s)",
            "……另有 {} 行错误",
            p.errors.len() - 12
        )));
    }
    for w in &p.warnings {
        ui.label(theme::small(w.clone()));
    }
}

/// IFC-import dialog section (M4b item ⑤): value rows + preview.
fn ifc_import_section(ui: &mut egui::Ui, d: &mut IoDraft, preview_clicked: &mut bool) {
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Merge tolerance (mm)"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.ifc_tol_mm)
                .range(0.0..=1000.0)
                .speed(0.1),
        );
        if theme::reset_button(ui, d.ifc_tol_mm != DEFAULT_IFC_TOL_MM) {
            d.ifc_tol_mm = DEFAULT_IFC_TOL_MM;
        }
        theme::status_badge_label(ui, IFC_IMPORT_STATUS);
    });
    theme::form_row(ui, lw, tr("Extra scale"), |ui| {
        ui.add(
            egui::DragValue::new(&mut d.ifc_extra_scale)
                .range(1.0e-9..=1.0e6)
                .speed(0.001),
        );
        if theme::reset_button(ui, d.ifc_extra_scale != 1.0) {
            d.ifc_extra_scale = 1.0;
        }
        ui.label(theme::small(tr(
            "multiplies the file unit (1 = trust the file)",
        )));
    });
    ui.horizontal(|ui| {
        if ui.button(tr("Preview")).clicked() {
            *preview_clicked = true;
        }
        ui.label(theme::small(tr(
            "Tolerance and extra scale are saved to the local settings on import.",
        )));
    });
    let Some(p) = &d.ifc_preview else {
        ui.label(theme::small(tr(
            "Preview first to see the schema, unit, entity counts and the skipped list.",
        )));
        return;
    };
    if d.ifc_preview_path != d.path {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("Path changed — preview again before importing."),
        );
        return;
    }
    ui.label(theme::small(trf!(
        "Schema {}; length unit {} (×{} to metres)",
        "模式 {}；长度单位 {}（换算为米 ×{}）",
        p.schema,
        p.unit_name,
        p.unit_scale
    )));
    let entities: Vec<String> = p
        .entity_counts
        .iter()
        .map(|(k, n)| format!("{k} ×{n}"))
        .collect();
    ui.label(theme::small(trf!(
        "Entities: {}",
        "实体：{}",
        entities.join(", ")
    )));
    ui.label(theme::small(trf!(
        "Will create {} member(s), {} plate(s), {} node(s), {} section(s), {} material(s)",
        "将生成 {} 杆件、{} 板、{} 节点、{} 截面、{} 材料",
        p.members,
        p.plates,
        p.nodes,
        p.sections,
        p.materials
    )));
    if !p.skipped.is_empty() {
        let skipped: Vec<String> = p.skipped.iter().map(|(k, n)| format!("{k} ×{n}")).collect();
        ui.label(theme::small(trf!(
            "Skipped (not imported): {}",
            "跳过（不导入）：{}",
            skipped.join(", ")
        )));
    }
    for w in &p.warnings {
        ui.label(theme::small(w.clone()));
    }
}

/// Section/material name combo: "(steel default)" plus library names;
/// a mapped name missing from the library stays visible.
fn name_combo(
    ui: &mut egui::Ui,
    salt: (&str, &String),
    value: &mut Option<String>,
    names: &[String],
) {
    let current = value
        .clone()
        .unwrap_or_else(|| tr("(steel default)").to_string());
    egui::ComboBox::from_id_salt(salt)
        .selected_text(current)
        .width(118.0)
        .show_ui(ui, |ui| {
            if ui
                .selectable_label(value.is_none(), tr("(steel default)"))
                .clicked()
            {
                *value = None;
            }
            if let Some(v) = value.clone()
                && !names.iter().any(|n| n.eq_ignore_ascii_case(&v))
            {
                let _ = ui.selectable_label(true, format!("{v} {}", tr("(not in library)")));
            }
            for n in names {
                if ui
                    .selectable_label(
                        value.as_deref().is_some_and(|v| v.eq_ignore_ascii_case(n)),
                        n,
                    )
                    .clicked()
                {
                    *value = Some(n.clone());
                }
            }
        });
}

fn underlay_section(
    ui: &mut egui::Ui,
    d: &mut IoDraft,
    refs: &mut [UnderlayRef],
    status: &[String],
    remove: &mut Option<usize>,
    preview_clicked: &mut bool,
) {
    dxf_value_rows(ui, d, true);
    ui.horizontal(|ui| {
        if ui.button(tr("Preview")).clicked() {
            *preview_clicked = true;
        }
        ui.label(theme::small(tr(
            "Add underlay uses the file path above; the transform is edited per underlay below and saved in the project file.",
        )));
    });
    dxf_preview_lines(ui, d);
    if refs.is_empty() {
        ui.label(theme::small(tr("No underlay in this project yet.")));
        return;
    }
    ui.separator();
    for (i, r) in refs.iter_mut().enumerate() {
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut r.visible, tr("Show"));
            ui.label(theme::small(r.path.clone()));
            if ui.small_button(tr("Remove")).clicked() {
                *remove = Some(i);
            }
        });
        if let Some(s) = status.get(i) {
            ui.label(theme::small(s.clone()));
        }
        let lw = theme::form_label_width(ui);
        theme::form_row(ui, lw, tr("Opacity"), |ui| {
            ui.add(egui::Slider::new(&mut r.opacity, 0.0..=1.0).fixed_decimals(2));
            if theme::reset_button(ui, r.opacity != UnderlayRef::DEFAULT_OPACITY) {
                r.opacity = UnderlayRef::DEFAULT_OPACITY;
            }
        });
        theme::form_row(ui, lw, tr("Offset (m)"), |ui| {
            for v in &mut r.offset {
                ui.add(egui::DragValue::new(v).speed(0.1));
            }
            if theme::reset_button(ui, r.offset != [0.0; 3]) {
                r.offset = [0.0; 3];
            }
        });
        theme::form_row(ui, lw, tr("Scale / rotation (°)"), |ui| {
            ui.add(egui::DragValue::new(&mut r.scale).speed(0.01));
            ui.add(egui::DragValue::new(&mut r.rotation_deg).speed(1.0));
            if theme::reset_button(ui, r.scale != 1.0 || r.rotation_deg != 0.0) {
                r.scale = 1.0;
                r.rotation_deg = 0.0;
            }
            theme::status_badge_label(ui, DXF_DEFAULTS_STATUS);
        });
    }
    ui.label(theme::small(tr(
        "Snap to underlay endpoints / mid-points / intersections is toggled in Snap Settings (F9 master switch). A large drawing is drawn in full; frame rate on real hardware is unverified (partial).",
    )));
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
        IoTool::ImportTable => {
            let has_model = app.project.model.as_ref().is_some_and(|m| m.n_nodes() > 0);
            if has_model && !d.confirm {
                d.error = Some(
                    tr("Tick the confirmation first — the table applies onto the current model")
                        .into(),
                );
                return;
            }
            let text = match table_source_text(d) {
                Ok(t) => t,
                Err(e) => {
                    d.error = Some(e);
                    return;
                }
            };
            if d.table_text.trim().is_empty() {
                d.table_text = text.clone();
            }
            // Apply on a clone; commit as one undo step.  An aborted
            // batch (error rows + abort policy) commits nothing.
            let mut model = app
                .project
                .model
                .clone()
                .unwrap_or_else(viewport_poc::edit_model::EditModel::new);
            let report =
                apply_table_import(&mut model, d.table_template, &text, &d.table_options());
            d.table_preview_key = d.table_key();
            d.table_preview = Some(report.clone());
            if !report.applied {
                d.error = Some(trf!(
                    "Aborted: {} error row(s) — nothing was imported (see preview)",
                    "已中止：{} 行错误——未导入任何内容（见预览）",
                    report.errors.len()
                ));
                return;
            }
            app.persist_table_prefs(d);
            let label = trf!(
                "{}: {}",
                "{}：{}",
                trs(d.tool.label()),
                tr(d.table_template.label())
            );
            if app.commit_edit(model, label) {
                d.error = None;
                d.confirm = false;
                d.message = Some(trf!("Imported: {}", "已导入：{}", report.summary()));
                app.messages.push(AppMessage::info(trf!(
                    "Imported: {}",
                    "已导入：{}",
                    report.summary()
                )));
                for e in report.errors.iter().take(20) {
                    app.messages.push(AppMessage::warning(trf!(
                        "Table import skipped line {}: {}",
                        "表格导入跳过第 {} 行：{}",
                        e.line,
                        e.reason
                    )));
                }
                for w in &report.warnings {
                    app.messages.push(AppMessage::warning(w.clone()));
                }
                app.rebuild_scene();
            }
        }
        IoTool::ImportMgt | IoTool::ImportDxf | IoTool::ImportIfc => {
            let has_model = app.project.model.as_ref().is_some_and(|m| m.n_nodes() > 0);
            if has_model && !d.confirm {
                d.error = Some(
                    tr("Tick the confirmation first — import replaces or merges the current model")
                        .into(),
                );
                return;
            }
            let bytes = match std::fs::read(&d.path) {
                Ok(b) => b,
                Err(e) => {
                    d.error = Some(trf!("read failed: {e}", "读取失败：{e}"));
                    return;
                }
            };
            let text = String::from_utf8_lossy(&bytes).into_owned();
            let parsed = if d.tool == IoTool::ImportMgt {
                // PP4b: real Civil NX files are GBK MCT or DBG JSON.
                let is_json = d.path.to_ascii_lowercase().ends_with(".json")
                    || bytes.iter().find(|b| !b.is_ascii_whitespace()) == Some(&b'{');
                if is_json {
                    import_civil_json_bytes(&bytes).map(|(m, r)| (m, r, None))
                } else {
                    import_mgt_bytes(&bytes).map(|(m, r)| (m, r, None))
                }
            } else if d.tool == IoTool::ImportIfc {
                match import_ifc(&text, &d.ifc_options()) {
                    Ok((m, r, p)) => {
                        d.ifc_preview = Some(p);
                        d.ifc_preview_path = d.path.clone();
                        app.persist_ifc_prefs(d);
                        Ok((m, r, None))
                    }
                    Err(e) => Err(e),
                }
            } else {
                let (materials, sections) = app
                    .project
                    .model
                    .as_ref()
                    .map(|m| (m.materials().to_vec(), m.sections().to_vec()))
                    .unwrap_or_default();
                import_dxf_with(&text, &d.dxf_options(), &materials, &sections)
                    .map(|(m, r, p)| (m, r, Some(p)))
            };
            match parsed {
                Ok((model, report, preview)) => {
                    if let Some(p) = preview {
                        d.dxf_preview = Some(p);
                        d.dxf_preview_path = d.path.clone();
                        app.persist_dxf_prefs(d);
                    }
                    let summary = report.summary();
                    let mut notes = report.warnings.clone();
                    notes.extend(report.summary_lines().into_iter().skip(1));
                    commit_import(app, d, model, &summary, &notes);
                }
                Err(e) => d.error = Some(e),
            }
        }
        IoTool::DxfUnderlay => {
            let text = match std::fs::read_to_string(&d.path) {
                Ok(t) => t,
                Err(e) => {
                    d.error = Some(trf!("read failed: {e}", "读取失败：{e}"));
                    return;
                }
            };
            let preview = preview_dxf(&text, &d.dxf_options());
            if preview.segments == 0 && preview.points == 0 {
                d.error = Some(
                    tr("No linework found in this DXF (text/dimensions/hatches are not drawn)")
                        .into(),
                );
                d.dxf_preview = Some(preview);
                d.dxf_preview_path = d.path.clone();
                return;
            }
            // Tracing needs a model to draw into; an empty one loses
            // nothing (created before the reference is stored, since
            // New resets the project views).
            if app.project.model.is_none() {
                app.do_new();
            }
            let reference =
                UnderlayRef::new(d.path.clone(), preview.unit_scale, d.dxf_arc_segments);
            app.snapview.named.underlays.push(reference);
            app.persist_dxf_prefs(d);
            app.sync_underlays();
            d.dxf_preview = Some(preview);
            d.dxf_preview_path = d.path.clone();
            d.error = None;
            d.message = Some(trf!(
                "Underlay added: {} ({} segments)",
                "已添加底图：{}（{} 条线段）",
                d.path,
                app.io.underlays.last().map_or(0, |u| u.segments.len())
            ));
            app.messages.push(AppMessage::info(trf!(
                "DXF underlay added: {} — modeling mode (M) snaps to it",
                "已添加 DXF 底图：{} — 建模模式（M）可捕捉底图",
                d.path
            )));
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

/// Sample plan drawing (mm, $INSUNITS 4) for the M4a demos: beam
/// rectangle, column block inserts, a circle, axis lines, text and a
/// dimension (both reported as skipped).
#[cfg(debug_assertions)]
const DEMO_PLAN_DXF: &str = "\
  0
SECTION
  2
HEADER
  9
$INSUNITS
 70
4
  0
ENDSEC
\
  0
SECTION
  2
BLOCKS
\
  0
BLOCK
  8
0
  2
COLUMN
 10
0.0
 20
0.0
 30
0.0
\
  0
LWPOLYLINE
  8
0
 90
4
 70
1
 10
-250.0
 20
-250.0
 10
250.0
 20
-250.0
 10
250.0
 20
250.0
 10
-250.0
 20
250.0
\
  0
ENDBLK
  8
0
  0
ENDSEC
\
  0
SECTION
  2
ENTITIES
\
  0
LWPOLYLINE
  8
BEAM
 90
4
 70
1
 10
0.0
 20
0.0
 10
8000.0
 20
0.0
 10
8000.0
 20
6000.0
 10
0.0
 20
6000.0
\
  0
LINE
  8
BEAM
 10
4000.0
 20
0.0
 30
0.0
 11
4000.0
 21
6000.0
 31
0.0
\
  0
INSERT
  8
COLUMN
  2
COLUMN
 10
0.0
 20
0.0
 30
0.0
\
  0
INSERT
  8
COLUMN
  2
COLUMN
 10
8000.0
 20
0.0
 30
0.0
\
  0
INSERT
  8
COLUMN
  2
COLUMN
 10
8000.0
 20
6000.0
 30
0.0
\
  0
INSERT
  8
COLUMN
  2
COLUMN
 10
0.0
 20
6000.0
 30
0.0
\
  0
CIRCLE
  8
BEAM
 10
4000.0
 20
3000.0
 30
0.0
 40
1000.0
\
  0
LINE
  8
AXIS
 10
-1000.0
 20
3000.0
 30
0.0
 11
9000.0
 21
3000.0
 31
0.0
\
  0
TEXT
  8
NOTE
 10
1000.0
 20
6500.0
  1
PLAN
\
  0
DIMENSION
  8
DIM
 10
0.0
 20
-800.0
\
  0
ENDSEC
  0
EOF
";

/// `NX_IO_DEMO=import|export|results|design|shell|dxfimport|underlay|
/// tableimport|ifcimport` (debug builds only) stages a screenshot on
/// the portal frame; the M4a scenarios stage the DXF import preview /
/// underlay tracing, the M4b ones the table-import preview with
/// error rows / the IFC import report.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    let Ok(scenario) = std::env::var("NX_IO_DEMO") else {
        return;
    };
    if scenario == "dxfimport" || scenario == "underlay" {
        let path = std::env::temp_dir().join("apus-demo-plan.dxf");
        let _ = std::fs::write(&path, DEMO_PLAN_DXF);
        if scenario == "dxfimport" {
            app.load_preset(crate::model::PresetModel::Portal);
            app.open_io_tool(IoTool::ImportDxf);
            if let Some(d) = app.io.draft.as_mut() {
                d.path = path.display().to_string();
                d.confirm = true;
            }
            if let Some(mut d) = app.io.draft.take() {
                compute_dxf_preview(app, &mut d);
                // Stage the mapping the way a user would set it.
                for m in &mut d.dxf_mappings {
                    match m.layer.as_str() {
                        "COLUMN" => m.kind = LayerKind::Column,
                        "AXIS" => m.kind = LayerKind::Ignore,
                        _ => {}
                    }
                }
                compute_dxf_preview(app, &mut d);
                app.io.draft = Some(d);
            }
        } else {
            app.do_new();
            app.snapview.named.underlays.push(UnderlayRef::new(
                path.display().to_string(),
                0.001,
                36,
            ));
            app.sync_underlays();
            app.open_io_tool(IoTool::DxfUnderlay);
            if let Some(mut d) = app.io.draft.take() {
                d.path = path.display().to_string();
                compute_dxf_preview(app, &mut d);
                app.io.draft = Some(d);
            }
            app.camera.frame([-2.0, -1.0, 0.0], [8.0, 6.0, 0.0]);
            // Tracing: beam chain started at the plan corner, cursor
            // snapped to the opposite underlay endpoint.
            app.start_draw(super::super::draw::DrawTool::Beam);
            app.draw_place(structural_model::snap::SnapResult {
                point: [0.0, 0.0, 0.0],
                kind: structural_model::snap::SnapKind::Underlay(UnderlaySnap::Endpoint),
            });
            app.draw.demo_hover = Some(structural_model::snap::SnapResult {
                point: [8.0, 0.0, 0.0],
                kind: structural_model::snap::SnapKind::Underlay(UnderlaySnap::Endpoint),
            });
        }
        app.io.pin_right = true;
        return;
    }
    if scenario == "tableimport" {
        app.load_preset(crate::model::PresetModel::Portal);
        app.open_io_tool(IoTool::ImportTable);
        if let Some(d) = app.io.draft.as_mut() {
            d.table_template = TableTemplate::Nodes;
            d.table_text =
                "id,x,y,z\n101,0,0,0\n102,6000,0,0\n103,6000,0,3600\n104,oops,0,3600\n101,9,9,9\n"
                    .into();
            d.table_unit_scale = 0.001;
            d.confirm = true;
        }
        if let Some(mut d) = app.io.draft.take() {
            compute_table_preview(app, &mut d);
            app.io.draft = Some(d);
        }
        app.io.pin_right = true;
        return;
    }
    if scenario == "ifcimport" {
        // Stage our own export of the portal frame (round-trip) plus
        // a door entity so the skipped list is visible.
        app.load_preset(crate::model::PresetModel::Portal);
        let path = std::env::temp_dir().join("apus-demo-portal.ifc");
        if let Some(model) = app.project.model.as_ref() {
            let (mut text, _) = export_ifc(model, "Portal");
            text = text.replace(
                "ENDSEC;\nEND-ISO-10303-21;",
                "#9999=IFCDOOR('demo',$,'Door D1',$,$,$,$,$,2.1,0.9);\nENDSEC;\nEND-ISO-10303-21;",
            );
            let _ = std::fs::write(&path, text);
        }
        app.open_io_tool(IoTool::ImportIfc);
        if let Some(d) = app.io.draft.as_mut() {
            d.path = path.display().to_string();
            d.confirm = true;
        }
        if let Some(mut d) = app.io.draft.take() {
            compute_ifc_preview(&mut d);
            app.io.draft = Some(d);
        }
        app.io.pin_right = true;
        return;
    }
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
    fn underlay_add_missing_and_not_in_undo() {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        );
        let path = std::env::temp_dir().join("apus-test-underlay.dxf");
        std::fs::write(
            &path,
            "  0\nSECTION\n  2\nENTITIES\n  0\nLINE\n  8\nW\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n4000.0\n 21\n0.0\n 31\n0.0\n  0\nENDSEC\n  0\nEOF\n",
        )
        .unwrap();
        app.open_io_tool(IoTool::DxfUnderlay);
        let mut d = app.io.draft.take().unwrap();
        d.path = path.display().to_string();
        run_action(&mut app, &mut d);
        assert!(d.error.is_none(), "{:?}", d.error);
        assert_eq!(app.snapview.named.underlays.len(), 1);
        assert_eq!(app.io.underlays.len(), 1);
        assert_eq!(app.io.underlays[0].status, UnderlayStatus::Ok);
        assert_eq!(app.io.underlays[0].segments.len(), 1);
        // mm assumed (no $INSUNITS): 4000 mm → 4 m.
        assert!((app.io.underlays[0].segments[0].1[0] - 4.0).abs() < 1e-12);
        // Not in the model, not in the undo stack.
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 0);
        assert!(!app.history.can_undo());
        // Missing file: invalid entry, no error, no segments.
        app.snapview.named.underlays.push(UnderlayRef::new(
            "/nonexistent/apus-missing-plan.dxf".into(),
            0.001,
            36,
        ));
        app.sync_underlays();
        assert_eq!(app.io.underlays.len(), 2);
        assert_eq!(app.io.underlays[1].status, UnderlayStatus::Missing);
        assert!(app.io.underlays[1].segments.is_empty());
        // Snap candidates come from the loaded underlay only.
        let cands = app.underlay_snap_candidates([0.0, 0.0], [800.0, 600.0], 1.0e9);
        assert!(!cands.is_empty());
        assert!(cands.iter().all(|c| c.world[0] <= 4.0 + 1e-9));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn table_import_applies_as_one_undo_and_abort_commits_nothing() {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        );
        // Portal has 4 nodes; the table adds 101..=103 onto it.
        app.load_preset(crate::model::PresetModel::Portal);
        app.open_io_tool(IoTool::ImportTable);
        let mut d = app.io.draft.take().unwrap();
        d.table_text = "id,x,y,z\n101,0,0,0\n102,6,0,0\n103,6,0,3.6\n".into();
        d.confirm = true;
        run_action(&mut app, &mut d);
        assert!(d.error.is_none(), "{:?}", d.error);
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 7);
        assert!(app.history.can_undo());
        // Abort policy with an error row: nothing changes.
        d.table_text = "id,x,y,z\n104,0,0,3.6\n105,bad,0,0\n".into();
        d.table_skip_errors = false;
        d.confirm = true;
        run_action(&mut app, &mut d);
        assert!(d.error.is_some());
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 7);
        // Skip policy imports the valid row.
        d.table_skip_errors = true;
        d.confirm = true;
        run_action(&mut app, &mut d);
        assert!(d.error.is_none(), "{:?}", d.error);
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 8);
    }

    #[test]
    fn ifc_import_replaces_as_one_undo() {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        );
        app.load_preset(crate::model::PresetModel::Portal);
        let path = std::env::temp_dir().join("apus-test-portal.ifc");
        let (text, _) = export_ifc(app.project.model.as_ref().unwrap(), "Portal");
        std::fs::write(&path, text).unwrap();
        app.open_io_tool(IoTool::ImportIfc);
        let mut d = app.io.draft.take().unwrap();
        d.path = path.display().to_string();
        d.confirm = true;
        run_action(&mut app, &mut d);
        assert!(d.error.is_none(), "{:?}", d.error);
        assert!(d.ifc_preview.is_some());
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 3);
        assert!(app.history.can_undo());
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn tool_labels_and_files() {
        for t in IoTool::ALL {
            assert!(!t.label().is_empty());
            assert!(t.default_file().ends_with(t.extension()));
        }
        assert!(IoTool::ImportMgt.is_import());
        assert!(IoTool::ImportTable.is_import());
        assert!(IoTool::ImportIfc.is_import());
        assert!(!IoTool::ImportTable.is_whole_model_import());
        assert!(IoTool::ImportIfc.is_whole_model_import());
        assert!(!IoTool::ExportMgt.is_import());
    }
}
