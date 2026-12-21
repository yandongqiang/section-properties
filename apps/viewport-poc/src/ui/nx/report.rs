//! Calculation report + drawing atlas (PP3a, 2026-12):
//!
//! * **Calculation Report** （计算书）: unified template — cover,
//!   contents, model summary, loads & combinations, analysis summary,
//!   design-check summary — auto-assembling the 11 existing design
//!   `report_markdown` modules.  Only configured modules (non-default
//!   design data, or current results) are recomputed at generation
//!   time so the report always matches the current model; every other
//!   module is listed as skipped with its reason, and each recompute
//!   time is reported in the summary table.  Output is Markdown +
//!   self-contained HTML (browser print to PDF, paper/margin
//!   GUI-editable; no .docx, no new dependency).  Viewport figures
//!   are captured by the async capture job first and the report is
//!   written in its completion callback (optional switch; a failed
//!   figure never blocks the text report); an existing PNG folder
//!   can be embedded instead as the fallback entry.
//! * **Drawing Atlas** （批量出图图集）: load case / combination
//!   (incl. envelope) × view matrix through the capture job — each
//!   step selects its result + display mode, settles, screenshots;
//!   the user's original selection is restored afterwards and a step
//!   whose result vanished is skipped and reported.  Frame / title
//!   block live only in the HTML album (CSS), the PNGs stay clean.
//!   Matrix cap GUI-editable (default 48); truncation is reported
//!   with the dropped list, never silent.
//!
//! Settings persist per project (`views.report`, not written at
//! defaults).  Ribbon + command palette only (classic menu frozen).

use std::path::PathBuf;
use std::time::Instant;

use structural_analysis::FrameAnalysisResult3D;
use viewport_poc::app_state::{ActiveResult, AppMessage};
use viewport_poc::camera::StandardView;
use viewport_poc::display::ResultViewMode;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::report::{
    AnalysisLine, AtlasAlbum, DesignLine, LoadLine, ModelSummary, PaperSize, ReportImage,
    ReportInput, ReportSettings,
};
use viewport_poc::trf;

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use crate::ui::theme;

/// Commands of this round (ribbon + palette only).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ReportTool {
    Report,
    Atlas,
}

impl ReportTool {
    #[allow(dead_code)]
    pub const ALL: [ReportTool; 2] = [ReportTool::Report, ReportTool::Atlas];

    pub const fn label(self) -> &'static str {
        match self {
            ReportTool::Report => "Calculation Report",
            ReportTool::Atlas => "Drawing Atlas",
        }
    }

    pub const fn slug(self) -> &'static str {
        match self {
            ReportTool::Report => "report.calculation",
            ReportTool::Atlas => "report.atlas",
        }
    }
}

/// State of this round.
#[derive(Default)]
pub struct ReportUi {
    pub report_dialog: bool,
    pub atlas_dialog: bool,
    /// Existing PNG folder to embed instead of auto-capture.
    pub image_folder: String,
    /// Atlas display mode: 0 = keep current, else ResultViewMode idx+1.
    pub atlas_mode: usize,
    pub last_output: Option<String>,
    pub error: Option<String>,
}

const VIEW_NAMES: [&str; 4] = ["front", "top", "side", "iso"];
const VIEW_LABELS: [&str; 4] = ["Front", "Top", "Side", "Iso"];
const VIEW_KINDS: [StandardView; 4] = [
    StandardView::Front,
    StandardView::Top,
    StandardView::Right,
    StandardView::Iso,
];
const MODES: [ResultViewMode; 5] = [
    ResultViewMode::Model,
    ResultViewMode::Deformed,
    ResultViewMode::Displacement,
    ResultViewMode::Reaction,
    ResultViewMode::MemberEndForces,
];

impl ViewportApp {
    pub(crate) fn report_settings(&self) -> ReportSettings {
        self.snapview.named.report.clone().sanitized()
    }

    fn set_report_settings(&mut self, s: ReportSettings) {
        self.snapview.named.report = s.sanitized();
    }

    pub(crate) fn open_report_tool(&mut self, tool: ReportTool) {
        match tool {
            ReportTool::Report => self.report_ui.report_dialog = true,
            ReportTool::Atlas => self.report_ui.atlas_dialog = true,
        }
    }
}

// ── Report gathering ─────────────────────────────────────────────────

fn analysis_line(name: String, r: &FrameAnalysisResult3D, node_ids: &[u32]) -> AnalysisLine {
    let (mut max_disp, mut max_node) = (0.0f64, 0u32);
    for i in 0..r.n_nodes {
        let d = r.displacements.get(i * 6..i * 6 + 3).unwrap_or(&[]);
        let mag = d.iter().map(|v| v * v).sum::<f64>().sqrt();
        if mag > max_disp {
            max_disp = mag;
            max_node = node_ids.get(i).copied().unwrap_or(0);
        }
    }
    let max_reaction = r
        .reactions
        .chunks(6)
        .flat_map(|c| c.iter().take(3))
        .map(|v| v.abs())
        .fold(0.0f64, f64::max);
    AnalysisLine {
        name,
        max_disp_mm: max_disp * 1000.0,
        max_disp_node: max_node,
        max_reaction_kn: max_reaction / 1000.0,
    }
}

type ModuleRun = Box<dyn FnOnce(&mut ViewportApp) -> Result<DesignLine, String>>;

/// One design module slot: name, configured?, recompute closure.
struct ModuleSlot {
    name: &'static str,
    configured: bool,
    run: ModuleRun,
}

fn design_slots(app: &ViewportApp) -> Vec<ModuleSlot> {
    let Some(model) = app.project.model.as_ref() else {
        return Vec::new();
    };
    let loads = model.loads();
    let detail = app.report_settings().design_detail;
    macro_rules! slot {
        ($name:literal, $configured:expr, $perform:ident, $module:ident, $data:ident,
         $checked:expr, $skipped:expr) => {
            ModuleSlot {
                name: $name,
                configured: $configured,
                run: Box::new(move |app: &mut ViewportApp| {
                    let t0 = Instant::now();
                    app.$perform()?;
                    let r = super::$module::current_results(app)
                        .ok_or_else(|| "no results after recompute".to_string())?
                        .clone();
                    let data = app
                        .project
                        .model
                        .as_ref()
                        .map(|m| m.loads().$data.clone())
                        .ok_or_else(|| "no model".to_string())?;
                    #[allow(clippy::redundant_closure_call)]
                    Ok(DesignLine {
                        name: $name.into(),
                        checked: $checked(&r),
                        ng: r.n_ng(),
                        skipped: $skipped(&r),
                        elapsed_ms: t0.elapsed().as_millis() as u64,
                        detail_md: detail.then(|| r.report_markdown(&data)),
                    })
                }),
            }
        };
    }
    vec![
        slot!(
            "Steel design (GB 50017)",
            !loads.steel.is_default() || app.steel.results.is_some(),
            perform_steel_design,
            steel,
            steel,
            |r: &viewport_poc::steel_design::SteelResults| r.members.len(),
            |r: &viewport_poc::steel_design::SteelResults| r.n_skipped
        ),
        slot!(
            "RC design (GB 50010)",
            !loads.concrete.is_default() || app.concrete.results.is_some(),
            perform_concrete_design,
            concrete,
            concrete,
            |r: &viewport_poc::concrete_design::ConcreteResults| r.members.len(),
            |r: &viewport_poc::concrete_design::ConcreteResults| r.n_skipped
        ),
        slot!(
            "Steel design (AISC 360 / EC3)",
            !loads.steel_intl.is_default() || app.steel_intl.results.is_some(),
            perform_steel_intl_design,
            steel_intl,
            steel_intl,
            |r: &viewport_poc::steel_intl_design::IntlResults| r.members.len(),
            |r: &viewport_poc::steel_intl_design::IntlResults| r.n_skipped
        ),
        slot!(
            "Timber design (GB 50005 / EC5)",
            !loads.timber.is_default() || app.timber.results.is_some(),
            perform_timber_design,
            timber,
            timber,
            |r: &viewport_poc::timber_design::TimberResults| r.members.len(),
            |r: &viewport_poc::timber_design::TimberResults| r.n_skipped
        ),
        slot!(
            "Steel connections (GB 50017 / AISC)",
            !loads.connections.is_default() || app.connections.results.is_some(),
            perform_connection_design,
            connections,
            connections,
            |r: &viewport_poc::connection_design::ConnResults| r.connections.len(),
            |r: &viewport_poc::connection_design::ConnResults| r.n_skipped
        ),
        slot!(
            "Seismic design (GB 50011)",
            !loads.seismic.is_default() || app.seismic.results.is_some(),
            perform_seismic_design,
            seismic,
            seismic,
            |r: &viewport_poc::seismic_design::SeismicResults| r.members.len(),
            |r: &viewport_poc::seismic_design::SeismicResults| r.n_skipped
        ),
        ModuleSlot {
            name: "Isolation / damping design",
            configured: !loads.isolation.is_default(),
            run: Box::new(move |app: &mut ViewportApp| {
                let t0 = Instant::now();
                let data = app
                    .project
                    .model
                    .as_ref()
                    .map(|m| m.loads().isolation.clone())
                    .ok_or_else(|| "no model".to_string())?;
                let out = viewport_poc::isolation::run(&data)?;
                Ok(DesignLine {
                    name: "Isolation / damping design".into(),
                    checked: out.all_rows().count(),
                    ng: out.n_ng(),
                    skipped: 0,
                    elapsed_ms: t0.elapsed().as_millis() as u64,
                    detail_md: detail.then(|| out.report_markdown(&data)),
                })
            }),
        },
        slot!(
            "Composite bridge design",
            !loads.composite.is_default() || app.composite.results.is_some(),
            perform_composite_design,
            composite,
            composite,
            |r: &viewport_poc::composite_design::CompositeResults| r.members.len(),
            |r: &viewport_poc::composite_design::CompositeResults| r.n_skipped
        ),
        slot!(
            "Building design (SRC / plate-wall)",
            !loads.building.is_default() || app.building.results.is_some(),
            perform_building_design,
            building,
            building,
            |r: &viewport_poc::building_design::BuildingResults| {
                r.src_members.len() + r.plates.len() + r.punching.len()
            },
            |r: &viewport_poc::building_design::BuildingResults| r.n_skipped
        ),
        slot!(
            "Bridge design (JTG)",
            !loads.bridge_design.is_default() || app.bridge_design.results.is_some(),
            perform_bridge_design,
            bridgedesign,
            bridge_design,
            |r: &viewport_poc::bridge_design::BridgeResults| r.members.len(),
            |r: &viewport_poc::bridge_design::BridgeResults| r.n_skipped
        ),
        slot!(
            "PSC design (JTG 3362)",
            !loads.psc.is_default() || app.p9.results.is_some(),
            perform_psc_design,
            p9,
            psc,
            |r: &viewport_poc::psc_design::PscResults| r.rows.len(),
            |_r: &viewport_poc::psc_design::PscResults| 0
        ),
    ]
}

/// Gather the full report input, recomputing configured design
/// modules.  Images are filled later (capture job / PNG folder).
fn gather_report_input(app: &mut ViewportApp) -> Result<ReportInput, String> {
    let settings = app.report_settings();
    let (model_summary, loads_lines, node_ids) = {
        let model = app.project.model.as_ref().ok_or("no model")?;
        let summary = ModelSummary {
            nodes: model.nodes().len(),
            members: model.members().len(),
            plates: model.plates().plates.len(),
            solids: model.solids().solids.len(),
            sections: model.sections().len(),
            materials: model.materials().len(),
            load_cases: model.load_cases().len(),
            combinations: model.combinations().len(),
        };
        let mut lines = Vec::new();
        for c in model.load_cases() {
            lines.push(LoadLine {
                name: c.name.clone(),
                kind: tr("Load case").into(),
                detail: if c.self_weight {
                    tr("incl. self weight").into()
                } else {
                    String::new()
                },
            });
        }
        for combo in model.combinations() {
            let terms: Vec<String> = combo
                .terms
                .iter()
                .map(|t| {
                    let name = model
                        .load_case(t.case)
                        .map(|c| c.name.clone())
                        .unwrap_or_else(|| format!("#{}", t.case.0));
                    format!("{}×{}", t.factor, name)
                })
                .collect();
            lines.push(LoadLine {
                name: combo.name.clone(),
                kind: tr("Combination").into(),
                detail: terms.join(" + "),
            });
        }
        let node_ids: Vec<u32> = model.nodes().iter().map(|n| n.id.0).collect();
        (summary, lines, node_ids)
    };
    let mut analysis = Vec::new();
    if let Some(an) = app.project.analysis.as_ref() {
        for c in &an.cases {
            analysis.push(analysis_line(
                format!("{} {}", tr("Case"), c.name),
                &c.result,
                &node_ids,
            ));
        }
        for c in &an.combinations {
            analysis.push(analysis_line(
                format!("{} {}", tr("Combo"), c.name),
                &c.result,
                &node_ids,
            ));
        }
    }
    let mut design = Vec::new();
    let mut skipped_modules = Vec::new();
    for slot in design_slots(app) {
        if !slot.configured {
            skipped_modules.push((
                slot.name.to_string(),
                tr("not configured (no design data / results)").into(),
            ));
            continue;
        }
        match (slot.run)(app) {
            Ok(line) => design.push(line),
            Err(e) => skipped_modules.push((
                slot.name.to_string(),
                format!("{}: {}", tr("recompute failed"), trs(&e)),
            )),
        }
    }
    Ok(ReportInput {
        settings,
        project_name: app.project.name.clone(),
        date: super::capture::today(),
        model: model_summary,
        loads: loads_lines,
        analysis,
        design,
        skipped_modules,
        images: Vec::new(),
    })
}

/// Write `<stem>.md` + `<stem>.html` (+ `<stem>_images/*.png`).
/// Called directly (no figures / folder figures) or from the capture
/// job completion callback (auto-captured figures).
pub(crate) fn write_report_files(app: &mut ViewportApp, pending: &super::capture::PendingReport) {
    let stem = &pending.stem_path;
    let stem_name = stem
        .file_name()
        .map(|n| n.to_string_lossy().to_string())
        .unwrap_or_else(|| "report".into());
    let image_dir = format!("{stem_name}_images");
    let result = (|| -> Result<(), String> {
        if let Some(parent) = stem.parent() {
            std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
        if !pending.input.images.is_empty() {
            let dir = stem.with_file_name(&image_dir);
            std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
            for img in &pending.input.images {
                std::fs::write(dir.join(&img.file_name), &img.png).map_err(|e| e.to_string())?;
            }
        }
        std::fs::write(
            stem.with_extension("md"),
            viewport_poc::report::report_markdown(&pending.input, &image_dir),
        )
        .map_err(|e| e.to_string())?;
        std::fs::write(
            stem.with_extension("html"),
            viewport_poc::report::report_html(&pending.input),
        )
        .map_err(|e| e.to_string())?;
        Ok(())
    })();
    match result {
        Ok(()) => {
            let msg = trf!(
                "Calculation report saved to {}.md / {}.html ({} design modules, {} NG, {} figures)",
                "计算书已保存到 {}.md / {}.html（{} 个验算模块，{} 个 NG，{} 张图）",
                stem.display(),
                stem.display(),
                pending.input.design.len(),
                pending.input.total_ng(),
                pending.input.images.len()
            );
            app.report_ui.last_output = Some(msg.clone());
            app.report_ui.error = None;
            app.messages.push(AppMessage::info(msg));
        }
        Err(e) => {
            app.report_ui.error = Some(trf!("Report failed: {e}", "计算书生成失败：{e}"));
        }
    }
}

/// Load PNGs from a folder as report figures (fallback entry).
fn folder_images(dir: &str) -> Result<Vec<ReportImage>, String> {
    let mut paths: Vec<PathBuf> = std::fs::read_dir(dir)
        .map_err(|e| e.to_string())?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.extension()
                .map(|x| x.eq_ignore_ascii_case("png"))
                .unwrap_or(false)
        })
        .collect();
    paths.sort();
    let mut images = Vec::new();
    for (i, p) in paths.iter().enumerate() {
        let name = p
            .file_name()
            .map(|n| n.to_string_lossy().to_string())
            .unwrap_or_default();
        images.push(ReportImage {
            caption: name.clone(),
            file_name: format!("fig{}-{}", i + 1, name),
            png: std::fs::read(p).map_err(|e| e.to_string())?,
        });
    }
    Ok(images)
}

fn generate_report(app: &mut ViewportApp) {
    let settings = app.report_settings();
    let mut input = match gather_report_input(app) {
        Ok(i) => i,
        Err(e) => {
            app.report_ui.error = Some(trs(&e).to_string());
            return;
        }
    };
    let dir = app.export_dir();
    let stem_default = format!(
        "{}-report",
        viewport_poc::capture::sanitize_filename(&app.project.name)
    );
    let picked = rfd::FileDialog::new()
        .set_title(tr("Save calculation report (Markdown + HTML)"))
        .set_directory(&dir)
        .set_file_name(format!("{stem_default}.md"))
        .add_filter("Markdown", &["md"])
        .save_file();
    let Some(path) = picked else { return };
    if let Some(parent) = path.parent() {
        app.remember_folder(parent);
    }
    let stem_path = path.with_extension("");
    let pending = super::capture::PendingReport {
        input: {
            // Folder figures (fallback) load now; auto-capture fills later.
            if !settings.auto_capture_images && !app.report_ui.image_folder.trim().is_empty() {
                match folder_images(app.report_ui.image_folder.trim()) {
                    Ok(images) => input.images = images,
                    Err(e) => app.messages.push(AppMessage::warning(trf!(
                        "Figure folder failed ({e}); text report continues",
                        "插图文件夹读取失败（{e}）；文本报告继续生成"
                    ))),
                }
            }
            input
        },
        stem_path,
    };
    let views: Vec<(String, StandardView)> = VIEW_NAMES
        .iter()
        .zip(VIEW_KINDS)
        .zip(settings.image_views)
        .filter(|(_, on)| *on)
        .map(|((name, view), _)| (name.to_string(), view))
        .collect();
    if settings.auto_capture_images && settings.sections.images && !views.is_empty() {
        app.start_report_job(pending, views);
    } else {
        write_report_files(app, &pending);
    }
}

// ── Atlas ────────────────────────────────────────────────────────────

/// Solved results available for the atlas matrix.
fn atlas_results(
    app: &ViewportApp,
    settings: &ReportSettings,
) -> Vec<(String, Option<(ActiveResult, u32)>)> {
    let mut out = Vec::new();
    if let Some(an) = app.project.analysis.as_ref() {
        if settings.atlas.include_cases {
            for c in &an.cases {
                out.push((c.name.clone(), Some((ActiveResult::Case, c.case.0))));
            }
        }
        if settings.atlas.include_combos {
            for c in &an.combinations {
                out.push((
                    c.name.clone(),
                    Some((ActiveResult::Combination, c.combination.0)),
                ));
            }
        }
    }
    if out.is_empty() {
        out.push((tr("Model").into(), None));
    }
    out
}

fn export_atlas(app: &mut ViewportApp) {
    let settings = app.report_settings();
    let results = atlas_results(app, &settings);
    let views: Vec<usize> = (0..4).filter(|i| settings.atlas.views[*i]).collect();
    if views.is_empty() {
        app.report_ui.error = Some(tr("Select at least one view").into());
        return;
    }
    let total = results.len() * views.len();
    let cap = settings.atlas.max_drawings as usize;
    let dir = app.export_dir();
    let picked = rfd::FileDialog::new()
        .set_title(tr("Drawing atlas folder"))
        .set_directory(&dir)
        .pick_folder();
    let Some(folder) = picked else { return };
    app.remember_folder(&folder);
    let stem = viewport_poc::capture::sanitize_filename(&app.project.name);
    let case_names: Vec<String> = results.iter().map(|(n, _)| n.clone()).collect();
    let view_names: Vec<&str> = views.iter().map(|i| VIEW_NAMES[*i]).collect();
    let entries = viewport_poc::report::atlas_plan(
        &stem,
        &view_names,
        &case_names,
        settings.atlas.max_drawings,
    );
    if total > cap {
        // Truncation is reported with the dropped tail, never silent.
        let dropped: Vec<String> = results
            .iter()
            .flat_map(|(case, _)| {
                view_names
                    .iter()
                    .map(move |v| format!("{case} — {v}"))
                    .collect::<Vec<_>>()
            })
            .skip(cap)
            .collect();
        app.messages.push(AppMessage::warning(trf!(
            "Atlas truncated to {} of {} drawings (cap); dropped: {}",
            "图集已按上限截断为 {} / {} 张；未出：{}",
            cap,
            total,
            dropped.join(", ")
        )));
    }
    let mode = if app.report_ui.atlas_mode == 0 {
        None
    } else {
        MODES.get(app.report_ui.atlas_mode - 1).copied()
    };
    let mut steps = Vec::new();
    'outer: for (case, result) in &results {
        for &vi in &views {
            if steps.len() >= entries.len() {
                break 'outer;
            }
            steps.push((
                format!("{case} — {}", VIEW_NAMES[vi]),
                VIEW_KINDS[vi],
                *result,
                mode,
            ));
        }
    }
    let album = AtlasAlbum {
        project: if settings.atlas.project.trim().is_empty() {
            app.project.name.clone()
        } else {
            settings.atlas.project.clone()
        },
        scale: settings.atlas.scale_text.clone(),
        drawn_by: settings.atlas.drawn_by.clone(),
        checked_by: settings.atlas.checked_by.clone(),
        frame: settings.atlas.frame,
        title_block: settings.atlas.title_block,
        paper: settings.paper,
        margin_mm: settings.margin_mm,
    };
    let title = format!("{} {}", app.project.name, tr("Drawing Atlas"));
    app.start_atlas_job(steps, entries, album, title, folder);
}

// ── Dialogs ──────────────────────────────────────────────────────────

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    if app.capture.capturing() {
        return;
    }
    report_dialog(app, ctx);
    atlas_dialog(app, ctx);
}

fn text_row(ui: &mut egui::Ui, label: &str, value: &mut String, hint: &str) {
    ui.label(label);
    ui.add(
        egui::TextEdit::singleline(value)
            .desired_width(240.0)
            .hint_text(hint),
    );
    ui.end_row();
}

fn report_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.report_ui.report_dialog {
        return;
    }
    let mut open = true;
    let id = egui::Id::unique("nx_report_dialog");
    let mut action: Option<&'static str> = None;
    let mut s = app.report_settings();
    let before = s.clone();
    egui::Window::new(trs(ReportTool::Report.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 130.0))
        .dockable(ctx, id, trs(ReportTool::Report.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_NARROW);
            egui::Grid::new("nx_report_grid")
                .num_columns(2)
                .spacing([10.0, 5.0])
                .show(ui, |ui| {
                    text_row(ui, tr("Title"), &mut s.title, tr("empty = project + Calculation Report"));
                    text_row(ui, tr("Project"), &mut s.project, tr("empty = project name"));
                    text_row(ui, tr("Author"), &mut s.author, "");
                    ui.label(tr("Report sections"));
                    ui.horizontal_wrapped(|ui| {
                        ui.checkbox(&mut s.sections.cover, tr("Cover page"));
                        ui.checkbox(&mut s.sections.toc, tr("Contents"));
                        ui.checkbox(&mut s.sections.model, tr("Model summary"));
                        ui.checkbox(&mut s.sections.loads, tr("Loads"));
                        ui.checkbox(&mut s.sections.analysis, tr("Analysis summary"));
                        ui.checkbox(&mut s.sections.design, tr("Design summary"));
                        ui.checkbox(&mut s.sections.images, tr("Figures"));
                    });
                    ui.end_row();
                    ui.label(tr("Design detail"));
                    ui.checkbox(
                        &mut s.design_detail,
                        tr("Embed each module's full report"),
                    );
                    ui.end_row();
                    ui.label(tr("Figures"));
                    ui.vertical(|ui| {
                        ui.checkbox(
                            &mut s.auto_capture_images,
                            tr("Auto-capture viewport views"),
                        );
                        ui.horizontal_wrapped(|ui| {
                            for (i, name) in VIEW_LABELS.iter().enumerate() {
                                ui.checkbox(&mut s.image_views[i], trs(name));
                            }
                        });
                    });
                    ui.end_row();
                    ui.label(tr("Paper"));
                    ui.horizontal_wrapped(|ui| {
                        for paper in PaperSize::ALL {
                            ui.radio_value(&mut s.paper, paper, paper.label());
                        }
                        ui.label(tr("Margin (mm)"));
                        ui.add(
                            egui::DragValue::new(&mut s.margin_mm)
                                .range(5.0..=50.0)
                                .speed(0.5),
                        );
                    });
                    ui.end_row();
                });
            if !s.auto_capture_images {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Figure folder (PNG)"));
                    let mut folder = app.report_ui.image_folder.clone();
                    if ui
                        .add(egui::TextEdit::singleline(&mut folder).desired_width(240.0))
                        .changed()
                    {
                        app.report_ui.image_folder = folder;
                    }
                    if ui.button(tr("Browse…")).clicked()
                        && let Some(dir) = rfd::FileDialog::new()
                            .set_title(tr("Figure folder (PNG)"))
                            .set_directory(app.export_dir())
                            .pick_folder()
                    {
                        app.report_ui.image_folder = dir.to_string_lossy().to_string();
                    }
                });
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Generate report…")).clicked() {
                    action = Some("generate");
                }
                if ui.button(tr("Reset")).clicked() {
                    action = Some("reset");
                }
            });
            if let Some(out) = &app.report_ui.last_output {
                ui.label(theme::small(out));
            }
            if let Some(err) = &app.report_ui.error {
                ui.colored_label(ui.visuals().error_fg_color, err);
            }
            ui.label(theme::small(tr(
                "Markdown + HTML (print the HTML to PDF from the browser; no .docx). Only configured design modules are recomputed and assembled; the rest are listed as skipped with reasons. Auto-captured figures run through the capture job first — a failed figure never blocks the text report. HTML embeds figures as base64; Markdown references the <stem>_images folder written next to it. Settings are saved in the project file.",
            )));
        });
    if s != before {
        app.set_report_settings(s);
    }
    app.report_ui.report_dialog = open;
    match action {
        Some("generate") => generate_report(app),
        Some("reset") => app.set_report_settings(ReportSettings::default()),
        _ => {}
    }
}

fn atlas_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.report_ui.atlas_dialog {
        return;
    }
    let mut open = true;
    let id = egui::Id::unique("nx_atlas_dialog");
    let mut action: Option<&'static str> = None;
    let mut s = app.report_settings();
    let before = s.clone();
    let results = atlas_results(app, &s);
    let n_views = s.atlas.views.iter().filter(|v| **v).count();
    let total = results.len() * n_views;
    let mut atlas_mode = app.report_ui.atlas_mode;
    egui::Window::new(trs(ReportTool::Atlas.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 130.0))
        .dockable(ctx, id, trs(ReportTool::Atlas.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_NARROW);
            egui::Grid::new("nx_atlas_grid")
                .num_columns(2)
                .spacing([10.0, 5.0])
                .show(ui, |ui| {
                    ui.label(tr("Views"));
                    ui.horizontal_wrapped(|ui| {
                        for (i, name) in VIEW_LABELS.iter().enumerate() {
                            ui.checkbox(&mut s.atlas.views[i], trs(name));
                        }
                    });
                    ui.end_row();
                    ui.label(tr("Results"));
                    ui.horizontal_wrapped(|ui| {
                        ui.checkbox(&mut s.atlas.include_cases, tr("Load cases"));
                        ui.checkbox(&mut s.atlas.include_combos, tr("Combinations"));
                    });
                    ui.end_row();
                    ui.label(tr("Display mode"));
                    egui::ComboBox::from_id_salt("nx_atlas_mode")
                        .selected_text(if atlas_mode == 0 {
                            tr("Keep current").to_string()
                        } else {
                            trs(MODES[atlas_mode - 1].label()).to_string()
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut atlas_mode, 0, tr("Keep current"));
                            for (i, mode) in MODES.iter().enumerate() {
                                ui.selectable_value(&mut atlas_mode, i + 1, trs(mode.label()));
                            }
                        });
                    ui.end_row();
                    text_row(ui, tr("Project"), &mut s.atlas.project, tr("empty = project name"));
                    text_row(ui, tr("Scale"), &mut s.atlas.scale_text, "NTS");
                    text_row(ui, tr("Drawn by"), &mut s.atlas.drawn_by, "");
                    text_row(ui, tr("Checked by"), &mut s.atlas.checked_by, "");
                    ui.label(tr("Album"));
                    ui.horizontal_wrapped(|ui| {
                        ui.checkbox(&mut s.atlas.frame, tr("Drawing frame"));
                        ui.checkbox(&mut s.atlas.title_block, tr("Title block"));
                    });
                    ui.end_row();
                    ui.label(tr("Max drawings"));
                    ui.add(egui::DragValue::new(&mut s.atlas.max_drawings).range(1..=512));
                    ui.end_row();
                });
            ui.label(trf!(
                "{} results × {} views = {} drawings{}",
                "{} 个结果 × {} 个视图 = {} 张图{}",
                results.len(),
                n_views,
                total,
                if total > s.atlas.max_drawings as usize {
                    trf!(
                        " (truncated to {})",
                        "（截断为 {} 张）",
                        s.atlas.max_drawings
                    )
                } else {
                    String::new()
                }
            ));
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Export atlas…")).clicked() {
                    action = Some("export");
                }
                if ui.button(tr("Reset")).clicked() {
                    action = Some("reset");
                }
            });
            if let Some(err) = &app.report_ui.error {
                ui.colored_label(ui.visuals().error_fg_color, err);
            }
            ui.label(theme::small(tr(
                "One PNG per result × view plus an HTML/Markdown album index. Frame and title block are in the HTML album only — PNGs stay clean. Each step selects its result, settles and screenshots; your original selection is restored afterwards and a vanished result is skipped and reported. Settings are saved in the project file.",
            )));
        });
    app.report_ui.atlas_mode = atlas_mode;
    if s != before {
        app.set_report_settings(s);
    }
    app.report_ui.atlas_dialog = open;
    match action {
        Some("export") => export_atlas(app),
        Some("reset") => app.set_report_settings(ReportSettings::default()),
        _ => {}
    }
}

/// Debug screenshot hook: `NX_REPORT_DEMO=report|atlas` (debug only).
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    let Ok(scenario) = std::env::var("NX_REPORT_DEMO") else {
        return;
    };
    app.project.load_model(
        "PP3a report demo".into(),
        viewport_poc::model::PresetModel::BuildingDesign.build_edit(),
    );
    app.history.clear();
    app.rebuild_scene();
    app.run_solve();
    let _ = app.perform_concrete_design();
    let _ = app.perform_steel_design();
    app.display.mode = ResultViewMode::Deformed;
    app.display.show_node_labels = false;
    app.start_open = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.bottom_dock_collapsed = true;
    if let Some(t) = super::registry::tab_named("Results") {
        app.nx_tab = t;
    }
    let mut s = app.report_settings();
    s.author = "yan".into();
    s.atlas.drawn_by = "yan".into();
    app.set_report_settings(s);
    app.fit_view_tight(1.98);
    match scenario.as_str() {
        "report" => app.report_ui.report_dialog = true,
        "atlas" => app.report_ui.atlas_dialog = true,
        // End-to-end smoke: generate into a folder without file dialogs.
        s if s.starts_with("gen:") => {
            let dir = PathBuf::from(&s[4..]);
            let _ = std::fs::create_dir_all(&dir);
            if let Ok(input) = gather_report_input(app) {
                let pending = super::capture::PendingReport {
                    input,
                    stem_path: dir.join("demo-report"),
                };
                app.start_report_job(
                    pending,
                    vec![
                        ("iso".into(), StandardView::Iso),
                        ("front".into(), StandardView::Front),
                    ],
                );
            }
        }
        s if s.starts_with("atlas:") => {
            let dir = PathBuf::from(&s[6..]);
            let _ = std::fs::create_dir_all(&dir);
            let settings = app.report_settings();
            let results = atlas_results(app, &settings);
            let case_names: Vec<String> = results.iter().map(|(n, _)| n.clone()).collect();
            let entries = viewport_poc::report::atlas_plan(
                "demo",
                &["iso", "front"],
                &case_names,
                settings.atlas.max_drawings,
            );
            let mut steps = Vec::new();
            'outer: for (case, result) in &results {
                for (name, view) in [("iso", StandardView::Iso), ("front", StandardView::Front)] {
                    if steps.len() >= entries.len() {
                        break 'outer;
                    }
                    steps.push((
                        format!("{case} — {name}"),
                        view,
                        *result,
                        Some(ResultViewMode::Deformed),
                    ));
                }
            }
            app.start_atlas_job(
                steps,
                entries,
                AtlasAlbum {
                    project: app.project.name.clone(),
                    drawn_by: "yan".into(),
                    ..Default::default()
                },
                "PP3a atlas demo".into(),
                dir,
            );
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::i18n;

    #[test]
    fn zh_coverage() {
        let strings = [
            ReportTool::Report.label(),
            ReportTool::Atlas.label(),
            "Load case",
            "Combination",
            "incl. self weight",
            "Case",
            "Combo",
            "not configured (no design data / results)",
            "recompute failed",
            "Save calculation report (Markdown + HTML)",
            "empty = project + Calculation Report",
            "empty = project name",
            "Title",
            "Project",
            "Author",
            "Report sections",
            "Cover page",
            "Contents",
            "Model summary",
            "Loads",
            "Analysis summary",
            "Design summary",
            "Figures",
            "Design detail",
            "Embed each module's full report",
            "Auto-capture viewport views",
            "Front",
            "Top",
            "Side",
            "Iso",
            "Paper",
            "Margin (mm)",
            "Figure folder (PNG)",
            "Browse…",
            "Generate report…",
            "Reset",
            "Views",
            "Results",
            "Load cases",
            "Combinations",
            "Display mode",
            "Keep current",
            "Scale",
            "Drawn by",
            "Checked by",
            "Album",
            "Frame",
            "Title block",
            "Max drawings",
            "Export atlas…",
            "Drawing atlas folder",
            "Select at least one view",
            "Model",
            "Markdown + HTML (print the HTML to PDF from the browser; no .docx). Only configured design modules are recomputed and assembled; the rest are listed as skipped with reasons. Auto-captured figures run through the capture job first — a failed figure never blocks the text report. HTML embeds figures as base64; Markdown references the <stem>_images folder written next to it. Settings are saved in the project file.",
            "One PNG per result × view plus an HTML/Markdown album index. Frame and title block are in the HTML album only — PNGs stay clean. Each step selects its result, settles and screenshots; your original selection is restored afterwards and a vanished result is skipped and reported. Settings are saved in the project file.",
        ];
        let missing: Vec<&&str> = strings.iter().filter(|s| i18n::zh(s).is_none()).collect();
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }
}
