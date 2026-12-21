//! Debug-only dialog sweep (polish round, item 8).
//!
//! `NX_SWEEP=<dir>` walks every wired ribbon command that opens a tool
//! dialog (each tab / mode, de-duplicated), opens it on its own, waits a few
//! frames for the layout to settle, saves a window screenshot
//! `<dir>/NNN-<tab>-<label>.bmp` and logs one line per dialog:
//!
//! ```text
//! SWEEP 012 Properties/Section  overflow=0.0
//! SWEEP-OVERFLOW 031 Load/Moving Load Code  overflow=14.5
//! ```
//!
//! `overflow` is how far (px) a scrolled dialog body reached past its clip
//! rect on the last settled frames (measured in
//! `DockableWindow::show_scrolled_with`) — content cut at the right edge.
//! Overlaps are judged on the screenshots.  The app closes when done.
//! `NX_SWEEP_FILTER=<substring>` restricts the walk to items whose
//! `<tab>/<label>` contains the substring (touched-dialog sweep).

use std::cell::RefCell;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU32, Ordering};

use super::commands::Command;
use crate::ViewportApp;

fn out_dir() -> Option<&'static str> {
    static DIR: OnceLock<Option<String>> = OnceLock::new();
    DIR.get_or_init(|| std::env::var("NX_SWEEP").ok().filter(|s| !s.is_empty()))
        .as_deref()
}

/// Whether a sweep is running (overflow probes are no-ops otherwise).
pub fn active() -> bool {
    out_dir().is_some()
}

/// Largest overflow (px, f32 bits) seen since the last reset.
static OVERFLOW: AtomicU32 = AtomicU32::new(0);

/// Record a dialog body overflowing its clip rect by `px`.
pub fn note_overflow(px: f32) {
    if px > OVERFLOW_TOL {
        let cur = f32::from_bits(OVERFLOW.load(Ordering::Relaxed));
        if px > cur {
            OVERFLOW.store(px.to_bits(), Ordering::Relaxed);
        }
    }
}

const OVERFLOW_TOL: f32 = 0.5;

/// Commands that open a tool dialog (no file dialogs, no destructive or
/// global toggles).
fn opens_dialog(cmd: Command) -> bool {
    matches!(
        cmd,
        Command::UnitSystem
            | Command::DefineUcs
            | Command::RenderQuality
            | Command::ModelTool(_)
            | Command::Query
            | Command::Properties(_)
            | Command::Boundary(_)
            | Command::Loads(_)
            | Command::Dynamics(_)
            | Command::Moving(_)
            | Command::Stage(_)
            | Command::Psc(_)
            | Command::Steel(_)
            | Command::Concrete(_)
            | Command::SteelIntl(_)
            | Command::Timber(_)
            | Command::Seismic(_)
            | Command::Composite(_)
            | Command::Building(_)
            | Command::BridgeDesign(_)
            | Command::Connections(_)
            | Command::Io(_)
            | Command::AnalysisRound(_)
            | Command::Cable(_)
            | Command::General(_)
            | Command::Plate(
                super::nx::plate::PlateTool::Properties
                    | super::nx::plate::PlateTool::Pressure
                    | super::nx::plate::PlateTool::Results
            )
            | Command::Solid(
                super::nx::solid::SolidTool::Create
                    | super::nx::solid::SolidTool::AreaMesh
                    | super::nx::solid::SolidTool::FreeMesh
                    | super::nx::solid::SolidTool::Adaptive
                    | super::nx::solid::SolidTool::BoxMesh
                    | super::nx::solid::SolidTool::Extrude
                    | super::nx::solid::SolidTool::Pressure
                    | super::nx::solid::SolidTool::Properties
                    | super::nx::solid::SolidTool::Results
                    | super::nx::solid::SolidTool::Quality
            )
            | Command::SnapView(
                super::nx::snapview::SvCmd::SnapSettings | super::nx::snapview::SvCmd::NamedViews
            )
            | Command::Select(
                super::nx::select::SelectTool::ById
                    | super::nx::select::SelectTool::ByProperty
                    | super::nx::select::SelectTool::ByPlane
                    | super::nx::select::SelectTool::ByRule
            )
            | Command::Capture(_)
            | Command::Report(_)
            | Command::Bridge(_)
            | Command::Storey(_)
            | Command::BatchModify
            | Command::ModelChecker
            | Command::About
            | Command::Results(
                super::nx::results_view::RvCmd::CsViewOptions
                    | super::nx::results_view::RvCmd::Legend
                    | super::nx::results_view::RvCmd::Probe
                    | super::nx::results_view::RvCmd::SectionResultant
                    | super::nx::results_view::RvCmd::EnvelopeSource
                    | super::nx::results_view::RvCmd::ModelCompare
                    | super::nx::results_view::RvCmd::ExternalCompare
                    | super::nx::results_view::RvCmd::SanityCheck
            )
            | Command::AddSupport
            | Command::AddNodeLoad
            | Command::AddMemberLoad
            | Command::AiAssistant
            | Command::AiSettings
            | Command::AiTemplates
            | Command::AiScreenshot
    )
}

struct Item {
    tab: usize,
    mode: usize,
    name: String,
    cmd: Command,
}

enum Phase {
    Start,
    Wait(u32),
    Await(u32),
}

struct Sweep {
    items: Vec<Item>,
    idx: usize,
    phase: Phase,
    overflows: usize,
    not_open: usize,
}

thread_local! {
    static SWEEP: RefCell<Option<Sweep>> = const { RefCell::new(None) };
}

fn build() -> Sweep {
    let mut items: Vec<Item> = Vec::new();
    let mut seen: Vec<String> = Vec::new();
    for (ti, tab) in super::nx::registry::TABS.iter().enumerate() {
        for (mi, mode) in tab.modes.iter().enumerate() {
            for panel in mode.panels {
                for it in panel.items {
                    let Some(cmd) = it.command else { continue };
                    if !opens_dialog(cmd) {
                        continue;
                    }
                    let key = format!("{cmd:?}");
                    if seen.contains(&key) {
                        continue;
                    }
                    if let Ok(f) = std::env::var("NX_SWEEP_FILTER")
                        && !f.is_empty()
                        && !format!("{}/{}", tab.name, it.label).contains(&f)
                    {
                        continue;
                    }
                    seen.push(key);
                    items.push(Item {
                        tab: ti,
                        mode: mi,
                        name: format!("{}/{}", tab.name, it.label),
                        cmd,
                    });
                }
            }
        }
    }
    // M4b: the File menu hosts the import/export dialogs (table / IFC
    // import included); they are not on a ribbon tab, so walk them too.
    for mode in super::nx::registry::FILE_MENU.modes {
        for panel in mode.panels {
            for it in panel.items {
                let Some(cmd) = it.command else { continue };
                if !opens_dialog(cmd) {
                    continue;
                }
                let key = format!("{cmd:?}");
                if seen.contains(&key) {
                    continue;
                }
                let name = format!("{}/{}", super::nx::registry::FILE_MENU.name, it.label);
                if let Ok(f) = std::env::var("NX_SWEEP_FILTER")
                    && !f.is_empty()
                    && !name.contains(&f)
                {
                    continue;
                }
                seen.push(key);
                items.push(Item {
                    tab: 0,
                    mode: 0,
                    name,
                    cmd,
                });
            }
        }
    }
    eprintln!("SWEEP-START {} dialogs", items.len());
    Sweep {
        items,
        idx: 0,
        phase: Phase::Start,
        overflows: 0,
        not_open: 0,
    }
}

/// Close every tool dialog (keeps results / model data).
fn close_dialogs(app: &mut ViewportApp) {
    app.p2.unit_dialog = None;
    app.p2.ucs_dialog = None;
    app.p2.op_window = None;
    app.p2.query_open = false;
    app.p2.cell = None;
    app.p3.material = None;
    app.p3.section = None;
    app.p3.taper_group = None;
    app.p3.assign = None;
    app.p3.cell = None;
    app.p4.draft = None;
    app.p5.draft = None;
    app.p6.draft = None;
    app.p7.draft = None;
    app.p7.il = None;
    app.p8.draft = None;
    app.p9.draft = None;
    app.p9.report = None;
    app.steel.draft = None;
    app.concrete.draft = None;
    app.steel_intl.draft = None;
    app.timber.draft = None;
    app.seismic.draft = None;
    app.composite.draft = None;
    app.building.draft = None;
    app.bridge_design.draft = None;
    app.connections.draft = None;
    app.io.draft = None;
    app.steel.report = None;
    app.concrete.report = None;
    app.steel_intl.report = None;
    app.timber.report = None;
    app.seismic.report = None;
    app.composite.report = None;
    app.building.report = None;
    app.bridge_design.report = None;
    app.connections.report = None;
    app.p10.draft = None;
    app.p10b.backward_open = false;
    app.p10b.tuning = None;
    app.render_quality_open = false;
    app.nx_placeholder = None;
    app.quick_edit = None;
    app.boundary_popup = None;
    app.general.draft = None;
    app.plates_ui.draft = None;
    app.solids_ui.draft = None;
    app.select_ui.close_dialogs();
    app.batch.close_dialogs();
    app.checker_ui.close_dialogs();
    app.about_open = false;
    app.ai.open = false;
    app.snapview.close_dialogs();
    app.results_view.close_dialogs();
    app.capture.close_dialogs();
    app.report_ui.report_dialog = false;
    app.report_ui.atlas_dialog = false;
    app.report_ui.rebar_dialog = false;
    app.bridge.draft = None;
    app.storey.draft = None;
    app.analysis_round.draft = None;
}

/// Set up what a dialog needs before it can open (UI-leftovers round: the
/// node-based Define Support / Nodal Load dialogs need a selected node; Cable
/// Force Tuning needs an Unknown Load Factor group, present in the
/// cable-stayed demo — run the sweep with `NX_P10_DEMO=stayed` for it).
fn prepare(app: &mut ViewportApp, cmd: Command) {
    if cmd == Command::BatchModify {
        // A mixed selection so every per-kind section of the dialog shows.
        if let Some(m) = app.project.model.as_ref() {
            let mut st: Vec<viewport_poc::selection::SelectionState> = m
                .nodes()
                .iter()
                .take(4)
                .map(|n| viewport_poc::selection::SelectionState::Node(n.id))
                .collect();
            st.extend(
                m.members()
                    .iter()
                    .take(4)
                    .map(|e| viewport_poc::selection::SelectionState::Member(e.id)),
            );
            st.extend(m.plates().plates.iter().take(4).map(|p| {
                viewport_poc::selection::SelectionState::Plate(viewport_poc::selection::PlateId(
                    p.id,
                ))
            }));
            app.selected.clear();
            app.selected.extend_states(st);
        }
    }
    if matches!(
        cmd,
        Command::Solid(
            super::nx::solid::SolidTool::Extrude
                | super::nx::solid::SolidTool::Pressure
                | super::nx::solid::SolidTool::Properties
        )
    ) {
        // Extrude defaults to the selected plates; Pressure / Properties
        // default to the selected solids.
        if let Some(m) = app.project.model.as_ref() {
            let mut st: Vec<viewport_poc::selection::SelectionState> = m
                .plates()
                .plates
                .iter()
                .take(4)
                .map(|p| {
                    viewport_poc::selection::SelectionState::Plate(
                        viewport_poc::selection::PlateId(p.id),
                    )
                })
                .collect();
            st.extend(m.solids().solids.iter().take(4).map(|sd| {
                viewport_poc::selection::SelectionState::Solid(viewport_poc::selection::SolidId(
                    sd.id,
                ))
            }));
            app.selected.clear();
            app.selected.extend_states(st);
        }
    }
    if matches!(cmd, Command::AddSupport | Command::AddNodeLoad) {
        let first = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.nodes().first().map(|n| n.id));
        if let Some(id) = first {
            app.selected
                .set_single(viewport_poc::selection::SelectionState::Node(id));
        }
    }
}

/// Whether any tool dialog is open (the sweep logs `SWEEP-NOTOPEN` when a
/// command opened nothing, e.g. a missing precondition).
fn any_dialog_open(app: &ViewportApp) -> bool {
    app.p2.unit_dialog.is_some()
        || app.p2.ucs_dialog.is_some()
        || app.p2.op_window.is_some()
        || app.p2.query_open
        || app.p3.material.is_some()
        || app.p3.section.is_some()
        || app.p3.taper_group.is_some()
        || app.p3.assign.is_some()
        || app.p4.draft.is_some()
        || app.p5.draft.is_some()
        || app.p6.draft.is_some()
        || app.p7.draft.is_some()
        || app.p7.il.is_some()
        || app.p8.draft.is_some()
        || app.p9.draft.is_some()
        || app.p9.report.is_some()
        || app.steel.draft.is_some()
        || app.concrete.draft.is_some()
        || app.steel_intl.draft.is_some()
        || app.timber.draft.is_some()
        || app.seismic.draft.is_some()
        || app.composite.draft.is_some()
        || app.building.draft.is_some()
        || app.bridge_design.draft.is_some()
        || app.connections.draft.is_some()
        || app.io.draft.is_some()
        || app.steel.report.is_some()
        || app.concrete.report.is_some()
        || app.steel_intl.report.is_some()
        || app.timber.report.is_some()
        || app.seismic.report.is_some()
        || app.composite.report.is_some()
        || app.building.report.is_some()
        || app.bridge_design.report.is_some()
        || app.connections.report.is_some()
        || app.p10.draft.is_some()
        || app.p10b.backward_open
        || app.p10b.tuning.is_some()
        || app.render_quality_open
        || app.nx_placeholder.is_some()
        || app.quick_edit.is_some()
        || app.boundary_popup.is_some()
        || app.general.draft.is_some()
        || app.plates_ui.draft.is_some()
        || app.solids_ui.draft.is_some()
        || app.select_ui.any_dialog_open()
        || app.batch.any_dialog_open()
        || app.checker_ui.draft.is_some()
        || app.about_open
        || app.ai.open
        || app.bridge.draft.is_some()
        || app.storey.draft.is_some()
        || app.snapview.any_dialog_open()
        || app.results_view.any_dialog_open()
        || app.capture.any_dialog_open()
        || app.report_ui.report_dialog
        || app.report_ui.atlas_dialog
        || app.report_ui.rebar_dialog
        || app.analysis_round.draft.is_some()
}

fn file_name(idx: usize, name: &str) -> String {
    let clean: String = name
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    format!("{idx:03}-{clean}.bmp")
}

/// Drive the sweep; call once per frame before the dialogs are drawn.
pub fn step(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(dir) = out_dir() else { return };
    SWEEP.with(|s| {
        let mut s = s.borrow_mut();
        let sw = s.get_or_insert_with(build);
        ctx.request_repaint();
        loop {
            match sw.phase {
                Phase::Start => {
                    if app.job_running() {
                        return;
                    }
                    let Some(it) = sw.items.get(sw.idx) else {
                        eprintln!(
                            "SWEEP-DONE {} dialogs, {} overflowing, {} not opened",
                            sw.items.len(),
                            sw.overflows,
                            sw.not_open
                        );
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                        return;
                    };
                    close_dialogs(app);
                    app.nx_tab = it.tab;
                    app.nx_mode = it.mode;
                    if let Some(m) = super::nx::registry::TABS[it.tab].module {
                        app.module = m;
                    }
                    prepare(app, it.cmd);
                    app.execute_command(it.cmd, ctx);
                    // F2 screenshot staging: show a dissipating
                    // Clough loop + fibre assignment in the fibre
                    // dialog preview.
                    if it.cmd
                        == Command::AnalysisRound(super::nx::analysis::AnalysisTool::FibreSection)
                        && let Some(d) = app.analysis_round.draft.as_mut()
                    {
                        d.nl.hysteresis.model = 2;
                        d.nl.fibre.assign_mode = 1;
                    }
                    sw.phase = Phase::Wait(10);
                    return;
                }
                Phase::Wait(n) => {
                    // A dialog that first re-solves the model (Cable Force
                    // Tuning) opens when the background job finishes.
                    if app.job_running() {
                        return;
                    }
                    if n == 3 {
                        OVERFLOW.store(0, Ordering::Relaxed);
                    }
                    if n > 0 {
                        sw.phase = Phase::Wait(n - 1);
                        return;
                    }
                    super::screenshot::request(ctx);
                    sw.phase = Phase::Await(0);
                    return;
                }
                Phase::Await(k) => {
                    let shots = super::screenshot::take_pending();
                    let Some(img) = shots.last() else {
                        // Give up on a lost reply after a while.
                        sw.phase = if k > 120 {
                            Phase::Wait(0)
                        } else {
                            Phase::Await(k + 1)
                        };
                        return;
                    };
                    let it = &sw.items[sw.idx];
                    let ov = f32::from_bits(OVERFLOW.load(Ordering::Relaxed));
                    let path = std::path::Path::new(dir).join(file_name(sw.idx, &it.name));
                    let _ = std::fs::create_dir_all(dir);
                    let _ = std::fs::write(&path, super::screenshot::encode_bmp(img));
                    let tag = if !any_dialog_open(app) {
                        sw.not_open += 1;
                        "SWEEP-NOTOPEN"
                    } else if ov > OVERFLOW_TOL {
                        sw.overflows += 1;
                        "SWEEP-OVERFLOW"
                    } else {
                        "SWEEP"
                    };
                    eprintln!("{tag} {:03} {}  overflow={ov:.1}", sw.idx, it.name);
                    sw.idx += 1;
                    sw.phase = Phase::Start;
                    continue;
                }
            }
        }
    });
}
