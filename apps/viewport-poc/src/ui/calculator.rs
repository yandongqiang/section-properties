//! Custom section property calculator — a floating [`egui::Window`].
//!
//! The user types an **outer contour** and optional **holes** as lists of
//! 2-D nodes (mm), or imports them from a DXF drawing, meshes the section,
//! reads its geometric properties live, computes the St. Venant torsion
//! constant `J` on demand (a slow warping FEM, run on a background thread),
//! and binds the result to the currently selected member.
//!
//! # Why a window (not a dock / panel)
//!
//! The centre is module-driven and the output dock is centre-scoped (Phase
//! 159); this tool is a scratch surface that must not disturb either, so it
//! is a plain [`egui::Window`] drawn from `main.rs` alongside the quick-edit
//! and boundary popups.
//!
//! # Where the state lives
//!
//! Editor state lives in egui's **data map** (the established workaround for
//! the frozen [`ViewportApp`](crate::ViewportApp) field list — see
//! `ui/actions.rs::new`): nothing is added to the app struct, and the window
//! survives frames like any other egui widget.
//!
//! # Units
//!
//! Node coordinates are mm (the GUI's drawing unit).  Every readout follows
//! the app-wide convention: the value is shown **in SI and in mm side by
//! side**, each number carrying its own unit.  Only presentation is mm-based;
//! the stored/committed values stay SI.

use std::sync::{Arc, Mutex};

use egui;

use viewport_poc::custom_section::{CustomSectionDef, DxfImportUnit};
use viewport_poc::i18n::{Lang, t};
use viewport_poc::{GeometryProperties, TorsionProperties};

use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Data-map key holding the whole window state.
const CALC_ID: &str = "custom_section_calculator";

// ── Unit-based display helpers (mm) ─────────────────────────────────────
//
// The crate reports SI base units; the calculator presents them in mm as
// well, matching the Section module.  These are pure and unit-tested so the
// "displayed units are mm-based" contract cannot silently drift.

/// Area in mm² from an SI value in m².
pub(crate) fn area_mm2(a_m2: f64) -> f64 {
    a_m2 * 1.0e6
}

/// Second moment of area in mm⁴ from an SI value in m⁴.
pub(crate) fn inertia_mm4(i_m4: f64) -> f64 {
    i_m4 * 1.0e12
}

/// Length in mm from an SI value in metres.
pub(crate) fn length_mm(l_m: f64) -> f64 {
    l_m * 1.0e3
}

// ── State ───────────────────────────────────────────────────────────────

/// Summary of the last mesh (counts + any quality warning).
#[derive(Debug, Clone, PartialEq)]
struct MeshInfo {
    n_nodes: usize,
    n_elements: usize,
    n_hole_loops: usize,
    warning: Option<String>,
}

/// Shared slot between the UI and the background torsion worker.
///
/// An `Arc<Mutex<…>>` (rather than an `mpsc::Receiver`) so the whole window
/// state stays `Send + Sync` and can live in egui's data map.
struct JobSlot {
    /// `true` until the worker has stored its result.
    running: bool,
    /// The definition the job solves (so a stale result can be dropped).
    def: CustomSectionDef,
    /// The solved properties, or an error string; `None` until finished.
    result: Option<Result<TorsionProperties, String>>,
    /// The worker handle, so a vanished (panicked) thread is detected rather
    /// than leaving the progress spinner stuck forever.
    handle: Option<std::thread::JoinHandle<()>>,
}

/// The calculator window's entire editor state.
#[derive(Clone)]
struct CalcState {
    /// Whether the window is open.
    open: bool,
    /// The section being defined (node coordinates in mm).
    def: CustomSectionDef,
    /// DXF file path typed by the user.
    dxf_path: String,
    /// Length unit used to interpret an imported DXF.
    dxf_unit: DxfImportUnit,
    /// Last DXF import status (success or error) — surfaced, never silent.
    dxf_status: Option<String>,
    /// Cached fast geometry + the definition it belongs to.
    geometry: Option<(CustomSectionDef, GeometryProperties)>,
    /// Geometry error for the current definition, if any.
    geometry_error: Option<String>,
    /// Last mesh summary, if one was generated.
    mesh: Option<MeshInfo>,
    /// Mesh error, if the last attempt failed.
    mesh_error: Option<String>,
    /// Torsion result + the definition it belongs to.
    torsion: Option<(CustomSectionDef, TorsionProperties)>,
    /// Torsion error, if the last solve failed.
    torsion_error: Option<String>,
    /// In-flight background torsion solve, if any.
    job: Option<Arc<Mutex<JobSlot>>>,
}

impl Default for CalcState {
    fn default() -> Self {
        Self {
            open: true,
            def: CustomSectionDef::default(),
            dxf_path: String::new(),
            dxf_unit: DxfImportUnit::default(),
            dxf_status: None,
            geometry: None,
            geometry_error: None,
            mesh: None,
            mesh_error: None,
            torsion: None,
            torsion_error: None,
            job: None,
        }
    }
}

impl CalcState {
    /// True while a background torsion solve is in flight.
    fn j_running(&self) -> bool {
        self.job
            .as_ref()
            .and_then(|s| s.lock().ok().map(|g| g.running))
            .unwrap_or(false)
    }

    /// Torsion for the *current* definition only (stale results are ignored).
    fn current_torsion(&self) -> Option<TorsionProperties> {
        match &self.torsion {
            Some((def, props)) if *def == self.def => Some(*props),
            _ => None,
        }
    }

    /// Drop cached results that no longer match the edited definition.
    fn invalidate(&mut self) {
        if self.geometry.as_ref().map(|(d, _)| d) != Some(&self.def) {
            self.geometry = None;
        }
        if self.torsion.as_ref().map(|(d, _)| d) != Some(&self.def) {
            self.torsion = None;
            self.torsion_error = None;
        }
        if self
            .job
            .as_ref()
            .and_then(|s| s.lock().ok().map(|g| g.def.clone()))
            .is_some_and(|d| d != self.def)
        {
            // The definition changed while a job was in flight: its result is
            // stale, so drop the handle (the worker's write is simply ignored).
            self.job = None;
        }
        self.mesh = None;
        self.mesh_error = None;
    }
}

// ── Entry points ────────────────────────────────────────────────────────

/// Open (or re-focus) the calculator window.
///
/// Reusable by any caller that only has a [`egui::Context`] — the Tools
/// module body and the command palette both route here, so there is exactly
/// one window and one editor state.
pub fn open_calculator(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(CALC_ID);
        let mut state = d.get_temp::<CalcState>(id).unwrap_or_default();
        state.open = true;
        d.insert_temp(id, state);
    });
    ctx.request_repaint();
}

/// Close the window, keeping its editor state (it reopens where it was left).
pub fn close_calculator(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(CALC_ID);
        if let Some(mut state) = d.get_temp::<CalcState>(id) {
            state.open = false;
            d.insert_temp(id, state);
        }
    });
}

/// Draw the calculator window for one frame.
///
/// A no-op (and zero cost) until the window has been opened at least once;
/// once opened it keeps drawing even while closed so its editor state is
/// preserved and re-showing is instant.
pub fn show_calculator(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(CALC_ID);
    let Some(mut state) = ctx.data(|d| d.get_temp::<CalcState>(id)) else {
        return;
    };
    if !state.open {
        return;
    }

    // Drain any finished background job *before* drawing, then refresh the
    // fast geometry cache against whatever the editors produced last frame.
    poll_job(&mut state);
    sync_geometry(&mut state);

    let text = TextPalette::for_theme(app.dark_mode);
    let lang = app.lang;

    let mut open = state.open;
    let mut close_requested = false;
    egui::Window::new(t(lang, "calc.title"))
        .open(&mut open)
        .resizable(true)
        .collapsible(false)
        .vscroll(true)
        .default_width(760.0)
        .default_height(580.0)
        .min_width(380.0)
        .min_height(300.0)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(theme::small(t(lang, "calc.subtitle")).color(text.help));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button(t(lang, "calc.close")).clicked() {
                        close_requested = true;
                    }
                });
            });
            ui.separator();
            ui.columns(2, |cols| {
                editor_column(app, &mut cols[0], &mut state, text, lang);
                results_column(app, &mut cols[1], &mut state, text, lang);
            });
        });
    state.open = open && !close_requested;

    // Persist this frame's edits first (so nothing is lost), then apply the
    // close request through the reusable helper.
    ctx.data_mut(|d| d.insert_temp(id, state));
    if close_requested {
        close_calculator(ctx);
    }
}

// ── Fast geometry cache ─────────────────────────────────────────────────

/// Recompute the fast geometry cache if the definition changed.
fn sync_geometry(state: &mut CalcState) {
    if state.geometry.as_ref().map(|(d, _)| d) == Some(&state.def) {
        return;
    }
    match state.def.compute_geometry() {
        Ok((_, props)) => {
            state.geometry = Some((state.def.clone(), props));
            state.geometry_error = None;
        }
        Err(e) => {
            state.geometry = None;
            state.geometry_error = Some(e);
        }
    }
}

// ── Background torsion job ──────────────────────────────────────────────

/// Start a background torsion solve for the current definition.
fn start_job(state: &mut CalcState, ctx: &egui::Context) {
    if state.j_running() {
        return;
    }
    let shared = Arc::new(Mutex::new(JobSlot {
        running: true,
        def: state.def.clone(),
        result: None,
        handle: None,
    }));
    let worker = Arc::clone(&shared);
    let def = state.def.clone();
    let ctx = ctx.clone();
    let handle = std::thread::spawn(move || {
        let result = def.compute_torsion();
        if let Ok(mut slot) = worker.lock() {
            slot.result = Some(result);
            slot.running = false;
        }
        // Wake the UI so the result is picked up promptly.
        ctx.request_repaint();
    });
    if let Ok(mut slot) = shared.lock() {
        slot.handle = Some(handle);
    }
    state.torsion = None;
    state.torsion_error = None;
    state.job = Some(shared);
}

/// Collect a finished background result, if one is ready.
fn poll_job(state: &mut CalcState) {
    let Some(shared) = state.job.clone() else {
        return;
    };
    let finished = {
        let mut slot = match shared.lock() {
            Ok(s) => s,
            Err(_) => return,
        };
        let gone = slot.running && slot.handle.as_ref().is_some_and(|h| h.is_finished());
        if slot.running && !gone {
            return;
        }
        // Only take a result once the worker has reported or vanished.
        slot.result.take().map(|result| (slot.def.clone(), result))
    };
    state.job = None;
    match finished {
        Some((def, Ok(props))) => {
            state.torsion = Some((def, props));
            state.torsion_error = None;
        }
        Some((_, Err(e))) => {
            state.torsion = None;
            state.torsion_error = Some(e);
        }
        None => {
            // The worker vanished without reporting a result — never mask it.
            state.torsion = None;
            state.torsion_error = Some("torsion worker terminated unexpectedly".to_string());
        }
    }
}

// ── Layout ──────────────────────────────────────────────────────────────

/// Left column: the node editors, DXF import and the mesh control.
fn editor_column(
    _app: &mut ViewportApp,
    ui: &mut egui::Ui,
    state: &mut CalcState,
    text: TextPalette,
    lang: Lang,
) {
    ui.vertical(|ui| {
        ui.label(theme::header(t(lang, "calc.outer")));
        let before = state.def.clone();
        point_table(ui, "calc_outer_pts", &mut state.def.outer, lang);
        ui.horizontal_wrapped(|ui| {
            if ui.button(t(lang, "calc.add_point")).clicked() {
                push_midpoint(&mut state.def.outer);
            }
            if ui.button(t(lang, "calc.add_hole")).clicked() {
                add_default_hole(&mut state.def);
            }
            if ui.button(t(lang, "calc.reset_rect")).clicked() {
                state.def = CustomSectionDef::default();
            }
        });

        ui.separator();
        ui.label(theme::header(t(lang, "calc.holes")));
        if state.def.holes.is_empty() {
            ui.label(theme::small(t(lang, "calc.no_holes")).color(text.help));
        }
        let mut remove_hole: Option<usize> = None;
        for i in 0..state.def.holes.len() {
            ui.horizontal_wrapped(|ui| {
                ui.label(theme::body(format!("{} {}", t(lang, "calc.hole"), i + 1)).strong());
                if ui
                    .small_button("\u{2716}")
                    .on_hover_text(t(lang, "calc.remove"))
                    .clicked()
                {
                    remove_hole = Some(i);
                }
            });
            point_table(
                ui,
                &format!("calc_hole_pts_{i}"),
                &mut state.def.holes[i],
                lang,
            );
        }
        if let Some(i) = remove_hole {
            state.def.holes.remove(i);
        }

        if state.def != before {
            state.invalidate();
        }

        ui.separator();
        dxf_controls(ui, state, text, lang);

        ui.separator();
        mesh_controls(ui, state, text, lang);
    });
}

/// Right column: the live properties, the slow torsion control and Apply.
fn results_column(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    state: &mut CalcState,
    text: TextPalette,
    lang: Lang,
) {
    ui.vertical(|ui| {
        ui.label(theme::header(t(lang, "calc.properties")));
        match (state.geometry.as_ref(), &state.geometry_error) {
            (Some((_, props)), _) => geometry_grid(ui, props),
            (None, Some(err)) => {
                ui.label(theme::body(format!("\u{26a0} {err}")).color(text.error));
            }
            (None, None) => {}
        }

        ui.separator();
        torsion_controls(ui, state, text, lang);

        ui.separator();
        apply_controls(app, ui, state, text, lang);
    });
}

// ── Node editors ────────────────────────────────────────────────────────

/// An editable list of mm points, with per-row insert / remove / reorder.
///
/// Rows are drawn with `ui.horizontal` (not a grid) so they wrap rather than
/// forcing a minimum width — the window stays usable when narrow.
fn point_table(ui: &mut egui::Ui, id: &str, pts: &mut Vec<[f64; 2]>, lang: Lang) {
    let mut remove: Option<usize> = None;
    let mut insert_after: Option<usize> = None;
    let mut swap: Option<(usize, usize)> = None;

    let inner = ui.push_id(id, |ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        let n = pts.len();
        for (i, p) in pts.iter_mut().enumerate() {
            ui.horizontal_wrapped(|ui| {
                ui.label(theme::small(format!("{:>2}", i + 1)));
                ui.add(
                    egui::DragValue::new(&mut p[0])
                        .speed(1.0)
                        .range(-1.0e6..=1.0e6)
                        .max_decimals(4),
                );
                ui.add(
                    egui::DragValue::new(&mut p[1])
                        .speed(1.0)
                        .range(-1.0e6..=1.0e6)
                        .max_decimals(4),
                );
                if ui
                    .small_button("\u{2b06}")
                    .on_hover_text(t(lang, "calc.up"))
                    .clicked()
                    && i > 0
                {
                    swap = Some((i, i - 1));
                }
                if ui
                    .small_button("\u{2b07}")
                    .on_hover_text(t(lang, "calc.down"))
                    .clicked()
                    && i + 1 < n
                {
                    swap = Some((i, i + 1));
                }
                if ui
                    .small_button("\u{2795}")
                    .on_hover_text(t(lang, "calc.insert"))
                    .clicked()
                {
                    insert_after = Some(i);
                }
                if ui
                    .small_button("\u{2716}")
                    .on_hover_text(t(lang, "calc.remove"))
                    .clicked()
                {
                    remove = Some(i);
                }
            });
        }
    });
    let _ = inner;

    if let Some((a, b)) = swap {
        pts.swap(a, b);
    }
    if let Some(i) = insert_after {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        pts.insert(i + 1, [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0]);
    }
    if let Some(i) = remove {
        pts.remove(i);
    }
}

/// Append a point at the midpoint of the closing edge (keeps it on the loop).
fn push_midpoint(pts: &mut Vec<[f64; 2]>) {
    if pts.len() >= 2 {
        let a = pts[pts.len() - 1];
        let b = pts[0];
        pts.push([(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0]);
    } else {
        pts.push([0.0, 0.0]);
    }
}

/// Add a square hole at the outer contour's centre (~20 % of its size), so it
/// is inside the outer by construction and can be dragged into place.
fn add_default_hole(def: &mut CustomSectionDef) {
    let (mut min, mut max) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &def.outer {
        min[0] = min[0].min(p[0]);
        min[1] = min[1].min(p[1]);
        max[0] = max[0].max(p[0]);
        max[1] = max[1].max(p[1]);
    }
    if !min[0].is_finite() {
        return;
    }
    let (cx, cy) = ((min[0] + max[0]) / 2.0, (min[1] + max[1]) / 2.0);
    let (w, h) = ((max[0] - min[0]).abs() * 0.2, (max[1] - min[1]).abs() * 0.2);
    def.holes.push(vec![
        [cx - w / 2.0, cy - h / 2.0],
        [cx + w / 2.0, cy - h / 2.0],
        [cx + w / 2.0, cy + h / 2.0],
        [cx - w / 2.0, cy + h / 2.0],
    ]);
}

// ── DXF import ──────────────────────────────────────────────────────────

fn dxf_controls(ui: &mut egui::Ui, state: &mut CalcState, text: TextPalette, lang: Lang) {
    ui.label(theme::header(t(lang, "calc.dxf")));
    ui.label(theme::small(t(lang, "calc.dxf_hint")).color(text.help));
    ui.add(
        egui::TextEdit::singleline(&mut state.dxf_path)
            .hint_text(t(lang, "calc.dxf_path"))
            .desired_width(ui.available_width()),
    );
    ui.horizontal_wrapped(|ui| {
        ui.label(t(lang, "calc.import_unit"));
        egui::ComboBox::from_id_salt("calc_dxf_unit")
            .selected_text(t(lang, state.dxf_unit.key()))
            .show_ui(ui, |ui| {
                for unit in DxfImportUnit::ALL {
                    ui.selectable_value(&mut state.dxf_unit, unit, t(lang, unit.key()));
                }
            });
    });
    if ui.button(t(lang, "calc.import")).clicked() {
        import_dxf(state, lang);
    }
    if let Some(status) = &state.dxf_status {
        let color = if status.starts_with('\u{2713}') {
            text.ok
        } else {
            text.error
        };
        ui.label(theme::small(status).color(color));
    }
}

/// Import the DXF at `state.dxf_path` with the chosen unit, replacing the
/// node tables.  Every outcome is reported (success names the resolved unit
/// and any `$INSUNITS` code; failure shows the error) — never a silent no-op.
fn import_dxf(state: &mut CalcState, lang: Lang) {
    let path = state.dxf_path.trim().to_string();
    if path.is_empty() {
        state.dxf_status = Some(t(lang, "calc.dxf_no_path").to_string());
        return;
    }
    let text = match std::fs::read_to_string(&path) {
        Ok(t) => t,
        Err(e) => {
            state.dxf_status = Some(format!("\u{2717} {path}: {e}"));
            return;
        }
    };
    let detected = viewport_poc::custom_section::read_insunits(&text);
    match CustomSectionDef::import_dxf_with_unit(&text, state.dxf_unit) {
        Ok(def) => {
            let unit_note = match detected {
                Some(code) => format!("{} ($INSUNITS={code})", t(lang, state.dxf_unit.key())),
                None => format!(
                    "{} ({})",
                    t(lang, state.dxf_unit.key()),
                    t(lang, "calc.unitless")
                ),
            };
            let (n_outer, n_holes) = (def.outer.len(), def.holes.len());
            state.def = def;
            state.dxf_status = Some(format!(
                "\u{2713} {}: {} pts, {} holes \u{00b7} {unit_note}",
                t(lang, "calc.dxf_imported"),
                n_outer,
                n_holes
            ));
            state.invalidate();
        }
        Err(e) => {
            state.dxf_status = Some(format!("\u{2717} {}: {e}", t(lang, "calc.dxf_failed")));
        }
    }
}

// ── Mesh ────────────────────────────────────────────────────────────────

fn mesh_controls(ui: &mut egui::Ui, state: &mut CalcState, text: TextPalette, lang: Lang) {
    ui.label(theme::header(t(lang, "calc.mesh")));
    if ui.button(t(lang, "calc.mesh_build")).clicked() {
        match state.def.generate_mesh() {
            Ok(summary) => {
                state.mesh = Some(MeshInfo {
                    n_nodes: summary.n_nodes(),
                    n_elements: summary.n_elements(),
                    n_hole_loops: summary.n_hole_loops(),
                    warning: summary.quality_warning(),
                });
                state.mesh_error = None;
            }
            Err(e) => {
                state.mesh = None;
                state.mesh_error = Some(e);
            }
        }
    }
    if let Some(m) = &state.mesh {
        egui::Grid::new("calc_mesh_grid")
            .num_columns(2)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                ui.label(t(lang, "calc.mesh_nodes"));
                ui.label(format!("{}", m.n_nodes));
                ui.end_row();
                ui.label(t(lang, "calc.mesh_elements"));
                ui.label(format!("{}", m.n_elements));
                ui.end_row();
                ui.label(t(lang, "calc.mesh_holes"));
                ui.label(format!("{}", m.n_hole_loops));
                ui.end_row();
            });
        if let Some(w) = &m.warning {
            ui.label(theme::small(format!("\u{26a0} {w}")).color(text.stale));
        }
    }
    if let Some(err) = &state.mesh_error {
        ui.label(theme::small(format!("\u{2717} {err}")).color(text.error));
    }
}

// ── Properties + torsion + apply ────────────────────────────────────────

/// Live geometry: SI and mm side by side (the app-wide readout convention).
fn geometry_grid(ui: &mut egui::Ui, p: &GeometryProperties) {
    egui::ScrollArea::horizontal()
        .id_salt("calc_geo_scroll")
        .show(ui, |ui| {
            egui::Grid::new("calc_geo_grid")
                .num_columns(3)
                .spacing([10.0, 3.0])
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Property");
                    ui.strong("SI");
                    ui.strong("mm");
                    ui.end_row();
                    row(
                        ui,
                        "A",
                        format!("{:.6e} m²", p.area),
                        format!("{:.1} mm²", area_mm2(p.area)),
                    );
                    row(
                        ui,
                        "Iy",
                        format!("{:.6e} m⁴", p.iy),
                        format!("{:.1} mm⁴", inertia_mm4(p.iy)),
                    );
                    row(
                        ui,
                        "Iz",
                        format!("{:.6e} m⁴", p.iz),
                        format!("{:.1} mm⁴", inertia_mm4(p.iz)),
                    );
                    row(
                        ui,
                        "Ixy",
                        format!("{:.6e} m⁴", p.ixy),
                        format!("{:.1} mm⁴", inertia_mm4(p.ixy)),
                    );
                    row(
                        ui,
                        "I11 (major)",
                        format!("{:.6e} m⁴", p.i11),
                        format!("{:.1} mm⁴", inertia_mm4(p.i11)),
                    );
                    row(
                        ui,
                        "I22 (minor)",
                        format!("{:.6e} m⁴", p.i22),
                        format!("{:.1} mm⁴", inertia_mm4(p.i22)),
                    );
                    row(
                        ui,
                        "φ",
                        format!("{:.4} rad", p.phi),
                        format!("{:.3}°", p.phi.to_degrees()),
                    );
                    row(
                        ui,
                        "centroid x",
                        format!("{:.4e} m", p.cx),
                        format!("{:.2} mm", length_mm(p.cx)),
                    );
                    row(
                        ui,
                        "centroid y",
                        format!("{:.4e} m", p.cy),
                        format!("{:.2} mm", length_mm(p.cy)),
                    );
                    row(ui, "E·A", format!("{:.4e} N", p.ea), String::new());
                    row(ui, "E·Iy", format!("{:.4e} N·m²", p.eiy), String::new());
                    row(ui, "E·Iz", format!("{:.4e} N·m²", p.eiz), String::new());
                });
        });
}

fn torsion_controls(ui: &mut egui::Ui, state: &mut CalcState, text: TextPalette, lang: Lang) {
    ui.label(theme::header("J (torsion)"));

    let running = state.j_running();
    let has_result = state.current_torsion().is_some();

    if running {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(theme::body(t(lang, "calc.compute_j_running")).color(text.help));
        });
    } else if let Some(tp) = state.current_torsion() {
        egui::ScrollArea::horizontal()
            .id_salt("calc_j_scroll")
            .show(ui, |ui| {
                egui::Grid::new("calc_j_grid")
                    .num_columns(3)
                    .spacing([10.0, 3.0])
                    .striped(true)
                    .show(ui, |ui| {
                        row(
                            ui,
                            "J",
                            format!("{:.6e} m⁴", tp.j),
                            format!("{:.1} mm⁴", inertia_mm4(tp.j)),
                        );
                        row(ui, "Iw", format!("{:.6e} m⁶", tp.iw), String::new());
                        row(ui, "G·J", format!("{:.4e} N·m²", tp.gj), String::new());
                    });
            });
    } else {
        ui.label(theme::small(t(lang, "calc.j_not_computed")).color(text.stale));
    }
    if let Some(err) = &state.torsion_error {
        ui.label(theme::small(format!("\u{2717} {err}")).color(text.error));
    }

    let label = if running {
        t(lang, "calc.compute_j_running")
    } else if has_result {
        t(lang, "calc.compute_j_again")
    } else {
        t(lang, "calc.compute_j")
    };
    let enabled = !running && state.geometry.is_some();
    if ui
        .add_enabled(enabled, egui::Button::new(label))
        .on_disabled_hover_text(t(lang, "calc.j_needs_geometry"))
        .clicked()
    {
        let ctx = ui.ctx().clone();
        start_job(state, &ctx);
    }
    ui.label(theme::small(t(lang, "calc.j_warn")).color(text.help));
}

fn apply_controls(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    state: &CalcState,
    text: TextPalette,
    lang: Lang,
) {
    ui.label(theme::header(t(lang, "calc.apply")));
    let member = app.selection.member_id();
    let torsion = state.current_torsion();
    let ready = member.is_some() && torsion.is_some() && state.geometry.is_some();
    let response = ui.add_enabled(ready, egui::Button::new(t(lang, "calc.apply")));
    if member.is_none() {
        response
            .clone()
            .on_disabled_hover_text(t(lang, "calc.no_member"));
        ui.label(theme::small(t(lang, "calc.no_member")).color(text.stale));
    } else if torsion.is_none() {
        response
            .clone()
            .on_disabled_hover_text(t(lang, "calc.need_j"));
        ui.label(theme::small(t(lang, "calc.need_j")).color(text.stale));
    } else {
        response.clone().on_hover_text(t(lang, "calc.apply_hint"));
    }
    if response.clicked() {
        if let (Some(id), Some(props), Some(tp)) =
            (member, state.geometry.as_ref().map(|(_, p)| *p), torsion)
        {
            apply_to_member(app, id, &props, tp.j);
        }
    }
    ui.label(theme::small(t(lang, "calc.apply_hint")).color(text.help));
}

/// Write the computed scalars into the member's section through the existing
/// member-edit flow (one undo step).  The custom polygon cannot be stored as a
/// parametric [`SectionDef`](viewport_poc::SectionDef) — that enum has no
/// polygon variant — so, exactly like the Section module, the *scalars*
/// (`E, G, A, Iy, Iz, J`) are bound to the member.
fn apply_to_member(
    app: &mut ViewportApp,
    id: viewport_poc::MemberId,
    props: &GeometryProperties,
    j: f64,
) {
    app.sync_member_edit_buffer(id);
    app.member_edit.e = props.youngs_modulus;
    app.member_edit.g = props.shear_modulus;
    app.member_edit.area = props.area;
    app.member_edit.iy = props.iy;
    app.member_edit.iz = props.iz;
    app.member_edit.j = j;
    app.apply_member_edit(id);
}

/// A three-column property row: name, SI value, mm value.
fn row(ui: &mut egui::Ui, name: &str, si: String, mm: String) {
    ui.label(name);
    ui.monospace(si);
    ui.monospace(mm);
    ui.end_row();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The displayed units are mm-based: the helpers turn the crate's SI
    /// values into mm² / mm⁴ / mm exactly.
    #[test]
    fn display_helpers_are_mm_based() {
        // A = 0.02 m²  →  20000 mm²
        assert!((area_mm2(0.02) - 20_000.0).abs() < 1e-9);
        // I = 6.6667e-5 m⁴  →  6.6667e7 mm⁴
        assert!((inertia_mm4(6.666_666_666_666_667e-5) - 6.666_666_666_666_667e7).abs() < 1.0);
        // centroid 0.1 m  →  100 mm
        assert!((length_mm(0.1) - 100.0).abs() < 1e-12);
    }

    #[test]
    fn default_state_is_a_usable_rectangle() {
        let s = CalcState::default();
        assert!(s.open);
        assert_eq!(s.def.outer.len(), 4);
        assert!(s.def.holes.is_empty());
        assert_eq!(s.dxf_unit, DxfImportUnit::Millimetres);
        assert!(s.geometry.is_none());
        assert!(!s.j_running());
        assert!(s.current_torsion().is_none());
    }

    /// A torsion result is only "current" for the definition it solved, so an
    /// edit can never be shown with a stale J.
    #[test]
    fn torsion_result_is_scoped_to_its_definition() {
        let mut s = CalcState::default();
        let solved = s.def.clone();
        s.torsion = Some((
            solved,
            TorsionProperties {
                j: 1.0e-6,
                iw: 0.0,
                gj: 8.0e4,
            },
        ));
        assert!(s.current_torsion().is_some());
        s.def.outer[0][0] += 1.0;
        assert!(s.current_torsion().is_none(), "a stale J must not be shown");
    }

    #[test]
    fn add_default_hole_lands_inside_the_outer() {
        let mut def = CustomSectionDef::default(); // 200 × 100 rectangle
        add_default_hole(&mut def);
        assert_eq!(def.holes.len(), 1);
        // The hole is a small square around the centre (100, 50).
        let h = &def.holes[0];
        assert_eq!(h.len(), 4);
        assert!(h.iter().all(|p| (10.0..190.0).contains(&p[0])));
        assert!(h.iter().all(|p| (5.0..95.0).contains(&p[1])));
        // …and the result is still a valid section (net area > 0).
        assert!(def.build_section().is_ok());
    }

    #[test]
    fn push_midpoint_stays_on_the_closing_edge() {
        let mut pts = vec![[0.0, 0.0], [200.0, 0.0], [200.0, 100.0], [0.0, 100.0]];
        push_midpoint(&mut pts);
        assert_eq!(pts.len(), 5);
        // Midpoint of the (last → first) edge = (0, 50).
        assert_eq!(pts[4], [0.0, 50.0]);
    }

    /// Opening the window stores state in the data map; the drawn body must
    /// not panic headlessly, and closing keeps the state.
    #[test]
    fn window_opens_draws_and_closes_headlessly() {
        let ctx = egui::Context::default();
        open_calculator(&ctx);
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(900.0, 700.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            let mut app = ViewportApp::new(
                viewport_poc::persistence::AppSettings::default(),
                std::path::PathBuf::from("unused-settings.json"),
                None,
            );
            show_calculator(&mut app, ctx);
        });
        // The state survives and is still open.
        let state = ctx
            .data(|d| d.get_temp::<CalcState>(egui::Id::new(CALC_ID)))
            .expect("state stored");
        assert!(state.open);
        assert!(state.geometry.is_some(), "live geometry must be computed");

        close_calculator(&ctx);
        let state = ctx
            .data(|d| d.get_temp::<CalcState>(egui::Id::new(CALC_ID)))
            .expect("state stored");
        assert!(!state.open);
        // Reopening restores the same definition.
        assert_eq!(state.def.outer.len(), 4);
    }
}
