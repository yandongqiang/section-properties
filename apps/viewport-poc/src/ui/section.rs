//! Section work module — cross-section builder and property calculator.
//!
//! Renders into the `Properties` arm of the inspector.  The user picks a shape,
//! edits its dimensions (mm) and material, sees a live preview and the
//! computed properties, and can bind the result to the currently selected
//! member.  All numerical work lives in [`viewport_poc::section_def`]; this
//! file is rendering plus a thin cache.
//!
//! Two computation tiers keep the UI responsive:
//!
//! * **Geometry** (area, second moments, centroid) is recomputed automatically
//!   whenever the definition changes — it is cheap polygon integration.
//! * **Torsion** (`J`) is computed on demand from a button.  Circles and tubes
//!   use an exact closed form and return immediately; the polygonal/thin-walled
//!   shapes need the crate's warping FEM, whose cost explodes with the boundary
//!   vertex count (a smooth circle — modelled as a 64-gon — would take minutes).
//!   That FEM solve therefore runs on a **background thread** and reports back
//!   through a channel, so the UI never freezes.
//!
//! The module also hosts the **profile database** browser
//! ([`viewport_poc::sectiondb`]): the hot-rolled / cold-formed families from the
//! resolved `sectiondb` folder (see [`sectiondb::default_root`]), from which a
//! profile is bound **directly to the selected member(s)** in one undoable
//! edit.  The bind is explicit about what the table actually carries: `A`,
//! `Ix` (major) and `Iy` (minor) are written; `J` is not in the database, so
//! the member's existing value is kept and the UI says so.

use std::sync::mpsc::{self, Receiver, TryRecvError};

use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::MemberId;
use viewport_poc::i18n::Lang;
use viewport_poc::section_def::{
    GeometryProperties, MaterialPreset, SectionDef, SectionKind, SectionMaterial,
    TorsionProperties, outline,
};
use viewport_poc::sectiondb::{self, SectionDb, SectionProfile};
use viewport_poc::selection::SelectionState;

use super::theme::{TextPalette, ViewportPalette};
use crate::ViewportApp;

/// Which editor the Properties module shows.
///
/// MIDAS Gen NX keeps **材料 (material)** and **截面 (section)** as separate
/// property dialogs; here they are two panes of the one *Properties* inspector
/// module, so the Menu-Tree leaves *材料特性* / *截面特性* open genuinely
/// different content instead of the same panel.
///
/// This is pure view state (kept in egui memory, never in the project): it
/// records which leaf opened the module, and the panel's own two-tab switch
/// lets the user flip between the panes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PropertiesPane {
    /// The material editor / library.
    Material,
    /// The cross-section builder (the module's original, default body).
    #[default]
    Section,
}

impl PropertiesPane {
    /// Both panes in switch order.
    pub const ALL: [PropertiesPane; 2] = [PropertiesPane::Material, PropertiesPane::Section];

    /// Localised pane label.
    pub fn label(self, lang: Lang) -> &'static str {
        match (self, lang) {
            (PropertiesPane::Material, Lang::Zh) => "材料",
            (PropertiesPane::Material, Lang::En) => "Material",
            (PropertiesPane::Section, Lang::Zh) => "截面",
            (PropertiesPane::Section, Lang::En) => "Section",
        }
    }
}

/// egui-memory key for the active Properties pane.
const PANE_KEY: &str = "section.editor.pane";

/// Read the active Properties pane (view state; defaults to `Section`).
pub fn properties_pane(ctx: &egui::Context) -> PropertiesPane {
    ctx.data(|d| d.get_temp(egui::Id::new(PANE_KEY)))
        .unwrap_or_default()
}

/// Select the active Properties pane (view state only).
pub fn set_properties_pane(ctx: &egui::Context, pane: PropertiesPane) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(PANE_KEY), pane));
}

/// Persistent Section-module state (shape definition + cached results).
#[derive(Default)]
pub struct SectionEditorState {
    /// Current definition being edited.
    pub def: SectionDef,
    /// Cached fast geometry.
    geometry: Option<GeometryCache>,
    /// Error from the last geometry computation, if any.
    geometry_error: Option<String>,
    /// Cached torsion result and the definition it belongs to.
    torsion: Option<TorsionProperties>,
    torsion_for: Option<SectionDef>,
    /// Error from the last torsion computation, if any.
    torsion_error: Option<String>,
    /// Last geometry error pushed to the message log (avoids spamming).
    reported_error: Option<String>,
    /// A background torsion FEM solve currently in flight, if any.
    pending: Option<TorsionPending>,
    /// Monotonic tag identifying the active solve; stale results are dropped.
    torsion_generation: u64,
    /// Profile database root resolution, loaded lazily on first use.
    pub db: Option<SectionDb>,
    /// Whether the database has been attempted (avoids repeated warnings).
    db_attempted: bool,
    /// Actionable error when the database root could not be resolved.
    db_error: Option<String>,
    /// Family currently shown in the browser.
    db_family: Option<String>,
    /// Search filter for the profile list.
    db_query: String,
    /// Profile picked in the browser (previewed in the property table).
    db_selected: Option<String>,
    /// Last bind result: exactly what was applied and what was unavailable.
    db_bind_report: Option<String>,
    /// Material-library category filter (None = all).
    mat_cat: Option<viewport_poc::materials::MaterialCategory>,
    /// Staging buffer for a new user material's name.
    mat_new_name: String,
}

/// Result sent back from a background torsion worker.
type TorsionReply = (u64, SectionDef, Result<TorsionProperties, String>);

/// Handles for one in-flight background torsion solve.
struct TorsionPending {
    /// Definition the job is solving (used to detect stale results).
    def: SectionDef,
    /// Channel the worker reports on.
    rx: Receiver<TorsionReply>,
}

/// Cached geometry + preview outline for one definition.
struct GeometryCache {
    for_def: SectionDef,
    loops: Vec<Vec<[f64; 2]>>,
    min: [f64; 2],
    max: [f64; 2],
    props: GeometryProperties,
}

impl SectionEditorState {
    /// Discard cached torsion results (called when the definition changes).
    fn invalidate_torsion(&mut self) {
        if self.torsion_for.as_ref() != Some(&self.def) {
            self.torsion = None;
            self.torsion_for = None;
            self.torsion_error = None;
        }
        // A solve in flight for a now-superseded definition is stale: drop the
        // receiver and bump the generation so its result can never be applied.
        if self.pending.as_ref().is_some_and(|p| p.def != self.def) {
            self.pending = None;
            self.torsion_generation += 1;
        }
    }

    /// True while a background torsion solve is in flight.
    pub fn torsion_computing(&self) -> bool {
        self.pending.is_some()
    }

    /// Begin a torsion computation for the current definition.
    ///
    /// Circle/tube use an exact closed form and complete immediately on the
    /// calling thread; every other shape is solved by the crate's warping FEM
    /// on a background thread.  Only one job runs at a time.
    fn start_torsion(&mut self, ctx: egui::Context) {
        if self.pending.is_some() {
            return;
        }
        // Fast analytical path (instant, no thread).
        if self.def.kind.has_analytical_torsion() {
            self.apply_torsion_result(self.def.clone(), self.def.compute_torsion());
            return;
        }
        // FEM: hand off to a worker so the UI stays responsive.
        self.torsion_generation += 1;
        let generation = self.torsion_generation;
        let def = self.def.clone();
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let result = def.compute_torsion();
            // A dropped receiver just means the job was superseded; ignore.
            let _ = tx.send((generation, def, result));
            ctx.request_repaint();
        });
        self.torsion = None;
        self.torsion_for = None;
        self.torsion_error = None;
        self.pending = Some(TorsionPending {
            def: self.def.clone(),
            rx,
        });
    }

    /// Poll the background solve, applying its result if still current.
    ///
    /// Returns a log message when the solve failed (surfaced in the bottom
    /// dock as well as the panel); `None` otherwise.  Results for a definition
    /// that has since changed are silently discarded.
    fn poll_torsion(&mut self) -> Option<AppMessage> {
        let reply: Option<TorsionReply> = {
            let p = self.pending.as_ref()?;
            match p.rx.try_recv() {
                Ok(reply) => Some(reply),
                Err(TryRecvError::Empty) => return None,
                Err(TryRecvError::Disconnected) => None,
            }
        };
        self.pending = None; // the job is finished either way

        let Some((generation, def, result)) = reply else {
            // Worker vanished without reporting a result — surface, never mask.
            let msg = "torsion worker terminated unexpectedly";
            self.torsion = None;
            self.torsion_for = None;
            self.torsion_error = Some(msg.to_string());
            return Some(AppMessage::error(format!("Section torsion: {msg}")));
        };
        if generation != self.torsion_generation || def != self.def {
            return None; // stale result for a superseded definition
        }
        let failed = self.apply_torsion_result(def, result);
        failed.map(|e| AppMessage::error(format!("Section torsion: {e}")))
    }

    /// Store a torsion result (or error) for `def`.
    ///
    /// Returns the error message when the solve failed, for logging.
    fn apply_torsion_result(
        &mut self,
        def: SectionDef,
        result: Result<TorsionProperties, String>,
    ) -> Option<String> {
        match result {
            Ok(t) => {
                self.torsion = Some(t);
                self.torsion_for = Some(def);
                self.torsion_error = None;
                None
            }
            Err(e) => {
                self.torsion = None;
                self.torsion_for = None;
                self.torsion_error = Some(e.clone());
                Some(e)
            }
        }
    }

    /// Recompute the geometry cache if the definition changed.
    fn sync_geometry(&mut self) {
        if self.geometry.as_ref().map(|g| &g.for_def) == Some(&self.def) {
            return;
        }
        match self.def.compute_geometry() {
            Ok((section, props)) => {
                let loops = outline(&section);
                self.geometry = Some(GeometryCache {
                    for_def: self.def.clone(),
                    min: outline_min(&loops),
                    max: outline_max(&loops),
                    loops,
                    props,
                });
                self.geometry_error = None;
            }
            Err(e) => {
                self.geometry = None;
                self.geometry_error = Some(e);
            }
        }
    }

    /// Cached torsion result, only if it matches the current definition.
    fn current_torsion(&self) -> Option<&TorsionProperties> {
        if self.torsion_for.as_ref() == Some(&self.def) {
            self.torsion.as_ref()
        } else {
            None
        }
    }

    /// Replace the definition wholesale (e.g. when a project is opened).
    ///
    /// Clears every cache so the restored definition is recomputed on the next
    /// frame, and discards any in-flight torsion solve for the previous
    /// definition (bumping the generation so its result can never be applied).
    pub fn set_def(&mut self, def: SectionDef) {
        self.def = def;
        self.geometry = None;
        self.geometry_error = None;
        self.torsion = None;
        self.torsion_for = None;
        self.torsion_error = None;
        self.reported_error = None;
        self.pending = None;
        self.torsion_generation += 1;
    }
}

// ── Panel ───────────────────────────────────────────────────────────────

/// Draw the Section module into the inspector panel.
pub fn show_section_module(app: &mut ViewportApp, ui: &mut egui::Ui) {
    // Theme-dependent colours (Phase P7-3): the preview canvas follows the
    // viewport palette and the panel text follows the chrome text palette,
    // so the Section module reads correctly in light mode too.
    let pal = ViewportPalette::for_theme(app.dark_mode);
    let text = TextPalette::for_theme(app.dark_mode);
    let lang = app.lang;

    // ── Pane switch: 材料 / 截面 ─────────────────────────────────────────
    // The Menu-Tree leaves 材料特性 / 截面特性 select one of these panes, and
    // the switch lets the user flip between them without leaving the module.
    let mut pane = properties_pane(ui.ctx());
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 2.0;
        for candidate in PropertiesPane::ALL {
            if ui
                .add(egui::SelectableLabel::new(
                    pane == candidate,
                    candidate.label(lang),
                ))
                .clicked()
            {
                pane = candidate;
            }
        }
    });
    set_properties_pane(ui.ctx(), pane);
    ui.separator();

    match pane {
        // ── Material editor ─────────────────────────────────────────────
        PropertiesPane::Material => {
            ui.heading(PropertiesPane::Material.label(lang));
            material_controls(app, ui);
            refresh_section_cache(app);
        }
        // ── Cross-section builder ───────────────────────────────────────
        PropertiesPane::Section => {
            ui.heading("Section");
            ui.label(
                egui::RichText::new("Cross-section library \u{2014} compute and bind to a member")
                    .color(text.help),
            );
            ui.separator();

            // ── Shape + dimensions ──────────────────────────────────────
            shape_controls(&mut app.section_editor, ui, text);
            refresh_section_cache(app);

            // ── Material ────────────────────────────────────────────────
            // The section carries its own material numbers; the readout is
            // shown here so the resulting E / G stay visible while editing.

            ui.separator();

            // ── Preview ─────────────────────────────────────────────────
            ui.label(egui::RichText::new("Preview").strong());
            match app.section_editor.geometry.as_ref() {
                Some(cache) => draw_preview(ui, cache, pal),
                None => {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            egui::RichText::new("(no valid geometry to preview)").color(text.error),
                        );
                    });
                }
            }

            ui.separator();

            // ── Properties ──────────────────────────────────────────────
            property_table(&mut app.section_editor, ui, text);

            ui.separator();

            // ── Profile database browser ──────────────────────────────────
            show_profile_database(app, ui, text);

            ui.separator();

            // ── Bind to member ──────────────────────────────────────────
            bind_controls(app, ui, text);
        }
    }
}

/// Refresh the fast geometry cache and drain any finished background torsion
/// solve, surfacing geometry errors once (shared by both Properties panes).
fn refresh_section_cache(app: &mut ViewportApp) {
    app.section_editor.invalidate_torsion();
    app.section_editor.sync_geometry();

    if let Some(msg) = app.section_editor.poll_torsion() {
        app.messages.push(msg);
    }

    if let Some(err) = app.section_editor.geometry_error.clone() {
        if app.section_editor.reported_error.as_ref() != Some(&err) {
            app.messages
                .push(AppMessage::error(format!("Section: {err}")));
            app.section_editor.reported_error = Some(err);
        }
    } else {
        app.section_editor.reported_error = None;
    }
}

/// The resolved profile browser.
///
/// A family picker, a designation search and a profile list.  Selecting a
/// profile previews its published properties (SI) and can be written straight
/// into the current section definition (so the builder keeps working from a
/// real, tabulated section) — plus bound to the selected member through the
/// usual Apply button.
pub(crate) fn show_profile_database(app: &mut ViewportApp, ui: &mut egui::Ui, text: TextPalette) {
    // Load on first use, then cache for the session.
    if !app.section_editor.db_attempted {
        app.section_editor.db_attempted = true;
        match sectiondb::default_root() {
            Ok(root) => {
                let db = sectiondb::SectionDb::load(&root);
                if db.is_empty() {
                    app.messages.push(AppMessage::warning(format!(
                        "Profile database at {} contains no readable families: {}",
                        root.display(),
                        db.skipped.join("; ")
                    )));
                } else {
                    app.messages.push(AppMessage::info(format!(
                        "Profile database ({}): {} family(ies), {} profiles.",
                        root.display(),
                        db.families.len(),
                        db.n_profiles()
                    )));
                }
                app.section_editor.db = Some(db);
                app.section_editor.db_error = None;
            }
            Err(err) => {
                // Never a silent empty picker: keep the actionable reason and
                // show it in the panel.
                app.section_editor.db = None;
                app.section_editor.db_error = Some(err.clone());
                app.messages
                    .push(AppMessage::error(format!("Profile database: {err}")));
            }
        }
    }

    if let Some(err) = app.section_editor.db_error.clone() {
        ui.label(
            egui::RichText::new(format!(
                "\u{26a0} Profile database unavailable \u{2014} {err}"
            ))
            .color(text.error),
        );
        return;
    }

    // Snapshot the fields we need so the closure below can borrow app mutably.
    let family = app.section_editor.db_family.clone();
    let query = app.section_editor.db_query.clone();
    let selected = app.section_editor.db_selected.clone();

    let Some(db) = app.section_editor.db.clone() else {
        ui.label(egui::RichText::new("Profile database unavailable.").color(text.error));
        return;
    };

    egui::CollapsingHeader::new(format!(
        "Profile database ({} profiles, {} families)",
        db.n_profiles(),
        db.families.len()
    ))
    .default_open(false)
    .show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label("Family:");
            let shown = family.clone().unwrap_or_else(|| "(all)".to_string());
            egui::ComboBox::from_id_salt("db_family")
                .selected_text(shown)
                .show_ui(ui, |ui| {
                    if ui.selectable_label(family.is_none(), "(all)").clicked() {
                        app.section_editor.db_family = None;
                    }
                    for fam in &db.families {
                        let is_sel = family.as_deref() == Some(fam.name.as_str());
                        if ui.selectable_label(is_sel, &fam.name).clicked() {
                            app.section_editor.db_family = Some(fam.name.clone());
                        }
                    }
                });
            if ui.button("Reload").clicked() {
                app.section_editor.db_attempted = false;
                app.section_editor.db_bind_report = None;
            }
        });

        ui.horizontal(|ui| {
            ui.label("Search:");
            ui.add(
                egui::TextEdit::singleline(&mut app.section_editor.db_query)
                    .hint_text("designation or family")
                    .desired_width(160.0),
            );
        });

        // The visible profile list.
        let mut hits: Vec<&viewport_poc::sectiondb::SectionProfile> = db
            .families
            .iter()
            .filter(|f| family.as_deref().map(|s| s == f.name).unwrap_or(true))
            .flat_map(|f| f.profiles.iter())
            .filter(|p| {
                query.trim().is_empty()
                    || p.name.to_lowercase().contains(&query.trim().to_lowercase())
            })
            .collect();
        hits.truncate(300);
        ui.label(
            egui::RichText::new(format!("{} profile(s)", hits.len()))
                .color(text.help)
                .small(),
        );
        egui::ScrollArea::vertical()
            .max_height(180.0)
            .id_salt("db_profile_list")
            .show(ui, |ui| {
                for p in &hits {
                    let is_sel = selected.as_deref() == Some(p.name.as_str());
                    if ui.selectable_label(is_sel, &p.name).clicked() {
                        app.section_editor.db_selected = Some(p.name.clone());
                        app.section_editor.db_bind_report = None;
                    }
                }
            });

        // Preview of the picked profile.
        let picked = selected
            .as_deref()
            .and_then(|n| hits.iter().find(|p| p.name == n).copied());
        if let Some(p) = picked {
            egui::Grid::new("db_profile_props")
                .num_columns(2)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    ui.strong("A");
                    ui.label(format!("{:.4} cm\u{00b2}", p.area * 1e4));
                    ui.end_row();
                    ui.strong("Ix");
                    ui.label(format!("{:.2} cm\u{2074}", p.ix * 1e8));
                    ui.end_row();
                    ui.strong("Iy");
                    ui.label(format!("{:.2} cm\u{2074}", p.iy * 1e8));
                    ui.end_row();
                    ui.strong("Wx");
                    ui.label(format!("{:.1} cm\u{00b3}", p.wx() * 1e6));
                    ui.end_row();
                    ui.strong("ix");
                    ui.label(format!("{:.2} cm", p.ix_radius() * 100.0));
                    ui.end_row();
                    ui.strong("mass");
                    ui.label(format!("{:.2} kg/m", p.mass));
                    ui.end_row();
                });
            ui.horizontal(|ui| {
                let n_selected = app.selected.member_count();
                let label = if n_selected > 1 {
                    format!("Bind to {n_selected} selected members")
                } else {
                    "Bind to selected member".to_string()
                };
                let response = ui.add_enabled(n_selected > 0, egui::Button::new(label));
                if n_selected == 0 {
                    response
                        .clone()
                        .on_disabled_hover_text("Select one or more members first.");
                }
                if response.clicked() {
                    match bind_profile_to_selection(app, p) {
                        Ok(report) => {
                            app.section_editor.db_bind_report = Some(format!("\u{2713} {report}"));
                            app.messages.push(AppMessage::info(report));
                        }
                        Err(err) => {
                            app.section_editor.db_bind_report =
                                Some(format!("\u{2717} Not applied: {err}"));
                            app.messages
                                .push(AppMessage::error(format!("Profile bind: {err}")));
                        }
                    }
                }
            });
            ui.label(
                egui::RichText::new(
                    "Writes A, Ix (major) \u{2192} Iz and Iy (minor) \u{2192} Iy. \
                     J is not in the database, so the member's existing J is kept; \
                     E / G are kept too (the table carries no material).",
                )
                .color(text.help)
                .small(),
            );
            if let Some(report) = app.section_editor.db_bind_report.as_ref() {
                ui.label(egui::RichText::new(report).color(text.help));
            }
        }
    });
}

/// Bind one database profile to every selected member in **one** undoable
/// edit.
///
/// The table carries `A`, `Ix` (major), `Iy` (minor), `H`, `B`, `W` only.
/// It is bound honestly:
///
/// * `A` → the member's area;
/// * `Ix` → the member's **Iz** (bending about the local z axis);
/// * `Iy` → the member's **Iy** (bending about the local y axis);
/// * `E`, `G` and `J` are **kept** from the member — the database has no
///   material and no torsion constant, and inventing either would be wrong;
/// * a missing / zero `Ix` or `Iy` leaves the member's value untouched and is
///   named in the returned report;
/// * `H`, `B`, `W` are catalogue metadata, not frame-section properties.
///
/// The whole selection is written through a single cloned model and one
/// [`ViewportApp::commit_edit`], so one undo restores every member.
fn bind_profile_to_selection(
    app: &mut ViewportApp,
    profile: &SectionProfile,
) -> Result<String, String> {
    let members: Vec<MemberId> = app.selected.members().to_vec();
    if members.is_empty() {
        return Err("select one or more members first".to_string());
    }
    let model = app
        .project
        .model
        .as_ref()
        .ok_or_else(|| "no model is loaded".to_string())?;
    let mut candidate = model.clone();

    let mut unavailable: Vec<&'static str> = Vec::new();
    if !(profile.ix.is_finite() && profile.ix > 0.0) {
        unavailable.push("Ix (Iz kept)");
    }
    if !(profile.iy.is_finite() && profile.iy > 0.0) {
        unavailable.push("Iy (kept)");
    }

    for id in &members {
        let section = model
            .member_section(*id)
            .ok_or_else(|| format!("member M{} no longer exists", id.0))?;
        let area = if profile.area.is_finite() && profile.area > 0.0 {
            profile.area
        } else {
            section.area()
        };
        let iy = if profile.iy.is_finite() && profile.iy > 0.0 {
            profile.iy
        } else {
            section.iy()
        };
        let iz = if profile.ix.is_finite() && profile.ix > 0.0 {
            profile.ix
        } else {
            section.iz()
        };
        candidate
            .set_member_section(*id, section.E(), section.G(), area, iy, iz, section.j())
            .map_err(|e| e.message())?;
    }

    let changed = candidate.revision() != model.revision();
    if changed {
        app.commit_edit(candidate, format!("Bind profile {}", profile.name));
    }

    let mut report = format!(
        "{} \u{2192} {} member(s): A = {:.4} cm\u{00b2}, Iz (major, from Ix) = {:.2} cm\u{2074}, \
         Iy (minor) = {:.2} cm\u{2074}. Kept: E, G, J (J is not in the database).",
        profile.name,
        members.len(),
        profile.area * 1e4,
        profile.ix * 1e8,
        profile.iy * 1e8,
    );
    if !unavailable.is_empty() {
        report.push_str(&format!(
            " Unavailable in this record, existing value kept: {}.",
            unavailable.join(", ")
        ));
    }
    report.push_str(" Not frame-section properties: H, B, W.");
    if !changed {
        report.push_str(" (No change \u{2014} the selection already had these values.)");
    }
    Ok(report)
}

fn shape_controls(state: &mut SectionEditorState, ui: &mut egui::Ui, text: TextPalette) {
    egui::CollapsingHeader::new("Shape")
        .default_open(true)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Type:");
                let before = state.def.kind;
                egui::ComboBox::from_id_salt("section_kind")
                    .selected_text(before.label())
                    .show_ui(ui, |ui| {
                        for kind in SectionKind::ALL {
                            ui.selectable_value(&mut state.def.kind, kind, kind.label());
                        }
                    });
                if state.def.kind != before {
                    // Reset dimensions to the new shape's defaults.
                    state.def.params = state.def.kind.default_params();
                }
            });

            ui.label(format!("Designation: {}", state.def.designation()));
            ui.add_space(4.0);

            let p = &mut state.def.params;
            ui.horizontal_wrapped(|ui| match state.def.kind {
                SectionKind::Rectangle | SectionKind::Triangle => {
                    dim(ui, "Width", &mut p.width);
                    dim(ui, "Height", &mut p.height);
                }
                SectionKind::Circle => {
                    dim(ui, "Diameter", &mut p.diameter);
                }
                SectionKind::Tube => {
                    dim(ui, "Diameter", &mut p.diameter);
                    dim(ui, "Wall t", &mut p.thickness);
                }
                SectionKind::Box => {
                    dim(ui, "Width", &mut p.width);
                    dim(ui, "Height", &mut p.height);
                    dim(ui, "Wall t", &mut p.thickness);
                }
                SectionKind::IBeam => {
                    dim(ui, "Depth h", &mut p.height);
                    dim(ui, "Flange b", &mut p.width);
                    dim(ui, "Web tw", &mut p.web_thickness);
                    dim(ui, "Flange tf", &mut p.thickness);
                    dim(ui, "Root r", &mut p.radius);
                }
            });
            ui.label(
                egui::RichText::new("Dimensions in mm; properties in SI (m², m⁴).")
                    .color(text.help),
            );
        });
}

/// One labelled dimension field (mm).
fn dim(ui: &mut egui::Ui, label: &str, value: &mut f64) {
    ui.label(format!("{label}:"));
    ui.add(
        egui::DragValue::new(value)
            .speed(1.0)
            .range(0.0..=100_000.0)
            .suffix(" mm"),
    );
}

fn material_controls(app: &mut ViewportApp, ui: &mut egui::Ui) {
    material_preset_controls(&mut app.section_editor, ui);
    show_material_library(app, ui);
}

fn material_preset_controls(state: &mut SectionEditorState, ui: &mut egui::Ui) {
    egui::CollapsingHeader::new("Material")
        .default_open(true)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Preset:");
                let before = state.def.material.preset;
                egui::ComboBox::from_id_salt("section_material")
                    .selected_text(before.label())
                    .show_ui(ui, |ui| {
                        for preset in MaterialPreset::ALL {
                            ui.selectable_value(
                                &mut state.def.material.preset,
                                preset,
                                preset.label(),
                            );
                        }
                    });
                if state.def.material.preset != before
                    && state.def.material.preset != MaterialPreset::Custom
                {
                    // Adopt the preset's numbers into the custom slots so a
                    // later switch to Custom starts from sensible values.
                    let m = SectionMaterial {
                        preset: state.def.material.preset,
                        ..state.def.material
                    }
                    .material();
                    state.def.material.custom_e = m.youngs_modulus;
                    state.def.material.custom_nu = m.poissons_ratio;
                    state.def.material.custom_density = m.density;
                }
            });

            if state.def.material.preset == MaterialPreset::Custom {
                ui.horizontal(|ui| {
                    ui.label("E:");
                    ui.add(
                        egui::DragValue::new(&mut state.def.material.custom_e)
                            .speed(1e8)
                            .range(1.0..=1e13)
                            .custom_formatter(|v, _| format!("{:.3} GPa", v * 1e-9)),
                    );
                    ui.label("ν:");
                    ui.add(
                        egui::DragValue::new(&mut state.def.material.custom_nu)
                            .speed(0.01)
                            .range(-0.99..=0.49)
                            .fixed_decimals(3),
                    );
                });
                ui.horizontal(|ui| {
                    ui.label("ρ:");
                    ui.add(
                        egui::DragValue::new(&mut state.def.material.custom_density)
                            .speed(10.0)
                            .range(0.0..=30000.0)
                            .custom_formatter(|v, _| format!("{:.0} kg/m³", v)),
                    );
                });
            }

            let props = state.geometry.as_ref().map(|g| &g.props);
            let (e, g, nu) = match props {
                Some(p) => (p.youngs_modulus, p.shear_modulus, p.poissons_ratio),
                None => {
                    let m = state.def.material.material();
                    (m.youngs_modulus, m.shear_modulus, m.poissons_ratio)
                }
            };
            ui.label(format!("E = {:.3} GPa", e * 1e-9));
            ui.label(format!("G = {:.3} GPa", g * 1e-9));
            ui.label(format!("ν = {nu:.3}"));
        });
}

/// The material-library browser: pick a catalogue entry to load into the
/// section's custom slots, and save / delete user-defined materials.
///
/// Built-ins come from [`viewport_poc::materials`] (GB and EN steel, GB
/// concrete, aluminium, …); user entries are persisted in the settings file.
fn show_material_library(app: &mut ViewportApp, ui: &mut egui::Ui) {
    use viewport_poc::materials::{LibraryMaterial, MaterialCategory};

    let n_user = app.materials.user.len();
    egui::CollapsingHeader::new(format!("Material library ({n_user} user)"))
        .default_open(false)
        .show(ui, |ui| {
            // Category filter.
            ui.horizontal(|ui| {
                ui.label("Category:");
                let shown = app
                    .section_editor
                    .mat_cat
                    .map(|c| c.label().to_string())
                    .unwrap_or_else(|| "(all)".to_string());
                egui::ComboBox::from_id_salt("mat_lib_cat")
                    .selected_text(shown)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(app.section_editor.mat_cat.is_none(), "(all)")
                            .clicked()
                        {
                            app.section_editor.mat_cat = None;
                        }
                        for cat in MaterialCategory::ALL {
                            let sel = app.section_editor.mat_cat == Some(cat);
                            if ui.selectable_label(sel, cat.label()).clicked() {
                                app.section_editor.mat_cat = Some(cat);
                            }
                        }
                    });
            });

            // Snapshot so the list can be drawn without borrowing `app`.
            let filter = app.section_editor.mat_cat;
            let entries: Vec<LibraryMaterial> = app
                .materials
                .all()
                .into_iter()
                .filter(|m| filter.map(|c| c == m.category).unwrap_or(true))
                .collect();

            egui::ScrollArea::vertical()
                .max_height(160.0)
                .id_salt("material_lib_list")
                .show(ui, |ui| {
                    for m in &entries {
                        ui.horizontal(|ui| {
                            let label = format!(
                                "{}  (E={:.1} GPa, ρ={:.0})",
                                m.name,
                                m.e * 1e-9,
                                m.density
                            );
                            if ui.button(&label).clicked() {
                                // Load into the section's custom slots.
                                app.section_editor.def.material.preset = MaterialPreset::Custom;
                                app.section_editor.def.material.custom_e = m.e;
                                app.section_editor.def.material.custom_nu = m.nu;
                                app.section_editor.def.material.custom_density = m.density;
                            }
                            if m.category == MaterialCategory::UserDefined
                                && ui.small_button("\u{2715}").clicked()
                            {
                                app.materials.remove(&m.name);
                                app.persist_materials();
                            }
                        });
                    }
                });

            ui.separator();
            ui.label(
                egui::RichText::new("Save the current custom material as a user entry:")
                    .color(TextPalette::for_theme(app.dark_mode).help),
            );
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut app.section_editor.mat_new_name)
                        .hint_text("name")
                        .desired_width(140.0),
                );
                let name = app.section_editor.mat_new_name.trim().to_string();
                let can_save = !name.is_empty();
                if ui
                    .add_enabled(can_save, egui::Button::new("Save"))
                    .clicked()
                {
                    let mat = app.section_editor.def.material;
                    let entry = LibraryMaterial::new(
                        name.clone(),
                        MaterialCategory::UserDefined,
                        mat.custom_e,
                        mat.custom_nu,
                        mat.custom_density,
                        0.0,
                    );
                    if entry.is_valid() {
                        app.materials.add(entry);
                        app.persist_materials();
                        app.section_editor.mat_new_name.clear();
                        app.messages
                            .push(AppMessage::info(format!("Material '{name}' saved.")));
                    } else {
                        app.messages.push(AppMessage::error(format!(
                            "Material '{name}' has invalid E / ν / ρ and was not saved."
                        )));
                    }
                }
            });
        });
}

fn property_table(state: &mut SectionEditorState, ui: &mut egui::Ui, text: TextPalette) {
    ui.label(egui::RichText::new("Properties").strong());

    if let Some(err) = state.geometry_error.clone() {
        ui.label(egui::RichText::new(format!("\u{26a0} {err}")).color(text.error));
        return;
    }
    let Some(cache) = state.geometry.as_ref() else {
        return;
    };
    let p = cache.props;

    egui::Grid::new("section_props_grid")
        .num_columns(3)
        .spacing([10.0, 3.0])
        .striped(true)
        .show(ui, |ui| {
            ui.strong("Property");
            ui.strong("SI");
            ui.strong("Other");
            ui.end_row();

            row(
                ui,
                "A",
                format!("{:.6e} m²", p.area),
                format!("{:.1} mm²", p.area * 1e6),
            );
            row(
                ui,
                "Iy (local y)",
                format!("{:.6e} m⁴", p.iy),
                format!("{:.1} mm⁴", p.iy * 1e12),
            );
            row(
                ui,
                "Iz (local z)",
                format!("{:.6e} m⁴", p.iz),
                format!("{:.1} mm⁴", p.iz * 1e12),
            );
            row(ui, "Ixy", format!("{:.6e} m⁴", p.ixy), String::new());
            row(
                ui,
                "I11 (major)",
                format!("{:.6e} m⁴", p.i11),
                String::new(),
            );
            row(
                ui,
                "I22 (minor)",
                format!("{:.6e} m⁴", p.i22),
                String::new(),
            );
            row(
                ui,
                "φ",
                format!("{:.4} rad", p.phi),
                format!("{:.3}°", p.phi.to_degrees()),
            );
            row(
                ui,
                "Centroid",
                format!("({:.4e}, {:.4e}) m", p.cx, p.cy),
                format!("({:.2}, {:.2}) mm", p.cx * 1e3, p.cy * 1e3),
            );
            row(ui, "E·A", format!("{:.4e} N", p.ea), String::new());
            row(ui, "E·Iy", format!("{:.4e} N·m²", p.eiy), String::new());
            row(ui, "E·Iz", format!("{:.4e} N·m²", p.eiz), String::new());
        });

    // Torsion (J): closed-form for circles/tubes, background FEM otherwise.
    ui.add_space(4.0);
    let computing = state.torsion_computing();
    if computing {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(egui::RichText::new("Computing torsion (J)\u{2026}").color(text.help));
        });
    } else {
        match state.current_torsion().copied() {
            Some(t) => {
                egui::Grid::new("section_torsion_grid")
                    .num_columns(3)
                    .spacing([10.0, 3.0])
                    .striped(true)
                    .show(ui, |ui| {
                        row(
                            ui,
                            "J (torsion)",
                            format!("{:.6e} m⁴", t.j),
                            format!("{:.1} mm⁴", t.j * 1e12),
                        );
                        row(
                            ui,
                            "Iw (warping)",
                            format!("{:.6e} m⁶", t.iw),
                            String::new(),
                        );
                        row(ui, "G·J", format!("{:.4e} N·m²", t.gj), String::new());
                    });
            }
            None => {
                ui.label(egui::RichText::new("J (torsion): not computed").color(text.stale));
            }
        }
        if let Some(err) = state.torsion_error.clone() {
            ui.label(egui::RichText::new(format!("\u{26a0} {err}")).color(text.error));
        }
    }

    let has_result = state.current_torsion().is_some();
    let label = if computing {
        "Computing\u{2026}"
    } else if has_result {
        "Recompute torsion (J)"
    } else {
        "Compute torsion (J)"
    };
    let enabled = !computing && state.geometry.is_some();
    if ui.add_enabled(enabled, egui::Button::new(label)).clicked() {
        let ctx = ui.ctx().clone();
        state.start_torsion(ctx);
    }
    if !computing {
        let note = if state.def.kind.has_analytical_torsion() {
            "Closed-form J \u{2014} computed instantly (no FEM)."
        } else {
            "Solved by the warping FEM in the background; the UI stays responsive."
        };
        ui.label(egui::RichText::new(note).color(text.help));
    }
}

fn row(ui: &mut egui::Ui, name: &str, si: String, other: String) {
    ui.label(name);
    ui.monospace(si);
    ui.monospace(other);
    ui.end_row();
}

// ── Binding ─────────────────────────────────────────────────────────────

fn bind_controls(app: &mut ViewportApp, ui: &mut egui::Ui, text: TextPalette) {
    ui.label(egui::RichText::new("Bind to member").strong());

    let Some(props) = app.section_editor.geometry.as_ref().map(|g| g.props) else {
        ui.label(egui::RichText::new("(fix the geometry error first)").color(text.error));
        return;
    };
    let torsion = app.section_editor.current_torsion().copied();

    let target = match app.selection {
        SelectionState::Member(id) => Some(id),
        _ => None,
    };

    let ready = target.is_some() && torsion.is_some();
    let response = ui.add_enabled(ready, egui::Button::new("Apply to selected member"));

    if target.is_none() {
        response
            .clone()
            .on_disabled_hover_text("Select a member in the viewport or tree first.");
    } else if torsion.is_none() {
        response.clone().on_disabled_hover_text(
            "Press \u{201c}Compute torsion (J)\u{201d} first \u{2014} the member needs a positive J.",
        );
    }

    if let (true, Some(id), Some(t)) = (response.clicked(), target, torsion) {
        apply_to_member(app, id, &props, t.j);
    }

    ui.label(
        egui::RichText::new(
            "Writes E, G, A, Iy, Iz, J into the member's section (visible/tweakable on the Model tab).",
        )
        .color(text.help),
    );
}

/// Fill the member edit buffer with the computed values and apply it.
///
/// Reuses the existing member-edit flow ([`ViewportApp::apply_member_edit`])
/// so there is a single write path to the model.
fn apply_to_member(app: &mut ViewportApp, id: MemberId, props: &GeometryProperties, j: f64) {
    app.sync_member_edit_buffer(id);
    app.member_edit.e = props.youngs_modulus;
    app.member_edit.g = props.shear_modulus;
    app.member_edit.area = props.area;
    app.member_edit.iy = props.iy;
    app.member_edit.iz = props.iz;
    app.member_edit.j = j;
    app.apply_member_edit(id);
}

// ── Preview painting ────────────────────────────────────────────────────

/// Paint the 2-D section preview.
///
/// The preview canvas uses the active theme's [`ViewportPalette`] (the same
/// background / member / node colours as the 3-D viewport), so it no longer
/// stays dark-tuned in light mode (Phase P7-3).
fn draw_preview(ui: &mut egui::Ui, cache: &GeometryCache, pal: ViewportPalette) {
    let width = ui.available_width().clamp(120.0, 320.0);
    let (rect, _resp) = ui.allocate_exact_size(egui::vec2(width, 200.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 3.0, pal.bg);

    let span_x = (cache.max[0] - cache.min[0]).max(1e-9);
    let span_y = (cache.max[1] - cache.min[1]).max(1e-9);
    let scale = (rect.width() * 0.85 / span_x as f32).min(rect.height() * 0.85 / span_y as f32);
    let cx = (cache.min[0] + cache.max[0]) / 2.0;
    let cy = (cache.min[1] + cache.max[1]) / 2.0;
    let center = rect.center();

    let to_screen = |p: [f64; 2]| -> egui::Pos2 {
        egui::pos2(
            center.x + (p[0] - cx) as f32 * scale,
            center.y - (p[1] - cy) as f32 * scale,
        )
    };

    for (i, loop_pts) in cache.loops.iter().enumerate() {
        if loop_pts.len() < 2 {
            continue;
        }
        let pts: Vec<egui::Pos2> = loop_pts.iter().map(|p| to_screen(*p)).collect();
        let color = if i == 0 { pal.member } else { pal.help };
        painter.add(egui::Shape::closed_line(
            pts,
            egui::Stroke::new(1.5_f32, color),
        ));
    }

    // Centroid crosshair.
    let c = to_screen([cache.props.cx, cache.props.cy]);
    let stroke = egui::Stroke::new(1.0_f32, pal.node);
    painter.line_segment(
        [egui::pos2(c.x - 4.0, c.y), egui::pos2(c.x + 4.0, c.y)],
        stroke,
    );
    painter.line_segment(
        [egui::pos2(c.x, c.y - 4.0), egui::pos2(c.x, c.y + 4.0)],
        stroke,
    );
}

fn outline_min(loops: &[Vec<[f64; 2]>]) -> [f64; 2] {
    let mut m = [f64::INFINITY; 2];
    for lp in loops {
        for p in lp {
            m[0] = m[0].min(p[0]);
            m[1] = m[1].min(p[1]);
        }
    }
    if m[0].is_finite() { m } else { [0.0, 0.0] }
}

fn outline_max(loops: &[Vec<[f64; 2]>]) -> [f64; 2] {
    let mut m = [f64::NEG_INFINITY; 2];
    for lp in loops {
        for p in lp {
            m[0] = m[0].max(p[0]);
            m[1] = m[1].max(p[1]);
        }
    }
    if m[0].is_finite() { m } else { [0.0, 0.0] }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;

    fn app_with_member() -> (ViewportApp, MemberId) {
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        let id = m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app.select_only(SelectionState::Member(id));
        (app, id)
    }

    fn profile(ix_cm4: f64, iy_cm4: f64) -> SectionProfile {
        SectionProfile {
            family: "test".to_string(),
            name: "TEST148X100".to_string(),
            // Catalogue units: A cm², I cm⁴.
            area: 26.35e-4,
            ix: ix_cm4 * 1e-8,
            iy: iy_cm4 * 1e-8,
            height: 148.0,
            width: 100.0,
            mass: 20.7,
        }
    }

    /// The bind changes the model in one undoable step: A / Iz (major) /
    /// Iy (minor) are written, while E, G and J are kept; undo restores all.
    #[test]
    fn binding_a_db_profile_changes_the_model_and_undo_restores_it() {
        let (mut app, id) = app_with_member();
        let before = {
            let s = app
                .project
                .model
                .as_ref()
                .unwrap()
                .member_section(id)
                .unwrap();
            (s.E(), s.G(), s.area(), s.iy(), s.iz(), s.j())
        };
        let revision = app.project.model.as_ref().unwrap().revision();

        let p = profile(995.3, 150.3);
        let report = bind_profile_to_selection(&mut app, &p).expect("bind succeeds");

        {
            let s = app
                .project
                .model
                .as_ref()
                .unwrap()
                .member_section(id)
                .unwrap();
            assert!((s.area() - p.area).abs() < 1e-15);
            assert!((s.iz() - p.ix).abs() < 1e-18, "Ix (major) -> Iz");
            assert!((s.iy() - p.iy).abs() < 1e-18, "Iy (minor) -> Iy");
            // Missing from the database: never fabricated.
            assert_eq!(s.E(), before.0);
            assert_eq!(s.G(), before.1);
            assert_eq!(s.j(), before.5);
        }
        assert!(
            app.project.model.as_ref().unwrap().revision() > revision,
            "one engineering edit"
        );
        // Exactly what happened is reported.
        assert!(report.contains("A ="), "{report}");
        assert!(report.contains("Iz") && report.contains("Iy"), "{report}");
        assert!(report.contains("J is not in the database"), "{report}");

        // One undo restores the old section.
        app.do_undo();
        let s = app
            .project
            .model
            .as_ref()
            .unwrap()
            .member_section(id)
            .unwrap();
        assert_eq!((s.E(), s.G(), s.area(), s.iy(), s.iz(), s.j()), before);
    }

    /// A record without Iy keeps the member's existing value and says so; J is
    /// always reported as unavailable.
    #[test]
    fn binding_reports_missing_properties_instead_of_fabricating_them() {
        let (mut app, id) = app_with_member();
        let old_iy = app
            .project
            .model
            .as_ref()
            .unwrap()
            .member_section(id)
            .unwrap()
            .iy();

        let p = profile(995.3, 0.0);
        let report = bind_profile_to_selection(&mut app, &p).expect("bind succeeds");
        let s = app
            .project
            .model
            .as_ref()
            .unwrap()
            .member_section(id)
            .unwrap();
        assert!(
            (s.iy() - old_iy).abs() < 1e-18,
            "a missing Iy must not overwrite the member's value"
        );
        assert!(report.contains("Iy"), "{report}");
        assert!(
            report.contains("J is not in the database") && report.contains("Unavailable"),
            "{report}"
        );
    }

    /// No member selected → a clear error, and the model is untouched.
    #[test]
    fn binding_without_a_member_is_refused() {
        let (mut app, _id) = app_with_member();
        app.clear_selection();
        let before = app.project.model.as_ref().unwrap().fingerprint();
        let err = bind_profile_to_selection(&mut app, &profile(995.3, 150.3)).unwrap_err();
        assert!(err.contains("member"), "{err}");
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            before,
            "a refused bind must not edit the model"
        );
    }
}
