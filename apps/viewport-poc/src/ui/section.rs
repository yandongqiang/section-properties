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
use structural_model::{MaterialId, SectionId};

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{MemberId, validate_section_properties};
use viewport_poc::i18n::Lang;
use viewport_poc::section_def::{
    GeometryProperties, MaterialPreset, SectionDef, SectionKind, SectionMaterial,
    TorsionProperties, outline,
};
use viewport_poc::sectiondb::{self, SectionDb, SectionProfile};
use viewport_poc::selection::SelectionState;

use super::theme::{self, TextPalette, ViewportPalette};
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
    /// In-panel feedback for the last table mutation (success or refusal).
    pub table_feedback: Option<String>,
    /// Whether [`table_feedback`](Self::table_feedback) is an error.
    pub table_feedback_is_error: bool,
    /// Open section-table editor (`None` = closed).
    pub section_table_dialog: Option<SectionTableDialog>,
    /// Open material-table editor (`None` = closed).
    pub material_table_dialog: Option<MaterialTableDialog>,
}

/// Staged state for the section **table entry** editor.
///
/// This is deliberately a small numeric editor, not a second section builder:
/// it edits an existing model-owned `{A, Iy, Iz, J}` record (or creates one
/// from those values).  When the Properties module's shape builder has a
/// computed result, the dialog offers to load it — the builder remains the
/// only place a shape is defined.
pub struct SectionTableDialog {
    /// `None` = create; `Some(id)` = edit that table entry.
    pub id: Option<SectionId>,
    pub name: String,
    pub area: f64,
    pub iy: f64,
    pub iz: f64,
    pub j: f64,
    /// Inline validation / mutation error (never written to the model).
    pub error: Option<String>,
}

/// Staged state for the material **table entry** editor.
///
/// Validation is the existing [`super::dialogs::validate_material`] — this
/// type only holds the fields while the user edits them.
pub struct MaterialTableDialog {
    /// `None` = create; `Some(id)` = edit that table entry.
    pub id: Option<MaterialId>,
    pub name: String,
    pub e: f64,
    pub nu: f64,
    pub rho: f64,
    /// Whether `G` is entered explicitly (otherwise derived from `E`, `ν`).
    pub g_explicit: bool,
    pub g: f64,
    /// Thermal expansion coefficient `α` (1/K).
    pub alpha: f64,
    /// Inline validation / mutation error (never written to the model).
    pub error: Option<String>,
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

    // ── Model-owned property tables ─────────────────────────────────────
    // The pickers in the Model module can only *assign* existing entries.
    // This is the creation / editing surface: it is intentionally compact
    // and stays visible in both panes.
    show_tables(app, ui, text);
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

    // Table editors are top-level windows; draw them from this module so no
    // change is needed to `main.rs`'s frozen per-frame call list.
    show_table_editors(app, ui.ctx());
}

/// One deferred click from the property tables.
///
/// The lists are drawn from snapshots, so the actual mutation happens after
/// the UI closure — keeping every write on the single
/// [`ViewportApp::commit_edit`](crate::ViewportApp) path.
enum TableAction {
    NewSection,
    EditSection(SectionId),
    DuplicateSection(SectionId),
    DeleteSection(SectionId),
    AssignSection(SectionId),
    NewMaterial,
    EditMaterial(MaterialId),
    DuplicateMaterial(MaterialId),
    DeleteMaterial(MaterialId),
    AssignMaterial(MaterialId),
}

/// The compact **project tables** area of the Properties module.
///
/// Sections show `A / Iy / Iz / J`; materials show `E / ν / ρ` (G is derived,
/// or explicit in the editor).  Both lists offer New / Duplicate / Edit /
/// Delete and Assign-to-selection.  Every row action is deferred and applied
/// through one undoable commit; a refused delete surfaces its model error in
/// the panel's feedback line and creates no undo entry.
fn show_tables(app: &mut ViewportApp, ui: &mut egui::Ui, text: TextPalette) {
    let (sections, materials) = match app.project.model.as_ref() {
        Some(model) => (model.sections().to_vec(), model.materials().to_vec()),
        None => {
            ui.label(theme::small("Project tables: no model loaded.").color(text.help));
            return;
        }
    };
    let selected_members = app.selected.members().to_vec();
    let has_selection = !selected_members.is_empty();
    let mut action: Option<TableAction> = None;

    egui::CollapsingHeader::new(format!(
        "Project tables ({} section(s), {} material(s))",
        sections.len(),
        materials.len()
    ))
    .default_open(true)
    .show(ui, |ui| {
        ui.label(
            theme::small(if has_selection {
                format!(
                    "Assign target: {} selected member(s).",
                    selected_members.len()
                )
            } else {
                "Assign target: select one or more members first.".to_string()
            })
            .color(if has_selection { text.help } else { text.stale }),
        );

        // ── Sections ────────────────────────────────────────────────────
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Sections").strong());
            if ui.small_button("New").clicked() {
                action = Some(TableAction::NewSection);
            }
        });
        if sections.is_empty() {
            ui.label(theme::small("(no section entries yet)").color(text.help));
        } else {
            egui::Grid::new("project_section_table")
                .num_columns(6)
                .spacing([8.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for header in [
                        "Name",
                        "A (m\u{00b2})",
                        "Iy (m\u{2074})",
                        "Iz (m\u{2074})",
                        "J (m\u{2074})",
                        "",
                    ] {
                        ui.label(theme::small(header).strong());
                    }
                    ui.end_row();

                    for entry in &sections {
                        ui.label(format!("S{} {}", entry.id.0, entry.name));
                        ui.label(theme::small(format!("{:.3e}", entry.area)));
                        ui.label(theme::small(format!("{:.3e}", entry.iy)));
                        ui.label(theme::small(format!("{:.3e}", entry.iz)));
                        ui.label(theme::small(format!("{:.3e}", entry.j)));
                        ui.horizontal(|ui| {
                            if ui.small_button("Edit").clicked() {
                                action = Some(TableAction::EditSection(entry.id));
                            }
                            if ui.small_button("Dup").on_hover_text("Duplicate").clicked() {
                                action = Some(TableAction::DuplicateSection(entry.id));
                            }
                            if ui.small_button("Del").clicked() {
                                action = Some(TableAction::DeleteSection(entry.id));
                            }
                            let assign =
                                ui.add_enabled(has_selection, egui::Button::new("Assign").small());
                            if has_selection {
                                assign.clone().on_hover_text("Assign to selected members");
                            } else {
                                assign.clone().on_disabled_hover_text(
                                    "Assign to selected members \u{2014} select one or more first.",
                                );
                            }
                            if assign.clicked() {
                                action = Some(TableAction::AssignSection(entry.id));
                            }
                        });
                        ui.end_row();
                    }
                });
        }

        ui.separator();

        // ── Materials ───────────────────────────────────────────────────
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Materials").strong());
            if ui.small_button("New").clicked() {
                action = Some(TableAction::NewMaterial);
            }
        });
        if materials.is_empty() {
            ui.label(theme::small("(no material entries yet)").color(text.help));
        } else {
            egui::Grid::new("project_material_table")
                .num_columns(5)
                .spacing([8.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for header in ["Name", "E (GPa)", "\u{03bd}", "\u{03c1} (kg/m\u{00b3})", ""] {
                        ui.label(theme::small(header).strong());
                    }
                    ui.end_row();

                    for entry in &materials {
                        let nu = poisson_from(entry.e, entry.g);
                        let row = ui.label(format!("Mat{} {}", entry.id.0, entry.name));
                        row.on_hover_text(format!("G = {:.3} GPa", entry.g * 1e-9));
                        ui.label(theme::small(format!("{:.1}", entry.e * 1e-9)));
                        ui.label(theme::small(format!("{nu:.3}")));
                        ui.label(theme::small(format!("{:.0}", entry.rho)));
                        ui.horizontal(|ui| {
                            if ui.small_button("Edit").clicked() {
                                action = Some(TableAction::EditMaterial(entry.id));
                            }
                            if ui.small_button("Dup").on_hover_text("Duplicate").clicked() {
                                action = Some(TableAction::DuplicateMaterial(entry.id));
                            }
                            if ui.small_button("Del").clicked() {
                                action = Some(TableAction::DeleteMaterial(entry.id));
                            }
                            let assign =
                                ui.add_enabled(has_selection, egui::Button::new("Assign").small());
                            if has_selection {
                                assign.clone().on_hover_text("Assign to selected members");
                            } else {
                                assign.clone().on_disabled_hover_text(
                                    "Assign to selected members \u{2014} select one or more first.",
                                );
                            }
                            if assign.clicked() {
                                action = Some(TableAction::AssignMaterial(entry.id));
                            }
                        });
                        ui.end_row();
                    }
                });
        }
    });

    // Feedback is outside the collapsible body so a refusal stays visible
    // even if the user collapses the tables.
    if let Some(message) = app.section_editor.table_feedback.clone() {
        let color = if app.section_editor.table_feedback_is_error {
            text.error
        } else {
            text.ok
        };
        ui.label(theme::small(message).color(color));
    }

    if let Some(action) = action {
        apply_table_action(app, action, &selected_members);
    }
}

/// `ν` from an isotropic pair (`E`, `G`) — the same relation the bridge uses.
fn poisson_from(e: f64, g: f64) -> f64 {
    if g > 0.0 {
        e / (2.0 * g) - 1.0
    } else {
        f64::NAN
    }
}

/// A duplicate name that does not collide with an existing entry.
fn copy_name(base: &str, existing: &[String]) -> String {
    let first = format!("{base} copy");
    if !existing.iter().any(|name| name == &first) {
        return first;
    }
    for n in 2.. {
        let candidate = format!("{base} copy {n}");
        if !existing.iter().any(|name| name == &candidate) {
            return candidate;
        }
    }
    unreachable!("an unbounded copy counter always finds a free name")
}

/// Apply one deferred table click through the single commit path.
fn apply_table_action(app: &mut ViewportApp, action: TableAction, members: &[MemberId]) {
    match action {
        TableAction::NewSection => open_section_table_dialog(app, None),
        TableAction::EditSection(id) => open_section_table_dialog(app, Some(id)),
        TableAction::DuplicateSection(id) => {
            let Some(entry) = app
                .project
                .model
                .as_ref()
                .and_then(|model| model.section(id).cloned())
            else {
                set_table_feedback(app, format!("Section S{} not found.", id.0), true);
                return;
            };
            let names: Vec<String> = app
                .project
                .model
                .as_ref()
                .map(|model| model.sections().iter().map(|s| s.name.clone()).collect())
                .unwrap_or_default();
            let name = copy_name(&entry.name, &names);
            match app.create_section_entry(&name, entry.area, entry.iy, entry.iz, entry.j) {
                Ok(new_id) => set_table_feedback(
                    app,
                    format!(
                        "Duplicated S{} as S{} \u{201c}{name}\u{201d}.",
                        id.0, new_id.0
                    ),
                    false,
                ),
                Err(error) => set_table_feedback(app, format!("\u{2717} {error}"), true),
            }
        }
        TableAction::DeleteSection(id) => match app.delete_section_entry(id) {
            Ok(()) => set_table_feedback(app, format!("Deleted section S{}.", id.0), false),
            Err(error) => set_table_feedback(app, format!("\u{2717} {error}"), true),
        },
        TableAction::AssignSection(id) => {
            if members.is_empty() {
                set_table_feedback(app, "Select one or more members first.", true);
                return;
            }
            match app.assign_section_to_members(members, id) {
                Ok(()) => set_table_feedback(
                    app,
                    format!(
                        "Assigned section S{} to {} member(s) in one undo step.",
                        id.0,
                        members.len()
                    ),
                    false,
                ),
                Err(error) => set_table_feedback(app, format!("\u{2717} {error}"), true),
            }
        }
        TableAction::NewMaterial => open_material_table_dialog(app, None),
        TableAction::EditMaterial(id) => open_material_table_dialog(app, Some(id)),
        TableAction::DuplicateMaterial(id) => {
            let Some(entry) = app
                .project
                .model
                .as_ref()
                .and_then(|model| model.material(id).cloned())
            else {
                set_table_feedback(app, format!("Material Mat{} not found.", id.0), true);
                return;
            };
            let names: Vec<String> = app
                .project
                .model
                .as_ref()
                .map(|model| model.materials().iter().map(|m| m.name.clone()).collect())
                .unwrap_or_default();
            let name = copy_name(&entry.name, &names);
            match app.create_material_entry(&name, entry.e, entry.g, entry.rho, entry.alpha) {
                Ok(new_id) => set_table_feedback(
                    app,
                    format!(
                        "Duplicated Mat{} as Mat{} \u{201c}{name}\u{201d}.",
                        id.0, new_id.0
                    ),
                    false,
                ),
                Err(error) => set_table_feedback(app, format!("\u{2717} {error}"), true),
            }
        }
        TableAction::DeleteMaterial(id) => match app.delete_material_entry(id) {
            Ok(()) => set_table_feedback(app, format!("Deleted material Mat{}.", id.0), false),
            Err(error) => set_table_feedback(app, format!("\u{2717} {error}"), true),
        },
        TableAction::AssignMaterial(id) => {
            if members.is_empty() {
                set_table_feedback(app, "Select one or more members first.", true);
                return;
            }
            match app.assign_material_to_members(members, id) {
                Ok(()) => set_table_feedback(
                    app,
                    format!(
                        "Assigned material Mat{} to {} member(s) in one undo step.",
                        id.0,
                        members.len()
                    ),
                    false,
                ),
                Err(error) => set_table_feedback(app, format!("\u{2717} {error}"), true),
            }
        }
    }
}

fn set_table_feedback(app: &mut ViewportApp, message: impl Into<String>, error: bool) {
    app.section_editor.table_feedback = Some(message.into());
    app.section_editor.table_feedback_is_error = error;
}

/// Open the section table editor (create when `id` is `None`).
fn open_section_table_dialog(app: &mut ViewportApp, id: Option<SectionId>) {
    let (name, area, iy, iz, j) = match id {
        Some(id) => match app
            .project
            .model
            .as_ref()
            .and_then(|model| model.section(id))
        {
            Some(entry) => (entry.name.clone(), entry.area, entry.iy, entry.iz, entry.j),
            None => {
                set_table_feedback(app, format!("Section S{} not found.", id.0), true);
                return;
            }
        },
        None => {
            // Start from the shape builder's computed values when available —
            // the builder remains the single shape-definition surface.
            let (area, iy, iz) = app
                .section_editor
                .geometry
                .as_ref()
                .map(|g| (g.props.area, g.props.iy, g.props.iz))
                .unwrap_or((1e-3, 2e-6, 1e-6));
            let j = app
                .section_editor
                .current_torsion()
                .map(|t| t.j)
                .unwrap_or(3e-6);
            let next = app
                .project
                .model
                .as_ref()
                .map(|model| model.next_section_id())
                .unwrap_or(1);
            // The name is the entry's only record of the shape: the design
            // adapter reads the definition back from it.  So a builder-backed
            // entry is named by the builder's designation (e.g. "IPE300" or
            // "RECT 100×200"), which round-trips; the placeholder name is kept
            // only when the builder has no valid geometry yet.
            let name = if app.section_editor.geometry.is_some() {
                app.section_editor.def.designation()
            } else {
                format!("Section {next}")
            };
            (name, area, iy, iz, j)
        }
    };
    app.section_editor.section_table_dialog = Some(SectionTableDialog {
        id,
        name,
        area,
        iy,
        iz,
        j,
        error: None,
    });
}

/// Open the material table editor (create when `id` is `None`).
fn open_material_table_dialog(app: &mut ViewportApp, id: Option<MaterialId>) {
    let (name, e, nu, rho, g, alpha) = match id {
        Some(id) => match app
            .project
            .model
            .as_ref()
            .and_then(|model| model.material(id))
        {
            Some(entry) => (
                entry.name.clone(),
                entry.e,
                poisson_from(entry.e, entry.g),
                entry.rho,
                entry.g,
                entry.alpha,
            ),
            None => {
                set_table_feedback(app, format!("Material Mat{} not found.", id.0), true);
                return;
            }
        },
        None => {
            let next = app
                .project
                .model
                .as_ref()
                .map(|model| model.next_material_id())
                .unwrap_or(1);
            let e = app.section_editor.def.material.material().youngs_modulus;
            let nu = app.section_editor.def.material.material().poissons_ratio;
            let rho = app.section_editor.def.material.material().density;
            (
                format!("Material {next}"),
                e,
                nu,
                rho,
                super::dialogs::derive_shear(e, nu),
                0.0,
            )
        }
    };
    app.section_editor.material_table_dialog = Some(MaterialTableDialog {
        id,
        name,
        e,
        nu,
        rho,
        // The stored pair (E, G) is the source of truth; `ν` was derived from
        // it.  Let the editor re-derive G unless the user asks for an explicit
        // value.
        g_explicit: false,
        g,
        alpha,
        error: None,
    });
}

/// Pure UI-level section validation, reusing the model's single numeric rule.
///
/// Kept separate from rendering so the rejected cases are testable without a
/// window.  Empty names are refused here (the model's `add_section` does not
/// own a display-name policy).
pub(crate) fn validate_section_entry(
    name: &str,
    area: f64,
    iy: f64,
    iz: f64,
    j: f64,
) -> Result<(), String> {
    if name.trim().is_empty() {
        return Err("Name must not be empty.".to_string());
    }
    validate_section_properties(area, iy, iz, j).map_err(|error| error.message())
}

/// UI-level material validation: the **existing** dialog rule, unchanged.
pub(crate) fn validate_material_entry(
    lang: Lang,
    name: &str,
    e: f64,
    nu: f64,
    rho: f64,
    g_explicit: bool,
    g: f64,
    alpha: f64,
) -> Result<super::dialogs::SavedMaterial, String> {
    super::dialogs::validate_material(lang, name, e, nu, rho, g_explicit, g, alpha)
}

/// Draw the two table editors (top-level windows) for one frame.
fn show_table_editors(app: &mut ViewportApp, ctx: &egui::Context) {
    show_section_table_editor(app, ctx);
    show_material_table_editor(app, ctx);
}

fn show_section_table_editor(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut dlg) = app.section_editor.section_table_dialog.take() else {
        return;
    };
    let mut open = true;
    let mut applied = false;
    let title = match dlg.id {
        Some(id) => format!("Edit section S{}", id.0),
        None => "New section".to_string(),
    };

    egui::Window::new(title)
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(320.0)
        .show(ctx, |ui| {
            egui::Grid::new("section_table_editor_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Name:");
                    ui.add(egui::TextEdit::singleline(&mut dlg.name).desired_width(200.0));
                    ui.end_row();

                    ui.label("A (m\u{00b2}):");
                    ui.add(egui::DragValue::new(&mut dlg.area).speed(1e-5));
                    ui.end_row();

                    ui.label("Iy (m\u{2074}):");
                    ui.add(egui::DragValue::new(&mut dlg.iy).speed(1e-8));
                    ui.end_row();

                    ui.label("Iz (m\u{2074}):");
                    ui.add(egui::DragValue::new(&mut dlg.iz).speed(1e-8));
                    ui.end_row();

                    ui.label("J (m\u{2074}):");
                    ui.add(egui::DragValue::new(&mut dlg.j).speed(1e-8));
                    ui.end_row();
                });

            // Reuse the shape builder's result instead of duplicating shape
            // definitions here.
            let builder = app
                .section_editor
                .geometry
                .as_ref()
                .map(|g| (g.props.area, g.props.iy, g.props.iz));
            let torsion = app.section_editor.current_torsion().map(|t| t.j);
            let db_profile = app
                .section_editor
                .db
                .as_ref()
                .and_then(|db| {
                    app.section_editor
                        .db_selected
                        .as_deref()
                        .and_then(|name| db.find(name))
                })
                .cloned();
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(builder.is_some(), egui::Button::new("Use builder values"))
                    .on_disabled_hover_text("Build a valid shape in the Section tab first.")
                    .clicked()
                {
                    if let Some((area, iy, iz)) = builder {
                        dlg.area = area;
                        dlg.iy = iy;
                        dlg.iz = iz;
                    }
                    if let Some(j) = torsion {
                        dlg.j = j;
                    } else {
                        dlg.error = Some(
                            "Builder J is not computed yet; compute torsion in the Section tab."
                                .to_string(),
                        );
                    }
                }
                if ui
                    .add_enabled(db_profile.is_some(), egui::Button::new("Use DB profile"))
                    .on_disabled_hover_text(
                        "Pick a profile in the Section tab's database browser first.",
                    )
                    .clicked()
                    && let Some(profile) = db_profile {
                        dlg.area = profile.area;
                        // Database Ix is the major axis (member Iz), Iy minor.
                        dlg.iz = profile.ix;
                        dlg.iy = profile.iy;
                        dlg.error = Some(
                            "J is not in the database; enter it or compute it in the Section tab."
                                .to_string(),
                        );
                    }
            });

            if let Some(error) = dlg.error.clone() {
                ui.label(theme::small(format!("\u{2717} {error}")).color(
                    TextPalette::for_theme(app.dark_mode).error,
                ));
            }

            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Apply").clicked() {
                    match validate_section_entry(
                        &dlg.name, dlg.area, dlg.iy, dlg.iz, dlg.j,
                    ) {
                        Ok(()) => match dlg.id {
                            Some(id) => {
                                let old = app
                                    .project
                                    .model
                                    .as_ref()
                                    .and_then(|model| model.section(id).cloned());
                                match app.edit_section_properties(
                                    id, &dlg.name, dlg.area, dlg.iy, dlg.iz, dlg.j,
                                ) {
                                    Ok(count) => {
                                        let props_changed = old.is_some_and(|entry| {
                                            entry.area != dlg.area
                                                || entry.iy != dlg.iy
                                                || entry.iz != dlg.iz
                                                || entry.j != dlg.j
                                        });
                                        set_table_feedback(
                                            app,
                                            if props_changed {
                                                format!(
                                                    "Updated section S{} \u{201c}{}\u{201d}; {count} member(s) refreshed in one undo step.",
                                                    id.0,
                                                    dlg.name.trim()
                                                )
                                            } else {
                                                format!(
                                                    "Renamed section S{} to \u{201c}{}\u{201d}; {count} member(s) reference it.",
                                                    id.0,
                                                    dlg.name.trim()
                                                )
                                            },
                                            false,
                                        );
                                        applied = true;
                                    }
                                    Err(error) => {
                                        dlg.error = Some(error);
                                    }
                                }
                            }
                            None => match app.create_section_entry(
                                &dlg.name, dlg.area, dlg.iy, dlg.iz, dlg.j,
                            ) {
                                Ok(id) => {
                                    set_table_feedback(
                                        app,
                                        format!(
                                            "Added section S{} \u{201c}{}\u{201d}.",
                                            id.0,
                                            dlg.name.trim()
                                        ),
                                        false,
                                    );
                                    applied = true;
                                }
                                Err(error) => {
                                    dlg.error = Some(error);
                                }
                            },
                        },
                        Err(error) => dlg.error = Some(error),
                    }
                }
                if ui.button("Cancel").clicked() {
                    applied = true;
                }
            });
        });

    if !applied && open {
        app.section_editor.section_table_dialog = Some(dlg);
    }
}

fn show_material_table_editor(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut dlg) = app.section_editor.material_table_dialog.take() else {
        return;
    };
    let mut open = true;
    let mut applied = false;
    let title = match dlg.id {
        Some(id) => format!("Edit material Mat{}", id.0),
        None => "New material".to_string(),
    };
    let text = TextPalette::for_theme(app.dark_mode);

    egui::Window::new(title)
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(340.0)
        .show(ctx, |ui| {
            egui::Grid::new("material_table_editor_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Name:");
                    ui.add(egui::TextEdit::singleline(&mut dlg.name).desired_width(210.0));
                    ui.end_row();

                    ui.label("E (Pa):");
                    ui.add(egui::DragValue::new(&mut dlg.e).speed(1e8));
                    ui.end_row();

                    ui.label("\u{03bd}:");
                    ui.add(
                        egui::DragValue::new(&mut dlg.nu)
                            .speed(0.01)
                            .fixed_decimals(3),
                    );
                    ui.end_row();

                    ui.label("\u{03c1} (kg/m\u{00b3}):");
                    ui.add(egui::DragValue::new(&mut dlg.rho).speed(10.0));
                    ui.end_row();

                    ui.label("G (Pa):");
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut dlg.g_explicit, "explicit");
                        if dlg.g_explicit {
                            ui.add(egui::DragValue::new(&mut dlg.g).speed(1e8));
                        } else {
                            ui.label(
                                theme::small(format!(
                                    "{:.3} GPa (derived)",
                                    super::dialogs::derive_shear(dlg.e, dlg.nu) * 1e-9
                                ))
                                .color(text.help),
                            );
                        }
                    });
                    ui.end_row();

                    ui.label("\u{03b1} (1/K):");
                    ui.add(
                        egui::DragValue::new(&mut dlg.alpha)
                            .speed(1e-7)
                            .range(-1e-3..=1e-3)
                            .fixed_decimals(8),
                    );
                    ui.end_row();
                });

            ui.label(
                theme::small(
                    "E, \u{03bd}, \u{03c1} are validated by the existing material dialog rule.",
                )
                .color(text.help),
            );

            if let Some(error) = dlg.error.clone() {
                ui.label(theme::small(format!("\u{2717} {error}")).color(text.error));
            }

            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Apply").clicked() {
                    match validate_material_entry(
                        app.lang,
                        &dlg.name,
                        dlg.e,
                        dlg.nu,
                        dlg.rho,
                        dlg.g_explicit,
                        dlg.g,
                        dlg.alpha,
                    ) {
                        Ok(material) => match dlg.id {
                            Some(id) => {
                                let old = app
                                    .project
                                    .model
                                    .as_ref()
                                    .and_then(|model| model.material(id).cloned());
                                match app.edit_material_properties(
                                    id,
                                    &material.name,
                                    material.e,
                                    material.g,
                                    material.density,
                                    material.alpha,
                                ) {
                                    Ok(count) => {
                                        let props_changed = old.is_some_and(|entry| {
                                            entry.e != material.e
                                                || entry.g != material.g
                                                || entry.rho != material.density
                                                || entry.alpha != material.alpha
                                        });
                                        set_table_feedback(
                                            app,
                                            if props_changed {
                                                format!(
                                                    "Updated material Mat{} \u{201c}{}\u{201d}; {count} member(s) refreshed in one undo step.",
                                                    id.0, material.name
                                                )
                                            } else {
                                                format!(
                                                    "Renamed material Mat{} to \u{201c}{}\u{201d}; {count} member(s) reference it.",
                                                    id.0, material.name
                                                )
                                            },
                                            false,
                                        );
                                        applied = true;
                                    }
                                    Err(error) => dlg.error = Some(error),
                                }
                            }
                            None => match app.create_material_entry(
                                &material.name,
                                material.e,
                                material.g,
                                material.density,
                                material.alpha,
                            ) {
                                Ok(id) => {
                                    set_table_feedback(
                                        app,
                                        format!(
                                            "Added material Mat{} \u{201c}{}\u{201d}.",
                                            id.0, material.name
                                        ),
                                        false,
                                    );
                                    applied = true;
                                }
                                Err(error) => dlg.error = Some(error),
                            },
                        },
                        Err(error) => dlg.error = Some(error),
                    }
                }
                if ui.button("Cancel").clicked() {
                    applied = true;
                }
            });
        });

    if !applied && open {
        app.section_editor.material_table_dialog = Some(dlg);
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
                SectionKind::Channel => {
                    dim(ui, "Depth h", &mut p.height);
                    dim(ui, "Flange b", &mut p.width);
                    dim(ui, "Web tw", &mut p.web_thickness);
                    dim(ui, "Flange tf", &mut p.thickness);
                    dim(ui, "Root r", &mut p.radius);
                }
                SectionKind::Angle => {
                    dim(ui, "Leg A", &mut p.height);
                    dim(ui, "Leg B", &mut p.width);
                    dim(ui, "Thickness", &mut p.thickness);
                    dim(ui, "Root r", &mut p.radius);
                }
                SectionKind::Tee => {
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

    // ── Project tables (sections / materials) ──────────────────────────

    /// Creating an entry from the UI layer is exactly one undo step; undo
    /// removes the table entry again.
    #[test]
    fn creating_table_entries_from_the_ui_is_one_undo_each() {
        let (mut app, _id) = app_with_member();
        app.history.clear();

        let section = app
            .create_section_entry("UI Section", 1.1e-3, 4e-6, 2e-6, 6e-6)
            .expect("create section");
        let material = app
            .create_material_entry("UI Material", 205e9, 79e9, 7850.0, 0.0)
            .expect("create material");
        {
            let model = app.project.model.as_ref().unwrap();
            assert_eq!(model.section(section).unwrap().name, "UI Section");
            assert_eq!(model.material(material).unwrap().name, "UI Material");
        }
        assert_eq!(app.history.undo_depth(), 2, "one undo entry per create");

        app.do_undo();
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .material(material)
                .is_none(),
            "one undo removes the created material"
        );
        app.do_undo();
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .section(section)
                .is_none(),
            "one undo removes the created section"
        );
    }

    /// Editing a shared section's `A` refreshes **both** referencing members
    /// in one commit, and one undo restores the table entry and both caches.
    #[test]
    fn editing_a_shared_section_refreshes_both_members_and_undoes_once() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(2.0, 0.0, 0.0).unwrap();
        let m0 = model.add_member(a, b).unwrap();
        let m1 = model.add_member(b, c).unwrap();
        let section = model
            .add_section("Before", 1.2e-3, 5e-6, 2e-6, 7e-6)
            .unwrap();
        for member in [m0, m1] {
            model.assign_section(member, section).unwrap();
        }

        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        app.project.load_model("shared".to_string(), model);
        app.rebuild_scene();
        app.history.clear();

        let affected = app
            .edit_section_properties(section, "After", 2.4e-3, 9e-6, 4e-6, 1.1e-5)
            .expect("edit shared section");
        assert_eq!(affected, 2, "both referencing members are reported");
        {
            let model = app.project.model.as_ref().unwrap();
            let entry = model.section(section).unwrap();
            assert_eq!(entry.name, "After");
            assert_eq!(entry.area, 2.4e-3);
            for member in [m0, m1] {
                assert_eq!(model.member(member).unwrap().section.area(), 2.4e-3);
                assert_eq!(model.member(member).unwrap().section.j(), 1.1e-5);
            }
            assert!(model.members_with_stale_properties().is_empty());
        }
        assert_eq!(app.history.undo_depth(), 1, "one undoable edit");

        app.do_undo();
        {
            let model = app.project.model.as_ref().unwrap();
            let entry = model.section(section).unwrap();
            assert_eq!(entry.name, "Before");
            assert_eq!(entry.area, 1.2e-3);
            for member in [m0, m1] {
                assert_eq!(model.member(member).unwrap().section.area(), 1.2e-3);
                assert_eq!(model.member(member).unwrap().section.j(), 7e-6);
            }
            assert!(model.members_with_stale_properties().is_empty());
        }
    }

    /// Every invalid section / material input is rejected by the UI-layer
    /// validators (the model's section rule and the existing material dialog
    /// rule — no second validation).
    #[test]
    fn table_validation_rejects_each_invalid_input() {
        assert!(validate_section_entry("", 1e-3, 1e-6, 1e-6, 1e-6).is_err());
        assert!(validate_section_entry("   ", 1e-3, 1e-6, 1e-6, 1e-6).is_err());
        for (area, iy, iz, j) in [
            (0.0, 1e-6, 1e-6, 1e-6),
            (-1.0, 1e-6, 1e-6, 1e-6),
            (f64::NAN, 1e-6, 1e-6, 1e-6),
            (1e-3, 0.0, 1e-6, 1e-6),
            (1e-3, -1e-6, 1e-6, 1e-6),
            (1e-3, 1e-6, 0.0, 1e-6),
            (1e-3, 1e-6, 1e-6, -1e-6),
        ] {
            assert!(
                validate_section_entry("S", area, iy, iz, j).is_err(),
                "A={area} Iy={iy} Iz={iz} J={j} must be rejected"
            );
        }
        assert!(validate_section_entry("S", 1e-3, 1e-6, 1e-6, 1e-6).is_ok());

        // Material: reuse `dialogs::validate_material` verbatim.
        let lang = Lang::En;
        assert!(validate_material_entry(lang, "", 200e9, 0.3, 7850.0, false, 0.0, 0.0).is_err());
        assert!(validate_material_entry(lang, "M", 0.0, 0.3, 7850.0, false, 0.0, 0.0).is_err());
        assert!(validate_material_entry(lang, "M", -1.0, 0.3, 7850.0, false, 0.0, 0.0).is_err());
        assert!(validate_material_entry(lang, "M", 200e9, -1.0, 7850.0, false, 0.0, 0.0).is_err());
        assert!(validate_material_entry(lang, "M", 200e9, 0.5, 7850.0, false, 0.0, 0.0).is_err());
        assert!(validate_material_entry(lang, "M", 200e9, 0.3, -1.0, false, 0.0, 0.0).is_err());
        assert!(validate_material_entry(lang, "M", 200e9, 0.3, 7850.0, true, 0.0, 0.0).is_err());

        let valid = validate_material_entry(lang, "M", 200e9, 0.3, 7850.0, false, 0.0, 0.0)
            .expect("valid material");
        assert!((valid.g - super::super::dialogs::derive_shear(200e9, 0.3)).abs() < 1e-6);
    }

    /// The tables area (and its editors) draw without panicking in both
    /// panes, with entries present.
    #[test]
    fn properties_tables_draw_headlessly_in_both_panes() {
        let (mut app, _id) = app_with_member();
        app.create_section_entry("Drawn S", 1.1e-3, 4e-6, 2e-6, 6e-6)
            .unwrap();
        app.create_material_entry("Drawn M", 205e9, 79e9, 7850.0, 0.0)
            .unwrap();

        let ctx = egui::Context::default();
        for pane in PropertiesPane::ALL {
            set_properties_pane(&ctx, pane);
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::pos2(0.0, 0.0),
                    egui::vec2(1200.0, 800.0),
                )),
                ..Default::default()
            };
            let _ = ctx.run(input, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    show_section_module(&mut app, ui);
                });
            });
        }
    }

    /// Create entries, assign them to two members, save v5, reload: the table
    /// ids and the sharing links survive.
    #[test]
    fn table_round_trip_preserves_ids_and_sharing() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(2.0, 0.0, 0.0).unwrap();
        let m0 = model.add_member(a, b).unwrap();
        let m1 = model.add_member(b, c).unwrap();

        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        app.project.load_model("round-trip".to_string(), model);
        app.rebuild_scene();
        app.history.clear();

        let section = app
            .create_section_entry("RT Section", 3.1e-3, 1.2e-5, 5e-6, 1.4e-5)
            .unwrap();
        let material = app
            .create_material_entry("RT Material", 199e9, 76e9, 7800.0, 0.0)
            .unwrap();
        app.assign_section_to_members(&[m0, m1], section).unwrap();
        app.assign_material_to_members(&[m0, m1], material).unwrap();

        let path = std::env::temp_dir().join("viewport_poc_table_round_trip.saproject");
        let _ = std::fs::remove_file(&path);
        persistence::save_project(&path, app.project.model.as_ref().unwrap()).unwrap();
        let loaded = persistence::load_project(&path).unwrap();
        let _ = std::fs::remove_file(&path);

        assert_eq!(loaded.section(section).unwrap().name, "RT Section");
        assert_eq!(loaded.material(material).unwrap().name, "RT Material");
        for member in [m0, m1] {
            let member = loaded.member(member).unwrap();
            assert_eq!(member.section_id, Some(section));
            assert_eq!(member.material_id, Some(material));
            assert_eq!(member.section.area(), 3.1e-3);
            assert_eq!(member.section.E(), 199e9);
        }
    }
}
